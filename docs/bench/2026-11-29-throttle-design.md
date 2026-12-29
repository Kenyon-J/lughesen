# Virtual engine bench: throttle (S2b-2) — design

Date: 2026-11-29. Status: draft for review. Builds on S1, S2a, S2b-1.

## 1. Goal

Drive-by-wire throttle on the bench, for both setups the target engine may use:

* **A. Single electronic throttle body on the plenum** (Bosch DV-E5 class) — the plenum air path of S2a.
* **B. Individual throttles: two motorbike triple-throttle racks, one per bank**, one motorised rack driving the other
  through a mechanical link, each cylinder fed by its own throttle bore (no plenum).

The throttle plant is driven either by a sim-side ideal controller (to validate the plant and to run engine tests
with a realistic throttle) or by the firmware through the HAL PWM extension and the board's H-bridge model. Closed-loop
firmware DBW control needs the throttle position sensors through the ADC (S2c) and is an S4 task; S2b-2 tests the
firmware path open-loop.

## 2. HAL: PWM

`trait Pwm { fn set_pwm(&mut self, out: OutputId, duty: f32); }` (duty 0..1; the frequency is fixed by the timer
configuration). Added to the `Hal` bundle. On the bench, a PWM output's `pin.<NET>` carries the duty (0..1) instead
of a level, and its `drv.<NET>` carries the duty seen at the driver (0 while the output gate is closed). `set_now`
on a PWM output is duty 0 or 1. PWM ripple is averaged: the throttle motor's electrical time constant (~1 ms) is
far above the PWM period (≤ 50 µs at the board's ≤ 20 kHz), the standard assumption in ETB control models.

## 3. Board: H-bridge section

Optional `[hbridge]` in the board file: the direction, PWM and enable nets, on-resistance (corner), current limit,
and PWM frequency. Behaviour after the VNH5019-class truth table:

| INA | INB | PWM | Bridge |
|---|---|---|---|
| 1 | 0 | duty d | +d · Vbat (drive / brake to ground in the off phase) |
| 0 | 1 | duty d | −d · Vbat |
| equal | equal | any | brake: motor terminals shorted |
| any | any | enable low | off: high impedance, current decays through the body diodes against Vbat |

Enable = the output gate (watchdog and OUT_ENABLE) and no bridge fault. Over the current limit the bridge latches off
(a fault) until the direction inputs are cycled, as the VNH5019 does. The generic board gets an ideal bridge.

## 4. Throttle plant

A throttle component file holds the motor, gear, springs, friction, inertia, travel, bore(s) and sensors, each value
a min/typ/max range:

* Motor: armature R, L, torque/back-EMF constant; gear ratio; electrical L·di/dt = V − R·i − Ke·N·ω.
* Mechanics at the plate: J·dω/dt = N·Kt·i − spring(θ) − Coulomb·sgn(ω) − viscous·ω, with stiction (the plate stays
  put while the net torque is below Coulomb friction) and inelastic end stops (closed, wide open).
* Dual (limp-home) spring: above the limp angle it closes the plate, below it opens the plate, each with a preload
  and a stiffness, so an unpowered throttle rests at the limp angle.
* Sensors: two position outputs (Bosch-style: 0–5 V and 5–0 V over 0–90°); published in S2b-2 as angles, and as
  voltages for S2c.
* Integration: fixed 20 µs internal sub-steps (semi-implicit for the electrical part). The plant publishes its angle
  every 1 ms while moving and sleeps (no events) when it is at rest with no current and no input change.

Library (values with sources or "estimate"):

| Part | R (Ω) | L (mH) | Gear | Notes |
|---|---|---|---|---|
| Bosch-type single ETB (DV-E5 class), 60/70 mm | 1.15–1.6 | ~1.5 | ~20.7 | published identification papers; limp angle, springs, friction, J estimated and checked against typical response (full open within 30–100 ms at 12 V) |
| Motorbike triple rack (Trophy 1215 class), 3 × 44–46 mm | ~1.57 | ~1.52 | estimate | motorcycle ETB identification paper (R, L); rest estimated |

Twin linked racks: the motorised rack (bank 1) drives the second (bank 2) through a link with backlash and stiffness
and a configurable synchronisation offset; inertia, springs and friction of both racks load the motor.

## 5. Air path for individual throttles

`intake = "itb"` replaces the plenum: each cylinder has its own runner (volume per cylinder, default 0.35 L,
estimate) fed by its own throttle bore at its bank's angle, with a per-bore bypass (idle-screw) area drawn from a
range. Runner filling as in S2a's manifold, but the cylinder draws from its runner only between IVO and IVC, at
VE · ρ_runner · dV/dθ, so runner pressure pulsates; the trapped charge is the mass drawn during that intake stroke.
`map_kpa` in the logs is the mean of the runners (a vacuum-log MAP); per-runner pressures are in `pressure.csv`'s
companion `runner.csv` for chosen cycles.

## 6. Control modes

* `throttle = "profile"` (S2a behaviour): the profile sets the throttle angle directly.
* `throttle = "dbw"`, `dbw_control = "ideal"`: the profile angle is the target; a sim-side PID with spring
  feed-forward and perfect sensing writes the bridge voltage (±Vbat) directly. Used for plant validation and for
  engine runs with realistic throttle dynamics.
* `throttle = "dbw"`, `dbw_control = "firmware"`: the bridge voltage comes from the board's H-bridge model driven by
  the firmware's INA/INB/PWM outputs.

## 7. Checks

| Check | Fails when |
|---|---|
| `throttle_limp_return` | after the bridge is disabled (gate closed or bridge fault), the throttle is not within 1° of its limp angle within a set time (default 300 ms) — the safety requirement for limp-home |
| `dbw_tracking` | with a target (ideal controller), the error stays above a tolerance (default 2°) longer than a set time (default 200 ms) |
| `bridge_current` | the motor current exceeds the throttle's rating (Bosch sheet: < 10 A) or the bridge limit |
| `bank_imbalance` | ITB: the two banks' trapped air, as a 10-engine-cycle running mean, differs by more than a set fraction (default 5 %); opening transients are not a synchronisation fault |

## 8. Data

`engine.csv` gains throttle target, actual angle (per bank for twin racks), motor current, bridge voltage. ITB runs
record per-runner pressure for chosen cycles in `runner.csv`.

## 9. Validation

1. Bosch plant at 12 V open loop: from the limp angle to 80° within 30–100 ms; with the bridge off it springs back to
   the limp angle within 150 ms; stall current ≈ V/R and below 10 A.
2. Ideal controller on the Bosch plant: 10° → 60° step, 10–90 % rise under 120 ms, overshoot under 5 %, steady error
   under 0.3°; on the twin racks the rise is slower but within 200 ms, and bank 2 lags bank 1 by the backlash.
3. Firmware path: a test firmware drives INA=1, INB=0, PWM 50 % → bridge voltage ≈ 0.5 · Vbat and the throttle opens;
   OUT_ENABLE low → bridge off and `throttle_limp_return` passes; a firmware that never releases the throttle when
   it should is not detectable without sensors (noted for S4).
4. ITB: with a 1° bank offset, part-throttle trapped air differs between banks by far more than at WOT
   (`bank_imbalance` fails at 5° opening, passes at WOT); runner pressure swings more than 20 kPa per cycle at part
   load.
5. BOB on ITBs at WOT (ideal ECU, ideal DBW) makes torque within ±15 % of its plenum calibration (no separate ITB
   calibration).
6. HAL PWM unit tests; S1/S2a/S2b-1 tests unchanged; V8 6000 rpm speed test still ≥ 20× real time.

## 10. Sources

* Bosch Motorsport Electronic Throttle Body data sheet (redundant sensors 0–5 V / 5–0 V over 0–90°, idle default
  position, 6–16 V, < 10 A, bores 32–82 mm).
* ETC modelling and identification papers (armature 1.15–1.59 Ω, 1.5–1.56 mH, gear ratio 20.68; motorcycle ETB
  1.572 Ω, 1.523 mH); U. Michigan ETC thesis (model structure: dual spring, Coulomb + viscous friction, averaged PWM).
* ST VNH5019A-E data sheet (truth table, brake modes, current limitation), as a representative automotive
  integrated H-bridge.
