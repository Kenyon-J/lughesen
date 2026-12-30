# Virtual engine bench: fuel and ignition actuators (S2b-1) — design

Date: 2026-11-29. Status: draft for review. Builds on S1 and S2a. The throttle work (HAL PWM, H-bridge board model,
Bosch single throttle, twin motorbike racks, ITB air path) is S2b-2.

## 1. Goal

Replace S2a's placeholder actuators (constant injector flow and dead time, "dwell ≥ 0.5 ms" spark rule) with
component models driven by the real supply voltage, so the bench shows what aftermarket injectors, coils and a
sagging battery do to fuelling and spark, and whether the firmware compensates. Components are data files with
min/typ/max ranges, so one run can sweep the plausible spread of a part class.

## 2. Components

### 2.1 Supply: battery, alternator, starter draw

Battery as an EMF behind an internal resistance (default 12.6 V, 8 mΩ); alternator as a regulated source (default
14.2 V) available above an engine speed (default 1000 rpm, ramping in over 1 s) with a current limit; starter
current from its torque (stall current at stall torque, falling linearly to no-load). The ECU and the actuators see
the terminal voltage `supply.vbat`. Starter torque scales with terminal voltage.

A profile segment may instead force `vbat` (a fixed level or a ramp), which gives starting profiles shaped after
ISO 16750-2 (cold crank dip, then a plateau while cranking, then recovery). The standard's level tables are not
reproduced (paywalled); levels are configurable, with defaults flagged as estimates (6 V dip for 15 ms, 8 V for
1 s, recovery over 100 ms).

### 2.2 Fuel system

`fuel_system = "returnless"` (fixed rail pressure relative to atmosphere: pressure across the injector rises as
manifold pressure falls) or `"return"` (manifold-referenced regulator: constant pressure across the injector).
Default rail 3.0 bar. The engine sees ΔP per injection from the manifold pressure at the injection's midpoint.

### 2.3 Injector

High-impedance saturated injectors (the board's drivers are saturated low-side switches). Model, as injector makers
characterise them:

* delivered mass = Qstat · √(ΔP / ΔP_ref) · (t + (short_flow − 1) · min(t, short_until)), with t = max(0, pulse − dead(V, ΔP)), ρ_fuel 740 kg/m³.
  *2026-12-30:* two slopes, the way Ford publishes them: a short pulse flows more per ms. By default 22 % more up to 1.13 ms, like the M-9593-M39;
* dead time from a table against supply voltage at the reference pressure, plus a pressure coefficient
  (ms per bar above the reference);
* below `repeatable_ms` (default 0.7) the open time varies with a standard deviation of 5 % of that time, seeded per injection (an estimate);
* electrical: coil resistance and inductance give the drive current (i = V/R (1 − e^(−t/τ))), recorded and checked
  against the board's driver current rating when the board file gives one (a low-impedance injector on a saturated
  driver fails this check).

Library: EV14-class high-impedance injectors at 210, 315, 440, 550 and 1000 cc/min (12 Ω, dead-time table below),
with ranges, and Ford's M-9593-M39 and M-9593-LU60 from their data sheets. Default dead-time table (estimate built from Ford Racing data for an EV14 550 cc, 0.538 ms at 14 V and
0.846 ms at 12 V, and the published shape of dead-time curves, steepest below 10 V):

| V | 6 | 8 | 10 | 12 | 14 | 16 |
|---|---|---|---|---|---|---|
| dead time ms (typ) | 3.2 | 1.95 | 1.25 | 0.85 | 0.54 | 0.40 |

### 2.4 Smart coil

Coil with integrated igniter, logic-level input: input high charges the primary from `vbat`; input falling edge
fires after an igniter delay (default 5 µs). Primary current i(t) = V/R_tot (1 − e^(−t R_tot / L)), clipped at the
coil's internal current limit; time spent at the limit is recorded. Spark energy from a table against primary
current at the falling edge; spark duration likewise. Default part fitted to the Bosch P50-M data sheet: L 3.0 mH,
R_total 0.53 Ω (0.37 Ω coil plus loom/driver; fit to the sheet's 54-point dwell table, 7 % rms), energy 22, 29.7,
37.5, 46.3, 53, 58.4 mJ at 5–10 A, duration 0.82–1.21 ms, current limit 8.5 A. Library entries for "LS-type",
"VAG R8-type" and "generic smart coil" carry ranges (estimates) around the same model.

A spark needs a minimum energy (default 10 mJ, configurable; a pressure-dependent term can be added). Below it the
cylinder misfires with reason `weak_spark`.

### 2.5 How the engine uses them

The engine keeps the S2a wiring (firing position k → `INJk`/`IGNk`) and replaces:

* fuel per pulse with the injector model (supply voltage and ΔP at the pulse);
* the spark validity rule with the coil model (energy at the falling edge; the existing spark window and phase rules
  stay);
* starter torque and the battery with the supply model.

`[engine] injector = "<file>"`, `coil = "<file>"`, `supply = "<file>"`, `fuel_system`, `rail_bar` in the run config;
the engine file's `[injectors]` becomes the default injector.

## 3. Firmware side

* `Note::FuelPlanned { out, mass_mg }` added to the HAL telemetry: the firmware states the fuel mass it meant to
  deliver; the bench compares delivered with planned (check `fuel_accuracy`). Firmware that does not emit it skips
  that check.
* The S1 stub firmware stays fixed-pulse (it cannot read battery voltage until the ADC arrives in S2c); a test
  firmware with ideal knowledge exercises `fuel_accuracy`.

## 4. Checks

| Check | Fails when |
|---|---|
| `weak_spark` | a spark below the minimum energy (counted as a misfire reason too) |
| `coil_overdwell` | a coil sits at its current limit longer than a set time (default 1 ms; coil heating) |
| `fuel_accuracy` | delivered fuel differs from `FuelPlanned` by more than a set tolerance (default 3 %) |
| `injector_small_pulse` | an injection's open time is shorter than the injector repeats well |
| `driver_current` | an output's load current exceeds the board's driver rating (board files that give one) |

## 5. Data

`combustion.csv` gains spark energy, primary current at spark, injector ΔP, supply voltage at injection, delivered vs
planned fuel. `engine.csv` gains `vbat`, alternator and starter current.

## 6. Validation

1. Coil model reproduces the P50-M dwell table (time to reach 5–10 A at 6–30 V) within 10 %.
2. Injector: delivered mass at 14 V, 3 bar follows the two slopes within 0.5 %; at 9 V the same pulse
   delivers measurably less (the dead-time effect firmware must compensate); flow scales with √ΔP.
3. Returnless at part load delivers more per pulse than at WOT, matching the injector model's √ΔP and dead-time
   prediction within 1 % (at about 19 kPa MAP: ΔP 3.83 bar, +12.2 %); return-type is constant.
4. At a cranking-like 250 rpm, a forced 6 V supply with a 1.5 ms dwell produces `weak_spark` misfires and 14 V does
   not; the starter's draw dips `vbat` to 8-10.5 V at breakaway and holds it below the battery EMF while cranking.
   (Real cranking ripple defeats the S1 stub's simple gap detector, so cranking sync is a firmware-core test in S4.)
5. A test firmware that plans fuel with exact dead-time and ΔP knowledge passes `fuel_accuracy`; the same firmware
   with dead-time compensation removed fails it at low voltage.
6. S1/S2a tests unchanged; speed stays at least 20× real time (V8, 6000 rpm, full recording).

## 7. Sources

* Bosch Motorsport, Ignition Coil P50-M data sheet (dwell table, energy vs current, 370 mΩ primary, ≤ 8.5 A).
* Bosch Motorsport, Basic Information Injection Valve EV 14 (flow at 3 bar, √ΔP conversion, voltage-dependent
  opening time).
* Ford Racing EV14 550 cc dead times (14 V 0.538 ms, 12 V 0.846 ms), via HP Academy forum; dead-time curve shape
  (MegaSquirt user data, same forum).
* ISO 16750-2 (starting profile shape; levels not reproduced).
