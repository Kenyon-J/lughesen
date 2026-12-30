# Firmware core: sensors and fuel, spark and dwell tables (S4c) — design

Date: 2026-12-29. `crates/core/src/{table,sensors,control}.rs`, called by the stages of `pipeline.rs`. Everything runs once a millisecond;
manifold pressure and speed are also sampled at every tooth.

**Since changed:** the fuel film compensation (2026-12-29-fuel-film-design.md) replaced the enrichment numbers, the shortest
pulse and the results in §6, and answers the first two points of §8.

## 1. Sensors

* Sensors are read as a share of the sensor supply, measured by the same ADC, so supply and reference tolerance cancel.
* Manifold pressure and speed are averaged over one firing interval of crank rotation. Angle does this and nothing more
  (`turn.rs`): raw readings, each divided by the supply reading taken with it, and the window's extremes. Control converts
  them and judges faults, so no sensor is written from two priorities.
* **Faults:** out of range for 50 ms is reported once (`Note::SensorFault`); 500 ms in range clears it. Meanwhile the
  value from 4 ms before the first bad reading stands: a breaking wire passes through believable voltages on its way out.
  An averaging window with one bad sample is thrown away for the same reason.
* **A lost sensor supply** is reported as one fault, not one per sensor.
* **Low manifold pressure:** many sensors read about 0 V in deep vacuum, the same as a short to ground. A low reading is a
  fault only when throttle and speed say the pressure should be 10 kPa or more above the bottom of the range (production
  "MAP low" diagnostics are likewise conditional on throttle and speed; from general knowledge, no source checked).
* **Instead of a lost sensor:** manifold pressure from the throttle and speed table; coolant, air and battery fixed values;
  throttle, when needed, its idle position.

## 2. Fuel

Speed density: `air = VE(rpm, MAP) · MAP · V / (R · T)`, `fuel = air / (AFR · λ target) · enrichment`.

* Charge temperature lies between intake air and coolant, by a share that depends on air flow. Adaptronic ("heat soak")
  and rusEFI (tCharge: coolant at no flow, air at high flow) document the same idea.
* After a hot stand neither the air sensor nor the injectors are [as they seem](2026-12-30-hot-restart-design.md).
* Pulse = fuel / flow (by √ΔP) + dead time (battery voltage, pressure). *2026-12-30:* flow is [a curve](2026-12-30-injector-design.md).
* Injection is timed by its **end**, 400° before compression TDC, onto the closed intake valve. Adaptronic gives about 380°
  or more for this, Haltech training 360–450°.
* Cranking has its own enrichment by coolant temperature; running uses warm-up times a fading after-start addition.
  Pedal, or a cable throttle, over 90 % while cranking stops the fuel ([flood clear](2026-12-30-status-and-logs-design.md#5-what-it-found)).

**Looking ahead.** A cylinder's fuel is settled more than a revolution before its intake valve closes. When the throttle
moves, the pressure measured now is the wrong one. A first-order filling model (manifold volume against the engine's draw)
follows the throttle table; the change it predicts until valve closing is added to the measured pressure. It is zero in
steady running, so table errors do not matter there.

## 3. Spark and dwell

Advance by speed and pressure, held late while cranking by the feature `cranking_spark`. Around idle the advance falls as speed rises, so a dip in speed
is answered with torque (Haltech's idle guide says the same). It may grow by 0.5° per ms at most: a spark moved past the
crank in one step would be lost. Dwell by battery voltage, for 80 % of the coil's current limit.

## 4. Scheduler change

Timing by the end makes the start move by hundreds of degrees with the pulse length. The first scheduler skipped injections
when that happened. Each cylinder now has an injection cycle that ends 120° after the planned end of injection, with exactly
one injection in it; one whose start has gone by is made at once.

## 5. The bench's base tune

`crates/sim/src/tune.rs` builds the calibration from the engine file and **typical** part values. It never sees the values a
corner picks, so tolerances appear as errors, as on a car. But the VE table is the bench engine's own: the results show what
sensors, parts and timing add, not how well a real engine can be mapped. Enrichment, spark and λ targets are estimates.

## 6. Results

BOB, LS1, BP4W with 36-1 wheels, generic board, parts and board at min / typ / max together:

| | typ | min and max |
|---|---|---|
| λ at idle, target 1 | 0.998–1.002 | 0.961–1.043 |
| λ at full load, target 0.88 | 0.881–0.887 | 0.851–0.920 |
| Misfires from start to idle and full load, 85 °C | 0 | 0 |
| Dwell, 8 to 15.5 V: spark energy | 36 mJ | 32–40 mJ, no coil at its limit for over 1 ms |

* Throttle snapped open in 0.1 s at 5800 rpm: leanest cylinder about λ 1.5, no misfires. Without looking ahead: about 1.8
  and 3 to 11 misfires.
* Any one sensor open, shorted to ground or to 5 V at 3000 rpm: reported within 100 ms, λ stays within 0.7–1.25, no misfire.
* At idle, manifold sensor shorted to ground or 5 V, or the sensor supply shorted: no misfire, the engine keeps idling. A
  grounded manifold sensor is reported later than 100 ms there, because 0 V is close to the bench's idle vacuum.

## 7. Not done

Closed-loop λ, extra injections during a fast opening (the remaining lean spike), alpha-N on
individual throttles (the core supports it, the bench tune does not), prime pulse, per-cylinder trims, limp modes and rev limit.
([Idle control](2026-12-29-idle-design.md) and [overrun fuel cut](2026-12-29-overrun-design.md) have been added since.)

## 8. What the bench cannot show yet

* **Cold starts.** The bench engine burns every drop at once. A real cold engine leaves much of it on the port walls, which
  is why it needs enrichment. At 20 °C the engines start with 7–17 rich misfires; at 10 °C and below they stall, over-fuelled.
  The enrichment curves are untested estimates until the bench has a fuel film.
* **Throttle changes**, for the same reason: a real port needs extra fuel on opening beyond what is shown here.
* **Idle vacuum** is deeper (about 20 kPa) than a real engine's 30–40 kPa. The engine file's VE falls too little in vacuum.

## Sources

* [Adaptronic, air and coolant temperature compensation](https://s3.amazonaws.com/adaptronicupdaterfiles/Image/Support/EN/EN_MOD_033_AIRANDCOOLANTTEMPERATURECOMPENSRATIONSFORFUEL.html)
* [rusEFI forum, tCharge settings](https://www.rusefi.com/forum/viewtopic.php?p=50196) (idea only, no code used)
* [Adaptronic, injection timing](https://s3.amazonaws.com/adaptronicupdaterfiles/Image/Support/EN/EN_MOD_035_INJECTORTIMING.html)
* [HP Academy, injector timing on Haltech](https://www.hpacademy.com/previous-webinars/111-injector-timing-haltech-elite/)
* [DIYAutoTune, MegaSquirt start-up](https://diyautotune.com/blogs/how-to-guides/megasquirt-startup-tuning-guide)
* [Haltech, tuning for idle (ignition)](https://support.haltech.com/portal/en/kb/articles/tuning-for-idle-ignition)

All read through search excerpts.
