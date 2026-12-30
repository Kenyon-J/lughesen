# Settings: design

Date: 2026-12-30. `crates/cal`, and `crates/core/src/tune.rs`. First part of step 5 in the [roadmap](../../ROADMAP.md): what a setting is. Storage, the tuning link and the logs build on it.

## 1. One declaration

A setting is declared once, next to the code that uses it:

```rust
settings! {
    /// Hot restarts: longer pulses while the fuel boils in the injectors, ...
    pub struct HeatCal in "heat." on HotRestart {
        /// With the coolant colder than this at a start, whatever heat there was has gone.
        pub hot_from_c: f32 ["°C", -40.0..=120.0; expert],
        ...
```

It is a plain struct field for the firmware. The macro also makes what everybody else needs:

| From the declaration | For |
|---|---|
| Name, `heat.hot_from_c` | storage and the tuning software. **Permanent:** a setting that changes its meaning gets a new name |
| The comment | the tuner's help text. There is no second one to forget |
| Unit, units of the axes, range | display, and the check |
| Page (`HotRestart`) | where the tuning software shows it |
| Level | who needs it: `Setup`, `Tables`, `Drivability`, `Expert`. Not the same as the page: most pages have something for an expert |
| `standing` | set-up may only change while the engine stands |

Any setting can also be read and written as a row of numbers (`Cells`), so storage and the tuning link need not know what it is.

## 2. Checks

`Tune::check` looks at every setting in use: numbers within their range, axes that rise, and the `rules` of a group for what no range can say (`run_rpm` above `crank_rpm`). The answer names the setting:
`overrun.on needs an electronic throttle and its pedal`. No engine code runs on a tune that has not passed.

**Safety limits are not settings.** The spark's outer limits and the filters of the sensors stay constants in the code. They may be shown, but no tune can move them.

## 3. Every model can be switched off

A model that is wrong for an engine must be easy to take out of the way.

| Switch | Off means |
|---|---|
| `film.on` | each injection is taken to reach its cylinder whole |
| `heat.on` | no correction after a hot stand |
| `look_ahead` | fuel for the manifold pressure of the moment. The model behind it still stands in for a lost sensor |
| `best_spark.on` | the spark table is the best spark everywhere |
| `idle.on`, `overrun.on`, `least_air.on`, ... | the feature asks for nothing |

What is switched off **keeps its values** and is not checked, so it comes back as it was.

**Limits are per setting, not one for all.** A cold port may rightly need several times the fuel. Boiling injectors may ask for at most 2.5 times (`heat.flow` from 0.4; the bench's return line needs 0.47 at 110 °C). It used to be 5.

## 4. The spark of best torque

Bosch's Motronic keeps the best-torque spark apart from the spark it uses, and reckons lost torque from the first [1]. We reckoned it from the spark *table*. Where knock holds that back, both differ: with the table 15° short of best, 15° more leave
80 % of the torque, not the 94 % we believed. On the bench engines it is at most 4 points (LS1, 5500 rpm).

`best_spark.btdc` is a table of its own, off in the base tune: then nothing changes. It is never taken as later than the spark table.

## 5. Where a value came from

`Tuned` keeps for each setting whether it is as the base tune had it (`Base`), somebody changed it (`Edited`), or somebody says it was measured on this car (`Measured`). Changing a measured value makes it edited. Many of the base tune's values are estimates; this shows which still are.

## 6. Results

* 93 settings, each with a name of its own and an explanation; a test insists on both.
* The move changed no engine behaviour: all bench results print the same as before, digit for digit.

## 7. Not there yet

* **Sensors, trigger wheel and firing order** are still set in code: `SensorsConfig`, `DecoderConfig` and `Cylinder` hold what is fitted to the engine together with what is on the board. They have to be taken apart first.
* `standing` is recorded, but nothing changes a tune while running yet. That comes with the tuning link.
* Names like `ve` have no group in front. In the tuning software's file the dots become underscores.

## Sources

1. Motronic 3.8/5.9, `KFZWOPT`, *optimaler Zündwinkel*. A tuning community's description, not Bosch's own. https://files.s4wiki.com/docs/Motronic-3.8.x-5.9.x/docx/KFZWOPT.docx
