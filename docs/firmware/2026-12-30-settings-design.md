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

## 6. What is fitted, and what is on the board

The tune says what the engine is and what is fitted to it. The board says which input goes to which converter channel, and through which resistors. They meet when the firmware starts: a sensor that the tune has but the board cannot connect is refused by name (`iat.on needs an input that this board does not have`).

* **Trigger wheel:** teeth, missing teeth, edge, angle of the first tooth, delay of the sensor. The check lets through exactly the wheels that the decoder can decode; a test tries all 65 536 pairs of teeth and missing teeth.
  How many gaps must fit before a position is believed (2) is a safety limit, and not a setting.
* **Cam wheel:** one tooth or half moon. **Both are read by their edge so far.** The kind is asked for now because the level of a half moon could tell the turn of the crank at the first gap, and tunes made today should already say so.
* **Firing order, TDC angles and banks:** by cylinder number, as they are printed in a manual. Unevenly spaced engines have their own TDC angles.
* **Outputs** are wired either in firing order or by cylinder number (`wired`). Harnesses of both kinds exist, and guessing wrong fires the wrong cylinder.
* **Sensors:** two points for one whose voltage goes straight, up to 24 points of the data sheet for a thermistor. A shorter table is continued by the law of its last two points, which changes nothing between them.

## 7. Choices are stored by their words

A choice such as `load` has a place in a list and a word ("manifold pressure"). Storage and tune files will use the **word**. By place, a word added in the middle would silently turn old tunes into something else. So the words are as permanent as the names.

## 8. Results

* 141 settings, each with a name of its own and an explanation; a test insists on both.
* Moving to them changed no engine behaviour: all 389 printed bench results are the same as before, digit for digit.

## 9. Not there yet

* Which input a sensor is wired to is still the board's side, not a setting.
* On the bench, outputs are always wired in firing order. The other kind of harness is covered by unit tests only.
* `standing` is recorded, but nothing changes a tune while running yet. That comes with the tuning link.
* Names like `ve` have no group in front. In the tuning software's file the dots become underscores.

## Sources

1. Motronic 3.8/5.9, `KFZWOPT`, *optimaler Zündwinkel*. A tuning community's description, not Bosch's own. https://files.s4wiki.com/docs/Motronic-3.8.x-5.9.x/docx/KFZWOPT.docx
