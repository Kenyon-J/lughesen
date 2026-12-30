# Fuelling architecture: review and proposal

Date: 2026-12-30. **A proposal: none of it is built.** It covers six weak spots found on the bench, what the literature and production
practice say, and what we should do. Figures marked *bench* were measured for this review. Those for rules that do not exist yet come from
throw-away prototypes, which have not been through the full test suite.

Sources are marked **[full]** read whole, **[part]** partly read, **[extract]** abstract or search extract only.

## Summary

| # | Symptom | Cause | Remedy |
|---|---|---|---|
| 1 | 40-70 misfires as the throttle snaps shut | **Our own limit** on how much fuel the wall is trusted to give: we kept injecting into flooded ports | A better rule for doubting the wall. Prototype: 0 misfires |
| 2 | Torque step as the fuel returns | All cylinders at once. Spark is already late and the walls already compensated | Return cylinders in steps |
| 3 | 37 `injector_small_pulse` failures | The firmware assumes a straight-line injector; the bench only adds scatter, so it cannot test a cure | A curve for short pulses, on the bench first |
| 4 | Half-warm stalls | Port walls unlike the tune | Rule 1 helps and does not cure. A lambda sensor is too late for the event itself, but can teach the wall figures |
| 5 | Hot restarts | Not modelled. Fuel vapour matters more than the air sensor | Heat soak on the bench, then a hot-restart correction |
| 6 | Settings | Four settings change *shape*; the rest only add | Fix those four, then build `cal` |

## 1. Throttle snapped shut

**The model.** Aquino: a share X of each injection joins the film, which evaporates with time constant τ [1, extract]. Hendricks and Sorenson
use the same form [2, extract]. The firmware already inverts it for each cylinder, so *decel enleanment* exists: a drying wall is subtracted from
the injection. It also has a *dashpot*: the driver's torque takes 0.4 s to fade.

**It is not vacuum flashing the puddle, on our bench.** The bench's τ depends on wall temperature only, so it cannot show that effect. It may well be real:
X and τ do vary with speed and manifold pressure [3, part]. But the sources found do not agree on what it does to τ. That thesis reports that
*more* pressure *shortens* it, the reverse of the flashing explanation. A tuner's course describes the rich spike on closing [4, extract].

**What happens.** `most_from_wall` trusts a warm wall with at most 60 % of a charge's fuel. When the air falls to a fifth, the wall alone gives more than the
charge needs, and we still inject the other 40 %. *Bench:* every cylinder was injected on every cycle in which it misfired rich.

| *Bench*, 4500 rpm, warm, typical parts | Mazda | Ford | LS1 |
|---|---|---|---|
| As it is | 40 | 62 | 69 |
| Closing over 0.8 s / 1.2 s instead of 0.4 s | 30 / 18 | 52 / 31 | 46 / 20 |
| Wall trusted completely | 0 | 0 | 0 |
| **Rule below** | **0** | **0** | **0** |

A slower dashpot only hides the fault. But trusting the wall completely stalls engines whose walls dry faster than the tune says, which is why the limit
was there.

**Proposed rule.** The limit exists to prevent a *lean* charge, so it should say that:

    inject for the larger of:   want − wall              the estimate is right
                                want / 1.2 − 0.6 · wall   the wall gives only 60 % of it: still no leaner than 1.2

With a flooded port both are negative and nothing is injected. With a modest film it behaves much as today.

| *Bench*, 108 free revs, 20-90 °C, all engines and corners | Went wrong | Of those, stalled |
|---|---|---|
| As it is | 11 | 4 |
| Wall trusted completely | 15 | 4 |
| Rule, wall sure to give 40 % | 15 | 3 |
| Rule, 50 % / 55 % / **60 %** | 7 / 6 / **6** | 2 / 2 / **2** |
| Rule, 70 % / 80 % | 12 / 15 | 2 / 5 |

So 50 to 60 % works and there is little room on either side. 40 % also brings back the rich misfires and fails with typical parts. At 60 % every run with typical parts
is fine, so start at 55-60 %.

**What production adds: an air floor.** Nissan slows the last part of the closing, naming over-rich mixture and misfire as the reason
[5, part]. GM's *throttle follower* lets air decay by a rate and a delay, by road speed [6, part]. Denso keeps air above a computed
"normal combustion lower limit" while decelerating [7, part; its concern is exhaust gas recirculation]. The Denso form suits us best, because it is a
fact and not a timer. We have two pieces of it already: `wet_pct` and idle's constant `LEAST_CHARGE`. **Merge them into one fact, `burnable_pct`**: the
least torque whose air burns, given wall fuel, the shortest pulse and exhaust gas left in the cylinder. Idle asks for it as its floor.

## 2. Fuel return

*Bench:* the LS1 at 20 °C goes from −56 to +6 Nm within 0.1 s. The 56 Nm reported earlier was the change between averages before and after.

| Usual remedy | Verdict |
|---|---|
| **Cylinders in steps** | **Adopt.** GM returned them one by one, 100 ms apart with the foot off and 30 ms with it on, two at a time suggested for six and eight cylinders [8, part]. Later GM controllers also cut "progressively" [9, part]. On the LS1 it makes one step of 62 Nm into eight of about 8 |
| **Late spark, ramped back** | **Already there.** Idle holds a torque reserve, so the first charge fires at 10° BTDC. Our late-spark curve ends at 75 % of the torque, so little is left to gain. GM ramps spark into and out of the cut [9]; [8] avoids it because of hydrocarbons. Add a ramp on *entry* only if a driveline shows the need |
| **Pre-wetting the walls** | **Already there.** The film estimate dries out and the first injections make up for it: λ 1.03 on the LS1's first charge. A fixed extra on top would count it twice |

**In the arbiter.** `no_fuel: bool` becomes `cut: f32`, the share of cylinders without fuel. The deepest request wins and DECIDE picks the cylinders. This
is the "depth of cut" row the architecture already has, and rev limit, launch and traction will need it. Idle stays unaware of it.

**The catch.** Eight steps of 100 ms take 0.8 s, and an engine falling freely gets from the return speed to its lowest in about 0.27 s (*bench*, one run: the Ford at 50 °C). So the steps
are paced to finish before the predicted speed reaches idle: slow in gear, all at once in neutral. This needs no gear sensor.

The bench has no driveline. It can show the torque's shape, not whether a car jerks.

## 3. Short pulses

**The failures are a warning, not a wrong mixture.** After the start flare those pulses burned at λ 0.82-1.01 with no misfire. But that proves little: below its linear range the bench's injector only gets
5 % scatter, and a real one also changes slope.

**Production practice**
* **Ford** publishes two slopes, the fuel mass where they meet, an offset by voltage, pressure multipliers and a "minimum repeatable fuel pulsewidth" [10, full].
  The 39 lb/h injector flows 22 % more per ms below 6.9 mg; the 60 lb/h one 5 % more, below 15 mg. **A warm idle charge needs about 4-9 mg, so idling below the
  corner is normal**, not a fault.
* **GM** adds time to pulses below a limit (*short pulse adder*), then applies a minimum, with a default pulse below it [11, part]. Its offset is a table of voltage and manifold pressure.
* Flow follows √ΔP: Ford's slope multipliers match it for the 60 lb/h part, and within 5 % for the 39 lb/h one.

**Proposal**
1. **Bench first:** a second slope below the corner, with its own spread between parts. Otherwise we would be tuning to our own assumption.
2. **One curve, open time by fuel mass**, at reference pressure. Ford's numbers and GM's adder can both be converted to it.
3. **Dead time as a table** of voltage and pressure, in place of a curve and one slope.
4. **Below the shortest repeatable pulse:** ask for more air first (`burnable_pct`). If that is not enough, give the shortest pulse if the charge still burns
   (λ above 0.75), else none. No cylinder cut is needed.
5. **The check** then fails on a pulse below the *repeatable minimum*, and a new one on the mixture error short pulses cause. The present check flags normal use.

## 4. Half-warm stalls

**What a lambda sensor cannot do.** Ford measured on a large V8 at 700 rpm in neutral a delay of 0.45 s and then a lag of 0.59 s [12, part]. Our
engines reach their lowest speed about 0.3 s after the fuel returns (one run measured). Feedback arrives after the stall. **My earlier statement that closed-loop fuelling would solve this was
too simple.**

**What the usual remedies do here** (*bench*, on top of the new rule, 108 runs):

| | Went wrong | Stalled |
|---|---|---|
| New rule alone (60 %) | 6 | 2 |
| Twice the idle torque reserve | 11 | 4 |
| No delay before the cut | 7 | 2 |
| Closing over 0.8 s (with the wall at 50 %, which alone gives 7 and 2) | 10 | 3 |

**More reserve and a slower dashpot make it worse.** The likely reason, not yet checked: both add air for an engine whose *mixture* is wrong, and more air means more unknown wall fuel. We already react to the
rate at which the speed falls, in idle's look ahead and in the fuel's return.

**What is left**
1. The new rule: 11 to 6. Both remaining stalls are the LS1 at 50 °C, one at each extreme.
2. **Learn the wall.** Motorola identified the film figures on line from the exhaust sensor [13, extract]. After a throttle change the λ error shows whether the wall gave more or less than believed. Two learned
   scales, on X and on τ, updated over many events. This makes the *next* lift better, which is all feedback can do here.
3. **Two trims, kept apart from it.** *Fast:* bounded, steady running, frozen while cut, changing or cold. *Learned:* a coarse table by speed and load, moved slowly by the fast one. It repairs air and injector
   errors. It must never absorb wall errors, or a lift would spoil steady running.
4. **Doubt our own spread.** "Dries in half to double the time" is my estimate. A measured engine may be far closer, or not. This is the first thing to measure on a real one.

## 5. Hot restarts

**Is the raw air sensor the cause?** Partly. A soaked sensor reads hot, so the ECU believes in thinner air and fuels lean. But 70 °C read for a true 45 °C is only 7 %. **Vapour in the rail and injectors is worse:** Bosch
reports λ up to 1.5, for about a minute [14, part].

We do not use the raw reading: charge temperature is a blend of coolant and intake air, as in rusEFI and Emtron [15, extract]. But the bench tune has the share fixed at 0.2, because the bench warms its air by a
fixed amount. The table exists and has never been tested.

**Firmware**
* **Charge temperature:** the coolant's share falls with air flow (table exists). New: a lag for the sensor, so that it is believed as air passes it.
* **Hot-restart extra:** by an estimate of injector temperature, fading as cool fuel arrives. GM estimates it from the temperatures at shutdown and an exponential fall over the time off [16, part]; Bosch detects a
  hot start by the air sensor reading over 12 °C more than at shutdown [14]. Take Bosch's test first: it needs only two temperatures kept from shutdown. GM's needs a clock that runs with the key off.
* It is separate from the after-start extra, which is for cold walls and is fixed by *coolant* temperature. A hot engine must not get both.

**The bench needs:** engine, bay, rail and sensor temperatures that drift together after key-off; air warmed by port temperature *and* flow; a sensor that lags; vapour in place of some injected fuel, by injector temperature
and pressure; key-off and restart in one run; port films that dry meanwhile. The vapour figures will be estimates.

## 6. Settings

**Not everything has to wait.** Settings have permanent names, so *adding* one later is cheap by design. What hurts is changing the *shape or meaning* of one that tunes already hold. There are four of those:

| Setting | Now | Becomes |
|---|---|---|
| `film.most_from_wall` | curve, share of a charge | `film.sure_share` curve, 0-1 by wall °C; `film.leanest` λ |
| `injector.min_ms`, straight-line flow | scalar | `injector.open_ms` curve by mg; `injector.min_pulse_ms` |
| `injector.dead_ms`, `dead_ms_per_bar` | curve and slope | `injector.dead_ms` table, V × bar |
| `film.stick`, `film.dry_s` | curves by wall °C | the same, times `film.stick_load`, `film.dry_load`: tables, rpm × kPa, **all 1.0** until measured |

New ones:

| Setting | Type | Unit |
|---|---|---|
| `burnable.least_air` | table, rpm × coolant | % torque |
| `overrun.return_step_s`, `overrun.return_step_pedal_s` | scalars | s; start at 0.1 and 0.03 [8] |
| `overrun.cylinders_per_step` | scalar | count |
| `charge.sensor_lag_s` | curve by air flow | s |
| `hot_restart.air_rise_c`, `.coolant_min_c` | scalars | °C; start at 12 [14] and 75 [17] |
| `hot_restart.extra`, `.fade_s` | curve by injector °C, scalar | multiplier, s |
| `trim.delay_s`, `trim.lag_s` | tables, rpm × kPa | s |
| `trim.gain`, `trim.most`, `trim.learn_rate` | scalars | 1/s, %, 1/s |
| `trim.from_coolant_c`, `trim.settled_s` | scalars | °C, s |
| *learned, not tuned:* `learned.fuel`; `learned.film_stick`, `learned.film_dry` | table rpm × kPa; two scalars | multiplier |

Unchanged: `ve`, `lambda`, `coolant_share`, `crank`, `after_start`, `warm_up`, `film.rise_c/rise_s`, `injector.flow/ref_bar/rail_bar/max_duty`. **Learned values are stored apart from the tune**, so that a burn never freezes them in.

## 7. Order

1. **The wall rule**, `burnable_pct`, then the full suite, sabotage and margins. Then `overrun-cut` can merge.
2. **Injector:** bench slope, then the curve, dead-time table and checks.
3. **Return in steps:** `cut` in place of `no_fuel`.
4. **Heat soak:** bench, then charge temperature and hot restart.
5. **`cal`: settings, storage, tuning link.** All shapes are now settled.
6. **Closed loop:** fast trim, learned trim, then the learned wall.
7. **Throttle monitor.** Still before any electronic throttle runs a real engine.
8. **Microcontroller and board.**

`cal` comes before closed loop because learned values need its storage. Closed loop only *adds* settings.

**Done means**, for steps 1 to 4: no rich misfire on a snapped-shut throttle with typical parts; no stall in the 108 runs that typical parts would not also give, or the exception explained; no single torque step above one cylinder's in gear;
a restart after 10, 30 and 60 minutes hot, on all engines and corners.

## 8. What this review could not settle

* Aquino's and Hendricks' papers were not available in full, nor any measured table of τ against manifold pressure that could be used.
* No full description of a production dashpot calibration, or of fast and learned trim conditions, was found; section 4 point 3 is general practice, from memory.
* Patents show what was thought worth protecting, not what was shipped.

## Sources

1. Aquino, SAE 810494 [extract]. https://saemobilus.sae.org/content/810494
2. Hendricks and Sorenson, 1990 [extract]. https://orbit.dtu.dk/en/publications/mean-value-si-engine-model-for-control-studies/
3. Spiegel, thesis, Ohio State, 2013 [part]. https://kb.osu.edu/server/api/core/bitstreams/193a43eb-001a-5bf6-9ff6-6d5f9d2b42d4/content
4. HP Academy, acceleration enrichment [extract]. https://www.hpacademy.com/previous-webinars/038-configuring-and-tuning-acceleration-enrichment-on-a-link-g4/
5. Nissan, US 4,592,322 [part]. https://patents.google.com/patent/US4592322A/en
6. HP Tuners, GM idle airflow [the throttle follower section]. https://www.hptuners.eu/help/vcm_editor_parameters_gm_eng_idle_airflow.htm
7. Denso, US 8,942,909 [part]. https://patents.google.com/patent/US8942909B2/en
8. General Motors, US 5,119,781 [part]. https://patents.google.com/patent/US5119781A/en
9. HP Tuners, GM fuel cutoff [most of it]. https://www.hptuners.eu/help/vcm_editor_parameters_gm_eng_fuel_cutoff.htm
10. Ford Performance, injector sheets [full]. https://performanceparts.ford.com/parts/ics/m-9593-m39.pdf , https://performanceparts.ford.com/parts/ics/m-9593-lu60.pdf
11. HP Tuners, GM fuel control [the injector section]. https://www.hptuners.eu/help/vcm_editor_parameters_gm_eng_fuel_general.htm
12. Jankovic and Magner, ACC 2011 [part]. https://skoge.folk.ntnu.no/prost/proceedings/acc11/data/papers/0169.pdf
13. Motorola, US 5,690,087 [extract]. https://patents.google.com/patent/US5690087A/en
14. Bosch, US 5,476,085 [part]. https://patents.google.com/patent/US5476085A/en
15. rusEFI, https://wiki.rusefi.com/Speed-Density/ and Emtron, https://docs.emtronaustralia.com.au/engine-management/tuning/fuel/charge-temperature-estimate/index.html [extracts; ideas only]
16. General Motors, US 6,877,486 [part; its equation came from a summary]. https://patents.google.com/patent/US6877486B2/en
17. General Motors of Canada, US 5,179,925 [part; about alcohol blends]. https://patents.google.com/patent/US5179925A/en
