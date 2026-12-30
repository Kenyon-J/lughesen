# Fuelling architecture: review and proposal

Date: 2026-12-30. **Approved; steps 1 to 3 are built, the rest is not.** It covers six weak spots found on the bench, what the literature and production
practice say, and what we should do. Figures marked *bench* were measured for this review. Those for rules that do not exist yet come from
throw-away prototypes, which have not been through the full test suite. The rule first proposed in section 1 did not survive its tests; what replaced it, and why,
is told there. Step 2 has [a design of its own](2026-12-30-injector-design.md), which corrects sections 1 and 3 in three places.

Sources are marked **[full]** read whole, **[part]** partly read, **[extract]** abstract or search extract only.

## Summary

| # | Symptom | Cause | Remedy |
|---|---|---|---|
| 1 | 40-70 misfires as the throttle snaps shut | **Our own limit** on how much fuel the wall is trusted to give: we kept injecting into flooded ports | A better rule for doubting the wall. **Built:** 0 misfires, warm |
| 2 | Torque step as the fuel returns | All cylinders at once. Spark is already late and the walls already compensated | Return cylinders in steps. **Built** |
| 3 | 37 `injector_small_pulse` failures | The firmware assumes a straight-line injector; the bench only adds scatter, so it cannot test a cure | A curve for short pulses, on the bench first. **Built** |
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

**The rule first proposed was wrong.** It took a fixed share of the wall's fuel as certain and injected for the rest. That cured the misfires. But an engine running
steadily gets back from its walls all that it gives them, whatever the wall's figures are, so there is nothing to doubt there. The first rule doubted it all the same, and
ran engines rich for good: at −20 °C λ fell from 0.87 to 0.66, at 20 °C from 0.92 to 0.77. An existing test caught it.

**The rule as built: two walls.** What is uncertain is how *fast* the wall dries, and that matters only after a change. So the firmware keeps a second estimate of each wall. It gets the
same injections and dries several times faster. In steady running the two agree, and the mixture is left alone. After a change they part, and the charge must burn with either:

    inject for the larger of:   want           from the expected wall
                                want / 1.1     from the fast wall: no leaner than λ 1.1 if it did dry faster,
                                               but never so much that λ is under 0.7 if it did not
    and never less than nothing

**Its settings** are part of the tune, checked when it is loaded, and meant for `cal`. None is a constant in the code:

| Setting | Meaning | Base tune |
|---|---|---|
| `film.may_dry_faster` | how many times faster, by wall temperature | 6 warm, 1.25 cold |
| `film.leanest` | λ allowed if the wall did dry that fast | 1.1 |
| `film.richest` | λ allowed if it did not | 0.7 |

**Why the first rule was so sensitive.** A charge burns from about λ 0.6 to 1.6. Say it trusts the wall for a share *p* and the wall gives a share *r* of what was
expected. If the estimate is right, the richest charge has λ = *p*; if not, the leanest has *p / r*. Both must burn, so 0.6 < *p* < 1.6 *r*. For a wall giving half, that leaves 0.6 to 0.8,
and less with any margin. The window came from combustion and from the uncertainty, not from a quirk of the bench. But *one number* had to serve both ends. The new rule states each limit by itself.

**Is it fitted to our guesses about the wall?** Two sweeps: 108 free revs on walls inside the range it was tuned on, and 36 on walls outside it, never used for tuning. The first rows
use one factor at all temperatures.

| *Bench* | Inside: went wrong / stalled | Outside: went wrong / stalled |
|---|---|---|
| Before | 11 / 4 | 16 / 11 |
| Wall trusted completely | 15 / 4 | 16 / 10 |
| Two walls, 1.5 times faster | 11 / 4 | 14 / 7 |
| 2 / 3 / 4 / 6 times | 9 / 9 / 8 / 6, one stall each | 12 / 11 / 11 / 12, 5-7 stalls |
| 3 times, leanest 1.05 / 1.1 / 1.2 | 4 / 7 / 9, 1-2 stalls | 12 / 12 / 11, 7 stalls |
| 3 times, richest 0.70 / 0.75 / 0.80 | 6 / 9 / 8, 0-1 stalls | 12 / 11 / 13, 5-7 stalls |
| Less doubt when cold, 3 / 4 / 6 times warm, leanest 1.1, richest 0.7 | 3 / 3 / **2, no stalls** | 13 / 13 / **13, 7 stalls** |

Every setting from 2 to 6 times beats what was there, so no single value carries it. The benefit is large inside the assumed range and **modest outside it**: nearly all that still fails there is at 35 °C.

**Where it reaches its limit.**
* `richest` cannot go far. With less doubt when cold, 0.65 brings rich misfires back on the LS1, and from 0.8 half-warm engines stall more (0.85: 6 went wrong, 2 stalled).
* Cold walls get little doubt, because fuel added in doubt sticks and keeps them flooded: with 3 times at every temperature the LS1 took 5 s longer to settle at 20 °C.
* **At 20 °C a snapped-shut throttle still floods:** 41 to 134 rich misfires from 4500 rpm, typical parts, none at 50 °C. The injectors are shut for most of them (checked: no injection from
  0.3 s after the lift on), so the walls alone are too much. Only more air, or shutting the throttle more slowly, helps there: the air floor below. *Step 2:* none are left.
* **From 5800 rpm** the LS1 still misfires 34 times, warm, typical parts, and engines whose walls hold the most 56 to 221 times.
* **The LS1 with the least friction** dips to 85-94 % of idle speed when it is revved and let go, depending on the moment. The old rule gave 77-91 %, and its test passed by the luck of one moment.
  The test now tries 16.

**What production adds: an air floor.** Nissan slows the last part of the closing, naming over-rich mixture and misfire as the reason
[5, part]. GM's *throttle follower* lets air decay by a rate and a delay, by road speed [6, part]. Denso keeps air above a computed
"normal combustion lower limit" while decelerating [7, part; its concern is exhaust gas recirculation]. The Denso form suits us best, because it is a
fact and not a timer. We have two pieces of it already: `wet_pct` and idle's constant `LEAST_CHARGE`. **Merge them into one fact, `burnable_pct`**: the
least torque whose air burns, given wall fuel, the shortest pulse and exhaust gas left in the cylinder. Idle asks for it as its floor. It moves to step 2, because it needs the shortest pulse from there.

**Built in step 2, but not merged:** the fact covers wall fuel alone. The shortest pulse and exhaust gas did not belong in it: see
[why](2026-12-30-injector-design.md#two-things-the-review-had-wrong).

## 2. Fuel return

*Bench:* the LS1 at 20 °C goes from −56 to +6 Nm within 0.1 s. The 56 Nm reported earlier was the change between averages before and after.

| Usual remedy | Verdict |
|---|---|
| **Cylinders in steps** | **Adopt.** GM returned them one by one, 100 ms apart with the foot off and 30 ms with it on, two at a time suggested for six and eight cylinders [8, part]. Later GM controllers also cut "progressively" [9, part]. On the LS1 it makes one step of 62 Nm into eight of about 8 |
| **Late spark, ramped back** | **Already there.** Idle holds a torque reserve, so the first charge fires at 10° BTDC. Our late-spark curve ends at 75 % of the torque, so little is left to gain. GM ramps spark into and out of the cut [9]; [8] avoids it because of hydrocarbons. Add a ramp on *entry* only if a driveline shows the need |
| **Pre-wetting the walls** | **Already there.** The film estimate dries out and the first injections make up for it: λ 1.03 on the LS1's first charge. A fixed extra on top would count it twice |

**In the arbiter, with no way round it.** `no_fuel: bool` becomes `cut: f32`, the share of cylinders without fuel. The deepest request wins and DECIDE picks the cylinders. This
is the "depth of cut" row the architecture already has, and rev limit, launch and traction will need it. Idle stays unaware of it.

**The catch.** Eight steps of 100 ms take 0.8 s, and an engine falling freely gets from the return speed to its lowest in about 0.27 s (*bench*, one run: the Ford at 50 °C). So the steps
are paced to finish before the predicted speed reaches idle: slow in gear, all at once in neutral. This needs no gear sensor.

**Built in step 3**, with the clock and the speed in one rule: [design and figures](2026-12-29-overrun-design.md#3-back-a-cylinder-at-a-time). The settings became times for the whole return, since a feature does
not know the number of cylinders. Shutting off in steps was tried as well, and floods wet ports.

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
*As built:* a pulse too small to give is rounded to the nearest of none and the shortest; no more air is asked for its sake.

5. **The check** then fails on a pulse below the *repeatable minimum*, and a new one on the mixture error short pulses cause. The present check flags normal use.

## 4. Half-warm stalls

**What a lambda sensor cannot do.** Ford measured on a large V8 at 700 rpm in neutral a delay of 0.45 s and then a lag of 0.59 s [12, part]. Our
engines reach their lowest speed about 0.3 s after the fuel returns (one run measured). Feedback arrives after the stall. **My earlier statement that closed-loop fuelling would solve this was
too simple.**

**What the usual remedies do here** (*bench*, on top of the rule *first proposed*, 108 runs; not repeated with the one built):

| | Went wrong | Stalled |
|---|---|---|
| First rule alone (60 %) | 6 | 2 |
| Twice the idle torque reserve | 11 | 4 |
| No delay before the cut | 7 | 2 |
| Closing over 0.8 s (with the wall at 50 %, which alone gives 7 and 2) | 10 | 3 |

**More reserve and a slower dashpot make it worse.** The likely reason, not yet checked: both add air for an engine whose *mixture* is wrong, and more air means more unknown wall fuel. We already react to the
rate at which the speed falls, in idle's look ahead and in the fuel's return.

**What is left**
1. The rule as built: 11 to 2, and none of them stalls. Both are the LS1 at 50 °C, one at each extreme. *Step 3:* the sweep tries one moment of letting go; at 12 of 20 moments the one with the most wall fuel does stall.
2. **Learn the wall.** Motorola identified the film figures on line from the exhaust sensor [13, extract]. After a throttle change the λ error shows whether the wall gave more or less than believed. Two learned
   scales, on X and on τ, updated over many events. This makes the *next* lift better, which is all feedback can do here.
3. **Two trims, kept apart from it.** *Fast:* bounded, steady running, frozen while cut, changing or cold. *Learned:* a coarse table by speed and load, moved slowly by the fast one. It repairs air and injector
   errors. It must never absorb wall errors, or a lift would spoil steady running.
4. **Doubt our own spread.** "Dries in half to double the time" is my estimate. A measured engine may be far closer, or not. This is the first thing to measure on a real one.

## 5. Hot restarts

*Built: [bench](../bench/2026-12-30-heat-soak-design.md), [firmware](2026-12-30-hot-restart-design.md). One change to the plan below: the stand is timed by a clock, as GM does it, with the air sensor for lack of one; and the
pulse is corrected for the injectors' temperature. There is no extra to add twice.*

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
| `film.most_from_wall` | curve, share of a charge | **done:** `film.may_dry_faster` curve by wall °C; `film.leanest`, `film.richest` λ |
| `injector.min_ms`, straight-line flow | scalar | **done:** `injector.open_ms` curve by mg; `injector.shortest_ms` |
| `injector.dead_ms`, `dead_ms_per_bar` | curve and slope | **done:** `injector.dead_ms` table, V × bar |
| `film.stick`, `film.dry_s` | curves by wall °C | the same, times `film.stick_load`, `film.dry_load`: tables, rpm × kPa, **all 1.0** until measured |

Four more changed shape, or came in, before the settings freeze:

| Setting | Was | Is |
|---|---|---|
| `inj_end_btdc_deg` | one angle | curve by rpm; the base tune keeps 400° at every speed until an engine is measured |
| `idle.start_pct` | one share | curve by coolant °C; the base tune keeps 10 % at every temperature |
| `banks` | not there | bank of each firing position, 0 or 1. A cut takes from both alike |
| `full_kpa` | a constant, 101.3 | scalar: the manifold pressure of full torque. More than the air's for a blown engine |

**Checked and left as they are:**

* **`late_spark` stays one curve,** but is now reckoned from the spark of best torque, which has a table of its own ([settings](2026-12-30-settings-design.md#4-the-spark-of-best-torque)). On the bench, 15° and 25° later than the best spark leave 93–98 % and 82–90 % of the work of the charge, on three engines, at 900 to 5500 rpm, at part throttle and full. So
  one curve is within some 5 % everywhere. This is the bench's burn model, not a measured engine.
* **Boost** needs no other shape. The tables have their own pressure axes, the map estimate goes to 500 kPa, and torque in % is a share of `full_kpa`. Boost *control* and its limits would be a new feature with new settings.
* **Battery dips while cranking.** The dead time of a pulse is reckoned with the battery as it is just before. With the battery swinging by 1 V either way at each compression (the bench otherwise has none), cranking pulses were
  within 3.5 % of the fuel they were meant to give; with 2 V either way, within 4 %. Nothing to correct.

New ones:

| Setting | Type | Unit |
|---|---|---|
| **done:** `richest` | scalar | λ |
| **done:** `idle.least_charge` | scalar | share of idle's charge |
| **done:** `least_air.most_pct` | curve by coolant | % torque |
| **done:** `overrun.coasting_s`, `overrun.pressed_s` | scalars | s for all cylinders; start at 0.1 and 0.03 each [8] |
| **done:** `overrun.within_rpm` | scalar | rpm |
| **done:** `heat.hot_from_c`, `.coolant_share`, `.injector_stand_s`, `.injector_pace`, `.return_s` | scalars | °C, share, s, ratio, s |
| **done:** `heat.sensor_air_g`, `.injector_fuel_g` | scalars | g |
| **done:** `heat.flow` | curve by injector °C | share of cold flow |
| `trim.delay_s`, `trim.lag_s` | tables, rpm × kPa | s |
| `trim.gain`, `trim.most`, `trim.learn_rate` | scalars | 1/s, %, 1/s |
| `trim.from_coolant_c`, `trim.settled_s` | scalars | °C, s |
| *learned, not tuned:* `learned.fuel`; `learned.film_stick`, `learned.film_dry` | table rpm × kPa; two scalars | multiplier |

Unchanged: `ve`, `lambda`, `coolant_share`, `crank`, `after_start`, `warm_up`, `film.rise_c/rise_s`, `injector.flow/ref_bar/rail_bar/max_duty`. **Learned values are stored apart from the tune**, so that a burn never freezes them in.

## 7. Order

1. **The wall rule**, then the full suite, sabotage and margins. *Built.* Then `overrun-cut` can merge.
2. **Injector:** bench slope, then the curve, dead-time table and checks; `burnable_pct`. *Built.*
3. **Return in steps:** `cut` in place of `no_fuel`, decided by the arbiter like any other request. *Built.*
4. **Heat soak:** bench, then charge temperature and hot restart. *Built.*
5. **`cal`: settings, storage, tuning link.** All shapes are now settled, and the last ones changed before the freeze are in section 6.
6. **Closed loop:** fast trim, learned trim, then the learned wall.
7. **Throttle monitor.** Still before any electronic throttle runs a real engine. **It must allow for the least air,** which can hold up torque after the foot comes off: 268 Nm half a second later on the LS1 at 20 °C ([injector design](2026-12-30-injector-design.md), section 3). So: how much push, for how long, is acceptable is decided here, and the monitor's limit and `least_air.most_pct` are set together. It must also bound the throttle of an engine that is starting or standing: where the air pressure is low, or measured too low, idle's wish for a start
   cannot be met and the throttle goes fully open (70 kPa: from 70 % torque).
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
