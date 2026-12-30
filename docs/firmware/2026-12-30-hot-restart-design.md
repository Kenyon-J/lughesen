# Firmware core: hot restarts: design

Date: 2026-12-30. `crates/core/src/heat.rs`, used by `control.rs`. Step 4 of the [fuelling review](2026-12-30-fuelling-architecture.md#5-hot-restarts).
What a stand does to an engine, and how the bench imitates it, is in the [heat soak design](../bench/2026-12-30-heat-soak-design.md).

After a stand two things are not what they seem: the **air sensor** is hotter than the air, and the **injectors** are hot enough for the fuel to boil in them, so a
pulse gives less than it should. Both are errors in what the firmware *believes*, so they are put right in JUDGE and in the injector's sum. Nothing is asked of the arbiter, and nothing is
"enriched".

## 1. How hot

The injectors creep towards the coolant's temperature while the engine stands:

    injectors  = coolant − (coolant − injectors at shut-off) · left
    left       = exp(−time stood / injector_stand_s)

This is GM's way [2]. It needs a clock that runs with the key off (`WallClock` in `crates/hal`): the processor's real-time clock, with a supply of its own.

**Without the clock** (none fitted, or its supply was lost) the air sensor stands in, because it creeps the same way, only faster:

    way        = (sensor now − sensor at shut-off) / (coolant − sensor at shut-off)        how far the sensor has come, 0 to 1
    left       = (1 − way) ^ injector_pace

With exponentials the time cancels out, and `injector_pace` is the ratio of the two time constants. This is exact only if the sensor soaks towards the *coolant's* temperature, as one in the manifold about does. One in
a pipe may only reach that of the air under the bonnet, and then much of the correction is lost (section 3). So it is second best. Bosch's test, 12 °C more than at shut-off [1], also uses the sensor, but says only yes or no.

Four values must survive the key being off: the temperatures of air, air sensor and injectors, and the time (`AtShutOff`). `Pipeline::at_shut_off` gives them and `PipelineConfig::kept` takes them back.
**Storing them is step 5.** Until then the bench hands them over. A stop with the power still on needs no storage, and works.

## 2. What is done with it

* **Air:** the sensor's reading less the heat it still holds. That fades with the *air* that has passed, so an engine that works hard trusts its sensor sooner. The result is never colder than the air at shut-off
  unless the sensor itself says so. Otherwise a sensor that fails meanwhile, and is replaced by a fixed 25 °C, would become −20.
* **Fuel:** the pulse is made longer by `flow(usual temperature) / flow(injector temperature)`. The temperature goes back to usual with the *fuel* that has been injected.
  **With a return line** the pump sends its whole flow past the injectors, so there it goes by the time the pump has run (`return_s`). The firmware does not switch the pump yet, and takes it to run while the engine turns.

**No double extra.** The after-start extra is for cold walls and belongs to the coolant's temperature. This one only gets the asked-for fuel through a hot injector. The port walls' account, too, is told what really arrives.

| Setting (`heat`; none: no correction) | Meaning | Base tune |
|---|---|---|
| `hot_from_c` | a start with colder coolant is not a hot one | 60 °C (GM uses 75 [3]) |
| `coolant_share` | injectors of a running engine, from the air towards the coolant | 0.36 [2] |
| `injector_stand_s` | time in which standing injectors come all but a third of the way to the coolant | 1200 s [2] |
| `injector_pace` | for lack of a clock: how fast injectors warm, against the sensor | 0.45, estimate |
| `return_s` | with a return line: pump time that takes away all but a third of the extra heat | 30 s, estimate |
| `sensor_air_g`, `injector_fuel_g` | air and fuel that take away all but a third of the extra heat | 300 g, 87 g, estimates |
| `flow` | curve: fuel through an injector by its temperature, against cold | from the bench's typical petrol, estimate |

These replace the review's `charge.sensor_lag_s` and `hot_restart.*`. All but `hot_from_c` and `coolant_share` are to be measured on a real engine: log λ over a hot restart.

## 3. Results

*Bench.* Shut off at 90 °C in 25 °C air, 30 minutes, then a start and idle. Three engines.

| | Not corrected | Corrected |
|---|---|---|
| Typical parts, λ at 5–10 s | 1.12–1.13 | 0.93–0.94 |
| Worst parts for this (`max`), λ at 5–10 s | 1.34 | 1.08–1.10 |
| the same, lean misfires | 11–15 | none |

* **After 0, 3, 10, 20, 30 and 60 minutes, all engines and corners:** all start and idle, λ 0.92–1.10 from the fifth second on, no lean misfire. (Two hours: typical parts only, because the coolant is then at 40 to 60 °C, where walls unlike the tune's
  flood any start.)
* **Full throttle 6 s after the start:** typical parts 0.89–0.92, for a table that asks for 0.88. The corners: 0.81–0.84 and 1.09–1.10, single charges up to 1.23.
* **An air sensor that gets only half as warm,** typical parts: 0.92–0.93 with the clock, as before; 0.97–0.98 without it.
* **With a return line:** typical parts 0.93–0.94 at first and 0.97–0.98 after a minute; the corners 0.95–0.96 and 1.15–1.16 at first, 1.01–1.03 after a minute. One lean misfire, among the first charges of the `max` LS1.
* **Shut off again and restarted at once:** the same λ within 0.03. **Air sensor lost on the way:** within 0.02.
* **Each property of the stand pushed to three times its estimated spread,** 30 minutes, typical parts otherwise: λ 0.88–1.10, no misfire.

## 4. Limits

* **Typical parts end up 5 to 7 % rich** for a while. About 3 % is the hot manifold, which really does warm the air; the firmware leaves that out. Rich is the side to err on: it burns.
* **The `min` corner floods 5 to 10 charges in the run-up,** where the same engine not having stood floods none to two. Fuel that boils less than expected is then too much. The engines start all the same.
* **Winter petrol in the hottest injectors stays lean at full load.** No fixed curve suits all petrol: the lean and the rich corner are both missed by about as much. This is for closed loop (step 6).
* **`coolant_share` by air flow is still untested.** The bench's manifold warms its air by a fixed amount except after a stand.
* It is the coolant sensor that says whether an engine is hot. If that has failed, its fixed value decides.

## Sources

Patents read through machine summaries of their pages.

1. Bosch, US 5,476,085: hot start when intake air has risen by "for example, 12° C" since switch-off; λ beyond 1.5 without a correction. <https://patents.google.com/patent/US5476085A/en>
2. GM, US 6,877,486: injector temperature after a stand and while running. <https://patents.google.com/patent/US6877486B2/en>
3. GM Canada, US 5,179,925: hot restart above 75 °C coolant, its factor in place of the after-start one. <https://patents.google.com/patent/US5179925A/en>
