# Firmware core: spark and injection scheduling (S4b) — design

Date: 2026-12-29. `crates/core/src/scheduler.rs`, on top of the crank decoder. Sequential injection and one coil per
cylinder. Wasted spark and batch injection (crank position without the cam) are later items.

## 1. Predicting when an angle comes

Bench data: cranking from rest, three engines, eight gap positions, 36-1 wheel, from the second revolution on. Error of
the predicted angle, 99th percentile / worst, in degrees, by how long before the event the prediction is made:

| From | Under 1 tooth | 1–2 teeth | 3–4 teeth |
|---|---|---|---|
| the last tooth period | 1.69 / 5.06 | 5.28 / 10.53 | 16.1 / 23.6 |
| the last period and its trend | 1.46 / 5.50 | 5.89 / 15.8 | 28.3 / 51.5 |
| the same angles one firing interval earlier | 0.56 / 1.44 | 0.86 / 2.49 | 1.61 / 4.75 |
| **the same teeth one revolution earlier** | **0.07 / 0.29** | **0.22 / 0.63** | **0.64 / 1.42** |
| the same teeth one cycle earlier | 0.71 / 2.18 | 2.20 / 4.68 | 6.48 / 12.8 |

The table measures at the teeth and takes straight lines between them. Speed also changes inside a tooth and above all
inside the gap, so the prediction runs a cubic through the old tooth times (slopes from the neighbouring intervals). §6
judges the whole chain against the engine's true angle.

**Decision.** Take the time the same stretch of teeth took one revolution earlier, and correct it for the speed change
since. The correction carries over the difference of the squared speeds, not their ratio: compression and friction take
about the same energy at any speed, so ripple shrinks as the engine speeds up. That matters when it first fires. The plain
ratio is the fallback when the energy reckoning says "about to stall" or is more than a factor of two from the ratio. Every even-firing four-stroke repeats its compressions each revolution, and comparing a tooth with itself
also cancels wheel errors. The decoder syncs after one full revolution, so the history is there from the first position.
Without it (or with an implausible scale, outside 1/4..4) the last tooth period is used. Odd-fire engines whose
compressions do not repeat each revolution would need the previous cycle; not supported yet.

## 2. Events

* **Spark** is timed by angle, **dwell** by time. Charging starts at predicted spark time minus dwell, armed at the last
  tooth before it. From then on the spark is always pending, and every tooth predicts it again until it fires. If a tooth
  shows that the spark angle has already gone by, it fires at once.
* **Injection** ends at an angle and lasts a time; one per cylinder and cycle (changed with the tables, see
  2026-12-29-tables-design.md §4).
* A constant command-to-coil delay is taken off both ignition edges.
* Each event happens once per cycle, even when the plan moves across it.

## 3. Timer slots

The MCU has fewer compare slots (6) than outputs with pending events (up to 16). Every output keeps its next edge in
software; the earliest edges are held in the slots, and each compare interrupt loads the next one. An edge already due is
written directly.

The scheduler picks the slot. A slot stays taken until its edge is withdrawn for certain or its interrupt has been heard of;
an edge that fires while it is being moved counts as fired. An injection that starts in that instant ends with the moved
plan, so its length is off by the move, one tooth's correction. Why: section 3 of the architecture design.

## 4. When things go wrong

* Position withheld (tooth count in doubt): nothing new is armed, what is armed keeps its last prediction.
* Sync lost or engine stopped: pulses not yet started are dropped; a charging coil fires at its predicted time and an
  open injector closes at its planned time. No output can stay on.
* Dwell is capped at `max_dwell`, and a spark that would get less than `min_dwell` is not attempted.
* An injection is capped at `max_duty` of the cycle.

## 5. Tests

Unit tests against a small timer model with six slots (ripple, slot shortage, sync loss at every tooth, plan changes) and
against one where every call takes time and edges fire in the middle of the work,
and on the bench: starts from rest on all engines with `spark_angle`, `ignition_dwell`, `scheduling` and
`crank_position` judged, and the full existing suite with the fixture running on this scheduler.

## 6. Result (2026-12-29)

Every spark against the engine's true angle, 36 starts from rest (BOB, LS1, BP4W, 12 gap positions, 36-1), 4 s each,
fixed 5 ms injection (fires from cranking, then runs very rich and surges):

| Prediction | Sparks | More than 0.5° out | 99 % within (worst engine) |
|---|---|---|---|
| last tooth (old fixture) | 4688 | 171 | 1.22° |
| previous revolution, by speed ratio | 4726 | 22 | 0.78° |
| **previous revolution, by energy** | 4733 | **1** | **0.12°** |

The one is a spark at 40 rpm as the LS1 stalls. *Measured again after the bench's burn model changed the same day* (engine
design, section 12): the LS1 surges harder on this far too rich mixture, and 5 of 5800 sparks are more than 0.5° out, at most 0.69°,
99 % within 0.22°. The scheduler is the same. A test judges sparks inside the tooth gap at 1°, for the reason below.

 Starter-only cranking: all 288 starts of the decoder design pass
`ignition_dwell`, `scheduling` and `injector_pulse`, and `spark_angle` at 0.5°, with one exception: on the wheels with a
30° gap (24-1, 36-2), a spark that falls inside the gap can be more than 0.5° out, though under 1°, and is judged at 1°. No tooth passes there
to correct the prediction. Place a gap away from the last 40° before any TDC. The fixture's plan is fixed; dwell by battery
voltage and fuel by load come with the tables.
