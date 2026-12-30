# Firmware core: injector and least air: design

Date: 2026-12-30. `crates/core/src/injector.rs` and `crates/core/src/features/least_air.rs`; the arbiter's new row is in `request.rs`.
Step 2 of the [fuelling review](2026-12-30-fuelling-architecture.md#7-order), whose sections 1 and 3 say why.

Two questions, one at each end of a small charge: *how long must the injector open for this little fuel?* and *is there enough air to burn the
fuel that comes anyway?*

## 1. Open time is a curve

An injector is usually described by one flow and a dead time. Close to idle that is wrong: a short pulse flows **more** per
millisecond than a long one. Ford publishes two slopes, the fuel mass where they meet, a dead time by voltage, multipliers for pressure and a shortest repeatable
pulse [1, 2].

| Ford part | Low slope | High slope | They meet at | Shortest repeatable |
|---|---|---|---|---|
| M-9593-M39 | 6.145 mg/ms | 5.050 mg/ms | 6.9 mg | 0.696 ms |
| M-9593-LU60 | 7.962 mg/ms | 7.594 mg/ms | 15.3 mg | 1.391 ms |

A warm idle charge takes 4 to 9 mg, so idling happens on the low slope.

| Setting | Meaning |
|---|---|
| `injector.open_ms` | open time by fuel mass, at the reference pressure; from 0 at 0, and it must rise |
| `injector.flow_mg_ms` | flow beyond the end of that curve |
| `injector.dead_ms` | dead time, table of battery voltage and the pressure across the injector |
| `injector.shortest_ms` | shortest open time asked for |
| `injector.max_duty` | longest pulse, as a share of the engine cycle |
| `injector.ref_bar`, `rail_bar`, `pressure` | where it was measured, and what feeds it |

**A curve and not two slopes**, because Ford's figures and GM's adder for short pulses both convert to it, and a measured injector needs no fitting. More pressure
gives more fuel by its square root. Ford's own multipliers agree: exactly for the LU60, within 5 % for the M39.

**The published shortest pulse is time beyond the dead time.** Ford's sheet does not say so. But the M39's 0.696 ms is less than its dead time of 0.904 ms at 14 V, so it cannot be the whole pulse.

**What it cannot give, it comes nearest to:** none, the shortest or the longest. `pulse` returns the fuel it really gives, and that
is what the port walls' account is told.

**The base tune asks for pulses down to 0.4 ms,** shorter than the 0.7 ms the bench's injector repeats well. Below 0.7 ms the moment of opening on the bench varies
by 0.035 ms (standard deviation): 5 % of the fuel at 0.7 ms, 9 % at 0.4. Rounding a 0.4 ms pulse up to 0.7 ms adds 75 %. *Bench,* `bob_tables.toml`: 0.7 ms gives 25 rich misfires, 0.4 ms none. The scatter
is an estimate, so this one is worth measuring on a real injector.

## 2. Least air that burns

When a throttle snaps shut, fuel goes on coming off the port walls, injected or not. If the air falls faster than that fuel, the
charge is too rich to burn. The route is the same as for every other wish:

    fact      burnable_pct       least torque whose air burns the fuel coming off the walls, at lambda `richest` (0.75)
    request   least_air          asks for that much air, up to `least_air.most_pct`
              idle               asks for `idle.least_charge` (0.8) of its own charge: with less there is mostly exhaust gas
    decision  air at least       the highest wins, against torque + reserve
    act       throttle           follows the decision's air. There is no other way to the throttle

**It asks for air, not torque.** The arbiter holds the torque at what was wanted by firing late. The late spark can take away only
some 25 to 30 % of it, so what is left is felt as torque nobody asked for. That is why there is a limit, and why `lowest_pct`, the least torque there can be, is part of the
decision: the pedal starts from it, so that its first touch is not lost.

**`richest` must be below 1.** Counted at λ 1, the air for the fuel on the wall would be the air that wetted it, and the engine would feed itself. At 0.75 it dies away.

### Two things the review had wrong

* **One fact for three reasons.** The review wanted wall fuel, the shortest pulse and exhaust gas merged. Two did not belong:
  * *The shortest pulse.* A pulse can be left out; fuel on a wall cannot. Asking for air to burn the shortest pulse holds the throttle open, so that it is injected again. With the
    LU60, whose shortest pulse is more than a warm idle needs, the Ford raced to 5500 rpm at −20 °C (every part at its min).
  * *Exhaust gas.* As a table of its own it stood above the torque that idle had *learned*, and the first of the pedal did nothing. As a share of idle's own charge it follows what is learned.
* **Rounding up is not free.** See the 0.4 ms above.

**A trap that was there before.** Idle learns only within 300 rpm of its target, because further away somebody is probably driving. But the least air can hold an engine with little friction further up than
that: the Ford on M39 injectors, at its min corner and −20 °C, idled at 1800 rpm instead of 1280 and stayed there. So if the least air has held the engine above its target
for `idle.learn_after_s` (3 s; 5 s does the same), idle learns all the same. Without the wait it learnt from every car coasting in gear, and 7 of 108 free revs went wrong instead of 2.

## 3. The limit is a compromise

`least_air.most_pct` is 3 times idle's torque at each coolant temperature. *Bench:* throttle snapped shut from half and full pedal, 4500 and 5800 rpm,
0 and 20 °C, typical parts, 12 runs each:

| Limit, times idle's torque | Rich misfires from half pedal | from full pedal |
|---|---|---|
| no air floor | 1937 | 2231 |
| 2 | 624 | 1059 |
| 2.25 | 166 | 559 |
| 2.5 | 24 | 121 |
| 2.75 | 0 | 2 |
| **3** | **0** | **2** |

The last two are the Mazda at 0 °C and 5800 rpm, which was not burning before the lift either (section 5).

What it costs, held at 4500 rpm as a car in gear would hold it, foot off after full throttle:

| *Bench* | Torque before | 0.5 s after | 1.5 s | 2.5 s |
|---|---|---|---|---|
| LS1, 0 °C | 531 Nm | 367 | 234 | 160 |
| LS1, 20 °C | 295 Nm | 268 | 148 | 67 |
| LS1, 90 °C | 639 Nm | 92 | −30 | −30 |
| Ford, 20 °C | 304 Nm | 112 | 56 | 24 |
| Mazda, 20 °C | 88 Nm | 66 | 32 | 11 |

**Warm, nothing changes. Cold, an engine that has just been driven hard pushes on for seconds after the foot comes off.** Without the floor it would misfire instead, and its unburned
fuel would go into the exhaust. How much of that push is acceptable is a question for a car, brakes and all, not for this bench. The throttle
monitor (step 7) must know this limit too, and nobody should drive on it before then. Lowering `most_pct` trades push for misfires.

## 4. Results

Ford 2.9 BOB, GM LS1, Mazda BP-4W. 401 tests pass.

| *Bench* | Before | Now |
|---|---|---|
| λ at warm idle, typical parts, target 1, on the injector with two slopes | 0.84 | 1.000-1.004 |
| The same with every part at its min or max | not measured | 0.946-1.055 |
| Throttle snapped shut from full pedal, typical parts, 0 °C (4500 rpm) and 20 °C (both speeds): rich misfires per run | 132-289 | 0 |
| The same at 90 °C | 0 | 0 |
| Idle on Ford's M39 and LU60, −20, 20 and 90 °C, typical parts | - | within 1 rpm; λ 0.997-1.007 warm |
| Free revs on port walls inside the assumed range, 108, one moment each ([others do stall](2026-12-29-overrun-design.md#5-limits)): went wrong / stalled | 2 / 0 | 2 / 0 |
| The same on walls outside it, 36 | 13 / 7 | 13 / 7 |

**What did not pass, on purpose tried harder than the tests ask:**

* **Low slope ±0.05 between parts, on top of the other tolerances:** warm idle at the corners is λ 0.911 to 1.101 instead of 0.946 to 1.055, outside what the test allows.
  Everything else holds but one coasting run (λ 0.72). Closed-loop fuelling is the cure.
* **All idle and coasting tests on the Ford injectors**, which are larger than these engines need (300, 265 and 380 cc/min fitted; M39 409, LU60 616):

  | | M39 | LU60 |
  |---|---|---|
  | Idle at every corner | holds; the Mazda's pedal does nothing at first (−2 Nm) | the LS1 at its min corner wanders 526-669 rpm |
  | Snapped shut at 20 °C | no misfire | no misfire |
  | at 0 °C, 4500 rpm | 137 (Ford), 109 (Mazda) misfires; before 263, 173 | 175, 115; before 267, 174 |
  | at 90 °C | no misfire | up to 6 |
  | Gear change, warm | up to 2 misfires | up to 4 |
  | λ in the turns after the fuel returns | 0.63-1.24 | 0.46-1.69 |

  At 0 °C the larger injectors wet the walls more before the lift, and the limit on the air then bites. An injector that is too large costs drivability; the firmware does not hide it.

**Do the tests notice?** The code was broken in 20 ways, one at a time: 18 in the firmware (one slope, no floor, no limit on it, the floor asking for torque, ...) and 2 in the bench. All 20
were caught.

## 5. Limits

* **A cable throttle gets none of this.** The firmware cannot open it. Snapped shut at 5800 rpm, the LS1 still misfires 34 times with typical parts, and engines whose walls hold the most 56 to 221 times.
* **Walls that hold more than the tune believes still flood, warm.** With every part and wall figure at its max, a throttle snapped shut at 90 °C misfires 38 to 135 times, as before this
  change: the floor is worked out from the same wrong estimate. At the min corner it is 0 to 20 times. That needs a wall that is *learned* (step 6).
* **Cold corners are not covered.** Below 45 °C the bench's corner runs switch the fuel film off (see the [idle design](2026-12-29-idle-design.md#6-limits)), so cold results are for typical parts only.
* **Half-warm engines with walls unlike the tune** are not helped: section 4 of the [review](2026-12-30-fuelling-architecture.md#4-half-warm-stalls).
* **At 0 °C and 5800 rpm** the injectors cannot wet cold walls fast enough for full throttle, and nothing burns for some seconds. That is before the lift, so the
  test leaves that case out.
* **A battery step between planning and firing** changes the dead time: as the alternator comes in, one pulse of 2 mg got 0.9 mg too much. Both examples report it (`fuel_accuracy`).
* **The spread of the low slope between parts is not published.** The only figure found is a seller's "up to 7 %". Flow (±2 %) and dead time (±10 %) already spread an idle pulse by about that much, so the low slope has no spread of its own.
* The scatter below the shortest repeatable pulse, and the shape of the curve in the default injector (like the M39's), are estimates.

## Sources

1. Ford Performance, M-9593-M39. https://performanceparts.ford.com/parts/ics/m-9593-m39.pdf
2. Ford Performance, M-9593-LU60. https://performanceparts.ford.com/parts/ics/m-9593-lu60.pdf

The other sources are in the [fuelling review](2026-12-30-fuelling-architecture.md#sources).
