# Firmware core: idle control and the torque path — design

Date: 2026-12-29. `crates/core/src/features/idle.rs`, `features/driver.rs`, `request.rs`, `throttle.rs`.
The structure it plugs into: [architecture design](2026-12-29-architecture-design.md), sections 5 and 6.

Idle is the first feature that has to *hold* an engine. It sets no throttle and no spark. It asks for torque, and for some to be
kept in hand; the driver's pedal asks too; one place decides.

## 1. Torque, air and spark

* **Torque** is a share of the engine's best at sea level, before friction. The pedal starts from what idle needs, so it has no
  dead travel.
* **The air path is slow.** At idle the manifold takes a good part of a second to follow the throttle. **The spark path is
  immediate.** So the throttle lets in air for the torque *plus a reserve*, and a late spark holds the reserve back. When a load
  drags the engine down, the spark comes forward on the next firing, before the air has moved. This is established practice
  [1-4].
* **Without a reserve the spark stays on its table.** Air that is still on its way out must not drag the spark late.

`decide` in `request.rs` is all of this: the highest torque wins, air = torque + reserve, and the spark is whatever gives that torque
from the air there is.

## 2. The rule for idle

One rule, at every speed, whenever the driver's foot is off:

    torque = expected torque x (target / speed) + p x (target - speed)
    reserve = one unannounced load
    air     = at least 0.8 of idle's own charge

| Part | Why |
|---|---|
| **Expected torque** by coolant temperature, more while starting | The engine is caught by what is known, not by the error |
| **x target / speed**: constant air per *second* | The throttle then stands still while the speed wanders. Constant torque per *stroke* opens it as the engine speeds up, and engines ran away after a blip |
| **Speed is the predicted one** (`ahead`) | Air let in now arrives when the manifold has filled. The trend over 0.05 s is carried forward by most of that time |
| **Reserve in Nm**, not percent | An air conditioning compressor asks the same of a small engine as of a big one |
| **Least charge**: 80 % of idle's, as learned | With less, the cylinders hold mostly exhaust gas, nothing burns, and the fuel floods the ports |
| **Learning** only near the target (or if the least air has held it up for 3 s), at a steady speed, foot off, after the start | A flare, a stumble or a driven engine does not mean that the expected torque is wrong |

*2026-12-30:* the air for wet ports was part of this rule. It is a feature of its own now, `least_air`, and works while the driver is in
charge too ([design](2026-12-30-injector-design.md#2-least-air-that-burns)).

## 3. The electronic throttle

Spring compensation plus PID on the plate angle, 1 kHz, limited by motor current; since 2026-12-30 along [a path the plate can travel](2026-12-30-throttle-design.md). It finds the closed stop at key-on, because half
a degree is a large part of an idle's air.

**A lost position** lets the motor go, and the springs take the plate to its limp angle. The firmware then *believes* that angle and
fuels for it. Before, it went on fuelling for the last position, ran lean at lambda 1.8 and stalled the LS1.

**A lost manifold pressure sensor** is replaced by the estimate from throttle and speed, which now fills with the manifold's time
constant instead of jumping.

## 4. The base tune's numbers

All follow from the engine file (`crates/sim/src/tune.rs`), so there is one rule for three engines:

| Setting | From |
|---|---|
| `p` | the engine's inertia: enough torque to undo a speed error with a time constant of 1/6 s |
| `i` | 2.2 x p |
| `lead_s` | 0.7 x the manifold's fill time at idle |
| `reserve_pct` | 10 Nm |
| `start_pct`, `start_s` | 10 % at every coolant temperature (a curve, so an engine can be tuned for less when warm), fading over 1.5 s (estimates) |
| target speeds | the engine's warm idle, up to 600 rpm more at the cold end (estimates) |

**How much room is there?** Each was moved alone, over every engine, corner and temperature below:

| Changed | Passes | Fails |
|---|---|---|
| p (6) | 5 | 7: the LS1's spread at its min corner just over 15 %; the Mazda's plate falls behind its target at -20 °C |
| lead (0.7) | 0.55, 0.6 | 0.8: the LS1 at its min corner hunts, 499-676 rpm |
| start (10) | 9, 11.5 | 8: two cold starts at the min corner still unsettled |
| reserve (10 Nm) | 8, 9, 11 | none found |
| i (2.2) | 1.8, 2.8 | none found |

p and lead together have little room upwards: about 15 %. **An engine unlike these three will need them set for it.**

(Measured when the air for wet ports was still part of idle.) That air is not needed at these exact gains. It is kept for the room it gives: with p at 4.5 and lead at 0.6, three of the
cases stall without it and none do with it.

## 5. Results

Ford 2.9 BOB, GM LS1, Mazda BP-4W on the generic board, with the Bosch-type throttle body. "Corners": every part at its min, typical or
max together.

| Test | Cases | Demanded | Worst seen |
|---|---|---|---|
| Holds its speed, -20 to 90 °C | 45 | mean within 30 rpm, spread under 15 %, no misfire after 5 s | mean 5 rpm off |
| 10 Nm it was not told about, on and off | 18 | dips to no less than 70 % | 73 % warm (Mazda, min), 88 % at 20 °C |
| Half pedal for half a second, then off | 27 | dips to no less than 65 %, then holds | 79 % warm (LS1, min), 76 % at -20 °C (LS1) |
| Throttle position lost | 9 | runs on, plate at its springs | 7.0°, 1900-4060 rpm; 1100-1980 since the [overrun cut](2026-12-29-overrun-design.md) |
| Pedal | 3 | torque rises from the first touch, and full pedal is full throttle | pass |

17 faults were put into the firmware and the bench on purpose, one at a time. Every one was caught by at least one test.

## 6. Limits

* **Cold engines whose port walls are unlike their tune.** At the min and max corners below 45 °C the *fuel film* is switched off in these
  tests. With it, cranking alone floods (lambda about 0.2) or starves (about 4) the engine before idle control has a say. That is
  the cranking fuel's job, and a real engine needs it tuned.
* **At -20 °C** a blip leaves the ports wet for some 12 s. Until they are dry the speed hunts; it does not stall. The test looks for
  a steady idle from 25 s after it.
* **The first touch of the pedal steps the torque** by up to about 25 Nm (LS1, 2500 rpm), as idle lets its reserve go.
* **A start flares** to at most 2.6 times the target, warm. Starting torque can now go by temperature; the base tune does not use that yet.
* **Limp is loud.** With the springs holding the plate, a free engine revs to about 4000 rpm. The overrun cut now holds it below 2000 with the
  foot off; a limit that does not depend on the pedal belongs to the throttle monitor.
* **The engine model** has its own weak spots at idle; see the [bench design](../bench/2026-11-28-engine-trigger-design.md), section 12.

## 6a. Air pressure

Throttle and torque need the pressure of the air outside. A board with a sensor for it follows it while driving, uphill too. Two sensors never read quite alike, and it is the manifold's that says how much air an engine
gets. So what they differ by at rest (after 1 s, and up to 5 kPa) is added to the other's reading. Without such a sensor, or if it is lost, the manifold of an engine at rest serves, and its last reading until the next stop. On the
bench the two ways hold the throttle within 0.5 % of each other.

*2026-12-30:* this uncovered a fault. "At rest" meant that no speed was known, and that is also so in the first turns of a start. A slow starter had emptied the manifold to 90 kPa by then, and that was
taken for the air outside. The throttle was then opened about a fifth too far. Now no crank tooth may have come either.

## 7. Not there yet

The throttle monitor and the second pedal and throttle tracks: **no real engine may run on this throttle before them**. Also: loads that
announce themselves (air conditioning, fans), learned trim kept over a restart, and idle by speed in gear.

## Sources

1. Ford, US 5,253,623, *Method of controlling combustion engine timing*: the spark answers first, the air follows. https://patents.google.com/patent/US5253623
2. US 8,364,381, *Control system and method for idle speed control torque reserve reduction*. https://patents.google.com/patent/US8364381
3. US 7,418,943: idle speed control by spark advance. https://patents.google.com/patent/US7418943
4. MathWorks, SI engine torque structure model: torque from air, spark and mixture efficiencies.
   https://www.mathworks.com/help/autoblks/ug/si-engine-torque-structure-model.html
5. Haltech, idle control: what tuners expect to set. https://support.haltech.com/portal/en/kb/articles/idle-control

The least charge (80 %), the prediction and the air for wet ports come from what failed on the bench, not from a source.
