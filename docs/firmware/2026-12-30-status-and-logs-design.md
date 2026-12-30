# Start status and logs: design

Date: 2026-12-30. `crates/core/src/status.rs` and `log.rs`. Second part of step 5 in the [roadmap](../../ROADMAP.md), after the [settings](2026-12-30-settings-design.md).

A new engine that does not start is where most of the time goes. The firmware knows why there is no spark or no fuel, so it says so.

## 1. Why there is no spark, or no fuel

Two answers, because the causes differ: `no_spark` and `no_fuel`. Each is empty, or the **first** thing that stands in the way. Whoever clears it comes to the next.

| Reason | Spark | Fuel |
|---|---|---|
| The crank does not turn, or its sensor gives no teeth | x | x |
| Teeth come, but no gap where the trigger settings put it | x | x |
| The cam sensor is switched off / its signal comes at another angle / there is none | x | x |
| The speed is not measured yet | x | x |
| The spark angle is not a number (a fault of this firmware) | x | x |
| `dwell_ms` gives the coils no time | x | |
| Pedal down while cranking, to clear a flooded engine | | x |
| A feature has cut the fuel | | x |
| No pulse fits: low battery, high speed, or tables that ask for nothing | | x |
| The port walls give enough by themselves | | x |

It is made from the **plan as it was sent** to the scheduler, not from what the tables wanted. So it cannot speak of a spark that was never planned. It does not know what became of the spark: a dead coil or a blocked injector needs the output diagnostics.

## 2. The last start that failed

At the car nobody watches a screen while cranking. The last failed start is kept until key-off: how near it came, the highest speed, the lowest battery voltage, how often the position was lost, how many injections were given, and whether the engine
fired up and died (within 2 s). A good start does not wipe it out. Teeth for less than 0.5 s are no start, and the crank is at rest once no tooth has come for 0.1 s.

If it names neither reason, the engine had spark and fuel, and the cause is elsewhere: mixture, timing, compression.

On the bench (LS1, 2 s of starter), each fault gives its own answer: cam 90° off, 36-1 wheel set up as 60-2 or as 36-2, pedal on the floor.

## 3. Two logs

| | Gauges | Inputs |
|---|---|---|
| For | a screen, a slow log | running the same drive again |
| Holds | everything worth seeing, now | all that the pipeline goes by, every millisecond, and every crank and cam edge |
| Read too late | gone; the next is as good | counted as lost |
| Crossing | `Newest` | `Queue`: 1024 steps, 4096 edges, about 100 KB |

A gauge is one line: name, unit, help, words, value. Names are permanent, and none is also a setting's name. A feature brings its own, which leave with it. Whatever holds a value back has a gauge: spark, pulse length, port walls, idle's learning.

**Edges:** half a second fits at 8000 rpm on a 60-2 wheel. How long an SD card may be busy varies from card to card and must be measured on the real one.

## 4. Running a drive again

`Pipeline::step` copies all inputs into one record, logs it, and works from nothing else. `Pipeline::run` is the same without the copying, so a logged drive goes through the very same code. On the bench, six drives of 14 s (three engines, cold
and warm; start, snapped throttle, fuel cut and its return) come out the same **to the last bit**, in every gauge of every step. With 0.1 % more air in the tune over 90 % of the steps differ, so the comparison does see small things.

What it takes, and what is not shown yet:

* The log must start **at key-on**, with nothing lost, and with the tune and what was kept from the last shut-off. 5c stores those with it.
* Same bits means the same arithmetic. Bench to bench is tested; **from the microcontroller to a PC is not**, and needs the board.
* The edges are logged but not yet run again through the decoder and scheduler. The bench can already do that with made-up edges.

## 5. What it found

Looking at the logs of the bench paid off at once.

* **Flood clear did not work with an electronic throttle.** It looked at the plate, which opens only after the pedal, and by then there was fuel: the LS1 started and ran up to 8000 rpm with the pedal on the floor. It now goes by the pedal, as GM
  does [1], and by the plate only on a cable throttle.
* **Lost edges set the counters back to zero,** and one start would have been counted as two. Fixed.
* **The throttle shakes with the pedal on the floor and the engine slow.** From 100 % torque to a little less, the plate's target jumps by up to half its travel, and the noise of the pedal sensor is enough for that. **Not fixed.** A gradual
  opening cures it, but then a snapped-shut throttle floods two engines at 20 °C, and the reason lies elsewhere:
* **The throttle controller stores force while the plate rests on its open stop,** and keeps it (3.75 of at most 4 V) as long as it is more than 3° off. The plate then trails its target by 3.5 to 4° on the way shut. With that gone it overshoots
  instead, and the manifold runs short of air. So the snapped-shut throttle on the bench is partly free of misfires **because of this fault**. Both belong together and come next; the test for the jump is in place, and ignored until then.

## Sources

1. GM service bulletin, [NHTSA MC-11014171](https://static.nhtsa.gov/odi/tsbs/2025/MC-11014171-0001.pdf): with the accelerator pedal fully depressed and the ignition switched to start, the engine cranks and the fuel is cut to clear the cylinders.
