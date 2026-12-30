# Electronic throttle position: design

Date: 2026-12-30. `crates/core/src/throttle.rs`, and `throttle_pct` in `control.rs`. Step 5b′ in the [roadmap](../../ROADMAP.md). Replaces the controller of the [idle design](2026-12-29-idle-design.md#3-the-electronic-throttle); finding the closed stop at key-on and
letting go without a position stay as they were.

## 1. What was wrong

Found by looking at the [logs](2026-12-30-status-and-logs-design.md#5-what-it-found). The three hang together:

| Fault | Cause |
|---|---|
| The plate trailed a moving target by 3.5 to 5° | The damping worked against the plate's own speed, and so against following |
| It left its open stop late, by up to 7° | The integrator had pressed it against the stop, and was frozen while the target was more than 3° away |
| With the pedal on the floor and the engine slow it swung by up to 37° | A slow engine has all its air from a plate half open, so between a little less than all the torque and all of it the target jumped by half the travel. The noise of the pedal's sensor is enough for that |

A gradual opening cures the third, but then a snapped-shut throttle flooded two engines: it had been kept from it by the first two.

## 2. A path the plate can travel

The first attempt gave the damping the target's speed as well. No more lag, but a pedal let go moves the target faster than any motor can, and the plate then went 5 to 10° too far. Giving it a share of that speed only trades one for the other.

So the plate no longer follows the target. It follows a **path** that starts where the plate is and goes to the target no harder than the motor can, braking in time to stop there. Far away its speed is the highest that can still be braked, `√(2·a·distance)`; near the
end it is in proportion to the distance, which keeps the noise of the target out. ArduPilot steers aircraft by the same law [1]; only the idea is shared, no code.

```
volts = springs(plate) + back-EMF(path speed) + kp·(path − plate) + kd·(path speed − plate speed) + integral
```

Two settings: `throttle.accel`, how hard it may speed up and brake, and `throttle.trail_ms`, how far it trails a moving target.

**Stored force** is dropped as soon as the target is clearly (0.3°) on the other side. What it knew of the friction is worth nothing then, because friction turns round with the plate. The integrator needs no other limit on where it works: against a path that the plate can
follow the error stays small.

## 3. The last of the torque

Up to 95 % of the torque the throttle opens as far as it takes. Over the last 5 % it opens the rest of its way in a straight line.

## 4. Results

By hand-made plates in `throttle/tests.rs`: light, typical and heavy, on 13.5 and 9 V.

| | before (typical plate, 13.5 V) | now (all of them) |
|---|---|---|
| 50° at once: within 1° after | 91 to 96 ms | under 100 ms; typical about 60 ms |
| Trails a target of 250°/s by | 5.0° | the 2.0° it is told to, and 0.3° at most on top |
| Goes past a target it cannot follow by | | under 1° |
| Later off the open stop than out of open air | 3.4° | under 0.3° |

On the bench:

| | before | now |
|---|---|---|
| Pedal on the floor, 1000 rpm: swing of the plate, Ford / GM / Mazda | 24° / 3° / 37° | 0.5° each |
| Snapped shut at 4500 and 5800 rpm, 0 to 90 °C, typical parts | no flooded cylinder in 15 drives | the same, now without help from the faults |
| Lowest speed after a start, mean of the 43 that had caught within 2 s | 0.961 of the target | 0.963 |

The settings stand in the middle of what works, not at an edge: from 20 000 to 60 000 °/s² with 5 ms, and from 5 to 12 ms with 40 000 °/s², the typical plate goes at most 1.2° too far, and the heaviest 1.8°. With 8 ms it is 0.4° and 1.0°.

## 5. What it does not do

* **A few of the coldest starts catch later.** Of 64 starts of the LS1 near -20 °C with the lightest parts, 5 lose their first firing and catch 0.45 s later; with the old controller none did. The first charges are then close to the edge of what burns, and a slightly
  different plate tips some over it. Once caught, they dip less than before.
* **Snapped shut with the heaviest parts, hot, still floods** (some 90 to 210 misfires, before and now). Their port walls hold far more fuel than the tune says, so the least air is reckoned too low. A tune for that engine, or the learned wall of step 6, has to cure it.
* On its open stop the plate is still **pressed** with up to 4 V more than it takes. Nothing comes of it when leaving, but it heats the motor. For the throttle monitor.
* `accel` of the bench engines is a third of what the motor could do on paper. For a real throttle it must be measured; the planned auto-calibration is the place.
* One track for pedal and throttle, and no monitor: **no real engine on this throttle yet.**

## Sources

1. ArduPilot, [`sqrt_controller`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Math/control.cpp): linear near the target, square root beyond `a/p²`.

Papers on throttle control with friction and limp-home compensation (Deur, Pavković and others, 2004) exist; they could not be opened, so nothing here rests on them.
