# Firmware core: fuel film compensation — design

Date: 2026-12-29. `crates/core/src/film.rs`, used by `control.rs`. The bench side: docs/bench/2026-12-29-fuel-film-design.md.

## What it does

The firmware keeps an estimate of the fuel on each port wall. The scheduler reports every injection it makes; the estimate gains
the share that sticks and dries with its time constant. Before each injection:

`inject = (wanted - what the wall will give) / (1 - what will still be stuck when the valve closes)`

So the first injections of a cold start are several times the running amount and fall by themselves, an opening throttle gets extra
fuel and a closing one gets less. No separate priming or acceleration table is needed for this part.

* **Trust in the wall** is limited by a table (`most_from_wall`): all of a charge's fuel from a cold wall, 60 % from a warm one. A
  warm wall dries in a few cycles. At 80 % an engine whose walls dry faster than tuned for went lean after the start and
  stalled; at 40 % one whose walls hold more flooded.
* **Shortest pulse:** half the injector's linear minimum. Below half of that, none. The earlier floor, just above the
  linear minimum, doubled the fuel after the start flare.
* **Longest pulse:** 75 % of the engine cycle, so that the injector closes.

## Base tune

The enrichment tables now follow from the film estimate: they add back what never burns, with the after-start part fading over
40 s as the wall warms.

## Results

BOB, LS1, BP4W on the generic board. "Corners": every part and the film at min or max together.

| | typ | corners |
|---|---|---|
| λ at warm idle, target 1 | 1.005–1.008 | 0.946–1.073 |
| λ at full load, target 0.88 | 0.873–0.879 | 0.849–0.912 |
| Warm start | no misfire | runs, at most 8 misfires |
| Start at -20, 0, 20, 50, 100 °C | all run, at most 5 misfires, λ 0.90–0.98 | see below |
| Leanest cylinder, throttle opened in 0.1 s at 5800 rpm | λ 1.51–1.61, at most 1 misfire | λ 1.48–1.61, at most 1 misfire |

* **A wrong film guess.** At 20 °C all three engines start with the whole film off by half its spread either way; at the full
  spread none do. Drying time matters most: the BOB fails when it is 25 % shorter. A real engine will need its
  cranking fuel tuned.
* **Cold starts need more air** than warm idle gives: about 1.6 times the throttle opening at 20 °C, 2.3 times at -20 °C. On the
  warm opening the BOB's start flare pulls the manifold down to about 15 kPa and the film floods it. That is idle control's job.
  *2026-12-29:* [idle control](2026-12-29-idle-design.md) now gives it. The table above is from before it, on a held throttle; with it
  the engines take at most 12 misfires from -20 °C (LS1).
* **Closing the throttle at 5800 rpm** leaves too much fuel for up to a second (11–96 rich misfires on two of three engines at typ).
  Overrun fuel cut is the usual answer. *2026-12-29:* [it is there now](2026-12-29-overrun-design.md), for engines with a pedal sensor. It does not prevent the
  first of them. *Corrected 2026-12-30:* their cause is the 60 % limit on trust in the wall, above; see the
  [fuelling review](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut).
* **Half-warm walls unlike the tune** (50-65 °C, every film figure at its edge) can stall an engine that is revved and let go. See the
  [overrun design](2026-12-29-overrun-design.md#4-limits).
* After the start flare some pulses are below the injector's linear range (`injector_small_pulse`).
