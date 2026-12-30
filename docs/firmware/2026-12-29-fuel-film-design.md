# Firmware core: fuel film compensation — design

Date: 2026-12-29. `crates/core/src/film.rs`, used by `control.rs`. The bench side: docs/bench/2026-12-29-fuel-film-design.md.

## What it does

The firmware keeps an estimate of the fuel on each port wall. The scheduler reports every injection it makes; the estimate gains
the share that sticks and dries with its time constant. Before each injection:

`inject = (wanted - what the wall will give) / (1 - what will still be stuck when the valve closes)`

So the first injections of a cold start are several times the running amount and fall by themselves, an opening throttle gets extra
fuel and a closing one gets less. No separate priming or acceleration table is needed for this part.

* **Doubt about the wall** (*changed 2026-12-30*). How fast a wall dries is a guess. So there is a second estimate that gets the same
  injections and dries `may_dry_faster` times faster. If the two part, enough is injected that the charge is no leaner than `leanest`
  by the fast one, but never so much that it is richer than `richest` by the expected one. A flooded port gets nothing. In steady
  running they agree and the mixture is left alone. All three are settings. The earlier rule trusted a warm wall with at most 60 % of a charge's
  fuel, and went on injecting into flooded ports. Why this one, and how it was chosen:
  [fuelling review](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut).
* **Shortest pulse:** 0.4 ms open. Below half of that, none. The wall is told what the pulse really gives.
  *2026-12-30:* open time is a curve now: [injector design](2026-12-30-injector-design.md).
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
  first of them. *2026-12-30:* most came from the earlier limit on trust in the wall and are gone. With an electronic throttle the [air floor](2026-12-30-injector-design.md#2-least-air-that-burns) takes care of the rest.
  With a cable, from 5800 rpm, the LS1 at typ still has 34; see the
  [fuelling review](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut).
* **Half-warm walls unlike the tune** (50-65 °C, every film figure at its edge) can stall an engine that is revved and let go. See the
  [overrun design](2026-12-29-overrun-design.md#4-limits).
* After the start flare some pulses are too short for the injector to repeat well (`injector_small_pulse`).
