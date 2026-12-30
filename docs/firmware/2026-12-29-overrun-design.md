# Firmware core: overrun fuel cut — design

Date: 2026-12-29. `crates/core/src/features/overrun.rs`. It plugs into the [architecture](2026-12-29-architecture-design.md),
sections 5 and 6, beside [idle control](2026-12-29-idle-design.md).

With the foot off and the engine well above idle, the car turns the engine and needs no torque from it. Fuel burned then is wasted,
and the pulses are too short to meter. So it is shut off, and brought back in time for idle control to catch the engine.

## 1. The rule

Fuel goes **off** when all of these hold:

| Condition | Why |
|---|---|
| Foot off for 0.3 s, and the driver's own torque gone | A gear change is no overrun. Haltech has a delay table for this [1] |
| Speed above the *back* speed plus 300 rpm | So that it does not go on and off [1, 2] |
| More than 5 s since the start | The port walls are still being wetted |
| Warm enough | Below 20 °C the *back* speed fades out of reach. Production ECUs raise it with cold too [2, 3] |

It comes **back** at once when the pedal is touched, or when the speed is about to fall to the *back* speed: 500 rpm above idle. "About to"
is two turns of the crank ahead, since fuel asked for now is injected, drawn in, compressed and burned about that much later.

## 2. How it fits

* **A new row for requests:** `no_fuel`. One feature asking is enough, and it beats any torque. The architecture foresees a *depth* of cut
  for rev limiting and traction control. That comes with the first feature that needs part of one.
* **Sparks go on.** What still evaporates from the port walls must burn, not go down the exhaust.
* **Air and spark stay decided by idle**, so there is a charge ready to burn when the fuel returns.
* **No refill code.** Dry walls swallow much of the first injections, and patents add a fixed extra for that [4, 5]. Here the fuel film estimate
  dries out along with the walls, and the normal compensation then gives what is missing.
* **The trend of the speed became a fact.** Idle had worked it out for itself; two features may not share anything but facts.
* **Idle learns nothing** while the fuel is off.
* **A cable throttle is refused** (`overrun fuel cut without a pedal`). With no pedal sensor the foot always seems to be off, and the
  fuel would go in the middle of a drive.

## 3. Results

Ford 2.9 BOB, GM LS1, Mazda BP-4W; "corners" are every part at min, typical or max together.

| Test | Cases | Worst seen |
|---|---|---|
| Coasting down in gear, 4500 to 1000 rpm, 20 and 90 °C | 18, all corners | no injections; back 520-990 rpm above idle; λ 0.76-1.25 from the third turn on |
| Torque step as the fuel returns | the same 18 | 11-30 Nm on the Ford and the Mazda, 24-56 Nm on the LS1 |
| Revved in neutral and let go, 20 and 90 °C | 17, all corners | lowest 95 % of idle speed |
| The 18th: LS1, least friction, 90 °C, let go at 16 slightly different moments | 16 | lowest 85-94 % of idle speed |
| The same at 35, 50, 65 and 80 °C | 12, typical parts | lowest 95 % of idle speed |
| Gear change of 0.3 s; engine at -20 °C | 3 each | no cut, no misfire; a port still wet may skip an injection |

**Lost throttle position.** The springs then hold the plate open further than idling needs, and an engine without a load used to rev to
1900-4060 rpm by itself. With the foot off the cut now holds it at 1100-1980 rpm. It hunts between the two speeds, which is
rough but safe.

**Short pulses.** In `bob_idle.toml` they fall from 85 to 37, and to 13 with the wall rule of 2026-12-30. The rest come from a light charge after the start and just above idle.
*2026-12-30:* the injector on the bench now gives short pulses more fuel, as real ones do, and the firmware [corrects for it](2026-12-30-injector-design.md). The count is
of pulses below 0.7 ms, which such an injector does not repeat well: 27.

**How much room is there?** 108 runs each: two ways of revving, six temperatures from 20 to 90 °C, every engine and corner. Counted are
runs that stall, dip below 80 % or do not settle. (Measured with the wall rule before 2026-12-30, and a trust in half-warm walls of 0.8 instead of 1.0.)

| *Back* speed above idle | 200 | 350 | **500** | 700 | 900 | no cut |
|---|---|---|---|---|---|---|
| Runs that went wrong | 6 | 5 | **7** | 6 | 9 | 17 |

So the speed is not critical. Looking two turns ahead is worth little: without it 5 went wrong, but one of them stalled that did not before.

**Do the tests notice?** The code was broken in 18 ways, one at a time: each condition left out, the look ahead, the refill, the wall's
drying, the refusal of a cable throttle, and so on. The tests caught 17. The last, a cut the bench was not told of, needed a new check, which
catches it.

## 4. Limits

* **Half-warm engines whose port walls are unlike their tune can stall when revved**, at 50 to 65 °C with every film figure at the edge of its
  range. *2026-12-30:* with the [new wall rule](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut) 2 of the 108 runs go wrong instead of 11, and none stalls; walls further from the tune
  than that still can. What follows was found before it. This is not the cut's doing: with the tune as it is, 13 of the 108 runs go wrong without the cut and 11 with it. Either the walls dry sooner than believed and the
  engine goes lean (λ 2.5), or they hold twice the fuel and it is at λ 0.6 with nothing injected at all. Trusting the walls less
  was tried. It mends the first and spoils the second, and without the cut it stalls engines with typical walls. **Only a lambda
  sensor can tell the two apart**, and too late for the event itself: see the [fuelling review](2026-12-30-fuelling-architecture.md#4-half-warm-stalls).
* **Shutting the throttle at speed can still misfire rich** before the cut begins: from 4500 rpm with typical parts not at all when warm (40 to 70 charges before
  the wall rule of 2026-12-30), but 41 to 134 charges at 20 °C, where the walls alone are too much. See the [fuelling review](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut).
* **The torque steps** when the fuel goes and comes. Production ECUs smooth it by retarding the spark or returning cylinders one by one.
  In a car, the driveline will show whether that is needed; the bench has no driveline.
* **No catalyst** is modelled: a long cut fills it with oxygen, and a short rich spell afterwards is usual.
* The delay, the two margins and the 20 °C are estimates.

## Sources

1. Haltech, decel cut: delay table, activation offset. https://support.haltech.com/portal/en/kb/haltech/nexus-help/engine-functions/decel
2. US 4,506,638: cut and recovery speeds from coolant temperature, the first above the second. https://patents.google.com/patent/US4506638A/en
3. US 4,790,275: higher recovery speeds when cold, against stalling. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4790275
   (US 4,491,115 lowers it instead; the bench's cold port walls decided for the former.)
4. US 4,589,389: more fuel after a cut, for the dry walls. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4589389
5. US 4,558,672: a first injection well above the theoretical need. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4558672

A tuners' forum gives 600-800 rpm above hot idle for the lower speed
(https://hpacademy.com/forum/general-tuning-discussion/show/over-run-fuel-cut-1). They were read as search extracts, not in full.
