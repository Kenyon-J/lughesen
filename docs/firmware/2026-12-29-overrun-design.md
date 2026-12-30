# Firmware core: overrun fuel cut — design

Date: 2026-12-29; the fuel returns in steps since 2026-12-30 ([section 3](#3-back-a-cylinder-at-a-time)). `crates/core/src/features/overrun.rs`. It plugs into the [architecture](2026-12-29-architecture-design.md),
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

It begins to come **back** when the pedal is touched, or when the speed is about to fall to the *back* speed: 500 rpm above idle. "About to"
is two turns of the crank ahead, since fuel asked for now is injected, drawn in, compressed and burned about that much later.

## 2. How it fits

* **A row for requests:** `cut`, the share of the cylinders to go without fuel. The deepest wins, it beats any torque, and DECIDE alone says which
  cylinders those are. Rev limiting and traction control will use the same row.
* **Sparks go on.** What still evaporates from the port walls must burn, not go down the exhaust.
* **Air and spark stay decided by idle**, so there is a charge ready to burn when the fuel returns.
* **No refill code.** Dry walls swallow much of the first injections, and patents add a fixed extra for that [4, 5]. Here the fuel film estimate
  dries out along with the walls, and the normal compensation then gives what is missing.
* **The trend of the speed became a fact.** Idle had worked it out for itself; two features may not share anything but facts.
* **Idle learns nothing** while the fuel is off.
* **A cable throttle is refused** (`overrun fuel cut without a pedal`). With no pedal sensor the foot always seems to be off, and the
  fuel would go in the middle of a drive.

## 3. Back a cylinder at a time

All cylinders at once is a blow to the driveline. General Motors brought them back one by one, 100 ms apart with the foot off and 30 ms apart with it
on the pedal [6], and so do we.

* **The feature asks for a depth that shrinks.** By the clock, or by the speed if that falls sooner: from the *back* speed the last cylinder is due within 250 rpm. So the return is slow in gear and
  as good as at once in neutral, and nothing needs to know which it is.
* **DECIDE picks the cylinders**, from both cylinder banks alike (`banks`), and evenly spread over the firing order: of eight, every other one makes a cut of a half. A shallower cut is always part of a
  deeper one, so a cylinder that has its fuel back, and its port wet again, keeps it.
* **The settings are times for the whole return**, not for one cylinder, because a feature does not know how many there are. The base tune multiplies.
* The order is the same every time. A cut that is *held* at part depth, as a rev limiter's may be, should rotate it; that comes with the first of those.

Warm, typical parts, six moments each. The step is the largest rise in torque from one engine cycle to the next:

| Median step, Nm | Coasting: at once | in steps | Pedal pressed: at once | in steps |
|---|---|---|---|---|
| GM LS1 | 29 | 12 | 65 | 43 |
| Ford 2.9 BOB | 16-17 | 10-11 | 27 | 16 |
| Mazda BP-4W | 12-13 | 7 | 32-33 | 16-22 |

In gear the V8 takes 0.6 s and never gets more than two cylinders within 80 ms. A touch of the pedal brings all eight back in 0.2 s, which is the price: that much delay before full torque.
In neutral nothing changes: 2 of the 108 runs below go wrong and none stalls, as before.

**Off still means all at once.** The same patent shuts them off one by one too, and that was built and taken out again. The cylinders that still get fuel get it on
ports that are too wet already. On an LS1 at 50 °C with every part at its max, let go at ten different moments:

| Shut off over, per cylinder | 0 | 15 ms | 30 ms | 100 ms |
|---|---|---|---|---|
| Stalled | 5 | 6 | 7 | 10 |
| Highest speed above idle with the throttle position lost, warm, worst engine | 1157 | 1256 | 1444 | 1805 |

So the warm LS1 still loses about 50 Nm in one step as the cut begins. Should a car show that it matters, late spark beforehand is the other known way [7].

## 4. Results

Ford 2.9 BOB, GM LS1, Mazda BP-4W; "corners" are every part at min, typical or max together.

| Test | Cases | Worst seen |
|---|---|---|
| Coasting down in gear, 4500 to 1000 rpm, 20 and 90 °C | 18, all corners | no injections; back 490-960 rpm above idle; λ of every cylinder 0.77-1.25 from its second charge on |
| All the torque that comes back with the fuel | the same 18 | 10-23 Nm on the Ford and the Mazda, 16-31 Nm on the LS1 |
| Revved in neutral and let go, 20 and 90 °C | 17, all corners | lowest 95 % of idle speed |
| The 18th: LS1, least friction, 90 °C, let go at 16 slightly different moments | 16 | lowest 70-86 % of idle speed; at 96 moments also no less than 70 %. It read 85-94 % while a start [mistook the air pressure](2026-12-29-idle-design.md#6a-air-pressure), which opened the throttle too far. Neither idle's settings nor an earlier *back* speed change it much |
| The same at 35, 50, 65 and 80 °C | 12, typical parts | lowest 95 % of idle speed |
| Gear change of 0.3 s; engine at -20 °C | 3 each | no cut, no misfire; a port still wet may skip an injection |

**Lost throttle position.** The springs then hold the plate open further than idling needs, and an engine without a load used to rev to
1900-4060 rpm by itself. With the foot off the cut now holds it at 1100-1980 rpm. It hunts between the two speeds, which is
rough but safe.

**Short pulses.** In `bob_idle.toml` they fall from 85 to 37, and to 13 with the wall rule of 2026-12-30. The rest come from a light charge after the start and just above idle.
*2026-12-30:* the injector on the bench now gives short pulses more fuel, as real ones do, and the firmware [corrects for it](2026-12-30-injector-design.md). The count is
of pulses below 0.7 ms, which such an injector does not repeat well: 27, and 23 since the fuel returns in steps.

**How much room is there?** 108 runs each: two ways of revving, six temperatures from 20 to 90 °C, every engine and corner. Counted are
runs that stall, dip below 80 % or do not settle. (Measured with the wall rule before 2026-12-30, and a trust in half-warm walls of 0.8 instead of 1.0.)

| *Back* speed above idle | 200 | 350 | **500** | 700 | 900 | no cut |
|---|---|---|---|---|---|---|
| Runs that went wrong | 6 | 5 | **7** | 6 | 9 | 17 |

So the speed is not critical. Looking two turns ahead is worth little: without it 5 went wrong, but one of them stalled that did not before.

**Do the tests notice?** The code was broken in 18 ways, one at a time: each condition left out, the look ahead, the refill, the wall's
drying, the refusal of a cable throttle, and so on. The tests caught 17. The last, a cut the bench was not told of, needed a new check, which
catches it. *2026-12-30:* for the return in steps, 18 more. Sixteen were caught at once. The other two, rounding down and a bench that is told only of
the first and the last cylinder, needed a test and a check of their own.

## 5. Limits

* **Half-warm engines whose port walls are unlike their tune can stall when revved**, at 50 to 65 °C with every film figure at the edge of its
  range. *2026-12-30:* with the [new wall rule](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut) 2 of the 108 runs go wrong instead of 11, and none stalls; walls further from the tune
  than that still can. **"None stalls" was partly luck:** each run lets go at one moment. With all fuel back at once, the LS1 at 50 °C with every part at its max stalls at 12 of 20 moments; at ten of them, 6 stall that way and 5 with the return in steps.
  The other engines and corners tried (50 and 90 °C, typical and max, ten moments) stay at 80 % of idle speed or above. What follows was found before the new rule. This is not the cut's doing: with the tune as it is, 13 of the 108 runs go wrong without the cut and 11 with it. Either the walls dry sooner than believed and the
  engine goes lean (λ 2.5), or they hold twice the fuel and it is at λ 0.6 with nothing injected at all. Trusting the walls less
  was tried. It mends the first and spoils the second, and without the cut it stalls engines with typical walls. **Only a lambda
  sensor can tell the two apart**, and too late for the event itself: see the [fuelling review](2026-12-30-fuelling-architecture.md#4-half-warm-stalls).
* **Shutting the throttle at speed can still misfire rich** before the cut begins: from 4500 rpm with typical parts not at all when warm (40 to 70 charges before
  the wall rule of 2026-12-30), but 41 to 134 charges at 20 °C, where the walls alone are too much. See the [fuelling review](2026-12-30-fuelling-architecture.md#1-throttle-snapped-shut).
* **The torque still steps when the fuel goes**, see section 3. The bench has no driveline: it shows the shape of the torque, not whether a car jerks.
* **No catalyst** is modelled: a long cut fills it with oxygen, and a short rich spell afterwards is usual.
* The delay, the three speeds in the settings (500, 300 and 250 rpm) and the 20 °C are estimates. Closing the 250 rpm to 100, or opening it to 400, made one or two more of the 108 runs go wrong (measured with the slow shut-off).

## Sources

1. Haltech, decel cut: delay table, activation offset. https://support.haltech.com/portal/en/kb/haltech/nexus-help/engine-functions/decel
2. US 4,506,638: cut and recovery speeds from coolant temperature, the first above the second. https://patents.google.com/patent/US4506638A/en
3. US 4,790,275: higher recovery speeds when cold, against stalling. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4790275
   (US 4,491,115 lowers it instead; the bench's cold port walls decided for the former.)
4. US 4,589,389: more fuel after a cut, for the dry walls. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4589389
5. US 4,558,672: a first injection well above the theoretical need. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4558672
6. General Motors, US 5,119,781: cylinders shut off and brought back one at a time (partly read; its engine injects directly, so it says nothing of port walls). https://patents.google.com/patent/US5119781A/en
7. HP Tuners, GM fuel cutoff: spark ramps into and out of the cut, and "progressively" cut cylinders on later vehicles. https://www.hptuners.eu/help/vcm_editor_parameters_gm_eng_fuel_cutoff.htm

A tuners' forum gives 600-800 rpm above hot idle for the lower speed
(https://hpacademy.com/forum/general-tuning-discussion/show/over-run-fuel-cut-1). They were read as search extracts, not in full.
