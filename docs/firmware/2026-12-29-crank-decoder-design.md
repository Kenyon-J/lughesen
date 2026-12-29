# Firmware core: crank and cam decoder (S4a) — design

Date: 2026-12-29. First part of the firmware core (S4), in `crates/core` (`no_std`, no allocation, no hardware access).

## 1. Goal and scope

Turn crank and cam edges into engine position, through the speed ripple of real cranking, and never report a position
that is known to be doubtful. In scope: missing-tooth crank wheels (36-1, 60-2, 36-2, 24-1, 12-1, 58x), one cam pulse
per cycle, Hall sensors and the zero-crossing edge of a VR conditioner. Next stage (S4b): multi-tooth patterns
(LS 24x, Mazda NB). Scheduling, wasted-spark fallback and reverse-rotation detection are later items.

## 2. Finding the gap

Measured on the bench: starter only, from rest, BOB / LS1 / BP4W, gap placed every 15° (24 positions), 1.2 s each.
"Previous" is the interval divided by the one before it. "Both" is the interval divided by the geometric mean of the
ones before and after.

| Wheel | Ideal gap | Gap, previous | Other teeth, previous (max) | Gap, both | Other teeth, both (max) |
|---|---|---|---|---|---|
| 36-1 | 2 | 1.47 and up | 1.17 | 1.87–2.34 | 1.11 |
| 60-2 | 3 | 2.16 and up | 1.10 | 2.71–3.36 | 1.04 |
| 36-2 | 3 | 1.98 and up | 1.17 | 2.56–3.65 | 1.11 |
| 24-1 | 2 | 1.38 and up | 1.22 | 1.76–2.52 | 1.20 |
| 12-1 | 2 | 1.17 and up | 1.42 | 1.40–2.81 | 1.37 |

"Gap > 1.5 x previous" missed 32 of 2117 gaps. Testing both neighbours missed one (12-1), with no false gaps in 66944
other teeth.

**Decision.** With intervals A (before), B (candidate), C (after) and ideal ratio g = missing + 1, B is the gap when
`B² > g·A·C`. A constant speed-up or slow-down per tooth cancels, and the threshold √g is midway (as a ratio) between a
tooth (1) and a gap (g). It needs integers only. The cost is one tooth of delay.

This is the two-sided idea of the "ABa" test in NXP's eTPU CRANK function (AN3769: the candidate is compared with the
period before it, then with the period after it, against a gap ratio, and re-verified at every predicted gap). AN3769
was read through search excerpts only. The geometric-mean form and its threshold are ours, from the data above.

12-1 has almost no margin while cranking. It is usable but not recommended.

## 3. States

* **Searching:** no position.
* **Candidate:** one gap found, teeth are counted, nothing is reported. A VR sensor can drop a tooth at very low speed,
  and one dropped tooth looks exactly like a gap.
* **Synced:** `gaps_to_sync` gaps (default 2) in a row, each exactly where the tooth count puts it. Crank position is
  known (0–360°). The default costs up to one more revolution at start.
* **Phase** (0–720°) is added by the cam pulse. A pulse seen before sync is remembered with its tooth count, so phase is
  usually known as soon as the crank is synced.

Every edge is checked: a gap in the wrong place, or none in the right place, drops to Searching at once (or to Candidate
when the edge itself completes a gap). A dropped tooth fails this one tooth later, an extra edge at the latest at the next
gap. To report nothing wrong in between, an interval more than √2 longer or shorter than expected withholds the position:
a long one until the next edge, a short one until the next gap is found in its place. A long interval straight after a gap
also waits for the next gap: with that tooth lost, the gap test itself can still just pass. No edge for `stall_ticks` also drops sync.

Cam pulses further than `tol_deg` from the expected angle are counted and ignored. A pulse in the expected place but the
wrong revolution clears the phase until the next pulse. A cam that stops does not clear the phase (the crank alone keeps
it); it is reported through `revs_since_cam`.

## 4. VR sensors

Decode the falling edge, the conditioner's zero crossing in the middle of the tooth. The rising (arming) edge moves with
amplitude. Sensor inductance and input filter delay the crossing by nearly a constant time, so `sensor_delay_ticks` is
subtracted from every crank edge.

**Known limit.** The tooth after the gap gives a larger pulse, and the conditioner (MAX9926 class) arms at 33 % of the
previous peak. If that pulse is much larger than the others and the engine slows sharply into a compression at that
point, the next tooth stays below the threshold and is lost, often on every revolution. At the VR max corner all 72
starts sync up to a gap gain of 2.1; 1 fails at 2.2, 3 at 2.3, 8 at 2.5 and 38 at 3.0 (late, lost again, or never). No
wrong position is reported at any of them. Our gap gain (1.5 / 2.0 / 2.5) is an estimate, not a measured sensor, and its
typical value is close to the limit. Remedies: a fixed conditioner threshold, a different gap position, or
teaching the decoder this pattern once a real sensor has been measured.

## 5. Tests

Unit tests with synthetic edges, then on the bench: the test fixture schedules from this decoder, and a new check
`crank_position` compares each reported position with the simulated crank. Cases: cranking from rest on every engine,
wheel and gap position in §2; VR at all corners; dropped and extra edges; cam missing or misplaced; counter wrap; stall.
`crates/core/src/decoder/tests.rs` and `crates/sim/tests/decoder.rs`.

Accepted when no wrong position is ever reported while cranking, and sync comes within three revolutions of the first
tooth (two gaps, plus up to one revolution before the first).

## 6. Result (2026-12-29)

| Cranked from rest, 72 starts each | Phase known within | Failed |
|---|---|---|
| 36-1, 60-2, 36-2, 24-1, ideal sensor | 2.17 revolutions | 0 |
| 36-1, VR, min and typ | 2.06 revolutions | 0 |
| 36-1, VR, max with gap gain 2.1 | 2.51 revolutions | 0 |
| 36-1, VR, max with gap gain 2.5 | not always | 8 (no wrong position) |

The BOB starts from rest on this decoder and idles without losing sync. 12-1 was only tested at steady speed (§2). During
that start the fixture's fixed-dwell scheduling still places seven sparks more than 0.5° out: predicting through the
ripple is the scheduler's job (next item).
