# Virtual engine bench: engine and trigger (S2a) — design

Date: 2026-11-28. Status: draft for review. Builds on S1 (`2026-11-28-sim-framework-design.md`).

## 1. Goal

Replace S1's constant-speed wheel with a crank-angle-resolved engine: real crank-speed ripple (compression during
cranking, firing pulses at idle), torque that responds to the spark and fuel the firmware actually delivers, published
trigger patterns, and drive profiles. Three engines as data files: **Ford Cologne 2.9 24V Cosworth (BOB)** — the
target engine, naturally aspirated, near-stock — plus **GM LS1** and **Mazda MX-5 NB 1.8 (BP)** as well-documented
references.

Out of scope here (S2b/S2c): injector and coil electrical models, DBW throttle plants, battery model, sensor models
and the HAL ADC extension. S2a takes throttle angle from the profile and uses a constant-flow injector.

## 2. Approach

Standard crank-angle-resolved ("0-D single-zone") model, the textbook method for engine-in-the-loop timing work:

* **Cylinder:** slider-crank kinematics; single-zone pressure from the first law, dp/dθ = (γ−1)/V · dQ/dθ − γ p/V ·
  dV/dθ, γ = 1.3; heat release from a Wiebe function x_b = 1 − exp(−a((θ−θ_soc)/Δθ_b)^(m+1)) with the usual
  gasoline constants a = 5, m = 2 [Heywood ch. 9; Wiebe]. Heat loss is a lumped efficiency factor calibrated per
  engine. Gas exchange is simplified: manifold pressure on the intake stroke, exhaust back-pressure on the exhaust
  stroke, polytropic compression from intake valve closing (IVC), blowdown to exhaust pressure at exhaust valve
  opening (EVO).
* **Air path:** mean-value intake manifold (isothermal filling, dp/dt = R·T/V · (ṁ_throttle − ṁ_cylinders))
  [Hendricks & Sorenson, SAE 900616]; throttle as a compressible orifice with an effective-area curve from throttle
  angle; trapped charge per cylinder at IVC from a volumetric-efficiency table VE(rpm, MAP).
* **Crank dynamics:** one rigid inertia (engine + flywheel + load-side reflected inertia); torque = Σ cylinder gas
  torque − friction − load. Friction as friction mean effective pressure FMEP = A + B·S_p + C·S_p² (mean piston
  speed S_p), the speed terms of the Chen-Flynn correlation.
* **Integration:** angle domain, fixed step (default 1°, configurable 0.25–2°) with constant angular acceleration
  inside a step, so every trigger edge and valve/combustion event time is solved exactly from
  θ(t) = θ₀ + ωt + ½αt². This is the hybrid sub-stepping from S1 §4: the engine reports its next sub-step or edge as
  its next event; firmware edges stay exact.

MBT spark timing and the torque loss for retarded or over-advanced spark are emergent results of the Wiebe/pressure
model, not tables. A misfired cylinder still compresses and expands (gas spring), as in a real engine.

## 3. Combustion inputs from the firmware

* **Spark:** the falling edge of the cylinder's `drv.IGNn` (end of dwell) is the spark. Start of combustion =
  spark + ignition delay (constant, ms, per engine). A spark with dwell below a minimum (default 0.5 ms; S2b replaces
  this with the coil model) or outside the cylinder's window (−90°..+30° of its compression TDC) is a misfire.
* **Fuel:** `drv.INJn` pulses deliver fuel mass = flow × (pulse − dead time), with flow and dead time constants per
  injector in the engine file (S2b replaces this with the injector model). Fuel delivered since the previous IVC of
  that cylinder enters at IVC (no wall film in S2a).
* **No fuel:** a spark into a cylinder that received no fuel (fuel cut, or the first cycle after sync) burns nothing
  and exhausts nothing unburnt; it is logged as `no_fuel` but is not a misfire (OBD misfire monitoring is likewise
  suspended during fuel cut).
  *2026-12-29:* walls still give off fuel after a cut, too little to burn. The `misfire` check therefore ignores **lean** misfires while the
  firmware reports `Note::FuelOff`, and one more per cylinder when the fuel returns. Rich, sparkless and weak-spark ones still count.
  The cycle log shows all of them. *2026-12-30:* a cut can leave out single cylinders, so the note names them and only theirs are excused.
  The new `fuel_cut` check fails if one of them is still injected 200 ms after the note.
* **Mixture limits:** λ outside 0.6..1.6 is a misfire. Combustion efficiency falls off for λ < 1 (fuel not fully
  burnt, standard linear fit); Δθ_b is shortest near λ ≈ 0.9.
* **Cycle-to-cycle variation:** burn duration and efficiency get a seeded Gaussian perturbation (default COV of IMEP
  2 % at load, 5 % at idle).
* **Wiring:** each engine file maps cylinders to outputs. Default: firing-order position k uses INJk / IGNk, so a
  firmware that fires its outputs in order fires the engine in its firing order.

## 4. Loads and profiles

Load modes: `free` (inertia only), `speed_hold` (ideal dyno holds the profile rpm, the engine's own torque is still
computed and recorded), `brake` (absorber torque constant or as a table of rpm), `vehicle` (gear ratio, final drive,
tyre radius, mass, rolling resistance, CdA; for transients), and a `starter` (constant torque through its ratio until
a cut-out rpm or time).

A profile is a list of time segments, linearly interpolated: throttle angle, load mode and its target (rpm, torque
or gear), starter on/off, key off. Library profiles: cranking start to idle, idle hold, WOT pull (speed-hold sweep or
vehicle third gear), part-throttle steps, overrun (closed throttle from high rpm), rev limiter approach, key-off.

## 5. Trigger wheels

A trigger wheel is data: edges (angle, level) over 360° (crank) or 720° (cam), relative to cylinder 1 compression TDC,
with a provenance note. Generators for missing-tooth wheels (N−M, plus N−M−M variants) and explicit lists. Library:

| Pattern | Definition | Source |
|---|---|---|
| 36-1, 60-2 | generated; first tooth after the gap at a configured angle | common aftermarket |
| Ford 36-1 (EEC/EDIS style) | 36-1, gap position configurable; default first tooth after the gap at 90° BTDC #1 | owner's choice for the BOB (no wheel fitted yet) |
| Single cam pulse | one tooth per 720° at a configured angle | generic |
| GM LS 24x crank | 24 falling edges every 15°, rising edges at 15i + {5 or 10}° by the published bit pattern; 0° is the falling edge at TDC reference, TDC #1 offset 50° | rusEFI trigger definitions (facts only, no code) |
| GM LS 1x cam | half-moon: high for 360° of 720° | **assumed** (24x pairs with 1x cam; Haltech/Link guidance) |
| Mazda NB crank | 4 teeth, gaps 70°/110°, symmetric per 180° (rises at 110° and 180°, falls 4° before) | rusEFI; Speeduino wiki "Miata 99" |
| Mazda NB cam | 3 windows per 720°: 325–360°, 641–679°, 700–720° (rising at 360, 679, 720) | rusEFI |

Edges are produced from the solved crank angle, so tooth periods carry the real speed ripple. VR/Hall electrical
behaviour (amplitude vs speed, threshold) is S2c; S2a outputs logic levels on `sensor.<NET>`.

## 6. Engine data files

One TOML file per engine; every value carries a `source` (or `estimate` when no source was found). Sections:
`[geometry]` (bore, stroke, con-rod length, compression ratio, cylinders, firing order, TDC angles), `[valves]`
(IVO/IVC/EVO/EVC), `[air]` (manifold volume, throttle bore, discharge coefficient, VE table), `[combustion]`
(ignition delay, burn duration vs rpm and λ, heat-loss factor, COV), `[friction]`, `[inertia]`, `[injectors]`,
`[trigger]` (crank and cam patterns, offsets), `[wiring]`, `[published]` (rated power and torque points for the
calibration test).

| | Ford 2.9 24V BOB | GM LS1 | Mazda BP-4W (NB 1.8) |
|---|---|---|---|
| Layout | 60° V6, split-pin crank, even 120° firing (owner-confirmed 60°) | 90° V8 | inline 4 |
| Bore × stroke | 93.0 × 72.0 mm | 99.0 × 92.0 mm | 83.0 × 85.0 mm |
| Displacement | 2935 cc | 5665 cc | 1839 cc |
| Compression | 9.7:1 | 10.1:1 (sources say 10.1–10.2) | 9.5:1 (sources conflict 9.0–10.0) |
| Con-rod (centres) | 130.55 mm (spec sheet 130.515–130.585) | 154.9 mm (estimate) | 133 mm (estimate) |
| Firing order | 1-4-2-5-3-6 | 1-8-7-2-6-5-4-3 (commonly published) | 1-3-4-2 (commonly published) |
| Cylinder numbering | 1-2-3 one bank, 4-5-6 the other (owner-confirmed; same block as the non-Cosworth 2.9) | standard GM odd left / even right | 1 at the front |
| Valve timing | IO 8° BTDC, IC 62° ABDC, EO 56° BBDC, EC 14° ATDC | estimate | estimate |
| Published power | 210 PS at 6000 rpm | 345 hp at 5600 rpm (early LS1) | 140 PS at 6500 rpm (NB1; sources vary) |
| Published torque | 286.6 Nm at 4250 rpm | 350 lb-ft (≈475 Nm) at ~4400 rpm (rpm estimate) | 162 Nm at 5500 rpm (NB1; sources vary) |
| Idle / max | 730 / 6150–6250 rpm | ~600 / 6000 rpm | ~850 / 7000 rpm |
| Trigger | Ford 36-1 + 1 cam pulse (assumed) | 24x + 1x cam | NB 4-tooth + 3-window cam |

The VE table for each engine is shaped from a generic naturally aspirated curve and scaled so the WOT torque peak
and the power peak fall at the published rpm and values (section 9). Each engine can also be configured with an
aftermarket 36-1 or 60-2 wheel (a common swap), which is how LS and MX-5 runs work with the S1 stub firmware until
S4 adds their decoders.

## 7. Driving the engine without firmware: ideal ECU

A sim-side `IdealEcu` writes fuel mass and spark angle straight into the engine model (no board, no firmware) from a
target λ and spark table. It exists only to validate and calibrate the engine model against published data, and to
give firmware runs a reference ("how much torque should this have made").

## 8. Data and checks

Recorded, in addition to S1's files:

* `engine.csv` at a fixed interval (default 1 ms): time, rpm, crank acceleration, MAP, throttle angle, indicated
  torque, friction torque, load torque.
* `combustion.csv`, one row per cylinder event: cycle, cylinder, spark angle BTDC, start of combustion, λ, trapped
  air mass, fuel mass, IMEP, peak pressure and its angle, misfire reason (none, no spark, spark outside window,
  short dwell, lean limit, rich limit).
* Optional `pressure.csv` for chosen cycles: crank-angle-resolved cylinder pressure (for checking the model against
  published pressure traces or your own SPICE/measurement data).

New checks: `misfire` (any misfire not requested by the scenario), `spark_phase` (spark delivered to a cylinder
outside its compression window, i.e. the decoder is 360° out of phase), `overspeed` (rpm above the engine's maximum
plus a margin), `stall` (rpm reaching zero while the profile expects the engine to run), and `torque_shortfall`
(optional: mean torque more than a set margin, default 10 %, below the ideal-ECU reference at the same operating point).

## 9. Validation (the model's own tests)

1. Kinematics: piston position and dV/dθ against the analytic slider-crank formulas.
2. Motoring (no combustion): peak pressure equals the polytropic value p_IVC·(V_IVC/V_TDC)^γ within 1 %.
3. Energy: integrated Wiebe heat release equals the fuel energy × efficiency within 0.1 %.
4. MBT emerges at 20–40° BTDC at mid speed and load, and retarding 10° past MBT costs 3–8 % torque (typical
   published range for SI engines).
5. Calibration: with the ideal ECU at WOT (λ 0.88, MBT), the speed-hold sweep reproduces each engine's published
   peak torque and peak power within ±10 % at the published rpm (±250 rpm).
6. Cranking: with the starter, cranking speed settles at 150–300 rpm with a per-compression speed ripple of at
   least ±10 % (what decoders must handle), and the engine starts and settles at idle with the ideal ECU.
7. Trigger: each pattern produces its documented edge count and gap sequence per cycle; at constant speed, edge
   times match the angles exactly; with ripple, edges stay in order.
8. Determinism and speed: same seed, identical files; V8 at 6000 rpm with full recording runs at least 20× real time
   at the default 1° step.

## 10. Firmware side

The S1 stub firmware gains a constructor from an engine file (cylinders, TDC angles, wheel teeth/missing, wiring)
and keeps its fixed spark and pulse settings, so BOB runs with the factory-style 36-1 work end to end at once.
Decoders for the LS 24x and MX-5 NB patterns belong to the real firmware core (S4); until then those engines run with
the ideal ECU or an aftermarket wheel.

## 11. Sources

* J. B. Heywood, *Internal Combustion Engine Fundamentals*, ch. 2 (kinematics), ch. 9 (Wiebe burn function,
  single-zone model), ch. 13 (friction).
* E. Hendricks, S. C. Sorenson, "Mean Value Modelling of Spark Ignition Engines", SAE 900616.
* Ford Scorpio club, BOB engine data: fordscorpio.co.uk/engdata24v.htm and manual/engines/24v/24VSpec.pdf.
* rusEFI trigger definitions (trigger_gm.cpp, trigger_mazda.cpp), read for edge angles only.
* Speeduino wiki, "Miata 99" decoder; Haltech LS1 trigger notes; Link ECU forum (24x crank pairs with 1x cam).
* LS1 and BP-4W figures: Summit Racing LS spec sheet, Wikipedia (GM LS), auto-data.net, CarExpert; conflicts are
  noted in the table above.

## 12. Changes made for idle control (2026-12-29)

The first firmware feature that has to *hold* an engine found four faults in the bench. Each would have been tuned around if it
had been taken for the engine's behaviour.

* **Burn angle now depends on the charge** (`crates/sim/src/engine/flame.rs`). It was the same at idle as at full load, so an
  idling engine wanted hardly any more advance. A thin charge full of residual gas burns slowly: flame speed after Rhodes and
  Keck as written out in the Brunel thesis below, relative to the engine's own full load, where its burn angle was calibrated.
  How the burn angle follows flame speed and viscosity (exponents -2/3 and 1/3, Hires et al., SAE 780232) is **from memory**;
  only the abstract was available.
  * *Check, not fitted:* at 1500 rpm, 38 kPa, lambda 1 the best spark comes out at 28-30° on the LS1 and 24° on the BOB. MIT's
    lecture notes show that point sparked at 30° (engine not named, not stated to be the best spark).
  * Charge temperature is left out. With it the knock limit moved 7° for 30 K of intake air, where 1.5-4.5° is expected: the knock
    model was calibrated on burn angles that do not know the temperature.
* **The burn's height correction** (earlier sparks start in a taller chamber) counted from a fixed 20° BTDC and so punished the early
  spark an idle needs. Its reference now moves earlier in proportion to how slowly the charge burns.
* **A creeping crank** took one very long step over a compression, and the throttle motor froze meanwhile. A step is now at most 2 ms,
  and compression left in a standing engine leaks past the rings (time constant 0.1 s, an estimate).
* **Starter current goes with its voltage** and is solved together with the battery's sag. A strong starter on a weak battery used to
  draw its full 12 V current however low the voltage, and did not crank. Its torque now follows its current across the corners too.

**Known weak spot: exhaust temperature at idle.** It falls with advance as it should, from 786 °C at 20° BTDC to 639 °C at 40° on the
LS1, but is probably still too hot. No measured figure was found to calibrate it with.

Sources: Brunel thesis, https://bura.brunel.ac.uk/bitstream/2438/5143/1/FulltextThesis.pdf (eqs. 3.18-3.20); MIT 2.61 lecture 9,
https://www.ocw.mit.edu/courses/2-61-internal-combustion-engines-spring-2017/f8aec73c2e9233c4e8e3674d77428483_MIT2_61S17_lec9.pdf;
SAE 780232 abstract,
https://saemobilus.sae.org/papers/prediction-ignition-delay-combustion-intervals-a-homogeneous-charge-spark-ignition-engine-780232.
