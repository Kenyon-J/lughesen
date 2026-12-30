# Lughesen firmware roadmap

Living document, updated as decisions are made. Firmware: Rust / Embassy on the STM32H743 (rusEFI and Speeduino are
used for learnings only — no ported code). This file belongs in the public firmware repo: describe functions, not
hardware design details beyond what the generated pin/timer config needs.

"The bench" below is the virtual engine bench in `crates/sim`: a simulated engine and board that the firmware core is
tested against.

Status keys: `planned`, `in progress`, `done`. Each item names the hardware function it depends on.

## Architecture decisions (fixed)

- **Scheduling ("Model A"):** timer compare interrupt → direct GPIO set/reset. One 32-bit master timer captures crank and
  cam edges and provides compare channels; overflow events go to further timers. Digital inputs are interrupt edges
  timestamped on the master timer. Scheduling interrupts sit above all async executors, code in fast memory.
- **Safety gating is primary protection:** the external window watchdog and the output-enable chain gate every driver.
  Firmware must kick the watchdog within its window and may only enable outputs when healthy. Never weakened.
- **Updates:** resident bootloader; new image from microSD or USB with the engine stopped and outputs gated, written to
  the other flash bank, verified, then bank-swapped (old image kept as fallback). USB updates go through our bootloader
  (the ROM bootloader cannot kick the watchdog). Images are CRC-checked; any signature check must not lock owners out of
  installing their own builds (GPLv3 installation information): owner key enrolment or warn-only.
- **Structure:** facts flow up, requests flow down, one place decides. Four priorities (Edge, Angle, Control, Service);
  features are removable and combine by arithmetic, so their order cannot matter; torque has a slow air path and a quick
  spark path. Design, evidence and limits: `docs/firmware/2026-12-29-architecture-design.md`.
- **Calibration storage:** edits in RAM, explicit "burn" to versioned, CRC-protected slots in two rings, one per flash bank
  (a bank cannot be read while it is written, so a running engine burns only to the bank it is not running from). The
  newest valid slot in either ring wins, so a bank swap moves nothing; an update never erases tune sectors, and firmware on
  trial changes no stored tune. A safe base map compiled in; a dated SD copy on every burn; learned values in battery-backed
  RAM, flushed to flash at key-off. Layout described by a power-safe record, never hard-coded.
- **Tuning interface:** the firmware's own declarations are the master copy, and stored tunes and logs use our own format. The
  `.ini` for tuning programs is one export of it, generated so the two cannot drift. Planned around LibreTune (GPL-3.0);
  TunerStudio only with EFI Analytics' permission.
- **Pin and timer configuration** is generated from the hardware pin allocation, never typed by hand.

## Now: building the structure

Steps from the architecture design. Each one leaves every bench test passing.

| Step | Status |
|---|---|
| 1. Skeleton on the bench: one tooth in, one spark out, one trivial request, through every layer (`cross`, `wires`, `capture`, `planner`, `pipeline`, `features` in `crates/core`) | done on the bench |
| 1b. An edge either fires or is withdrawn, and both sides know which: a compare slot stays taken until then (`slots` in `crates/core`) | done in tests |
| 2. (After 4, no dev board yet) The same on a dev board: spark jitter (target 2 us), longest run times (Angle 20 us; Control 300 us, 500 us with interruptions), flash CRC check of a torn slot | planned |
| 3. Move the decoder, scheduler, sensors, tables and fuel film into it. The bench's engines now run on the whole structure, with results as before | done on the bench |
| 4. Idle as the first feature (`docs/firmware/2026-12-29-idle-design.md`) | done on the bench |
| 4b. Overrun fuel cut (`docs/firmware/2026-12-29-overrun-design.md`) | done on the bench |

Then the fuelling, in the order of the review (`docs/firmware/2026-12-30-fuelling-architecture.md`):

| Step | Status |
|---|---|
| 1. A better rule for how far the port-wall estimate is trusted: no rich misfires on a snapped-shut throttle, warm | done on the bench |
| 2. Injector model with a curve for short pulses, on the bench first; least air that still burns (`docs/firmware/2026-12-30-injector-design.md`) | done on the bench |
| 3. Fuel returns in steps after a cut: a depth of cut, decided like every other request (`docs/firmware/2026-12-29-overrun-design.md`, section 3) | done on the bench |
| 4. Heat soak and hot restarts (`docs/firmware/2026-12-30-hot-restart-design.md`) | done on the bench; what is known at shut-off is stored with step 5 |
| 4a. Last changes of shape before the settings freeze (`docs/firmware/2026-12-30-fuelling-architecture.md`, section 6); CI | done on the bench |
| 5a. Settings: declared once with unit, range, page, level and origin; every model can be switched off; the spark of best torque (`docs/firmware/2026-12-30-settings-design.md`) | done on the bench |
| 5b. Why there is no fuel, or no spark; two logs: the latest of everything for gauges, and every input of every millisecond for replay, crank tooth times included (`docs/firmware/2026-12-30-status-and-logs-design.md`) | done on the bench; written to a card with 5c |
| 5b′. Throttle controller: the plate follows a path it can travel, stores no force against a stop, and the last of the torque opens it gradually (`docs/firmware/2026-12-30-throttle-design.md`) | done on the bench |
| 5c. Storage, with choices kept by name and not by their place in a list; the generated `.ini`, the tuning link, tried against LibreTune | next |
| 5d. For the first start: a spark held at a fixed angle, earlier or later than the table's and idle's, within the outer limits; single outputs tested, only while no crank tooth comes; both gone at key-off. Features that are only watched, and do not learn | planned |
| 6. Closed-loop fuelling, with learned trims and a learned wall | planned |
| 7. Throttle monitor, before any electronic throttle runs on an engine; also a limit on the opening at a start, which thin air can drive fully open; and how long the least air may hold up torque after the foot comes off (268 Nm after 0.5 s on the LS1 at 20 °C) | planned |
| 8. Microcontroller and dev board (step 2 of the table above) | planned |

Open points, each with the step before which it must be settled:

- **Before step 6:** a second, short injection for a cylinder whose first was over before the throttle was stabbed open. The base tune ends injection 400° before TDC, so up to about 200° are left before the intake valve closes.
- **Before step 8:** handlers that take time on the bench. They take none today. With 2 µs for Edge, 20 µs for Angle and 300 µs for Control, eight cylinders at 8000-9000 rpm and injectors open 80 % of the time: do six compare slots
  still place the sparks within 2 µs?
- **Before step 8:** the microcontroller crate must stay out of a plain `cargo test` (`default-members`), and the description of *a* board apart from that of *the* Lughesen board, so that other boards can run this firmware.

## Tier 0 — optional interim (not part of this firmware)

| Item | Depends on | Status |
|---|---|---|
| rusEFI board port in a separate repo (planned name `lughesen-rusefi`, a fork or rusEFI's custom-board template), board config only (pin map generated from the pin allocation; init hooks for the external watchdog, output enable and DBW driver mode), for the first prototype boards as interim/bring-up firmware so the author's car can run before this firmware is ready. Kept entirely separate (GPL, no code shared with this repo). Onboard wideband not supported there: bridge with a CAN wideband or narrowband until this firmware takes over | pin map, watchdog servicing, DBW driver mode | planned (optional) |

## Tier 1 — core: start and run an engine

| Item | Depends on | Status |
|---|---|---|
| Board description crate `lughesen-board`: pins, alternate functions, ADC channels, output active/idle levels and timer roles, generated from the pin allocation (never typed); host-run invariant tests | pin allocation | done |
| Output polarity from the board description: ignition commands are active low and idle high (hardware rev E); drive every output to its idle level before asserting the output enable; constant 11 us command-to-coil delay compensation on ignition | board description, output enable | planned |
| Crank/cam decoding, missing-tooth wheels with one cam pulse (`crates/core`, design in `docs/firmware`): syncs through cranking ripple on every bench engine and gap position, Hall or VR (zero-crossing edge, constant delay removed); withholds the position whenever the tooth count is in doubt | trigger inputs, master timer | done on the bench |
| Crank/cam decoding, multi-tooth patterns (LS 24x, Mazda NB) | the decoder above | planned |
| VR: tolerate losing the second tooth after the gap. While cranking, a large pulse after the gap (over about 2.1x the others on the bench) makes the conditioner drop the next tooth, and the decoder may then not sync (it never reports a wrong angle). Measure a real sensor first | the decoder above, a sensor measurement | planned |
| Sequential injection and ignition scheduling (`crates/core`, design in `docs/firmware`): times predicted from the previous revolution, dwell by time, constant command-to-coil delay removed, all outputs served from six compare slots, no output left on when sync is lost | Model A timers, driver outputs | done on the bench |
| Wasted spark and batch injection while only the crank position is known | the scheduler above | planned |
| Faster start with a half-moon cam wheel: its level at the first gap says which revolution it is, without waiting for an edge. A cam lost while running already keeps its phase | `trigger.cam.wheel` in the settings (done) | planned |
| Dwell by battery voltage | supply measurement, tables | done on the bench |
| Fuel, ignition and λ target tables, speed-density, with cranking, after-start and warm-up enrichment, and pressure predicted to valve closing (`crates/core`, design in `docs/firmware`) | sensors | done on the bench |
| Fuel film compensation per cylinder: cold starts from -20 °C, throttle changes (`crates/core`) | the tables above, scheduler | done on the bench |
| Alpha-N and blended load; extra injections during a fast throttle opening; per-cylinder trims | the tables above | planned |
| Overrun fuel cut | idle control | done on the bench |
| Correction for short injections: open time as a curve, dead time by voltage and pressure | the tables above | done on the bench |
| The same with a measured injector, and how well it repeats below its published shortest pulse | an injector and a flow bench | planned |
| Sensor acquisition: ratiometric to the measured sensor supply, thermistor tables, manifold pressure averaged over a firing interval, range checks with fallbacks, reported as `Note::SensorFault` (`crates/core`) | ADC | done on the bench |
| ADC sample time per channel per the hardware report; manifold pressure at a fixed crank angle for individual throttles (runner pressure swings ~36 kPa per cycle at part load) | sensor acquisition | planned |
| Safety gating: watchdog served only when every part reported in, in order; output enable; limp as a lower torque ceiling; fail-safe defaults | watchdog, output-enable chain | planned |
| Shut-off path tested on every start, before the first spark; standing faults kept over a reset; limited resets per drive | the above, backup RAM | planned |
| Tuning link + generated `.ini` (LibreTune) | USB / serial | planned |
| Calibration storage and burn (see decisions) | internal flash, backup RAM | planned |
| Bootloader and A/B update (SD + USB) | flash banks, SD | planned |

## Tier 2 — closed loop and control

| Item | Depends on | Status |
|---|---|---|
| Onboard wideband (LSU 4.9 behind an L9780) heater and pump control, Ri temperature loop. Bench: heater off until the engine runs, V_eff ≤ 2 V until the pipe is past the dew point, then 8.5 V + 0.4 V/s to the operating point (Bosch TPI §1.6); end the condensation phase from an exhaust-heat model, not a fixed time (at idle a fixed 60 s fails once the pipe needs a quarter of its estimated spread more heat than typical); close the heater loop on the temperature read from Ri through the Bosch curve, not on Ri itself (Ri is too flat when hot for a fixed gain); set the heater on-time under the target by the L9780's measurement freeze (keep ITPT/CBT/ISPT short); clean current only once warm, STGINRC after it applies; read λ from the SPI FV conversion; STGRC also sets in rich-to-lean steps, so confirm it with RCIMP1 | L9780 on SPI, heater output | planned |
| Closed-loop fuelling (per bank where available) | wideband (+ CAN widebands) | planned |
| Idle control (via DBW): torque reserve, so spark can add torque as well as remove it. Still to come: loads that announce themselves, trim kept over a restart | DBW, the structure above | done on the bench |
| DBW position control: a path the plate can travel, PID + feed-forward for the springs. One track each for pedal and throttle so far; not for a real engine before the monitor | DBW H-bridge, dual TPS, dual pedal | on the bench |
| DBW sensor disagreement response (TPS track vs track, pedal track vs track): throttle to limp within a bounded time; bench check to add with this item | DBW, dual TPS, dual pedal | planned |
| DBW calibration: per-throttle-body defaults, auto-cal (end-stops, spring rest position), optional step-response auto-tune; **safety limits not tunable** (sensor disagreement, limp-home, max error cut-off) | DBW | planned |
| DBW request-led transients: schedule wall-wetting enrichment with the throttle command, shape opening rate to what fuelling can follow, pre-set ignition for the new load, pre-empt boost | DBW | planned |
| Knock response: a latest-allowed spark per cylinder, not a torque request | knock detection, the structure above | planned |
| Knock detection (per bank), run just below the 1 kHz loop, due by the cylinder's next firing: angle windows from about TDC (onset is ~0–10° ATDC; a window opening at 10° misses the ringing peak), band energy with a window function (Hann keeps valve-closing bursts out of the knock bins), per-cylinder background tracked from quiet cycles and **frozen or rate-limited while knocking** (on the bench, sustained knock teaches an adaptive background to stop reporting it). Bench: 100 % of ≥ 1 bar cycles at 3000 rpm and 97 % at 6000 rpm with < 1 % false reports; start the background from a calibrated quiet level (seeding it from the first windows fails under knock at start-up) | knock front ends | planned |
| Learned octane: one slow value between a careful and a bold spark table, so that a bad tank is not found out by knocking on every pull. Starts careful after refuelling and when what was learned is lost | knock detection, storage, `best_spark` | planned |
| Cold-crank tolerance: run through supply dips (ignore sensor-supply sag while cranking) | supply monitoring | planned |

## Tier 3 — diagnostics

| Item | Depends on | Status |
|---|---|---|
| Output fault reporting: open load / short to ground / short to battery per injector, ignition, aux and high-side output | output readback chain | planned |
| Sensor-supply fault reporting | supply monitors | planned |
| Plausibility checks (dual sensors, ranges) and fault codes | sensors | planned |
| Wiring check: looks at all 16 analog inputs and says what each looks like, with the reason ("set as coolant, but follows the pedal"). Reports only, never reassigns | tuning link, connector pins in the generated pin file | planned |
| Misfire detection from the crank: tooth errors learned while coasting, with the compression's own speeding and slowing taken out by a model, since coasting is not even either. Report first; no fuel shut off for a cylinder on it before it has proved itself | overrun cut, tooth times in the log | planned |
| Cylinder balance at idle from the same signal: shown to the tuner, not trimmed by itself, because a trim hides a leaking valve or a bad injector | misfire detection | planned |
| Modelled exhaust temperature: from air, mixture and how late the spark is against the best one; asks for a richer mixture through the arbiter ("richest wins"). Reads too cold until `best_spark` is filled in | closed-loop fuelling, `best_spark` | planned |
| Logging to SD (engine data + GPS where available) | SD | planned |
| Tuner diagnostics: commanded vs actual throttle, lambda step response, injector duty | DBW, wideband | planned |

## Tier 4 — features

| Item | Depends on | Status |
|---|---|---|
| Boost control (closed loop, barometric reference) | boost solenoid output, MAP, onboard baro | planned |
| VVT (up to 4 cams) | cam inputs, solenoid outputs with freewheel diodes | planned |
| Launch and traction control | vehicle/wheel speed (CAN or inputs) | planned |
| Anti-jerk: driveline swings (about 3-8 Hz) damped by the spark. Spark adds torque only out of a reserve, so mostly it takes away. The bench needs a driveline that twists first | arbiter, a flexible driveline on the bench | planned |
| Individual throttles: air from the opening, the pressure ratio and the air temperature (flow through an orifice) instead of a plain rpm × throttle table | manifold pressure at a fixed crank angle | planned |
| Cruise control (DBW speed loop; dual-contact brake switch, clutch cancel, buttons or CAN keypad; cancel on any disagreement; own safety review) | DBW, vehicle speed | planned |
| Staged / dual injection: up to 4 cyl × 2 port injectors on the injector drivers; port + DI split with an external DI box; 6+ cylinders as a special case | injector drivers | planned |
| Flex fuel (ethanol content + fuel temperature) | frequency input | planned |
| CAN dash / platform emulation profiles (factory cluster, ABS etc. on modern swaps) | CAN | planned |
| Tach output with any pulses-per-revolution | tach output | planned |
| Power-steering / A/C idle-up inputs | digital inputs | planned |

## Bench for other boards

| Item | Depends on | Status |
|---|---|---|
| Accept other pinouts: board description chosen per board instead of the one generated for Lughesen, so anyone can check a design against the firmware before building it | firmware core | planned |
| Fuel film on the port walls, by temperature (`docs/bench`, numbers are estimates) | engine model | done |
| VE in vacuum by the ideal cycle: idle at 23–25 kPa, real engines 30–40 | engine model | done |
| Overlap backflow taken off the fresh charge, for a realistic idle vacuum; cold friction | engine model | planned |

## Tier 5 — accessory support (CAN modules)

| Item | Status |
|---|---|
| Second throttle: CAN DBW module (reuses the main DBW circuit) | planned |
| Additional widebands and EGT over CAN | planned |
| Direct-injection driver box: injector timing out, high-pressure pump control, rail-pressure closed loop | planned |
| Gauge driver: tacho output + motor-driven speedo cable for classic gauges; speed from gearbox pulse sender with GPS auto-calibration (tyre changes), engine-rpm/learned-gear fallback, IMU across gear changes; odometer; status LED | planned |
| Rotary electronic oil metering pump control | future |

## Bench tests for sensitive inputs (prototype)

| Test | Pass | Depends on |
|---|---|---|
| Fixed voltage on an analogue input while all injectors and the DBW motor run hard; log the reading spread | within 1-2 ADC counts | ADC, outputs |
| Wideband reading at full cold-start heater power, sampling synchronised vs unsynchronised to heater PWM edges | synchronised sampling removes the edge error | wideband, heater output |
| Knock channel background with engine off, injectors and coils firing | sets the noise floor the knock threshold must clear | knock front ends |

## Changelog

- 2026-12-29: firmware core started (`crates/core`): missing-tooth crank and cam decoder; the bench runs on it.
- 2026-12-29: spark and injection scheduler; every bench engine starts from rest with its sparks on angle.
- 2026-12-29: virtual engine bench (`crates/sim`): engine, triggers, fuel, ignition, throttle, sensors, knock, wideband.
- 2026-11-28: board description crate generated from the pin allocation (hardware rev E); output polarity item.
- 2026-10-11: added bench tests for sensitive inputs (ground-noise and crosstalk checks from the router scorecard work).

- 2026-10-10: added optional Tier 0 (rusEFI interim port on first prototypes - avoids buying an import board).
- 2026-10-10: created from the design discussions (DBW calibration, request-led transients, cruise, staged injection,
  accessories, cold-crank, diagnostics).
- 2026-12-29: sensors and fuel, spark and dwell tables; the bench engines start, idle and pull on them. Injection is timed by its end.
- 2026-12-29: fuel film on the bench and its compensation in the firmware; the bench engines start from -20 °C.
- 2026-12-29: architecture reviewed against published sources and accepted; tune storage becomes two rings, one per flash bank.
- 2026-12-29: architecture skeleton on the bench: teeth in, one spark out, one feature, through every priority.
- 2026-12-29: edges that fire while they are being withdrawn: found leaving a coil on unnoticed, fixed, and tested by letting them.
- 2026-12-29: every cylinder, the sensors, tables and fuel film run in the structure; the one-cylinder skeleton is gone.
- 2026-12-29: idle control and the electronic throttle, as requests for torque; on the bench, burn angles that depend on the charge.
- 2026-12-30: fuelling reviewed against literature and production practice; port-wall doubt becomes a second, faster-drying estimate.
- 2026-12-30: injectors flow more on short pulses, on the bench and in the firmware; the arbiter gets a floor under the air, so a snapped-shut throttle no longer floods cold engines.
- 2026-12-30: a fuel cut has a depth, and the arbiter picks the cylinders; after coasting they get their fuel back one at a time.
- 2026-12-30: ideas from production ECUs weighed. First misfire detection, then modelled exhaust temperature, and learned octane together with knock control.
- 2026-12-30: the firmware says why there is no spark or no fuel, and remembers the last failed start; logged drives run again bit for bit on the bench. Flood clear goes by the pedal.
- 2026-12-30: the throttle plate follows a path it can travel: less than half the lag, hardly any overshoot, and no more shaking with the pedal on the floor. Tuning is planned around LibreTune.
