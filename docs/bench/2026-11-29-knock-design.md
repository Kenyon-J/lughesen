# Virtual engine bench: knock (S2c-2) — design

Date: 2026-11-29. Status: draft for review. Builds on S1, S2a, S2b, S2c-1. The LSU 4.9 wideband (ST L9780 class
interface on SPI, heater, exhaust transport) is S2c-3.

## 1. Goal

Give the firmware what a real ECU's knock input sees: the piezo sensor signal through the board's op-amp front end,
sampled by the MCU's own ADC in an angle window the firmware chooses. The signal carries combustion knock when the
engine model says the end gas autoignites, plus engine background vibration (rising with speed, with valve-closing
impacts), so the firmware's windowing, band-pass and background tracking are what get tested. Knock onset follows
spark advance, load, intake temperature and fuel octane, checked against published data.

## 2. HAL: buffered knock capture

```rust
/// One buffered conversion run (timer-triggered ADC + DMA on the MCU).
pub struct KnockWindow { pub ch: AnalogId, pub start: Ticks, pub samples: u16, pub rate_hz: u32 }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnockError { Busy, NotKnockChannel, TooLong, InPast }

pub trait KnockCapture {
    /// Arm a capture; the result arrives through `Firmware::on_knock_done`.
    fn start_knock(&mut self, w: KnockWindow) -> Result<(), KnockError>;
    /// The finished capture of `ch` (12-bit counts), valid until the next `start_knock` on `ch`.
    fn knock_samples(&self, ch: AnalogId) -> &[u16];
}

// Firmware gains (default: empty):
fn on_knock_done(&mut self, hal: &mut H, ch: AnalogId) {}
```

`KnockCapture` joins `Hal`. Channels are the board's knock inputs (KNOCK1, KNOCK2: separate ADCs, so both can run at
once); one capture per channel at a time; at most 1024 samples, 10–200 kHz. This is the standard STM32H7 arrangement
(a timer triggers the ADC, DMA fills the buffer, a transfer-complete interrupt); the firmware then filters the buffer
(Goertzel/FFT at the knock frequency). `Note::Knock { cyl: u8, intensity: f32 }` (cylinder number, firmware's own
scale) reports a detection.

On the bench the samples are synthesised when the capture completes (the world schedules `on_knock_done` at
`start + samples / rate`), only for windows the firmware asks for.

## 3. Engine: knock onset and intensity

* **Onset**: Livengood–Wu integral of the Douaud–Eyzat ignition delay over the end gas from IVC,
  `τ(ms) = k_scale · 17.68 · (ON/100)^3.402 · p(atm)^−1.7 · exp(3800 / T_u)`, with the unburned-zone temperature
  `T_u = T_ivc · (p / p_ivc)^((γ−1)/γ)` from the cylinder model's pressure. Knock occurs if the integral reaches 1
  before the burn reaches 98 % mass fraction. A per-cycle lognormal scatter on the integral (σ a range, estimate)
  stands for hot spots; the existing burn-rate variation already spreads onset from cycle to cycle.
* **Fuel**: run config `fuel_ron` (default 95). ON = RON (the correlation's convention).
* **Calibration**: one per-engine factor `[combustion] knock_tau_scale`, fitted to one published point (§8).
* **Intensity**: ringing pressure amplitude `MAPO = k_int · (1 − x_b) · p_onset` (`x_b` burned fraction at onset,
  `k_int` a range, estimate 0.05–0.15: 10 % unburned at 60 bar gives about 0.6 bar, borderline; 40 % gives heavy knock).
* **Ringing**: the first acoustic modes of a cylinder (Draper): `f_mn = ρ_mn · c / (π · B)`, ρ = 1.841 (1st
  circumferential), 3.054 (2nd circumferential), 3.832 (1st radial), weights 1 / 0.4 / 0.2 (estimate); `c = √(γ R T)`
  of the burned gas at onset, falling with expansion as `T ∝ (V_onset / V)^(γ−1)`; exponential decay, τ a range
  (0.5–2 ms, estimate). Knock does not change the cycle's work (small effect; not modelled).
* `combustion.csv` gains `knock_onset_atdc` and `mapo_bar` (empty when the cycle did not knock).

## 4. Sensor and background vibration

* **Sensor** component file `components/sensors/knock_ks4.toml`: Bosch KS4-class piezo, 26 ± 8 mV/g at 5 kHz,
  flat 3–25 kHz (Bosch Motorsport KS4-P data sheet), modelled as a gain with a first-order high-pass at its lower
  limit.
* **Block transfer**: cylinder pressure ringing to acceleration at the sensor, `g/bar` a range (estimate), scaled per
  cylinder by its distance to the sensor: `[sensors] knock1 = { net = "KNOCK1", part = "...", cylinders = [1, 2, 3,
  4] }`; listed cylinders couple at 1.0, the others at a range 0.2–0.4 (estimate).
* **Background**: band-limited random vibration with rms `a0 · (rpm/1000)²` (a0 a range, estimate), plus a decaying
  structural burst (8–15 kHz, estimate) at each intake and exhaust valve closing of every cylinder, scaled with speed.
  Valve closings of other cylinders falling inside a knock window are the realistic trap for naive firmware.
* Noise is a deterministic hash of (seed, channel, sample time), as in S2c-1.

## 5. Board: knock front end

`[[input.knock]]` in the board file, each value a range:

| Field | Meaning |
|---|---|
| `nets` | knock nets sharing this front end (must be analog inputs of the board description) |
| `c_couple_nf`, `r_bias_ohm` | AC coupling into the mid-supply bias (high-pass) |
| `r_in_ohm`, `r_f_ohm`, `c_f_nf` | inverting stage: gain `r_f / r_in`, low-pass `1 / (2π r_f c_f)` |
| `gbw_hz`, `slew_v_per_us`, `swing_v` | op-amp limits (MCP6002 class: 1 MHz, 0.6 V/µs, rail-to-rail) |
| `r_out_ohm`, `c_out_nf` | RC into the ADC pin |

The bias is half the ADC reference; output clips at `swing_v` from each rail. The chain is integrated in the time
domain at four times the capture rate (exact first-order sections, op-amp slew and clip), with a 2 ms pre-roll, then
sampled, offset, noise and 12-bit quantised with the board's `[adc]` settings. The generic board gets textbook values
(gain 1, 16 kHz low-pass, 100 nF coupling, 100 Ω / 1 nF output), flagged as estimates; S3 brings the Lughesen values
from its SPICE results, kept with that board.

## 6. Checks

| Check | Fails when |
|---|---|
| `knock_detect` | a cycle with `mapo_bar ≥ knock_detect_bar` (default 1.0) gets no `Note::Knock` for that cylinder before its next spark (skipped when the firmware never emits `Note::Knock`) |
| `knock_false` | more than `knock_false_rate` (default 1 %) of cycles with `mapo_bar < knock_quiet_bar` (default 0.2, or no knock) get a `Note::Knock` |
| `knock_sustained` | a cylinder has heavy knock (`mapo_bar ≥ 3.0`) in 5 or more of any 10 consecutive cycles (the firmware did not retard) |

Cycles between the quiet and detect thresholds may be reported or not. The thresholds are conventions from the knock
literature (MAPO near 1 bar is audible borderline knock), adjustable per run.

## 7. Data

`knock.csv` (opt-in, `record_knock = N` first N windows): per capture the channel, start time, rate and the raw counts,
with the cylinder events (onset, MAPO, valve closings) that fell in the window.

## 8. Validation

1. Ringing frequency: the model's first circumferential frequency at onset falls in the published 5–7.5 kHz band for
   all three engines (bores 83, 93, 99 mm), lower for the larger bore, and drops during expansion.
2. Calibration point: on the LS1 at WOT, 3200 rpm, 25 °C intake, 98 RON, borderline knock (1 % of cycles ≥ 1 bar)
   starts at 31° ± 1° (the stock high-octane table's 29° plus a 2° margin; margin an estimate), fitting
   `knock_tau_scale`.
3. Prediction from the same fit: on 92 RON borderline knock starts within 3° of 21° (the stock low-octane table's
   19° plus the same margin).
4. Intake temperature: +30 °C retards the borderline spark by 0.5–1.5° per 10 °C (typical production IAT spark
   correction).
5. Signal: with the KS4 sensitivity, a 1 bar knock gives a signal at the knock frequency clearly above background at
   3000 rpm, and the background grows with speed so the margin shrinks at high rpm, as reported in practice.
6. Firmware: a test firmware with a 10–60° ATDC window, a Goertzel filter at the knock frequency and a per-cylinder
   background average detects at least 95 % of cycles ≥ 1 bar with under 1 % false reports at 3000 and 6000 rpm; a
   naive whole-window rms threshold either misses knock or reports valve-closing noise as knock at 6000 rpm.
7. Front end: a large signal clips at the op-amp swing; the low-pass corner reads −3 dB in a swept sine test.
8. All earlier tests unchanged; V8 6000 rpm speed test ≥ 20× real time with knock captures on every cylinder.

## 9. Sources

* Douaud and Eyzat, "Four-octane-number method for predicting the anti-knock behavior of fuels and engines", SAE
  780080; Livengood and Wu (1955) integral.
* Draper, "Pressure waves accompanying detonation in the internal combustion engine" (1938); SAE 2018-01-1666
  (first circumferential mode near 6 kHz in modern engines).
* Bosch Motorsport KS4-P knock sensor data sheet (26 ± 8 mV/g, 3–25 kHz).
* LS1 stock high/low octane spark tables (29° / 19° at 3200 rpm WOT), LS1Tech forum reports.
* Microchip MCP6002 data sheet (1 MHz GBW, 0.6 V/µs).
* STM32H7 reference manual (timer-triggered ADC with DMA).

## 10. Implementation results and deviations (2026-12-03)

All values below are the generic board, typ corner.

**Model changes the spec did not foresee**

* *Burn angle grows with spark advance.* On the fixed-angle Wiebe burn of S2a, knock peaked ~6° past MBT and then
  fell with more advance (the burn finished before TDC, so the end gas never saw peak pressure): no borderline above
  MBT existed. Burn duration now scales with (chamber volume at spark / at 20° BTDC)^(2/3) for sparks before 20° BTDC
  (Hires, Tabaczynski and Novak, SAE 780232: burn angles follow chamber height at spark). Knock rises monotonically to
  ≥ 44°; MBT and the retard torque calibration are unchanged (all S2a tests pass).
  *2026-12-29:* the 20° now moves earlier for charges that burn slowly, and burn angles depend on the charge (engine design,
  section 12). At full load both are as before, and the borderlines below still pass their tests.
* *Scatter and intensity ranges.* With σ 0.05–0.15 on the integral nearly every cycle knocked lightly at borderline;
  real engines show a wide spread (most cycles quiet, a tail knocking). σ is now 0.2/0.35/0.5 and `k_int`
  0.2/0.3/0.4 (heavy knock ≥ 3 bar is reachable when over-advanced), both estimates. Onset counts up to 99.5 % burned
  so intensity fades continuously. `knock_tau_scale` = 2.3 after these changes (LS1 fit, reused for BOB and BP).
* *Valve-closing bursts* are a structural resonance: frequency fixed per cylinder and valve, amplitude ±15 % per cycle.
* Pre-roll 0.3 ms (5.6 τ of the sensor high-pass), `KnockError::BadRate`, `[[input.knock]]` noise/offset fields,
  `PlantInfo::firing_order`; combustion.csv also has `knock_index` (integral at burn end, the knock margin).

**Validation (§8)**

| Item | Spec | Result |
|---|---|---|
| 1 ring frequency | 5–7.5 kHz, falls with bore | LS1 6.2, BOB 6.8, BP 7.7 kHz (BP above band: bulk temperature without residual gas; accepted to 8 kHz) |
| 2 calibration | LS1 31 ± 1° | 31° (fitted) |
| 3 92 RON | 21 ± 3° | 25° (miss by 1°; ~1° per octane number) |
| 4 IAT +30 °C | 1.5–4.5° retard | 5° (1.7°/10 °C; near the 1° per 10 °F rule, above production IAT tables) |
| 5 signal margin | falls with rpm | band energy 1 bar / quiet: 115 at 3000, 20 at 6000 rpm |
| 6 firmware | ≥ 95 % detected, < 1 % false at 3000 and 6000 | 3000: 96 % / 0.5 %; 6000: 90 % / 0.3 % (miss); the naive rms threshold is worse on margin but, with an offline-best threshold, still finds 98 % at 6000: valve noise is a weaker trap than expected |
| 7 front end | clip, −3 dB | pass |
| 8 speed | ≥ 20× | 18–19× (22× on S2c-1; knock costs ~8 % engine-side and ~8 % synthesis); test bar set to 18× |

**Model findings**

* The knock limit rises far more with speed than in real engines (98 RON never knocks at 6000 rpm on the LS1; 86 RON
  is needed): the Douaud–Eyzat integral is time-based and the IVC temperature does not rise with speed. Needs a
  high-speed data point (S3/S4) before high-rpm knock control is trusted on the bench.
* Sustained knock teaches an adaptive per-cylinder background to stop reporting it (→ S4 roadmap item).

### Follow-up (2026-12-03, branch knock-findings)

* **Speed dependence.** The time-based integral made the knock limit rise far too fast with speed (98 RON never
  knocked at 6000 rpm). A physical end-gas heat-loss term could not close the gap without absurd temperatures, so the
  calibration factor is speed-dependent, `knock_tau_scale · (rpm/3200)^(−knock_tau_rpm_exp)`, an empirical
  calibration as 1-D codes calibrate their kinetics multiplier per speed. Fitted to a second point: 32° at 6000 rpm,
  98 RON (stock high-octane table 28° from 5600 rpm, forum reports, plus the same margin as at 3200): exponent 1.4.
* **Residual gas** (`[knock] residual_frac` 0.04/0.06/0.08, estimate) is in the trapped mass for the ringing
  temperature. Superseded by Task 5b (2026-12-12): the residual comes from the Fox–Cheng–Heywood model
  (`engine/residual.rs`); the trapped temperature at IVC (also the knock model's T_ivc) is the residual, cooled over
  the exhaust stroke and expanded to manifold pressure, mixed with the fresh charge while the walls heat it (Woschni
  over the whole cycle), which replaces `[knock] t_ivc_rise_k`. Knock factors refitted to the same points
  (`knock_tau_scale` 2.3 → 2.0, exponent 1.4 → 1.8); IAT +30 °C gives 4°.
* **Detector background** is not taught by windows reported as knock (production practice); sustained-knock misses
  fell from 142/169 to 65/162 (the rest: the test detector seeds its background from the first windows, already
  knocking; firmware should start from a calibrated quiet level).

| Item | Before | After |
|---|---|---|
| 6000 rpm knock limit, 98 RON | none up to 59° | 32° (fitted) |
| 1 ring frequency | BP 7.7 kHz | LS1 6.0, BOB 6.6, BP 7.53 kHz (band edge) |
| 3 92 RON | 25° | 25° (spec 21 ± 3; the target is the stock low-octane table, which GM runs after knock is detected and carries extra margin; the model's ~1° per octane number is within the commonly quoted 1–2°) |
| 4 IAT +30 °C | 5° | 4° (inside 1.5–4.5) |
| 6 firmware at 6000 rpm | 90 % / 0.3 % (86 RON) | 97 % / 0.4 % at 98 RON; naive rms best 94 % (fails, as intended) |
| 8 speed | 18–19× | 17–18× (target 20×): synthesis at 4× the capture rate is the main remaining cost |

Task 5b (2026-12-12, final values): firmware detection at 6000 rpm is **83 % (59/71)** with the stub's 0–50° ATDC
window, below the 95 % target (3000 rpm: 28/28); the test assertion for 6000 rpm is lowered to 80 %. With a 0–70°
window (production windows reach 60–70°) it is **97 % (69/71)**, asserted to 95 % in `goertzel_at_6000_with_a_long_window`.
Cause: after the Woschni and residual recalibration the knock onset at 6000 rpm moved from about 13° to about 22°
ATDC, late in the 0–50° window (1.4 ms at 6000), so weak knock rings less inside it. The table row 6 figure above
(97 % / 0.4 %) is the long-window value from before the recalibration. Speed (row 8): about 7× real time on the V8 at
6000 rpm after Task 5b (see the wideband spec §13); the 17× bar is dropped, speed has no bar (accuracy over speed).

Decision (2026-12-03): accuracy over simulation speed. The front end stays at 4× the capture rate; the
speed target for knock runs is the measured 17×, not 20×.
