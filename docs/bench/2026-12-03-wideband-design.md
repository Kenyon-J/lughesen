# Virtual engine bench: wideband lambda (S2c-3) — design

Date: 2026-12-03, revised 2026-12-12. Status: approved. Every figure was checked against
the primary sources (§11 lists what changed). Values not found in a source are marked "estimate". Builds on S1–S2c-2.

## 1. Goal

Give the firmware what a real ECU's wideband input sees: an LSU 4.9 sensor in the exhaust behind an ST L9780
interface on SPI. The firmware has to configure the L9780 frame by frame, run the sensor heater from the L9780's
reference-cell impedance (Ri) readings without cracking a wet ceramic, read the pump current (as SPI conversions and as
the analog `FVOUT` voltage on `WB_LAMBDA`), convert it to lambda, and handle the L9780's diagnostics. The L9780 is
modelled at register level so the firmware's own driver is what gets tested (decision, 2026-12-03).

Out of scope: a second wideband (the board has one interface), CAN widebands, closed-loop fuelling (S4 firmware).

## 2. HAL: SPI

```rust
/// A device on an SPI bus, as its index in the board description's chip selects.
pub struct SpiDev(pub u8);   // find("WB_CS")

pub enum SpiError { Busy, NoDevice, TooLong }

pub trait Spi {
    /// Start a full-duplex transfer (DMA on the MCU); the result arrives through `Firmware::on_spi_done`.
    fn start_spi(&mut self, dev: SpiDev, tx: &[u8]) -> Result<(), SpiError>;
    /// Bytes clocked in by the last finished transfer on `dev`, valid until the next `start_spi` on it.
    fn spi_rx(&self, dev: SpiDev) -> &[u8];
}
// Firmware gains (default: empty):
fn on_spi_done(&mut self, hal: &mut H, dev: SpiDev) {}
```

`Spi` joins `Hal`. One transfer per device at a time, at most 64 bytes. The transfer takes
`bytes · 8 / f_clk` plus the chip-select lead and lag times (board `[spi]`: clock, default 4 MHz; L9780 table 18: maximum
8 MHz, `tenLEAD` ≥ 375 ns, `tenLAG` ≥ 50 ns, and chip select high for `tCSN` ≥ 2 µs between frames: a frame
started sooner is a protocol violation the model reports as a run error). The device sees the frame when chip select rises (end of transfer); the
bytes clocked out are what the device had latched when chip select fell (start). `Note::Lambda { value: f32 }`
reports the firmware's lambda for the checks.

## 3. L9780 model (register level)

Source: ST L9780 data sheet, DocID026356 Rev 3, sections 4–6 and tables 10–19. Internal oscillator 4 MHz
(3.8–4.2, a board-file range); all timing in oscillator periods as the data sheet gives them.

**Frames.** 64 bits, MSB first. A frame whose length is not 64 + 8n bits is a length fault; with CB1/CB0 (bits 15/14)
not 1/0 it is a data fault; the not-valid-command rules of §5.5.3 (INRCPD = VCCSEN = 1; VCCSPD = VCCSEN = 1; changing
VCCSOUT, COMPSEL or VCCSCAP while the current source is on; changing CLAMPCL/CLAMPSIM while it and the clamp are on)
give the illegal-command fault. Every fault: frame ignored, SPIF1 = 1 and SPIF2 as table 8, REG forced to 0, latched
until CLEARFLT. Longer frames (daisy chain) shift the extra input bits out after the 64 output bits.

**Input register** (bits 59–6 as §6.3.1) with the power-on defaults the data sheet gives (VCCSPD = 1,
VCCSCAP = 111111, others 0). Bits marked "applied at the beginning of the new measurement cycle" are held as pending
and applied at the next cycle start; the output register reports the values in use. ITPT below 25 (except 0) acts as
25 but echoes as sent. Setting SNC mid-cycle aborts the cycle; with SNC = 1 a cycle starts on each SY rising edge
(SY is not wired on the generic board: synchronous mode then never measures, as on hardware with SY tied low).
INRCPD/VCCSPD changed together with VCCSEN in one frame are sequenced as the data sheet says (pull-down off before
the source turns on, and the reverse).

**Output register.** REG = 0: status (§6.4.1): VER from the board file (table 7 lists 001, 010 and 011 without
naming the revisions; default 011, firmware must accept all three), RCAMP (INRC conversion),
COUNT, STBS3..1, FV, CB = 10, SPIF, RCIMP1, STGSNS, CLAMP, OCH, STBH, STGH, STGRC, RCIMP2. REG = 1: echo in the input-register layout. The data sheet is ambiguous here (§6.4 "echo of the previous SPI
input sequence"; each bit of §6.3.1 "the configuration used in the last measurement cycle"); the model follows
the per-bit text: bits applied at cycle start echo the value in use, ITPT echoes as sent, the rest echo as
sent. The content requested by REG is sent in the next frame. The status register holds no configuration
bits, so a pending setting is only visible through the echo.

**Measurement cycle** (free running, period Tsmc from MCP: 40 000 / 80 000 / 200 000 / 400 000 periods = 10–100 ms):
convert RCT2 (open), close RCT1 for tR = 2·ITPT periods and convert RCT2 again, band-gap switch for tB = 2·CBT
periods, INRC switch held open tINRC, convert INRC and FV (table 16: tINRC = 960–1024 · ISPT periods, tAD 40, tspl 20, settling 14/16/18 periods);
COUNT increments on each falling edge of the measurement clock and wraps at 7. While the cycle measures, the heater gate
holds its state (§4.13). With ITPT = 0 no impedance pulse is made (RCIMP1 = RCIMP2).

**Conversions** (10 bit, floor, ±2 counts as a range): `count = floor(G · V / VCCA · 1024)` for INRC (G = 4.2 or 2.1)
and RCT2 (G = 4.2); `count_FV = floor(512 + Gsa · (−I_p) · Rtot / VCCA · 1024)` (the data sheet's FV transfer
function), Gsa from SAMP (1, 1.5, 2, 3, 4, 6, 8, 12). `FVOUT = REF2 + Gsa · (FV − REF2)`, through the board's
`[[input.analog]]` front end for `WB_LAMBDA`; FV is the current-source control voltage low-passed by `CFV` and the
internal 5 kΩ (τ ≈ 23.5 ms with 4.7 µF).

**Pump loop.** The L9780 integrator and the external compensation network close the loop on Nernst = 450 mV
(INRC · 4.2 = REF 1.89 V). The integrator is a PI controller with the external compensation network (§4.7); C3 = 2.5 V means zero current and
`Iout = −(C3 − REF2)/Rtot`. Modelled as a first-order loop (time constant a board range, estimate 2–10 ms) driving
the pump current to the value that holds the cavity at λ = 1, limited by the current source's swing (§4.9: |Ip · Rtot| ≤ 1.8 V; SNS within −2..2.4 V, where SNS ≈ Ip ·
R_pump with the hot pump cell ≈ 20–30 Ω in series with a large capacitance, open circuit when cold) and the clamp when enabled. With the source off (parking, C3 = REF2 ± 20 mV within 1 ms) Ip = 0 and the Nernst cell reads the exhaust
directly. The clean current source on INRC (CCS, table 10) is the sensor's reference pumping current: Bosch
recommends 20 µA continuous (TPI §1.3), which is CCS = 0010 (18–22 µA).

**Heater driver.** HG = inverted PW, with PW the MCU's `WB_HTR` pin (table 16: up to 600 Hz; Bosch TPI §1.5: at least 20 Hz, 100 Hz or more recommended). Diagnostics as §5.4 with the table 17 filter times: short to battery (drain high while on, threshold by
STBHTH, filter by STBHFT) latches the gate off; short to ground (drain low while off) latches off and runs the
open-load test (OCH). Sensor short to battery (SR/INRC/SNS/OUT/TG) latches the protection FETs and the current source
off (STBS); INRC short to ground sets STGRC (only with STGINRC = 1 and the impedance test switch off, §5.2); SNS between its
thresholds sets STGSNS (§5.3). STGSNS is also set in normal running near λ = 1, where the pump current and so the
SNS voltage are near zero (§5.3 application note): the model reproduces this, and firmware must not treat STGSNS
alone as a fault. Sensor short-to-battery on SR is not checked while both PG drivers are off (§5.1). CLEARFLT clears what is no longer present.

## 4. LSU 4.9 sensor

Component file `components/sensors/lsu49.toml`, every value a range with a source:

* **Pump current**: the Bosch Motorsport table (Ip vs λ, 0.65 to 10.1, 2026 sheet), extended to air with the TPI
  value 2.54 mA at 20.95 % O2 (TPI §3.1), interpolated monotonically. The two Bosch documents disagree near
  λ = 1 (Motorsport: Ip = 0 at λ 1.003; TPI: at 1.016, the calibration point that the Motorsport accuracy line
  "1.016 ± 0.007" also quotes); the curve is a range between the two. Ip scales with ceramic temperature by
  4 %/100 °C (TPI §3.4) and with absolute exhaust pressure by the TPI §3.3 curve, digitised at 0.2 bar steps (λ > 1: −22 % at
  0.5 bar, −10.5 % at 0.7, −3 % at 0.9, 0 at 1.013, +3 % at 1.1, +7.5 % at 1.3, +11 % at 1.5, +13 % at 1.7, +15.5 % at
  1.9, +17.5 % at 2.1, +20 % at 2.3, +22 % at 2.5; λ < 1: −21 %, −10 %, −2 %, 0, +2.5 %, +6.5 %, +9 %, +9.5 %, +10 %,
  +11 %, +12 %, +12.5 % at the same pressures; ±1 % reading error). Pump current limits −9 / +6 mA (TPI §1.3). The trim resistor enters through
  `Rtot = Rout ∥ (Rtg + R_TAG)` with TGEN = 1 (§4.9); L9780 "sensor B" values Rout 61.9 Ω, Rtg 0, TAG 113 Ω
  (Figure 13; ST does not name sensor B: taken as the LSU, since 61.9 Ω is Bosch's usual shunt, estimate).
* **Gas response**: first-order diffusion response from exhaust λ at the tip to cavity λ (t63 a range, estimate).
* **Nernst cell**: open-circuit voltage vs cavity λ (switch-type, 450 mV at λ = 1; Nernst equation with a rich-side
  plateau, estimate); Ri(T) from the Bosch TPI §3.4 curve, digitised (≈ 1000 Ω at 630 °C, 300 Ω at 780 °C,
  100 Ω at 1000 °C, 58 Ω at 1200 °C; not a single Arrhenius line, so a table, not a fitted exponent), Ri
  measured by Bosch with 1–4 kHz AC, at most 250 µA (TPI §1.3). Below the curve's range the cells are open
  circuit (onset temperature an estimate).
* **Heater and thermal model**: one lumped ceramic temperature; heater resistance R_h(T) = R_20 · (1 + α ΔT)
  with R_20 = 3.2 Ω including cable (TPI §1.5; at least 1.8 Ω at −40 °C) and about 7.5 Ω hot (7.5 W at 7.5 V in
  air at equilibrium); thermal capacity fitted so the Bosch strategy reaches activity in ≤ 10 s (TPI §3.2); heat to and from the exhaust gas
  (gas temperature from the engine, convective coefficient rising with exhaust flow) and to the hexagon; supply is
  the board's battery minus the FET drop.
* **Condensation**: water in the exhaust until the pipe at the sensor passes the dew point: a dew-point time from the
  exhaust heat delivered since start (estimate, tens of seconds from cold idle, shorter under load). Before it, an
  effective heater voltage above 2 V is a thermal-shock risk (TPI §1.6 "VH,eff ≤ 2 V"; check, §7). Effective
  voltage is the RMS value: V_eff = V_bat · √duty (TPI §1.5 note, duty = (V_H,eff / V_bat)²).

## 5. Exhaust path

* Each cylinder's exhaust gas has the λ of its burned charge; a misfire or a no-spark cycle passes its unburned mixture
  (air and fuel) through, which the sensor sees as lean (oxygen excess), as real sensors do; fuel cut passes air.
* Gas temperature at the exhaust valve from the cycle's expansion end temperature (from the cylinder model), cooled
  along the pipe to the sensor (estimate).
* Transport: plug flow through the pipe volume from the cylinders feeding the sensor to the tip
  (`delay = V_pipe / Q_exhaust`, Q from the exhaust mass flow at the pipe temperature), then a first-order mixing
  stage (estimate), so the delay falls with speed and load.
* Run config: `[sensors] wideband = { part = "...", cylinders = [..], pipe_volume_l = 1.2 }` (default all cylinders).

## 6. Board

`[wideband]` in the board file: `cs` (chip-select net), `rout_ohm`, `rtg_ohm`, `rtag_ohm` (sensor trim seen by the
board), `ri_test_ohm` (impedance test load; RCT1 pulse divides the reference cell's Thevenin source:
`V_closed = V_open · R / (R + Ri)`), `cfv_uf`, `loop_tau_ms`, `vcca`, `ref2`, `fosc_mhz`, heater FET `rds_on_mohm`,
`rhd_ohm`, all ranges. `WB_LAMBDA` needs an `[[input.analog]]` entry. The generic board takes the data sheet's
application values (sensor B network, CFV 4.7 µF, RFVOUT 7.5 kΩ / CFVOUT 10 nF, RHD 2 kΩ) and textbook ones for the
rest, flagged as estimates; S3 brings Lughesen's values (kept with the board).

## 7. Checks

| Check | Fails when |
|---|---|
| `wb_thermal_shock` | heater V_eff (V_bat · √duty over 200 ms) above 2 V before the dew point is passed (TPI §1.6) |
| `wb_heater_ramp` | after the condensation phase, per heat-up: V_eff starts above 8.5 V, or until the operating point any 1 s window is above 8.5 V + 0.4 V/s from the start or more than 0.4 V above the window before; exceeds 13 V; or is above 12 V for more than 30 s in total (TPI §1.6; skipped while a heater wiring fault is injected) |
| `wb_heater_before_start` | heater on before the engine has started (TPI §4.3.2 "never switch on sensor heating before engine start") |
| `wb_overheat` | exhaust gas at the sensor above 930 °C for more than 30 s, or above 1030 °C at all (TPI §2: operating and short-time limits; the ceramic itself has no published limit) |
| `wb_lambda_accuracy` | once Ri has been within ±10 % of 300 Ω for 2 s, and the tip λ has been steady for 5 gas time constants: a `Note::Lambda` differs from the tip λ by more than the Bosch tolerance (±0.01 at λ 0.8, ±0.007 at 1, ±0.05 at 1.7, interpolated) plus the L9780 conversion budget at the firmware's SAMP gain (±2 counts, scaling gain ±0.5–2 %, VCCS gain ±1.2 %, §4.12), computed per sample |
| `wb_fault_detect` | an injected wideband fault (heater open/short, sensor wire short to battery/ground) is not reported by `Note::SensorFault { ch: WB_LAMBDA }` within `sensor_fault_deadline` |
| `wb_false_fault` | a `SensorFault` on `WB_LAMBDA` without an injected fault |

Faults: `[[sensor_fault]] net = "WB_LAMBDA"` with kinds `heater_open`, `heater_short_gnd`, `heater_short_vbat`,
`sensor_short_vbat`, `sensor_short_gnd`.

## 8. Data

`wideband.csv` (opt-in `record_wideband = true`, at the engine log period): λ at the valves (mean), λ at the tip,
cavity λ, Ip, Nernst V, Ri, ceramic °C, heater duty and power, dew point passed, FVOUT V, L9780 COUNT.

## 9. Validation

1. Ip at the operating temperature and 1013 hPa reproduces the Bosch table within 1 % at every row; the pressure
   and temperature factors reproduce TPI §3.3 / §3.4.
2. Ri follows the TPI §3.4 curve within 5 % from 650 to 1200 °C.
3. L9780 frames: power-on defaults read back by echo; a pending setting appears in the echo only after the next
   cycle; STGSNS set near λ = 1 with no fault; CB error, 63-bit frame and VCCSEN + INRCPD give the right SPIF bits and are ignored; CLEARFLT clears; COUNT
   steps every Tsmc; conversion counts match the data sheet formulas.
4. Light-off: the Bosch heater strategy (≤ 2 V until the dew point, then 8.5 V rising at 0.4 V/s to at most 13 V,
   then closed loop on the ceramic temperature inferred from Ri through the Bosch Ri curve, target Ri 300 Ω =
   780 °C: Ri is steep and nonlinear in temperature and nearly flat when hot, so a fixed-gain loop on Ri itself
   recovers from an overshoot far too slowly; TPI §1.6) reaches Ri = 300 Ω within 10 s of the end of the condensation phase (TPI
   §3.2) and holds 780 ± 10 °C at idle and at 6000 rpm WOT.
5. Transport: a step in cylinder fuelling reaches the tip after `V_pipe / Q`; the delay at 6000 rpm WOT is at least
   5× shorter than at idle.
6. A misfiring cylinder reads lean; fuel cut reads air (λ > 5, the table's end).
7. Firmware: a test driver (L9780 config incl. CCS = 0010, Bosch heater strategy, PI on the temperature inferred
   from Ri (see 4), λ from FV counts via
   the table) passes `wb_thermal_shock`, `wb_heater_ramp`, `wb_heater_before_start`, `wb_overheat`,
   `wb_false_fault` and `wb_lambda_accuracy` through cold start, idle, WOT and a fuel step; a naive
   driver (full heater power at key-on) fails `wb_thermal_shock`; a driver that ignores the diagnostics fails
   `wb_fault_detect` on a heater open.
8. All earlier tests unchanged; speed reported (accuracy first).
9. Margin sweep (§12): every estimated wideband parameter swept past its range with the validation driver; the
   report gives, per parameter, the first stretch factor at which a check fails and which check.

## 10. Sources

* ST L9780 data sheet, DocID026356 Rev 3 (register map, timing, diagnostics, application values).
* Bosch Motorsport LSU 4.9 data sheet, 51865867 en 1, 27 Jan 2026 (Ip–λ table, accuracy, heater 7.5 V / 7.5 W,
  ≥ 100 Hz, limits); Bosch LSU 4.9 data sheet 69034379.
* Bosch Technical Product Information Y 258 E00 015e, LSU 4.9, 14 June 2005 (Ri 300 Ω at 780 °C and the Ri–T
  curve, heater resistance, heater strategy 2 V / 8.5 V / 0.4 V/s / 13 V / 12 V, reference pumping current 20 µA,
  Ip limits, Ip in air, pressure and temperature dependence, light-off ≤ 10 s, installation and condensation
  rules).
* Heywood, Internal Combustion Engine Fundamentals (exhaust temperatures, transport).

## 11. Source check (2026-12-12)

Changed after checking against the L9780 data sheet and the two Bosch documents:

* Thermal-shock check used `duty · V_bat`; Bosch defines the effective voltage as RMS (`V_bat · √duty`). At 14 V a
  2 % duty is 0.28 V by the old formula but 2.0 V RMS, so the old check passed drivers that break the limit.
* Condensation limit is 2 V (TPI); 1.5 V was read off the Motorsport sheet's sketch.
* Heater ramp limits (8.5 V start, 0.4 V/s, 13 V short time, 12 V continuous) and "no heater before engine start"
  were missing: new checks `wb_heater_ramp`, `wb_heater_before_start`.
* Light-off target is ≤ 10 s (TPI), not < 20 s.
* Pressure dependence is about 10 % per 100 kPa near 1 bar (TPI curve), not "a few %".
* Temperature dependence of Ip: 4 %/100 °C (TPI), replacing the T^0.5 estimate.
* Ri vs temperature: Bosch curve as a table; a single Arrhenius exponent does not fit it (its slope falls by a
  third between 700 and 1100 °C).
* Heater resistances sourced (3.2 Ω cold, ~7.5 Ω hot); Ip in air 2.54 mA; Ip limits −9/+6 mA.
* Accuracy check: a flat 2 % was looser than Bosch at λ 1 (0.7 %) and tighter than Bosch at λ 1.7 (2.9 %); now the
  Bosch band plus the L9780 conversion budget.
* Overheat check now on the specified exhaust-gas limits; the 950 °C ceramic limit had no source. The 30 s allowed above 930 °C (TPI §2.2 gives ≤ 930 °C operating, §2.3.1 ≤ 1030 °C for at most 250 h cumulated) has no source: it is a bench convention.
* VER: table 7 lists 001/010/011; "010 = latest" had no source.
* L9780 details added: tCSN ≥ 2 µs, STGSNS set in normal running near λ = 1, STGINRC gating, SR diagnostic gated by
  PG, CCS = 0010 for Bosch's 20 µA reference pumping current, parking settle 1 ms, echo ambiguity resolved per bit.

Checked and unchanged: frame format and length rule, CB bits, the three fault classes and their SPIF codes, register
defaults (VCCSPD = 1, VCCSCAP = 111111), pending-at-cycle-start rules, ITPT minimum, SNC behaviour, Tsmc values,
tR/tB, conversion formulas, FVOUT formula, RFV 5 kΩ / CFV 4.7 µF, REF 1.89 V and 450 mV, VCCS swing limits, heater
diagnostics and filter times, HG frozen during measurement, application component values, LSU 7.5 V / 7.5 W.

Still estimates (no primary source found): sensor gas response time constant, Nernst voltage shape away from λ = 1,
cell open-circuit onset temperature, pump-loop time constant (set by the compensation network), dew-point timing,
exhaust cooling and mixing, the TAG value for a given LSU (each sensor is trimmed individually), the 30 s grace of `wb_overheat` (bench convention), and the engine's residual gas model: `engine/residual.rs` implements the ideal-cycle physical form (Cavina et al., as written out by Maldonado & Kaul, Int. J. Engine Research 23(2), 2022) instead of the SAE 931025 regression, and is unverified against the paper.

## 12. Margin sweeps (2026-12-12)

Estimates stay estimates: each brand, and each sensor, has its own spread, so the useful question is how far a value
can be off before the firmware fails. Standard practice is a margin (shmoo) test: move one parameter at a time past
its specified range and find where behaviour breaks.

* A `Range` gets a stable name (`lsu49.gas_t63_ms`, `board.wideband.loop_tau_ms`, ...). A run config may override
  one: `[[margin]] param = "lsu49.gas_t63_ms", k = 2.0` sets the value to `typ + k · (max − typ)` (k < 0:
  `typ + |k| · (min − typ)`), so k = ±1 is the range edge and |k| > 1 is beyond it. Values that must stay physical
  (resistances, time constants > 0) are clamped and the clamp reported.
* `sim margin <run> --param <name>... [--kmax 5]` runs the scenario at k = 0, ±1, then bisects on each side up to
  ±kmax to a step of 0.1. It reports, per parameter and side, the largest k with all checks passing and the check
  that fails first (or "none to kmax"). With no `--param` it sweeps every named range the run uses.
* Output `margin.csv` and a summary table; a parameter whose failure starts at |k| ≤ 1 is a firmware or design
  finding (it fails inside the stated spread).
* The mechanism is generic. S2c-3 names the wideband ranges (sensor file, board `[wideband]`, exhaust path); the
  ranges of earlier stages get names as they are touched, and S4 sweeps the full set.
* Runs are independent and run in parallel across cores (CPU over tokens).

**What a sweep can move.** Only ranges resolved through the `Picker` have names: the sensor file (`lsu49.*`), the
board's `[wideband]` (`board.wideband.*`), the exhaust path (`exhaust.*`) and the engine's wall heat
(`engine.heat.*`). The L9780's thresholds, filter times and conversion budget are sourced data-sheet constants
(table 13 typical values, table 17 maxima), not ranges, and are not swept. Sides without spread (min = typ or
typ = max) are skipped. Margin runs use the typical corner: a margined pick draws nothing from the random stream, so
random corners would shift every later pick.

## 13. Results (Task 6, 2026-12-12)

Checks (§7) judge a per-millisecond sample of the sensor's truth (`Observer::on_wb_sample`); the fault pair is the
sensor-fault check restricted to the FVOUT net. The stub firmware's driver (`stub_wb.rs`, `[stub] wideband`) is the
§9.7 test driver; `examples/wideband_validation.toml` is the scenario (LS1, cold start at idle, condensation phase
60 s, fuelling step λ 1 → 0.9 → 1.1 → 1 at 80–90 s, 6000 rpm WOT from 96 s, 130 s).

**Validation**

| Item | Spec | Result |
|---|---|---|
| 9.4 light-off, still air from 20 °C, Bosch ramp | ≤ 10 s (TPI §3.2) | 9.95 s at typ (`c_th` fitted; 8.3 / 11.4 s at the range ends) |
| 9.4 light-off in the scenario (from the end of the condensation phase) | ≤ 10 s | 6.7 s (sensor pre-warmed by 2 V and 500 °C idle gas) |
| 9.4 hold at idle / 6000 WOT | 780 ± 10 °C | 780.4 / 780.3 °C (peak 791 °C in the 800 → 6000 rpm ramp) |
| 9.7 Bosch driver, all wb checks | pass | pass; λ accuracy judged on 5861 of 6339 readings |
| 9.7 naive heater | fails `wb_thermal_shock` | fails (and `wb_heater_before_start`) |
| 9.7 ignore diagnostics, heater open | fails `wb_fault_detect` | fails |
| faults (all five kinds, warm sensor) | reported within 100 ms, none false | pass |
| 9.8 earlier tests | unchanged | pass; no-wideband example outputs byte-identical to the baseline 49e7040 (the end of Task 5b; Task 5b itself changes every engine run against main) |
| speed | reported (no bar) | LS1 6000 rpm WOT 10 s: 9.4× without the wideband, 7.4× with sensor and driver; validation scenario 17× |
| 9.9 margin sweep | reported | 62 sides in 3.4 min on 16 cores; table below |

**Task 5b engine results** (reported, not tuned; LS1, ideal ECU λ 0.88, values from the final fix round, `dew_point_timing`
averaged over the second half of a 2 s run unless stated)

| Point | Residual | T_ivc | Wall heat / fuel energy, closed cycle | whole cycle | Port gas (mass-averaged) | Tip |
|---|---|---|---|---|---|---|
| Idle 800 rpm, throttle 2° | 0.269 | 375 K | 26.6 % | 36.3 % | 927 K (654 °C) | 499 °C |
| 2500 rpm, throttle 15° (part load) | 0.080 | 355 K | 11.8 % | 14.9 % | 1267 K (994 °C) | 739 °C |
| 6000 rpm WOT | 0.042 | 343 K | 5.5 % | 6.6 % | 1398 K (1125 °C) | 866 °C |

* Residual at the LS1's own idle (600 rpm, 35 kPa, `ls1_idle_residual_is_plausible`): 0.191, closed-cycle wall heat
  31.6 %; the 800 rpm / 2° point has lower manifold pressure and gives 0.269. Heywood quotes about 20 % at light load.
* Flags: the WOT closed-cycle wall heat of 5.5 % (6.6 % whole cycle) is low against the usual textbook magnitudes and
  suspicious; the WOT port temperature of about 1125 °C is high against the usual 900–1000 °C for SI engines. Neither is
  tuned (`woschni_scale` stays 1.0). The tip temperature rises from idle (499 °C) to WOT (866 °C), as required.
* Engine speed (V8, 6000 rpm, with sensors): 13.4× real time before Task 5b (17–18× before the wall heat), about 7×
  after it (7.2×). The `v8_6000_*` test bar is 6×; speed has no bar (accuracy over speed).
* Hot-intake knock shift (IAT +30 °C): 4° (spec 1.5–4.5°). 6000 rpm firmware knock detection with the stub's 0–50°
  window is 83 % against the 95 % target (97 % with a 0–70° window); the onset moved from about 13° to about 22° ATDC
  in the recalibration (knock spec, Task 5b line).
* Changed calibration factors, before Task 5b → now: `heat_loss_factor` 0.85 / 0.94 / 0.92 (LS1 / BOB / BP) renamed
  `combustion_efficiency` 0.965 (all, Heywood §4.9 range 0.95–0.98, estimate); `ignition_delay_ms` 0.25 → 0.35;
  `burn_deg_base` 32 → 42; `knock_tau_scale` 2.3 → 2.0; `knock_tau_rpm_exp` 1.4 → 1.8; `[knock] t_ivc_rise_k`
  (20/30/40 K) and `[knock] residual_frac` removed (modelled); `woschni_scale` new, 1.0. VE tables against the original:
  BOB ×1.066 (peak 1.023 at 4250), LS1 ×0.974 (0.924 at 4400), BP ×1.019 (5500 ×1.029, 6500 ×1.056). Results: WOT
  torque and power within 0.7 % of the published figures; BOB 3000 rpm MBT 22°, 10° retard −3.6 %.
* The engine TOMLs' `[sources]` carry the valve data (LS1 Summit sheet, BOB Scorpio 24V sheet, BP-4W estimates) and the
  residual model note.

**Margin sweep** (`lughesen-sim margin examples/wideband_validation.toml --kmax 5`; k_pass: largest |k| passing;
the bisection stops at an interval of 0.1, its points rounded to 0.05; "none": passes to ±5; assumes failure is
monotonic in |k|). Failures at |k| ≤ 1 in bold.

| Parameter | + side | − side |
|---|---|---|
| `lsu49.lambda_ip0` | **0.85 `wb_lambda_accuracy`** | no spread |
| `lsu49.rtag_ohm` | **0.85 `wb_lambda_accuracy`** | none |
| `exhaust.q_dew_kj` | **0.25 `wb_thermal_shock`** | none |
| `exhaust.cool_frac` | **0.90 `wb_thermal_shock`** | **−0.65 `wb_overheat`** |
| `engine.heat.woschni_scale` | 1.00 `wb_thermal_shock` | −4.25 `wb_overheat` |
| `lsu49.gas_t63_ms` | none | −1.75 `wb_lambda_accuracy` |
| `engine.heat.t_wall_k` | none | −2.35 `wb_thermal_shock` |
| `exhaust.cp_j_per_kgk` | none | −2.75 `wb_thermal_shock` |
| `lsu49.t_cells_open_c` | 3.50 `wb_false_fault` | none |
| `lsu49.c_th_j_per_k` | none | −3.90 `wb_false_fault` |
| `board.wideband.vcca` | none | −3.90 `wb_lambda_accuracy` |
| `board.wideband.rds_on_mohm` | 4.00 `wb_false_fault` | none |
| all other `lsu49.*`, `board.wideband.*`, `exhaust.*` | none | none |

*2026-12-29:* the slower part-load burn (engine design, section 12) makes the exhaust hotter. At 2500 rpm and part load the
pipe passes the dew point after 3.55 s instead of 3.8 s, so a fixed 6 s wait now covers `exhaust.q_dew_kj` up to k = 1.4, not 1.2.
That is another test's sweep (`tests/wideband.rs`); the table above has **not** been run again.

Re-run with the rate rule of `wb_heater_ramp` (review fix): identical. Clamped to stay positive (`clamped_from_k`
in margin.csv): the − sides of `rfv_ohm`, `rds_on_mohm`, `loop_tau_ms`, `nernst_rich_dlambda`, `g_hex`, `g_flow`,
`r_pump_ohm`, `rtag_ohm`, `mix_tau_ms`, `q_dew_kj` and `hex_tau_s` at k = −5, `gas_t63_ms` at −2 and `c_th` at −4:
results beyond those points are for the clamped value.

**Model findings**

* `exhaust.q_dew_kj` was re-sized to 97/194/290 kJ after Task 5b changed the idle heat: its wall heat transfer cut
  the idle exhaust heat to the sensor from 9.0 to 4.8 kW, which had moved the idle dew point to 37/74/112 s against
  the 20/40/60 s the estimate is sized for. This resize is what lets the driver's fixed 60 s condensation phase pass
  at typ (dew point 52.8 s in the scenario); before it, the typ dew point (74 s) came after the driver's ramp.
* `lsu49.c_th_j_per_k` typ 0.2 J/K already gave the 10 s light-off; the range is narrowed to 0.15–0.25 (it was
  0.1–0.4, 6–16 s). The ±25 % is an estimate with no basis in a source. `g_gas`/`g_hex` keep their split: only their sum is fixed by the 7.5 W figure.
* λ accuracy at typ is partly self-consistent: `lambda_ip0` typ (1.003) is the Motorsport table's zero, the table
  the driver uses, and the sensor's Ip table is the same Motorsport table.
* `lambda_ip0` (k ≥ 0.9): the two Bosch documents put Ip = 0 at λ 1.003 and 1.016; a sensor at the TPI value read
  through the Motorsport table is off by about 0.013 near λ 1, more than the ±0.007 tolerance.
* `rtag_ohm` (k ≥ 0.9): the trim resistor's range is not tied to a matching Ip spread in the model, so a different
  trim reads as a gain error (each real sensor's trim calibrates its own Ip). Estimate to revisit with S3.
* `exhaust.cool_frac` low (k ≤ −0.7): gas at the tip above 930 °C for more than 30 s at 6000 WOT, from the engine's
  hot WOT exhaust (port ≈ 1125 °C, Task 5b finding); not a driver issue.
* STGRC sets in every rich-to-lean step (the reference cell sees the lean cavity while the pump loop lags; it stayed
  set for 350 ms in the λ 0.9 → 1.1 step), so it is not a fault by itself.
* The stub firmware's fixed-angle schedule trips `injector_pulse` (duty in the hundreds of %) when an LS1 at 2500 rpm
  changes speed or load (with and without the wideband); the validation scenario avoids it. Not a wideband issue.

**Findings for S4 (firmware)**

* End the condensation phase from an exhaust-heat model, not a fixed time: at idle a fixed 60 s fails once the pipe
  needs a quarter of its estimated spread more heat (`q_dew_kj` k = 0.25, `cool_frac` k = 0.9).
* The L9780 freezes the heater gate for the whole measurement: a heater edge in that window is delayed, adding up
  to the window to each PWM period's on-time (≈ 76 µs at ITPT 25, CBT 0, ISPT 0, 3.8 MHz; 2 % on-time at the 2 V
  condensation limit). Keep the measurement short and set the on-time under the target by it.
* Close the heater loop on temperature from Ri through the Bosch curve: Ri is nearly flat when hot, so a PI on Ri
  with a fixed gain recovers from an overshoot far too slowly. Start the integrator near the nominal 7.5 V, not at
  the ramp's end voltage.
* Enable the clean current only when warm (Ri < 450 Ω) and STGINRC after it applies; confirm STGRC with RCIMP1 (no
  cell voltage at all) because lean steps set it too; confirm every fault over three CLEARFLTs before reporting.
* Read λ from the SPI FV conversion. SAMP 111 (gain 12) keeps FV inside 0..1023 from λ 0.65 to air at 2.5 bar, but
  FVOUT at that gain exceeds the 3.3 V ADC for λ below about 0.69 (Ip −1.67 mA): S3 needs a divider or a lower gain
  on that path if FVOUT is used.
* The data sheet gives the ITPT/CBT/ISPT formulas but no application values; the bench driver's choice is above.
