//! Test driver for the wideband (L9780 + Bosch LSU 4.9), run by the stub firmware (spec §9.7). S4 replaces it with
//! the real firmware's driver.
//!
//! * L9780 set-up at init: CCS off (cold cells: a clean current lifts INRC to VCCA, STBS2), INRCGAIN 0, TGEN 1
//!   (the sensor's trim resistor in Rtot), SAMP for the λ range, PG1 on, MCP 00 (10 ms cycle). ITPT/CBT/ISPT:
//!   the data sheet gives their timing formulas (table 16) but no application values. This driver keeps the
//!   measurement short, because the heater gate is frozen while it runs: ITPT 25 (the shortest pulse, tR 50 TOSC),
//!   CBT 0 and ISPT 0 (the power-on defaults), 288 TOSC in all (≤ 76 µs at 3.8 MHz). Any heater edge falling in
//!   that window waits for its end, so each PWM period's on-time can grow by up to the window: the on-fraction is
//!   set that much under the target.
//! * Ri from each cycle's RCIMP1/RCIMP2 pair: the RCT1 pulse loads the reference cell with RRCT1, so
//!   `Ri = RRCT1 · (RCIMP1 / RCIMP2 − 1)`, whatever the cell voltage and clean current (both counts scale alike).
//! * Once Ri < 1.5 × 300 Ω: the VCCS on (pull-downs off) with the 20 µA clean current (CCS 0010, Bosch's reference
//!   pumping current); STGINRC once that has applied (a later cycle).
//! * Heater, Bosch TPI §1.6 / §4.3.2: off until the engine runs; V_eff ≤ 2 V for `dew_s` (the condensation phase: a
//!   real ECU uses a time/temperature model); then 8.5 V rising 0.4 V/s to at most 13 V (at most 25 s above 12 V)
//!   until Ri reaches 300 Ω; then a PI loop on the ceramic temperature read from Ri through the Bosch Ri curve
//!   (TPI §3.4; Ri is steep and nonlinear in temperature, the curve linearises the loop), target 780 °C (Ri 300 Ω),
//!   V_eff ≤ 12 V, the integrator starting at the TPI §1.5 nominal 7.5 V. Each target is held 2 % under the limit (the
//!   battery reading's error). On-fraction = (V_eff / V_bat)² (TPI §1.5 note); the pin is active low.
//! * λ from the FV conversion: `Ip = (zero − FV) · VCCA / (1024 · Gsa · Rtot)`, the zero measured with the VCCS off,
//!   the mean of the last four cycles, then the Bosch Ip table; `Note::Lambda` each cycle once in closed loop.
//! * Faults: OCH, STGH, STBH, STBS1–3, or STGRC with no reference cell voltage on RCIMP1 (STGRC alone also sets in
//!   rich-to-lean steps; STGSNS is set in normal running near λ 1, §5.3, and is not a fault) latched three times in
//!   a row across CLEARFLTs → `Note::SensorFault` on the FVOUT net; then CLEARFLT once a second.
use crate::boardfile::Board;
use crate::wideband::l9780::{inreg, status, Field};
use lughesen_hal::*;
use serde::{Deserialize, Serialize};

/// What the driver does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum WbMode {
    /// The Bosch heater strategy and the diagnostics.
    #[default]
    Bosch,
    /// Full heater at key-on until the operating point (no condensation phase, no ramp).
    NaiveHeater,
    /// The Bosch heater strategy, but faults are never reported or cleared.
    IgnoreDiag,
}

fn dew_s() -> f64 { 60.0 }
fn samp() -> u8 { 0b111 }

/// `[stub] wideband = { mode = "bosch", dew_s = 60.0 }`.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WbDriver {
    #[serde(default)]
    pub mode: WbMode,
    /// Condensation phase after the engine starts, s (heater V_eff ≤ 2 V).
    #[serde(default = "dew_s")]
    pub dew_s: f64,
    /// SAMP[2..0]: the FV scaling gain (table 11; 111 = 12).
    #[serde(default = "samp")]
    pub samp: u8,
}

impl Default for WbDriver {
    fn default() -> Self { WbDriver { mode: WbMode::Bosch, dew_s: dew_s(), samp: samp() } }
}

/// Bosch LSU 4.9 pump current at 780 °C and 1013 hPa, [λ, Ip mA]: the Motorsport sheet's table (2026) and TPI §3.1
/// for air (2.54 mA). The firmware's own copy of the data sheet.
const IP_TABLE: [(f64, f64); 25] = [(0.650, -2.000), (0.700, -1.602), (0.750, -1.243), (0.800, -0.927), (0.822, -0.800),
    (0.850, -0.652), (0.900, -0.405), (0.950, -0.183), (0.970, -0.106), (0.990, -0.040), (1.003, 0.0), (1.010, 0.015),
    (1.050, 0.097), (1.100, 0.193), (1.132, 0.250), (1.179, 0.329), (1.429, 0.671), (1.701, 0.938), (1.990, 1.150),
    (2.434, 1.385), (3.413, 1.700), (5.391, 2.000), (7.506, 2.150), (10.119, 2.250), (f64::INFINITY, 2.54)];
/// L9780 application network (data sheet Figure 13, "sensor B"): Rout 61.9 Ω ∥ the LSU trim 113 Ω (TGEN = 1);
/// RRCT1 442 Ω (table 19); VCCA 5 V.
const RTOT_OHM: f64 = 61.9 * 113.0 / (61.9 + 113.0);
const R_TEST_OHM: f64 = 442.0;
const VCCA: f64 = 5.0;
/// Scaling gain by SAMP (table 11).
const GSA: [f64; 8] = [1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0];
/// Ri operating point (TPI §1.3) and the VCCS switch-on point.
const RI_TARGET: f64 = 300.0;
const RI_VCCS_ON: f64 = 1.5 * RI_TARGET;
/// Ri above this with the VCCS on: the sensor has gone cold; VCCS and clean current off again.
const RI_VCCS_OFF: f64 = 3.0 * RI_TARGET;
/// Smallest RCIMP1 count that still gives an Ri (a cell voltage of about 25 mV through the RCT2 path).
const RCIMP_MIN: u64 = 20;
/// Bosch TPI §1.6 limits, held `MARGIN` under.
const V_COND: f64 = 2.0;
const V_START: f64 = 8.5;
const V_RAMP: f64 = 0.4;
const V_MAX: f64 = 13.0;
const V_CONT: f64 = 12.0;
const MAX_ABOVE_CONT_MS: u32 = 25_000;
const MARGIN: f64 = 0.98;
/// Bosch TPI §3.4 Ri curve, [°C, Ω] (digitised; the firmware's copy), interpolated in ln Ri.
const RI_CURVE: [(f64, f64); 7] = [(630.0, 1000.0), (700.0, 560.0), (780.0, 300.0), (900.0, 160.0), (1000.0, 100.0),
    (1100.0, 72.0), (1200.0, 58.0)];
const T_TARGET_C: f64 = 780.0;
/// Temperature PI loop. Plant: about 200 K per heater volt near 7.5 V (2V/R W per V, ~10 mW/K to the surroundings in
/// still air) with a thermal time constant of 10-20 s in exhaust flow: proportional 0.2 V/K, integral time 5 s (tuned on a lumped model of the plant).
const KP_V_PER_K: f64 = 0.2;
const TI_S: f64 = 5.0;
/// Integrator start: the TPI §1.5 nominal heater voltage at the operating point.
const V_NOMINAL: f64 = 7.5;
/// Measurement window with ITPT 25, CBT 0, ISPT 0 (the L9780 cycle steps, table 16), TOSC, and the slowest oscillator.
const FREEZE_TOSC: f64 = 288.0;
const FOSC_MIN_HZ: f64 = 3.8e6;
/// Engine running: decoder synced and above this speed.
pub const RUN_RPM: f64 = 400.0;
/// Engine stopped this long: heater off.
const STOP_MS: u32 = 1000;
/// Poll the L9780 every this many ms.
const POLL_MS: u32 = 2;
/// Fault confirmation: latched this many times in a row across CLEARFLTs; retry period once reported.
const CONFIRM: u32 = 3;
const RETRY_MS: u32 = 1000;
/// Clean statuses that end a fault episode.
const CLEAN_CYCLES: u32 = 5;
/// FV cycles averaged for λ, and cycles after VCCS on before λ is reported (FV filter RFV·CFV ≈ 24 ms, 5 τ).
const FV_AVG: usize = 4;
const FV_SETTLE_CYCLES: u32 = 15;

const FAULTS: [Field; 6] = [status::OCH, status::STGH, status::STBH, status::STBS1, status::STBS2, status::STBS3];
/// RCIMP1 at or below this (≈ 25 mV on the cell): the reference cell line is at ground. A lean transient leaves
/// about 0.1 V (≈ 16 counts).
const RCIMP_SHORT: u64 = 4;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// Engine not running: heater off.
    Off,
    /// Condensation phase since this ms.
    Condense(u32),
    /// Heat-up ramp since this ms.
    Ramp(u32),
    /// Closed loop on Ri (the PI integrator, V).
    Closed(f64),
}

/// The driver's state inside the stub firmware.
pub struct WbState {
    cfg: WbDriver,
    dev: SpiDev,
    heater: OutputId,
    /// Heater on-fraction the measurement freeze can add per PWM period.
    freeze_frac: f64,
    lambda_ch: AnalogId,
    /// VBATT_SNS and its divider gain (battery V per ADC V).
    vbat: Option<(AnalogId, f64)>,
    ms: u32,
    phase: Phase,
    stopped_ms: u32,
    above_cont_ms: u32,
    v_eff: f64,
    /// Configuration frame (everything but CLEARFLT).
    word: u64,
    busy: bool,
    clear_next: bool,
    /// The transfer running carries CLEARFLT: its reply was latched before the clear.
    clear_sent: bool,
    vccs_on: bool,
    /// New cycles seen since the VCCS was switched on.
    vccs_cycles: u32,
    last_count: Option<u64>,
    ri: Option<f64>,
    /// FV count with the VCCS off (sum, n): the zero of Ip.
    zero: (f64, u32),
    fv: std::collections::VecDeque<f64>,
    /// Fault episode: confirmations, reported, clean statuses since, next retry.
    confirms: u32,
    reported: bool,
    clean: u32,
    retry_at: Option<u32>,
}

impl WbState {
    pub fn new(cfg: WbDriver, board: &Board) -> Self {
        let wb = board.wideband.as_ref().expect("a wideband driver needs the board's [wideband] controller");
        let vbat = board.analog.iter().find(|a| a.net == "VBATT_SNS").and_then(|a| {
            Some((AnalogId::find(&a.net)?, a.r_shunt_ohm.map_or(1.0, |sh| (a.r_series_ohm + sh) / sh)))
        });
        let w = [
            (inreg::CB, 0b10),
            (inreg::VCCSPD, 1),
            (inreg::VCCSCAP, 0b11_1111),
            (inreg::TGEN, 1),
            (inreg::SAMP, cfg.samp as u64 & 0b111),
            (inreg::ITPT, 25),
            (inreg::PG1EN, 1),
        ]
        .iter()
        .fold(0u64, |w, &(f, v)| f.put(w, v));
        WbState {
            dev: SpiDev::find(&wb.cs).expect("checked at board resolve"),
            heater: OutputId::find(&wb.heater).expect("checked at board resolve"),
            freeze_frac: FREEZE_TOSC / FOSC_MIN_HZ * wb.heater_pwm_hz.max,
            lambda_ch: AnalogId::find(&wb.fvout).expect("checked at board resolve"),
            vbat,
            ms: 0,
            phase: Phase::Off,
            stopped_ms: 0,
            above_cont_ms: 0,
            v_eff: 0.0,
            word: w,
            busy: false,
            clear_next: false,
            clear_sent: false,
            vccs_on: false,
            vccs_cycles: 0,
            last_count: None,
            ri: None,
            zero: (0.0, 0),
            fv: std::collections::VecDeque::new(),
            confirms: 0,
            reported: false,
            clean: 0,
            retry_at: None,
            cfg,
        }
    }

    pub fn init<H: Hal>(&mut self, hal: &mut H) {
        if self.cfg.mode == WbMode::NaiveHeater {
            self.v_eff = f64::INFINITY;
        }
        self.drive_heater(hal);
    }

    fn battery<H: Hal>(&self, hal: &H) -> f64 {
        match self.vbat {
            Some((ch, k)) => hal.adc(ch) as f64 / 4095.0 * hal.adc_vref() as f64 * k,
            None => 14.0,
        }
    }

    fn drive_heater<H: Hal>(&mut self, hal: &mut H) {
        let vb = self.battery(hal).max(1.0);
        let on = ((self.v_eff / vb).powi(2) - self.freeze_frac).clamp(0.0, 1.0);
        hal.set_pwm(self.heater, (1.0 - on) as f32);
    }

    /// Every 1 ms tick; `running`: the engine runs (decoder synced, above cranking speed).
    pub fn on_tick<H: Hal>(&mut self, hal: &mut H, running: bool) {
        self.ms += 1;
        self.heater_strategy(running);
        self.drive_heater(hal);
        if self.retry_at.is_some_and(|r| self.ms >= r) {
            self.retry_at = None;
            self.clear_next = true;
        }
        if self.ms.is_multiple_of(POLL_MS) && !self.busy {
            let clear = std::mem::take(&mut self.clear_next);
            let w = inreg::CLEARFLT.put(self.word, clear as u64);
            if hal.start_spi(self.dev, &w.to_be_bytes()).is_ok() {
                self.busy = true;
                self.clear_sent = clear;
            }
        }
    }

    fn heater_strategy(&mut self, running: bool) {
        self.stopped_ms = if running { 0 } else { self.stopped_ms + 1 };
        let t = |since: u32| (self.ms - since) as f64 * 1e-3;
        if self.cfg.mode == WbMode::NaiveHeater && matches!(self.phase, Phase::Off | Phase::Condense(_) | Phase::Ramp(_)) {
            // full power from key-on to the operating point
            self.v_eff = f64::INFINITY;
            if self.ri.is_some_and(|r| r <= RI_TARGET) {
                self.phase = Phase::Closed(V_NOMINAL);
            }
            return;
        }
        if self.stopped_ms >= STOP_MS {
            self.phase = Phase::Off;
        }
        self.phase = match self.phase {
            Phase::Off if running => Phase::Condense(self.ms),
            Phase::Condense(s) if t(s) >= self.cfg.dew_s => Phase::Ramp(self.ms),
            Phase::Ramp(_) if self.ri.is_some_and(|r| r <= RI_TARGET) => Phase::Closed(V_NOMINAL),
            p => p,
        };
        self.v_eff = match self.phase {
            Phase::Off => 0.0,
            Phase::Condense(_) => V_COND * MARGIN,
            Phase::Ramp(s) => {
                let cap = if self.above_cont_ms >= MAX_ABOVE_CONT_MS { V_CONT } else { V_MAX };
                ((V_START + V_RAMP * t(s)) * MARGIN).min(cap * MARGIN)
            }
            Phase::Closed(_) => self.v_eff,
        };
        self.above_cont_ms = if self.v_eff > V_CONT * MARGIN { self.above_cont_ms + 1 } else { 0 };
    }

    /// One PI step per measurement cycle (10 ms) in closed loop.
    fn pi_step(&mut self) {
        let (Phase::Closed(i), Some(ri)) = (self.phase, self.ri) else { return };
        let e = T_TARGET_C - temp_of_ri(ri);
        let hi = V_CONT * MARGIN;
        let i_new = (i + KP_V_PER_K * e * 0.01 / TI_S).clamp(0.0, hi);
        self.v_eff = (i_new + KP_V_PER_K * e).clamp(0.0, hi);
        self.phase = Phase::Closed(i_new);
    }

    pub fn on_spi_done<H: Hal>(&mut self, hal: &mut H, dev: SpiDev) {
        if dev != self.dev {
            return;
        }
        self.busy = false;
        let Ok(b) = <[u8; 8]>::try_from(hal.spi_rx(dev)) else { return };
        let s = u64::from_be_bytes(b);
        if status::CB.get(s) != 0b10 || status::REG.get(s) != 0 {
            return; // not a status (bus fault): ignore the frame
        }
        if !std::mem::take(&mut self.clear_sent) {
            self.diagnose(hal, s);
        }
        let count = status::COUNT.get(s);
        if self.last_count == Some(count) {
            return;
        }
        self.last_count = Some(count);
        self.measure(hal, s);
    }

    fn diagnose<H: Hal>(&mut self, hal: &mut H, s: u64) {
        if self.cfg.mode == WbMode::IgnoreDiag {
            return;
        }
        // STGRC also sets while the cavity runs lean in a rich-to-lean step (the reference cell drops below 200 mV
        // for as long as the pump loop lags, hundreds of ms): it counts only with no cell voltage at all on RCT2
        let stgrc = status::STGRC.get(s) == 1 && status::RCIMP1.get(s) <= RCIMP_SHORT;
        if stgrc || FAULTS.iter().any(|f| f.get(s) == 1) {
            self.clean = 0;
            if self.reported {
                if self.retry_at.is_none() {
                    self.retry_at = Some(self.ms + RETRY_MS);
                }
                return;
            }
            self.confirms += 1;
            if self.confirms >= CONFIRM {
                self.reported = true;
                hal.note(Note::SensorFault { ch: self.lambda_ch });
                self.retry_at = Some(self.ms + RETRY_MS);
            } else {
                self.clear_next = true;
            }
        } else {
            self.clean += 1;
            if self.clean >= CLEAN_CYCLES * (10 / POLL_MS) {
                self.confirms = 0;
                self.reported = false;
            }
        }
    }

    fn measure<H: Hal>(&mut self, hal: &mut H, s: u64) {
        let (c1, c2) = (status::RCIMP1.get(s), status::RCIMP2.get(s));
        if c1 >= RCIMP_MIN && c2 < c1 {
            let raw = R_TEST_OHM * ((c1 as f64 + 0.5) / (c2 as f64 + 0.5) - 1.0);
            self.ri = Some(self.ri.map_or(raw, |r| r + 0.2 * (raw - r)));
        } else if !self.vccs_on {
            self.ri = None; // no cell voltage to measure with (cold cells, or lean gas without the pump loop)
        }
        let fv = status::FV.get(s) as f64;
        if self.vccs_on {
            self.vccs_cycles += 1;
            if self.ri.is_some_and(|r| r > RI_VCCS_OFF) {
                self.set_vccs(false);
            }
        } else {
            self.zero = (self.zero.0 + fv, self.zero.1 + 1);
            if self.ri.is_some_and(|r| r < RI_VCCS_ON) {
                self.set_vccs(true);
            }
        }
        if self.vccs_on && self.vccs_cycles == 3 {
            self.word = inreg::STGINRC.put(self.word, 1); // the clean current is in use by now
        }
        self.fv.push_back(fv);
        if self.fv.len() > FV_AVG {
            self.fv.pop_front();
        }
        self.pi_step();
        if self.vccs_on && self.vccs_cycles >= FV_SETTLE_CYCLES && matches!(self.phase, Phase::Closed(_)) && !self.reported {
            let zero = if self.zero.1 > 0 { self.zero.0 / self.zero.1 as f64 } else { 512.0 };
            let mean = self.fv.iter().sum::<f64>() / self.fv.len() as f64;
            let ip_ma = (zero - mean) * VCCA / (1024.0 * GSA[self.cfg.samp as usize & 7] * RTOT_OHM) * 1e3;
            hal.note(Note::Lambda { value: lambda_of_ip(ip_ma) as f32 });
        }
    }

    fn set_vccs(&mut self, on: bool) {
        self.vccs_on = on;
        self.vccs_cycles = 0;
        let w = inreg::VCCSEN.put(self.word, on as u64);
        let w = inreg::VCCSPD.put(w, !on as u64);
        let w = inreg::CCS.put(w, if on { 0b0010 } else { 0 });
        self.word = inreg::STGINRC.put(w, 0);
    }
}

/// Ceramic temperature for an Ri, °C (the Bosch curve, linear in ln Ri, extended along its end segments).
pub fn temp_of_ri(ri: f64) -> f64 {
    let c = &RI_CURVE;
    let k = c.iter().position(|p| p.1 <= ri).unwrap_or(c.len() - 1).clamp(1, c.len() - 1);
    let ((t0, r0), (t1, r1)) = (c[k - 1], c[k]);
    t0 + (ri.ln() - r0.ln()) / (r1.ln() - r0.ln()) * (t1 - t0)
}

/// λ for a pump current, mA: the table inverted, linear in 1/λ; air beyond its end.
pub fn lambda_of_ip(ip_ma: f64) -> f64 {
    let u = |l: f64| if l.is_infinite() { 0.0 } else { 1.0 / l };
    let t = &IP_TABLE;
    let k = t.iter().position(|r| r.1 >= ip_ma).unwrap_or(t.len() - 1).max(1);
    let ((l0, i0), (l1, i1)) = (t[k - 1], t[k]);
    let f = ((ip_ma - i0) / (i1 - i0)).clamp(if k == 1 { f64::NEG_INFINITY } else { 0.0 }, 1.0);
    let uu = u(l0) + f * (u(l1) - u(l0));
    if uu <= 0.0 { f64::INFINITY } else { 1.0 / uu }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SAMP 111 (Gsa 12) keeps the FV conversion inside 0..1023 from λ 0.65 to air, at the ends of the pressure
    /// curves (TPI §3.3: rich +12.5 %, lean +22 % at 2.5 bar) and the trim range (Rtot up to 61.9 ∥ 150 Ω). FVOUT, the
    /// same gain on the 3.3 V ADC, clips below about λ 0.69 (Ip −1.67 mA at the typical Rtot).
    #[test]
    fn samp_12_keeps_fv_counts_in_range_from_0_65_to_air() {
        let g = GSA[samp() as usize];
        let rtot_max = 61.9 * 150.0 / (61.9 + 150.0);
        let count = |ip_ma: f64| 512.0 - g * ip_ma * 1e-3 * rtot_max / VCCA * 1024.0;
        let (rich, lean) = (count(IP_TABLE[0].1 * 1.125), count(IP_TABLE[IP_TABLE.len() - 1].1 * 1.22));
        assert!(rich < 1021.0 && lean > 2.0, "{rich} {lean}");
        let clip_ip = -(3.3 - VCCA / 2.0) / (g * RTOT_OHM) * 1e3;
        assert!((lambda_of_ip(clip_ip) - 0.69).abs() < 0.01, "{}", lambda_of_ip(clip_ip));
    }

    #[test]
    fn ri_curve_inverse() {
        for &(t, r) in &RI_CURVE {
            assert!((temp_of_ri(r) - t).abs() < 1e-9, "{t}");
        }
        assert!(temp_of_ri(2000.0) < 630.0 && temp_of_ri(40.0) > 1200.0);
        assert!((temp_of_ri(400.0) - 743.1).abs() < 0.1, "{}", temp_of_ri(400.0));
    }

    #[test]
    fn table_inverse_hits_the_rows_and_ends_in_air() {
        for &(l, ip) in &IP_TABLE[..IP_TABLE.len() - 1] {
            assert!((lambda_of_ip(ip) / l - 1.0).abs() < 1e-9, "{l} {ip}");
        }
        assert!(lambda_of_ip(2.6).is_infinite());
        assert!(lambda_of_ip(-2.1) < 0.65);
        let l = lambda_of_ip(0.0075);
        assert!(l > 1.003 && l < 1.010, "{l}");
    }
}
