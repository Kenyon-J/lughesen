//! The wideband checks (spec §7 of the wideband design) other than the fault pair: heater use against Bosch TPI
//! §1.6 / §4.3.2, exhaust temperature against TPI §2, and the firmware's `Note::Lambda` against the tip λ. They judge
//! the sensor's per-step truth (`Observer::on_wb_sample`).
use super::{CheckLimits, Tally, WbLimits};
use crate::{
    observer::{Check, CheckResult, Ctx, Observer},
    time::Time,
};
use lughesen_hal::Note;

/// Bosch λ tolerance at `lambda`: ±0.01 at λ 0.8, ±0.007 at 1 (the calibration point), ±0.05 at 1.7 (spec §7, from
/// the Bosch Motorsport accuracy lines), linear between; held below 0.8 and proportional to λ above 1.7 (the sheets
/// give no point beyond: an extension).
pub fn bosch_lambda_tol(lambda: f64) -> f64 {
    const PTS: [(f64, f64); 3] = [(0.8, 0.01), (1.0, 0.007), (1.7, 0.05)];
    if lambda <= PTS[0].0 {
        return PTS[0].1;
    }
    if lambda >= PTS[2].0 {
        return PTS[2].1 * lambda / PTS[2].0;
    }
    let k = if lambda < PTS[1].0 { 0 } else { 1 };
    let ((x0, y0), (x1, y1)) = (PTS[k], PTS[k + 1]);
    y0 + (y1 - y0) * (lambda - x0) / (x1 - x0)
}

/// L9780 conversion budget (data sheet §4.12): ±2 counts, scaling amplifier gain ±0.5–2 % (2 % taken), VCCS gain
/// ±1.2 %.
const WB_COUNTS: f64 = 2.0;
const WB_GAIN_ERR: f64 = 0.02 + 0.012;
/// Accuracy is judged once Ri has been within ±10 % of 300 Ω for 2 s and the tip λ steady for 5 gas time constants
/// (spec §7); "steady": within a tenth of the Bosch tolerance of where it settled.
const WB_RI_OHM: f64 = 300.0;
const WB_RI_BAND: f64 = 0.1;
const WB_RI_HOLD_S: f64 = 2.0;
const WB_STEADY_TAU: f64 = 5.0;
const WB_STEADY_FRAC: f64 = 0.1;

/// RMS over the last `n` samples (fewer at the start count as zero).
struct RmsWindow { buf: std::collections::VecDeque<f64>, n: usize, sum: f64 }

impl RmsWindow {
    fn new(n: usize) -> Self { RmsWindow { buf: std::collections::VecDeque::with_capacity(n + 1), n, sum: 0.0 } }
    fn push(&mut self, v: f64) {
        self.buf.push_back(v * v);
        self.sum += v * v;
        if self.buf.len() > self.n {
            self.sum -= self.buf.pop_front().unwrap();
        }
    }
    fn rms(&self) -> f64 { (self.sum.max(0.0) / self.n as f64).sqrt() }
}

/// Samples in `secs` of thermal steps.
fn samples_in(secs: f64) -> usize { (secs / crate::wideband::THERMAL_STEP.as_secs_f64()).round().max(1.0) as usize }

/// Stretches of a condition: `update` says when one has lasted longer than `min` (once per stretch).
#[derive(Default)]
struct Stretch { since: Option<Time>, reported: bool }

impl Stretch {
    fn update(&mut self, t: Time, on: bool, min: Time) -> bool {
        if !on {
            *self = Stretch::default();
            return false;
        }
        let since = *self.since.get_or_insert(t);
        if !self.reported && t - since >= min {
            self.reported = true;
            return true;
        }
        false
    }
}

/// `wb_thermal_shock`: heater V_eff over 200 ms above 2 V before the dew point (TPI §1.6).
pub struct WbThermalShock { t: Tally, rms: RmsWindow, over: Stretch, lim: f64 }

impl Observer for WbThermalShock {
    fn on_wb_sample(&mut self, s: &crate::wideband::WbSample, _: &Ctx) {
        self.rms.push(s.v_eff);
        let v = self.rms.rms();
        if self.over.update(s.t, !s.dew_passed && !s.heater_fault && v > self.lim, Time::ZERO) {
            self.t.hit(s.t, format!("heater V_eff {v:.2} V over 200 ms before the dew point (limit {:.1} V)", self.lim));
        }
    }
}
impl Check for WbThermalShock { fn result(&self) -> CheckResult { self.t.result() } }

/// `wb_heater_ramp` (TPI §1.6), after the dew point, for each heat-up:
/// * it starts (the 200 ms V_eff first above the condensation limit) at most at `start_v`;
/// * until the operating point (Ri within 10 % of 300 Ω), each 1 s window k from the start is within
///   `start_v + ramp·(k+1)` (the envelope) and at most `ramp` above the window before (the rate), so neither a hold
///   followed by a jump nor a drop followed by a fast climb passes;
/// * V_eff (200 ms) at most `max_v` at any time;
/// * above `cont_v` for at most `cont_time` in all per heat-up. TPI: "short time ≤ 30 s (200 h cumulated time)":
///   read as the total time above the continuous limit in one heat-up, so short dips below it do not restart the
///   count.
///
/// A heat-up ends when the engine has stopped (no exhaust flow) and the heater is back under the condensation limit;
/// the next one is judged afresh. Samples with a heater wiring fault in place are skipped.
pub struct WbHeaterRamp {
    t: Tally,
    lim: WbLimits,
    rms: RmsWindow,
    start: Option<Time>,
    start_checked: bool,
    /// Running 1 s window: index from the start, sum of V², samples; and the last finished window's V_eff.
    win: (i64, f64, usize),
    prev_win: Option<f64>,
    op_reached: bool,
    over_max: Stretch,
    /// Time above `cont_v` in this heat-up, and whether it has been reported.
    above_cont: Time,
    cont_reported: bool,
    last_t: Option<Time>,
}

impl WbHeaterRamp {
    fn rearm(&mut self) {
        self.start = None;
        self.start_checked = false;
        self.win = (0, 0.0, 0);
        self.prev_win = None;
        self.op_reached = false;
        self.above_cont = Time::ZERO;
        self.cont_reported = false;
    }

    /// The 1 s window `win` has finished.
    fn judge_window(&mut self, t: Time) {
        let (k0, sum, n) = self.win;
        if self.op_reached || n == 0 {
            return;
        }
        let l = &self.lim;
        let w = (sum / n as f64).sqrt();
        let cap = l.start_v + l.ramp_v_per_s * (k0 + 1) as f64;
        if w > cap {
            self.t.hit(t, format!("heat-up ramp: V_eff {w:.2} V over second {} of the heat-up, above {cap:.2} V \
                ({:.1} V + {:.1} V/s)", k0 + 1, l.start_v, l.ramp_v_per_s));
        } else if let Some(p) = self.prev_win.filter(|p| w > p + l.ramp_v_per_s) {
            self.t.hit(t, format!("heat-up ramp: V_eff rose {:.2} V in second {} of the heat-up ({p:.2} → {w:.2} V), \
                faster than {:.1} V/s", w - p, k0 + 1, l.ramp_v_per_s));
        }
        self.prev_win = Some(w);
    }
}

impl Observer for WbHeaterRamp {
    fn on_wb_sample(&mut self, s: &crate::wideband::WbSample, _: &Ctx) {
        self.rms.push(s.v_eff);
        let dt = self.last_t.map_or(Time::ZERO, |l| s.t - l);
        self.last_t = Some(s.t);
        let v = self.rms.rms();
        if self.start.is_some() && !s.flowing && v <= self.lim.shock_v {
            self.rearm();
        }
        if !s.dew_passed || s.heater_fault {
            return;
        }
        if s.ri_ohm.is_some_and(|r| r <= WB_RI_OHM * (1.0 + WB_RI_BAND)) {
            self.op_reached = true;
        }
        if self.start.is_none() && v > self.lim.shock_v {
            self.start = Some(s.t);
        }
        if let Some(t0) = self.start {
            if !self.start_checked && s.t - t0 >= Time::ms(200) {
                self.start_checked = true;
                if v > self.lim.start_v {
                    self.t.hit(s.t, format!("heat-up starts at {v:.2} V (V_eff over 200 ms), above {:.1} V", self.lim.start_v));
                }
            }
            let k = (s.t - t0).0 / Time::from_secs(1.0).0;
            if k != self.win.0 {
                self.judge_window(s.t);
                self.win = (k, 0.0, 0);
            }
            self.win.1 += s.v_eff * s.v_eff;
            self.win.2 += 1;
        }
        let l = &self.lim;
        if self.over_max.update(s.t, v > l.max_v, Time::ZERO) {
            self.t.hit(s.t, format!("V_eff {v:.2} V (200 ms) above the short-time maximum {:.1} V", l.max_v));
        }
        if v > l.cont_v {
            self.above_cont = self.above_cont + dt;
            if !self.cont_reported && self.above_cont > l.cont_time {
                self.cont_reported = true;
                self.t.hit(s.t, format!("V_eff above {:.1} V for more than {:.0} s in this heat-up", l.cont_v, l.cont_time.as_secs_f64()));
            }
        }
    }
}
impl Check for WbHeaterRamp { fn result(&self) -> CheckResult { self.t.result() } }

/// `wb_heater_before_start`: heater current before the engine's first burned exhaust pulse (TPI §4.3.2).
pub struct WbHeaterBeforeStart { t: Tally, on: Stretch }

impl Observer for WbHeaterBeforeStart {
    fn on_wb_sample(&mut self, s: &crate::wideband::WbSample, _: &Ctx) {
        if self.on.update(s.t, !s.started && !s.heater_fault && s.heater_on > 0.0, Time::ZERO) {
            self.t.hit(s.t, format!("heater on ({:.1} % of the step) before the engine started", s.heater_on * 100.0));
        }
    }
}
impl Check for WbHeaterBeforeStart { fn result(&self) -> CheckResult { self.t.result() } }

/// `wb_overheat`: exhaust gas at the sensor above `gas_max_c` at all, or above `gas_c` for more than `gas_time`
/// (TPI §2.2 / §2.3).
pub struct WbOverheat { t: Tally, lim: WbLimits, over_max: Stretch, over: Stretch }

impl Observer for WbOverheat {
    fn on_wb_sample(&mut self, s: &crate::wideband::WbSample, _: &Ctx) {
        let l = &self.lim;
        if self.over_max.update(s.t, s.gas_c > l.gas_max_c, Time::ZERO) {
            self.t.hit(s.t, format!("exhaust gas at the sensor {:.0} °C, above {:.0} °C", s.gas_c, l.gas_max_c));
        }
        if self.over.update(s.t, s.gas_c > l.gas_c, l.gas_time) {
            self.t.hit(s.t, format!("exhaust gas at the sensor above {:.0} °C for more than {:.0} s", l.gas_c, l.gas_time.as_secs_f64()));
        }
    }
}
impl Check for WbOverheat { fn result(&self) -> CheckResult { self.t.result() } }

/// `wb_lambda_accuracy`: each `Note::Lambda`, once the sensor is at its operating point and the tip λ steady, within
/// the Bosch tolerance plus the L9780 conversion budget at the gain in use, converted to λ by the sensor's slope.
pub struct WbLambdaAccuracy {
    t: Tally,
    steady_s: f64,
    last: Option<crate::wideband::WbSample>,
    ri_ok_since: Option<Time>,
    /// λ the tip settled at, and since when it has stayed near it.
    settled: (f64, Time),
    readings: u64,
    judged: u64,
}

impl WbLambdaAccuracy {
    /// Allowed |reading − tip λ| for a sample's state.
    fn band(s: &crate::wideband::WbSample) -> f64 {
        let ip_err = WB_COUNTS * s.ip_lsb_a + WB_GAIN_ERR * s.ip_a.abs();
        bosch_lambda_tol(s.lambda_tip) + ip_err / s.dip_dlambda.abs()
    }
}

impl Observer for WbLambdaAccuracy {
    fn on_wb_sample(&mut self, s: &crate::wideband::WbSample, _: &Ctx) {
        let ri_ok = s.ri_ohm.is_some_and(|r| (r / WB_RI_OHM - 1.0).abs() <= WB_RI_BAND);
        self.ri_ok_since = if ri_ok { self.ri_ok_since.or(Some(s.t)) } else { None };
        let (l0, _) = self.settled;
        if !s.lambda_tip.is_finite() || !l0.is_finite() || (s.lambda_tip - l0).abs() > WB_STEADY_FRAC * bosch_lambda_tol(l0) {
            self.settled = (s.lambda_tip, s.t);
        }
        self.last = Some(*s);
    }
    fn on_note(&mut self, t: Time, n: &Note, _: &Ctx) {
        let Note::Lambda { value } = n else { return };
        self.readings += 1;
        let Some(s) = self.last else { return };
        let ready = self.ri_ok_since.is_some_and(|r| (t - r).as_secs_f64() >= WB_RI_HOLD_S)
            && (t - self.settled.1).as_secs_f64() >= self.steady_s
            && s.lambda_tip.is_finite() && s.dip_dlambda != 0.0 && !s.fault;
        if !ready {
            return;
        }
        self.judged += 1;
        let (band, err) = (Self::band(&s), *value as f64 - s.lambda_tip);
        if err.abs() > band {
            self.t.hit(t, format!("λ read {value:.4}, tip {:.4}: off by {err:+.4}, band ±{band:.4}", s.lambda_tip));
        }
    }
}

impl Check for WbLambdaAccuracy {
    fn result(&self) -> CheckResult {
        let mut r = self.t.result();
        let stats = format!("{} of {} readings judged", self.judged, self.readings);
        r.detail = Some(match r.detail { Some(d) => format!("{stats}; first: {d}"), None => stats });
        r
    }
}

/// The wideband checks (spec §7) other than the fault pair: heater use against Bosch TPI §1.6 / §4.3.2, exhaust
/// temperature against TPI §2, and the firmware's `Note::Lambda` against the tip λ. `gas_tau_s`: the sensor's gas
/// time constant.
pub fn wideband_checks(gas_tau_s: f64, lim: &CheckLimits) -> Vec<Box<dyn Check>> {
    let l = &lim.wb;
    vec![
        Box::new(WbThermalShock { t: Tally::new("wb_thermal_shock"), rms: RmsWindow::new(samples_in(0.2)), over: Stretch::default(),
            lim: l.shock_v }),
        Box::new(WbHeaterRamp { t: Tally::new("wb_heater_ramp"), lim: l.clone(), rms: RmsWindow::new(samples_in(0.2)), start: None,
            start_checked: false, win: (0, 0.0, 0), prev_win: None, op_reached: false, over_max: Stretch::default(),
            above_cont: Time::ZERO, cont_reported: false, last_t: None }),
        Box::new(WbHeaterBeforeStart { t: Tally::new("wb_heater_before_start"), on: Stretch::default() }),
        Box::new(WbOverheat { t: Tally::new("wb_overheat"), lim: l.clone(), over_max: Stretch::default(), over: Stretch::default() }),
        Box::new(WbLambdaAccuracy { t: Tally::new("wb_lambda_accuracy"), steady_s: WB_STEADY_TAU * gas_tau_s, last: None,
            ri_ok_since: None, settled: (f64::NAN, Time::ZERO), readings: 0, judged: 0 }),
    ]
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{Board, BoardFile, CornerMode, GENERIC};
    use crate::bus::Bus;
    use crate::checks::{Channels, SensorFaultCheck};
    use crate::model::EngineClock;
    use lughesen_board as lb;
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
    use std::collections::HashMap;

    struct Clock;
    impl EngineClock for Clock {
        fn angle_deg(&self, t: Time) -> f64 { (t.as_secs_f64() * 36_000.0).rem_euclid(720.0) }
        fn rpm(&self) -> f64 { 6000.0 }
    }

    use crate::wideband::WbSample;

    /// A warm sensor at λ 1 in 700 °C gas, engine running, dew point passed, heater off.
    fn smp(t: Time) -> WbSample {
        WbSample { t, v_eff: 0.0, heater_on: 0.0, temp_c: 780.0, ri_ohm: Some(300.0), lambda_tip: 1.0, ip_a: 0.0,
            dip_dlambda: 2.1e-3, ip_lsb_a: 5.0 / 1024.0 / (12.0 * 40.0), gas_c: 700.0, dew_passed: true, started: true,
            fault: false, heater_fault: false, flowing: true }
    }

    struct WbRig { checks: Vec<Box<dyn Check>>, board: Board, bus: Bus }

    impl WbRig {
        fn new() -> Self {
            let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
            WbRig { checks: wideband_checks(0.08, &CheckLimits::default()), board, bus: Bus::new() }
        }
        /// One sample per ms from `from` (inclusive) to `to` (exclusive), shaped by `f`.
        fn run(&mut self, from: f64, to: f64, f: impl Fn(&mut WbSample)) {
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            let mut ms = (from * 1e3).round() as i64;
            while (ms as f64) < to * 1e3 {
                let mut s = smp(Time::ms(ms));
                f(&mut s);
                for k in &mut self.checks { k.on_wb_sample(&s, &ctx); }
                ms += 1;
            }
        }
        fn note(&mut self, t: f64, value: f32) {
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            for k in &mut self.checks { k.on_note(Time::from_secs(t), &Note::Lambda { value }, &ctx); }
        }
        fn finish(&mut self, t: f64) -> HashMap<&'static str, CheckResult> {
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            for k in &mut self.checks { k.finish(Time::from_secs(t), &ctx); }
            self.checks.iter().map(|k| { let r = k.result(); (r.name, r) }).collect()
        }
    }

    /// Heater on a 14 V supply at the duty giving RMS `v`.
    fn pwm(s: &mut WbSample, v: f64) {
        s.heater_on = (v / 14.0).powi(2);
        s.v_eff = v;
    }

    #[test]
    fn wideband_checks_pass_a_bosch_heat_up() {
        let mut r = WbRig::new();
        // engine start at 1 s, 2 V until the dew point at 20 s, then 8.4 V rising 0.39 V/s to 12 V, then 7.5 V
        r.run(0.0, 1.0, |s| s.started = false);
        r.run(1.0, 20.0, |s| { s.dew_passed = false; s.ri_ohm = None; pwm(s, 1.9) });
        r.run(20.0, 29.0, |s| { s.ri_ohm = Some(2000.0); let v = 8.4 + 0.39 * (s.t.as_secs_f64() - 20.0); pwm(s, v.min(12.0)) });
        r.run(29.0, 40.0, |s| pwm(s, 7.5));
        for k in 0..100 { r.note(33.0 + k as f64 * 0.05, 1.004); }
        let res = r.finish(40.0);
        for n in ["wb_thermal_shock", "wb_heater_ramp", "wb_heater_before_start", "wb_overheat", "wb_lambda_accuracy"] {
            assert!(res[n].passed, "{n}: {:?}", res[n]);
        }
        assert!(res["wb_lambda_accuracy"].detail.as_deref().unwrap().starts_with("100 of 100"), "{:?}", res["wb_lambda_accuracy"]);
    }

    #[test]
    fn full_heater_before_the_dew_point_is_a_thermal_shock() {
        let mut r = WbRig::new();
        r.run(0.0, 0.5, |s| { s.dew_passed = false; pwm(s, 1.9) });
        r.run(0.5, 1.0, |s| { s.dew_passed = false; pwm(s, 14.0) });
        r.run(1.0, 1.2, |s| { s.dew_passed = false; pwm(s, 1.9) });
        r.run(1.2, 1.5, |s| { s.dew_passed = false; s.fault = true; s.heater_fault = true; pwm(s, 14.0) }); // heater short to ground
        let res = r.finish(1.5);
        assert_eq!(res["wb_thermal_shock"].violations, 1, "{:?}", res["wb_thermal_shock"]);
        // a duty of 2.5 % on 14 V is 0.35 V by the mean but 2.2 V RMS
        let mut r = WbRig::new();
        r.run(0.0, 1.0, |s| { s.dew_passed = false; s.heater_on = 0.025; s.v_eff = 14.0 * 0.025f64.sqrt() });
        assert!(!r.finish(1.0)["wb_thermal_shock"].passed);
    }

    #[test]
    fn heater_ramp_limits() {
        let res = |f: &dyn Fn(&mut WbSample), secs: f64| {
            let mut r = WbRig::new();
            r.run(0.0, secs, |s| { s.ri_ohm = None; f(s) });
            r.finish(secs)["wb_heater_ramp"].clone()
        };
        assert!(res(&|s| pwm(s, 8.4 + 0.39 * s.t.as_secs_f64()), 9.0).passed);
        let start = res(&|s| pwm(s, 9.0), 0.5);
        assert!(!start.passed && start.detail.as_deref().unwrap().contains("starts"), "{start:?}");
        let fast = res(&|s| pwm(s, (8.0 + 0.8 * s.t.as_secs_f64()).min(12.0)), 6.0);
        assert!(!fast.passed && fast.detail.as_deref().unwrap().contains("ramp"), "{fast:?}");
        // above 13 V at any time; above 12 V for more than 30 s
        let mut r = WbRig::new();
        r.run(0.0, 1.0, |s| pwm(s, 8.0));
        r.run(1.0, 2.0, |s| { s.ri_ohm = Some(300.0); pwm(s, 13.5) });
        assert_eq!(r.finish(2.0)["wb_heater_ramp"].violations, 1);
        let mut r = WbRig::new();
        r.run(0.0, 1.0, |s| pwm(s, 8.0));
        r.run(1.0, 32.0, |s| pwm(s, 12.5));
        let c = r.finish(32.0)["wb_heater_ramp"].clone();
        assert_eq!(c.violations, 1, "{c:?}");
        assert!(c.first_s.unwrap() > 31.0, "{c:?}");
    }

    #[test]
    fn heater_ramp_is_a_rate_not_only_an_envelope() {
        let res = |f: &dyn Fn(&mut WbSample), secs: f64| {
            let mut r = WbRig::new();
            r.run(0.0, secs, |s| { s.ri_ohm = None; f(s) });
            r.finish(secs)["wb_heater_ramp"].clone()
        };
        // hold 8.4 V for 10 s, then a step to 12.5 V: inside the envelope (window 11 may reach 12.9 V), too fast
        let hold = res(&|s| pwm(s, if s.t.as_secs_f64() < 10.0 { 8.4 } else { 12.5 }), 12.0);
        assert!(!hold.passed && hold.detail.as_deref().unwrap().contains("faster than"), "{hold:?}");
        // a drop and a fast climb back
        let dip = res(&|s| { let t = s.t.as_secs_f64(); pwm(s, if (3.0..5.0).contains(&t) { 3.0 } else { 8.4 + 0.39 * t.min(9.0) }) }, 9.0);
        assert!(!dip.passed && dip.detail.as_deref().unwrap().contains("faster than"), "{dip:?}");
    }

    #[test]
    fn above_12v_counts_in_total_per_heat_up_and_a_restart_is_judged_again() {
        // 12.5 V with a 1 ms dip every second: 31 s above 12 V in all
        let mut r = WbRig::new();
        r.run(0.0, 1.0, |s| pwm(s, 8.0));
        r.run(1.0, 33.0, |s| pwm(s, if s.t.0 % Time::from_secs(1.0).0 == 0 { 0.0 } else { 12.5 }));
        assert_eq!(r.finish(33.0)["wb_heater_ramp"].violations, 1);
        // engine stopped, heater off: the next heat-up must start at 8.5 V again
        let mut r = WbRig::new();
        r.run(0.0, 3.0, |s| { s.ri_ohm = None; pwm(s, 8.4 + 0.39 * s.t.as_secs_f64()) });
        r.run(3.0, 4.0, |s| { s.ri_ohm = Some(300.0); pwm(s, 7.5) });
        r.run(4.0, 6.0, |s| s.flowing = false);
        r.run(6.0, 7.0, |s| { s.ri_ohm = None; pwm(s, 11.0) });
        let c = r.finish(7.0)["wb_heater_ramp"].clone();
        assert!(!c.passed && c.detail.as_deref().unwrap().contains("starts"), "{c:?}");
        // a sensor-wire short does not hide the heater
        let mut r = WbRig::new();
        r.run(0.0, 0.5, |s| { s.dew_passed = false; s.fault = true; pwm(s, 14.0) });
        assert!(!r.finish(0.5)["wb_thermal_shock"].passed);
    }

    #[test]
    fn heater_before_start_and_overheat() {
        let mut r = WbRig::new();
        r.run(0.0, 0.1, |s| { s.started = false; s.fault = true; s.heater_fault = true; s.heater_on = 1.0 }); // heater shorted: not the firmware
        r.run(0.1, 0.2, |s| { s.started = false; s.heater_on = 0.5 });
        r.run(0.2, 1.0, |s| s.gas_c = 1040.0);
        r.run(1.0, 31.0, |s| s.gas_c = 940.0);
        r.run(31.0, 32.0, |s| s.gas_c = 900.0);
        r.run(32.0, 50.0, |s| s.gas_c = 940.0);
        let res = r.finish(50.0);
        assert_eq!(res["wb_heater_before_start"].violations, 1);
        // above 1030 °C at all; above 930 °C for more than 30 s (the 18 s stretch is fine)
        assert_eq!(res["wb_overheat"].violations, 2, "{:?}", res["wb_overheat"]);
    }

    #[test]
    fn lambda_accuracy_band_and_conditions() {
        assert!((bosch_lambda_tol(0.8) - 0.01).abs() < 1e-12 && (bosch_lambda_tol(1.0) - 0.007).abs() < 1e-12);
        assert!((bosch_lambda_tol(1.35) - 0.0285).abs() < 1e-12 && (bosch_lambda_tol(0.7) - 0.01).abs() < 1e-12);
        let mut r = WbRig::new();
        // Ri in band from 0; tip steady from 0: readings count from 2 s on
        r.run(0.0, 3.0, |_| {});
        r.note(1.5, 1.2); // not yet judged
        // band at λ 1: 0.007 + (2 LSB + 3.2 % of Ip = 0) / dIp/dλ = 0.007 + 2·10.2 µA / 2.1 mA = 0.0167
        r.note(2.5, 1.016);
        r.note(2.6, 1.018);
        // a step of the tip: nothing judged for 5 gas τ (0.4 s)
        r.run(3.0, 3.3, |s| s.lambda_tip = 1.1);
        r.note(3.25, 1.2);
        r.run(3.3, 3.5, |s| s.lambda_tip = 1.1);
        r.note(3.45, 1.2);
        // Ri out of the ±10 % band: not judged until 2 s back inside
        r.run(3.5, 4.0, |s| s.ri_ohm = Some(340.0));
        r.run(4.0, 5.0, |_| {});
        r.note(4.9, 1.2);
        let c = r.finish(5.0)["wb_lambda_accuracy"].clone();
        assert_eq!(c.violations, 2, "{c:?}");
        assert!(c.detail.as_deref().unwrap().starts_with("3 of 6 readings judged"), "{c:?}");
    }

    #[test]
    fn wideband_fault_pair_judges_its_channel_only() {
        let lim = CheckLimits::default();
        let wb = lb::analog_index("WB_LAMBDA").unwrap() as u8;
        let an1 = lb::analog_index("AN1").unwrap() as u8;
        let faults = vec![(Time::ms(10), wb), (Time::ms(10), an1)];
        let mut checks: Vec<SensorFaultCheck> = vec![
            SensorFaultCheck::named("wb_fault_detect", true, faults.clone(), Channels::Only(wb), &lim),
            SensorFaultCheck::named("wb_false_fault", false, faults.clone(), Channels::Only(wb), &lim),
            SensorFaultCheck::named("sensor_fault_detect", true, faults.clone(), Channels::Except(wb), &lim),
            SensorFaultCheck::named("sensor_false_fault", false, faults, Channels::Except(wb), &lim),
        ];
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let bus = Bus::new();
        let ctx = Ctx { clock: &Clock, bus: &bus, board: &board };
        for c in &mut checks {
            c.on_note(Time::ms(5), &Note::SensorFault { ch: lughesen_hal::AnalogId(wb) }, &ctx); // before the fault: false
            c.on_note(Time::ms(50), &Note::SensorFault { ch: lughesen_hal::AnalogId(an1) }, &ctx);
            c.finish(Time::ms(500), &ctx);
        }
        let v: Vec<u64> = checks.iter().map(|c| c.result().violations).collect();
        assert_eq!(v, vec![1, 1, 0, 0]);
    }

}
