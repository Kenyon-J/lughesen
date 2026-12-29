//! The LSU in the exhaust, wired to an L9780: the sensor and exhaust steps, the heater pin's PWM as edges on PW, the
//! heater's on-time, the injected wiring faults on the chip's pins, and wideband.csv.
use super::{
    exhaust::ExhaustPath,
    l9780::{L9780, WbAnalog},
    lsu::{ChipState, Lsu},
};
use crate::{engine::ExhaustPulse, time::Time};
use lughesen_hal::{AnalogId, SpiDev};
use std::io::Write;

/// Pump and gas step of the sensor (spec §4: inner step 0.1 ms).
pub const SENSOR_STEP: Time = Time::us(100);
/// Ceramic temperature step (1 ms); the heater drive is the gate's on-time over each.
pub const THERMAL_STEP: Time = Time::ms(1);

/// The sensor's truth over one thermal step, for the wideband checks (`Observer::on_wb_sample`).
#[derive(Clone, Copy, Debug)]
pub struct WbSample {
    /// End of the step.
    pub t: Time,
    /// RMS heater voltage over the step (supply·√on-fraction), V.
    pub v_eff: f64,
    /// Heater on-fraction delivered over the step (after the faults).
    pub heater_on: f64,
    pub temp_c: f64,
    /// Nernst cell Ri, Ω (None: cells open).
    pub ri_ohm: Option<f64>,
    /// Gas λ at the diffusion barrier (`INFINITY` = air).
    pub lambda_tip: f64,
    /// Pump current the tip gas needs, A, and its slope dIp/dλ there, A per unit λ.
    pub ip_a: f64,
    pub dip_dlambda: f64,
    /// One FV conversion count in pump current at the L9780's gain in use: VCCA/1024/(Gsa·Rtot), A.
    pub ip_lsb_a: f64,
    /// Exhaust gas temperature at the sensor, °C.
    pub gas_c: f64,
    /// The pipe at the sensor has passed the dew point.
    pub dew_passed: bool,
    /// A burned exhaust pulse has left the sensor's cylinders (the engine has started).
    pub started: bool,
    /// A wiring fault is in place, and whether it is one of the heater's (open, short to ground or battery).
    pub fault: bool,
    pub heater_fault: bool,
    /// Exhaust flows past the sensor (the engine is turning).
    pub flowing: bool,
}

/// A wideband wiring fault (`[[sensor_fault]]` on the FVOUT net), applied to the L9780's pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WbFault {
    /// Heater wiring open: no heater current; HD follows the L9780's own currents.
    HeaterOpen,
    /// Heater low side (HD) shorted to ground: the heater runs at battery voltage whatever the gate does.
    HeaterShortGnd,
    /// Heater low side shorted to battery: no heater current, HD at battery.
    HeaterShortVbat,
    /// The pump line (OUT/SNS) shorted to battery.
    SensorShortVbat,
    /// The reference cell line (INRC/RCT) shorted to ground.
    SensorShortGnd,
}

impl WbFault {
    pub fn of(k: crate::analog::SensorFaultKind) -> Option<WbFault> {
        use crate::analog::SensorFaultKind as K;
        Some(match k {
            K::HeaterOpen => WbFault::HeaterOpen,
            K::HeaterShortGnd => WbFault::HeaterShortGnd,
            K::HeaterShortVbat => WbFault::HeaterShortVbat,
            K::SensorShortVbat => WbFault::SensorShortVbat,
            K::SensorShortGnd => WbFault::SensorShortGnd,
            _ => return None,
        })
    }
}

/// The sensor's pins as the L9780 sees them, with the faults in place.
struct Pins<'a> {
    lsu: &'a Lsu,
    faults: &'a [WbFault],
    vbat: f64,
}

impl Pins<'_> {
    fn has(&self, f: WbFault) -> bool { self.faults.contains(&f) }
}

impl WbAnalog for Pins<'_> {
    fn inrc(&self) -> f64 { if self.has(WbFault::SensorShortGnd) { 0.0 } else { self.lsu.inrc() } }
    fn rct2(&self, rct1_closed: bool) -> f64 { if self.has(WbFault::SensorShortGnd) { 0.0 } else { self.lsu.rct2(rct1_closed) } }
    fn fv(&self) -> f64 { self.lsu.fv() }
    fn sr(&self) -> f64 { self.lsu.sr() }
    fn sns(&self) -> f64 { if self.has(WbFault::SensorShortVbat) { self.vbat } else { self.lsu.sns() } }
    fn out_tg_max(&self) -> f64 { if self.has(WbFault::SensorShortVbat) { self.vbat } else { self.lsu.out_tg_max() } }
    fn hd(&self, hg_on: bool, hd_source: bool) -> f64 {
        if self.has(WbFault::HeaterShortGnd) {
            0.0
        } else if self.has(WbFault::HeaterShortVbat) {
            self.vbat
        } else if self.has(WbFault::HeaterOpen) {
            // only the L9780's currents and RHD: the sink (or the FET) pulls HD to ground, the 190 µA source pulls it
            // up to its compliance at the analog supply
            if !hg_on && hd_source { self.lsu.b.vcca } else { 0.0 }
        } else {
            self.lsu.hd(hg_on, hd_source)
        }
    }
    fn clamp_active(&self) -> bool { self.lsu.clamp_active() }
}

/// The PW level the heater pin's PWM gives at `t`: high for the first `duty` of each period (periods aligned to
/// absolute time). Duty 0 or 1 is a steady level.
fn pw_high_at(t: Time, duty: f64, period: Time) -> bool {
    if duty <= 0.0 || duty >= 1.0 {
        return duty >= 1.0;
    }
    t.0.rem_euclid(period.0) < (duty * period.0 as f64).round() as i64
}

/// The first PW edge after `t`.
fn next_pw_edge(t: Time, duty: f64, period: Time) -> Option<Time> {
    if duty <= 0.0 || duty >= 1.0 {
        return None;
    }
    let base = t.0 - t.0.rem_euclid(period.0);
    let fall = base + (duty * period.0 as f64).round() as i64;
    Some(Time(if fall > t.0 { fall } else { base + period.0 }))
}

/// What the runner builds a sensor from.
pub struct WbSetup {
    pub dev: SpiDev,
    pub lsu: Lsu,
    pub exhaust: ExhaustPath,
    pub fvout_ch: AnalogId,
    pub heater_pwm_hz: f64,
    /// Injected faults, by time.
    pub faults: Vec<(Time, WbFault)>,
    pub vbat: f64,
}

/// The LSU in the exhaust, wired to the L9780: what the bank steps alongside the register model.
#[derive(Debug)]
pub struct WbSensor {
    pub(super) dev: SpiDev,
    pub(super) lsu: Lsu,
    exhaust: ExhaustPath,
    pub(super) fvout_ch: AnalogId,
    pwm_period: Time,
    /// Heater pin duty (fraction high) and the PW level given to the L9780.
    duty: f64,
    pw_high: bool,
    now: Time,
    next_step: Time,
    next_thermal: Time,
    /// HG state since `hg_since`, and its on-time in the running thermal step (ps).
    hg_on: bool,
    hg_since: Time,
    on_ps: i64,
    /// Heater on-fraction over the last thermal step, as delivered (after the faults).
    heater_duty: f64,
    vbat: f64,
    faults: Vec<(Time, WbFault)>,
    next_fault: usize,
    active: Vec<WbFault>,
    log: Option<WbLog>,
    /// Samples not yet handed to the observers.
    samples: Vec<WbSample>,
}

#[derive(Debug)]
struct WbLog {
    w: std::io::BufWriter<std::fs::File>,
    period: Time,
    next: Time,
    err: Option<std::io::Error>,
}

impl WbSensor {
    /// A sensor at power-on (`Time::ZERO`): heater pin idle high (off), the LSU at its starting temperature.
    pub fn new(mut s: WbSetup) -> WbSensor {
        s.faults.sort_by_key(|f| f.0);
        s.lsu.set_heater(0.0, s.vbat);
        s.lsu.set_exhaust(s.exhaust.gas());
        WbSensor {
            dev: s.dev,
            lsu: s.lsu,
            exhaust: s.exhaust,
            fvout_ch: s.fvout_ch,
            pwm_period: Time((1e12 / s.heater_pwm_hz).round() as i64),
            duty: 1.0,
            pw_high: true,
            now: Time::ZERO,
            next_step: SENSOR_STEP,
            next_thermal: THERMAL_STEP,
            hg_on: false,
            hg_since: Time::ZERO,
            on_ps: 0,
            heater_duty: 0.0,
            vbat: s.vbat,
            faults: s.faults,
            next_fault: 0,
            active: Vec::new(),
            log: None,
            samples: Vec::new(),
        }
    }

    pub fn lsu(&self) -> &Lsu { &self.lsu }
    pub fn exhaust(&self) -> &ExhaustPath { &self.exhaust }
    /// Heater on-fraction over the last thermal step (0 with the heater open or shorted to battery, 1 shorted to
    /// ground). The RMS voltage is `lsu().heater_v_eff()`.
    pub fn heater_duty(&self) -> f64 { self.heater_duty }
    /// Faults in place now.
    pub fn faults(&self) -> &[WbFault] { &self.active }

    /// The samples since the last call, one per thermal step.
    pub fn take_samples(&mut self) -> Vec<WbSample> { std::mem::take(&mut self.samples) }

    fn sample(&self, l: &L9780, t: Time) -> WbSample {
        let (s, x) = (&self.lsu, &self.exhaust);
        let (lt, tc, p_bar) = (s.lambda_tip(), s.temp_c(), x.gas().p_bar);
        let ip = |l: f64| s.p.ip_ma(l, tc, p_bar) * 1e-3;
        let dip_dlambda = if lt.is_finite() { (ip(lt * 1.001) - ip(lt * 0.999)) / (0.002 * lt) } else { 0.0 };
        WbSample {
            t,
            v_eff: s.heater_v_eff(),
            heater_on: self.heater_duty,
            temp_c: tc,
            ri_ohm: s.p.ri_ohm(tc),
            lambda_tip: lt,
            ip_a: ip(lt),
            dip_dlambda,
            ip_lsb_a: s.b.vcca / 1024.0 / (l.gain() * s.rtot()),
            gas_c: x.gas().t_gas_c,
            dew_passed: x.dew_passed_at().is_some_and(|d| d <= t),
            started: x.first_burned_at().is_some_and(|f| f <= t),
            fault: !self.active.is_empty(),
            heater_fault: self.active.iter().any(|f| matches!(f, WbFault::HeaterOpen | WbFault::HeaterShortGnd | WbFault::HeaterShortVbat)),
            flowing: x.gas().mdot_g_s > 0.0,
        }
    }

    /// Write wideband.csv every `period`.
    pub fn record(&mut self, path: &std::path::Path, period: Time) -> anyhow::Result<()> {
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        writeln!(w, "time_s,lambda_valves,lambda_tip,lambda_cavity,ip_ma,nernst_v,ri_ohm,ceramic_c,heater_duty,heater_w,\
            heater_v_eff,dew_passed,gas_c,hex_c,delay_ms,fvout_v,count")?;
        self.log = Some(WbLog { w, period, next: Time::ZERO, err: None });
        Ok(())
    }

    pub(super) fn finish(&mut self) -> anyhow::Result<()> {
        if let Some(l) = &mut self.log {
            if let Some(e) = l.err.take() {
                return Err(e.into());
            }
            l.w.flush()?;
        }
        Ok(())
    }

    fn log_row(&mut self, l: &L9780, t: Time) {
        let Some(g) = &mut self.log else { return };
        if t < g.next || g.err.is_some() {
            return;
        }
        while g.next <= t {
            g.next = g.next + g.period;
        }
        let (s, x) = (&self.lsu, &self.exhaust);
        let gas = x.gas();
        let lam = |v: f64| if v.is_finite() { format!("{v:.4}") } else { "inf".into() };
        let ri = s.p.ri_ohm(s.temp_c()).map_or(String::new(), |r| format!("{r:.1}"));
        let row = format!("{:.6},{},{},{},{:.4},{:.4},{ri},{:.2},{:.4},{:.3},{:.3},{},{:.1},{:.1},{},{:.4},{}",
            t.as_secs_f64(), lam(x.lambda_valves()), lam(s.lambda_tip()), lam(s.lambda_cavity()), s.ip_a() * 1e3,
            s.p.nernst_v(s.lambda_cavity(), s.temp_c()), s.temp_c(), self.heater_duty, s.heater_power_w(), s.heater_v_eff(),
            x.dew_passed_at().is_some() as u8, gas.t_gas_c, gas.t_hex_c, lam(x.delay_s() * 1e3), l.fvout(s.fv()), l.count());
        if let Err(e) = writeln!(g.w, "{row}") {
            g.err = Some(e);
        }
    }

    pub(super) fn next_event(&self, l: &L9780) -> Option<Time> {
        [
            l.next_event(),
            next_pw_edge(self.now, self.duty, self.pwm_period),
            Some(self.next_step),
            Some(self.next_thermal),
            self.exhaust.next_event(),
            self.faults.get(self.next_fault).map(|f| f.0),
        ]
        .into_iter()
        .flatten()
        .min()
    }

    fn account_hg(&mut self, t: Time) {
        if t > self.hg_since {
            if self.hg_on {
                self.on_ps += (t - self.hg_since).0;
            }
            self.hg_since = t;
        }
    }

    /// Heater on-fraction the element gets for a gate on-fraction, with the heater faults.
    fn delivered(&self, gate: f64) -> f64 {
        if self.active.contains(&WbFault::HeaterShortGnd) {
            1.0
        } else if self.active.contains(&WbFault::HeaterOpen) || self.active.contains(&WbFault::HeaterShortVbat) {
            0.0
        } else {
            gate
        }
    }

    pub(super) fn advance(&mut self, l: &mut L9780, t: Time, pulses: Option<&[ExhaustPulse]>, vbat: f64) {
        if let Some(p) = pulses {
            self.exhaust.take(p);
        }
        self.vbat = vbat;
        while let Some(e) = self.next_event(l).filter(|&e| e <= t) {
            let e = e.max(self.now);
            self.account_hg(e);
            while self.faults.get(self.next_fault).is_some_and(|f| f.0 <= e) {
                self.active.push(self.faults[self.next_fault].1);
                self.next_fault += 1;
            }
            self.exhaust.advance(e);
            if self.next_step <= e {
                // the step just ended ran with the gas set at its start (and the chip as it last switched)
                self.lsu.step(SENSOR_STEP.as_secs_f64());
                self.lsu.set_exhaust(self.exhaust.gas());
                self.next_step = self.next_step + SENSOR_STEP;
                self.log_row(l, e);
            }
            if self.next_thermal <= e {
                let gate = self.on_ps as f64 / THERMAL_STEP.0 as f64;
                self.on_ps = 0;
                self.heater_duty = self.delivered(gate);
                self.lsu.set_heater(self.heater_duty, self.vbat);
                self.lsu.step_thermal(THERMAL_STEP.as_secs_f64());
                self.next_thermal = self.next_thermal + THERMAL_STEP;
                let smp = self.sample(l, e);
                self.samples.push(smp);
            }
            self.now = e;
            let high = pw_high_at(e, self.duty, self.pwm_period);
            // the pins follow the chip's switches at once (a frame or a cycle start changes them)
            self.lsu.set_chip(ChipState::of(l));
            let pins = Pins { lsu: &self.lsu, faults: &self.active, vbat: self.vbat };
            if high != self.pw_high {
                self.pw_high = high;
                l.set_pw(e, high, &pins);
            } else {
                l.advance(e, &pins);
            }
            self.lsu.set_chip(ChipState::of(l));
            self.hg_on = l.hg_on();
        }
        if t > self.now {
            self.account_hg(t);
            self.exhaust.advance(t);
            self.now = t;
            l.advance(t, &Pins { lsu: &self.lsu, faults: &self.active, vbat: self.vbat });
            self.hg_on = l.hg_on();
        }
    }

    pub(super) fn set_duty(&mut self, l: &mut L9780, t: Time, duty: f64) {
        let duty = duty.clamp(0.0, 1.0);
        if duty == self.duty {
            return;
        }
        self.duty = duty;
        let high = pw_high_at(t, duty, self.pwm_period);
        if high != self.pw_high {
            self.account_hg(t);
            self.pw_high = high;
            l.set_pw(t, high, &Pins { lsu: &self.lsu, faults: &self.active, vbat: self.vbat });
            self.lsu.set_chip(ChipState::of(l));
            self.hg_on = l.hg_on();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pw_train_is_period_aligned_and_steady_at_the_ends() {
        let p = Time::ms(10);
        assert!(pw_high_at(Time::ms(20), 0.3, p) && pw_high_at(Time::us(22_999), 0.3, p) && !pw_high_at(Time::ms(23), 0.3, p));
        assert_eq!(next_pw_edge(Time::ms(20), 0.3, p), Some(Time::ms(23)));
        assert_eq!(next_pw_edge(Time::ms(23), 0.3, p), Some(Time::ms(30)));
        assert!(pw_high_at(Time::ms(5), 1.0, p) && !pw_high_at(Time::ms(5), 0.0, p));
        assert_eq!(next_pw_edge(Time::ms(5), 0.0, p), None);
        assert_eq!(next_pw_edge(Time::ms(5), 1.0, p), None);
    }
}
