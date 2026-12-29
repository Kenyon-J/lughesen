//! The board's analog inputs as the firmware's ADC sees them. Per channel: a physical quantity from the plant →
//! sensor (transfer function and response lag) → board front end (pull-up, series resistor, shunt, RC filter) →
//! ADC (reference, offset, noise, 12 bits). Both lags are first order and integrated exactly over piecewise-constant
//! input: fast channels are refreshed every plant step, all channels before every firmware handler. A read
//! interpolates to the channel's last scan instant (DMA continuous scan). Noise is a hash of seed, channel and scan
//! index, so reads are pure and runs deterministic.
use crate::{
    boardfile::AnalogParams,
    model::{Plant, Quantity},
    sensor::{Output, Sensor},
    time::Time,
};
use lughesen_hal::AnalogId;
use serde::{Deserialize, Serialize};
use std::cell::Cell;

const OPEN_OHM: f64 = 1e12;

/// What a channel measures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Src {
    Quantity(Quantity),
    /// The sensor supply itself (`SENS5V_SNS`).
    SensorSupply,
    /// A voltage another model drives (`AnalogBank::set_external`): the wideband controller's FVOUT.
    External,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SensorFaultKind {
    /// Sensor wire open at the board input.
    Open,
    ShortGnd,
    Short5v,
    ShortVbat,
    /// Offset at the sensor output (`value` mV), e.g. a ground offset.
    OffsetMv,
    /// Offset of the measured quantity (`value` in its unit: degrees for a throttle track, % for a pedal track).
    TrackDisagree,
    /// Sensor supply at `value` volts (`net` ignored).
    SupplySag,
    /// Sensor supply shorted to ground (`net` ignored).
    SupplyShort,
    /// Wideband faults (`net` = the FVOUT net), applied to the L9780's pins by the wideband model: heater wiring
    /// open, heater low side shorted to ground (heater always on) or to battery, a sensor wire (pump line) shorted to
    /// battery, the reference cell line shorted to ground.
    HeaterOpen,
    HeaterShortGnd,
    HeaterShortVbat,
    SensorShortVbat,
    SensorShortGnd,
}

impl SensorFaultKind {
    /// A fault of the wideband sensor and heater rather than of an analog front end.
    pub fn is_wideband(self) -> bool {
        use SensorFaultKind::*;
        matches!(self, HeaterOpen | HeaterShortGnd | HeaterShortVbat | SensorShortVbat | SensorShortGnd)
    }
}

#[derive(Clone, Debug)]
pub struct SensorFault {
    pub at: Time,
    pub net: String,
    pub kind: SensorFaultKind,
    pub value: f64,
}

/// One channel to build: the analog net, what it measures, the resolved sensor and its lag.
pub struct ChannelSpec {
    pub net: String,
    pub src: Src,
    pub sensor: Sensor,
    pub tau_s: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Short {
    Gnd,
    V5,
    Vbat,
}

struct Chan {
    id: AnalogId,
    net: String,
    src: Src,
    sensor: Sensor,
    tau1: f64,
    fe: AnalogParams,
    fast: bool,
    /// Physical value held since `t_cur` (input to the sensor lag).
    u: f64,
    /// The driven value of an `External` channel.
    ext: f64,
    /// Lagged physical value at `t_cur`.
    x1: f64,
    t_prev: Time,
    y_prev: f64,
    t_cur: Time,
    y_cur: f64,
    open: bool,
    short: Option<Short>,
    offset_v: f64,
    input_offset: f64,
    last_count: Cell<u16>,
    /// Input unchanged and both stages at their steady values: the channel only carries forward.
    settled: bool,
    /// Decay factors for the last (dt, τ) pairs: steps repeat their length at steady speed.
    e1: (f64, f64),
    e2: (f64, f64, f64),
}

pub struct AnalogBank {
    chans: Vec<Chan>,
    by_id: Vec<Option<usize>>,
    pub vref: f64,
    vs_nominal: f64,
    vs: f64,
    vbat: f64,
    faults: Vec<SensorFault>,
    next_fault: usize,
    seed: u64,
    started: bool,
    log: Option<(std::io::BufWriter<std::fs::File>, Time, Time)>,
    log_err: Option<std::io::Error>,
}

impl Default for AnalogBank {
    fn default() -> Self {
        AnalogBank { chans: Vec::new(), by_id: Vec::new(), vref: 3.3, vs_nominal: 5.0, vs: 5.0, vbat: 14.0,
            faults: Vec::new(), next_fault: 0, seed: 0, started: false, log: None, log_err: None }
    }
}

pub(crate) fn splitmix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl AnalogBank {
    pub fn new(
        front_ends: &[AnalogParams],
        specs: Vec<ChannelSpec>,
        mut faults: Vec<SensorFault>,
        vref: f64,
        vs_nominal: f64,
        seed: u64,
    ) -> anyhow::Result<AnalogBank> {
        let mut chans = Vec::new();
        let mut by_id = vec![None; lughesen_board::analog::ALL.len()];
        for s in specs {
            let fe = front_ends
                .iter()
                .find(|f| f.net == s.net)
                .ok_or_else(|| anyhow::anyhow!("sensor on '{}': the board file has no [[input.analog]] front end for it", s.net))?;
            anyhow::ensure!(by_id[fe.id].is_none(), "analog net '{}' has two sensors", s.net);
            anyhow::ensure!(!matches!(s.sensor, Sensor::Ntc { .. }) || fe.pull_up_ohm.is_some(),
                "thermistor on '{}' needs a pull-up in the board's front end", s.net);
            let fast = matches!(s.src, Src::Quantity(Quantity::MapKpa | Quantity::RunnerKpa(_) | Quantity::ThrottleDeg));
            by_id[fe.id] = Some(chans.len());
            chans.push(Chan {
                id: AnalogId(fe.id as u8),
                net: s.net,
                src: s.src,
                sensor: s.sensor,
                tau1: s.tau_s,
                fe: fe.clone(),
                fast,
                u: 0.0,
                ext: 0.0,
                x1: 0.0,
                t_prev: Time::ZERO,
                y_prev: 0.0,
                t_cur: Time::ZERO,
                y_cur: 0.0,
                open: false,
                short: None,
                offset_v: 0.0,
                input_offset: 0.0,
                last_count: Cell::new(0),
                settled: false,
                e1: (f64::NAN, 0.0),
                e2: (f64::NAN, f64::NAN, 0.0),
            });
        }
        for f in &faults {
            let supply = matches!(f.kind, SensorFaultKind::SupplySag | SensorFaultKind::SupplyShort);
            anyhow::ensure!(supply || chans.iter().any(|c| c.net == f.net), "sensor_fault on '{}': no sensor on that net", f.net);
        }
        faults.sort_by_key(|f| f.at);
        Ok(AnalogBank { chans, by_id, vref, vs_nominal, vs: vs_nominal, vbat: 14.0, faults, next_fault: 0, seed, started: false,
            log: None, log_err: None })
    }

    pub fn is_empty(&self) -> bool { self.chans.is_empty() }

    pub fn faults(&self) -> &[SensorFault] { &self.faults }

    /// Channel nets, in channel order.
    pub fn nets(&self) -> impl Iterator<Item = (&str, AnalogId)> { self.chans.iter().map(|c| (c.net.as_str(), c.id)) }

    fn input(&self, c: &Chan, plant: &dyn Plant) -> f64 {
        let v = match c.src {
            Src::SensorSupply => self.vs,
            Src::External => c.ext,
            Src::Quantity(Quantity::Vbat) => self.vbat,
            Src::Quantity(q) => plant.sense(q).unwrap_or(0.0),
        };
        v + c.input_offset
    }

    /// Steady pin voltage and filter time constant for the lagged value `x`.
    fn pin(&self, c: &Chan, x: f64) -> (f64, f64) {
        let fe = &c.fe;
        let vp = if fe.pull_up_to_5v { self.vs } else { 3.3 };
        let pull = |vth: f64, rth: f64| match fe.pull_up_ohm {
            Some(rp) if rth >= OPEN_OHM => (vp, rp),
            Some(rp) => ((vth * rp + vp * rth) / (rth + rp), rth * rp / (rth + rp)),
            None => (vth, rth),
        };
        let (vth, rth) = match (c.open, c.short) {
            (_, Some(Short::Gnd)) => (0.0, 0.0),
            (_, Some(Short::V5)) => (self.vs, 0.0),
            (_, Some(Short::Vbat)) => (self.vbat, 0.0),
            (true, None) => pull(0.0, OPEN_OHM),
            (false, None) => match c.sensor.output(x, self.vs) {
                Output::Voltage(v, r) => pull(v, r),
                Output::Resistance(rt) => pull(0.0, rt),
            },
        };
        let vth = vth + c.offset_v;
        let r1 = rth + fe.r_series_ohm;
        match fe.r_shunt_ohm {
            Some(rsh) => (vth * rsh / (r1 + rsh), fe.c_filter_f * r1 * rsh / (r1 + rsh)),
            None => (if rth >= OPEN_OHM && fe.pull_up_ohm.is_none() { 0.0 } else { vth }, fe.c_filter_f * r1.min(OPEN_OHM)),
        }
    }

    fn apply_faults(&mut self, t: Time) {
        while let Some(f) = self.faults.get(self.next_fault) {
            if f.at > t {
                break;
            }
            let f = f.clone();
            self.next_fault += 1;
            for c in &mut self.chans {
                c.settled = false;
            }
            match f.kind {
                SensorFaultKind::SupplySag => self.vs = f.value,
                SensorFaultKind::SupplyShort => self.vs = 0.0,
                _ => {
                    for c in self.chans.iter_mut().filter(|c| c.net == f.net) {
                        match f.kind {
                            SensorFaultKind::Open => c.open = true,
                            SensorFaultKind::ShortGnd => c.short = Some(Short::Gnd),
                            SensorFaultKind::Short5v => c.short = Some(Short::V5),
                            SensorFaultKind::ShortVbat => c.short = Some(Short::Vbat),
                            SensorFaultKind::OffsetMv => c.offset_v = f.value * 1e-3,
                            SensorFaultKind::TrackDisagree => c.input_offset = f.value,
                            _ => {}
                        }
                    }
                }
            }
        }
    }

    fn advance(&mut self, k: usize, t: Time, plant: &dyn Plant) {
        let u_new = self.input(&self.chans[k], plant);
        self.advance_to(k, t, u_new);
    }

    /// Integrate channel `k` to `t` with its held input, then hold `u_new` from `t`.
    fn advance_to(&mut self, k: usize, t: Time, u_new: f64) {
        let c = &self.chans[k];
        let dt = (t - c.t_cur).as_secs_f64();
        if dt <= 0.0 {
            let c = &mut self.chans[k];
            c.settled &= u_new == c.u;
            c.u = u_new;
            return;
        }
        if c.settled && u_new == c.u {
            let c = &mut self.chans[k];
            (c.t_prev, c.y_prev, c.t_cur) = (c.t_cur, c.y_cur, t);
            return;
        }
        let e1 = if c.tau1 <= 0.0 { 0.0 } else if dt == c.e1.0 { c.e1.1 } else { (-dt / c.tau1).exp() };
        let x1 = c.u + (c.x1 - c.u) * e1;
        let (ss, tau2) = self.pin(c, x1);
        let e2 = if tau2 <= 0.0 { 0.0 } else if dt == c.e2.0 && tau2 == c.e2.1 { c.e2.2 } else { (-dt / tau2).exp() };
        let y = ss + (c.y_cur - ss) * e2;
        let settled = u_new == c.u && (x1 - c.u).abs() <= 1e-12 * (1.0 + c.u.abs()) && (y - ss).abs() <= 1e-12
            && c.short != Some(Short::Vbat);
        let c = &mut self.chans[k];
        c.e1 = (dt, e1);
        c.e2 = (dt, tau2, e2);
        c.t_prev = c.t_cur;
        c.y_prev = c.y_cur;
        c.t_cur = t;
        c.y_cur = y;
        c.x1 = x1;
        c.u = u_new;
        c.settled = settled;
    }

    fn start(&mut self, t: Time, plant: &dyn Plant) {
        self.started = true;
        self.vbat = plant.sense(Quantity::Vbat).unwrap_or(14.0);
        self.vs = self.vs_nominal;
        self.apply_faults(t);
        for k in 0..self.chans.len() {
            let u = self.input(&self.chans[k], plant);
            let (y, _) = self.pin(&self.chans[k], u);
            let c = &mut self.chans[k];
            (c.u, c.x1, c.t_prev, c.y_prev, c.t_cur, c.y_cur) = (u, u, t, y, t, y);
        }
    }

    /// Write `analog.csv` at `path` every `period` (rows written as handlers run, so at least at the 1 kHz tick).
    pub fn record(&mut self, path: &std::path::Path, period: Time) -> anyhow::Result<()> {
        use std::io::Write;
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        let cols: Vec<String> = self.chans.iter().map(|c| format!("{0}_value,{0}_pin_v,{0}_count", c.net)).collect();
        writeln!(w, "time_s,{}", cols.join(","))?;
        self.log = Some((w, period, Time::ZERO));
        Ok(())
    }

    pub fn finish(&mut self) -> anyhow::Result<()> {
        use std::io::Write;
        if let Some(e) = self.log_err.take() {
            return Err(e.into());
        }
        if let Some((w, _, _)) = &mut self.log {
            w.flush()?;
        }
        Ok(())
    }

    fn log_row(&mut self, t: Time) {
        use std::io::Write;
        let Some((_, period, next)) = &self.log else { return };
        if t < *next || self.log_err.is_some() {
            return;
        }
        let (period, mut next) = (*period, *next);
        while next <= t {
            next = next + period;
        }
        let row: Vec<String> = self.snapshot(t).iter().map(|(x, v, n)| format!("{x:.3},{v:.4},{n}")).collect();
        let (w, _, nx) = self.log.as_mut().unwrap();
        *nx = next;
        if let Err(e) = writeln!(w, "{:.6},{}", t.as_secs_f64(), row.join(",")) {
            self.log_err = Some(e);
        }
    }

    /// Bring every channel to `t` (before a firmware handler).
    pub fn refresh(&mut self, t: Time, plant: &dyn Plant) {
        if self.chans.is_empty() {
            return;
        }
        if !self.started {
            return self.start(t, plant);
        }
        self.apply_faults(t);
        self.vbat = plant.sense(Quantity::Vbat).unwrap_or(self.vbat);
        for k in 0..self.chans.len() {
            self.advance(k, t, plant);
        }
        self.log_row(t);
    }

    /// Drive an `External` channel with `v` from `t` on (the channel integrates its front end up to `t` with the value
    /// it held). Ignored for a channel the bank does not have.
    pub fn set_external(&mut self, ch: AnalogId, t: Time, v: f64) {
        let Some(k) = self.by_id.get(ch.0 as usize).copied().flatten() else { return };
        if self.chans[k].src != Src::External {
            return;
        }
        self.chans[k].ext = v;
        if self.started {
            let u = v + self.chans[k].input_offset;
            self.advance_to(k, t, u);
        }
    }

    /// Bring the fast channels (pressure, throttle) to `t` (after a plant step).
    pub fn refresh_fast(&mut self, t: Time, plant: &dyn Plant) {
        if !self.started {
            return;
        }
        for k in 0..self.chans.len() {
            if self.chans[k].fast {
                self.advance(k, t, plant);
            }
        }
    }

    /// Pin voltage at the channel's latest scan instant at or before `now`, without ADC errors.
    pub fn pin_volts(&self, ch: AnalogId, now: Time) -> Option<f64> {
        let c = &self.chans[(*self.by_id.get(ch.0 as usize)?)?];
        let p = c.fe.scan_period.0.max(1);
        let ts = Time(now.0 - (now.0 - c.fe.scan_phase.0).rem_euclid(p));
        let span = (c.t_cur - c.t_prev).0;
        Some(if ts <= c.t_prev || span <= 0 {
            if ts <= c.t_prev { c.y_prev } else { c.y_cur }
        } else {
            c.y_prev + (c.y_cur - c.y_prev) * ((ts - c.t_prev).0 as f64 / span as f64)
        })
    }

    pub fn read(&self, ch: AnalogId, now: Time) -> u16 {
        let Some(v) = self.pin_volts(ch, now) else { return 0 };
        let c = &self.chans[self.by_id[ch.0 as usize].unwrap()];
        let scan = (now.0 - c.fe.scan_phase.0).div_euclid(c.fe.scan_period.0.max(1)) as u64;
        let noise = if c.fe.noise_v > 0.0 {
            let h1 = splitmix(self.seed ^ ((ch.0 as u64) << 56) ^ scan);
            let h2 = splitmix(h1);
            let u1 = ((h1 >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
            let u2 = ((h2 >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
            c.fe.noise_v * (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
        } else {
            0.0
        };
        let v = v + c.fe.offset_v + noise;
        let n = (v / self.vref * 4095.0).round().clamp(0.0, 4095.0) as u16;
        c.last_count.set(n);
        n
    }

    /// Physical value (sensor input, lagged), pin volts and the last count the firmware read, per channel.
    pub fn snapshot(&self, now: Time) -> Vec<(f64, f64, u16)> {
        self.chans.iter().map(|c| (c.x1, self.pin_volts(c.id, now).unwrap_or(0.0), c.last_count.get())).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{bus::Bus, model::{EngineClock, Model}};
    use std::cell::RefCell;

    /// A plant whose sensed values the test sets.
    struct Fake(RefCell<Vec<(Quantity, f64)>>);
    impl Model for Fake {
        fn next_event(&self) -> Option<Time> { None }
        fn advance(&mut self, _t: Time, _b: &mut Bus) {}
    }
    impl EngineClock for Fake {
        fn angle_deg(&self, _t: Time) -> f64 { 0.0 }
        fn rpm(&self) -> f64 { 0.0 }
    }
    impl Plant for Fake {
        fn sense(&self, q: Quantity) -> Option<f64> { self.0.borrow().iter().find(|e| e.0 == q).map(|e| e.1) }
    }
    impl Fake {
        fn set(&self, q: Quantity, v: f64) {
            let mut b = self.0.borrow_mut();
            b.retain(|e| e.0 != q);
            b.push((q, v));
        }
    }

    fn fe(net: &str, rs: f64, rsh: Option<f64>, c_nf: f64, pull: Option<f64>) -> AnalogParams {
        AnalogParams {
            net: net.into(),
            id: lughesen_board::analog_index(net).unwrap(),
            pull_up_ohm: pull,
            pull_up_to_5v: true,
            r_series_ohm: rs,
            r_shunt_ohm: rsh,
            c_filter_f: c_nf * 1e-9,
            noise_v: 0.0,
            offset_v: 0.0,
            scan_period: Time::us(10),
            scan_phase: Time::ZERO,
        }
    }

    fn linear_v() -> Sensor { Sensor::Linear { min: 0.0, max: 5.0, v0: 0.0, v1: 5.0, ratio: false, err_v: 0.0, r_out: 0.0 } }

    #[test]
    fn rc_step_reaches_63_percent_at_tau_and_quantises() {
        let p = Fake(RefCell::new(vec![(Quantity::MapKpa, 0.0)]));
        let fes = [fe("AN1", 10e3, None, 100.0, None)];
        let mut b = AnalogBank::new(&fes, vec![ChannelSpec { net: "AN1".into(), src: Src::Quantity(Quantity::MapKpa),
            sensor: linear_v(), tau_s: 0.0 }], vec![], 3.3, 5.0, 1).unwrap();
        let ch = AnalogId::find("AN1").unwrap();
        b.refresh(Time::ZERO, &p);
        p.set(Quantity::MapKpa, 3.0);
        b.refresh(Time::ZERO, &p);
        b.refresh(Time::ms(1), &p); // tau = 10k * 100n = 1 ms
        let v = b.pin_volts(ch, Time::ms(1)).unwrap();
        assert!((v / 3.0 - (1.0 - (-1f64).exp())).abs() < 0.02 * 0.632, "{v}");
        b.refresh(Time::ms(20), &p);
        assert_eq!(b.read(ch, Time::ms(20)), (3.0f64 / 3.3 * 4095.0).round() as u16);
    }

    #[test]
    fn read_interpolates_to_the_scan_instant() {
        let p = Fake(RefCell::new(vec![(Quantity::MapKpa, 0.0)]));
        let fes = [fe("AN1", 1.0, None, 0.0, None)];
        let mut b = AnalogBank::new(&fes, vec![ChannelSpec { net: "AN1".into(), src: Src::Quantity(Quantity::MapKpa),
            sensor: linear_v(), tau_s: 0.001 }], vec![], 3.3, 5.0, 1).unwrap();
        let ch = AnalogId::find("AN1").unwrap();
        b.refresh(Time::ZERO, &p);
        p.set(Quantity::MapKpa, 2.0);
        b.refresh(Time::ZERO, &p);
        b.refresh(Time::us(100), &p);
        let at_end = b.pin_volts(ch, Time::us(100)).unwrap();
        let mid = b.pin_volts(ch, Time::us(55)).unwrap(); // scan at 50 µs
        assert!((mid - at_end / 2.0).abs() < 1e-9, "{mid} {at_end}");
    }

    #[test]
    fn noise_rms_and_ratiometry_and_faults() {
        let p = Fake(RefCell::new(vec![(Quantity::MapKpa, 50.0), (Quantity::CltC, 20.0), (Quantity::Vbat, 13.0)]));
        let mut map_fe = fe("AN1", 1.0, None, 0.0, None);
        map_fe.noise_v = 5e-3;
        let fes = [map_fe, fe("AN2", 1e3, None, 0.0, Some(2490.0))];
        let map = Sensor::Linear { min: 10.0, max: 105.0, v0: 0.0, v1: 5.0, ratio: true, err_v: 0.0, r_out: 0.0 };
        let ntc = crate::sensor::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/sensors/ntc_gm.toml"))
            .unwrap().resolve(crate::boardfile::CornerMode::Typ, &mut rand_chacha::rand_core::SeedableRng::seed_from_u64(1)).unwrap().sensor;
        let faults = vec![
            SensorFault { at: Time::ms(10), net: "x".into(), kind: SensorFaultKind::SupplySag, value: 4.9 },
            SensorFault { at: Time::ms(20), net: "AN2".into(), kind: SensorFaultKind::Open, value: 0.0 },
            SensorFault { at: Time::ms(30), net: "AN2".into(), kind: SensorFaultKind::ShortGnd, value: 0.0 },
        ];
        let mut b = AnalogBank::new(&fes, vec![
            ChannelSpec { net: "AN1".into(), src: Src::Quantity(Quantity::MapKpa), sensor: map, tau_s: 0.0 },
            ChannelSpec { net: "AN2".into(), src: Src::Quantity(Quantity::CltC), sensor: ntc, tau_s: 0.0 },
        ], faults, 3.3, 5.0, 7).unwrap();
        let (an1, an2) = (AnalogId::find("AN1").unwrap(), AnalogId::find("AN2").unwrap());
        b.refresh(Time::ZERO, &p);
        b.refresh(Time::ms(1), &p);
        // noise: rms of counts around the mean, 10^4 scans
        let xs: Vec<f64> = (0..10_000).map(|k| b.read(an1, Time::ms(1) + Time::us(10 * k)) as f64).collect();
        let mean = xs.iter().sum::<f64>() / xs.len() as f64;
        let rms = (xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / xs.len() as f64).sqrt() * 3.3 / 4095.0;
        assert!((rms / 5e-3 - 1.0).abs() < 0.1, "{rms}");
        let v5 = b.pin_volts(an1, Time::ms(1)).unwrap();
        b.refresh(Time::ms(11), &p);
        let v49 = b.pin_volts(an1, Time::ms(11)).unwrap();
        assert!((v49 / v5 - 0.98).abs() < 1e-9);
        // thermistor 20 °C on 2490 Ω to 4.9 V: 3520/(3520+2490)*4.9
        let t = b.pin_volts(an2, Time::ms(11)).unwrap();
        assert!((t - 3520.0 / 6010.0 * 4.9).abs() < 1e-6, "{t}");
        b.refresh(Time::ms(21), &p);
        assert!((b.pin_volts(an2, Time::ms(21)).unwrap() - 4.9).abs() < 1e-9);
        assert_eq!(b.read(an2, Time::ms(21)), 4095);
        b.refresh(Time::ms(31), &p);
        assert_eq!(b.read(an2, Time::ms(31)), 0);
    }

    #[test]
    fn external_channel_follows_set_external_through_its_rc() {
        let p = Fake(RefCell::new(vec![]));
        let fes = [fe("AN5", 7.5e3, None, 10.0, None)];
        let mut b = AnalogBank::new(&fes, vec![ChannelSpec { net: "AN5".into(), src: Src::External, sensor: Sensor::Direct,
            tau_s: 0.0 }], vec![], 3.3, 5.0, 1).unwrap();
        let ch = AnalogId::find("AN5").unwrap();
        b.set_external(ch, Time::ZERO, 1.0); // before the start: the channel starts settled there
        b.refresh(Time::ZERO, &p);
        assert!((b.pin_volts(ch, Time::ZERO).unwrap() - 1.0).abs() < 1e-12);
        b.set_external(ch, Time::ZERO, 2.5);
        b.refresh(Time::us(80), &p); // tau = 7.5k * 10n = 75 µs; 80 µs is a scan instant
        let v = b.pin_volts(ch, Time::us(80)).unwrap();
        assert!((v - (2.5 - 1.5 * (-80.0f64 / 75.0).exp())).abs() < 1e-9, "{v}");
        b.set_external(ch, Time::ms(2), 2.5);
        assert_eq!(b.read(ch, Time::ms(2)), (2.5f64 / 3.3 * 4095.0).round() as u16);
        // a quantity channel ignores it
        b.set_external(AnalogId::find("AN1").unwrap(), Time::ms(2), 9.0);
    }

    #[test]
    fn missing_front_end_and_unknown_fault_net_are_errors() {
        let spec = || ChannelSpec { net: "AN3".into(), src: Src::Quantity(Quantity::MapKpa), sensor: linear_v(), tau_s: 0.0 };
        assert!(AnalogBank::new(&[], vec![spec()], vec![], 3.3, 5.0, 1).is_err());
        let fes = [fe("AN3", 1.0, None, 0.0, None)];
        let f = SensorFault { at: Time::ZERO, net: "AN9".into(), kind: SensorFaultKind::Open, value: 0.0 };
        assert!(AnalogBank::new(&fes, vec![spec()], vec![f], 3.3, 5.0, 1).is_err());
    }
}
