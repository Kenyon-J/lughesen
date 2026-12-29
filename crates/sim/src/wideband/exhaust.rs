//! Exhaust path from the valves to the wideband tip (spec §5): each EVO pulse enters the pipe as a plug of gas, is
//! carried by the flow of the pulses behind it (`delay = V_pipe / Q`, Q the volume flow at the pipe temperature), and
//! reaches the tip through a first-order mixing stage. The gas cools on the way; the pipe at the sensor passes the dew
//! point once enough exhaust heat has been delivered. Picker names `exhaust.<key>`; every value is an estimate unless
//! its comment cites a source.
use super::lsu::Exhaust;
use crate::{
    engine::{ExhaustPulse, AFR_ST},
    range::{Picker, Range},
    time::Time,
};
use std::collections::VecDeque;

/// Gas constant of air and exhaust gas, J/(kg·K) (as the engine model).
const R_GAS: f64 = 287.0;
/// Molar mass of air, g/mol.
const M_AIR: f64 = 28.96;
/// Span of the first pulse's outflow (no earlier pulse to take an interval from), s: about one firing interval of a
/// cranking 8-cylinder (≈ 200 rpm). A numerical start value, not a physical parameter.
const FIRST_SPAN_S: f64 = 0.075;
/// Longest outflow span of one pulse, s: after a longer gap the engine has stopped and the flow with it. At least
/// twice the pulse interval of the feeding cylinders at `CRANK_MIN_RPM`, so a sensor on a few cylinders of a slowly
/// cranking engine still sees flow.
const MAX_SPAN_S: f64 = 0.2;
/// Slowest cranking speed the flow span allows for, rpm.
const CRANK_MIN_RPM: f64 = 100.0;

fn r(min: f64, typ: f64, max: f64) -> Range { Range { min, typ, max } }

/// The exhaust path's ranges.
#[derive(Clone, Debug)]
pub struct ExhaustSpec {
    /// Mixing stage after the plug flow (pulse mixing in the collector, the sensor's protection tube), ms. Estimate.
    pub mix_tau_ms: Range,
    /// Fraction of the gas temperature rise above ambient lost between EVO and the sensor. Estimate (Heywood §14.2:
    /// exhaust ports and manifolds take a few hundred kelvin off the cylinder exhaust temperature).
    pub cool_frac: Range,
    /// Exhaust heat (above ambient) delivered to the sensor position until the pipe there passes the dew point, kJ.
    /// Estimate, sized so idle takes 20/40/60 s (spec §4: tens of seconds from cold idle, less under load): with the
    /// wall heat transfer and residual gas model (Task 5b) the LS1 at 800 rpm delivers about 4.8 kW above ambient to
    /// the sensor position (dew point after 40 s at typ), 2500 rpm part load about 51 kW (4 s), 6000 rpm WOT about
    /// 274 kW (under 1 s). Re-sized in Task 6 from 180/360/540 kJ (sized for the engine before Task 5b, 9 kW at idle).
    pub q_dew_kj: Range,
    /// Hexagon (sensor housing) temperature: a lag of the gas temperature with this time constant, s. Estimate.
    pub hex_tau_s: Range,
    /// ... reaching this fraction of the gas temperature rise above ambient. Estimate (TPI §2: hexagon ≤ 600 °C at
    /// up to 930 °C gas).
    pub hex_frac: Range,
    /// Specific heat of the exhaust gas, J/(kg·K): Heywood §4.7, burned gas 1.1-1.2 kJ/(kg·K) at 600-1200 K.
    pub cp_j_per_kgk: Range,
    /// Molar mass of the fuel, g/mol, for the O2 content of an unburned mixture: Heywood App. D, gasoline ≈ 110.
    pub fuel_g_per_mol: Range,
}

impl Default for ExhaustSpec {
    fn default() -> Self {
        ExhaustSpec {
            mix_tau_ms: r(5.0, 10.0, 20.0),
            cool_frac: r(0.15, 0.25, 0.35),
            q_dew_kj: r(97.0, 194.0, 290.0),
            hex_tau_s: r(60.0, 120.0, 240.0),
            hex_frac: r(0.5, 0.6, 0.7),
            cp_j_per_kgk: r(1100.0, 1150.0, 1200.0),
            fuel_g_per_mol: r(100.0, 110.0, 120.0),
        }
    }
}

/// `ExhaustSpec` resolved for one run (SI units).
#[derive(Clone, Copy, Debug)]
pub struct ExhaustParams {
    pub mix_tau_s: f64,
    pub cool_frac: f64,
    pub q_dew_j: f64,
    pub hex_tau_s: f64,
    pub hex_frac: f64,
    pub cp: f64,
    pub fuel_g_per_mol: f64,
}

impl ExhaustSpec {
    pub fn resolve(&self, p: &mut Picker) -> ExhaustParams {
        let mut pos = |key: &str, r: &Range| p.pick_pos(&format!("exhaust.{key}"), r);
        ExhaustParams {
            mix_tau_s: pos("mix_tau_ms", &self.mix_tau_ms) * 1e-3,
            cool_frac: pos("cool_frac", &self.cool_frac).min(1.0),
            q_dew_j: pos("q_dew_kj", &self.q_dew_kj) * 1e3,
            hex_tau_s: pos("hex_tau_s", &self.hex_tau_s),
            hex_frac: pos("hex_frac", &self.hex_frac).min(1.0),
            cp: pos("cp_j_per_kgk", &self.cp_j_per_kgk),
            fuel_g_per_mol: pos("fuel_g_per_mol", &self.fuel_g_per_mol),
        }
    }
}

/// Where the sensor sits and what feeds it.
#[derive(Clone, Debug)]
pub struct ExhaustSetup {
    /// Pipe volume from the cylinders feeding the sensor to the tip, m³.
    pub pipe_volume_m3: f64,
    /// Cylinder numbers feeding the sensor (empty: all).
    pub cylinders: Vec<u8>,
    /// How many cylinders feed it (the pulses per engine cycle it sees).
    pub n_feed: usize,
    pub t_amb_k: f64,
    /// Absolute pressure in the pipe, Pa.
    pub p_pa: f64,
}

/// A pulse's gas on its way to the tip.
#[derive(Clone, Copy, Debug)]
struct Parcel {
    /// Cumulative flow volume at which its front reaches the tip, m³.
    v_exit: f64,
    phi: f64,
    t_k: f64,
    m: f64,
}

/// Volume flow through the pipe: `rate` from `t0` (cumulative volume `v0`) to `t1`, then nothing.
#[derive(Clone, Copy, Debug)]
struct Flow {
    t0: Time,
    t1: Time,
    v0: f64,
    rate: f64,
    mrate: f64,
}

impl Flow {
    fn vcum(&self, t: Time) -> f64 { self.v0 + self.rate * (t.min(self.t1) - self.t0).as_secs_f64().max(0.0) }
    fn on(&self, t: Time) -> bool { t >= self.t0 && t < self.t1 }
}

fn secs(s: f64) -> Time { Time((s * 1e12).ceil() as i64) }

/// The exhaust path of one sensor.
#[derive(Clone, Debug)]
pub struct ExhaustPath {
    p: ExhaustParams,
    s: ExhaustSetup,
    next_seq: u64,
    /// Pulses taken from the plant whose EVO is still ahead, by time.
    inbox: VecDeque<(Time, ExhaustPulse)>,
    /// Recent pulse times (up to `n_feed`), for the outflow span.
    recent: VecDeque<Time>,
    flow: Flow,
    transit: VecDeque<Parcel>,
    /// Mixer inlet and state: 1/λ and temperature (K).
    inlet: (f64, f64),
    mix: (f64, f64),
    t_hex_k: f64,
    now: Time,
    heat_j: f64,
    dew_at: Option<Time>,
    first_burned: Option<Time>,
    /// 1/λ of the last pulse that entered the pipe.
    valves_phi: f64,
}

impl ExhaustPath {
    /// A cold pipe full of ambient air at `t0`.
    pub fn new(p: ExhaustParams, s: ExhaustSetup, t0: Time) -> ExhaustPath {
        let amb = s.t_amb_k;
        ExhaustPath {
            p,
            next_seq: 0,
            inbox: VecDeque::new(),
            recent: VecDeque::new(),
            flow: Flow { t0, t1: t0, v0: 0.0, rate: 0.0, mrate: 0.0 },
            transit: VecDeque::new(),
            inlet: (0.0, amb),
            mix: (0.0, amb),
            t_hex_k: amb,
            now: t0,
            heat_j: 0.0,
            dew_at: None,
            first_burned: None,
            valves_phi: 0.0,
            s,
        }
    }

    /// Take the plant's new pulses (each `seq` once) from the cylinders feeding this sensor.
    pub fn take(&mut self, pulses: &[ExhaustPulse]) {
        let from = self.next_seq;
        for &q in pulses.iter().filter(|q| q.seq >= from) {
            self.next_seq = q.seq + 1;
            if !self.s.cylinders.is_empty() && !self.s.cylinders.contains(&q.cyl) {
                continue;
            }
            let t = secs(q.t).max(self.now);
            let at = self.inbox.partition_point(|e| e.0 <= t);
            self.inbox.insert(at, (t, q));
        }
    }

    /// 1/λ the sensor sees for a pulse: burned gas has its charge's λ; an unburned mixture reads lean by its O2
    /// content (spec §5). Burned lean gas at λ holds about x_air·(1 − 1/λ) O2, so O2 fraction x reads as
    /// 1/λ = 1 − x/x_air, which for air diluted by fuel vapour is the fuel's mole fraction. Fuel cut is air (0).
    fn phi_of(&self, q: &ExhaustPulse) -> f64 {
        if q.m_air <= 0.0 {
            return if q.m_fuel > 0.0 { f64::INFINITY } else { 0.0 };
        }
        if q.burned {
            return AFR_ST * q.m_fuel / q.m_air;
        }
        let (n_fuel, n_air) = (q.m_fuel / self.p.fuel_g_per_mol, q.m_air / M_AIR);
        n_fuel / (n_air + n_fuel)
    }

    /// Gas temperature at the sensor for a gas at `t_evo_k` leaving the valves, K.
    fn tip_k(&self, t_evo_k: f64) -> f64 { self.s.t_amb_k + (1.0 - self.p.cool_frac) * (t_evo_k - self.s.t_amb_k) }

    fn max_span_s(&self) -> f64 { MAX_SPAN_S.max(2.0 * 120.0 / CRANK_MIN_RPM / self.s.n_feed.max(1) as f64) }

    fn enter(&mut self, t: Time, q: ExhaustPulse) {
        let span = match (self.recent.len(), self.recent.front(), self.recent.back()) {
            (n, Some(&first), _) if n >= self.s.n_feed.max(1) => (t - first).as_secs_f64() / n as f64,
            (_, _, Some(&last)) => (t - last).as_secs_f64(),
            _ => FIRST_SPAN_S,
        }
        .clamp(1e-6, self.max_span_s());
        self.recent.push_back(t);
        while self.recent.len() > self.s.n_feed.max(1) {
            self.recent.pop_front();
        }
        let tip = self.tip_k(q.t_gas_k);
        let t_pipe = 0.5 * (q.t_gas_k + tip);
        let m = q.m_air + q.m_fuel;
        let vol = m * R_GAS * t_pipe / self.s.p_pa;
        let f = self.flow;
        let left = (f.t1 - t).as_secs_f64().max(0.0);
        let v_here = f.vcum(t);
        let (rem_v, rem_m) = (f.rate * left, f.mrate * left);
        self.flow = Flow { t0: t, t1: t + secs(span), v0: v_here, rate: (rem_v + vol) / span, mrate: (rem_m + m) / span };
        let phi = self.phi_of(&q);
        self.valves_phi = phi;
        self.transit.push_back(Parcel { v_exit: v_here + self.s.pipe_volume_m3, phi, t_k: tip, m });
        if q.burned && self.first_burned.is_none() {
            self.first_burned = Some(t);
        }
    }

    fn next_arrival(&self) -> Option<Time> {
        let p = self.transit.front()?;
        let f = self.flow;
        if f.vcum(f.t1) < p.v_exit || f.rate <= 0.0 {
            return None;
        }
        Some(secs(f.t0.as_secs_f64() + ((p.v_exit - f.v0) / f.rate).max(0.0)).max(self.now))
    }

    fn arrive(&mut self) {
        let p = self.transit.pop_front().unwrap();
        self.inlet = (p.phi, p.t_k);
        self.heat_j += p.m * self.p.cp * (p.t_k - self.s.t_amb_k);
        if self.dew_at.is_none() && self.heat_j >= self.p.q_dew_j {
            self.dew_at = Some(self.now);
        }
    }

    /// Mixer and hexagon from `now` to `t` with the inlet held.
    fn mix_to(&mut self, t: Time) {
        let dt = (t - self.now).as_secs_f64();
        if dt <= 0.0 {
            return;
        }
        let keep = (-dt / self.p.mix_tau_s).exp();
        self.mix.0 = self.inlet.0 + (self.mix.0 - self.inlet.0) * keep;
        self.mix.1 = self.inlet.1 + (self.mix.1 - self.inlet.1) * keep;
        let amb = self.s.t_amb_k;
        let target = amb + self.p.hex_frac * (self.mix.1 - amb);
        self.t_hex_k = target + (self.t_hex_k - target) * (-dt / self.p.hex_tau_s).exp();
        self.now = t;
    }

    /// When the path next changes on its own: a pulse leaves the valves or a plug reaches the tip.
    pub fn next_event(&self) -> Option<Time> {
        [self.inbox.front().map(|e| e.0), self.next_arrival()].into_iter().flatten().min()
    }

    /// Run to `t`: pulses enter at their EVO, plugs reach the tip in order.
    pub fn advance(&mut self, t: Time) {
        loop {
            let pulse = self.inbox.front().map(|e| e.0).filter(|&e| e <= t);
            let arrival = self.next_arrival().filter(|&e| e <= t);
            match (pulse, arrival) {
                (Some(tp), Some(ta)) if ta <= tp => {
                    self.mix_to(ta);
                    self.arrive();
                }
                (_, Some(ta)) if pulse.is_none() => {
                    self.mix_to(ta);
                    self.arrive();
                }
                (Some(tp), _) => {
                    self.mix_to(tp);
                    let (_, q) = self.inbox.pop_front().unwrap();
                    self.enter(tp, q);
                }
                _ => break,
            }
        }
        self.mix_to(t);
    }

    /// The gas at the tip now.
    pub fn gas(&self) -> Exhaust {
        Exhaust {
            lambda: if self.mix.0 <= 0.0 { f64::INFINITY } else { 1.0 / self.mix.0 },
            t_gas_c: self.mix.1 - 273.15,
            p_bar: self.s.p_pa / 1e5,
            mdot_g_s: if self.flow.on(self.now) { self.flow.mrate * 1e3 } else { 0.0 },
            t_hex_c: self.t_hex_k - 273.15,
        }
    }

    /// Plug-flow delay at the present flow, `V_pipe / Q`, s (infinite with no flow).
    pub fn delay_s(&self) -> f64 {
        if self.flow.on(self.now) && self.flow.rate > 0.0 { self.s.pipe_volume_m3 / self.flow.rate } else { f64::INFINITY }
    }

    /// λ of the last pulse that left the valves (`INFINITY` for air).
    pub fn lambda_valves(&self) -> f64 { if self.valves_phi <= 0.0 { f64::INFINITY } else { 1.0 / self.valves_phi } }
    /// Exhaust heat above ambient delivered to the sensor position since start, J.
    pub fn heat_j(&self) -> f64 { self.heat_j }
    /// When the pipe at the sensor passed the dew point (None: still wet).
    pub fn dew_passed_at(&self) -> Option<Time> { self.dew_at }
    /// EVO of the first burned pulse from the cylinders feeding the sensor (the engine has started).
    pub fn first_burned_at(&self) -> Option<Time> { self.first_burned }
    pub fn params(&self) -> &ExhaustParams { &self.p }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::CornerMode;
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
    use std::collections::HashMap;

    const T_AMB: f64 = 298.0;
    const P: f64 = 1.05 * 101_325.0;
    const V_PIPE: f64 = 1.2e-3;

    fn params() -> ExhaustParams {
        let m = HashMap::new();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        ExhaustSpec::default().resolve(&mut Picker::new(CornerMode::Typ, &mut g, &m))
    }

    fn path(cyls: Vec<u8>, n_feed: usize) -> ExhaustPath {
        ExhaustPath::new(params(), ExhaustSetup { pipe_volume_m3: V_PIPE, cylinders: cyls, n_feed, t_amb_k: T_AMB, p_pa: P }, Time::ZERO)
    }

    /// An 8-cylinder pulse train at `rpm`, each `m_air` at λ `lam(cyl, t)` (`None`: unburned), EVO gas at `t_k`.
    struct Train {
        rpm: f64,
        m_air: f64,
        t_k: f64,
        seq: u64,
        t: f64,
    }

    impl Train {
        fn new(rpm: f64, m_air: f64, t_k: f64) -> Train { Train { rpm, m_air, t_k, seq: 0, t: 0.0 } }
        fn gap(&self) -> f64 { 120.0 / self.rpm / 8.0 }
        /// Pulses up to `until`; `fuel(cyl, t)` gives (m_fuel, burned).
        fn until(&mut self, until: f64, fuel: impl Fn(u8, f64) -> (f64, bool)) -> Vec<ExhaustPulse> {
            let mut v = Vec::new();
            while self.t + self.gap() <= until {
                self.t += self.gap();
                let cyl = (self.seq % 8) as u8 + 1;
                let (m_fuel, burned) = fuel(cyl, self.t);
                v.push(ExhaustPulse { seq: self.seq, t: self.t, cyl, m_air: self.m_air, m_fuel, burned, t_gas_k: self.t_k });
                self.seq += 1;
            }
            v
        }
        /// The plug-flow delay this train gives at λ `lambda` with the typical path.
        fn delay(&self, p: &ExhaustParams, lambda: f64) -> f64 {
            let tip = T_AMB + (1.0 - p.cool_frac) * (self.t_k - T_AMB);
            let m = self.m_air * (1.0 + 1.0 / (AFR_ST * lambda));
            let q = m * R_GAS * 0.5 * (self.t_k + tip) / P / self.gap();
            V_PIPE / q
        }
    }

    fn stoich(m_air: f64, lambda: f64) -> f64 { m_air / (AFR_ST * lambda) }

    /// Run `x` in 0.1 ms steps from `from` to `to`, feeding the train; returns (t, tip λ) samples.
    fn drive(x: &mut ExhaustPath, tr: &mut Train, from: f64, to: f64, fuel: impl Fn(u8, f64) -> (f64, bool)) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        let n = ((to - from) / 1e-4).round() as usize;
        for i in 1..=n {
            let t = from + i as f64 * 1e-4;
            let ps = tr.until(t + 0.002, &fuel); // the plant plans a little ahead
            x.take(&ps);
            x.advance(secs(t));
            out.push((t, x.gas().lambda));
        }
        out
    }

    #[test]
    fn fuel_step_reaches_the_tip_after_the_pipe_delay() {
        let p = params();
        let (m_air, t_step) = (0.5e-3, 0.3);
        let mut tr = Train::new(3000.0, m_air, 1200.0);
        let mut x = path(vec![], 8);
        let fuel = move |_c: u8, t: f64| (stoich(m_air, if t < t_step { 1.0 } else { 0.8 }), true);
        let s = drive(&mut x, &mut tr, 0.0, 0.6, fuel);
        // the delay of the gas after the step (richer: a little more mass, a little less delay)
        let delay = tr.delay(&p, 0.8);
        assert!((x.delay_s() / delay - 1.0).abs() < 1e-6, "{} vs {delay}", x.delay_s());
        // halfway in 1/λ between 1.0 and 0.8: the plug front plus ln 2 mixer time constants
        let half = 1.0 / (0.5 * (1.0 + 1.0 / 0.8));
        let cross = s.iter().find(|(t, l)| *t > t_step && *l < half).unwrap().0 - t_step;
        println!("delay {:.2} ms, mixer {:.1} ms, half-way after {:.2} ms", delay * 1e3, p.mix_tau_s * 1e3, cross * 1e3);
        assert!((cross - delay).abs() <= p.mix_tau_s, "{cross} vs {delay} ± {}", p.mix_tau_s);
        // the first rich gas reaches the tip one plug delay after the first rich pulse (within a firing interval)
        let first = s.iter().find(|(t, l)| *t > t_step && *l < 0.9999).unwrap().0 - t_step;
        assert!((first - delay).abs() <= tr.gap() + 1e-4, "{first} vs {delay}");
        // before the step the tip settled at λ 1
        let before = s.iter().find(|(t, _)| *t >= t_step).unwrap().1;
        assert!((before - 1.0).abs() < 1e-6, "{before}");
    }

    #[test]
    fn delay_at_6000_wot_is_at_least_5x_shorter_than_at_idle() {
        let p = params();
        // illustrative charges: idle ≈ 0.15 g at 1000 K EVO, 6000 rpm WOT ≈ 0.8 g at 1400 K
        let idle = Train::new(800.0, 0.15e-3, 1000.0).delay(&p, 1.0);
        let wot = Train::new(6000.0, 0.8e-3, 1400.0).delay(&p, 0.88);
        assert!(idle / wot >= 5.0, "idle {idle} wot {wot}");
        // and the path reports the same once running
        let mut x = path(vec![], 8);
        let mut tr = Train::new(6000.0, 0.8e-3, 1400.0);
        drive(&mut x, &mut tr, 0.0, 0.1, |_, _| (stoich(0.8e-3, 0.88), true));
        assert!((x.delay_s() / wot - 1.0).abs() < 1e-6);
    }

    #[test]
    fn a_misfiring_or_unfuelled_cylinder_reads_lean() {
        let m_air = 0.5e-3;
        for (name, odd) in [("no fuel", (0.0, false)), ("misfire", (stoich(m_air, 1.0), false))] {
            let mut x = path(vec![], 8);
            let mut tr = Train::new(3000.0, m_air, 1200.0);
            let s = drive(&mut x, &mut tr, 0.0, 0.5, move |c, _| if c == 3 { odd } else { (stoich(m_air, 1.0), true) });
            let tail: Vec<f64> = s.iter().filter(|(t, _)| *t > 0.3).map(|s| s.1).collect();
            let mean_phi = tail.iter().map(|l| 1.0 / l).sum::<f64>() / tail.len() as f64;
            println!("{name}: mean tip λ {:.3}", 1.0 / mean_phi);
            // seven cylinders at λ 1 and one with (nearly) no oxygen used: λ ≈ 8/7
            assert!(1.0 / mean_phi > 1.1 && 1.0 / mean_phi < 1.2, "{name}: {}", 1.0 / mean_phi);
        }
    }

    #[test]
    fn fuel_cut_reads_air() {
        let m_air = 0.3e-3;
        let mut x = path(vec![], 8);
        let mut tr = Train::new(3000.0, m_air, 700.0);
        let s = drive(&mut x, &mut tr, 0.0, 0.5, move |_, t| if t < 0.2 { (stoich(m_air, 1.0), true) } else { (0.0, false) });
        let before = s.iter().find(|(t, _)| *t >= 0.2).unwrap().1;
        assert!((before - 1.0).abs() < 1e-3, "{before}");
        assert!(s.last().unwrap().1 > 5.0, "{}", s.last().unwrap().1);
        assert!(x.lambda_valves().is_infinite());
    }

    #[test]
    fn dew_point_passes_on_delivered_heat_sooner_under_load() {
        let p = params();
        let mut times = Vec::new();
        for (rpm, m_air, t_k) in [(800.0, 0.15e-3, 1000.0), (3000.0, 0.6e-3, 1300.0)] {
            let mut x = path(vec![], 8);
            let mut tr = Train::new(rpm, m_air, t_k);
            let mut t = 0.0;
            while x.dew_passed_at().is_none() && t < 200.0 {
                t += 0.01;
                x.take(&tr.until(t, |_, _| (stoich(m_air, 1.0), true)));
                x.advance(secs(t));
            }
            let at = x.dew_passed_at().expect("dew point passed").as_secs_f64();
            assert!(x.heat_j() >= p.q_dew_j);
            times.push(at);
        }
        assert!(times[1] < times[0] / 3.0, "{times:?}");
    }

    #[test]
    fn a_bank_sensor_at_cranking_speed_still_sees_flow() {
        // 4 of 8 cylinders at 100 rpm: a pulse every 0.3 s, flow throughout (not a stopped engine)
        let mut x = path(vec![1, 2, 3, 4], 4);
        let ps: Vec<ExhaustPulse> = (0..6).map(|i| ExhaustPulse { seq: i, t: 0.3 * (i + 1) as f64, cyl: (i % 4) as u8 + 1,
            m_air: 0.3e-3, m_fuel: 0.0, burned: false, t_gas_k: 400.0 }).collect();
        x.take(&ps);
        x.advance(secs(1.5 + 0.25));
        assert!(x.delay_s().is_finite() && x.gas().mdot_g_s > 0.0, "{}", x.delay_s());
    }

    #[test]
    fn pulses_are_taken_once_and_filtered_by_cylinder() {
        let mut x = path(vec![1, 2], 2);
        let mut tr = Train::new(3000.0, 0.5e-3, 1200.0);
        let ps = tr.until(0.02, |_, _| (stoich(0.5e-3, 1.0), true));
        x.take(&ps);
        x.take(&ps);
        assert_eq!(x.inbox.len(), ps.iter().filter(|q| q.cyl <= 2).count());
        x.advance(secs(0.02));
        assert!(x.first_burned_at().is_some());
    }
}
