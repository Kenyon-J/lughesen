//! Electronic throttle plant: DC motor (R, L, Kt = Ke) through a gear to the plate, dual limp-home spring, Coulomb
//! friction with stiction, viscous friction, inelastic end stops. Optional second rack on a mechanical link with
//! backlash and a synchronisation offset (twin ITB racks driven by one motor). Integrated with fixed sub-steps by the
//! engine; PWM is averaged (the electrical time constant is far above the PWM period).
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub backlash_deg: Range,
    pub offset_deg: Range,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ThrottleSpec {
    pub name: String,
    pub r_ohm: Range,
    pub l_mh: Range,
    /// Motor torque constant (= back-EMF constant, SI).
    pub kt_nm_per_a: Range,
    pub gear: Range,
    /// Inertia at the plate shaft, motor rotor reflected, one rack.
    pub j_kgm2: Range,
    pub coulomb_nm: Range,
    pub viscous_nm_s: Range,
    pub limp_deg: Range,
    pub preload_open_nm: Range,
    pub preload_close_nm: Range,
    pub k_open_nm_per_rad: Range,
    pub k_close_nm_per_rad: Range,
    pub closed_deg: f64,
    pub max_deg: f64,
    pub bore_mm: f64,
    /// Bores per rack (1 for a single throttle body).
    pub bores: usize,
    /// Idle-screw bypass per bore (mm²).
    pub bypass_mm2: Range,
    pub max_current_a: f64,
    #[serde(default)]
    pub linked: Option<Link>,
    #[serde(default)]
    pub source: String,
}

impl ThrottleSpec {
    /// Total throttle bores (both racks when linked).
    pub fn total_bores(&self) -> usize {
        self.bores * if self.linked.is_some() { 2 } else { 1 }
    }
}

/// Width of the detent around the limp angle where the two spring preloads blend (keeps the ODE well posed).
const LIMP_ZONE_RAD: f64 = 0.05 * std::f64::consts::PI / 180.0;

#[derive(Clone, Debug)]
pub struct Throttle {
    r: f64,
    l: f64,
    kt: f64,
    n: f64,
    j: f64,
    tc: f64,
    b: f64,
    limp: f64,
    pre_o: f64,
    pre_c: f64,
    k_o: f64,
    k_c: f64,
    lo: f64,
    hi: f64,
    pub max_current: f64,
    link: Option<(f64, f64)>,
    pub theta: f64,
    pub omega: f64,
    pub i: f64,
    pub theta2: f64,
}

impl Throttle {
    pub fn new(s: &ThrottleSpec, mode: CornerMode, rng: &mut ChaCha8Rng, offset_override: Option<f64>) -> Throttle {
        let racks = if s.linked.is_some() { 2.0 } else { 1.0 };
        let link = s.linked.as_ref().map(|l| {
            let off = offset_override.unwrap_or_else(|| l.offset_deg.pick(mode, rng));
            (l.backlash_deg.pick(mode, rng).to_radians(), off.to_radians())
        });
        let limp = s.limp_deg.pick(mode, rng).to_radians();
        let mut t = Throttle {
            r: s.r_ohm.pick(mode, rng),
            l: s.l_mh.pick(mode, rng) * 1e-3,
            kt: s.kt_nm_per_a.pick(mode, rng),
            n: s.gear.pick(mode, rng),
            j: s.j_kgm2.pick(mode, rng) * racks,
            tc: s.coulomb_nm.pick(mode, rng) * racks,
            b: s.viscous_nm_s.pick(mode, rng) * racks,
            limp,
            pre_o: s.preload_open_nm.pick(mode, rng),
            pre_c: s.preload_close_nm.pick(mode, rng),
            k_o: s.k_open_nm_per_rad.pick(mode, rng),
            k_c: s.k_close_nm_per_rad.pick(mode, rng),
            lo: s.closed_deg.to_radians(),
            hi: s.max_deg.to_radians(),
            max_current: s.max_current_a,
            link,
            theta: limp,
            omega: 0.0,
            i: 0.0,
            theta2: limp,
        };
        t.theta2 = t.slave(t.theta);
        t
    }

    /// Return-spring torque on one rack at angle θ (positive opens).
    pub fn spring(&self, th: f64) -> f64 {
        let d = th - self.limp;
        if d > LIMP_ZONE_RAD {
            -(self.pre_o + self.k_o * d)
        } else if d < -LIMP_ZONE_RAD {
            self.pre_c + self.k_c * -d
        } else {
            let f = (d + LIMP_ZONE_RAD) / (2.0 * LIMP_ZONE_RAD);
            self.pre_c + f * (-self.pre_o - self.pre_c)
        }
    }

    /// Second rack's angle: follows the first through the link, resting on the side its own spring pushes it to.
    fn slave(&self, th: f64) -> f64 {
        let Some((backlash, off)) = self.link else { return th };
        let target = th - off;
        let s = if self.spring(target) < 0.0 { target - backlash / 2.0 } else { target + backlash / 2.0 };
        s.clamp(self.lo, self.hi)
    }

    /// Spring torque of both racks referred to the motor-driven shaft.
    pub fn spring_total(&self, th: f64) -> f64 {
        self.spring(th) + if self.link.is_some() { self.spring(self.slave(th)) } else { 0.0 }
    }

    /// Advance by `dt` with bridge voltage `v` (averaged), or with the bridge off (high impedance: the current
    /// decays through the body diodes against the supply).
    pub fn step(&mut self, dt: f64, v: f64, off: bool, vbat: f64) {
        let back = self.kt * self.n * self.omega;
        if off {
            if self.i != 0.0 {
                let vd = -self.i.signum() * (vbat + 1.4);
                let ni = (self.i + dt / self.l * (vd - back)) / (1.0 + dt * self.r / self.l);
                self.i = if ni.signum() != self.i.signum() { 0.0 } else { ni };
            }
        } else {
            self.i = (self.i + dt / self.l * (v - back)) / (1.0 + dt * self.r / self.l);
        }
        let drive = self.n * self.kt * self.i + self.spring_total(self.theta);
        const STILL: f64 = 1e-3;
        if self.omega.abs() < STILL && drive.abs() <= self.tc {
            self.omega = 0.0;
        } else {
            let dir = if self.omega.abs() >= STILL { self.omega.signum() } else { drive.signum() };
            let w = self.omega + dt * (drive - self.tc * dir - self.b * self.omega) / self.j;
            // friction stops the plate, it does not reverse it within a step
            self.omega = if self.omega.abs() >= STILL && w.signum() != self.omega.signum() && (drive - self.b * self.omega).abs() <= self.tc {
                0.0
            } else {
                w
            };
        }
        self.theta += dt * self.omega;
        if self.theta <= self.lo {
            self.theta = self.lo;
            self.omega = self.omega.max(0.0);
        }
        if self.theta >= self.hi {
            self.theta = self.hi;
            self.omega = self.omega.min(0.0);
        }
        self.theta2 = self.slave(self.theta);
    }

    pub fn angle_deg(&self) -> f64 { self.theta.to_degrees() }
    pub fn angle2_deg(&self) -> f64 { self.theta2.to_degrees() }
    pub fn limp_deg(&self) -> f64 { self.limp.to_degrees() }
}

/// Sim-side DBW controller (perfect sensing): PID on angle with spring feed-forward, motor current limited to the
/// throttle's rating, output clamped to the supply. Called at 1 kHz like a production ECU loop.
#[derive(Clone, Debug)]
pub struct DbwPid {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    integ: f64,
}

impl Default for DbwPid {
    // tuned on both library plants (sweep_gains): ~50 ms 10-90 % rise, < 2 % overshoot
    fn default() -> Self { DbwPid { kp: 90.0, ki: 1000.0, kd: 1.6, integ: 0.0 } }
}

impl DbwPid {
    pub const PERIOD_S: f64 = 1e-3;
    const INTEG_BAND_DEG: f64 = 3.0;
    const INTEG_MAX_V: f64 = 4.0;

    pub fn update(&mut self, target_deg: f64, p: &Throttle, vbat: f64) -> f64 {
        let target = target_deg.to_radians().clamp(p.lo, p.hi);
        let e = target - p.theta;
        let ff = -p.spring_total(p.theta) / (p.n * p.kt) * p.r;
        let back = p.kt * p.n * p.omega;
        let imax = p.max_current * 0.95;
        let (lo, hi) = ((back - imax * p.r).max(-vbat), (back + imax * p.r).min(vbat));
        let raw = self.kp * e + self.ki * self.integ - self.kd * p.omega + ff;
        // anti-windup (conditional integration): integrate only near the target and while not saturated
        if e.abs() < Self::INTEG_BAND_DEG.to_radians() && raw > lo && raw < hi {
            self.integ = (self.integ + e * Self::PERIOD_S).clamp(-Self::INTEG_MAX_V / self.ki, Self::INTEG_MAX_V / self.ki);
        }
        (self.kp * e + self.ki * self.integ - self.kd * p.omega + ff).clamp(lo, hi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;
    use std::path::Path;

    fn load(f: &str) -> ThrottleSpec {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("components/throttles").join(f);
        toml::from_str(&std::fs::read_to_string(p).unwrap()).unwrap()
    }

    fn plant(f: &str) -> Throttle {
        Throttle::new(&load(f), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1), None)
    }

    const DT: f64 = 20e-6;

    /// Time (s) to first reach `deg` with a constant input, or None within `max_s`.
    fn time_to(p: &mut Throttle, v: f64, off: bool, max_s: f64, pred: impl Fn(&Throttle) -> bool) -> Option<f64> {
        let mut t = 0.0;
        while t < max_s {
            if pred(p) {
                return Some(t);
            }
            p.step(DT, v, off, 12.0);
            t += DT;
        }
        None
    }

    #[test]
    fn bosch_opens_returns_and_draws_rated_current() {
        let mut p = plant("bosch_etb_70.toml");
        assert!((p.angle_deg() - p.limp_deg()).abs() < 1e-9, "rests at limp");
        let t_open = time_to(&mut p, 12.0, false, 0.5, |p| p.angle_deg() >= 80.0).expect("opens");
        println!("Bosch ETB: limp to 80 deg in {:.1} ms at 12 V", t_open * 1e3);
        assert!((0.030..=0.100).contains(&t_open), "{t_open}");
        let limp = p.limp_deg();
        let t_back = time_to(&mut p, 0.0, true, 0.5, |p| (p.angle_deg() - limp).abs() < 1.0).expect("springs back");
        println!("Bosch ETB: back to limp in {:.1} ms with the bridge off", t_back * 1e3);
        assert!(t_back <= 0.150, "{t_back}");
        // stall at the closed stop driving closed: current settles at V / R
        let mut p = plant("bosch_etb_70.toml");
        time_to(&mut p, -12.0, false, 0.3, |_| false);
        assert!((p.i.abs() - 12.0 / p.r).abs() < 0.05, "{}", p.i);
        assert!(p.i.abs() < 10.0, "stall current {:.2} A must stay under the 10 A rating", p.i.abs());
    }

    fn step_response(f: &str, from: f64, to: f64) -> (f64, f64, f64) {
        let mut p = plant(f);
        let mut pid = DbwPid::default();
        let mut t = 0.0;
        let mut next = 0.0;
        let mut v = 0.0;
        let mut target = from;
        let (mut t10, mut t90, mut peak) = (None, None, f64::MIN);
        while t < 0.8 {
            if t >= 0.3 {
                target = to;
            }
            if t >= next {
                v = pid.update(target, &p, 12.0);
                next += DbwPid::PERIOD_S;
            }
            p.step(DT, v, false, 12.0);
            t += DT;
            if t >= 0.3 {
                let a = p.angle_deg();
                peak = peak.max(a);
                if t10.is_none() && a >= from + 0.1 * (to - from) { t10 = Some(t); }
                if t90.is_none() && a >= from + 0.9 * (to - from) { t90 = Some(t); }
            }
        }
        let rise = t90.unwrap() - t10.unwrap();
        ((rise), (peak - to) / (to - from), (p.angle_deg() - to).abs())
    }

    #[test]
    fn pid_step_on_the_bosch_plant() {
        let (rise, over, err) = step_response("bosch_etb_70.toml", 10.0, 60.0);
        println!("Bosch ETB 10->60 deg: rise {:.1} ms, overshoot {:.1} %, final error {err:.3} deg", rise * 1e3, over * 100.0);
        assert!(rise < 0.120 && over < 0.05 && err < 0.3, "{rise} {over} {err}");
    }

    #[test]
    fn pid_step_on_the_twin_racks_and_link_lag() {
        let (rise, over, err) = step_response("moto_triple_rack_twin.toml", 10.0, 60.0);
        println!("twin racks 10->60 deg: rise {:.1} ms, overshoot {:.1} %, final error {err:.3} deg", rise * 1e3, over * 100.0);
        assert!(rise < 0.200 && over < 0.05 && err < 0.5, "{rise} {over} {err}");
        let s = load("moto_triple_rack_twin.toml");
        let mut p = Throttle::new(&s, CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1), Some(0.0));
        time_to(&mut p, 6.0, false, 0.3, |p| p.angle_deg() > 40.0);
        let lag = p.angle_deg() - p.angle2_deg();
        assert!((lag - s.linked.as_ref().unwrap().backlash_deg.typ / 2.0).abs() < 1e-6, "slave lags by half the backlash: {lag}");
    }
}

#[cfg(test)]
mod tune {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    fn run(f: &str, pid: &DbwPid) -> (f64, f64, f64) {
        let p0: ThrottleSpec = toml::from_str(&std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/throttles").join(f)).unwrap()).unwrap();
        let mut p = Throttle::new(&p0, CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1), None);
        let mut pid = pid.clone();
        let (mut t, mut next, mut v, dt) = (0.0, 0.0, 0.0, 20e-6);
        let (mut t10, mut t90, mut peak) = (None, None, f64::MIN);
        while t < 0.8 {
            let target = if t >= 0.3 { 60.0 } else { 10.0 };
            if t >= next { v = pid.update(target, &p, 12.0); next += DbwPid::PERIOD_S; }
            p.step(dt, v, false, 12.0);
            t += dt;
            if t >= 0.3 { let a = p.angle_deg(); peak = peak.max(a);
                if t10.is_none() && a >= 15.0 {
                    t10 = Some(t);
                }
                if t90.is_none() && a >= 55.0 {
                    t90 = Some(t);
                }
            }
        }
        (t90.unwrap_or(9.0) - t10.unwrap_or(0.0), (peak - 60.0) / 50.0, (p.angle_deg() - 60.0).abs())
    }

    #[test]
    #[ignore = "tuning aid"]
    fn sweep_gains() {
        for kp in [25.0, 40.0, 60.0, 90.0] { for kd in [0.6, 1.0, 1.6] { for ki in [300.0, 1000.0, 3000.0] {
            let pid = DbwPid { kp, ki, kd, ..Default::default() };
            let (a, b) = (run("bosch_etb_70.toml", &pid), run("moto_triple_rack_twin.toml", &pid));
            if true {
                println!("kp {kp} kd {kd} ki {ki}: bosch rise {:.1} ms os {:.1}% err {:.2} | twin rise {:.1} os {:.1}% err {:.2}", a.0*1e3, a.1*100.0, a.2, b.0*1e3, b.1*100.0, b.2);
            }
        }}}
    }
}
