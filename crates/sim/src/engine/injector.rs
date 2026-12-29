//! High-impedance saturated injector: flow ∝ √ΔP, dead time from a supply-voltage table plus a pressure term,
//! scatter below the linear range, coil current for the driver-rating check.
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

/// EV14-class high-impedance dead time (ms) against supply voltage at 3 bar. Estimate from Ford Racing EV14 550 cc
/// data (14 V 0.538 ms, 12 V 0.846 ms) and the published curve shape (steepest below 10 V).
pub const EV14_DEAD: [[f64; 2]; 6] = [[6.0, 3.2], [8.0, 1.95], [10.0, 1.25], [12.0, 0.85], [14.0, 0.54], [16.0, 0.40]];

fn interp(t: &[[f64; 2]], x: f64) -> f64 {
    if x <= t[0][0] {
        return t[0][1];
    }
    if x >= t[t.len() - 1][0] {
        return t[t.len() - 1][1];
    }
    let i = t.partition_point(|p| p[0] <= x);
    let (a, b) = (t[i - 1], t[i]);
    a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct InjectorSpec {
    pub name: String,
    /// Static flow at `ref_bar` (cc/min of petrol).
    pub flow_ccmin: Range,
    pub ref_bar: f64,
    /// [V, ms] at ref_bar.
    pub dead_ms: Vec<[f64; 2]>,
    /// Multiplier on the dead-time table (part-to-part spread).
    pub dead_scale: Range,
    pub dead_ms_per_bar: f64,
    pub linear_min_ms: f64,
    pub small_scatter: f64,
    pub r_ohm: Range,
    pub l_mh: Range,
    #[serde(default)]
    pub source: String,
}

impl InjectorSpec {
    /// EV14-class high-impedance part of the given flow (used when a run names no injector file).
    pub fn default_for(flow_ccmin: f64) -> InjectorSpec {
        InjectorSpec {
            name: format!("EV14-class {flow_ccmin} cc/min"),
            flow_ccmin: Range { min: flow_ccmin * 0.98, typ: flow_ccmin, max: flow_ccmin * 1.02 },
            ref_bar: 3.0,
            dead_ms: EV14_DEAD.to_vec(),
            dead_scale: Range { min: 0.9, typ: 1.0, max: 1.1 },
            dead_ms_per_bar: 0.03,
            linear_min_ms: 0.8,
            small_scatter: 0.05,
            r_ohm: Range { min: 11.4, typ: 12.0, max: 12.6 },
            l_mh: Range { min: 6.0, typ: 8.0, max: 10.0 },
            source: "built-in EV14-class default (estimate)".into(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Injector {
    q_kg_s: f64,
    ref_bar: f64,
    dead: Vec<[f64; 2]>,
    scale: f64,
    per_bar: f64,
    pub linear_min_s: f64,
    scatter: f64,
    r: f64,
    l: f64,
}

impl Injector {
    pub fn new(s: &InjectorSpec, mode: CornerMode, rng: &mut ChaCha8Rng) -> Injector {
        Injector {
            q_kg_s: s.flow_ccmin.pick(mode, rng) * 1e-6 / 60.0 * 740.0,
            ref_bar: s.ref_bar,
            dead: s.dead_ms.clone(),
            scale: s.dead_scale.pick(mode, rng),
            per_bar: s.dead_ms_per_bar,
            linear_min_s: s.linear_min_ms * 1e-3,
            scatter: s.small_scatter,
            r: s.r_ohm.pick(mode, rng),
            l: s.l_mh.pick(mode, rng) * 1e-3,
        }
    }

    pub fn flow_kg_s(&self, dp_bar: f64) -> f64 { self.q_kg_s * (dp_bar.max(0.0) / self.ref_bar).sqrt() }

    pub fn dead_s(&self, v: f64, dp_bar: f64) -> f64 {
        (interp(&self.dead, v) * self.scale + self.per_bar * (dp_bar - self.ref_bar)).max(0.0) * 1e-3
    }

    /// Fuel delivered by one pulse; `noise` is a standard normal sample. Returns (kg, in the small-pulse region).
    pub fn mass_kg(&self, pulse_s: f64, v: f64, dp_bar: f64, noise: f64) -> (f64, bool) {
        let eff = (pulse_s - self.dead_s(v, dp_bar)).max(0.0);
        let small = eff > 0.0 && eff < self.linear_min_s;
        let k = if small { 1.0 + noise * self.scatter } else { 1.0 };
        (self.flow_kg_s(dp_bar) * eff * k.max(0.0), small)
    }

    /// Coil current at the end of a pulse (A).
    pub fn peak_current(&self, pulse_s: f64, v: f64) -> f64 {
        v / self.r * (1.0 - (-pulse_s * self.r / self.l).exp())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    fn inj() -> Injector {
        Injector::new(&InjectorSpec::default_for(550.0), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1))
    }

    #[test]
    fn mass_dead_time_and_pressure() {
        let i = inj();
        let q = 550.0e-6 / 60.0 * 740.0;
        let (m, small) = i.mass_kg(3e-3, 14.0, 3.0, 0.0);
        assert!(!small && (m / (q * (3e-3 - 0.54e-3)) - 1.0).abs() < 0.005);
        assert!(i.mass_kg(3e-3, 9.0, 3.0, 0.0).0 < 0.85 * m);
        assert!((i.flow_kg_s(3.66) / i.flow_kg_s(3.0) - (3.66f64 / 3.0).sqrt()).abs() < 1e-12);
        assert!(i.mass_kg(1.0e-3, 14.0, 3.0, 0.0).1, "0.46 ms effective is below the linear minimum");
        assert!((i.peak_current(10e-3, 14.0) - 14.0 / 12.0).abs() < 0.01);
    }
}
