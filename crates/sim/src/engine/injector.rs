//! High-impedance saturated injector: flow ∝ √ΔP, more flow in short pulses, dead time from a supply-voltage table plus a
//! pressure term, scatter in pulses too short to repeat, coil current for the driver-rating check.
//! The two slopes are Ford's way to characterise an injector: docs/bench/2026-11-29-fuel-ignition-design.md, 2.3.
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
    /// Flow in short pulses, as a multiple of the static flow. It holds up to this open time (ms, dead time not counted).
    pub short_flow: Range,
    pub short_until_ms: f64,
    /// Shortest open time that repeats, ms. Below it the opening varies from pulse to pulse, by this share of a pulse just as long.
    pub repeatable_ms: f64,
    pub scatter: f64,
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
            // flow and dead time carry the spread: about 7 % of an idle pulse, all of it one way
            short_flow: Range { min: 1.22, typ: 1.22, max: 1.22 },
            short_until_ms: 1.13,
            repeatable_ms: 0.7,
            scatter: 0.05,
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
    short_flow: f64,
    short_until_s: f64,
    pub repeatable_s: f64,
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
            short_until_s: s.short_until_ms * 1e-3,
            repeatable_s: s.repeatable_ms * 1e-3,
            scatter: s.scatter,
            r: s.r_ohm.pick(mode, rng),
            l: s.l_mh.pick(mode, rng) * 1e-3,
            // drawn last, so that a seed still gives the other parts it always gave
            short_flow: s.short_flow.pick(mode, rng),
        }
    }

    pub fn flow_kg_s(&self, dp_bar: f64) -> f64 { self.q_kg_s * (dp_bar.max(0.0) / self.ref_bar).sqrt() }

    pub fn dead_s(&self, v: f64, dp_bar: f64) -> f64 {
        (interp(&self.dead, v) * self.scale + self.per_bar * (dp_bar - self.ref_bar)).max(0.0) * 1e-3
    }

    /// Fuel through an injector open for this long, kg.
    pub fn open_kg(&self, open_s: f64, dp_bar: f64) -> f64 {
        self.flow_kg_s(dp_bar) * (open_s + (self.short_flow - 1.0) * open_s.min(self.short_until_s))
    }

    /// Fuel delivered by one pulse; `noise` is a standard normal sample. Returns (kg, too short to repeat).
    pub fn mass_kg(&self, pulse_s: f64, v: f64, dp_bar: f64, noise: f64) -> (f64, bool) {
        let open = (pulse_s - self.dead_s(v, dp_bar)).max(0.0);
        let short = open > 0.0 && open < self.repeatable_s;
        // the moment of opening varies by a time, whatever the length of the pulse
        let open = if short { (open + noise * self.scatter * self.repeatable_s).max(0.0) } else { open };
        (self.open_kg(open, dp_bar), short)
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
        assert!(!small && (m / (q * (3e-3 - 0.54e-3 + 0.22 * 1.13e-3)) - 1.0).abs() < 0.005);
        assert!(i.mass_kg(3e-3, 9.0, 3.0, 0.0).0 < 0.85 * m);
        assert!((i.flow_kg_s(3.66) / i.flow_kg_s(3.0) - (3.66f64 / 3.0).sqrt()).abs() < 1e-12);
        assert!(i.mass_kg(1.0e-3, 14.0, 3.0, 0.0).1, "open for 0.46 ms: too short to repeat");
        assert!(!i.mass_kg(1.4e-3, 14.0, 3.0, 0.0).1, "0.86 ms: short, but it repeats");
        assert!((i.peak_current(10e-3, 14.0) - 14.0 / 12.0).abs() < 0.01);
    }

    /// Ford's own arithmetic for its two parts: fuel over the slope for its size, up to and beyond the mass where they meet.
    #[test]
    fn agrees_with_fords_figures() {
        const MG_PER_LB: f64 = 453_592.37;
        for (file, low, high, corner) in [("ford_m39", 0.013548, 0.011133, 1.526e-5), ("ford_lu60", 0.017552, 0.016741, 3.363e-5)] {
            let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("components/injectors/{file}.toml"));
            let spec: InjectorSpec = toml::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
            let i = Injector::new(&spec, CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1));
            for lb in [0.5e-5, 1.0e-5, 1.526e-5, 2.0e-5, 3.363e-5, 6.0e-5, 12.0e-5f64] {
                let open_s = lb.min(corner) / low + (lb - corner).max(0.0) / high;
                let mg = i.open_kg(open_s, spec.ref_bar) * 1e6;
                assert!((mg / (lb * MG_PER_LB) - 1.0).abs() < 0.003, "{file}: {mg:.3} mg for {:.3}", lb * MG_PER_LB);
            }
        }
    }
}
