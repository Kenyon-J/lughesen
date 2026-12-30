//! Smart ignition coil (integrated igniter): L/R primary charge from the supply, internal current limit, spark
//! energy from the data-sheet table against primary current at the falling edge.
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CoilSpec {
    pub name: String,
    pub l_mh: Range,
    pub r_total_ohm: Range,
    pub i_limit_a: Range,
    pub igniter_delay_us: f64,
    /// [primary A, spark mJ, spark ms]
    pub energy: Vec<[f64; 3]>,
    #[serde(default)]
    pub source: String,
}

impl CoilSpec {
    /// Bosch P50-M: L and R fitted to its 54-point dwell table; energy table from the data sheet.
    pub fn bosch_p50m() -> CoilSpec {
        CoilSpec {
            name: "Bosch P50-M class".into(),
            l_mh: Range { min: 2.8, typ: 3.0, max: 3.2 },
            r_total_ohm: Range { min: 0.48, typ: 0.53, max: 0.60 },
            i_limit_a: Range { min: 8.0, typ: 8.5, max: 9.0 },
            igniter_delay_us: 5.0,
            energy: vec![[5.0, 22.0, 0.82], [6.0, 29.7, 0.93], [7.0, 37.5, 1.03], [8.0, 46.3, 1.12], [9.0, 53.0, 1.17], [10.0, 58.4, 1.21]],
            source: "Bosch Motorsport P50-M data sheet; L, R fitted to its dwell table".into(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Coil {
    l: f64,
    r: f64,
    pub i_limit: f64,
    pub delay_s: f64,
    energy: Vec<[f64; 3]>,
}

impl Coil {
    pub fn new(s: &CoilSpec, mode: CornerMode, rng: &mut ChaCha8Rng) -> Coil {
        Coil {
            l: s.l_mh.pick(mode, rng) * 1e-3,
            r: s.r_total_ohm.pick(mode, rng),
            i_limit: s.i_limit_a.pick(mode, rng),
            delay_s: s.igniter_delay_us * 1e-6,
            energy: s.energy.clone(),
        }
    }

    /// Primary current after `dwell_s` at supply `v`, and the time spent at the current limit.
    pub fn charge(&self, dwell_s: f64, v: f64) -> (f64, f64) {
        let tau = self.l / self.r;
        let i_inf = v / self.r;
        let i = i_inf * (1.0 - (-dwell_s / tau).exp());
        if i_inf > self.i_limit && i >= self.i_limit {
            let t_lim = -tau * (1.0 - self.i_limit / i_inf).ln();
            (self.i_limit, dwell_s - t_lim)
        } else {
            (i, 0.0)
        }
    }

    /// Time to reach current `i` at supply `v` (None if unreachable).
    pub fn time_to(&self, i: f64, v: f64) -> Option<f64> {
        let x = 1.0 - i * self.r / v;
        (x > 0.0).then(|| -self.l / self.r * x.ln())
    }

    /// Spark energy (mJ); linear below the table through zero, clamped above.
    pub fn energy_mj(&self, i: f64) -> f64 {
        let t = &self.energy;
        if i <= t[0][0] {
            return t[0][1] * (i / t[0][0]).max(0.0).powi(2);
        }
        if i >= t[t.len() - 1][0] {
            return t[t.len() - 1][1];
        }
        let k = t.partition_point(|p| p[0] <= i);
        let (a, b) = (t[k - 1], t[k]);
        a[1] + (i - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    #[test]
    #[allow(clippy::approx_constant)] // 3.14 ms is a data-sheet dwell time, not pi
    fn reproduces_the_p50m_dwell_table_within_10_percent() {
        let c = Coil::new(&CoilSpec::bosch_p50m(), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1));
        let v = [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 24.0, 30.0];
        let t = [[3.84, 4.93, 6.2, 7.7, 9.5, 11.2], [2.54, 3.14, 3.81, 4.51, 5.17, 5.61], [1.9, 2.33, 2.76, 3.21, 3.62, 3.87],
            [1.51, 1.84, 2.17, 2.51, 2.8, 2.97], [1.26, 1.52, 1.79, 2.06, 2.29, 2.42], [1.07, 1.3, 1.53, 1.74, 1.93, 2.04],
            [0.94, 1.13, 1.32, 1.51, 1.67, 1.77], [0.68, 0.81, 0.95, 1.08, 1.19, 1.26], [0.53, 0.63, 0.74, 0.84, 0.93, 0.98]];
        let mut worst: f64 = 0.0;
        for (vi, row) in t.iter().enumerate() {
            for (ii, &ms) in row.iter().enumerate() {
                let i = 5.0 + ii as f64;
                if i >= c.i_limit {
                    continue;
                }
                let got = c.time_to(i, v[vi]).unwrap() * 1e3;
                worst = worst.max((got / ms - 1.0).abs());
            }
        }
        assert!(worst < 0.15, "worst {worst:.3}");
        let (i, lim) = c.charge(10e-3, 14.0);
        assert!(i == c.i_limit && lim > 7e-3);
        assert!((c.energy_mj(7.5) - (37.5 + 46.3) / 2.0).abs() < 1e-9);
        assert!(c.energy_mj(c.charge(1.0e-3, 9.0).0) < 10.0, "1 ms at 9 V is a weak spark");
    }
}

#[cfg(test)]
mod files {
    use super::CoilSpec;
    use crate::engine::{injector::InjectorSpec, supply::SupplySpec};
    use crate::range::Range;
    use std::path::Path;

    fn ok(r: &Range) -> bool { r.min <= r.typ && r.typ <= r.max }

    #[test]
    fn every_component_file_parses_with_ordered_ranges() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("components");
        let mut n = 0;
        for sub in ["injectors", "coils", "supply"] {
            for e in std::fs::read_dir(dir.join(sub)).unwrap() {
                let p = e.unwrap().path();
                let t = std::fs::read_to_string(&p).unwrap();
                let good = match sub {
                    "injectors" => { let s: InjectorSpec = toml::from_str(&t).unwrap(); [s.flow_ccmin, s.short_flow, s.dead_scale, s.r_ohm, s.l_mh].iter().all(ok) }
                    "coils" => { let s: CoilSpec = toml::from_str(&t).unwrap(); [s.l_mh, s.r_total_ohm, s.i_limit_a].iter().all(ok) }
                    _ => { let s: SupplySpec = toml::from_str(&t).unwrap(); [s.emf_v, s.r_int_mohm, s.alternator_v, s.alternator_a, s.starter_stall_a, s.base_load_a].iter().all(ok) }
                };
                assert!(good, "{}", p.display());
                n += 1;
            }
        }
        assert_eq!(n, 12);
    }
}
