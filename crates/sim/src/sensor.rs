//! Sensor components: what a sensor puts on its wire for a physical value. Linear (ratiometric) voltage sensors
//! cover MAP, throttle and pedal tracks; NTC thermistors are interpolated in ln R against 1/T between the points of
//! their published table (exact at the table points), which is how ECU vendors tabulate them.
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SensorSpec {
    /// V = at_min_v + (x − min)/(max − min) · (at_max_v − at_min_v), scaled by Vs/5 when ratiometric; clamped to the
    /// supply.
    Linear {
        name: String,
        min: f64,
        max: f64,
        at_min_v: f64,
        at_max_v: f64,
        #[serde(default = "yes")]
        ratiometric: bool,
        /// Response time constant (ms).
        #[serde(default)]
        tau_ms: Option<Range>,
        /// Output error as % of the output span.
        #[serde(default)]
        error_pct: Option<Range>,
        #[serde(default)]
        r_out_ohm: f64,
        source: String,
    },
    /// Thermistor: (°C, Ω) table, ascending temperature. Needs a pull-up on the board.
    Ntc {
        name: String,
        table: Vec<[f64; 2]>,
        /// Thermal time constant (s).
        #[serde(default)]
        tau_s: Option<Range>,
        /// Resistance tolerance (%).
        #[serde(default)]
        tol_pct: Option<Range>,
        source: String,
    },
}

fn yes() -> bool { true }

/// What a sensor drives into the board for a value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Output {
    /// Thevenin source: volts behind ohms.
    Voltage(f64, f64),
    /// A resistance to ground (thermistor).
    Resistance(f64),
}

/// A sensor resolved for one run.
#[derive(Clone, Debug)]
pub enum Sensor {
    Linear { min: f64, max: f64, v0: f64, v1: f64, ratio: bool, err_v: f64, r_out: f64 },
    Ntc { inv_t: Vec<f64>, ln_r: Vec<f64>, scale: f64 },
    /// The value itself, in volts (battery, sensor supply sense).
    Direct,
}

/// A resolved sensor and its response time constant (s).
pub struct Resolved {
    pub sensor: Sensor,
    pub tau_s: f64,
}

impl SensorSpec {
    pub fn resolve(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> anyhow::Result<Resolved> {
        Ok(match self {
            SensorSpec::Linear { min, max, at_min_v, at_max_v, ratiometric, tau_ms, error_pct, r_out_ohm, name, .. } => {
                anyhow::ensure!(max > min, "{name}: max must exceed min");
                let err = error_pct.map(|r| r.pick(mode, rng)).unwrap_or(0.0) / 100.0 * (at_max_v - at_min_v).abs();
                Resolved {
                    sensor: Sensor::Linear { min: *min, max: *max, v0: *at_min_v, v1: *at_max_v, ratio: *ratiometric,
                        err_v: err, r_out: *r_out_ohm },
                    tau_s: tau_ms.map(|r| r.pick(mode, rng)).unwrap_or(0.0) * 1e-3,
                }
            }
            SensorSpec::Ntc { table, tau_s, tol_pct, name, .. } => {
                anyhow::ensure!(table.len() >= 2, "{name}: table needs at least two points");
                anyhow::ensure!(table.windows(2).all(|w| w[1][0] > w[0][0] && w[1][1] < w[0][1]),
                    "{name}: table must rise in temperature and fall in resistance");
                let scale = 1.0 + tol_pct.map(|r| r.pick(mode, rng)).unwrap_or(0.0) / 100.0;
                Resolved {
                    sensor: Sensor::Ntc {
                        inv_t: table.iter().map(|p| 1.0 / (p[0] + 273.15)).collect(),
                        ln_r: table.iter().map(|p| p[1].ln()).collect(),
                        scale,
                    },
                    tau_s: tau_s.map(|r| r.pick(mode, rng)).unwrap_or(0.0),
                }
            }
        })
    }
}

impl Sensor {
    /// Sensor output for value `x` with sensor supply `vs`.
    pub fn output(&self, x: f64, vs: f64) -> Output {
        match self {
            Sensor::Linear { min, max, v0, v1, ratio, err_v, r_out } => {
                let v = v0 + (x - min) / (max - min) * (v1 - v0) + err_v;
                let v = if *ratio { v * vs / 5.0 } else { v };
                Output::Voltage(v.clamp(0.0, vs), *r_out)
            }
            Sensor::Ntc { .. } => Output::Resistance(self.ntc_ohm(x)),
            Sensor::Direct => Output::Voltage(x, 0.0),
        }
    }

    /// Thermistor resistance at `c` °C.
    pub fn ntc_ohm(&self, c: f64) -> f64 {
        let Sensor::Ntc { inv_t, ln_r, scale } = self else { return f64::NAN };
        let y = 1.0 / (c + 273.15);
        // inv_t falls along the table; find the segment (extrapolate with the end ones).
        let n = inv_t.len();
        let k = inv_t.iter().position(|&v| v < y).unwrap_or(n).clamp(1, n - 1);
        let f = (y - inv_t[k - 1]) / (inv_t[k] - inv_t[k - 1]);
        (ln_r[k - 1] + f * (ln_r[k] - ln_r[k - 1])).exp() * scale
    }
}

pub fn load(path: &std::path::Path) -> anyhow::Result<SensorSpec> {
    use anyhow::Context;
    let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
    toml::from_str(&text).with_context(|| format!("{}: invalid sensor file", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    fn file(name: &str) -> SensorSpec {
        load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/sensors").join(name)).unwrap()
    }

    fn typ(s: &SensorSpec) -> Sensor { s.resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap().sensor }

    #[test]
    fn gm_ntc_matches_its_table_and_is_smooth_between_points() {
        let spec = file("ntc_gm.toml");
        let SensorSpec::Ntc { table, .. } = &spec else { panic!() };
        let s = typ(&spec);
        for p in table {
            assert!((s.ntc_ohm(p[0]) / p[1] - 1.0).abs() < 1e-9, "{p:?}");
        }
        // -15 °C: 21450 Ω in the GM table (Helm manual), not one of the file's points.
        let r = s.ntc_ohm(-15.0);
        assert!((r / 21450.0 - 1.0).abs() < 0.02, "{r}");
        // monotonic
        let mut last = f64::INFINITY;
        for c in -40..=150 {
            let r = s.ntc_ohm(c as f64);
            assert!(r < last);
            last = r;
        }
    }

    #[test]
    fn linear_map_is_ratiometric_and_clamped() {
        let s = typ(&file("map_gm_1bar.toml"));
        let Output::Voltage(v, _) = s.output(105.0, 5.0) else { panic!() };
        assert!((v - 5.0).abs() < 1e-9);
        let Output::Voltage(lo, _) = s.output(57.5, 5.0) else { panic!() };
        let Output::Voltage(lo2, _) = s.output(57.5, 4.9) else { panic!() };
        assert!((lo2 / lo - 0.98).abs() < 1e-9);
        let Output::Voltage(c, _) = s.output(500.0, 5.0) else { panic!() };
        assert_eq!(c, 5.0);
    }

    #[test]
    fn every_library_file_parses() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/sensors");
        for e in std::fs::read_dir(dir).unwrap() {
            let p = e.unwrap().path();
            let name = p.file_name().unwrap().to_string_lossy().to_string();
            if !p.extension().is_some_and(|x| x == "toml") || name.starts_with("vr_") {
                continue;
            }
            if name.starts_with("knock_") {
                crate::knock::KnockSensorSpec::load(&p).unwrap();
            } else if name.starts_with("lsu") {
                let m = std::collections::HashMap::new();
                let mut g = ChaCha8Rng::seed_from_u64(3);
                let mut picker = crate::range::Picker::new(CornerMode::Random, &mut g, &m);
                crate::wideband::lsu::LsuSpec::load(&p).unwrap().resolve("lsu", &mut picker).unwrap();
            } else {
                load(&p).unwrap().resolve(CornerMode::Random, &mut ChaCha8Rng::seed_from_u64(3)).unwrap();
            }
        }
    }
}
