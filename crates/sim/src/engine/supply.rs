//! Vehicle supply: battery EMF behind an internal resistance, a regulated alternator with a current limit that cuts
//! in above an engine speed, the starter's draw, and a base load. Output: terminal voltage seen by ECU and actuators.
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

fn d_emf() -> Range { Range { min: 12.2, typ: 12.6, max: 12.8 } }
fn d_rint() -> Range { Range { min: 5.0, typ: 8.0, max: 15.0 } }
fn d_alt() -> Range { Range { min: 13.8, typ: 14.2, max: 14.6 } }
fn d_alt_a() -> Range { Range { min: 70.0, typ: 90.0, max: 120.0 } }
fn d_stall() -> Range { Range { min: 250.0, typ: 350.0, max: 450.0 } }
fn d_base() -> Range { Range { min: 15.0, typ: 25.0, max: 40.0 } }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SupplySpec {
    #[serde(default)]
    pub name: String,
    #[serde(default = "d_emf")]
    pub emf_v: Range,
    #[serde(default = "d_rint")]
    pub r_int_mohm: Range,
    #[serde(default = "d_alt")]
    pub alternator_v: Range,
    #[serde(default = "d_alt_a")]
    pub alternator_a: Range,
    #[serde(default)]
    pub alternator_on_rpm: Option<f64>,
    #[serde(default)]
    pub alternator_ramp_s: Option<f64>,
    #[serde(default = "d_stall")]
    pub starter_stall_a: Range,
    #[serde(default = "d_base")]
    pub base_load_a: Range,
}

impl Default for SupplySpec {
    fn default() -> Self { toml::from_str("").unwrap() }
}

#[derive(Clone, Debug)]
pub struct Supply {
    emf: f64,
    r: f64,
    alt_v: f64,
    alt_a: f64,
    on_rpm: f64,
    ramp_s: f64,
    /// Starter stall current at 12 V, and against the typical one.
    stall_a: f64,
    scale: f64,
    base_a: f64,
    level: f64,
    pub vbat: f64,
    pub i_alt: f64,
    pub i_starter: f64,
}

impl Supply {
    pub fn new(s: &SupplySpec, mode: CornerMode, rng: &mut ChaCha8Rng) -> Supply {
        let mut supply = Supply {
            emf: s.emf_v.pick(mode, rng),
            r: s.r_int_mohm.pick(mode, rng) * 1e-3,
            alt_v: s.alternator_v.pick(mode, rng),
            alt_a: s.alternator_a.pick(mode, rng),
            on_rpm: s.alternator_on_rpm.unwrap_or(1000.0),
            ramp_s: s.alternator_ramp_s.unwrap_or(1.0),
            stall_a: s.starter_stall_a.pick(mode, rng),
            scale: 1.0,
            base_a: s.base_load_a.pick(mode, rng),
            level: 0.0,
            vbat: 12.6,
            i_alt: 0.0,
            i_starter: 0.0,
        };
        supply.scale = supply.stall_a / s.starter_stall_a.typ;
        supply
    }

    /// Starter torque against the typical one at the same voltage: it goes with the current.
    pub fn starter_scale(&self) -> f64 { self.scale }

    /// `starter_frac`: starter current as a fraction of its stall current at the same voltage (0 when disengaged).
    pub fn update(&mut self, dt: f64, rpm: f64, starter_frac: f64, forced: Option<f64>) -> f64 {
        let target = if rpm >= self.on_rpm { 1.0 } else { 0.0 };
        let step = if self.ramp_s > 0.0 { dt / self.ramp_s } else { 1.0 };
        self.level = if target > self.level { (self.level + step).min(1.0) } else { (self.level - step).max(0.0) };
        // a motor's current goes with its voltage, so the two are solved together
        let draw = self.stall_a * starter_frac.clamp(0.0, 1.0) / 12.0;
        self.i_starter = draw * forced.unwrap_or(((self.emf - self.r * self.base_a) / (1.0 + self.r * draw)).max(0.0));
        let load = self.base_a + self.i_starter;
        let avail = self.level * self.alt_a;
        self.vbat = if let Some(v) = forced {
            self.i_alt = 0.0;
            v
        } else if avail >= load && self.alt_v > self.emf {
            self.i_alt = load;
            self.alt_v
        } else {
            self.i_alt = if self.alt_v > self.emf { avail } else { 0.0 };
            (self.emf - self.r * (load - self.i_alt)).max(0.0)
        };
        self.vbat
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    #[test]
    fn cranking_sags_and_alternator_regulates() {
        let mut s = Supply::new(&SupplySpec::default(), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1));
        let crank = s.update(1e-3, 200.0, 1.0, None);
        // the starter is 12 V / 350 A of resistance: the battery sags until its current and the starter's agree
        assert!((crank - (12.6 - 0.008 * 25.0) / (1.0 + 0.008 * 350.0 / 12.0)).abs() < 1e-9, "{crank}");
        assert!((s.i_starter - 350.0 * crank / 12.0).abs() < 1e-9 && s.starter_scale() == 1.0);
        for _ in 0..2000 {
            s.update(1e-3, 3000.0, 0.0, None);
        }
        assert_eq!(s.vbat, 14.2);
        assert_eq!(s.update(1e-3, 3000.0, 0.0, Some(9.0)), 9.0);
    }
}
