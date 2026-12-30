//! Engine data file (TOML). Every number should have an entry in [sources] ("section.key" = "where it came from",
//! or "estimate: why").
use super::{flame, geometry::Geometry, residual, load::Vehicle, trigger::PatternSpec};
use crate::model::PlantInfo;
use crate::range::{Picker, Range};
use anyhow::{bail, ensure, Context};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Meta { pub name: String, #[serde(default)] pub notes: String }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GeometrySpec {
    pub bore_mm: f64,
    pub stroke_mm: f64,
    pub rod_mm: f64,
    pub compression: f64,
    pub cylinders: usize,
    pub firing_order: Vec<u32>,
    /// The cylinders of a V engine's second bank.
    #[serde(default)]
    pub bank2: Vec<u32>,
    /// Compression TDC of each firing position (cycle degrees); default even spacing.
    #[serde(default)]
    pub firing_angles_deg: Option<Vec<f64>>,
    pub idle_rpm: f64,
    pub max_rpm: f64,
}

impl GeometrySpec {
    /// Bank of a firing position, 0 or 1.
    pub fn bank(&self, position: usize) -> u8 { self.firing_order.get(position).is_some_and(|c| self.bank2.contains(c)) as u8 }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Valves {
    pub ivo_btdc: f64,
    pub ivc_abdc: f64,
    pub evo_bbdc: f64,
    pub evc_atdc: f64,
    /// Valve head diameters and maximum lifts (mm), valves per cylinder: the residual gas model's overlap factor.
    pub intake_d_mm: f64,
    pub exhaust_d_mm: f64,
    pub intake_lift_mm: f64,
    pub exhaust_lift_mm: f64,
    pub intake_valves: u32,
    pub exhaust_valves: u32,
}

impl Valves {
    pub fn gear(&self) -> super::residual::ValveGear {
        super::residual::ValveGear { ivo_btdc: self.ivo_btdc, ivc_abdc: self.ivc_abdc, evo_bbdc: self.evo_bbdc, evc_atdc: self.evc_atdc,
            d_in: self.intake_d_mm * 1e-3, d_ex: self.exhaust_d_mm * 1e-3, lift_in: self.intake_lift_mm * 1e-3,
            lift_ex: self.exhaust_lift_mm * 1e-3, z_in: self.intake_valves as f64, z_ex: self.exhaust_valves as f64 }
    }
}

/// Engine file `[heat]`: wall heat transfer (Woschni), resolved as `engine.heat.*`.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct HeatSpec {
    /// Combustion chamber wall temperature, K (estimate).
    pub t_wall_k: Range,
    /// Multiplier on the Woschni coefficient (estimate; the usual calibration knob of the correlation).
    pub woschni_scale: Range,
}

impl Default for HeatSpec {
    fn default() -> Self {
        HeatSpec { t_wall_k: Range { min: 400.0, typ: 450.0, max: 500.0 }, woschni_scale: Range { min: 0.8, typ: 1.0, max: 1.2 } }
    }
}

/// `HeatSpec` resolved for one run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeatParams {
    pub t_wall_k: f64,
    pub woschni_scale: f64,
}

impl HeatSpec {
    pub fn resolve(&self, p: &mut Picker) -> HeatParams {
        HeatParams { t_wall_k: p.pick_pos("engine.heat.t_wall_k", &self.t_wall_k), woschni_scale: p.pick("engine.heat.woschni_scale", &self.woschni_scale).max(0.0) }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Air {
    pub manifold_l: f64,
    pub temperature_k: f64,
    pub throttle_bore_mm: f64,
    pub throttle_closed_deg: f64,
    pub throttle_cd: f64,
    pub leak_mm2: f64,
    /// [rpm, VE at 100 kPa]
    pub ve: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Combustion {
    pub ignition_delay_ms: f64,
    pub burn_deg_base: f64,
    pub burn_deg_per_krpm: f64,
    /// Fraction of the fuel's heating value released (Heywood §4.9: about 0.95–0.98 at λ ≥ 1); rich mixtures are
    /// limited further by their air (the heat release takes the fuel the air can burn).
    pub combustion_efficiency: f64,
    pub cov_load: f64,
    pub cov_idle: f64,
    pub wiebe_a: f64,
    pub wiebe_m: f64,
    pub gamma: f64,
    /// Calibration factor on the Douaud–Eyzat ignition delay (fitted to one published borderline point).
    #[serde(default = "one")]
    pub knock_tau_scale: f64,
    /// Speed dependence of that factor: `knock_tau_scale · (rpm / 3200)^(−knock_tau_rpm_exp)`. An empirical
    /// calibration (as 1-D engine codes calibrate their kinetics multiplier per speed): the plain time-based integral
    /// makes the knock limit rise far faster with speed than engines show. Fitted to two speeds.
    #[serde(default)]
    pub knock_tau_rpm_exp: f64,
    /// Burn angle ∝ (chamber volume at spark / at 20° BTDC)^this (Hires et al. scaling with chamber height).
    #[serde(default = "two_thirds")]
    pub burn_height_exp: f64,
}

fn two_thirds() -> f64 { 2.0 / 3.0 }

fn one() -> f64 { 1.0 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Friction { pub a_bar: f64, pub b_bar_per_mps: f64, pub c_bar_per_mps2: f64 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Inertia { pub kg_m2: f64 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Injectors { pub flow_ccmin: f64 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Starter { pub torque_nm: f64, pub no_load_rpm: f64, pub cutout_rpm: f64 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Trigger { pub crank: PatternSpec, pub cam: PatternSpec }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Published { pub power_kw: f64, pub power_rpm: f64, pub torque_nm: f64, pub torque_rpm: f64 }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct EngineData {
    pub meta: Meta,
    pub geometry: GeometrySpec,
    pub valves: Valves,
    pub air: Air,
    pub combustion: Combustion,
    pub friction: Friction,
    pub inertia: Inertia,
    pub injectors: Injectors,
    pub starter: Starter,
    #[serde(default)]
    pub vehicle: Option<Vehicle>,
    pub trigger: Trigger,
    pub published: Published,
    #[serde(default)]
    pub knock: super::knock::KnockSpec,
    #[serde(default)]
    pub heat: HeatSpec,
    #[serde(default)]
    pub film: super::film::FilmSpec,
    #[serde(default)]
    pub soak: super::soak::SoakSpec,
    #[serde(default)]
    pub sources: BTreeMap<String, String>,
}

impl EngineData {
    pub fn parse(text: &str, origin: &str) -> anyhow::Result<EngineData> {
        let d: EngineData = toml::from_str(text).with_context(|| format!("{origin}: invalid engine file"))?;
        let g = &d.geometry;
        ensure!(g.firing_order.len() == g.cylinders, "{origin}: firing_order needs {} entries", g.cylinders);
        ensure!(g.cylinders >= 1 && g.cylinders <= 8, "{origin}: 1..8 cylinders (8 injector/ignition outputs)");
        if let Some(a) = &g.firing_angles_deg {
            ensure!(a.len() == g.cylinders, "{origin}: firing_angles_deg needs {} entries", g.cylinders);
        }
        ensure!(d.air.ve.len() >= 2 && d.air.ve.windows(2).all(|w| w[0][0] < w[1][0]), "{origin}: air.ve rpm must increase");
        d.film.check().with_context(|| origin.to_string())?;
        d.trigger.crank.edges().with_context(|| format!("{origin}: trigger.crank"))?;
        d.trigger.cam.edges().with_context(|| format!("{origin}: trigger.cam"))?;
        Ok(d)
    }

    pub fn load(path: &Path) -> anyhow::Result<EngineData> {
        let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
        Self::parse(&text, &path.display().to_string())
    }

    pub fn geometry(&self) -> Geometry {
        let g = &self.geometry;
        Geometry::new(g.bore_mm, g.stroke_mm, g.rod_mm, g.compression, g.cylinders)
    }

    /// What one cylinder traps in steady running at this speed and manifold pressure (Pa), at lambda 1.
    pub fn steady_charge(&self, model: &residual::ResidualModel, rpm: f64, p: f64) -> flame::Charge {
        let t = self.air.temperature_k;
        let air = self.ve(rpm, p) * p / (super::air::R_AIR * t) * self.geometry().vd;
        let (residual, ..) = model.fraction(&residual::GasExchange { p_int: p, p_exh: super::P_EXH, t_int: t, rpm, m_air: air,
            m_fuel_burned: air / super::AFR_ST, q_fuel: super::LHV * self.combustion.combustion_efficiency });
        flame::Charge { p, residual }
    }

    pub fn tdc_deg(&self) -> Vec<f64> {
        let n = self.geometry.cylinders;
        self.geometry.firing_angles_deg.clone().unwrap_or_else(|| (0..n).map(|k| k as f64 * 720.0 / n as f64).collect())
    }

    pub fn ivc_local(&self) -> f64 { -180.0 + self.valves.ivc_abdc }
    pub fn evo_local(&self) -> f64 { 180.0 - self.valves.evo_bbdc }
    pub fn evc_local(&self) -> f64 { -360.0 + self.valves.evc_atdc }

    /// VE at `rpm` and manifold pressure (linear in rpm). Towards vacuum it falls as in the ideal cycle
    /// (Heywood eq. 6.2), where the clearance gas expands from exhaust to manifold pressure before fresh charge enters.
    pub fn ve(&self, rpm: f64, p_man: f64) -> f64 {
        let t = &self.air.ve;
        let v = if rpm <= t[0][0] {
            t[0][1]
        } else if rpm >= t[t.len() - 1][0] {
            t[t.len() - 1][1]
        } else {
            let i = t.partition_point(|p| p[0] <= rpm);
            let (a, b) = (t[i - 1], t[i]);
            a[1] + (rpm - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
        };
        let (rc, g) = (self.geometry.compression, self.combustion.gamma);
        let pe_pi = (super::cylinder::P_ATM / p_man.max(1.0)).max(1.0);
        v * ((rc - (pe_pi + g - 1.0) / g) / (rc - 1.0)).max(0.1)
    }

    pub fn fmep(&self) -> (f64, f64, f64) { (self.friction.a_bar, self.friction.b_bar_per_mps, self.friction.c_bar_per_mps2) }

    /// For the fixed-schedule stub firmware: needs a missing-tooth crank and a single cam tooth.
    pub fn plant_info(&self) -> anyhow::Result<PlantInfo> {
        let (PatternSpec::MissingTooth { teeth, missing, first_tooth_deg }, PatternSpec::Single { angle_deg, .. }) =
            (&self.trigger.crank, &self.trigger.cam)
        else {
            bail!("the stub firmware decodes missing-tooth wheels with a single cam tooth only");
        };
        let a0 = first_tooth_deg.rem_euclid(360.0);
        let rev0 = [a0, a0 + 360.0].into_iter().find(|x| { let d = (x - angle_deg).rem_euclid(720.0); d > 0.0 && d <= 360.0 }).unwrap();
        Ok(PlantInfo { cylinders: self.geometry.cylinders, tdc_deg: self.tdc_deg(), firing_order: self.geometry.firing_order.clone(), teeth: *teeth, missing: *missing,
            rev0_tooth_deg: rev0, cam_deg: *angle_deg, max_rpm: self.geometry.max_rpm, tune: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engines() -> Vec<EngineData> {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("engines");
        ["ford_bob.toml", "gm_ls1.toml", "mazda_bp4w.toml"].iter().map(|f| EngineData::load(&dir.join(f)).unwrap()).collect()
    }

    #[test]
    fn engine_files_load_and_cite_sources() {
        for d in engines() {
            assert!(!d.sources.is_empty(), "{}", d.meta.name);
            assert_eq!(d.tdc_deg().len(), d.geometry.cylinders);
        }
    }

    #[test]
    fn bob_plant_info_for_the_stub() {
        let bob = &engines()[0];
        let p = bob.plant_info().unwrap();
        assert_eq!((p.cylinders, p.teeth, p.missing), (6, 36, 1));
        assert_eq!(p.rev0_tooth_deg, 630.0);
        assert_eq!(p.tdc_deg, vec![0.0, 120.0, 240.0, 360.0, 480.0, 600.0]);
        assert!(engines()[2].plant_info().is_err()); // Mazda NB pattern needs a real decoder
        assert!((bob.ve(4250.0, 101_325.0) - 1.023).abs() < 1e-9);
    }
}
