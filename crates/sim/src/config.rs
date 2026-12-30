//! Run and sweep configuration (TOML). Paths are relative to the config file.
use crate::{boardfile::CornerMode, checks::CheckLimits, fault::FaultKind, time::parse_time, time::Time};
use anyhow::{anyhow, Context};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

pub fn dur(s: &str, key: &str) -> anyhow::Result<Time> { parse_time(s).map_err(|e| anyhow!("{key}: {e}")) }

fn typ() -> CornerMode { CornerMode::Typ }
fn yes() -> bool { true }
fn crank() -> String { "TRIG_CRANK".into() }
fn cam() -> String { "TRIG_CAM1".into() }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RunConfig {
    pub duration: String,
    pub seed: u64,
    pub board: PathBuf,
    #[serde(default = "typ")]
    pub corner: CornerMode,
    #[serde(default = "yes")]
    pub record_events: bool,
    /// Write analog.csv (per channel: physical value, pin volts, last count read), at the engine log period.
    #[serde(default)]
    pub record_analog: bool,
    /// Write knock.csv with the first N knock captures (raw counts and the vibration events in each window).
    #[serde(default)]
    pub record_knock: usize,
    /// Write wideband.csv (exhaust and sensor state, at the engine log period) when a wideband is fitted.
    #[serde(default)]
    pub record_wideband: bool,
    #[serde(default)]
    pub wheel: Option<WheelSpec>,
    #[serde(default)]
    pub engine: Option<EngineRun>,
    #[serde(default)]
    pub hal: HalSpec,
    #[serde(default)]
    pub checks: CheckSpec,
    #[serde(default)]
    pub stub: StubOverrides,
    #[serde(default)]
    pub fault: Vec<FaultSpec>,
    #[serde(default)]
    pub profile: Vec<crate::engine::profile::Segment>,
    #[serde(default)]
    pub sweep: Option<SweepSpec>,
    #[serde(default)]
    pub sensors: SensorsSpec,
    #[serde(default)]
    pub sensor_fault: Vec<SensorFaultSpec>,
    /// Push named component values past their range (see `range::Picker`).
    #[serde(default)]
    pub margin: Vec<MarginSpec>,
}

/// `[[margin]]`: component `param` resolves at `k` times its spread (0 = typ, 1 = max, -1 = min, beyond = extrapolated).
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MarginSpec {
    pub param: String,
    pub k: f64,
}

impl RunConfig {
    /// The margin list as the name -> k map `range::Picker` takes; a repeated name or a non-finite k is an error.
    pub fn margin_map(&self) -> anyhow::Result<std::collections::HashMap<String, f64>> {
        let mut m = std::collections::HashMap::new();
        for s in &self.margin {
            if !s.k.is_finite() {
                return Err(anyhow!("margin {}: k must be finite, not {}", s.param, s.k));
            }
            if m.insert(s.param.clone(), s.k).is_some() {
                return Err(anyhow!("margin {}: given twice", s.param));
            }
        }
        Ok(m)
    }
}

/// A sensor on an analog net (component file relative to the config).
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SensorAt {
    pub net: String,
    pub part: PathBuf,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MapSource {
    /// Plenum, or the mean of the runners (a vacuum log) on individual throttles.
    #[default]
    Manifold,
    /// Runner of firing position 1 (individual throttles).
    Runner1,
}

/// Sensors fitted to the board's analog inputs. `VBATT_SNS` and `SENS5V_SNS` are always measured when the board
/// gives them a front end.
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SensorsSpec {
    #[serde(default)]
    pub map: Option<SensorAt>,
    #[serde(default)]
    pub map_source: MapSource,
    #[serde(default)]
    pub clt: Option<SensorAt>,
    #[serde(default)]
    pub iat: Option<SensorAt>,
    #[serde(default)]
    pub tps1: Option<SensorAt>,
    #[serde(default)]
    pub tps2: Option<SensorAt>,
    #[serde(default)]
    pub pps1: Option<SensorAt>,
    #[serde(default)]
    pub pps2: Option<SensorAt>,
    /// VR crank sensor (else clean Hall-like crank edges).
    #[serde(default)]
    pub crank: Option<CrankSensor>,
    #[serde(default)]
    pub knock1: Option<KnockAt>,
    #[serde(default)]
    pub knock2: Option<KnockAt>,
    /// Wideband lambda sensor behind the board's L9780 (`[wideband]` in the board file).
    #[serde(default)]
    pub wideband: Option<WidebandAt>,
}

fn pipe_l() -> f64 { 1.2 }

/// A wideband sensor in the exhaust: its component file, the cylinders whose exhaust reaches it (empty: all) and the
/// pipe volume from those cylinders to the tip.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WidebandAt {
    pub part: PathBuf,
    #[serde(default)]
    pub cylinders: Vec<u8>,
    #[serde(default = "pipe_l")]
    pub pipe_volume_l: f64,
}

impl WidebandAt {
    /// Each feeding cylinder listed once, and a positive pipe volume.
    pub fn check(&self) -> anyhow::Result<()> {
        for (i, c) in self.cylinders.iter().enumerate() {
            if self.cylinders[..i].contains(c) {
                return Err(anyhow!("[sensors] wideband.cylinders: cylinder {c} listed twice"));
            }
        }
        if self.pipe_volume_l.is_nan() || self.pipe_volume_l <= 0.0 {
            return Err(anyhow!("[sensors] wideband.pipe_volume_l must be positive"));
        }
        Ok(())
    }
}

/// A knock sensor on a knock net, next to the listed cylinders (numbers as in the firing order).
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct KnockAt {
    pub net: String,
    pub part: PathBuf,
    pub cylinders: Vec<u8>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CrankSensor {
    pub part: PathBuf,
    /// Sensor wired with reversed polarity (a wiring fault).
    #[serde(default)]
    pub reversed: bool,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SensorFaultSpec {
    #[serde(default)]
    pub net: String,
    pub kind: crate::analog::SensorFaultKind,
    #[serde(default)]
    pub value: f64,
    pub at: String,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct WheelSpec {
    pub rpm: f64,
    pub teeth: u32,
    pub missing: u32,
    pub cam_angle_deg: f64,
    #[serde(default = "crank")]
    pub crank: String,
    #[serde(default = "cam")]
    pub cam: String,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct HalSpec {
    pub tick_hz: u32,
    /// None = the board description's scheduler compare slots.
    pub compare_slots: Option<usize>,
    pub latency_fixed: String,
    pub latency_jitter: String,
    pub tick_period: String,
}

impl Default for HalSpec {
    fn default() -> Self {
        HalSpec { tick_hz: 100_000_000, compare_slots: None, latency_fixed: "200ns".into(),
            latency_jitter: "100ns".into(), tick_period: "1ms".into() }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct CheckSpec {
    pub dwell_min: String,
    pub dwell_max: String,
    pub inj_min_pulse: String,
    pub inj_max_duty: f64,
    pub spark_tol_deg: f64,
    /// Largest error of a reported crank position.
    pub position_tol_deg: f64,
    pub fault_deadline: String,
    pub sensor_fault_deadline: String,
    /// Relative tolerance between planned and delivered fuel.
    pub fuel_tol: f64,
    /// Knock checks: a cycle at or above `knock_detect_bar` MAPO must be reported; below `knock_quiet_bar` it must not
    /// be (at most `knock_false_rate` of such cycles).
    pub knock_detect_bar: f64,
    pub knock_quiet_bar: f64,
    pub knock_false_rate: f64,
    /// Wideband heater (Bosch TPI §1.6): effective voltage before the dew point; heat-up start and ramp; short-time
    /// maximum; continuous maximum and the time above it that still counts as short-time.
    pub wb_shock_v: f64,
    pub wb_start_v: f64,
    pub wb_ramp_v_per_s: f64,
    pub wb_max_v: f64,
    pub wb_cont_v: f64,
    pub wb_cont_time: String,
    /// Exhaust gas at the wideband (TPI §2): operating maximum (at most `wb_gas_time` above it) and short-time maximum.
    pub wb_gas_c: f64,
    pub wb_gas_max_c: f64,
    pub wb_gas_time: String,
}

impl Default for CheckSpec {
    fn default() -> Self {
        let wb = crate::checks::WbLimits::default();
        CheckSpec { dwell_min: "1ms".into(), dwell_max: "8ms".into(), inj_min_pulse: "500us".into(),
            inj_max_duty: 0.9, spark_tol_deg: 0.5, position_tol_deg: 2.0, fault_deadline: "50ms".into(), fuel_tol: 0.03,
            sensor_fault_deadline: "100ms".into(), knock_detect_bar: 1.0, knock_quiet_bar: 0.2, knock_false_rate: 0.01,
            wb_shock_v: wb.shock_v, wb_start_v: wb.start_v, wb_ramp_v_per_s: wb.ramp_v_per_s, wb_max_v: wb.max_v,
            wb_cont_v: wb.cont_v, wb_cont_time: "30s".into(), wb_gas_c: wb.gas_c, wb_gas_max_c: wb.gas_max_c,
            wb_gas_time: "30s".into() }
    }
}

impl CheckSpec {
    pub fn limits(&self) -> anyhow::Result<CheckLimits> {
        Ok(CheckLimits {
            dwell_min: dur(&self.dwell_min, "checks.dwell_min")?,
            dwell_max: dur(&self.dwell_max, "checks.dwell_max")?,
            inj_min_pulse: dur(&self.inj_min_pulse, "checks.inj_min_pulse")?,
            inj_max_duty: self.inj_max_duty,
            spark_tol_deg: self.spark_tol_deg, position_tol_deg: self.position_tol_deg,
            fault_deadline: dur(&self.fault_deadline, "checks.fault_deadline")?,
            fuel_tol: self.fuel_tol,
            sensor_fault_deadline: dur(&self.sensor_fault_deadline, "checks.sensor_fault_deadline")?,
            knock_detect_bar: self.knock_detect_bar,
            knock_quiet_bar: self.knock_quiet_bar,
            knock_false_rate: self.knock_false_rate,
            wb: crate::checks::WbLimits {
                shock_v: self.wb_shock_v,
                start_v: self.wb_start_v,
                ramp_v_per_s: self.wb_ramp_v_per_s,
                max_v: self.wb_max_v,
                cont_v: self.wb_cont_v,
                cont_time: dur(&self.wb_cont_time, "checks.wb_cont_time")?,
                gas_c: self.wb_gas_c,
                gas_max_c: self.wb_gas_max_c,
                gas_time: dur(&self.wb_gas_time, "checks.wb_gas_time")?,
            },
        })
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FaultSpec {
    pub net: String,
    pub kind: FaultKind,
    pub at: String,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SweepSpec {
    #[serde(default)]
    pub rpm: Vec<f64>,
    #[serde(default)]
    pub corner: Vec<CornerMode>,
    #[serde(default)]
    pub seed: Vec<u64>,
}

fn one() -> f64 { 1.0 }
fn lam() -> f64 { 0.88 }
fn adv() -> f64 { 20.0 }
fn od() -> String { "1ms".into() }
fn runner_l() -> f64 { 0.35 }
fn tprof() -> ThrottleMode { ThrottleMode::Profile }
fn dbw_ideal() -> crate::engine::DbwControl { crate::engine::DbwControl::Ideal }
fn plenum() -> crate::engine::Intake { crate::engine::Intake::Plenum }

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ThrottleMode {
    /// The profile sets the throttle angle directly.
    Profile,
    /// A throttle plant (`dbw` file) driven by `dbw_control`; the profile angle is its target.
    Dbw,
}
fn rail() -> f64 { 3.0 }
fn spark() -> f64 { 10.0 }
fn rl() -> crate::engine::FuelSystem { crate::engine::FuelSystem::Returnless }
fn on() -> bool { true }
fn ron() -> f64 { 95.0 }
fn lp() -> String { "1ms".into() }
fn fw() -> crate::engine::EcuMode { crate::engine::EcuMode::Firmware }

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct EngineRun {
    pub file: PathBuf,
    #[serde(default = "one")]
    pub step_deg: f64,
    #[serde(default = "fw")]
    pub ecu: crate::engine::EcuMode,
    #[serde(default = "lam")]
    pub ideal_lambda: f64,
    #[serde(default = "adv")]
    pub ideal_advance_deg: f64,
    /// Component files (relative to the config); unset = built-in defaults.
    #[serde(default)]
    pub injector: Option<PathBuf>,
    #[serde(default)]
    pub coil: Option<PathBuf>,
    #[serde(default)]
    pub supply: Option<PathBuf>,
    #[serde(default = "rl")]
    pub fuel_system: crate::engine::FuelSystem,
    #[serde(default = "rail")]
    pub rail_bar: f64,
    #[serde(default = "spark")]
    pub min_spark_mj: f64,
    #[serde(default = "od")]
    pub overdwell: String,
    #[serde(default = "tprof")]
    pub throttle: ThrottleMode,
    #[serde(default)]
    pub dbw: Option<PathBuf>,
    #[serde(default = "dbw_ideal")]
    pub dbw_control: crate::engine::DbwControl,
    #[serde(default)]
    pub dbw_offset_deg: Option<f64>,
    #[serde(default = "plenum")]
    pub intake: crate::engine::Intake,
    #[serde(default = "runner_l")]
    pub itb_runner_l: f64,
    /// Fuel sticks to the port walls and evaporates (the engine file's `[film]`). false: all of it is in the next charge.
    #[serde(default = "on")]
    pub fuel_film: bool,
    /// The engine starts hot, having stood with the key off (`soak = { minutes = 30.0 }`): coolant and air before that as in the profile.
    /// The board has a sensor for the air pressure.
    #[serde(default = "yes")]
    pub barometer: bool,
    #[serde(default)]
    pub soak: Option<crate::engine::soak::Stood>,
    #[serde(default = "lp")]
    pub log_period: String,
    /// Fuel research octane number (knock onset).
    #[serde(default = "ron")]
    pub fuel_ron: f64,
    #[serde(default)]
    pub pressure_cycles: Vec<u64>,
    #[serde(default)]
    pub crank: Option<crate::engine::trigger::PatternSpec>,
    #[serde(default)]
    pub cam: Option<crate::engine::trigger::PatternSpec>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StubOverrides {
    pub advance_deg: Option<f64>,
    pub inj_us: Option<f64>,
    pub dwell_us: Option<f64>,
    /// Command-to-coil delay the firmware compensates.
    pub ign_delay_us: Option<f64>,
    /// Shift the stub's idea of the wheel and cam against the engine (a wrong trigger offset).
    pub rev0_offset_deg: Option<f64>,
    /// Decode the falling crank edge (a VR conditioner's zero crossing).
    pub crank_falling: Option<bool>,
    /// Constant crank sensor delay to take off every edge.
    pub crank_delay_us: Option<f64>,
    pub planned_fuel_mg: Option<f32>,
    /// Run the firmware core's sensors and fuel, spark and dwell tables on a base tune (`tune`) instead of the fixed
    /// `advance_deg`, `inj_us` and `dwell_us`.
    pub tables: Option<bool>,
    /// The stub's wideband driver (`stub_wb`), e.g. `wideband = { mode = "bosch", dew_s = 45.0 }`.
    pub wideband: Option<crate::stub_wb::WbDriver>,
}

impl StubOverrides {
    pub fn apply(&self, c: &mut crate::stub_fw::StubConfig) {
        if let Some(v) = self.advance_deg { c.advance_deg = v; }
        if let Some(v) = self.inj_us { c.inj_us = v; }
        if let Some(v) = self.dwell_us { c.dwell_us = v; }
        if let Some(v) = self.ign_delay_us { c.ign_delay_us = v; }
        if let Some(v) = self.rev0_offset_deg { c.rev0_tooth_deg += v; c.cam_deg += v; }
        if let Some(v) = self.crank_falling { c.crank_falling = v; }
        if let Some(v) = self.crank_delay_us { c.crank_delay_us = v; }
        if let Some(v) = self.planned_fuel_mg { c.planned_fuel_mg = Some(v); }
        if let Some(w) = &self.wideband { c.wideband = Some(w.clone()); }
    }
}

impl From<&WheelSpec> for crate::wheel::WheelConfig {
    fn from(w: &WheelSpec) -> Self {
        crate::wheel::WheelConfig { rpm: w.rpm, teeth: w.teeth, missing: w.missing, cam_angle_deg: w.cam_angle_deg,
            crank_net: w.crank.clone(), cam_net: w.cam.clone() }
    }
}

impl RunConfig {
    pub fn parse(text: &str, origin: &str) -> anyhow::Result<RunConfig> {
        toml::from_str(text).with_context(|| format!("{origin}: invalid run config"))
    }

    pub fn load(path: &Path) -> anyhow::Result<RunConfig> {
        let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
        Self::parse(&text, &path.display().to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimal_config_gets_defaults_and_round_trips() {
        let c = RunConfig::parse(
            "duration = \"1s\"\nseed = 1\nboard = \"b.toml\"\n[wheel]\nrpm = 3000.0\nteeth = 36\nmissing = 1\ncam_angle_deg = 650.0\n",
            "t",
        )
        .unwrap();
        assert_eq!(c.corner, CornerMode::Typ);
        assert_eq!(c.hal.tick_hz, 100_000_000);
        assert_eq!(c.checks.limits().unwrap().dwell_max, Time::ms(8));
        let again = RunConfig::parse(&toml::to_string(&c).unwrap(), "rt").unwrap();
        assert_eq!(again.wheel.unwrap().crank, "TRIG_CRANK");
    }

    #[test]
    fn wideband_sensor_parses_with_defaults() {
        let base = "duration = \"1s\"\nseed = 1\nboard = \"b\"\n";
        let c = RunConfig::parse(&format!("{base}[sensors]\nwideband = {{ part = \"lsu49.toml\" }}\n"), "t").unwrap();
        let w = c.sensors.wideband.as_ref().unwrap();
        assert!(w.cylinders.is_empty());
        assert_eq!(w.pipe_volume_l, 1.2);
        assert!(!c.record_wideband);
        let c = RunConfig::parse(&format!("record_wideband = true\n{base}[sensors]\nwideband = {{ part = \"x\", cylinders = [1, 3], pipe_volume_l = 0.8 }}\n\
            [[sensor_fault]]\nnet = \"WB_LAMBDA\"\nkind = \"heater_open\"\nat = \"1s\"\n"), "t").unwrap();
        assert!(c.record_wideband);
        assert_eq!(c.sensors.wideband.unwrap().cylinders, vec![1, 3]);
        assert!(c.sensor_fault[0].kind.is_wideband());
        let w = |cyl: &str, v: f64| WidebandAt { part: "x".into(), cylinders: serde_json::from_str(cyl).unwrap(), pipe_volume_l: v };
        assert!(w("[1, 3]", 1.2).check().is_ok());
        assert!(w("[1, 3, 1]", 1.2).check().unwrap_err().to_string().contains("twice"));
        assert!(w("[]", 0.0).check().is_err());
    }

    #[test]
    fn unknown_keys_are_rejected() {
        let e = RunConfig::parse("duration = \"1s\"\nseed = 1\nboard = \"b\"\nspeed = 3\n", "t").unwrap_err();
        assert!(format!("{e:#}").contains("speed"), "{e:#}");
    }

    #[test]
    fn margins_parse_round_trip_and_reject_duplicates() {
        let base = "duration = \"1s\"\nseed = 1\nboard = \"b\"\n";
        let c = RunConfig::parse(&format!("{base}[[margin]]\nparam = \"r_load\"\nk = 2.0\n"), "t").unwrap();
        assert_eq!(c.margin_map().unwrap()["r_load"], 2.0);
        let again = RunConfig::parse(&toml::to_string(&c).unwrap(), "rt").unwrap();
        assert_eq!(again.margin.len(), 1);
        assert!(RunConfig::parse(base, "t").unwrap().margin.is_empty());
        let d = RunConfig::parse(&format!("{base}[[margin]]\nparam = \"a\"\nk = 1\n[[margin]]\nparam = \"a\"\nk = 2\n"), "t").unwrap();
        assert!(d.margin_map().is_err());
        let n = RunConfig::parse(&format!("{base}[[margin]]\nparam = \"a\"\nk = nan\n"), "t").unwrap();
        assert!(n.margin_map().unwrap_err().to_string().contains("finite"));
        let i = RunConfig::parse(&format!("{base}[[margin]]\nparam = \"a\"\nk = inf\n"), "t").unwrap();
        assert!(i.margin_map().is_err());
    }
}
