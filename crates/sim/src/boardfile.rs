//! Board data: the behavioural parameters of a board's input and output paths, as a TOML file anyone can fill
//! from their own SPICE runs or measurements. Every number is a corner triple; a run resolves one value per
//! parameter (min, typ, max, or seeded random inside the range).
use crate::time::{parse_time, Time};
use anyhow::{anyhow, ensure, Context};
use lughesen_board::{self as lb, Level};
use rand_chacha::rand_core::RngCore;
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum CornerMode {
    Min,
    Typ,
    Max,
    Random,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Corner {
    pub min: String,
    pub typ: String,
    pub max: String,
    #[serde(default)]
    pub source: Option<String>,
}

impl Corner {
    pub fn times(&self) -> Result<(Time, Time, Time), String> {
        let (a, b, c) = (parse_time(&self.min)?, parse_time(&self.typ)?, parse_time(&self.max)?);
        if !(a <= b && b <= c) {
            return Err(format!("min <= typ <= max violated ({} {} {})", self.min, self.typ, self.max));
        }
        Ok((a, b, c))
    }

    pub fn pick(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> Result<Time, String> {
        let (a, b, c) = self.times()?;
        Ok(match mode {
            CornerMode::Min => a,
            CornerMode::Typ => b,
            CornerMode::Max => c,
            CornerMode::Random => {
                let span = (c.0 - a.0) as u64;
                if span == 0 { a } else { Time(a.0 + (rng.next_u64() % (span + 1)) as i64) }
            }
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OutputKind {
    Injector,
    Ignition,
    AuxLowSide,
    HighSide,
    Logic,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LevelSpec {
    Low,
    High,
}

impl From<LevelSpec> for Level {
    fn from(l: LevelSpec) -> Level {
        match l {
            LevelSpec::Low => Level::Low,
            LevelSpec::High => Level::High,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum TriggerKind {
    Vr,
    Hall,
    Digital,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Meta {
    pub name: String,
    pub revision: String,
    pub schema: u32,
}

/// Which edges on the kick pin a window watchdog counts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum KickEdge {
    #[default]
    Any,
    Falling,
    Rising,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GateSpec {
    pub output_enable: String,
    pub watchdog_kick: String,
    #[serde(default)]
    pub watchdog_edge: KickEdge,
    pub watchdog_min: Corner,
    pub watchdog_max: Corner,
    pub enable_delay: Corner,
    pub disable_delay: Corner,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutputSpec {
    pub nets: Vec<String>,
    pub kind: OutputKind,
    pub gated: bool,
    pub reset_level: LevelSpec,
    pub delay_on: Corner,
    pub delay_off: Corner,
    /// Driver current rating (A), if the board data gives one.
    #[serde(default)]
    pub current_limit_a: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputSpec {
    #[serde(default)]
    pub trigger: Vec<InputPathSpec>,
    #[serde(default)]
    pub analog: Vec<AnalogSpec>,
    #[serde(default)]
    pub knock: Vec<KnockFeSpec>,
}

/// Knock front end: piezo sensor → AC coupling into a mid-supply bias (high-pass) → inverting op-amp stage (gain
/// r_f / r_in, low-pass r_f · c_f) → RC into the ADC pin.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KnockFeSpec {
    pub nets: Vec<String>,
    pub c_couple_nf: crate::range::Range,
    pub r_bias_ohm: crate::range::Range,
    pub r_in_ohm: crate::range::Range,
    pub r_f_ohm: crate::range::Range,
    pub c_f_nf: crate::range::Range,
    pub gbw_hz: crate::range::Range,
    pub slew_v_per_us: crate::range::Range,
    /// Output swing limit: how close to each rail the op-amp output gets, V.
    pub swing_v: crate::range::Range,
    pub r_out_ohm: crate::range::Range,
    pub c_out_nf: crate::range::Range,
    pub noise_mv_rms: crate::range::Range,
    pub offset_mv: crate::range::Range,
    #[serde(default)]
    pub source: Option<String>,
}

/// A resolved knock front end (SI units).
#[derive(Clone, Debug)]
pub struct KnockFe {
    pub net: String,
    /// Index in `lughesen_board::analog::ALL`.
    pub id: usize,
    pub c_couple: f64,
    pub r_bias: f64,
    pub r_in: f64,
    pub r_f: f64,
    pub c_f: f64,
    pub gbw_hz: f64,
    pub slew_v_per_s: f64,
    pub swing_v: f64,
    pub r_out: f64,
    pub c_out: f64,
    pub noise_v: f64,
    pub offset_v: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
pub enum PullTo {
    #[default]
    #[serde(rename = "5v")]
    V5,
    #[serde(rename = "3v3")]
    V3v3,
}

/// Analog front end: sensor → (pull-up) → series resistor → pin, with an optional shunt and a filter capacitor at the
/// pin.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AnalogSpec {
    pub nets: Vec<String>,
    #[serde(default)]
    pub pull_up_ohm: Option<crate::range::Range>,
    #[serde(default)]
    pub pull_up_to: PullTo,
    pub r_series_ohm: crate::range::Range,
    #[serde(default)]
    pub r_shunt_ohm: Option<crate::range::Range>,
    pub c_filter_nf: crate::range::Range,
    pub noise_mv_rms: crate::range::Range,
    pub offset_mv: crate::range::Range,
    pub scan_period_us: f64,
    #[serde(default)]
    pub source: Option<String>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AdcSpec {
    pub vref: crate::range::Range,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorSupplySpec {
    pub nominal: crate::range::Range,
}

#[derive(Clone, Debug)]
pub struct AnalogParams {
    pub net: String,
    /// Index in `lughesen_board::analog::ALL`.
    pub id: usize,
    pub pull_up_ohm: Option<f64>,
    pub pull_up_to_5v: bool,
    pub r_series_ohm: f64,
    pub r_shunt_ohm: Option<f64>,
    pub c_filter_f: f64,
    pub noise_v: f64,
    pub offset_v: f64,
    pub scan_period: Time,
    pub scan_phase: Time,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputPathSpec {
    pub nets: Vec<String>,
    pub kind: TriggerKind,
    pub delay: Corner,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReadbackSpec {
    pub order: Vec<String>,
    pub duration: Corner,
    pub settle: Corner,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HBridgeSpec {
    pub in_a: String,
    pub in_b: String,
    pub pwm: String,
    pub r_on_mohm: crate::range::Range,
    #[serde(default)]
    pub current_limit_a: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct HBridgeParams {
    pub in_a: String,
    pub in_b: String,
    pub pwm: String,
    pub r_on_ohm: f64,
    pub current_limit_a: Option<f64>,
}

/// The wideband controller (L9780) and its application network (spec §6). Kept unresolved in `Board`: a run with a
/// wideband sensor resolves it through a `Picker` (names `board.wideband.<key>`), so the table alone draws nothing.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WidebandSpec {
    /// Chip-select net of the L9780.
    pub cs: String,
    /// Heater FET drive net (the L9780 PW input).
    pub heater: String,
    /// Analog input that reads FVOUT.
    pub fvout: String,
    pub rout_ohm: crate::range::Range,
    pub rtg_ohm: crate::range::Range,
    pub vcca: crate::range::Range,
    /// REF2 as a fraction of VCCA.
    pub ref2_ratio: crate::range::Range,
    pub cfv_uf: crate::range::Range,
    pub rfv_ohm: crate::range::Range,
    /// Impedance test load: RCT1 pulse divides the reference cell's source, V_closed = V_open · R / (R + Ri).
    pub ri_test_ohm: crate::range::Range,
    /// RCT2 divider ratio R_RCT22 / (R_RCT21 + R_RCT22).
    pub rct2_div: crate::range::Range,
    pub fosc_mhz: crate::range::Range,
    pub rds_on_mohm: crate::range::Range,
    pub rhd_ohm: crate::range::Range,
    /// Pump loop time constant, set by the compensation network.
    pub loop_tau_ms: crate::range::Range,
    /// Silicon version reported in the status VER bits (table 7: 1, 2 or 3).
    pub ver: u8,
    /// Frequency of the PWM the firmware puts on the heater pin (PW), Hz: the duty is turned into edges at this rate.
    pub heater_pwm_hz: crate::range::Range,
    /// FVOUT output filter to the ADC: series resistor and capacitor to ground.
    pub rfvout_ohm: crate::range::Range,
    /// Resistor from the ADC pin to ground, for a board that divides the 0-5 V FVOUT down to its ADC range.
    #[serde(default)]
    pub rfvout_shunt_ohm: Option<crate::range::Range>,
    pub cfvout_nf: crate::range::Range,
    /// ADC noise and offset on the FVOUT channel, and its scan period.
    pub fvout_noise_mv_rms: crate::range::Range,
    pub fvout_offset_mv: crate::range::Range,
    pub fvout_scan_period_us: f64,
    #[serde(default)]
    pub source: Option<String>,
}

/// A resolved wideband board network (SI units).
#[derive(Clone, Debug)]
pub struct WidebandBoard {
    pub cs: String,
    pub heater: String,
    pub fvout: String,
    pub rout_ohm: f64,
    pub rtg_ohm: f64,
    pub vcca: f64,
    pub ref2: f64,
    pub cfv_f: f64,
    pub rfv_ohm: f64,
    pub ri_test_ohm: f64,
    pub rct2_div: f64,
    pub fosc_hz: f64,
    pub rds_on_ohm: f64,
    pub rhd_ohm: f64,
    pub loop_tau_s: f64,
    pub ver: u8,
    pub heater_pwm_hz: f64,
    /// The ADC front end of the FVOUT net (series RFVOUT, CFVOUT and the optional divider resistor at the pin).
    pub fvout_fe: AnalogParams,
}

impl WidebandSpec {
    fn check(&self) -> anyhow::Result<()> {
        ensure!(lughesen_hal::SpiDev::find(&self.cs).is_some(), "wideband.cs: '{}' is not a chip select of this board description", self.cs);
        ensure!(lb::output_index(&self.heater).is_some(), "wideband.heater: '{}' is not an output of this board description", self.heater);
        ensure!(lb::analog_index(&self.fvout).is_some(), "wideband.fvout: '{}' is not an analog input of this board description", self.fvout);
        ensure!((1..=3).contains(&self.ver), "wideband.ver: {} (table 7 lists 1, 2 and 3)", self.ver);
        ensure!(self.fvout_scan_period_us > 0.0, "wideband.fvout_scan_period_us must be positive");
        Ok(())
    }

    pub fn resolve(&self, p: &mut crate::range::Picker) -> WidebandBoard {
        let mut pos = |key: &str, r: &crate::range::Range| p.pick_pos(&format!("board.wideband.{key}"), r);
        let vcca = pos("vcca", &self.vcca);
        let ref2 = pos("ref2_ratio", &self.ref2_ratio) * vcca;
        let (rout_ohm, cfv_f, rfv_ohm) = (pos("rout_ohm", &self.rout_ohm), pos("cfv_uf", &self.cfv_uf) * 1e-6, pos("rfv_ohm", &self.rfv_ohm));
        let (ri_test_ohm, rct2_div) = (pos("ri_test_ohm", &self.ri_test_ohm), pos("rct2_div", &self.rct2_div));
        let (fosc_hz, rds_on_ohm) = (pos("fosc_mhz", &self.fosc_mhz) * 1e6, pos("rds_on_mohm", &self.rds_on_mohm) * 1e-3);
        let (rhd_ohm, loop_tau_s) = (pos("rhd_ohm", &self.rhd_ohm), pos("loop_tau_ms", &self.loop_tau_ms) * 1e-3);
        // (picked in this order since Task 4; the FVOUT and heater PWM values come after)
        let rtg_ohm = p.pick("board.wideband.rtg_ohm", &self.rtg_ohm).max(0.0);
        let mut pos = |key: &str, r: &crate::range::Range| p.pick_pos(&format!("board.wideband.{key}"), r);
        let heater_pwm_hz = pos("heater_pwm_hz", &self.heater_pwm_hz);
        let (rfvout, cfvout) = (pos("rfvout_ohm", &self.rfvout_ohm), pos("cfvout_nf", &self.cfvout_nf) * 1e-9);
        let period = Time((self.fvout_scan_period_us * 1e6).round().max(1.0) as i64);
        let id = lb::analog_index(&self.fvout).expect("checked at board resolve");
        let fvout_fe = AnalogParams {
            net: self.fvout.clone(),
            id,
            pull_up_ohm: None,
            pull_up_to_5v: false,
            r_series_ohm: rfvout,
            c_filter_f: cfvout,
            noise_v: p.pick("board.wideband.fvout_noise_mv_rms", &self.fvout_noise_mv_rms).max(0.0) * 1e-3,
            offset_v: p.pick("board.wideband.fvout_offset_mv", &self.fvout_offset_mv) * 1e-3,
            // picked last: a board without one draws the same random values as before
            r_shunt_ohm: self.rfvout_shunt_ohm.as_ref().map(|r| p.pick_pos("board.wideband.rfvout_shunt_ohm", r)),
            scan_period: period,
            // spread over the scan like the other channels
            scan_phase: Time(period.0 * (id as i64 % 16) / 16),
        };
        WidebandBoard {
            cs: self.cs.clone(),
            heater: self.heater.clone(),
            fvout: self.fvout.clone(),
            rout_ohm,
            rtg_ohm,
            vcca,
            ref2,
            cfv_f,
            rfv_ohm,
            ri_test_ohm,
            rct2_div,
            fosc_hz,
            rds_on_ohm,
            rhd_ohm,
            loop_tau_s,
            ver: self.ver,
            heater_pwm_hz,
            fvout_fe,
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardFile {
    pub meta: Meta,
    pub gate: GateSpec,
    pub output: Vec<OutputSpec>,
    #[serde(default)]
    pub input: InputSpec,
    pub readback: ReadbackSpec,
    #[serde(default)]
    pub hbridge: Option<HBridgeSpec>,
    #[serde(default)]
    pub adc: Option<AdcSpec>,
    #[serde(default)]
    pub sensor_supply: Option<SensorSupplySpec>,
    #[serde(default)]
    pub wideband: Option<WidebandSpec>,
}

#[derive(Clone, Debug)]
pub struct OutputParams {
    pub net: String,
    pub id: usize,
    pub kind: OutputKind,
    pub gated: bool,
    pub reset_level: Level,
    pub delay_on: Time,
    pub delay_off: Time,
    pub current_limit_a: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct InputParams {
    pub net: String,
    pub id: usize,
    pub kind: TriggerKind,
    pub delay: Time,
}

#[derive(Clone, Debug)]
pub struct Board {
    pub name: String,
    pub revision: String,
    pub output_enable: usize,
    pub watchdog_kick: usize,
    pub watchdog_edge: KickEdge,
    pub watchdog_min: Time,
    pub watchdog_max: Time,
    pub enable_delay: Time,
    pub disable_delay: Time,
    pub disable_delay_max: Time,
    pub max_delay_off: Time,
    pub outputs: Vec<OutputParams>,
    pub inputs: Vec<InputParams>,
    pub readback_order: Vec<usize>,
    pub readback_duration: Time,
    pub readback_settle: Time,
    pub hbridge: Option<HBridgeParams>,
    pub analog: Vec<AnalogParams>,
    pub knock: Vec<KnockFe>,
    /// ADC reference, V.
    pub vref: f64,
    /// Sensor supply, V.
    pub sensor_5v: f64,
    /// The wideband network, nets checked, values not yet resolved (`WidebandSpec::resolve`).
    pub wideband: Option<WidebandSpec>,
}

fn pick(c: &Corner, key: &str, mode: CornerMode, rng: &mut ChaCha8Rng) -> anyhow::Result<Time> {
    c.pick(mode, rng).map_err(|e| anyhow!("{key}: {e}"))
}

impl BoardFile {
    pub fn parse(text: &str, origin: &str) -> anyhow::Result<BoardFile> {
        toml::from_str(text).with_context(|| format!("{origin}: invalid board file"))
    }

    pub fn load(path: &Path) -> anyhow::Result<BoardFile> {
        let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
        Self::parse(&text, &path.display().to_string())
    }

    /// Resolve every corner and validate against the generated board description.
    pub fn resolve(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> anyhow::Result<Board> {
        ensure!(self.meta.schema == 1, "meta.schema: {} not supported (this build reads 1)", self.meta.schema);
        let mut outputs: Vec<OutputParams> = Vec::new();
        let mut seen = HashSet::new();
        let mut max_delay_off = Time::ZERO;
        for (k, o) in self.output.iter().enumerate() {
            let (_, _, off_max) = o.delay_off.times().map_err(|e| anyhow!("output[{k}].delay_off: {e}"))?;
            max_delay_off = max_delay_off.max(off_max);
            for net in &o.nets {
                let id = lb::output_index(net)
                    .ok_or_else(|| anyhow!("output[{k}].nets: '{net}' is not an output of this board description"))?;
                ensure!(seen.insert(net.clone()), "output[{k}].nets: '{net}' listed twice");
                outputs.push(OutputParams {
                    net: net.clone(),
                    id,
                    kind: o.kind,
                    gated: o.gated,
                    reset_level: o.reset_level.into(),
                    current_limit_a: o.current_limit_a,
                    delay_on: pick(&o.delay_on, &format!("output[{k}].delay_on"), mode, rng)?,
                    delay_off: pick(&o.delay_off, &format!("output[{k}].delay_off"), mode, rng)?,
                });
            }
        }
        for o in lb::INJ.iter().chain(&lb::IGN).chain(&lb::LS).chain(&lb::HS) {
            let p = outputs
                .iter()
                .find(|p| p.net == o.name)
                .ok_or_else(|| anyhow!("output: driver output '{}' is missing", o.name))?;
            ensure!(p.gated, "output: '{}' must be gated", o.name);
        }
        let find_out = |net: &str, key: &str| {
            outputs.iter().position(|p| p.net == net).ok_or_else(|| anyhow!("{key}: '{net}' is not listed under [[output]]"))
        };
        let output_enable = find_out(&self.gate.output_enable, "gate.output_enable")?;
        let watchdog_kick = find_out(&self.gate.watchdog_kick, "gate.watchdog_kick")?;
        ensure!(
            !outputs[output_enable].gated && !outputs[watchdog_kick].gated,
            "gate: output_enable and watchdog_kick must not be gated"
        );
        let mut readback_order = Vec::new();
        for net in &self.readback.order {
            readback_order.push(find_out(net, "readback.order")?);
        }
        ensure!(readback_order.len() <= 32, "readback.order: {} channels, at most 32", readback_order.len());
        let mut inputs = Vec::new();
        for (k, p) in self.input.trigger.iter().enumerate() {
            for net in &p.nets {
                let id = lb::input_index(net)
                    .ok_or_else(|| anyhow!("input.trigger[{k}].nets: '{net}' is not an input of this board description"))?;
                inputs.push(InputParams {
                    net: net.clone(),
                    id,
                    kind: p.kind,
                    delay: pick(&p.delay, &format!("input.trigger[{k}].delay"), mode, rng)?,
                });
            }
        }
        let hbridge = match &self.hbridge {
            Some(h) => {
                for (net, key) in [(&h.in_a, "hbridge.in_a"), (&h.in_b, "hbridge.in_b"), (&h.pwm, "hbridge.pwm")] {
                    find_out(net, key)?;
                }
                Some(HBridgeParams { in_a: h.in_a.clone(), in_b: h.in_b.clone(), pwm: h.pwm.clone(),
                    r_on_ohm: h.r_on_mohm.pick(mode, rng) * 1e-3, current_limit_a: h.current_limit_a })
            }
            None => None,
        };
        let mut analog: Vec<AnalogParams> = Vec::new();
        for (k, a) in self.input.analog.iter().enumerate() {
            ensure!(a.scan_period_us > 0.0, "input.analog[{k}].scan_period_us must be positive");
            for net in &a.nets {
                let id = lb::analog_index(net)
                    .ok_or_else(|| anyhow!("input.analog[{k}].nets: '{net}' is not an analog input of this board description"))?;
                ensure!(analog.iter().all(|p| p.id != id), "input.analog[{k}].nets: '{net}' listed twice");
                let period = Time::from_secs(a.scan_period_us * 1e-6);
                analog.push(AnalogParams {
                    net: net.clone(),
                    id,
                    pull_up_ohm: a.pull_up_ohm.map(|r| r.pick(mode, rng)),
                    pull_up_to_5v: a.pull_up_to == PullTo::V5,
                    r_series_ohm: a.r_series_ohm.pick(mode, rng),
                    r_shunt_ohm: a.r_shunt_ohm.map(|r| r.pick(mode, rng)),
                    c_filter_f: a.c_filter_nf.pick(mode, rng) * 1e-9,
                    noise_v: a.noise_mv_rms.pick(mode, rng) * 1e-3,
                    offset_v: a.offset_mv.pick(mode, rng) * 1e-3,
                    scan_period: period,
                    // spread the channels over the scan like a sequencer would
                    scan_phase: Time(period.0 * (id as i64 % 16) / 16),
                });
            }
        }
        let mut knock: Vec<KnockFe> = Vec::new();
        for (k, a) in self.input.knock.iter().enumerate() {
            for net in &a.nets {
                let id = lb::analog_index(net)
                    .ok_or_else(|| anyhow!("input.knock[{k}].nets: '{net}' is not an analog input of this board description"))?;
                ensure!(knock.iter().all(|p| p.id != id), "input.knock[{k}].nets: '{net}' listed twice");
                knock.push(KnockFe {
                    net: net.clone(),
                    id,
                    c_couple: a.c_couple_nf.pick(mode, rng) * 1e-9,
                    r_bias: a.r_bias_ohm.pick(mode, rng),
                    r_in: a.r_in_ohm.pick(mode, rng),
                    r_f: a.r_f_ohm.pick(mode, rng),
                    c_f: a.c_f_nf.pick(mode, rng) * 1e-9,
                    gbw_hz: a.gbw_hz.pick(mode, rng),
                    slew_v_per_s: a.slew_v_per_us.pick(mode, rng) * 1e6,
                    swing_v: a.swing_v.pick(mode, rng),
                    r_out: a.r_out_ohm.pick(mode, rng),
                    c_out: a.c_out_nf.pick(mode, rng) * 1e-9,
                    noise_v: a.noise_mv_rms.pick(mode, rng) * 1e-3,
                    offset_v: a.offset_mv.pick(mode, rng) * 1e-3,
                });
            }
        }
        if let Some(w) = &self.wideband {
            w.check()?;
        }
        let g = &self.gate;
        let (_, _, disable_delay_max) = g.disable_delay.times().map_err(|e| anyhow!("gate.disable_delay: {e}"))?;
        Ok(Board {
            name: self.meta.name.clone(),
            revision: self.meta.revision.clone(),
            output_enable,
            watchdog_kick,
            watchdog_edge: g.watchdog_edge,
            watchdog_min: pick(&g.watchdog_min, "gate.watchdog_min", mode, rng)?,
            watchdog_max: pick(&g.watchdog_max, "gate.watchdog_max", mode, rng)?,
            enable_delay: pick(&g.enable_delay, "gate.enable_delay", mode, rng)?,
            disable_delay: pick(&g.disable_delay, "gate.disable_delay", mode, rng)?,
            disable_delay_max,
            max_delay_off,
            outputs,
            inputs,
            readback_order,
            readback_duration: pick(&self.readback.duration, "readback.duration", mode, rng)?,
            readback_settle: pick(&self.readback.settle, "readback.settle", mode, rng)?,
            hbridge,
            analog,
            knock,
            vref: self.adc.as_ref().map(|a| a.vref.pick(mode, rng)).unwrap_or(3.3),
            sensor_5v: self.sensor_supply.as_ref().map(|s| s.nominal.pick(mode, rng)).unwrap_or(5.0),
            wideband: self.wideband.clone(),
        })
    }
}

/// The idealised board shipped with the simulator.
pub const GENERIC: &str = include_str!("../boards/generic.toml");

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    fn resolve(text: &str, mode: CornerMode, seed: u64) -> anyhow::Result<Board> {
        BoardFile::parse(text, "test")?.resolve(mode, &mut ChaCha8Rng::seed_from_u64(seed))
    }

    #[test]
    fn generic_board_resolves() {
        let b = resolve(GENERIC, CornerMode::Typ, 1).unwrap();
        assert_eq!(b.outputs.len(), 33);
        assert!(b.hbridge.is_some());
        assert_eq!(b.readback_order.len(), 28);
        assert_eq!(b.outputs[b.output_enable].net, "OUT_ENABLE");
        assert_eq!(b.inputs.len(), 2);
        assert_eq!(b.watchdog_max, Time::ms(100));
    }

    #[test]
    fn unknown_net_is_rejected() {
        let t = GENERIC.replace("\"HS2_EN\"]\nkind", "\"HS2_EN\", \"HS9_EN\"]\nkind");
        let e = resolve(&t, CornerMode::Typ, 1).unwrap_err().to_string();
        assert!(e.contains("'HS9_EN' is not an output"), "{e}");
    }

    #[test]
    fn every_driver_output_must_be_covered() {
        let t = GENERIC.replacen(", \"IGN8_CMD\"]", "]", 1);
        let e = resolve(&t, CornerMode::Typ, 1).unwrap_err().to_string();
        assert!(e.contains("driver output 'IGN8_CMD' is missing"), "{e}");
    }

    #[test]
    fn corners_are_ordered_and_sampled_deterministically() {
        let zero = "delay_on = { min = \"0ns\", typ = \"0ns\", max = \"0ns\" }";
        let spread = GENERIC.replace(zero, "delay_on = { min = \"1us\", typ = \"2us\", max = \"3us\" }");
        let a = resolve(&spread, CornerMode::Random, 7).unwrap();
        let b = resolve(&spread, CornerMode::Random, 7).unwrap();
        assert!(a.outputs.iter().all(|o| o.delay_on >= Time::us(1) && o.delay_on <= Time::us(3)));
        assert_eq!(
            a.outputs.iter().map(|o| o.delay_on).collect::<Vec<_>>(),
            b.outputs.iter().map(|o| o.delay_on).collect::<Vec<_>>()
        );
        assert_eq!(resolve(&spread, CornerMode::Min, 1).unwrap().outputs[0].delay_on, Time::us(1));
        let bad = GENERIC.replace(zero, "delay_on = { min = \"3us\", typ = \"2us\", max = \"3us\" }");
        let e = resolve(&bad, CornerMode::Typ, 1).unwrap_err().to_string();
        assert!(e.contains("min <= typ <= max"), "{e}");
    }

    fn without_wideband(text: &str) -> String {
        let a = text.find("[wideband]").expect("generic board has a [wideband] table");
        let b = text[a + 1..].find("\n[").map_or(text.len(), |k| a + 1 + k + 1);
        format!("{}{}", &text[..a], &text[b..])
    }

    #[test]
    fn generic_wideband_resolves_to_the_data_sheet_values() {
        let b = resolve(GENERIC, CornerMode::Typ, 1).unwrap();
        let m = std::collections::HashMap::new();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = crate::range::Picker::new(CornerMode::Typ, &mut g, &m);
        let w = b.wideband.unwrap().resolve(&mut p);
        assert_eq!((w.cs.as_str(), w.heater.as_str(), w.fvout.as_str()), ("WB_CS", "WB_HTR", "WB_LAMBDA"));
        assert_eq!((w.rout_ohm, w.rtg_ohm, w.vcca, w.ri_test_ohm, w.rhd_ohm, w.ver), (61.9, 0.0, 5.0, 442.0, 2000.0, 3));
        assert!((w.ref2 - 2.5).abs() < 1e-12);
        assert!((w.cfv_f - 4.7e-6).abs() < 1e-18 && w.rfv_ohm == 5000.0);
        assert!((w.rct2_div - 11.0 / 56.3).abs() < 1e-6);
        assert!((w.fosc_hz - 4e6).abs() < 1e-6 && (w.loop_tau_s - 5e-3).abs() < 1e-15);
        assert_eq!(w.heater_pwm_hz, 100.0);
        let fe = &w.fvout_fe;
        assert_eq!((fe.net.as_str(), fe.r_series_ohm, fe.r_shunt_ohm, fe.pull_up_ohm), ("WB_LAMBDA", 7500.0, None, None));
        assert!((fe.c_filter_f - 10e-9).abs() < 1e-21 && (fe.noise_v - 1e-3).abs() < 1e-15 && fe.offset_v == 0.0);
        assert_eq!(fe.scan_period, Time::us(10));
        assert!(p.used.iter().any(|(n, _, _)| n == "board.wideband.loop_tau_ms"));
        assert!(p.used.iter().all(|(n, _, _)| n.starts_with("board.wideband.")));
    }

    #[test]
    fn wideband_table_draws_nothing_at_board_resolve() {
        let plain = without_wideband(GENERIC);
        assert!(resolve(&plain, CornerMode::Typ, 1).unwrap().wideband.is_none());
        let draw_after = |text: &str| {
            let mut g = ChaCha8Rng::seed_from_u64(9);
            BoardFile::parse(text, "t").unwrap().resolve(CornerMode::Random, &mut g).unwrap();
            g.next_u64()
        };
        assert_eq!(draw_after(GENERIC), draw_after(&plain));
    }

    #[test]
    fn wideband_nets_are_checked() {
        let t = GENERIC.replace("cs = \"WB_CS\"", "cs = \"WB_XX\"");
        let e = resolve(&t, CornerMode::Typ, 1).unwrap_err().to_string();
        assert!(e.contains("'WB_XX' is not a chip select"), "{e}");
        let t = GENERIC.replace("fvout = \"WB_LAMBDA\"", "fvout = \"WB_HTR\"");
        let e = resolve(&t, CornerMode::Typ, 1).unwrap_err().to_string();
        assert!(e.contains("'WB_HTR' is not an analog input"), "{e}");
    }

    #[test]
    fn a_board_may_divide_fvout_down_to_the_adc() {
        let t = GENERIC.replace("rfvout_ohm = {", "rfvout_shunt_ohm = { min = 14850.0, typ = 15000.0, max = 15150.0 }\nrfvout_ohm = {");
        assert_ne!(t, GENERIC);
        let b = resolve(&t, CornerMode::Typ, 1).unwrap();
        let m = std::collections::HashMap::new();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = crate::range::Picker::new(CornerMode::Typ, &mut g, &m);
        assert_eq!(b.wideband.unwrap().resolve(&mut p).fvout_fe.r_shunt_ohm, Some(15000.0));
        assert!(p.used.iter().any(|(n, _, _)| n == "board.wideband.rfvout_shunt_ohm"));
    }

    #[test]
    fn watchdog_edge_defaults_to_any_and_can_be_falling() {
        assert_eq!(resolve(GENERIC, CornerMode::Typ, 1).unwrap().watchdog_edge, KickEdge::Any);
        let t = GENERIC.replace("watchdog_kick = \"WDT_KICK\"", "watchdog_kick = \"WDT_KICK\"\nwatchdog_edge = \"falling\"");
        assert_eq!(resolve(&t, CornerMode::Typ, 1).unwrap().watchdog_edge, KickEdge::Falling);
    }
}
