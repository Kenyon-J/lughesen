//! The bench's firmware: the core's parts, joined as on the MCU, with either its pipeline or a fixed plan in Control's
//! place. Around them, fixtures the core does not have yet: readback-based fault detection, knock windows and the
//! wideband driver.
use crate::boardfile::Board;
use lughesen_board::{self as lb, Level};
use lughesen_core::{capture::Capture, cal::Switch, decoder::{CamCal, CamWheel, Decoder, Edge, TriggerCal}, log::{Gauges, Inputs, Log, LogOut}, pipeline::{Pipeline, PipelineConfig},
    planner::{Planner, PlannerConfig}, scheduler::{Cylinder, MAX_CYLINDERS, Plan, Scheduler, SchedulerConfig}, turn::TurnConfig,
    wires::Wires};
use lughesen_hal::*;

#[derive(Clone, Debug)]
pub struct StubConfig {
    pub cylinders: usize,
    pub teeth: u32,
    pub missing: u32,
    pub advance_deg: f64,
    pub dwell_us: f64,
    pub inj_us: f64,
    /// Command-to-coil delay taken off the ignition edges.
    pub ign_delay_us: f64,
    pub inj_end_btdc_deg: f64,
    pub kick_every_ms: u32,
    pub readback_every_ms: u32,
    pub settle_us: f64,
    /// When set, note `FuelPlanned` with this mass at every injection start.
    pub planned_fuel_mg: Option<f32>,
    /// Compression TDC of each firing position (cycle degrees, plant frame).
    pub tdc_deg: Vec<f64>,
    /// Cycle angle of the first tooth after the gap that follows the cam tooth.
    pub rev0_tooth_deg: f64,
    /// Cycle angle of the cam tooth.
    pub cam_deg: f64,
    /// Decode the falling crank edge, half a tooth pitch after the rising one (a VR conditioner's zero crossing).
    pub crank_falling: bool,
    /// Constant crank sensor delay.
    pub crank_delay_us: f64,
    /// Cylinder number of each firing position.
    pub firing_order: Vec<u32>,
    /// Arm knock captures per cylinder (the DSP is left to whoever wraps the stub).
    pub knock: Option<KnockStub>,
    /// Drive the board's wideband controller (L9780) and its LSU.
    pub wideband: Option<crate::stub_wb::WbDriver>,
    /// Sensors and tables set the plan instead of the fixed values above.
    pub tune: Option<std::sync::Arc<crate::tune::Tune>>,
    /// Keep both logs of the core for after the run.
    pub keep_log: bool,
}

/// What whoever writes the logs would have on the card.
#[derive(Default)]
pub struct Kept {
    pub inputs: Vec<Inputs>,
    /// After each step.
    pub gauges: Vec<Gauges>,
    /// Crank and cam edges.
    pub teeth: Vec<lughesen_core::wires::Event>,
    pub lost: u32,
}

/// Knock windows: `start_atdc..end_atdc` after each cylinder's TDC on the channel whose cylinders include it.
#[derive(Clone, Debug)]
pub struct KnockStub {
    pub start_atdc: f64,
    pub end_atdc: f64,
    pub rate_hz: u32,
    /// (knock net, cylinder numbers).
    pub channels: Vec<(String, Vec<u32>)>,
}

/// Sensor tolerance of the cam pulse.
const CAM_TOL_DEG: f32 = 30.0;

impl Default for StubConfig {
    fn default() -> Self {
        StubConfig { cylinders: 8, teeth: 36, missing: 1, advance_deg: 10.0, dwell_us: 3000.0, inj_us: 3000.0, ign_delay_us: 0.0,
            inj_end_btdc_deg: 400.0, kick_every_ms: 20, readback_every_ms: 10, settle_us: 100.0,
            tdc_deg: (0..8).map(|i| i as f64 * 90.0).collect(), rev0_tooth_deg: 0.0, cam_deg: 650.0, crank_falling: false, crank_delay_us: 0.0, planned_fuel_mg: None,
            firing_order: (1..=8).collect(), knock: None, wideband: None, tune: None, keep_log: false }
    }
}

impl StubConfig {
    pub fn for_plant(p: &crate::model::PlantInfo) -> Self {
        StubConfig { cylinders: p.cylinders, teeth: p.teeth, missing: p.missing, tdc_deg: p.tdc_deg.clone(),
            rev0_tooth_deg: p.rev0_tooth_deg, cam_deg: p.cam_deg, firing_order: p.firing_order.clone(), tune: p.tune.clone(), ..Default::default() }
    }

    /// The wheels as the firmware is told of them.
    pub fn trigger(&self) -> TriggerCal {
        let edge = if self.crank_falling { 180.0 / self.teeth as f64 } else { 0.0 };
        let angle = |deg: f64| deg.rem_euclid(720.0) as f32;
        TriggerCal { teeth: self.teeth as u8, missing: self.missing as u8, edge: if self.crank_falling { Edge::Falling } else { Edge::Rising },
            first_tooth_deg: angle(self.rev0_tooth_deg + edge), delay_us: self.crank_delay_us as f32,
            cam: Switch::on(CamCal { wheel: CamWheel::OneTooth, edge: Edge::Rising, angle_deg: angle(self.cam_deg), tol_deg: CAM_TOL_DEG }) }
    }
}

struct Parts {
    capture: Capture<'static>,
    planner: Planner<'static>,
    /// None: the plan is fixed and nothing changes it.
    pipeline: Option<Pipeline<'static>>,
    log: LogOut<'static>,
}

fn supply_channel() -> AnalogId { AnalogId::find("SENS5V_SNS").expect("a sensor supply monitor") }

pub struct StubFirmware {
    cfg: StubConfig,
    inj: Vec<OutputId>,
    ign: Vec<OutputId>,
    oe: Option<OutputId>,
    crank: Option<InputId>,
    cam: Option<InputId>,
    rb: Vec<OutputId>,
    /// Set at `init`; none for a wheel the decoder does not know (the plant is driven by the ideal ECU).
    parts: Option<Parts>,
    kept: Kept,
    ms: u32,
    mismatch: Vec<u8>,
    detected: Vec<bool>,
    /// Per knock channel (index into `KnockStub::channels`): its id, and the cylinder of the running capture.
    knock_ch: Vec<(AnalogId, Option<u32>)>,
    /// Cylinder of the last finished capture per analog channel.
    knock_done: Vec<Option<u32>>,
    wb: Option<crate::stub_wb::WbState>,
}

impl StubFirmware {
    pub fn new(cfg: StubConfig, board: &Board) -> Self {
        let find = |n: &str| OutputId::find(n).expect("output in the board description");
        StubFirmware {
            inj: lb::INJ.iter().take(cfg.cylinders).map(|o| find(o.name)).collect(),
            ign: lb::IGN.iter().take(cfg.cylinders).map(|o| find(o.name)).collect(),
            oe: OutputId::find("OUT_ENABLE"),
            crank: InputId::find("TRIG_CRANK"),
            cam: InputId::find("TRIG_CAM1"),
            rb: board.readback_order.iter().map(|&i| OutputId(board.outputs[i].id as u8)).collect(),
            parts: None,
            kept: Kept::default(),
            ms: 0,
            mismatch: vec![0; 32],
            detected: vec![false; 32],
            knock_ch: cfg.knock.iter().flat_map(|k| k.channels.iter())
                .map(|(n, _)| (AnalogId::find(n).expect("knock net in the board description"), None)).collect(),
            knock_done: vec![None; lb::analog::ALL.len()],
            wb: cfg.wideband.clone().map(|w| crate::stub_wb::WbState::new(w, board)),
            cfg,
        }
    }

    /// Cylinder number whose window the last finished capture on `ch` covered.
    pub fn knock_cylinder(&self, ch: AnalogId) -> Option<u32> { self.knock_done.get(ch.0 as usize).copied().flatten() }

    /// Engine speed from the crank decoder, rpm (0 until synced).
    fn rpm(&self, tick_hz: u32) -> f64 {
        self.decoder().filter(|d| d.phased()).map_or(0.0, |d| d.rpm(tick_hz) as f64)
    }

    fn arm_knock<H: Hal>(&mut self, hal: &mut H, angle: f64, span: f64, at: Ticks, ticks_per_deg: f64) {
        let Some(k) = self.cfg.knock.as_ref() else { return };
        let pitch = 360.0 / self.cfg.teeth as f64;
        for cyl in 0..self.cfg.cylinders {
            let d = (self.tdc(cyl) + k.start_atdc - angle).rem_euclid(720.0);
            if !(d >= pitch / 2.0 && d < span + pitch / 2.0) {
                continue;
            }
            let num = self.cfg.firing_order[cyl];
            let Some(i) = k.channels.iter().position(|(_, c)| c.contains(&num)) else { continue };
            let secs = (k.end_atdc - k.start_atdc) * ticks_per_deg / hal.tick_hz() as f64;
            let samples = ((secs * k.rate_hz as f64).round() as u16).clamp(1, lughesen_hal::KNOCK_MAX_SAMPLES);
            let w = KnockWindow { ch: self.knock_ch[i].0, start: at.add((d * ticks_per_deg).round() as u32), samples, rate_hz: k.rate_hz };
            if hal.start_knock(w).is_ok() {
                self.knock_ch[i].1 = Some(num);
            }
        }
    }

    fn tdc(&self, cyl: usize) -> f64 { self.cfg.tdc_deg[cyl] }

    /// The crank decoder, once `init` has run.
    pub fn decoder(&self) -> Option<&Decoder> { self.parts.as_ref().map(|p| p.planner.decoder()) }

    /// The scheduler, once `init` has run.
    pub fn scheduler(&self) -> Option<&Scheduler> { self.parts.as_ref().map(|p| p.planner.scheduler()) }

    /// What the pipeline of this run is made from: with the logged inputs, all it takes to run the drive again.
    pub fn pipeline_config(&self, t: &crate::tune::Tune) -> PipelineConfig {
        PipelineConfig { inputs: t.inputs, tune: lughesen_core::tune::Tune { trigger: self.cfg.trigger(), ..t.settings }, kept: t.kept, kick_every: self.cfg.kick_every_ms as u8 }
    }

    pub fn config(&self) -> &StubConfig { &self.cfg }

    pub fn kept(&self) -> &Kept { &self.kept }

    /// The pipeline, once `init` has run and when the run uses it.
    pub fn pipeline(&self) -> Option<&Pipeline<'static>> { self.parts.as_ref().and_then(|p| p.pipeline.as_ref()) }

    /// Edge priority, then Angle, which it wakes.
    fn edge<H: Hal>(&mut self, hal: &mut H, note: impl FnOnce(&mut Capture)) {
        let Some(p) = &mut self.parts else { return };
        note(&mut p.capture);
        p.planner.run(hal);
    }

    fn on_tooth<H: Hal>(&mut self, hal: &mut H, at: Ticks) {
        self.edge(hal, |c| c.crank(at));
        let Some(p) = &self.parts else { return };
        let d = p.planner.decoder();
        let Some(w) = d.window() else { return };
        if let Some(angle_deg) = d.cycle_deg(hal.now()) {
            hal.note(Note::CrankPosition { angle_deg });
        }
        self.arm_knock(hal, w.angle_deg as f64, w.span_deg as f64, w.at, w.ticks_per_deg as f64);
    }
}

impl<H: Hal> Firmware<H> for StubFirmware {
    fn init(&mut self, hal: &mut H) {
        if self.cfg.teeth > 0 {
            let hz = hal.tick_hz();
            let trigger = self.cfg.trigger();
            let decoder = trigger.decoder(hz);
            let ticks = |us: f64| (us * 1e-6 * hz as f64).round() as u32;
            let cyl: Vec<Cylinder> = (0..self.cfg.cylinders).map(|i| match &self.cfg.tune {
                Some(t) => t.settings.engine.cylinder(i, &self.ign, &self.inj).expect("an output for every cylinder"),
                None => Cylinder { ign: self.ign[i], inj: self.inj[i], tdc_deg: self.tdc(i) as f32 },
            }).collect();
            let scheduler = SchedulerConfig {
                slots: lb::TIMERS.iter().filter(|t| t.role == lb::TimerRole::CompareSlot).count() as u8,
                ign_delay_ticks: ticks(self.cfg.ign_delay_us),
                min_dwell_ticks: ticks(1050.0),
                max_dwell_ticks: ticks(7500.0),
                max_duty: 0.85,
            };
            let turn = self.cfg.tune.as_ref().map_or(TurnConfig { window_deg: 720.0, map: None, sensor_supply: supply_channel() }, |t| t.settings.sensors.turn(&t.inputs, t.settings.engine.cylinders));
            // one firmware per run, for the length of the run
            let ends = Box::leak(Box::<Wires>::default()).split(Box::leak(Box::new(Log::new())));
            let pipeline = if let Some(t) = &self.cfg.tune {
                Some(Pipeline::new(self.pipeline_config(t), ends.control).expect("a calibration the core accepts"))
            } else {
                let (_, mut plan, _) = ends.control;
                plan.write([Plan { advance_deg: self.cfg.advance_deg as f32, dwell_ticks: ticks(self.cfg.dwell_us),
                    inj_end_btdc_deg: self.cfg.inj_end_btdc_deg as f32, inj_ticks: ticks(self.cfg.inj_us), fuel_mg: self.cfg.planned_fuel_mg }; MAX_CYLINDERS]);
                None
            };
            self.parts = Some(Parts { log: ends.service, capture: Capture::new(ends.edge), pipeline,
                planner: Planner::new(PlannerConfig { decoder, scheduler, turn }, &cyl, ends.angle).expect("a wheel and a schedule the core supports") });
        }
        for o in lb::INJ.iter().chain(&lb::IGN).chain(&lb::LS).chain(&lb::HS) {
            if let Some(id) = OutputId::find(o.name) {
                hal.set_now(id, o.idle);
            }
        }
        if let Some(oe) = self.oe {
            hal.set_now(oe, oe.output().active);
        }
        if let Some(w) = &mut self.wb {
            w.init(hal);
        }
    }

    fn on_input_edge(&mut self, hal: &mut H, input: InputId, at: Ticks, level: Level) {
        if Some(input) == self.crank && level == self.cfg.trigger().edge.level() {
            self.on_tooth(hal, at);
        } else if Some(input) == self.cam && level == Level::High {
            self.edge(hal, |c| c.cam(at));
        }
    }

    fn on_compare(&mut self, hal: &mut H, slot: Slot) { self.edge(hal, |c| c.fired(slot)); }

    fn on_tick(&mut self, hal: &mut H) {
        self.ms += 1;
        // the pipeline earns its own kicks
        if self.pipeline().is_none() && self.ms.is_multiple_of(self.cfg.kick_every_ms) {
            hal.kick();
        }
        if self.ms.is_multiple_of(self.cfg.readback_every_ms) {
            hal.start_readback();
        }
        if let Some(p) = &mut self.parts {
            if let Some(pipeline) = &mut p.pipeline { pipeline.step(hal); }
            p.planner.run(hal);
            if self.cfg.keep_log && p.pipeline.is_some() {
                self.kept.gauges.push(p.log.gauges.read());
                while let Some(i) = p.log.inputs.pop() { self.kept.inputs.push(i); }
                while let Some(e) = p.log.teeth.pop() { self.kept.teeth.push(e); }
                self.kept.lost = p.log.inputs.lost() + p.log.teeth.lost();
            }
        }
        // running: synced (the decoder drops sync when the teeth stop) and above cranking speed
        let rpm = self.rpm(hal.tick_hz());
        if let Some(w) = &mut self.wb {
            w.on_tick(hal, rpm >= crate::stub_wb::RUN_RPM);
        }
    }

    fn on_spi_done(&mut self, hal: &mut H, dev: SpiDev) {
        if let Some(w) = &mut self.wb {
            w.on_spi_done(hal, dev);
        }
    }

    fn on_knock_done(&mut self, _hal: &mut H, ch: AnalogId) {
        if let Some(k) = self.knock_ch.iter_mut().find(|k| k.0 == ch) {
            self.knock_done[ch.0 as usize] = k.1.take();
        }
    }

    fn on_readback(&mut self, hal: &mut H, bits: u32) {
        let now = hal.now();
        let settle = (self.cfg.settle_us * 1e-6 * hal.tick_hz() as f64) as u32;
        for (b, &out) in self.rb.iter().enumerate() {
            let (on, changed) = self.scheduler().and_then(|s| s.state(out)).unwrap_or((false, None));
            if changed.is_some_and(|lc| now.since(lc) < settle) {
                continue;
            }
            let read = (bits >> b) & 1 == 1;
            if read != on {
                self.mismatch[b] = self.mismatch[b].saturating_add(1);
            } else {
                self.mismatch[b] = 0;
            }
            if self.mismatch[b] >= 2 && !self.detected[b] {
                self.detected[b] = true;
                hal.note(Note::FaultDetected { out });
            }
        }
    }
}
