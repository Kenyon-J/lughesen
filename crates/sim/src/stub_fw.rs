//! The bench's firmware: the core's Edge and Angle parts, joined as on the MCU, under a stand-in for Control that has a
//! fixed plan or the core's sensors and tables. Around them, fixtures the core does not have yet: watchdog kicks,
//! readback-based fault detection, knock windows and the wideband driver.
use crate::boardfile::Board;
use lughesen_board::{self as lb, Level};
use lughesen_core::{capture::Capture, control::Controller, decoder::{CamConfig, Decoder, DecoderConfig}, planner::{Planner, PlannerConfig},
    scheduler::{Cylinder, MAX_CYLINDERS, Plan, Scheduler, SchedulerConfig}, sensors::Sensors, turn::TurnConfig,
    wires::{PlanIn, PositionOut, Wires}};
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

impl Default for StubConfig {
    fn default() -> Self {
        StubConfig { cylinders: 8, teeth: 36, missing: 1, advance_deg: 10.0, dwell_us: 3000.0, inj_us: 3000.0, ign_delay_us: 0.0,
            inj_end_btdc_deg: 400.0, kick_every_ms: 20, readback_every_ms: 10, settle_us: 100.0,
            tdc_deg: (0..8).map(|i| i as f64 * 90.0).collect(), rev0_tooth_deg: 0.0, cam_deg: 650.0, crank_falling: false, crank_delay_us: 0.0, planned_fuel_mg: None,
            firing_order: (1..=8).collect(), knock: None, wideband: None, tune: None }
    }
}

impl StubConfig {
    pub fn for_plant(p: &crate::model::PlantInfo) -> Self {
        StubConfig { cylinders: p.cylinders, teeth: p.teeth, missing: p.missing, tdc_deg: p.tdc_deg.clone(),
            rev0_tooth_deg: p.rev0_tooth_deg, cam_deg: p.cam_deg, firing_order: p.firing_order.clone(), tune: p.tune.clone(), ..Default::default() }
    }
}

/// The core's parts and Control's ends of the wires.
struct Parts {
    capture: Capture<'static>,
    planner: Planner<'static>,
    position: PositionOut<'static>,
    plan: PlanIn<'static>,
    /// Injections per cylinder already told to the tables.
    injections: [u8; MAX_CYLINDERS],
}

pub(crate) fn supply_channel() -> AnalogId { AnalogId::find("SENS5V_SNS").expect("a sensor supply monitor") }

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
    tables: Option<(Sensors, Controller)>,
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
            tables: cfg.tune.as_ref().map(|t| (Sensors::new(t.sensors), Controller::new(t.cal).expect("a calibration the core accepts"))),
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

    fn pitch(&self) -> f64 { 360.0 / self.cfg.teeth as f64 }

    fn tdc(&self, cyl: usize) -> f64 { self.cfg.tdc_deg[cyl] }

    /// The crank decoder, once `init` has run.
    pub fn decoder(&self) -> Option<&Decoder> { self.parts.as_ref().map(|p| p.planner.decoder()) }

    /// The scheduler, once `init` has run.
    pub fn scheduler(&self) -> Option<&Scheduler> { self.parts.as_ref().map(|p| p.planner.scheduler()) }

    /// The sensors and the table controller, when the run uses them.
    pub fn tables(&self) -> Option<&(Sensors, Controller)> { self.tables.as_ref() }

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
            let edge = if self.cfg.crank_falling { self.pitch() / 2.0 } else { 0.0 };
            let decoder = DecoderConfig {
                teeth: self.cfg.teeth as u16,
                missing: self.cfg.missing as u16,
                first_tooth_deg: (self.cfg.rev0_tooth_deg + edge) as f32,
                cam: Some(CamConfig { angle_deg: self.cfg.cam_deg as f32, tol_deg: 30.0 }),
                gaps_to_sync: 2,
                sensor_delay_ticks: (self.cfg.crank_delay_us * 1e-6 * hz as f64).round() as u32,
                stall_ticks: hz / 4,
            };
            let ticks = |us: f64| (us * 1e-6 * hz as f64).round() as u32;
            let cyl: Vec<Cylinder> = (0..self.cfg.cylinders).map(|i| Cylinder { ign: self.ign[i], inj: self.inj[i], tdc_deg: self.tdc(i) as f32 }).collect();
            let scheduler = SchedulerConfig {
                slots: lb::TIMERS.iter().filter(|t| t.role == lb::TimerRole::CompareSlot).count() as u8,
                ign_delay_ticks: ticks(self.cfg.ign_delay_us),
                min_dwell_ticks: ticks(1050.0),
                max_dwell_ticks: ticks(7500.0),
                max_duty: 0.85,
            };
            let turn = self.cfg.tune.as_ref().map_or(TurnConfig { window_deg: 720.0, map: None, sensor_supply: supply_channel() }, |t| t.sensors.turn());
            // one firmware per run, for the length of the run
            let ends = Box::leak(Box::<Wires>::default()).split();
            let (position, mut plan) = ends.control;
            plan.write([Plan { advance_deg: self.cfg.advance_deg as f32, dwell_ticks: ticks(self.cfg.dwell_us),
                inj_end_btdc_deg: self.cfg.inj_end_btdc_deg as f32, inj_ticks: ticks(self.cfg.inj_us), fuel_mg: self.cfg.planned_fuel_mg }; MAX_CYLINDERS]);
            self.parts = Some(Parts { capture: Capture::new(ends.edge), position, plan, injections: [0; MAX_CYLINDERS],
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
        if Some(input) == self.crank && (level == Level::Low) == self.cfg.crank_falling {
            self.on_tooth(hal, at);
        } else if Some(input) == self.cam && level == Level::High {
            self.edge(hal, |c| c.cam(at));
        }
    }

    fn on_compare(&mut self, hal: &mut H, slot: Slot) { self.edge(hal, |c| c.fired(slot)); }

    fn on_tick(&mut self, hal: &mut H) {
        self.ms += 1;
        if self.ms.is_multiple_of(self.cfg.kick_every_ms) {
            hal.kick();
        }
        if self.ms.is_multiple_of(self.cfg.readback_every_ms) {
            hal.start_readback();
        }
        if let Some(p) = &mut self.parts {
            if let Some((sensors, ctl)) = &mut self.tables {
                let expected = ctl.expected_map(&sensors.readings());
                let position = p.position.read();
                sensors.on_tick(hal, &position.turn, expected);
                // before the new demand: the injections were made with the last one
                let given = position.injections;
                for i in (0..self.cfg.cylinders).filter(|&i| given[i] != p.injections[i]) { ctl.injected(i); }
                p.injections = given;
                ctl.on_tick(&sensors.readings());
                p.plan.write(core::array::from_fn(|i| ctl.plan(i, hal.tick_hz())));
            }
            p.planner.run(hal);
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
