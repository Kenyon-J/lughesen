//! Fixed-schedule firmware used as a fixture for the bench: the firmware core's crank decoder, sequential injection and spark at
//! fixed angles and times, watchdog kicks, readback-based fault detection. S4 replaces it with the real core.
use crate::boardfile::Board;
use lughesen_board::{self as lb, Level};
use lughesen_core::decoder::{CamConfig, Decoder, DecoderConfig, Event};
use lughesen_hal::*;

#[derive(Clone, Debug)]
pub struct StubConfig {
    pub cylinders: usize,
    pub teeth: u32,
    pub missing: u32,
    pub advance_deg: f64,
    pub dwell_us: f64,
    pub inj_us: f64,
    pub inj_start_btdc_deg: f64,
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
        StubConfig { cylinders: 8, teeth: 36, missing: 1, advance_deg: 10.0, dwell_us: 3000.0, inj_us: 3000.0,
            inj_start_btdc_deg: 360.0, kick_every_ms: 20, readback_every_ms: 10, settle_us: 100.0,
            tdc_deg: (0..8).map(|i| i as f64 * 90.0).collect(), rev0_tooth_deg: 0.0, cam_deg: 650.0, crank_falling: false, crank_delay_us: 0.0, planned_fuel_mg: None,
            firing_order: (1..=8).collect(), knock: None, wideband: None }
    }
}

impl StubConfig {
    pub fn for_plant(p: &crate::model::PlantInfo) -> Self {
        StubConfig { cylinders: p.cylinders, teeth: p.teeth, missing: p.missing, tdc_deg: p.tdc_deg.clone(),
            rev0_tooth_deg: p.rev0_tooth_deg, cam_deg: p.cam_deg, firing_order: p.firing_order.clone(), ..Default::default() }
    }
}

pub struct StubFirmware {
    cfg: StubConfig,
    inj: Vec<OutputId>,
    ign: Vec<OutputId>,
    oe: Option<OutputId>,
    crank: Option<InputId>,
    cam: Option<InputId>,
    rb: Vec<OutputId>,
    /// Set at `init`; none for a wheel the decoder does not know (the plant is driven by the ideal ECU).
    dec: Option<Decoder>,
    ms: u32,
    slot_map: Vec<Option<(OutputId, Level)>>,
    on: Vec<bool>,
    last_change: Vec<Option<Ticks>>,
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
        let n = lb::out::ALL.len();
        StubFirmware {
            inj: lb::INJ.iter().take(cfg.cylinders).map(|o| find(o.name)).collect(),
            ign: lb::IGN.iter().take(cfg.cylinders).map(|o| find(o.name)).collect(),
            oe: OutputId::find("OUT_ENABLE"),
            crank: InputId::find("TRIG_CRANK"),
            cam: InputId::find("TRIG_CAM1"),
            rb: board.readback_order.iter().map(|&i| OutputId(board.outputs[i].id as u8)).collect(),
            dec: None,
            ms: 0,
            slot_map: vec![None; 32],
            on: vec![false; n],
            last_change: vec![None; n],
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
        self.dec.as_ref().filter(|d| d.phased()).map_or(0.0, |d| d.rpm(tick_hz) as f64)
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

    fn schedule<H: Hal>(&mut self, hal: &mut H, out: OutputId, level: Level, at: Ticks) {
        if let Ok(s) = hal.schedule(out, level, at) {
            self.slot_map[s.0 as usize] = Some((out, level));
        }
    }

    /// The crank decoder, once `init` has run.
    pub fn decoder(&self) -> Option<&Decoder> { self.dec.as_ref() }

    /// Position lost: nothing new may start; what is on ends as planned.
    fn on_decoder_event<H: Hal>(&mut self, hal: &mut H, e: Event) {
        if !matches!(e, Event::Lost(_)) {
            return;
        }
        for (i, s) in self.slot_map.iter_mut().enumerate() {
            if s.is_some_and(|(out, level)| level == out.output().active && !self.on[out.0 as usize]) {
                hal.cancel(Slot(i as u8));
                *s = None;
            }
        }
    }

    fn on_tooth<H: Hal>(&mut self, hal: &mut H, at: Ticks) {
        let Some(e) = self.dec.as_mut().map(|d| d.on_crank_edge(at)) else { return };
        self.on_decoder_event(hal, e);
        let Some(d) = &self.dec else { return };
        let Some(w) = d.window() else { return };
        if let Some(angle_deg) = d.cycle_deg(hal.now()) {
            hal.note(Note::CrankPosition { angle_deg });
        }
        let pitch = self.pitch();
        let (at, angle, span, ticks_per_deg) = (w.at, w.angle_deg as f64, w.span_deg as f64, w.ticks_per_deg as f64);
        let hz = hal.tick_hz() as f64;
        let dwell_deg = self.cfg.dwell_us * 1e-6 * hz / ticks_per_deg;
        let inj_deg = self.cfg.inj_us * 1e-6 * hz / ticks_per_deg;
        self.arm_knock(hal, angle, span, at, ticks_per_deg);
        for cyl in 0..self.cfg.cylinders {
            let spark = self.tdc(cyl) - self.cfg.advance_deg;
            let inj = self.tdc(cyl) - self.cfg.inj_start_btdc_deg;
            let (ign, injo) = (self.ign[cyl], self.inj[cyl]);
            let events = [
                (spark - dwell_deg, ign, true, false),
                (spark, ign, false, true),
                (inj, injo, true, false),
                (inj + inj_deg, injo, false, false),
            ];
            for (ev, out, on, is_spark) in events {
                let d = (ev - angle).rem_euclid(720.0);
                if d >= pitch / 2.0 && d < span + pitch / 2.0 {
                    let o = out.output();
                    let level = if on { o.active } else { o.idle };
                    if is_spark {
                        hal.note(Note::SparkPlanned { out, angle_deg: spark.rem_euclid(720.0) as f32 });
                    }
                    if let (Some(mass_mg), true, true) = (self.cfg.planned_fuel_mg, on, out == injo) {
                        hal.note(Note::FuelPlanned { out, mass_mg });
                    }
                    self.schedule(hal, out, level, at.add((d * ticks_per_deg).round() as u32));
                }
            }
        }
    }
}

impl<H: Hal> Firmware<H> for StubFirmware {
    fn init(&mut self, hal: &mut H) {
        if self.cfg.teeth > 0 {
            let hz = hal.tick_hz();
            let edge = if self.cfg.crank_falling { self.pitch() / 2.0 } else { 0.0 };
            self.dec = Some(Decoder::new(DecoderConfig {
                teeth: self.cfg.teeth as u16,
                missing: self.cfg.missing as u16,
                first_tooth_deg: (self.cfg.rev0_tooth_deg + edge) as f32,
                cam: Some(CamConfig { angle_deg: self.cfg.cam_deg as f32, tol_deg: 30.0 }),
                gaps_to_sync: 2,
                sensor_delay_ticks: (self.cfg.crank_delay_us * 1e-6 * hz as f64).round() as u32,
                stall_ticks: hz / 4,
            }).expect("a wheel the decoder supports"));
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
        } else if Some(input) == self.cam && level == Level::High && let Some(d) = &mut self.dec {
            d.on_cam_edge(at);
        }
    }

    fn on_compare(&mut self, hal: &mut H, slot: Slot) {
        if let Some((out, level)) = self.slot_map[slot.0 as usize].take() {
            let i = out.0 as usize;
            self.on[i] = level == out.output().active;
            self.last_change[i] = Some(hal.now());
        }
    }

    fn on_tick(&mut self, hal: &mut H) {
        self.ms += 1;
        if self.ms.is_multiple_of(self.cfg.kick_every_ms) {
            hal.kick();
        }
        if self.ms.is_multiple_of(self.cfg.readback_every_ms) {
            hal.start_readback();
        }
        if let Some(e) = self.dec.as_mut().map(|d| d.on_tick(hal.now())) {
            self.on_decoder_event(hal, e);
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
            let i = out.0 as usize;
            if self.last_change[i].is_some_and(|lc| now.since(lc) < settle) {
                continue;
            }
            let read = (bits >> b) & 1 == 1;
            if read != self.on[i] {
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
