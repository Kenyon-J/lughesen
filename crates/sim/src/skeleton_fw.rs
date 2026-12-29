//! The firmware skeleton on the bench: one cylinder's spark, through every priority of the architecture. It stands
//! where `fw-h743` will on the MCU: it owns the wires, receives the interrupts and wakes the next priority.
use crate::model::PlantInfo;
use lughesen_board::{self as lb, Level};
use lughesen_core::{capture::Capture, decoder::{CamConfig, DecoderConfig}, pipeline::{Pipeline, PipelineConfig},
    planner::{Planner, PlannerConfig}, scheduler::{Cylinder, SchedulerConfig}, turn::TurnConfig, wires::Wires};
use lughesen_hal::*;

struct Parts { capture: Capture<'static>, planner: Planner<'static>, pipeline: Pipeline<'static> }

pub struct SkeletonFirmware {
    plant: PlantInfo,
    /// Command-to-coil delay of the board.
    ign_delay_us: f32,
    crank: InputId,
    cam: InputId,
    oe: OutputId,
    /// Set at `init`, when the clock is known.
    parts: Option<Parts>,
}

pub const TABLE_BTDC: f32 = 20.0;

impl SkeletonFirmware {
    pub fn new(plant: &PlantInfo, ign_delay_us: f32) -> Self {
        SkeletonFirmware {
            plant: plant.clone(),
            ign_delay_us,
            crank: InputId::find("TRIG_CRANK").expect("a crank input"),
            cam: InputId::find("TRIG_CAM1").expect("a cam input"),
            oe: OutputId::find("OUT_ENABLE").expect("an output enable"),
            parts: None,
        }
    }

    /// The pipeline, once `init` has run.
    pub fn pipeline(&self) -> Option<&Pipeline<'static>> { self.parts.as_ref().map(|p| &p.pipeline) }

    fn build(&self, tick_hz: u32) -> Parts {
        let ticks = |us: f32| (us * 1e-6 * tick_hz as f32).round() as u32;
        let find = |o: &lb::Output| OutputId::find(o.name).expect("in the board description");
        let cfg = PlannerConfig {
            decoder: DecoderConfig {
                teeth: self.plant.teeth as u16,
                missing: self.plant.missing as u16,
                first_tooth_deg: self.plant.rev0_tooth_deg as f32,
                cam: Some(CamConfig { angle_deg: self.plant.cam_deg as f32, tol_deg: 30.0 }),
                gaps_to_sync: 2,
                sensor_delay_ticks: 0,
                stall_ticks: tick_hz / 4,
            },
            scheduler: SchedulerConfig {
                slots: lb::TIMERS.iter().filter(|t| t.role == lb::TimerRole::CompareSlot).count() as u8,
                ign_delay_ticks: ticks(self.ign_delay_us),
                min_dwell_ticks: ticks(1050.0),
                max_dwell_ticks: ticks(7500.0),
                max_duty: 0.85,
            },
            turn: TurnConfig { window_deg: 720.0, map: None, sensor_supply: crate::stub_fw::supply_channel() },
        };
        let cylinder = Cylinder { ign: find(&lb::IGN[0]), inj: find(&lb::INJ[0]), tdc_deg: self.plant.tdc_deg[0] as f32 };
        // one firmware per run, for the length of the run
        let ends = Box::leak(Box::<Wires>::default()).split();
        Parts {
            capture: Capture::new(ends.edge),
            planner: Planner::new(cfg, &[cylinder], ends.angle).expect("a wheel and a schedule the core supports"),
            pipeline: Pipeline::new(PipelineConfig { table_btdc: TABLE_BTDC, dwell_ticks: ticks(3000.0), kick_every: 10 }, ends.control),
        }
    }

    /// Edge priority, then Angle, which it wakes.
    fn edge<H: Hal>(&mut self, hal: &mut H, note: impl FnOnce(&mut Capture)) {
        let Some(p) = &mut self.parts else { return };
        note(&mut p.capture);
        p.planner.run(hal);
    }
}

impl<H: Hal> Firmware<H> for SkeletonFirmware {
    fn init(&mut self, hal: &mut H) {
        self.parts = Some(self.build(hal.tick_hz()));
        for o in lb::INJ.iter().chain(&lb::IGN).chain(&lb::LS).chain(&lb::HS) {
            if let Some(id) = OutputId::find(o.name) { hal.set_now(id, o.idle); }
        }
        hal.set_now(self.oe, self.oe.output().active);
    }

    fn on_input_edge(&mut self, hal: &mut H, input: InputId, at: Ticks, level: Level) {
        if level != Level::High { return; }
        if input == self.crank {
            self.edge(hal, |c| c.crank(at));
        } else if input == self.cam {
            self.edge(hal, |c| c.cam(at));
        }
    }

    fn on_compare(&mut self, hal: &mut H, slot: Slot) { self.edge(hal, |c| c.fired(slot)); }

    /// Control priority, then Angle, which it wakes.
    fn on_tick(&mut self, hal: &mut H) {
        let Some(p) = &mut self.parts else { return };
        p.pipeline.step(hal);
        p.planner.run(hal);
    }

    fn on_readback(&mut self, _hal: &mut H, _bits: u32) {}
}
