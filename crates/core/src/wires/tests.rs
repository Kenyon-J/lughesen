//! The skeleton whole: teeth in, sparks out, through every priority.
use super::*;
use crate::{capture::Capture, cross::interrupts::at_every_access, decoder::{CamConfig, DecoderConfig}, facts::EngineState, features::Features,
    pipeline::{Pipeline, PipelineConfig}, planner::{Planner, PlannerConfig}, request::Id,
    scheduler::{Cylinder, SchedulerConfig}, test_hal::Hal};
use lughesen_hal::OutputId;

/// Within the 1 us clock and the prediction, at 3000 rpm.
const CLOSE_DEG: f64 = 0.1;

#[test]
fn everything_survives_the_crossing() {
    for e in [Event::Crank(Ticks(u32::MAX)), Event::Cam(Ticks(7)), Event::Fired(Slot(5))] {
        assert_eq!(Event::from_words(e.to_words()), e);
    }
    let p = Position { runs: 9, injections: [1, 2, 3, 4, 5, 6, 7, 255], turning: true,
        turn: Turn { teeth: 3, rpm: 800.0, map: None } };
    assert_eq!(Position::from_words(p.to_words()), p);
    let e: EnginePlan = core::array::from_fn(|i| Plan { advance_deg: i as f32 - 3.25, dwell_ticks: 3000 + i as u32, inj_end_btdc_deg: 400.0,
        inj_ticks: 7 * i as u32, fuel_mg: (i % 2 == 0).then_some(i as f32) });
    assert_eq!(EnginePlan::from_words(e.to_words()), e);
}

/// A 36-1 wheel at constant speed and one cylinder with its TDC at 90 degrees, on a 1 MHz clock.
struct Rig {
    hal: Hal,
    capture: Capture<'static>,
    planner: Planner<'static>,
    pipeline: Pipeline<'static>,
    us_per_deg: f64,
    /// Crank edges and cam edges so far.
    teeth: u32,
    cams: u32,
}

fn ign() -> OutputId { OutputId::find("IGN1_CMD").unwrap() }

impl Rig {
    fn new(rpm: f64) -> Rig {
        let ends = Box::leak(Box::<Wires>::default()).split();
        let decoder = DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 0.0, cam: Some(CamConfig { angle_deg: 200.0, tol_deg: 30.0 }),
            gaps_to_sync: 2, sensor_delay_ticks: 0, stall_ticks: 100_000 };
        let scheduler = SchedulerConfig { slots: 6, ign_delay_ticks: 0, min_dwell_ticks: 500, max_dwell_ticks: 8000, max_duty: 0.85 };
        let cylinder = Cylinder { ign: ign(), inj: OutputId::find("INJ1_CMD").unwrap(), tdc_deg: 90.0 };
        Rig { hal: Hal::default(), capture: Capture::new(ends.edge),
            planner: Planner::new(PlannerConfig { decoder, scheduler, turn: crate::turn::TurnConfig { window_deg: 120.0, map: None, sensor_supply: lughesen_hal::AnalogId(0) } }, &[cylinder], ends.angle).unwrap(),
            pipeline: Pipeline::new(PipelineConfig { inputs: crate::sensors::tests::inputs(),
                tune: crate::tune::Tune { features: features(), ..crate::tune::tests::tune() }, kept: None, kick_every: 5 }, ends.control).unwrap(),
            us_per_deg: 1e6 / (6.0 * rpm), teeth: 0, cams: 0 }
    }

    fn next_tooth(&self) -> u32 { ((self.teeth / 35 * 360 + self.teeth % 35 * 10) as f64 * self.us_per_deg) as u32 }
    fn next_cam(&self) -> u32 { ((self.cams * 720 + 205) as f64 * self.us_per_deg) as u32 }

    /// Everything due, in order, for `ms`. With the engine stopped no teeth come.
    fn run(&mut self, ms: u32, turning: bool) {
        for _ in 0..ms {
            let tick = (self.hal.now / 1000 + 1) * 1000;
            loop {
                let compare = self.hal.slots.iter().enumerate().filter_map(|(i, s)| s.map(|s| (s.2.0, i))).min();
                let (tooth, cam) = if turning { (self.next_tooth(), self.next_cam()) } else { (u32::MAX, u32::MAX) };
                let next = tooth.min(cam).min(compare.map_or(u32::MAX, |c| c.0));
                if next >= tick { break; }
                self.hal.now = self.hal.now.max(next);
                if next == tooth {
                    self.teeth += 1;
                    self.capture.crank(Ticks(tooth));
                } else if next == cam {
                    self.cams += 1;
                    self.capture.cam(Ticks(cam));
                } else if let Some((_, i)) = compare {
                    let (out, level, _) = self.hal.slots[i].take().unwrap();
                    self.hal.write(out, level);
                    self.capture.fired(Slot(i as u8));
                }
                self.planner.run(&mut self.hal);
            }
            self.hal.now = tick;
            self.pipeline.step(&mut self.hal);
            self.planner.run(&mut self.hal);
        }
    }

    /// Engine-cycle angle of each spark.
    fn sparks(&self) -> Vec<f64> {
        self.hal.log.iter().filter(|(_, o, on)| *o == ign() && !on).map(|(t, ..)| *t as f64 / self.us_per_deg % 720.0).collect()
    }
    fn coil_on(&self) -> bool { self.hal.log.iter().rfind(|l| l.1 == ign()).is_some_and(|l| l.2) }
}

fn assert_fires_at(sparks: &[f64], btdc: f64) {
    assert!(sparks.iter().all(|a| (a - (90.0 - btdc)).abs() < CLOSE_DEG), "{sparks:?}");
}

#[test]
fn running_it_fires_where_the_table_says() {
    let mut r = Rig::new(3000.0);
    // the spark comes up from TDC in steps
    r.run(200, true);
    let n = r.sparks().len();
    r.run(1000, true);
    let s = r.sparks();
    assert!(s.len() >= n + 20, "{s:?}");
    assert_fires_at(&s[n..], 20.0);
    assert_eq!(r.pipeline.decision().spark_by, None);
}

#[test]
fn cranking_it_fires_where_the_feature_asks_and_says_so() {
    let mut r = Rig::new(200.0);
    r.run(4000, true);
    let s = r.sparks();
    assert!(s.len() >= 4, "{s:?}");
    assert_fires_at(&s, 8.0);
    assert_eq!(r.pipeline.decision().spark_by.map(|Id(i)| Features::NAMES[i as usize]), Some("cranking_spark"));
}

#[test]
fn when_the_teeth_stop_so_do_the_sparks() {
    let mut r = Rig::new(3000.0);
    r.run(500, true);
    let n = r.sparks().len();
    assert!(n > 0);
    r.run(500, false);
    assert!(r.sparks().len() <= n + 1, "only what was already under way");
    assert!(!r.coil_on());
    assert_eq!(r.pipeline.facts().state, EngineState::Stopped);
}

#[test]
fn the_watchdog_is_earned_only_while_angle_runs() {
    let mut r = Rig::new(3000.0);
    r.run(51, true);
    assert_eq!(r.hal.kicks, 10);
    for _ in 0..50 { r.pipeline.step(&mut r.hal); }
    assert!(r.hal.kicks <= 11, "Angle has not run since: {}", r.hal.kicks);
}

#[test]
fn lost_edges_turn_the_coil_off_and_the_position_is_found_again() {
    let mut r = Rig::new(3000.0);
    r.run(500, true);
    while !r.coil_on() { r.run(1, true); }
    // more edges than Angle can be told of
    for _ in 0..EVENTS + 1 { r.capture.crank(Ticks(r.hal.now)); }
    r.planner.run(&mut r.hal);
    assert!(!r.coil_on());
    let n = r.sparks().len();
    r.run(500, true);
    let s = r.sparks();
    // turning the coil off fired it, wherever the crank was; from then on every spark is in its place
    assert!(s.len() > n + 5);
    assert_fires_at(&s[n..], 20.0);
}

/// Angle, with a tooth to work on, cuts into Control at every access Control makes.
#[test]
fn control_decides_the_same_wherever_a_tooth_cuts_in() {
    let moments = at_every_access(|| {
        let mut r = Rig::new(3000.0);
        r.run(200, true);
        let Rig { mut hal, mut capture, mut planner, mut pipeline, us_per_deg, teeth, .. } = r;
        let tooth = ((teeth / 35 * 360 + teeth % 35 * 10) as f64 * us_per_deg) as u32;
        let isr = move || {
            hal.now = tooth;
            capture.crank(Ticks(tooth));
            planner.run(&mut hal);
            assert!(hal.slots.iter().flatten().count() <= 2);
        };
        (Box::new(isr), Box::new(move || {
            pipeline.step(&mut Hal::default());
            assert_eq!(pipeline.facts().state, EngineState::Running);
            assert!((pipeline.facts().readings.rpm - 3000.0).abs() < 10.0, "{:?}", pipeline.facts());
            assert_eq!(pipeline.decision().spark_btdc, 20.0);
        }))
    });
    assert!(moments >= 8, "{moments}");
}

fn features() -> crate::features::Settings { crate::features::Settings { cranking_spark: lughesen_cal::Switch::on(crate::features::cranking_spark::Settings { latest_btdc: 8.0 }), ..Default::default() } }
