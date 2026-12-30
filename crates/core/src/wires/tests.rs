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
    let p = Position { runs: 9, injections: [1, 2, 3, 4, 5, 6, 7, 255], sync: crate::status::Sync::Crank, counts: crate::status::Counts { sync_losses: 0xabcd, cam_misplaced: 0xef },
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
    /// Without a signal it stays away, however the crank turns. Moved, it comes that many degrees late.
    cam: Option<u32>,
    log: crate::log::LogOut<'static>,
}

fn ign() -> OutputId { OutputId::find("IGN1_CMD").unwrap() }

impl Rig {
    fn new(rpm: f64) -> Rig { Rig::with(rpm, |_| {}) }

    fn with(rpm: f64, change: impl Fn(&mut crate::tune::Tune)) -> Rig {
        let mut tune = crate::tune::Tune { features: features(), ..crate::tune::tests::tune() };
        change(&mut tune);
        let ends = Box::leak(Box::<Wires>::default()).split(Box::leak(Box::new(crate::log::Log::new())));
        let decoder = DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 0.0, cam: Some(CamConfig { angle_deg: 200.0, tol_deg: 30.0 }),
            gaps_to_sync: 2, sensor_delay_ticks: 0, stall_ticks: 100_000 };
        let scheduler = SchedulerConfig { slots: 6, ign_delay_ticks: 0, min_dwell_ticks: 500, max_dwell_ticks: 8000, max_duty: 0.85 };
        let cylinder = Cylinder { ign: ign(), inj: OutputId::find("INJ1_CMD").unwrap(), tdc_deg: 90.0 };
        Rig { hal: Hal::default(), capture: Capture::new(ends.edge),
            planner: Planner::new(PlannerConfig { decoder, scheduler, turn: crate::turn::TurnConfig { window_deg: 120.0, map: None, sensor_supply: lughesen_hal::AnalogId(0) } }, &[cylinder], ends.angle).unwrap(),
            pipeline: Pipeline::new(PipelineConfig { inputs: crate::sensors::tests::inputs(),
                tune, kept: None, kick_every: 5 }, ends.control).unwrap(),
            us_per_deg: 1e6 / (6.0 * rpm), teeth: 0, cams: 0, cam: Some(0), log: ends.service }
    }

    fn next_tooth(&self) -> u32 { ((self.teeth / 35 * 360 + self.teeth % 35 * 10) as f64 * self.us_per_deg) as u32 }
    fn next_cam(&self) -> u32 { self.cam.map_or(u32::MAX, |late| ((self.cams * 720 + 205 + late) as f64 * self.us_per_deg) as u32) }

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

use crate::{log::channels, status::{Status, Sync, Why}};

#[test]
fn it_says_why_there_is_no_spark_until_there_is() {
    let mut r = Rig::new(200.0);
    let mut seen = vec![];
    for _ in 0..3000 {
        r.run(1, true);
        let s = r.pipeline.status();
        if seen.last() != Some(&s) { seen.push(s); }
        let any = |f: fn(&Plan) -> u32| r.pipeline.plan()[..4].iter().any(|p| f(p) > 0);
        assert!(s.no_spark.is_some() || any(|p| p.dwell_ticks), "{s:?}");
        assert!(s.no_fuel.is_some() || any(|p| p.inj_ticks), "{s:?}");
        if s.no_spark.is_some() { assert_eq!(r.sparks().len(), 0, "{s:?}"); }
    }
    let both = |sync, why| Status { sync, no_spark: why, no_fuel: why };
    assert_eq!(seen.first(), Some(&both(Sync::Teeth, Some(Why::NoGap))));
    assert_eq!(seen.last(), Some(&both(Sync::Cycle, None)), "{seen:?}");
    assert_eq!(r.pipeline.failed_start(), None);
}

#[test]
fn a_start_without_a_cam_signal_is_remembered() {
    for (cam, why) in [(None, Why::NoCam), (Some(90), Why::CamMisplaced)] {
        let mut r = Rig::new(200.0);
        r.cam = cam;
        r.run(2000, true);
        assert_eq!((r.pipeline.status().no_spark, r.pipeline.failed_start()), (Some(why), None), "still cranking");
        r.run(500, false);
        assert_eq!(r.pipeline.status().no_spark, Some(Why::NotTurning));
        let a = r.pipeline.failed_start().unwrap();
        assert_eq!((a.closest.sync, a.closest.no_spark, a.closest.no_fuel, a.injections, a.ran), (Sync::Crank, Some(why), Some(why), 0, false));
        assert!((2000..2200).contains(&a.ms), "{a:?}");
    }
}

/// Run again from its log it decides the same, to the last bit: through a start, running, lost edges, a stop and another start.
#[test]
fn a_log_runs_again_exactly() {
    let mut r = Rig::new(3000.0);
    let (mut inputs, mut gauges, mut teeth) = (vec![], vec![], 0);
    let drain = |r: &mut Rig, inputs: &mut Vec<_>, gauges: &mut Vec<_>, teeth: &mut u32| {
        while let Some(i) = r.log.inputs.pop() { inputs.push(i); }
        while r.log.teeth.pop().is_some() { *teeth += 1; }
        gauges.push(r.log.gauges.read().map(f32::to_bits));
    };
    for ms in 0..2000 {
        if ms == 700 { for _ in 0..EVENTS + 1 { r.capture.crank(Ticks(r.hal.now)); } }
        r.run(1, !(1000..1500).contains(&ms) && ms < 1900);
        drain(&mut r, &mut inputs, &mut gauges, &mut teeth);
    }
    assert_eq!((inputs.len(), r.log.inputs.lost(), r.log.teeth.lost()), (2000, 0, 0));
    assert!(inputs.windows(2).all(|w| w[1].step == w[0].step + 1));
    // the flood of edges was thrown away before it was looked at, and the first real tooth behind it, for which there was no room
    assert_eq!(teeth, r.teeth + r.cams - 1);

    let mut again = Rig::new(3000.0);
    let mut hal = Hal::default();
    for (i, (inputs, then)) in inputs.iter().zip(&gauges).enumerate() {
        again.pipeline.run(inputs, &mut hal);
        assert_eq!(&again.pipeline.gauges().map(f32::to_bits), then, "step {i}");
    }
    assert_eq!((again.pipeline.plan(), hal.kicks), (r.pipeline.plan(), r.hal.kicks));
}

#[test]
fn nobody_need_read_the_logs() {
    let mut r = Rig::new(3000.0);
    r.run(crate::log::INPUTS as u32 + 100, true);
    assert_eq!(r.log.inputs.lost(), 100);
    assert_eq!(r.log.inputs.pop().unwrap().step, 1, "the oldest are kept: a start can be run again, a middle cannot");
    assert_eq!(r.pipeline.facts().state, EngineState::Running);
    let rpm = r.log.gauges.read()[channels().position(|c| c.name == "rpm").unwrap()];
    assert!((rpm - 3000.0).abs() < 10.0);
}

fn gauge(r: &mut Rig, name: &str) -> f32 { r.log.gauges.read()[channels().position(|c| c.name == name).unwrap()] }

#[test]
fn what_the_outside_says_reaches_the_facts_and_the_gauges() {
    let mut r = Rig::new(3000.0);
    r.hal.baro_kpa = Some(84.0);
    r.run(1500, true);
    let seen = r.pipeline.facts().readings;
    assert_eq!((seen.clock_s, seen.baro_kpa), (Some(1), Some(84.0)));
    assert!(gauge(&mut r, "running_s") > 1.0);
}

#[test]
fn a_cam_sensor_switched_off_is_named() {
    let mut r = Rig::with(200.0, |t| t.trigger.cam.on = false);
    r.cam = None;
    r.run(1500, true);
    assert_eq!(r.pipeline.status().no_spark, Some(Why::CamOff));
}

/// Counters that went back to zero here would come out as 65535.
#[test]
fn a_flood_of_edges_is_a_loss_and_makes_no_other() {
    let mut r = Rig::new(200.0);
    r.cam = Some(90);
    let flood = |r: &mut Rig| for _ in 0..EVENTS + 1 { r.capture.crank(Ticks(r.hal.now)); };
    r.run(1500, true);
    flood(&mut r);
    r.run(1500, true);
    r.run(500, false);
    // the next start goes on from there
    assert_eq!(r.pipeline.failed_start().unwrap().sync_losses, 1);
    r.run(600, true);
    flood(&mut r);
    r.run(1500, true);
    r.run(500, false);
    assert_eq!(r.pipeline.failed_start().unwrap().sync_losses, 1);
}

/// It had all it needs, and lost its place once.
#[test]
fn a_start_given_up_tells_what_the_engine_got() {
    let mut r = Rig::new(200.0);
    r.run(1500, true);
    for _ in 0..EVENTS + 1 { r.capture.crank(Ticks(r.hal.now)); }
    r.run(1500, true);
    let given = r.hal.log.iter().filter(|(_, o, on)| Some(*o) == OutputId::find("INJ1_CMD") && *on).count();
    r.run(500, false);
    let a = r.pipeline.failed_start().unwrap();
    println!("{a:?}, {given} given");
    assert_eq!((a.closest, a.sync_losses), (Status { sync: Sync::Cycle, no_spark: None, no_fuel: None }, 1));
    assert!(given > 1 && a.injections as usize == given, "{a:?}, {given} given");
}
