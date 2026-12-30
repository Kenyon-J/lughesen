use super::*;
use crate::{scheduler::Plan, sensors::Readings};

const GOOD: Plan = Plan { advance_deg: 10.0, dwell_ticks: 3000, inj_end_btdc_deg: 400.0, inj_ticks: 2000, fuel_mg: Some(10.0) };

fn given(plan: Plan, change: impl Fn(&mut Evidence)) -> (Option<Why>, Option<Why>) {
    let plan = [plan; MAX_CYLINDERS];
    let mut e = Evidence { sync: Sync::Cycle, cam_fitted: true, cam_misplaced: false, rpm: 200.0, spark_btdc: 10.0, clearing: false, cut: 0, fuel_mg: 10.0, cylinders: 4, plan: &plan };
    change(&mut e);
    let s = Status::of(&e);
    (s.no_spark, s.no_fuel)
}

#[test]
fn spark_and_fuel_each_have_their_own_reason() {
    use Why::*;
    let both = |w| (Some(w), Some(w));
    let dry = Plan { inj_ticks: 0, ..GOOD };
    let none = Plan { dwell_ticks: 0, inj_ticks: 0, ..GOOD };
    assert_eq!(given(GOOD, |_| {}), (None, None));
    assert_eq!(given(GOOD, |e| e.sync = Sync::Still), both(NotTurning));
    assert_eq!(given(GOOD, |e| e.sync = Sync::Teeth), both(NoGap));
    assert_eq!(given(GOOD, |e| e.sync = Sync::Crank), both(NoCam));
    assert_eq!(given(GOOD, |e| (e.sync, e.cam_misplaced) = (Sync::Crank, true)), both(CamMisplaced));
    assert_eq!(given(GOOD, |e| (e.sync, e.cam_fitted) = (Sync::Crank, false)), both(CamOff));
    assert_eq!(given(GOOD, |e| e.rpm = 0.0), both(NoSpeed));
    assert_eq!(given(none, |e| e.spark_btdc = f32::NAN), both(BadSpark));
    assert_eq!(given(Plan { dwell_ticks: 0, ..GOOD }, |_| {}), (Some(NoDwell), None));
    assert_eq!(given(dry, |e| (e.clearing, e.fuel_mg) = (true, 0.0)), (None, Some(FloodClear)));
    assert_eq!(given(dry, |e| e.cut = 0b1111), (None, Some(FuelCut)));
    assert_eq!(given(dry, |e| e.fuel_mg = 0.0), (None, Some(NoPulse)));
    assert_eq!(given(dry, |_| {}), (None, Some(WetWalls)));
}

/// A cut of some cylinders is no lack of fuel, and cylinders that the engine does not have say nothing.
#[test]
fn one_cylinder_with_fuel_is_enough() {
    let mut plan = [Plan { inj_ticks: 0, ..GOOD }; MAX_CYLINDERS];
    let status = |plan: &EnginePlan| Status::of(&Evidence { sync: Sync::Cycle, cam_fitted: true, cam_misplaced: false, rpm: 900.0, spark_btdc: 10.0, clearing: false, cut: 0b0111, fuel_mg: 10.0, cylinders: 4, plan }).no_fuel;
    plan[4] = GOOD;
    assert!(status(&plan).is_some());
    plan[3] = GOOD;
    assert_eq!(status(&plan), None);
}

fn tick(s: &mut Starts, ms: u32, status: Status, rpm: f32, battery_v: f32, running_s: f32) {
    let facts = Facts { running_s, readings: Readings { rpm, battery_v, ..Readings::default() }, ..Facts::default() };
    for _ in 0..ms { s.on_tick(&status, &facts, Counts::default(), 1); }
}
fn at(sync: Sync, no_spark: Option<Why>, no_fuel: Option<Why>) -> Status { Status { sync, no_spark, no_fuel } }

#[test]
fn a_failed_start_tells_how_near_it_came() {
    let mut s = Starts::default();
    let near = at(Sync::Cycle, None, Some(Why::FloodClear));
    tick(&mut s, 300, at(Sync::Teeth, Some(Why::NoGap), Some(Why::NoGap)), 0.0, 9.0, 0.0);
    tick(&mut s, 400, near, 210.0, 8.0, 0.0);
    // winding down, the position goes first
    tick(&mut s, 100, at(Sync::Teeth, Some(Why::NoGap), Some(Why::NoGap)), 0.0, 11.0, 0.0);
    assert_eq!(s.failed(), None);
    let still = at(Sync::Still, Some(Why::NotTurning), Some(Why::NotTurning));
    tick(&mut s, REST_MS, still, 0.0, 12.0, 0.0);
    let first = Attempt { ms: 800, closest: near, most_rpm: 210.0, least_battery_v: 8.0, sync_losses: 0, injections: 800, ran: false };
    assert_eq!(s.failed(), Some(first));

    let good = at(Sync::Cycle, None, None);
    // a knock on the engine is no start
    tick(&mut s, 250, at(Sync::Teeth, Some(Why::NoGap), Some(Why::NoGap)), 0.0, 12.0, 0.0);
    tick(&mut s, REST_MS, still, 0.0, 12.0, 0.0);
    assert_eq!(s.failed(), Some(first));
    // a good one, and the stop after it, do not wipe it out
    tick(&mut s, 600, good, 250.0, 9.0, 0.0);
    tick(&mut s, 100, good, 900.0, 13.0, 2.0);
    tick(&mut s, 5000, good, 900.0, 13.0, 3.0);
    tick(&mut s, REST_MS, still, 0.0, 12.0, 0.0);
    assert_eq!(s.failed(), Some(first));
    // it fires up and dies
    tick(&mut s, 600, good, 250.0, 9.0, 0.0);
    tick(&mut s, 900, good, 800.0, 13.0, 0.9);
    tick(&mut s, REST_MS, still, 0.0, 12.0, 0.0);
    let a = s.failed().unwrap();
    assert_eq!((a.ran, a.closest, a.most_rpm), (true, good, 800.0));
}

#[test]
fn counters_are_taken_from_when_the_crank_began_to_turn() {
    let mut s = Starts::default();
    let c = |sync_losses, cam_misplaced| Counts { sync_losses, cam_misplaced };
    let rest = |s: &mut Starts, c| for _ in 0..REST_MS { s.on_tick(&Status::default(), &Facts::default(), c, 0); };
    rest(&mut s, c(7, 3));
    assert!(!s.cam_misplaced(c(7, 3)) && s.cam_misplaced(c(7, 4)));
    for _ in 0..600 { s.on_tick(&at(Sync::Crank, None, None), &Facts::default(), c(9, 3), 0); }
    rest(&mut s, c(9, 3));
    assert_eq!(s.failed().unwrap().sync_losses, 2);
}

/// Some cylinders cut, and the walls enough for the rest: the cut is not what keeps the fuel away.
#[test]
fn a_cut_of_some_is_not_the_reason_for_all() {
    assert_eq!(given(Plan { inj_ticks: 0, ..GOOD }, |e| e.cut = 0b0111).1, Some(Why::WetWalls));
}

/// The start was good. That it stalled later is another matter, and running down is no new start.
#[test]
fn a_stall_is_no_failed_start() {
    let mut s = Starts::default();
    let good = at(Sync::Cycle, None, None);
    tick(&mut s, 600, good, 250.0, 9.0, 0.0);
    tick(&mut s, 100, good, 900.0, 13.0, 3.0);
    tick(&mut s, 900, good, 100.0, 12.0, 0.0);
    tick(&mut s, REST_MS, Status::default(), 0.0, 12.0, 0.0);
    assert_eq!(s.failed(), None);
}

#[test]
fn a_few_missing_teeth_do_not_end_a_start() {
    let mut s = Starts::default();
    let near = at(Sync::Crank, Some(Why::NoCam), Some(Why::NoCam));
    for _ in 0..3 {
        tick(&mut s, 300, near, 200.0, 9.0, 0.0);
        tick(&mut s, REST_MS - 1, Status::default(), 0.0, 9.0, 0.0);
        assert_eq!(s.failed(), None);
    }
    tick(&mut s, 1, Status::default(), 0.0, 9.0, 0.0);
    assert_eq!(s.failed().map(|a| a.ms), Some(900), "one start, and only the time with teeth");
}
