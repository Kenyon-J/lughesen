use super::*;
use crate::sensors::Readings;

const CLT: [f32; 8] = [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0];

fn idle() -> Idle {
    Idle::new(Settings { target_rpm: Curve { x: CLT, y: [1300.0, 1300.0, 1200.0, 1050.0, 950.0, 850.0, 800.0, 800.0] }, torque_pct: Curve { x: CLT, y: [20.0; 8] },
        start_pct: Curve { x: CLT, y: [10.0; 8] }, start_s: 4.0, reserve_pct: 2.0, p: 0.02, i: 0.01, most_trim_pct: 5.0, learn_within_rpm: 300.0, learn_after_s: 3.0, lead_s: 0.2, least_charge: 0.8 })
}

/// Warm, long after the start, foot off.
fn at(rpm: f32) -> Facts {
    Facts { state: EngineState::Running, readings: Readings { rpm, clt_c: 90.0, ..Readings::default() }, foot_off: true, running_s: 60.0, ..Facts::default() }
}

fn hold(i: &mut Idle, f: Facts, ms: u32) -> Request { hold_while(i, f, &Decision::default(), ms) }

fn hold_while(i: &mut Idle, f: Facts, last: &Decision, ms: u32) -> Request {
    (0..ms).fold(Request::NOTHING, |_, _| i.ask(&f, last))
}

fn close(a: f32, b: f32) { assert!((a - b).abs() < 0.02, "{a} against {b}"); }

#[test]
fn asks_for_more_when_slow_and_less_when_fast() {
    assert_eq!(hold(&mut idle(), at(800.0), 5000), Request { at_least_pct: 20.0, reserve_pct: 2.0, air_at_least_pct: 16.0, ..Request::NOTHING });
    close(hold(&mut idle(), at(700.0), 1).at_least_pct, 20.0 * 8.0 / 7.0 + 2.0);
    close(hold(&mut idle(), at(900.0), 1).at_least_pct, 20.0 * 8.0 / 9.0 - 2.0);
}

#[test]
fn learns_what_holds_the_speed_within_bounds() {
    let mut i = idle();
    close(hold(&mut i, at(700.0), 1000).at_least_pct, 21.0 * 8.0 / 7.0 + 2.0);
    close(hold(&mut i, at(800.0), 1000).at_least_pct, 21.0);
    hold(&mut i, at(700.0), 60_000);
    close(hold(&mut i, at(800.0), 1000).at_least_pct, 25.0);
}

/// However far off it is: nothing else would bring it back.
#[test]
fn learns_from_a_steady_speed_well_above_the_target() {
    let mut i = idle();
    hold(&mut i, at(1000.0), 1000);
    close(i.trim_pct, -2.0);
}

#[test]
fn learns_nothing_from_a_flare_a_start_or_the_driver() {
    let mut i = idle();
    for ms in 0..500 { i.ask(&Facts { rpm_per_s: -1000.0, ..at(1300.0 - ms as f32) }, &Decision::default()); }
    assert!(i.trim_pct.abs() < 0.05, "falling through the target: {}", i.trim_pct);
    i.trim_pct = 0.0;
    hold(&mut i, at(2000.0), 5000);
    hold(&mut i, Facts { running_s: 1.0, ..at(700.0) }, 5000);
    hold(&mut i, Facts { foot_off: false, ..at(700.0) }, 5000);
    // the pedal is up, but the driver's torque has not yet gone
    hold_while(&mut i, at(700.0), &Decision { torque_pct: 40.0, at_least_pct: 22.0, ..Decision::default() }, 5000);
    assert_eq!(i.trim_pct, 0.0);
}

#[test]
fn starts_with_more_and_catches_the_flare() {
    let mut i = idle();
    assert_eq!(hold(&mut i, Facts { state: EngineState::Cranking, running_s: 0.0, ..at(200.0) }, 1), Request { at_least_pct: 60.0, ..Request::NOTHING }, "never more than twice");
    assert_eq!(hold(&mut i, Facts { running_s: 0.4, ..at(1600.0) }, 1).at_least_pct, 0.0, "the flare");
}

#[test]
fn leaves_a_driven_engine_alone() {
    assert_eq!(hold(&mut idle(), Facts { foot_off: false, ..at(800.0) }, 100), Request { at_least_pct: 20.0, air_at_least_pct: 16.0, ..Request::NOTHING });
}

/// The same torque at every speed would be more air the faster it turns: the engine would run away with itself, or sink
/// under a load while the throttle closed.
#[test]
fn a_coasting_engine_is_asked_for_no_torque() {
    assert_eq!(hold(&mut idle(), at(4000.0), 100), Request { reserve_pct: 2.0, air_at_least_pct: 16.0, ..Request::NOTHING });
    // a little fast: between the two
    close(hold(&mut idle(), at(1100.0), 1).at_least_pct, 20.0 * 8.0 / 11.0 - 6.0);
}

/// The least air can hold an engine without much friction far above its target. Its speed must teach idle something then, or it
/// stays there for good.
#[test]
fn an_engine_held_up_by_the_least_air_comes_down_in_the_end() {
    let by_air = Decision { air_by: Some(crate::request::Id(0)), ..Decision::default() };
    let mut i = idle();
    hold_while(&mut i, at(1400.0), &by_air, 2900);
    close(i.trim_pct, 0.0);
    hold_while(&mut i, at(1400.0), &by_air, 600);
    assert!(i.trim_pct < -1.0, "{}", i.trim_pct);
}

/// A car that slows down in gear passes through these speeds too.
#[test]
fn a_moment_far_above_the_target_teaches_nothing() {
    let by_air = Decision { air_by: Some(crate::request::Id(0)), ..Decision::default() };
    let mut i = idle();
    for _ in 0..5 {
        hold_while(&mut i, at(1400.0), &by_air, 2000);
        hold_while(&mut i, Facts { foot_off: false, ..at(1400.0) }, &by_air, 100);
        hold_while(&mut i, at(1400.0), &by_air, 2000);
        hold_while(&mut i, at(1400.0), &Decision { cut_by: Some(crate::request::Id(0)), ..by_air }, 100);
    }
    hold(&mut i, at(1400.0), 60_000);
    close(i.trim_pct, 0.0);
}

/// It goes down with the torque that is learned: an engine that needs little must still be able to slow down to idle.
#[test]
fn the_least_charge_follows_what_was_learned() {
    let mut i = idle();
    hold(&mut i, at(1000.0), 60_000);
    close(hold(&mut i, at(4000.0), 1).air_at_least_pct, 0.8 * 15.0);
}

/// The manifold takes its time to fill: the air has to be on its way before the speed is there.
#[test]
fn acts_on_the_speed_the_engine_is_heading_for() {
    let heading = |rpm_per_s: f32| hold(&mut idle(), Facts { rpm_per_s, ..at(900.0) }, 1).at_least_pct;
    // falling by 500 rpm per second it will be at 800 when the air arrives
    close(heading(-500.0), 20.0);
    assert!(heading(500.0) < heading(0.0) && heading(0.0) < heading(-500.0));
}

/// An engine without fuel slows down however well its idle is set.
#[test]
fn learns_nothing_while_the_fuel_is_off() {
    let mut i = idle();
    hold_while(&mut i, at(900.0), &Decision { cut_by: Some(crate::request::Id(0)), ..Decision::default() }, 5000);
    assert_eq!(i.trim_pct, 0.0);
}

/// A warm engine catches with less than a cold one.
#[test]
fn the_extra_for_a_start_goes_by_the_coolant() {
    let mut i = idle();
    i.s.start_pct.y[7] = 2.0;
    let mut ask = |clt_c| i.ask(&Facts { state: EngineState::Cranking, readings: Readings { clt_c, rpm: 200.0, ..Readings::default() }, ..Facts::default() }, &Decision::default()).at_least_pct;
    // twice the torque, because the speed is far below the target
    assert_eq!((ask(-40.0), ask(90.0)), (60.0, 44.0));
}

/// Learning that has come to its end is a sign of an air leak or a wrong table, and nobody would see it in the speed.
#[test]
fn shows_when_it_may_learn_no_more() {
    let shown = |i: &Idle| { let mut v = vec![]; i.show(&mut |x| v.push(x)); v };
    let mut i = idle();
    hold(&mut i, at(700.0), 1000);
    assert_eq!((shown(&i)[0], shown(&i)[2]), (800.0, 0.0));
    close(shown(&i)[1], 1.0);
    for (rpm, trim) in [(700.0, 5.0), (900.0, -5.0)] {
        hold(&mut i, at(rpm), 60_000);
        assert_eq!(shown(&i), [800.0, trim, 1.0]);
    }
}
