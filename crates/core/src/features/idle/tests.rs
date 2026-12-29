use super::*;
use crate::sensors::Readings;

const CLT: [f32; 8] = [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0];

fn idle() -> Idle {
    Idle::new(Settings { target_rpm: Curve { x: CLT, y: [1300.0, 1300.0, 1200.0, 1050.0, 950.0, 850.0, 800.0, 800.0] }, torque_pct: Curve { x: CLT, y: [20.0; 8] },
        start_pct: 10.0, start_s: 4.0, reserve_pct: 2.0, p: 0.02, i: 0.01, most_trim_pct: 5.0, learn_within_rpm: 300.0, lead_s: 0.2 }).unwrap()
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
    assert_eq!(hold(&mut idle(), at(800.0), 5000), Request { at_least_pct: 20.0, reserve_pct: 2.0, ..Request::NOTHING });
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
    for ms in 0..500 { i.ask(&at(1300.0 - ms as f32), &Decision::default()); }
    assert!(i.trim_pct.abs() < 0.05, "falling through the target: {}", i.trim_pct);
    (i.past_rpm, i.trim_pct) = (None, 0.0);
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
    let flare = hold(&mut i, Facts { running_s: 0.4, ..at(1600.0) }, 1);
    assert_eq!(flare.at_least_pct, 0.0);
    close(flare.reserve_pct, LEAST_CHARGE * 20.0);
}

#[test]
fn leaves_a_driven_engine_alone() {
    assert_eq!(hold(&mut idle(), Facts { foot_off: false, ..at(800.0) }, 100), Request { at_least_pct: 20.0, ..Request::NOTHING });
}

/// The same torque at every speed would be more air the faster it turns: the engine would run away with itself, or sink
/// under a load while the throttle closed.
#[test]
fn a_coasting_engine_gets_a_charge_that_still_burns_and_is_braked_by_the_spark() {
    let r = hold(&mut idle(), at(4000.0), 100);
    assert_eq!(r.at_least_pct, 0.0);
    close(r.reserve_pct, LEAST_CHARGE * 20.0);
    // a little fast: between the two
    let r = hold(&mut idle(), at(1100.0), 1);
    close(r.at_least_pct, 20.0 * 8.0 / 11.0 - 6.0);
    close(r.at_least_pct + r.reserve_pct, LEAST_CHARGE * 20.0);
}

/// Up to a limit: the air brings fuel, which wets the walls. The spark takes away the torque that is not wanted.
#[test]
fn the_fuel_on_the_port_walls_gets_its_air() {
    let r = hold(&mut idle(), Facts { wet_pct: 55.0, ..at(1100.0) }, 1);
    close(r.at_least_pct + r.reserve_pct, 40.0);
    close(r.at_least_pct, 20.0 * 8.0 / 11.0 - 6.0);
    let r = hold(&mut idle(), Facts { wet_pct: 25.0, ..at(1100.0) }, 1);
    close(r.at_least_pct + r.reserve_pct, 25.0);
}

/// The manifold takes its time to fill: the air has to be on its way before the speed is there.
#[test]
fn acts_on_the_speed_the_engine_is_heading_for() {
    let heading = |per_ms: f32| {
        let mut i = idle();
        (0..1000).fold(Request::NOTHING, |_, ms| i.ask(&at(900.0 + per_ms * (999 - ms) as f32), &Decision::default())).at_least_pct
    };
    // falling by 500 rpm per second it will be at 800 when the air arrives
    // (give or take the little that is learned on the way)
    assert!((heading(0.5) - 20.0).abs() < 0.2, "{}", heading(0.5));
    assert!(heading(-0.5) < heading(0.0) && heading(0.0) < heading(0.5));
}

#[test]
fn a_start_is_not_taken_for_a_rising_speed() {
    let mut i = idle();
    hold(&mut i, Facts { state: EngineState::Cranking, running_s: 0.0, ..at(200.0) }, 1000);
    hold(&mut i, Facts { state: EngineState::Stopped, running_s: 0.0, ..at(0.0) }, 10);
    let first = hold(&mut i, at(800.0), 1);
    close(first.at_least_pct, 20.0);
}
