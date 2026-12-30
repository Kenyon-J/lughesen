use super::*;
use crate::sensors::Readings;

const SETTINGS: Settings = Settings {
    back_rpm: Curve { x: [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0], y: [9000.0, 9000.0, 9000.0, 2000.0, 1700.0, 1500.0, 1400.0, 1400.0] },
    margin_rpm: 300.0, within_rpm: 250.0, delay_s: 0.3, after_start_s: 5.0, coasting_s: 0.8, pressed_s: 0.2 };

/// Warm, long after the start, foot off.
fn at(rpm: f32) -> Facts {
    Facts { state: EngineState::Running, readings: Readings { rpm, clt_c: 90.0, ..Readings::default() }, foot_off: true, running_s: 60.0, ..Facts::default() }
}

/// The same facts for this long, and the cut they lead to.
fn hold(o: &mut Overrun, f: Facts, ms: u32) -> f32 { hold_after(o, f, Decision::default(), ms) }

fn hold_after(o: &mut Overrun, f: Facts, last: Decision, ms: u32) -> f32 {
    (0..ms).fold(0.0, |_, _| o.ask(&f, &last).cut)
}

fn cutting() -> Overrun {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert_eq!(hold(&mut o, at(3000.0), 2000), 1.0);
    o
}

fn near(a: f32, b: f32) -> bool { (a - b).abs() < 0.01 }

#[test]
fn shuts_the_fuel_off_a_while_after_the_foot_is_off() {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert_eq!(hold(&mut o, at(3000.0), 290), 0.0);
    assert_eq!(hold(&mut o, at(3000.0), 20), 1.0, "all at once: ports too wet already must get no more");
}

#[test]
fn a_foot_on_the_pedal_brings_it_back_quickly_and_starts_the_wait_again() {
    let (mut o, pressed) = (cutting(), Facts { foot_off: false, ..at(3000.0) });
    assert!(near(hold(&mut o, pressed, 100), 0.5));
    assert!(near(hold(&mut o, at(3000.0), 200), 0.25), "on its way back, no longer in a hurry");
    assert_eq!(hold(&mut o, pressed, 60), 0.0);
    assert_eq!(hold(&mut o, at(3000.0), 290), 0.0);
}

/// By the clock while the speed falls slowly, as in gear.
#[test]
fn coasting_brings_it_back_slowly() {
    let mut o = cutting();
    assert!(near(hold(&mut o, at(1399.0), 400), 0.5));
    assert_eq!(hold(&mut o, at(1399.0), 410), 0.0);
}

/// By the speed when that is sooner: all of it is back before idle has to catch the engine.
#[test]
fn a_falling_engine_gets_it_back_at_once() {
    assert!(near(hold(&mut cutting(), at(1275.0), 1), 0.5));
    assert_eq!(hold(&mut cutting(), at(1150.0), 1), 0.0);
}

/// Without a crank position there is no one to cut: a restart begins with all its fuel.
#[test]
fn a_stopped_engine_has_no_cut() {
    assert_eq!(hold(&mut cutting(), Facts { state: EngineState::Stopped, ..at(3000.0) }, 1), 0.0);
}

#[test]
fn waits_until_the_drivers_torque_has_gone() {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert_eq!(hold_after(&mut o, at(3000.0), Decision { torque_pct: 30.0, at_least_pct: 10.0, ..Decision::default() }, 1000), 0.0);
}

#[test]
fn needs_more_speed_to_begin_than_to_go_on() {
    assert_eq!(hold(&mut Overrun::new(SETTINGS).unwrap(), at(1600.0), 1000), 0.0);
    assert_eq!(hold(&mut cutting(), at(1600.0), 1000), 1.0);
    assert!(hold(&mut cutting(), at(1390.0), 1) < 1.0);
}

/// The first new torque comes two turns after the decision: at 2000 rpm, 60 ms.
#[test]
fn brings_the_fuel_back_early_when_the_speed_falls_fast() {
    let falling = |rpm_per_s: f32| Facts { rpm_per_s, ..at(2000.0) };
    assert_eq!(hold(&mut cutting(), falling(-9000.0), 1), 1.0);
    assert!(hold(&mut cutting(), falling(-11000.0), 1) < 1.0);
    assert_eq!(hold(&mut cutting(), falling(-15000.0), 1), 0.0);
}

#[test]
fn leaves_a_cold_an_idling_and_a_just_started_engine_alone() {
    for f in [Facts { readings: Readings { clt_c: 0.0, ..at(3000.0).readings }, ..at(3000.0) }, at(800.0), Facts { running_s: 4.0, ..at(3000.0) },
        Facts { state: EngineState::Cranking, ..at(3000.0) }] {
        assert_eq!(hold(&mut Overrun::new(SETTINGS).unwrap(), f, 1000), 0.0, "{f:?}");
    }
}

#[test]
fn refuses_settings_that_make_no_sense() {
    let mut low = SETTINGS;
    low.back_rpm.y[7] = 100.0;
    for s in [low, Settings { margin_rpm: 0.0, ..SETTINGS }, Settings { delay_s: f32::NAN, ..SETTINGS }, Settings { after_start_s: -1.0, ..SETTINGS },
        Settings { within_rpm: 0.0, ..SETTINGS }, Settings { coasting_s: 0.0, ..SETTINGS }, Settings { pressed_s: f32::NAN, ..SETTINGS }] {
        assert!(Overrun::new(s).is_err(), "{s:?}");
    }
}
