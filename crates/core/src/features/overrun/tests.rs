use super::*;
use crate::{request::Id, sensors::Readings};

const SETTINGS: Settings = Settings {
    back_rpm: Curve { x: [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0], y: [9000.0, 9000.0, 9000.0, 2000.0, 1700.0, 1500.0, 1400.0, 1400.0] },
    margin_rpm: 300.0, delay_s: 0.3, after_start_s: 5.0 };

/// Warm, long after the start, foot off.
fn at(rpm: f32) -> Facts {
    Facts { state: EngineState::Running, readings: Readings { rpm, clt_c: 90.0, ..Readings::default() }, foot_off: true, running_s: 60.0, ..Facts::default() }
}

/// The same facts for this long, each time with the decision that the last answer led to.
fn hold(o: &mut Overrun, f: Facts, ms: u32) -> bool { hold_after(o, f, Decision::default(), ms) }

fn hold_after(o: &mut Overrun, f: Facts, mut last: Decision, ms: u32) -> bool {
    for _ in 0..ms { last.no_fuel_by = o.ask(&f, &last).no_fuel.then_some(Id(0)); }
    last.no_fuel_by.is_some()
}

fn cutting() -> Overrun {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert!(hold(&mut o, at(3000.0), 1000));
    o
}

#[test]
fn shuts_the_fuel_off_a_while_after_the_foot_is_off() {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert!(!hold(&mut o, at(3000.0), 290));
    assert!(hold(&mut o, at(3000.0), 20));
}

#[test]
fn a_foot_on_the_pedal_brings_it_back_at_once_and_starts_the_wait_again() {
    let mut o = cutting();
    assert!(!hold(&mut o, Facts { foot_off: false, ..at(3000.0) }, 1));
    assert!(!hold(&mut o, at(3000.0), 290));
}

#[test]
fn waits_until_the_drivers_torque_has_gone() {
    let mut o = Overrun::new(SETTINGS).unwrap();
    assert!(!hold_after(&mut o, at(3000.0), Decision { torque_pct: 30.0, at_least_pct: 10.0, ..Decision::default() }, 1000));
}

#[test]
fn needs_more_speed_to_begin_than_to_go_on() {
    assert!(!hold(&mut Overrun::new(SETTINGS).unwrap(), at(1600.0), 1000));
    assert!(hold(&mut cutting(), at(1600.0), 1000));
    assert!(!hold(&mut cutting(), at(1390.0), 1));
}

/// The first new torque comes two turns after the decision: at 2000 rpm, 60 ms.
#[test]
fn brings_the_fuel_back_early_when_the_speed_falls_fast() {
    let falling = |rpm_per_s: f32| Facts { rpm_per_s, ..at(2000.0) };
    assert!(hold(&mut cutting(), falling(-9000.0), 1));
    assert!(!hold(&mut cutting(), falling(-11000.0), 1));
}

#[test]
fn leaves_a_cold_an_idling_and_a_just_started_engine_alone() {
    for f in [Facts { readings: Readings { clt_c: 0.0, ..at(3000.0).readings }, ..at(3000.0) }, at(800.0), Facts { running_s: 4.0, ..at(3000.0) },
        Facts { state: EngineState::Cranking, ..at(3000.0) }] {
        assert!(!hold(&mut Overrun::new(SETTINGS).unwrap(), f, 1000), "{f:?}");
    }
}

#[test]
fn refuses_settings_that_make_no_sense() {
    let mut low = SETTINGS;
    low.back_rpm.y[7] = 100.0;
    for s in [low, Settings { margin_rpm: 0.0, ..SETTINGS }, Settings { delay_s: f32::NAN, ..SETTINGS }, Settings { after_start_s: -1.0, ..SETTINGS }] {
        assert!(Overrun::new(s).is_err(), "{s:?}");
    }
}
