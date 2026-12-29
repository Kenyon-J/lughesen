use super::{*, Stage::*};

fn complete(stages: &[Stage]) -> bool {
    let mut f = Flow::default();
    for s in stages { f.pass(*s); }
    f.complete()
}

#[test]
fn flow_accepts_only_every_stage_once_in_order() {
    assert!(complete(&[Sense, Judge, Ask, Decide, Limit, Act]));
    assert!(!complete(&[]));
    assert!(!complete(&[Sense, Judge, Ask, Decide, Act]));
    assert!(!complete(&[Sense, Judge, Ask, Decide, Limit]));
    assert!(!complete(&[Sense, Ask, Judge, Decide, Limit, Act]));
    assert!(!complete(&[Sense, Judge, Ask, Decide, Limit, Act, Act]));
}

fn judged(states: &[(f32, bool)]) -> EngineState {
    states.iter().fold(EngineState::Stopped, |was, &(rpm, phased)| judge(was, Position { rpm, phased, ..Position::default() }).state)
}

#[test]
fn the_engine_state_follows_speed_and_position() {
    use EngineState::*;
    assert_eq!(judged(&[(200.0, true)]), Cranking);
    assert_eq!(judged(&[(200.0, true), (600.0, true)]), Running);
    assert_eq!(judged(&[(200.0, true), (600.0, true), (400.0, true)]), Running, "a dip is not a start");
    assert_eq!(judged(&[(400.0, true)]), Cranking);
    assert_eq!(judged(&[(600.0, true), (250.0, true)]), Cranking);
    assert_eq!(judged(&[(600.0, true), (600.0, false)]), Stopped);
}

#[test]
fn limits_hold_whatever_was_decided() {
    let plan = |spark_btdc, state| limit(Decision { spark_btdc, spark_by: None }, &Facts { state, rpm: 1000.0 }, 3000);
    assert_eq!(plan(20.0, EngineState::Running), Plan { advance_deg: 20.0, dwell_ticks: 3000, ..Plan::default() });
    assert_eq!(plan(90.0, EngineState::Running).advance_deg, 45.0);
    assert_eq!(plan(f32::NEG_INFINITY, EngineState::Running).advance_deg, -10.0);
    assert_eq!(plan(f32::NAN, EngineState::Running).dwell_ticks, 0, "no spark rather than one at an unknown angle");
    assert_eq!(plan(20.0, EngineState::Stopped).dwell_ticks, 0);
}
