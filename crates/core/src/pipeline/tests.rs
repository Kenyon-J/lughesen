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

#[test]
fn limits_hold_whatever_was_decided() {
    use EngineState::*;
    let spark = |spark_btdc, state, was| limit(&Decision { spark_btdc, ..Decision::default() }, &Facts { state, ..Facts::default() }, was);
    assert_eq!(spark(20.0, Running, 20.0), 20.0);
    assert_eq!(spark(90.0, Running, 45.0), 45.0);
    assert_eq!(spark(f32::NEG_INFINITY, Running, 20.0), -10.0, "later at once");
    assert_eq!(spark(20.0, Running, 8.0), 8.5, "earlier only in steps");
    assert_eq!(spark(8.0, Cranking, 0.0), 8.0);
    assert!(spark(f32::NAN, Running, 20.0).is_nan(), "left for the plan to refuse");
}
