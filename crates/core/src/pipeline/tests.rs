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

/// Without a pedal the foot always seems to be off, and the fuel would go in the middle of a drive.
#[test]
fn a_cable_throttle_gets_no_overrun_cut() {
    use crate::{features::overrun, table::Curve, wires::Wires};
    let x = core::array::from_fn(|i| i as f32 * 10.0);
    let overrun = Some(overrun::Settings { back_rpm: Curve { x, y: [1500.0; 8] }, margin_rpm: 300.0, within_rpm: 250.0, delay_s: 0.3, after_start_s: 5.0, coasting_s: 0.8, pressed_s: 0.2 });
    let build = |features| {
        let mut wires = Wires::default();
        Pipeline::new(PipelineConfig { sensors: crate::sensors::tests::cfg(), calibration: crate::control::tests::cal(), features, throttle: None, kept: None, kick_every: 5 },
            wires.split().control).err()
    };
    assert_eq!(build(features::Settings::default()), None);
    assert_eq!(build(features::Settings { overrun, ..Default::default() }), Some("overrun fuel cut without a pedal"));
}

/// Key on, key off, and never a start: what was known of the engine is not lost.
#[test]
fn keeps_what_it_was_given_until_the_engine_turns() {
    let kept = Some(AtShutOff { air_c: 25.0, sensor_c: 30.0, injector_c: 48.0, clock_s: None });
    let calibration = Calibration { heat: Some(crate::heat::tests::cal()), ..crate::control::tests::cal() };
    let mut wires = crate::wires::Wires::default();
    let p = Pipeline::new(PipelineConfig { sensors: crate::sensors::tests::cfg(), calibration, features: features::Settings::default(), throttle: None, kept, kick_every: 5 },
        wires.split().control).unwrap();
    assert_eq!(p.at_shut_off(), kept);
}
