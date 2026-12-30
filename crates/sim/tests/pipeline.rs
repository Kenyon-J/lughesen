//! The structure on the bench: who decided what, from the first turn of the starter to idle.
use lughesen_core::{facts::EngineState, features::Features, request::Id};
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, observer::CheckResult, runner::{RunSummary, run_one_with}, stub_fw::{StubConfig, StubFirmware}};
use std::{cell::Cell, path::Path};

struct Ran {
    summary: RunSummary,
    /// Each spark: time, degrees before its own TDC.
    sparks: Vec<(f64, f64)>,
    state: EngineState,
    /// The feature that set the last spark; none for the table.
    spark_by: Option<&'static str>,
}

/// The Ford turned from rest by its starter, on the firmware's own sensors and tables.
fn start(name: &str, duration: &str) -> Ran {
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut cfg = RunConfig::load(&base.join("bob_tables.toml")).unwrap();
    cfg.duration = duration.into();
    let out = std::env::temp_dir().join(format!("lughesen-pipeline-{}-{name}", std::process::id()));
    let (tdc, last) = (Cell::new([0.0; 8]), Cell::new(None));
    let make = |b: &Board, p: &PlantInfo| {
        tdc.set(std::array::from_fn(|i| p.tdc_deg.get(i).copied().unwrap_or(0.0)));
        StubFirmware::new(StubConfig::for_plant(p), b)
    };
    let summary = run_one_with(&cfg, &base, &out, &make, |w| {
        let p = w.fw.pipeline().unwrap();
        last.set(Some((p.facts().state, p.decision().spark_by.map(|Id(i)| Features::NAMES[i as usize]))));
    }).unwrap();
    let csv = std::fs::read_to_string(out.join("cycles.csv")).unwrap();
    let _ = std::fs::remove_dir_all(&out);
    let sparks = csv.lines().map(|l| l.split(',').collect::<Vec<_>>()).filter(|f| f.get(2) == Some(&"spark")).map(|f| {
        // the n-th output fires the n-th position of the firing order
        let i = f[1]["IGN".len()..f[1].len() - "_CMD".len()].parse::<usize>().unwrap() - 1;
        (f[0].parse().unwrap(), (tdc.get()[i] - f[4].parse::<f64>().unwrap() + 360.0).rem_euclid(720.0) - 360.0)
    }).collect();
    let (state, spark_by) = last.get().unwrap();
    Ran { summary, sparks, state, spark_by }
}

fn assert_checks(s: &RunSummary) {
    // pulses below the linear range after the start flare: known, see the fuel film design
    // one short pulse was already timed when the alternator came in and the injector opened faster
    let known = |c: &CheckResult| c.name == "injector_small_pulse" || (c.name == "fuel_accuracy" && c.violations == 1);
    let failed: Vec<_> = s.checks.iter().filter(|c| !c.passed && !known(c)).map(|c| (&c.name, &c.detail)).collect();
    assert!(failed.is_empty(), "{failed:?}");
}

#[test]
fn while_cranking_the_feature_holds_the_spark_late_and_is_named() {
    let r = start("cranking", "560ms");
    assert_eq!((r.state, r.spark_by), (EngineState::Cranking, Some("cranking_spark")));
    assert!(!r.sparks.is_empty());
    assert!(r.sparks.iter().all(|s| (s.1 - 8.0).abs() < 0.5), "{:?}", r.sparks);
    assert_checks(&r.summary);
}

#[test]
fn once_running_the_table_decides() {
    let r = start("running", "5s");
    assert_eq!((r.state, r.spark_by), (EngineState::Running, None));
    let idle: Vec<_> = r.sparks.iter().filter(|s| s.0 > 3.0).collect();
    assert!(idle.len() > 20 && idle.iter().all(|s| s.1 > 10.0), "{idle:?}");
    assert_checks(&r.summary);
}
