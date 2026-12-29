//! The firmware skeleton on the bench: teeth in at the connector, one coil command out, through every layer.
use lughesen_core::{features::Features, request::Id};
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::{RunSummary, run_one_with}, skeleton_fw::SkeletonFirmware};
use std::{cell::Cell, path::Path};

struct Ran {
    summary: RunSummary,
    /// Where each spark came, degrees before TDC.
    btdc: Vec<f64>,
    /// The feature that set the last spark; none for the table.
    spark_by: Option<&'static str>,
}

fn run(name: &str, text: &str) -> Ran {
    let out = std::env::temp_dir().join(format!("lughesen-skeleton-{}-{name}", std::process::id()));
    let cfg = RunConfig::parse(&format!("seed = 1\nboard = \"boards/generic.toml\"\n{text}"), name).unwrap();
    let (tdc, spark_by) = (Cell::new(0.0), Cell::new(None));
    let make = |_: &Board, p: &PlantInfo| { tdc.set(p.tdc_deg[0]); SkeletonFirmware::new(p, 0.0) };
    let summary = run_one_with(&cfg, Path::new(env!("CARGO_MANIFEST_DIR")), &out, &make, |w| {
        spark_by.set(w.fw.pipeline().unwrap().decision().spark_by.map(|Id(i)| Features::NAMES[i as usize]));
    }).unwrap();
    let csv = std::fs::read_to_string(out.join("cycles.csv")).unwrap();
    let _ = std::fs::remove_dir_all(&out);
    let delivered = csv.lines().map(|l| l.split(',').collect::<Vec<_>>()).filter(|f| f.get(2) == Some(&"spark"));
    let btdc = delivered.map(|f| (tdc.get() - f[4].parse::<f64>().unwrap() + 360.0).rem_euclid(720.0) - 360.0).collect();
    Ran { summary, btdc, spark_by: spark_by.get() }
}

fn assert_sparks(r: &Ran, at_least: usize, btdc: f64, tol: f64) {
    assert!(r.btdc.len() >= at_least, "{:?}", r.btdc);
    assert!(r.btdc.iter().all(|a| (a - btdc).abs() < tol), "{:?}", r.btdc);
}

fn assert_checks(s: &RunSummary) {
    let failed: Vec<_> = s.checks.iter().filter(|c| !c.passed).map(|c| (&c.name, &c.detail)).collect();
    assert!(failed.is_empty(), "{failed:?}");
}

#[test]
fn one_spark_from_the_table_when_running_and_from_the_feature_when_cranking() {
    for (rpm, btdc, by) in [(200, 10.0, Some("cranking_spark")), (3000, 20.0, None), (8000, 20.0, None)] {
        let r = run(&format!("wheel{rpm}"),
            &format!("duration = \"4s\"\n[wheel]\nrpm = {rpm}.0\nteeth = 36\nmissing = 1\ncam_angle_deg = 650.0\n"));
        assert_sparks(&r, rpm / 60, btdc, 0.05);
        assert_eq!(r.spark_by, by);
        assert_checks(&r.summary);
    }
}

/// Compression slows and speeds the crank within every turn here, unlike the wheel.
#[test]
fn an_engine_turned_from_rest_by_its_starter_is_sparked_at_the_cranking_angle() {
    let r = run("starter", "duration = \"3s\"\n[engine]\nfile = \"engines/ford_bob.toml\"\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 3.0\nload = { mode = \"free\" }\nstarter = true\n");
    println!("{:?}", r.btdc);
    assert_sparks(&r, 3, 10.0, 0.5);
    assert_eq!(r.spark_by, Some("cranking_spark"));
    assert_checks(&r.summary);
}
