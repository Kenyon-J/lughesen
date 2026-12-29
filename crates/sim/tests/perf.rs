use lughesen_sim::{boardfile::Board, model::PlantInfo, config::RunConfig, runner::run_one, stub_fw::{StubConfig, StubFirmware}};
use std::path::Path;

#[test]
#[ignore = "speed target; run with: cargo test --release -p lughesen-sim --test perf -- --ignored"]
fn ten_thousand_v8_cycles_at_least_50x_real_time() {
    let ex = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut c = RunConfig::load(&ex.join("v8_6000.toml")).unwrap();
    c.duration = "200s".into(); // 10 000 cycles at 6000 rpm
    let out = std::env::temp_dir().join(format!("lughesen-sim-perf-{}", std::process::id()));
    let s = run_one(&c, &ex, &out, &|b: &Board, p: &PlantInfo| StubFirmware::new(StubConfig::for_plant(p), b)).unwrap();
    assert!(s.passed, "{:?}", s.checks);
    let speed = s.sim_seconds / s.wall_seconds;
    println!("{speed:.0}x real time, {} events", s.events);
    assert!(speed >= 50.0, "{speed:.1}x");
    let _ = std::fs::remove_dir_all(out);
}
