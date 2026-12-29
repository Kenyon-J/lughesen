use lughesen_board::Level;
use lughesen_hal::*;
use lughesen_sim::{
    boardfile::Board,
    model::PlantInfo,
    config::RunConfig,
    runner::run_one,
    stub_fw::{StubConfig, StubFirmware},
};
use std::path::{Path, PathBuf};

fn examples() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).join("examples") }

fn out_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("lughesen-sim-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn stub(b: &Board, p: &PlantInfo) -> StubFirmware { StubFirmware::new(StubConfig::for_plant(p), b) }

fn cfg() -> RunConfig { RunConfig::load(&examples().join("v8_6000.toml")).unwrap() }

#[test]
fn v8_runs_clean_and_detects_the_injected_fault() {
    let out = out_dir("clean");
    let s = run_one(&cfg(), &examples(), &out, &stub).unwrap();
    for c in &s.checks {
        assert!(c.passed, "{} failed: {:?}", c.name, c.detail);
    }
    let cycles = std::fs::read_to_string(out.join("cycles.csv")).unwrap();
    let sparks = cycles.lines().filter(|l| l.contains(",spark,")).count();
    assert!(sparks > 750, "{sparks} sparks"); // ~ (2 s - sync) * 50 cycles/s * 8
    for f in ["events.csv", "checks.json", "summary.txt", "run.toml"] {
        assert!(out.join(f).exists(), "{f}");
    }
}

#[test]
fn same_seed_gives_identical_data() {
    let mut c = cfg();
    c.duration = "0.3s".into();
    c.hal.latency_jitter = "300ns".into();
    let (a, b) = (out_dir("det-a"), out_dir("det-b"));
    run_one(&c, &examples(), &a, &stub).unwrap();
    run_one(&c, &examples(), &b, &stub).unwrap();
    for f in ["events.csv", "cycles.csv", "checks.json"] {
        assert_eq!(std::fs::read(a.join(f)).unwrap(), std::fs::read(b.join(f)).unwrap(), "{f} differs");
    }
}

/// Firmware that opens the output gate before putting the ignition commands at idle.
struct EnableFirst(StubFirmware);

impl<H: Hal> Firmware<H> for EnableFirst {
    fn init(&mut self, hal: &mut H) {
        let oe = OutputId::find("OUT_ENABLE").unwrap();
        hal.set_now(oe, Level::High);
    }
    fn on_input_edge(&mut self, h: &mut H, i: InputId, at: Ticks, l: Level) { self.0.on_input_edge(h, i, at, l) }
    fn on_compare(&mut self, h: &mut H, s: Slot) { self.0.on_compare(h, s) }
    fn on_tick(&mut self, h: &mut H) { self.0.on_tick(h) }
    fn on_readback(&mut self, h: &mut H, b: u32) { self.0.on_readback(h, b) }
}

#[test]
fn enabling_outputs_before_idling_ignition_is_caught() {
    let mut c = cfg();
    c.duration = "0.1s".into();
    c.fault.clear();
    let s = run_one(&c, &examples(), &out_dir("bad-init"), &|b: &Board, p: &PlantInfo| EnableFirst(stub(b, p))).unwrap();
    let idle = s.checks.iter().find(|c| c.name == "idle_level_at_gate_open").unwrap();
    assert!(!idle.passed);
    assert!(!s.passed);
}
