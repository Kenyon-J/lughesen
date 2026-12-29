//! The firmware core's crank decoder and scheduler on the simulated engines, cranked from rest by the starter.
use lughesen_board::Level;
use lughesen_hal::{Firmware, InputId, Slot, SpiDev, Ticks};
use lughesen_sim::{boardfile::Board, config::RunConfig, hal_sim::SimHal, model::PlantInfo, runner::{run_one_with, RunSummary},
    stub_fw::{StubConfig, StubFirmware}};
use rayon::prelude::*;
use std::{cell::RefCell, path::{Path, PathBuf}, sync::atomic::{AtomicUsize, Ordering}};

fn crate_dir() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf() }

/// What the decoder did in a run.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    /// Decoded crank edges until the phase was known; none if it never was.
    edges_to_phase: Option<u32>,
    edges: u32,
    /// Edges handled with a position reported.
    positioned: u32,
    losses: u16,
    cam_misplaced: u16,
    peak_rpm: f32,
}

/// The stub, watched.
struct Watch { fw: StubFirmware, falling: bool, seen: Seen }

impl Firmware<SimHal> for Watch {
    fn init(&mut self, h: &mut SimHal) { self.fw.init(h) }
    fn on_input_edge(&mut self, h: &mut SimHal, i: InputId, at: Ticks, l: Level) {
        self.fw.on_input_edge(h, i, at, l);
        if Some(i) == InputId::find("TRIG_CRANK") && (l == Level::Low) == self.falling {
            let d = self.fw.decoder().unwrap();
            self.seen.edges += 1;
            if d.phased() {
                self.seen.positioned += 1;
                self.seen.edges_to_phase.get_or_insert(self.seen.edges);
            }
            (self.seen.losses, self.seen.cam_misplaced) = (d.counters().sync_losses, d.counters().cam_misplaced);
            self.seen.peak_rpm = self.seen.peak_rpm.max(d.rpm(100_000_000));
        }
    }
    fn on_compare(&mut self, h: &mut SimHal, s: Slot) { self.fw.on_compare(h, s) }
    fn on_tick(&mut self, h: &mut SimHal) { Firmware::<SimHal>::on_tick(&mut self.fw, h) }
    fn on_readback(&mut self, h: &mut SimHal, b: u32) { self.fw.on_readback(h, b) }
    fn on_spi_done(&mut self, h: &mut SimHal, d: SpiDev) { self.fw.on_spi_done(h, d) }
}

static N: AtomicUsize = AtomicUsize::new(0);

fn run(engine: &str, engine_extra: &str, top: &str, tail: &str) -> (Seen, RunSummary) {
    let text = format!("seed = 1\nboard = \"boards/generic.toml\"\nrecord_events = false\n{top}\n\
        [engine]\nfile = \"engines/{engine}.toml\"\nfuel_film = false\n{engine_extra}\n{tail}");
    let c = RunConfig::parse(&text, "decoder test").unwrap();
    let out = std::env::temp_dir().join(format!("lughesen-dec-{}-{}", std::process::id(), N.fetch_add(1, Ordering::SeqCst)));
    let seen = RefCell::new(Seen::default());
    let s = run_one_with(&c, &crate_dir(), &out, &|b: &Board, p: &PlantInfo| {
        let mut sc = StubConfig::for_plant(p);
        c.stub.apply(&mut sc);
        Watch { falling: sc.crank_falling, fw: StubFirmware::new(sc, b), seen: Seen::default() }
    }, |w| *seen.borrow_mut() = w.fw.seen).unwrap();
    let _ = std::fs::remove_dir_all(&out);
    (seen.into_inner(), s)
}

const STARTER: &str = "[[profile]]\nat = \"0s\"\nthrottle_deg = 3.0\nload = { mode = \"free\" }\nstarter = true\n";

fn wheel(teeth: u32, missing: u32, first: f64) -> String {
    format!("crank = {{ kind = \"missing_tooth\", teeth = {teeth}, missing = {missing}, first_tooth_deg = {first} }}\n\
        cam = {{ kind = \"single\", angle_deg = 603.0, width_deg = 5.0 }}\n")
}

fn position_ok(s: &RunSummary) -> Result<(), String> {
    let c = s.checks.iter().find(|c| c.name == "crank_position").expect("position check");
    if c.passed { Ok(()) } else { Err(format!("{} wrong positions, first {:?}", c.violations, c.detail)) }
}

/// Everything the scheduler is responsible for.
fn timing_ok(s: &RunSummary) -> Result<(), String> {
    let bad: Vec<String> = s.checks.iter().filter(|c| !c.passed && ["spark_angle", "ignition_dwell", "scheduling", "injector_pulse"].contains(&c.name))
        .map(|c| format!("{} x{} first {:?}", c.name, c.violations, c.detail)).collect();
    if bad.is_empty() { Ok(()) } else { Err(bad.join("; ")) }
}

/// A spark inside a wide gap has no tooth nearby to correct it: 1 degree there, 0.5 everywhere else.
fn spark_tolerance(engine: &str, gap: f64, first: f64) -> &'static str {
    let spacing = match engine { "ford_bob" => 120.0, "gm_ls1" => 90.0, _ => 180.0 };
    let blind = (0..4).any(|k| { let d = (first - (k as f64 * spacing - 10.0)).rem_euclid(360.0); d > 0.0 && d < gap });
    if blind { "[checks]\nspark_tol_deg = 1.0\n" } else { "" }
}

/// Crank every engine and gap position on one wheel; returns the failures and the most revolutions to phase.
fn crank_all(teeth: u32, missing: u32, top: &str, tail: &str) -> (Vec<String>, f64) {
    let jobs: Vec<(&str, u32)> = ["ford_bob", "gm_ls1", "mazda_bp4w"].into_iter().flat_map(|e| (0..360).step_by(15).map(move |f| (e, f))).collect();
    let r: Vec<(Option<String>, f64)> = jobs.par_iter().map(|&(e, first)| {
        // fuel off: the engine must keep cranking
        let x = wheel(teeth, missing, first as f64) + "ecu = \"none\"\n";
        let gap = (missing + 1) as f64 * 360.0 / teeth as f64;
        let tol = if gap > 25.0 { spark_tolerance(e, gap, first as f64) } else { "" };
        let (seen, s) = run(e, &x, &format!("duration = \"1.8s\"\n{top}"), &format!("{STARTER}{tail}{tol}"));
        let revs = seen.edges_to_phase.map_or(f64::INFINITY, |n| n as f64 / (teeth - missing) as f64);
        let bad = if let Err(m) = position_ok(&s) { Some(m) }
            else if seen.losses > 0 || seen.cam_misplaced > 0 { Some(format!("{seen:?}")) }
            else if revs > 3.1 { Some(format!("phase after {revs:.2} revolutions")) }
            else { timing_ok(&s).err() };
        (bad.map(|b| format!("{teeth}-{missing} {e} first tooth {first}: {b}")), revs)
    }).collect();
    let worst = r.iter().map(|x| x.1).fold(0.0, f64::max);
    (r.into_iter().filter_map(|x| x.0).collect(), worst)
}

#[test]
fn cranking_from_rest_syncs_on_every_engine_and_gap_position() {
    for (t, m) in [(36, 1), (60, 2), (36, 2), (24, 1)] {
        let (bad, worst) = crank_all(t, m, "", "");
        println!("{t}-{m}: phase known after at most {worst:.2} revolutions, {} of 72 failed", bad.len());
        assert!(bad.is_empty(), "{bad:#?}");
    }
}

/// A `[sensors]` table with the generic VR sensor, its gap gain (tooth after the gap against the others) capped.
fn vr(max_gap_gain: Option<f64>) -> String {
    let mut path = crate_dir().join("components/sensors/vr_generic.toml");
    if let Some(g) = max_gap_gain {
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("typ = 2.0, max = 2.5 }"), "the gap gain line changed");
        path = std::env::temp_dir().join(format!("lughesen-dec-vr-{}-{g}.toml", std::process::id()));
        std::fs::write(&path, text.replace("typ = 2.0, max = 2.5 }", &format!("typ = 2.0, max = {g} }}"))).unwrap();
    }
    format!("[stub]\ncrank_falling = true\ncrank_delay_us = 30.0\n[sensors]\ncrank = {{ part = \"{}\" }}\n", path.display())
}

#[test]
fn cranking_with_a_vr_sensor() {
    for (corner, cap) in [("min", None), ("typ", None), ("max", Some(2.1))] {
        let (bad, worst) = crank_all(36, 1, &format!("corner = \"{corner}\""), &vr(cap));
        println!("VR {corner}: phase known after at most {worst:.2} revolutions, {} of 72 failed", bad.len());
        assert!(bad.is_empty(), "{bad:#?}");
    }
}

/// Known limit (design §4): above a gap gain of about 2.1 the conditioner's adaptive threshold swallows the second tooth
/// after the gap when the engine slows into a compression there. The decoder may then not sync, but it must not lie.
#[test]
fn a_tooth_swallowed_by_the_conditioner_never_gives_a_wrong_position() {
    for (gain, most) in [(2.2, 1), (2.3, 3), (2.5, 8), (3.0, 38)] {
        let (bad, _) = crank_all(36, 1, "corner = \"max\"", &vr(Some(gain)));
        println!("VR max, gap gain {gain}: {} of 72 sync late, lose sync or never sync", bad.len());
        assert!(!bad.iter().any(|b| b.contains("wrong positions")), "{bad:#?}");
        assert!(bad.len() <= most, "worse than when the limit was recorded: {bad:#?}");
    }
}

#[test]
fn a_wrong_position_is_caught_by_the_bench() {
    let (seen, s) = run("ford_bob", "ecu = \"none\"\n", "duration = \"1.8s\"", &format!("{STARTER}[stub]\nrev0_offset_deg = 10.0\n"));
    assert!(seen.positioned > 20 && position_ok(&s).is_err(), "one tooth out must fail");
}

#[test]
fn vr_delay_compensation_holds_the_angle_at_speed() {
    let go = |delay: f64| run("ford_bob", "", "duration = \"0.6s\"", &format!("[[profile]]\nat = \"0s\"\nthrottle_deg = 83.0\n\
        load = {{ mode = \"speed_hold\", rpm = 6000.0 }}\n[checks]\nposition_tol_deg = 0.25\n[stub]\ncrank_falling = true\ncrank_delay_us = {delay}\n\
        [sensors]\ncrank = {{ part = \"components/sensors/vr_generic.toml\" }}\n"));
    let (seen, s) = go(30.0);
    assert!(seen.positioned > 1000 && seen.losses == 0, "{seen:?}");
    position_ok(&s).unwrap();
    assert!(position_ok(&go(0.0).1).is_err(), "uncompensated, 30 us is 1 degree at 6000 rpm");
}

#[test]
fn every_engine_starts_with_its_sparks_on_time() {
    let jobs: Vec<(&str, u32)> = ["ford_bob", "gm_ls1", "mazda_bp4w"].into_iter().flat_map(|e| (0..360).step_by(30).map(move |f| (e, f))).collect();
    let bad: Vec<String> = jobs.par_iter().filter_map(|&(e, first)| {
        // 5 ms fires all three from cranking and is far too rich once they run, so the speed surges: a hard case for timing
        let prof = format!("{STARTER}[stub]\ninj_us = 5000.0\nadvance_deg = 10.0\n{}", spark_tolerance(e, 20.5, first as f64));
        let (seen, s) = run(e, &wheel(36, 1, first as f64), "duration = \"2s\"", &prof);
        let r = position_ok(&s).and_then(|_| timing_ok(&s));
        let r = r.and_then(|_| if seen.losses == 0 && seen.peak_rpm > 600.0 { Ok(()) } else { Err(format!("{seen:?}")) });
        r.err().map(|m| format!("{e} first tooth {first}: {m}"))
    }).collect();
    println!("{} of {} starts failed", bad.len(), jobs.len());
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn the_bob_starts_and_keeps_running_without_the_starter() {
    let prof = format!("{STARTER}[[profile]]\nat = \"2s\"\nstarter = false\nexpect_running = true\n[stub]\ninj_us = 5000.0\nadvance_deg = 10.0\n");
    let (seen, s) = run("ford_bob", "", "duration = \"4s\"", &prof);
    println!("{seen:?}; failed checks: {:?}", s.checks.iter().filter(|c| !c.passed).map(|c| (c.name, c.violations, &c.detail)).collect::<Vec<_>>());
    position_ok(&s).unwrap();
    timing_ok(&s).unwrap();
    assert!(seen.losses == 0 && seen.peak_rpm > 600.0, "{seen:?}");
    assert!(s.checks.iter().find(|c| c.name == "stall").unwrap().passed);
}
