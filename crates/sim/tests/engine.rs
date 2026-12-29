use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::run_one, stub_fw::{StubConfig, StubFirmware}};
use std::path::{Path, PathBuf};

pub fn crate_dir() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf() }

pub fn out_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("lughesen-eng-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

/// Read a numeric column from a CSV, rows with time_s in [t0, t1].
pub fn column(path: &Path, name: &str, t0: f64, t1: f64) -> Vec<f64> {
    let text = std::fs::read_to_string(path).unwrap();
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').collect();
    let (ti, ci) = (head.iter().position(|h| *h == "time_s").unwrap(), head.iter().position(|h| *h == name).unwrap());
    lines.filter_map(|l| {
        let f: Vec<&str> = l.split(',').collect();
        let t: f64 = f[ti].parse().ok()?;
        (t >= t0 && t <= t1).then(|| f[ci].parse().ok()).flatten()
    }).collect()
}

pub fn mean(v: &[f64]) -> f64 { v.iter().sum::<f64>() / v.len() as f64 }

pub fn engine_cfg(engine: &str, ecu: &str, extra: &str) -> RunConfig {
    let text = format!("duration = \"0.6s\"\nseed = 1\nboard = \"boards/generic.toml\"\nrecord_events = false\n\
        [engine]\nfile = \"engines/{engine}\"\necu = \"{ecu}\"\nfuel_film = false\n{extra}");
    RunConfig::parse(&text, "test").unwrap()
}

pub fn stub(b: &Board, p: &PlantInfo) -> StubFirmware { StubFirmware::new(StubConfig::for_plant(p), b) }

#[test]
fn motoring_at_speed_hold_produces_data() {
    let mut c = engine_cfg("ford_bob.toml", "none", "");
    c.profile = toml::from_str::<toml::Table>("[[p]]\nat = \"0s\"\nthrottle_deg = 80.0\nload = { mode = \"speed_hold\", rpm = 2000.0 }\n")
        .unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir("motoring");
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let rpm = column(&out.join("engine.csv"), "rpm", 0.1, 0.6);
    assert!((mean(&rpm) - 2000.0).abs() < 1.0);
    let map = column(&out.join("engine.csv"), "map_kpa", 0.4, 0.6);
    assert!(mean(&map) > 85.0 && mean(&map) < 101.4, "{}", mean(&map));
}
fn wot_torque(engine: &str, rpm: f64, advance: f64) -> f64 {
    let mut c = engine_cfg(engine, "ideal", &format!("ideal_advance_deg = {advance}\n"));
    c.profile = toml::from_str::<toml::Table>(&format!(
        "[[p]]\nat = \"0s\"\nthrottle_deg = 83.0\nload = {{ mode = \"speed_hold\", rpm = {rpm} }}\n")).unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir(&format!("wot-{engine}-{rpm}-{advance}-{}", N.fetch_add(1, std::sync::atomic::Ordering::SeqCst)));
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    mean(&column(&out.join("engine.csv"), "torque_load_nm", 0.3, 0.6))
}

fn best(engine: &str, rpm: f64) -> (f64, f64) {
    (10..=45).step_by(5).map(|a| (a as f64, wot_torque(engine, rpm, a as f64)))
        .fold((0.0, f64::MIN), |b, x| if x.1 > b.1 { x } else { b })
}

#[test]
fn wot_matches_published_torque_and_power() {
    for e in ["ford_bob.toml", "gm_ls1.toml", "mazda_bp4w.toml"] {
        let d = lughesen_sim::engine::data::EngineData::load(&crate_dir().join("engines").join(e)).unwrap();
        let p = &d.published;
        let (_, tq) = best(e, p.torque_rpm);
        let (_, tq_p) = best(e, p.power_rpm);
        let kw = tq_p * p.power_rpm * std::f64::consts::PI / 30.0 / 1e3;
        println!("{e}: {tq:.1} Nm (published {}) at {}, {kw:.1} kW (published {}) at {}", p.torque_nm, p.torque_rpm, p.power_kw, p.power_rpm);
        // calibration target (spec 9.5 allows 10 %; the engine files are calibrated to 3 %)
        assert!((tq / p.torque_nm - 1.0).abs() < 0.03, "{e} torque {tq:.1}");
        assert!((kw / p.power_kw - 1.0).abs() < 0.03, "{e} power {kw:.1}");
    }
}

#[test]
fn mbt_emerges_and_retard_costs_torque() {
    let (coarse, _) = best("ford_bob.toml", 3000.0);
    // refine to 1 degree around the 5-degree grid maximum
    let (mbt, t_best) = ((coarse as i32 - 4)..=(coarse as i32 + 4))
        .map(|a| (a as f64, wot_torque("ford_bob.toml", 3000.0, a as f64)))
        .fold((0.0, f64::MIN), |b, x| if x.1 > b.1 { x } else { b });
    assert!((20.0..=40.0).contains(&mbt), "MBT {mbt}");
    let retarded = wot_torque("ford_bob.toml", 3000.0, mbt - 10.0);
    let loss = 1.0 - retarded / t_best;
    println!("BOB 3000 rpm WOT: MBT {mbt} deg BTDC, {t_best:.1} Nm; 10 deg retarded {retarded:.1} Nm ({:.1} % less)", loss * 100.0);
    assert!((0.03..=0.08).contains(&loss), "loss {loss:.3}");
}

/// A thin, diluted charge burns slowly and wants its spark earlier. MIT 2.61 lecture 9 shows 1500 rpm, 38 kPa, lambda 1
/// sparked at 30 deg BTDC (an unnamed engine, not stated to be the best spark); nothing is fitted to it. Idle: about the
/// opening each engine idles at.
#[test]
fn part_load_and_idle_want_more_advance_than_full_load() {
    let best = |engine: &str, rpm: f64, throttle: f64| {
        let imep = |a: i32| {
            let mut c = engine_cfg(engine, "ideal", &format!("ideal_lambda = 1.0\nideal_advance_deg = {a}.0\n"));
            c.duration = "1.5s".into();
            c.profile = toml::from_str::<toml::Table>(&format!("[[p]]\nat = \"0s\"\nthrottle_deg = {throttle}\nload = {{ mode = \"speed_hold\", rpm = {rpm:?} }}\n"))
                .unwrap()["p"].clone().try_into().unwrap();
            let out = out_dir(&format!("part-{engine}-{rpm}-{throttle}-{a}"));
            run_one(&c, &crate_dir(), &out, &stub).unwrap();
            (mean(&column(&out.join("combustion.csv"), "imep_bar", 0.8, 1.5)), mean(&column(&out.join("engine.csv"), "map_kpa", 0.8, 1.5)))
        };
        let (a, (_, map)) = (0..=60).step_by(3).map(|a| (a, imep(a))).fold((0, (f64::MIN, 0.0)), |b, x| if x.1.0 > b.1.0 { x } else { b });
        println!("{engine} {rpm} rpm {map:.0} kPa: best spark {a} deg BTDC");
        a
    };
    for (engine, light, shut) in [("ford_bob.toml", 4.7, 1.0), ("gm_ls1.toml", 7.0, 2.0), ("mazda_bp4w.toml", 4.2, 1.0)] {
        let (part, full, idle) = (best(engine, 1500.0, light), best(engine, 1500.0, 83.0), best(engine, 800.0, shut));
        assert!((22..=38).contains(&part), "{engine}: {part} at part load");
        assert!(part >= full + 6, "{engine}: {part} at part load, {full} at full load");
        assert!((18..=45).contains(&idle), "{engine}: {idle} at idle");
    }
}

/// The starter engages after the engine has stood for a while, with a cylinder on its compression stroke.
#[test]
fn an_engine_left_standing_still_cranks() {
    for e in ["ford_bob.toml", "gm_ls1.toml", "mazda_bp4w.toml"] {
        let mut c = engine_cfg(e, "none", "");
        c.duration = "2s".into();
        c.profile = toml::from_str::<toml::Table>("[[p]]\nat = \"0s\"\nload = { mode = \"free\" }\n[[p]]\nat = \"1s\"\nstarter = true\n")
            .unwrap()["p"].clone().try_into().unwrap();
        let out = out_dir(&format!("standing-{e}"));
        run_one(&c, &crate_dir(), &out, &stub).unwrap();
        let rpm = mean(&column(&out.join("engine.csv"), "rpm", 1.5, 2.0));
        assert!((150.0..=400.0).contains(&rpm), "{e}: {rpm:.0} rpm");
    }
}

#[test]
fn cranks_with_ripple_then_starts() {
    let prof = "[[p]]\nat = \"0s\"\nthrottle_deg = 3.0\nload = { mode = \"free\" }\nstarter = true\n\
        [[p]]\nat = \"1.5s\"\nstarter = false\nexpect_running = true\n";
    let mut c = engine_cfg("ford_bob.toml", "none", "");
    c.duration = "1.5s".into();
    c.profile = toml::from_str::<toml::Table>(prof).unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir("crank-none");
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let rpm = column(&out.join("engine.csv"), "rpm", 0.7, 1.4);
    let m = mean(&rpm);
    let (lo, hi) = rpm.iter().fold((f64::MAX, f64::MIN), |a, &x| (a.0.min(x), a.1.max(x)));
    assert!((150.0..=300.0).contains(&m), "cranking {m:.0} rpm");
    assert!((hi - lo) / m >= 0.2, "ripple {lo:.0}..{hi:.0}");

    let mut c = engine_cfg("ford_bob.toml", "ideal", "ideal_advance_deg = 10.0\nideal_lambda = 1.0\n");
    c.duration = "2.5s".into();
    c.profile = toml::from_str::<toml::Table>(prof).unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir("crank-ideal");
    let s = run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let rpm = column(&out.join("engine.csv"), "rpm", 2.0, 2.5);
    assert!(mean(&rpm) > 500.0 && mean(&rpm) < 6250.0, "{}", mean(&rpm));
    assert!(s.checks.iter().find(|c| c.name == "stall").unwrap().passed);
}

#[test]
#[ignore = "calibration aid: prints the WOT spark sweep"]
fn print_sweep() {
    for e in ["ford_bob.toml", "gm_ls1.toml", "mazda_bp4w.toml"] {
        let d = lughesen_sim::engine::data::EngineData::load(&crate_dir().join("engines").join(e)).unwrap();
        for rpm in [3000.0, d.published.torque_rpm, d.published.power_rpm] {
            let row: Vec<String> = (10..=45).step_by(5).map(|a| format!("{a}:{:.0}", wot_torque(e, rpm, a as f64))).collect();
            println!("{e} {rpm}: {}", row.join(" "));
        }
    }
}
static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

fn bob_fw(extra_stub: &str, dur: &str) -> (lughesen_sim::runner::RunSummary, PathBuf) {
    let mut c = engine_cfg("ford_bob.toml", "firmware", "");
    c.duration = dur.into();
    c.profile = toml::from_str::<toml::Table>("[[p]]\nat = \"0s\"\nthrottle_deg = 83.0\nload = { mode = \"speed_hold\", rpm = 3000.0 }\nexpect_running = true\n")
        .unwrap()["p"].clone().try_into().unwrap();
    c.stub = toml::from_str(&format!("inj_us = 11000.0\nadvance_deg = 20.0\n{extra_stub}")).unwrap();
    let out = out_dir(&format!("bobfw-{dur}-{}-{}", extra_stub.len(), N.fetch_add(1, std::sync::atomic::Ordering::SeqCst)));
    let ov = c.stub.clone();
    let s = run_one(&c, &crate_dir(), &out, &move |b: &Board, p: &PlantInfo| {
        let mut sc = StubConfig::for_plant(p);
        ov.apply(&mut sc);
        StubFirmware::new(sc, b)
    }).unwrap();
    (s, out)
}

#[test]
fn bob_runs_on_the_stub_firmware_through_the_board() {
    let (s, out) = bob_fw("", "1s");
    for c in &s.checks {
        assert!(c.passed, "{} failed: {:?}", c.name, c.detail);
    }
    let imep = column(&out.join("combustion.csv"), "imep_bar", 0.3, 1.0);
    assert!(imep.len() > 50 && mean(&imep) > 5.0, "{} rows, {:.2} bar", imep.len(), mean(&imep));
}

#[test]
fn decoder_phase_errors_are_caught() {
    let (s, _) = bob_fw("rev0_offset_deg = 360.0\n", "0.5s");
    assert!(!s.checks.iter().find(|c| c.name == "misfire").unwrap().passed, "360 out: fuel without spark");
    let (s, _) = bob_fw("rev0_offset_deg = 90.0\n", "0.5s");
    assert!(!s.checks.iter().find(|c| c.name == "spark_phase").unwrap().passed, "90 out: spark outside windows");
}

#[test]
fn engine_runs_are_deterministic() {
    let a = bob_fw("", "0.3s").1;
    let a_bytes = std::fs::read(a.join("combustion.csv")).unwrap();
    let b = bob_fw("", "0.3s").1;
    assert_eq!(a_bytes, std::fs::read(b.join("combustion.csv")).unwrap());
}

#[test]
#[ignore = "speed target; cargo test --release -p lughesen-sim --test engine -- --ignored"]
fn v8_6000_at_least_6x_real_time() {
    let mut c = engine_cfg("gm_ls1.toml", "firmware",
        "crank = { kind = \"missing_tooth\", teeth = 36, missing = 1, first_tooth_deg = 270.0 }\ncam = { kind = \"single\", angle_deg = 600.0, width_deg = 5.0 }\n");
    c.duration = "20s".into();
    c.record_events = true;
    c.profile = toml::from_str::<toml::Table>("[[p]]\nat = \"0s\"\nthrottle_deg = 83.0\nload = { mode = \"speed_hold\", rpm = 6000.0 }\n")
        .unwrap()["p"].clone().try_into().unwrap();
    c.stub = toml::from_str("inj_us = 9000.0\nadvance_deg = 28.0\n").unwrap();
    // every sensor fitted (knock on both banks), VR crank, analog.csv recorded
    let sp = |f: &str| format!("part = \"components/sensors/{f}\"");
    c.sensors = toml::from_str(&format!("map = {{ net = \"AN1\", {} }}\nclt = {{ net = \"AN2\", {} }}\niat = {{ net = \"AN3\", {} }}\n\
        tps1 = {{ net = \"AN4\", {} }}\ntps2 = {{ net = \"AN5\", {} }}\npps1 = {{ net = \"AN6\", {} }}\npps2 = {{ net = \"AN7\", {} }}\n\
        crank = {{ {} }}\nknock1 = {{ net = \"KNOCK1\", {}, cylinders = [1, 3, 5, 7] }}\nknock2 = {{ net = \"KNOCK2\", {}, cylinders = [2, 4, 6, 8] }}\n",
        sp("map_gm_1bar.toml"), sp("ntc_gm.toml"), sp("ntc_gm.toml"), sp("tps_track1.toml"), sp("tps_track2.toml"),
        sp("pedal_track1.toml"), sp("pedal_track2.toml"), sp("vr_generic.toml"), sp("knock_ks4.toml"), sp("knock_ks4.toml"))).unwrap();
    c.record_analog = true;
    if std::env::var("NO_SENSORS").is_ok() { c.sensors = Default::default(); c.record_analog = false; }
    let ov = c.stub.clone();
    let s = run_one(&c, &crate_dir(), &out_dir("perf"), &move |b: &Board, p: &PlantInfo| {
        let mut sc = StubConfig::for_plant(p);
        ov.apply(&mut sc);
        // a knock capture on every cylinder, 0-50 deg ATDC at 100 kHz
        sc.knock = Some(lughesen_sim::stub_fw::KnockStub { start_atdc: 0.0, end_atdc: 50.0, rate_hz: 100_000,
            channels: vec![("KNOCK1".into(), vec![1, 3, 5, 7]), ("KNOCK2".into(), vec![2, 4, 6, 8])] });
        StubFirmware::new(sc, b)
    }).unwrap();
    let speed = s.sim_seconds / s.wall_seconds;
    println!("{speed:.0}x real time");
    // 17-18x before Task 5b, ~7x after it (7.2x measured at the end of 5b): the closed-cycle first-law integration with
    // Woschni wall heat and the exhaust/intake-stroke gas exchange cost about 2.5x. Speed has no bar of its own
    // (accuracy over speed, decided 2026-12-03); 6x only catches an accidental order-of-magnitude regression.
    assert!(speed >= 6.0, "{speed:.1}x");
}

// ---------------------------------------------------------------- S2b-1: fuel and ignition

fn run_bob(name: &str, dur: &str, extra_engine: &str, prof: &str, stub: &str) -> (lughesen_sim::runner::RunSummary, PathBuf) {
    let mut c = engine_cfg("ford_bob.toml", "firmware", extra_engine);
    c.duration = dur.into();
    c.profile = toml::from_str::<toml::Table>(prof).unwrap()["p"].clone().try_into().unwrap();
    c.stub = toml::from_str(stub).unwrap();
    let out = out_dir(name);
    let ov = c.stub.clone();
    let s = run_one(&c, &crate_dir(), &out, &move |b: &Board, p: &PlantInfo| {
        let mut sc = StubConfig::for_plant(p);
        ov.apply(&mut sc);
        StubFirmware::new(sc, b)
    })
    .unwrap();
    (s, out)
}

fn check<'a>(s: &'a lughesen_sim::runner::RunSummary, name: &str) -> &'a lughesen_sim::observer::CheckResult {
    s.checks.iter().find(|c| c.name == name).unwrap_or_else(|| panic!("no check {name}"))
}

fn fuel_ratio(fuel_system: &str) -> (f64, f64, f64) {
    let prof = "[[p]]\nat = \"0s\"\nthrottle_deg = 2.0\nload = { mode = \"speed_hold\", rpm = 1500.0 }\nvbat = 14.0\n\
        [[p]]\nat = \"0.99s\"\nthrottle_deg = 2.0\n[[p]]\nat = \"1s\"\nthrottle_deg = 83.0\n";
    let (_, out) = run_bob(&format!("fuel-{fuel_system}"), "2s", &format!("fuel_system = \"{fuel_system}\"\n"), prof, "inj_us = 4000.0\n");
    let f = out.join("combustion.csv");
    let (lo, hi) = (mean(&column(&f, "fuel_mg", 0.6, 0.98)), mean(&column(&f, "fuel_mg", 1.6, 2.0)));
    (lo / hi, mean(&column(&f, "inj_dp_bar", 0.6, 0.98)), mean(&column(&f, "inj_dp_bar", 1.6, 2.0)))
}

/// Ratio the injector model predicts for a 4 ms pulse at 14 V between two pressures.
fn expected_ratio(dp_lo: f64, dp_hi: f64) -> f64 {
    use lughesen_sim::{boardfile::CornerMode, engine::injector::{Injector, InjectorSpec}};
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
    let i = Injector::new(&InjectorSpec::default_for(300.0), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(0));
    i.mass_kg(4e-3, 14.0, dp_lo, 0.0).0 / i.mass_kg(4e-3, 14.0, dp_hi, 0.0).0
}

#[test]
fn returnless_flows_more_at_vacuum_return_does_not() {
    let (r, dp, dp_hi) = fuel_ratio("returnless");
    println!("returnless: dP {dp:.3} bar at low MAP vs {dp_hi:.3} at WOT, fuel ratio {r:.4} (model {:.4})", expected_ratio(dp, dp_hi));
    assert!(dp > 3.5, "dp at low MAP {dp:.2} bar");
    assert!(r > 1.08 && (r / expected_ratio(dp, dp_hi) - 1.0).abs() < 0.01, "returnless ratio {r:.4}");
    let (r, _, _) = fuel_ratio("return");
    assert!((0.99..=1.01).contains(&r), "return ratio {r:.4}");
}

#[test]
fn cold_crank_gives_weak_sparks() {
    // Constant cranking-like speed: this test is about the coil and the supply, so it leaves out cranking ripple
    // (tests/decoder.rs covers that).
    let prof = |v: f64| format!("[[p]]\nat = \"0s\"\nthrottle_deg = 3.0\nload = {{ mode = \"speed_hold\", rpm = 250.0 }}\nvbat = {v}\n");
    let (s, _) = run_bob("crank6v", "1.5s", "", &prof(6.0), "dwell_us = 1500.0\ninj_us = 8000.0\n");
    assert!(!check(&s, "weak_spark").passed, "6 V, 1.5 ms dwell should be weak");
    let (s, _) = run_bob("crank14v", "1.5s", "", &prof(14.0), "dwell_us = 1500.0\ninj_us = 8000.0\n");
    assert!(check(&s, "weak_spark").passed, "{:?}", check(&s, "weak_spark").detail);
}

#[test]
fn starter_pulls_the_supply_down() {
    let prof = "[[p]]\nat = \"0s\"\nthrottle_deg = 3.0\nload = { mode = \"free\" }\nstarter = true\n";
    let mut c = engine_cfg("ford_bob.toml", "none", "");
    c.duration = "1s".into();
    c.profile = toml::from_str::<toml::Table>(prof).unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir("supply-crank");
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let v = column(&out.join("engine.csv"), "vbat", 0.0, 1.0);
    let min = v.iter().cloned().fold(f64::MAX, f64::min);
    assert!((8.0..=10.5).contains(&min), "breakaway dip {min:.2} V");
    assert!(mean(&v[200..]) < 12.6 - 0.5, "cranking mean {:.2} V", mean(&v[200..]));
}

#[test]
fn fuel_accuracy_needs_dead_time_compensation() {
    use lughesen_sim::{boardfile::CornerMode, engine::injector::{Injector, InjectorSpec}};
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
    let inj = Injector::new(&InjectorSpec::default_for(300.0), CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(0));
    let base = 35e-6 / inj.flow_kg_s(3.0);
    let prof = "[[p]]\nat = \"0s\"\nthrottle_deg = 83.0\nload = { mode = \"speed_hold\", rpm = 3000.0 }\nvbat = 10.0\n";
    let run = |dead_v: f64, name: &str| {
        let us = (base + inj.dead_s(dead_v, 3.0)) * 1e6;
        run_bob(name, "0.6s", "fuel_system = \"return\"\n", prof, &format!("planned_fuel_mg = 35.0\ninj_us = {us}\n")).0
    };
    let s = run(10.0, "facc-good");
    assert!(check(&s, "fuel_accuracy").passed, "{:?}", check(&s, "fuel_accuracy").detail);
    let s = run(14.0, "facc-bad");
    assert!(!check(&s, "fuel_accuracy").passed, "no dead-time compensation at 10 V must fail");
}

// ---------------------------------------------------------------- S2b-2: throttle

/// Opens the gate, drives the H-bridge forward at 50 % duty, then drops OUT_ENABLE at 300 ms.
struct DbwOpenLoop(StubFirmware, u32);

impl<H: lughesen_hal::Hal> lughesen_hal::Firmware<H> for DbwOpenLoop {
    fn init(&mut self, h: &mut H) {
        use lughesen_hal::{Level, OutputId};
        self.0.init(h);
        h.set_now(OutputId::find("DBW_INA").unwrap(), Level::High);
        h.set_now(OutputId::find("DBW_INB").unwrap(), Level::Low);
        h.set_pwm(OutputId::find("DBW_PWM").unwrap(), 0.5);
    }
    fn on_input_edge(&mut self, h: &mut H, i: lughesen_hal::InputId, at: lughesen_hal::Ticks, l: lughesen_hal::Level) { self.0.on_input_edge(h, i, at, l) }
    fn on_compare(&mut self, h: &mut H, s: lughesen_hal::Slot) { self.0.on_compare(h, s) }
    fn on_tick(&mut self, h: &mut H) {
        self.1 += 1;
        if self.1 == 300 {
            h.set_now(lughesen_hal::OutputId::find("OUT_ENABLE").unwrap(), lughesen_hal::Level::Low);
        }
        self.0.on_tick(h)
    }
    fn on_readback(&mut self, h: &mut H, b: u32) { self.0.on_readback(h, b) }
}

fn dbw_cfg(engine_extra: &str, prof: &str) -> RunConfig {
    let mut c = engine_cfg("ford_bob.toml", "ideal", engine_extra);
    c.profile = toml::from_str::<toml::Table>(prof).unwrap()["p"].clone().try_into().unwrap();
    c
}

#[test]
fn firmware_drives_the_throttle_through_the_board_and_the_cut_returns_it_to_limp() {
    let mut c = dbw_cfg("throttle = \"dbw\"\ndbw = \"components/throttles/bosch_etb_70.toml\"\ndbw_control = \"firmware\"\n",
        "[[p]]\nat = \"0s\"\nthrottle_deg = 0.0\nload = { mode = \"speed_hold\", rpm = 2000.0 }\n");
    c.duration = "0.7s".into();
    let out = out_dir("dbw-fw");
    let s = run_one(&c, &crate_dir(), &out, &|b: &Board, p: &PlantInfo| DbwOpenLoop(stub(b, p), 0)).unwrap();
    let e = out.join("engine.csv");
    let (v, vb) = (mean(&column(&e, "bridge_v", 0.1, 0.29)), mean(&column(&e, "vbat", 0.1, 0.29)));
    println!("bridge {v:.2} V at 50 % of {vb:.2} V; throttle {:.1} deg before the cut, {:.1} deg after",
        mean(&column(&e, "throttle_deg", 0.25, 0.29)), mean(&column(&e, "throttle_deg", 0.6, 0.7)));
    assert!((v / (0.5 * vb) - 1.0).abs() < 0.05, "{v} vs {vb}");
    assert!(mean(&column(&e, "throttle_deg", 0.25, 0.29)) > 30.0, "opens");
    assert!(mean(&column(&e, "bridge_v", 0.32, 0.7)).abs() < 1e-6, "bridge off after OUT_ENABLE drops");
    assert!(check(&s, "throttle_limp_return").passed, "{:?}", check(&s, "throttle_limp_return").detail);
    assert!((mean(&column(&e, "throttle_deg", 0.6, 0.7)) - 7.0).abs() < 1.0, "back at the 7 deg limp angle");
}

#[test]
fn ideal_dbw_tracks_a_pedal_step_on_the_engine() {
    let c = dbw_cfg("throttle = \"dbw\"\ndbw = \"components/throttles/bosch_etb_70.toml\"\n",
        "[[p]]\nat = \"0s\"\nthrottle_deg = 10.0\nload = { mode = \"speed_hold\", rpm = 3000.0 }\n[[p]]\nat = \"0.299s\"\nthrottle_deg = 10.0\n[[p]]\nat = \"0.3s\"\nthrottle_deg = 60.0\n");
    let out = out_dir("dbw-ideal");
    let s = run_one(&c, &crate_dir(), &out, &stub).unwrap();
    assert!(check(&s, "dbw_tracking").passed, "{:?}", check(&s, "dbw_tracking").detail);
    assert!(check(&s, "bridge_current").passed, "{:?}", check(&s, "bridge_current").detail);
    let a = mean(&column(&out.join("engine.csv"), "throttle_deg", 0.5, 0.6));
    assert!((a - 60.0).abs() < 0.5, "{a}");
}

fn itb(target: f64, offset: f64, name: &str) -> (lughesen_sim::runner::RunSummary, PathBuf) {
    let mut c = dbw_cfg(&format!("throttle = \"dbw\"\ndbw = \"components/throttles/moto_triple_rack_twin.toml\"\nintake = \"itb\"\ndbw_offset_deg = {offset}\npressure_cycles = [20]\nideal_advance_deg = 22.0\n"),
        &format!("[[p]]\nat = \"0s\"\nthrottle_deg = {target}\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n"));
    c.duration = "1s".into();
    let out = out_dir(name);
    (run_one(&c, &crate_dir(), &out, &stub).unwrap(), out)
}

#[test]
fn itb_bank_offset_matters_at_part_throttle_not_at_wot() {
    let (s, out) = itb(5.0, 1.0, "itb-part");
    assert!(!check(&s, "bank_imbalance").passed, "1 deg offset at 5 deg opening must unbalance the banks");
    println!("part throttle: {:?}", check(&s, "bank_imbalance").detail);
    let r = std::fs::read_to_string(out.join("runner.csv")).unwrap();
    let p: Vec<f64> = r.lines().skip(1).filter_map(|l| l.split(',').nth(2)?.parse().ok()).collect();
    let swing = p.iter().cloned().fold(f64::MIN, f64::max) - p.iter().cloned().fold(f64::MAX, f64::min);
    println!("runner 1 pressure swing {swing:.1} kPa over one cycle at part load");
    assert!(swing > 20.0, "{swing}");
    let (s, _) = itb(83.0, 1.0, "itb-wot");
    assert!(check(&s, "bank_imbalance").passed, "{:?}", check(&s, "bank_imbalance").detail);
}

#[test]
fn bob_on_itbs_makes_plenum_like_wot_torque() {
    let mut c = dbw_cfg("throttle = \"dbw\"\ndbw = \"components/throttles/moto_triple_rack_twin.toml\"\nintake = \"itb\"\nideal_advance_deg = 25.0\n",
        "[[p]]\nat = \"0s\"\nthrottle_deg = 83.0\nload = { mode = \"speed_hold\", rpm = 4250.0 }\n");
    c.duration = "0.6s".into();
    let out = out_dir("itb-tq");
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let itb = mean(&column(&out.join("engine.csv"), "torque_load_nm", 0.3, 0.6));
    let plenum = wot_torque("ford_bob.toml", 4250.0, 25.0);
    println!("BOB 4250 rpm WOT: ITB {itb:.1} Nm vs plenum {plenum:.1} Nm");
    assert!((itb / plenum - 1.0).abs() < 0.15, "{itb} vs {plenum}");
}

// ---------------------------------------------------------------- Task 5b: residual gas at idle

/// The LS1's residual gas fraction at its idle point (600 rpm, closed throttle): recorded as a finding against
/// Heywood's ~20 % for SI engines at light load; only a plausibility band is asserted.
#[test]
fn ls1_idle_residual_is_plausible() {
    let d = lughesen_sim::engine::data::EngineData::load(&crate_dir().join("engines/gm_ls1.toml")).unwrap();
    let mut c = engine_cfg("gm_ls1.toml", "ideal", "ideal_lambda = 1.0\nideal_advance_deg = 15.0\n");
    c.duration = "1s".into();
    c.profile = toml::from_str::<toml::Table>(&format!("[[p]]\nat = \"0s\"\nthrottle_deg = 2.0\nload = {{ mode = \"speed_hold\", rpm = {} }}\n",
        d.geometry.idle_rpm)).unwrap()["p"].clone().try_into().unwrap();
    let out = out_dir("idle-residual");
    run_one(&c, &crate_dir(), &out, &stub).unwrap();
    let f = out.join("combustion.csv");
    let (x, wall) = (mean(&column(&f, "residual", 0.5, 1.0)), mean(&column(&f, "wall_heat_frac", 0.5, 1.0)));
    let map = mean(&column(&out.join("engine.csv"), "map_kpa", 0.5, 1.0));
    println!("LS1 idle {} rpm, MAP {map:.1} kPa: residual {x:.3}, wall heat {:.1} % of the fuel energy", d.geometry.idle_rpm, wall * 100.0);
    assert!((0.10..=0.35).contains(&x), "{x}");
}
