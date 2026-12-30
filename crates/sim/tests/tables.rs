//! The firmware core's sensors and fuel, spark and dwell tables running the simulated engines, on a base tune made from
//! typical part values (`tune`). Corners move the real parts and the board away from what the tune assumes.
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::{run_one, RunSummary}, stub_fw::{StubConfig, StubFirmware}};
use rayon::prelude::*;
use std::{path::{Path, PathBuf}, sync::atomic::{AtomicUsize, Ordering}};

fn crate_dir() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf() }

/// Engine and the throttle opening it idles at.
const ENGINES: [(&str, f64); 3] = [("ford_bob", 0.7), ("gm_ls1", 1.3), ("mazda_bp4w", 0.8)];
const CORNERS: [&str; 3] = ["min", "typ", "max"];

/// One combustion event.
#[derive(Clone, Debug)]
struct Cycle { t: f64, lambda: f64, misfire: String, spark_mj: f64 }

struct Run { s: RunSummary, cycles: Vec<Cycle>, rpm: Vec<(f64, f64)> }

impl Run {
    fn failed(&self, name: &str) -> bool { self.s.checks.iter().any(|c| c.name == name && !c.passed) }
    fn detail(&self, name: &str) -> String { self.s.checks.iter().filter(|c| c.name == name).map(|c| format!("{name} x{} {:?}", c.violations, c.detail)).collect() }
    fn lambdas(&self, t0: f64, t1: f64) -> Vec<f64> { self.cycles.iter().filter(|c| c.t >= t0 && c.t < t1).map(|c| c.lambda).collect() }
    /// Misfires once fuel has arrived.
    fn misfires(&self, t0: f64) -> Vec<&Cycle> {
        let fuelled = self.cycles.iter().position(|c| c.lambda.is_finite()).unwrap_or(self.cycles.len());
        self.cycles[fuelled..].iter().filter(|c| c.t >= t0 && !c.misfire.is_empty() && c.misfire != "none").collect()
    }
    fn mean_rpm(&self, t0: f64) -> f64 { mean(&self.rpm.iter().filter(|r| r.0 >= t0).map(|r| r.1).collect::<Vec<_>>()) }
}

fn mean(v: &[f64]) -> f64 { v.iter().sum::<f64>() / v.len() as f64 }

fn rows(path: &Path, cols: &[&str]) -> Vec<Vec<String>> {
    let text = std::fs::read_to_string(path).unwrap();
    let mut l = text.lines();
    let head: Vec<&str> = l.next().unwrap().split(',').collect();
    let i: Vec<usize> = cols.iter().map(|c| head.iter().position(|h| h == c).unwrap()).collect();
    l.map(|r| { let f: Vec<&str> = r.split(',').collect(); i.iter().map(|&i| f[i].to_string()).collect() }).collect()
}

static N: AtomicUsize = AtomicUsize::new(0);

/// On a throttle held at one angle. `start`: extra lines for the first profile segment; `then`: the segments after the starter lets go at 1.2 s.
fn run(engine: &str, throttle: f64, top: &str, start: &str, then: &str, tail: &str) -> Run {
    simulate(&format!(r#"seed = 1
board = "boards/generic.toml"
record_events = false
{top}
[engine]
file = "engines/{engine}.toml"
log_period = "10ms"
crank = {{ kind = "missing_tooth", teeth = 36, missing = 1, first_tooth_deg = 270.0 }}
cam = {{ kind = "single", angle_deg = 603.0, width_deg = 5.0 }}
[stub]
tables = true
[sensors]
map = {{ net = "AN1", part = "components/sensors/map_gm_1bar.toml" }}
tps1 = {{ net = "AN4", part = "components/sensors/tps_track1.toml" }}
clt = {{ net = "AN2", part = "components/sensors/ntc_gm.toml" }}
iat = {{ net = "AN3", part = "components/sensors/ntc_gm.toml" }}
[[profile]]
at = "0s"
throttle_deg = {throttle}
load = {{ mode = "free" }}
starter = true
{start}
[[profile]]
at = "1.2s"
throttle_deg = {throttle}
starter = false
expect_running = true
{then}
{tail}"#))
}

/// With the firmware's idle control: an engine on its own needs somebody at the throttle. Key on, starter from 0.5 to 3 s.
fn run_idling(engine: &str, top: &str, start: &str, tail: &str) -> Run {
    simulate(&format!(r#"seed = 1
board = "boards/generic.toml"
record_events = false
{top}
[engine]
file = "engines/{engine}.toml"
log_period = "10ms"
throttle = "dbw"
dbw = "components/throttles/bosch_etb_70.toml"
dbw_control = "firmware"
crank = {{ kind = "missing_tooth", teeth = 36, missing = 1, first_tooth_deg = 270.0 }}
cam = {{ kind = "single", angle_deg = 603.0, width_deg = 5.0 }}
[stub]
tables = true
[sensors]
map = {{ net = "AN1", part = "components/sensors/map_gm_1bar.toml" }}
tps1 = {{ net = "AN4", part = "components/sensors/tps_track1.toml" }}
pps1 = {{ net = "AN5", part = "components/sensors/pedal_track1.toml" }}
clt = {{ net = "AN2", part = "components/sensors/ntc_gm.toml" }}
iat = {{ net = "AN3", part = "components/sensors/ntc_gm.toml" }}
[[profile]]
at = "0s"
load = {{ mode = "free" }}
{start}
[[profile]]
at = "0.5s"
starter = true
[[profile]]
at = "3s"
starter = false
expect_running = true
{tail}"#))
}

fn simulate(text: &str) -> Run {
    let c = RunConfig::parse(text, "tables test").unwrap();
    let out = std::env::temp_dir().join(format!("lughesen-tab-{}-{}", std::process::id(), N.fetch_add(1, Ordering::SeqCst)));
    let s = run_one(&c, &crate_dir(), &out, &|b: &Board, p: &PlantInfo| StubFirmware::new({ let mut sc = StubConfig::for_plant(p); c.stub.apply(&mut sc); sc }, b)).unwrap();
    let f = |s: &str| s.parse::<f64>().unwrap_or(f64::NAN);
    let cycles = rows(&out.join("combustion.csv"), &["time_s", "lambda", "misfire", "spark_mj"]).iter()
        .map(|r| Cycle { t: f(&r[0]), lambda: f(&r[1]), misfire: r[2].clone(), spark_mj: f(&r[3]) }).collect();
    let rpm = rows(&out.join("engine.csv"), &["time_s", "rpm"]).iter().map(|r| (f(&r[0]), f(&r[1]))).collect();
    let _ = std::fs::remove_dir_all(&out);
    Run { s, cycles, rpm }
}

/// A segment holding the engine at a speed.
fn at(t: &str, rpm: f64, throttle: f64) -> String {
    format!("[[profile]]\nat = \"{t}\"\nthrottle_deg = {throttle}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}\n")
}

fn report(bad: Vec<String>) { assert!(bad.is_empty(), "{bad:#?}"); }

/// Nothing may ever fail these.
fn sound(r: &Run) -> Result<(), String> { sound_but_for(r, "") }

fn sound_but_for(r: &Run, but: &str) -> Result<(), String> {
    for n in ["stall", "spark_phase", "coil_overdwell", "weak_spark", "crank_position", "scheduling", "sensor_false_fault", "driver_current", "injector_pulse"] {
        if n != but && r.failed(n) { return Err(r.detail(n)); }
    }
    Ok(())
}

#[test]
fn engines_start_and_settle_at_idle_near_their_target() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| CORNERS.map(|c| (*e, c))).collect();
    report(jobs.par_iter().filter_map(|&((e, _), corner)| {
        let r = run_idling(e, &format!("duration = \"44s\"\ncorner = \"{corner}\""), "", "");
        // after-start enrichment is over by 42 s; the target is lambda 1
        let l = mean(&r.lambdas(42.0, 44.0));
        let v: Vec<f64> = r.rpm.iter().filter(|x| x.0 > 40.0).map(|x| x.1).collect();
        let (lo, hi) = v.iter().fold((f64::MAX, 0f64), |a, &x| (a.0.min(x), a.1.max(x)));
        println!("{e} {corner}: lambda {l:.3}, {lo:.0} to {hi:.0} rpm");
        // a 10 % dead-time spread is worth 4 % of an idle pulse; closed-loop control will take it out
        let tol = if corner == "typ" { 0.02 } else { 0.08 };
        let ok = sound(&r).and_then(|_| if (l - 1.0).abs() < tol { Ok(()) } else { Err(format!("lambda {l:.3}")) })
            .and_then(|_| if (hi - lo) / mean(&v) < 0.15 { Ok(()) } else { Err(format!("idle wanders {lo:.0} to {hi:.0} rpm")) })
            // with port walls unlike the ones tuned for, a few cycles of the start flare may be too rich or lean
            .and_then(|_| if r.misfires(0.0).len() <= if corner == "typ" { 0 } else { 8 } && r.misfires(3.0).is_empty() { Ok(()) } else { Err(format!("misfires {:?}", r.misfires(0.0))) });
        ok.err().map(|m| format!("{e} {corner}: {m}"))
    }).collect());
}

#[test]
fn full_load_is_fuelled_to_target_and_the_throttle_can_be_snapped() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| CORNERS.iter().flat_map(move |c| [1500.0, 5800.0].map(|n| (*e, *c, n)))).collect();
    report(jobs.par_iter().filter_map(|&((e, th), corner, rpm)| {
        // held from the start, through 900 rpm: the bench's speed hold is a step
        let then = at("1.3s", 900.0, th) + &at("30s", rpm, 15.0) + &at("33s", rpm, 15.0) + &at("33.1s", rpm, 83.0) + &at("34s", rpm, 83.0) + &at("34.1s", rpm, 15.0);
        let r = run(e, th, &format!("duration = \"36s\"\ncorner = \"{corner}\""), "", &then, "");
        let l = mean(&r.lambdas(33.6, 34.0));
        let leanest = r.lambdas(33.0, 34.0).into_iter().fold(0.0, f64::max);
        let (opening, closing) = (r.misfires(3.0).iter().filter(|c| c.t < 34.0).count(), r.misfires(34.0).len());
        println!("{e} {corner} {rpm}: lambda {l:.3} at full load, leanest on opening {leanest:.2}, {opening} misfires; {closing} after closing");
        let tol = if corner == "typ" { 0.02 } else { 0.06 };
        let ok = sound(&r).and_then(|_| if (l / 0.88 - 1.0).abs() < tol { Ok(()) } else { Err(format!("lambda {l:.3}")) })
            // Closing it from high speed leaves a full-load film behind: too rich to burn for a few turns of the engine, as on
            // a real one. It must be over within a second.
            .and_then(|_| if opening <= 2 && r.misfires(35.1).is_empty() { Ok(()) } else { Err(format!("misfires {:?}", r.misfires(3.0))) });
        ok.err().map(|m| format!("{e} {corner} {rpm}: {m}"))
    }).collect());
}

#[test]
fn dwell_follows_the_battery() {
    let jobs: Vec<_> = CORNERS.iter().flat_map(|c| [8.0, 10.0, 12.0, 14.0, 15.5].map(|v| (*c, v))).collect();
    report(jobs.par_iter().filter_map(|&(corner, v)| {
        let r = run("ford_bob", 0.7, &format!("duration = \"5s\"\ncorner = \"{corner}\""), "", &(at("2.9s", 900.0, 15.0) + &at("3s", 3000.0, 15.0) + &format!("vbat = {v:.1}\n")), "");
        let e: Vec<f64> = r.cycles.iter().filter(|c| c.t > 3.5).map(|c| c.spark_mj).collect();
        let (lo, hi) = e.iter().fold((f64::MAX, 0f64), |a, &x| (a.0.min(x), a.1.max(x)));
        println!("{corner} {v} V: {lo:.0} to {hi:.0} mJ");
        sound(&r).and_then(|_| if lo > 22.0 { Ok(()) } else { Err(format!("spark {lo:.0} mJ")) }).err().map(|m| format!("{corner} {v} V: {m}"))
    }).collect());
}

#[test]
fn a_broken_sensor_is_reported_and_the_engine_pulls_on() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| ["AN1", "AN4", "AN2", "AN3", "VBATT_SNS"].into_iter()
        .flat_map(move |n| ["short_gnd", "short5v", "open"].map(|k| (*e, n, k)))).collect();
    report(jobs.par_iter().filter_map(|&((e, th), net, kind)| {
        let fault = format!("[[sensor_fault]]\nnet = \"{net}\"\nkind = \"{kind}\"\nat = \"5s\"\n");
        let r = run(e, th, "duration = \"7s\"", "", &(at("1.3s", 900.0, th) + &at("4s", 3000.0, 15.0)), &fault);
        let l = r.lambdas(4.9, 7.0);
        let (lo, hi) = l.iter().fold((f64::MAX, 0f64), |a, &x| (a.0.min(x), a.1.max(x)));
        let ok = sound(&r).and_then(|_| if r.failed("sensor_fault_detect") { Err(r.detail("sensor_fault_detect")) } else { Ok(()) })
            .and_then(|_| if lo > 0.7 && hi < 1.25 && r.misfires(4.5).is_empty() { Ok(()) } else { Err(format!("lambda {lo:.2} to {hi:.2}, {} misfires", r.misfires(4.5).len())) });
        ok.err().map(|m| format!("{e} {net} {kind}: {m}"))
    }).collect());
}

#[test]
fn idling_without_a_sensor_supply_or_manifold_sensor() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| [("", "supply_short"), ("AN1", "short_gnd"), ("AN1", "short5v")].map(|f| (*e, f))).collect();
    report(jobs.par_iter().filter_map(|&((e, _), (net, kind))| {
        let r = run_idling(e, "duration = \"8s\"", "", &format!("[[sensor_fault]]\nnet = \"{net}\"\nkind = \"{kind}\"\nat = \"4s\"\n"));
        // The bench idles at about 20 kPa, so a grounded sensor is told from vacuum only once the speed has dropped: a few
        // lean cycles.
        // by the check, which knows a fuel cut: without its throttle position the engine is held back by one
        let n = r.s.checks.iter().find(|c| c.name == "misfire").map_or(0, |c| c.violations);
        println!("{e} {kind}: {n} misfires, {:.0} rpm after", r.mean_rpm(6.0));
        sound(&r).and_then(|_| if n <= 4 && r.mean_rpm(6.0) > 500.0 { Ok(()) } else { Err(format!("{n} misfires, {:.0} rpm", r.mean_rpm(6.0))) })
            .err().map(|m| format!("{e} {kind}: {m}"))
    }).collect());
}

/// Typical port walls, from frost to hot.
#[test]
fn starts_from_frost_to_hot() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| [-20.0, 0.0, 20.0, 50.0, 100.0].map(|c| (*e, c))).collect();
    report(jobs.par_iter().filter_map(|&((e, _), clt)| {
        let r = run_idling(e, "duration = \"8s\"", &format!("clt_c = {clt:.1}\niat_c = {:.1}", f64::min(clt, 25.0)), "");
        let l = mean(&r.lambdas(6.0, 8.0));
        println!("{e} {clt} degC: {:.0} rpm, lambda {l:.2}, {} misfires", r.mean_rpm(6.0), r.misfires(0.0).len());
        // in frost the flare leaves the ports far too wet for a turn or two: two misfires a cylinder on the V8
        let most = if clt < 0.0 { 16 } else { 8 };
        // a long cranking pulse is still open when a frozen engine fires and speeds up
        let ok = if clt > 0.0 { sound(&r) } else { sound_but_for(&r, "injector_pulse") };
        ok.and_then(|_| if r.mean_rpm(6.0) > 600.0 && (0.85..1.02).contains(&l) && r.misfires(0.0).len() <= most && r.misfires(3.0).is_empty() { Ok(()) }
            else { Err(format!("{:.0} rpm, lambda {l:.2}, misfires {:?}", r.mean_rpm(6.0), r.misfires(0.0))) }).err().map(|m| format!("{e} {clt} degC: {m}"))
    }).collect());
}

/// How wrong the tune's idea of the port walls may be (all of it at once, in units of its assumed spread) for a start at 20 degC.
#[test]
fn a_cool_start_forgives_a_wrong_guess_of_the_film() {
    let jobs: Vec<_> = ENGINES.iter().flat_map(|e| [-0.5, 0.5].map(|k| (*e, k))).collect();
    report(jobs.par_iter().filter_map(|&((e, th), k)| {
        let margin: String = ["stick_scale", "dry_scale", "lost_scale", "rise_k"].iter().map(|p| format!("[[margin]]\nparam = \"engine.film.{p}\"\nk = {k:.1}\n")).collect();
        let r = run(e, th * 1.6, "duration = \"5s\"", "clt_c = 20.0\niat_c = 20.0", "", &margin);
        sound(&r).err().map(|m| format!("{e} {k}: {m}"))
    }).collect());
}

#[test]
fn full_throttle_while_cranking_clears_a_flooded_engine() {
    let r = run("ford_bob", 82.0, "duration = \"1.2s\"", "", "", "");
    assert!(r.cycles.len() > 4 && r.cycles.iter().all(|c| c.lambda.is_infinite()), "no fuel at full throttle");
}

#[test]
fn a_tune_needs_a_plain_throttle() {
    let c = RunConfig::parse("duration = \"1s\"\nseed = 1\nboard = \"boards/generic.toml\"\n[engine]\nfile = \"engines/ford_bob.toml\"\nintake = \"itb\"\n[stub]\ntables = true\n", "t").unwrap();
    let e = run_one(&c, &crate_dir(), &std::env::temp_dir().join("lughesen-tab-none"), &|b: &Board, p: &PlantInfo| StubFirmware::new(StubConfig::for_plant(p), b)).unwrap_err();
    assert!(format!("{e:#}").contains("tables"), "{e:#}");
}
