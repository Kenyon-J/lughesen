//! Idle speed control on the bench: the firmware's own electronic throttle, pedal and spark, from key-on.
use lughesen_core::table::Curve;
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::{RunSummary, run_one}, stub_fw::{StubConfig, StubFirmware}};
use rayon::prelude::*;
use std::{cell::Cell, path::Path, sync::atomic::{AtomicUsize, Ordering}};

const ENGINES: [&str; 3] = ["ford_bob", "gm_ls1", "mazda_bp4w"];
const CORNERS: [&str; 3] = ["min", "typ", "max"];

struct Run { s: RunSummary, /// time, rpm, throttle angle, gas torque
    trace: Vec<[f64; 4]>, misfires: Vec<f64>, target: f64 }

impl Run {
    fn between(&self, t0: f64, t1: f64) -> impl Iterator<Item = &[f64; 4]> { self.trace.iter().filter(move |x| x[0] >= t0 && x[0] < t1) }
    fn mean(&self, col: usize, t0: f64, t1: f64) -> f64 {
        let (n, sum) = self.between(t0, t1).fold((0, 0.0), |(n, s), x| (n + 1, s + x[col]));
        sum / n as f64
    }
    fn lowest(&self, t0: f64, t1: f64) -> f64 { self.between(t0, t1).map(|x| x[1]).fold(f64::MAX, f64::min) }
    fn highest(&self, t0: f64, t1: f64) -> f64 { self.between(t0, t1).map(|x| x[1]).fold(0.0, f64::max) }

    /// Alive, on target and steady over the stretch.
    fn idles(&self, t0: f64, t1: f64) -> Result<(), String> {
        self.sound()?;
        let (m, lo, hi) = (self.mean(1, t0, t1), self.lowest(t0, t1), self.highest(t0, t1));
        if (m - self.target).abs() < 30.0 && (hi - lo) / m < 0.15 { Ok(()) } else { Err(format!("{lo:.0} to {hi:.0} rpm, mean {m:.0}, for {:.0}", self.target)) }
    }
    fn sound(&self) -> Result<(), String> {
        for n in ["stall", "spark_phase", "coil_overdwell", "weak_spark", "crank_position", "scheduling", "sensor_false_fault", "bridge_current", "dbw_tracking"] {
            if let Some(c) = self.s.checks.iter().find(|c| c.name == n && !c.passed) { return Err(format!("{n} x{} {:?}", c.violations, c.detail)); }
        }
        Ok(())
    }
}

static N: AtomicUsize = AtomicUsize::new(0);

/// A start with the pedal up, at `clt` degC; the key is on for half a second before the starter turns, and is let go at 3 s. `then`: more profile.
fn run(engine: &str, corner: &str, clt: f64, seconds: f64, then: &str) -> Run {
    let text = format!(r#"seed = 1
duration = "{seconds}s"
corner = "{corner}"
board = "boards/generic.toml"
record_events = false
[engine]
fuel_film = {}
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
clt_c = {clt:.1}
iat_c = {:.1}
[[profile]]
at = "0.5s"
starter = true
[[profile]]
at = "3s"
starter = false
expect_running = true
{then}"#, film_in_play(corner, clt), clt.min(25.0));
    let c = RunConfig::parse(&text, "idle test").unwrap();
    let base = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = std::env::temp_dir().join(format!("lughesen-idle-{}-{}", std::process::id(), N.fetch_add(1, Ordering::SeqCst)));
    let target = Cell::new(0.0);
    let s = run_one(&c, base, &out, &|b: &Board, p: &PlantInfo| {
        let speeds: Curve<8> = p.tune.as_ref().unwrap().features.idle.expect("idle control in the base tune").target_rpm;
        target.set(speeds.at(clt as f32) as f64);
        StubFirmware::new({ let mut sc = StubConfig::for_plant(p); c.stub.apply(&mut sc); sc }, b)
    }).unwrap();
    let csv = |file: &str, cols: &[&str]| -> Vec<Vec<String>> {
        let text = std::fs::read_to_string(out.join(file)).unwrap();
        let head: Vec<&str> = text.lines().next().unwrap().split(',').collect();
        let at: Vec<usize> = cols.iter().map(|c| head.iter().position(|h| h == c).unwrap()).collect();
        text.lines().skip(1).map(|l| { let f: Vec<&str> = l.split(',').collect(); at.iter().map(|&i| f[i].into()).collect() }).collect()
    };
    let trace = csv("engine.csv", &["time_s", "rpm", "throttle_deg", "torque_gas_nm"]).iter().map(|r| std::array::from_fn(|i| r[i].parse().unwrap())).collect();
    let misfires = csv("combustion.csv", &["time_s", "misfire"]).iter().filter(|r| !matches!(r[1].as_str(), "" | "none" | "no_fuel")).map(|r| r[0].parse().unwrap()).collect();
    let _ = std::fs::remove_dir_all(&out);
    Run { s, trace, misfires, target: target.get() }
}

/// Runs every case and lists the ones that went wrong.
fn all<C: Sync + std::fmt::Debug>(cases: Vec<C>, f: impl Fn(&C) -> Result<(), String> + Sync) {
    let bad: Vec<String> = cases.par_iter().filter_map(|c| f(c).err().map(|e| format!("{c:?}: {e}"))).collect();
    assert!(bad.is_empty(), "{} of {} {bad:#?}", bad.len(), cases.len());
}

/// Every engine with every corner of its parts, at each of these temperatures.
fn everywhere(clt: &[f64]) -> Vec<(&'static str, &'static str, f64)> {
    ENGINES.iter().flat_map(|e| CORNERS.iter().flat_map(move |c| clt.iter().map(move |t| (*e, *c, *t)))).collect()
}

/// A cold engine whose port walls are unlike the ones its tune was made for floods or starves while cranking, before idle
/// control has a say (docs/firmware/2026-12-29-idle-design.md). That is for the fuel tune; the idle is tested without it.
fn film_in_play(corner: &str, clt: f64) -> bool { corner == "typ" || clt > 45.0 }

fn segment(at: f64, what: &str) -> String { format!("[[profile]]\nat = \"{at}s\"\n{what}\n") }

#[test]
fn holds_its_speed_on_every_engine_cold_and_hot() {
    all(everywhere(&[-20.0, 0.0, 20.0, 50.0, 90.0]), |&(e, c, clt)| {
        let r = run(e, c, clt, 14.0, "");
        println!("{e} {c} {clt}: {:.0} for {:.0} rpm, lowest {:.0}, flare {:.0}, {:.2} deg, {} misfires", r.mean(1, 11.0, 14.0), r.target, r.lowest(2.0, 14.0), r.highest(1.0, 4.0), r.mean(2, 11.0, 14.0), r.misfires.len());
        r.idles(11.0, 14.0)?;
        if r.misfires.iter().any(|t| *t > 5.0) { return Err(format!("misfires at {:?}", r.misfires)); }
        Ok(())
    });
}

/// An alternator or air conditioning compressor switches in, and out again.
#[test]
fn carries_a_load_it_was_not_told_about() {
    all(everywhere(&[20.0, 90.0]), |&(e, c, clt)| {
        let r = run(e, c, clt, 20.0, &(segment(11.0, "load = { mode = \"brake\", nm = 10.0 }") + &segment(16.0, "load = { mode = \"free\" }")));
        println!("{e} {c} {clt}: {:.0} rpm, down to {:.0}, up to {:.0}", r.target, r.lowest(11.0, 14.0), r.highest(16.0, 20.0));
        r.idles(14.0, 16.0)?;
        r.idles(18.5, 20.0)?;
        if r.lowest(11.0, 14.0) < 0.7 * r.target { return Err(format!("dips to {:.0}", r.lowest(11.0, 14.0))); }
        Ok(())
    });
}

/// At -20 degC the blip leaves the ports wet for some 12 s. Until they are dry the speed hunts; it must not stall.
#[test]
fn comes_back_to_idle_after_the_pedal() {
    all(everywhere(&[-20.0, 20.0, 90.0]), |&(e, c, clt)| {
        let dry = if clt < 0.0 { 34.0 } else { 15.0 };
        let r = run(e, c, clt, dry + 3.0, &(segment(9.0, "pedal = 0.0") + &segment(9.01, "pedal = 50.0") + &segment(9.5, "pedal = 50.0") + &segment(9.51, "pedal = 0.0")));
        println!("{e} {c} {clt}: up to {:.0}, down to {:.0} for {:.0} rpm", r.highest(9.0, 11.0), r.lowest(9.5, dry), r.target);
        r.idles(dry, dry + 3.0)?;
        if r.highest(9.0, 11.0) < r.target + 700.0 { return Err("the pedal does nothing".into()); }
        if r.lowest(9.5, dry) < 0.65 * r.target { return Err(format!("dips to {:.0}", r.lowest(9.5, dry))); }
        Ok(())
    });
}

/// Judged by torque: near the closed stop the spark does much of the work and the plate hardly moves. Touching the pedal
/// already gives torque, since idle lets its reserve go, so the pedal's own share shows between two small openings.
#[test]
fn the_pedal_has_no_dead_travel_and_reaches_full_throttle() {
    all(ENGINES.to_vec(), |&e| {
        // pedal and speed go in straight lines from one entry to the next
        let r = run(e, "typ", 90.0, 16.0, &[(7.0, 1000.0, 0.0), (9.0, 1000.0, 0.0), (9.01, 1000.0, 3.0), (11.0, 1000.0, 3.0), (11.01, 1000.0, 5.0), (13.0, 1000.0, 5.0), (13.5, 3000.0, 100.0)]
            .map(|(at, rpm, pedal)| segment(at, &format!("pedal = {pedal:.1}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}"))).concat());
        let (up, touched, a_little, floor) = (r.mean(3, 8.0, 9.0), r.mean(3, 10.0, 11.0), r.mean(3, 12.0, 13.0), r.mean(2, 15.0, 16.0));
        let seen = format!("{up:.1} Nm, {touched:.1} Nm, {a_little:.1} Nm, {floor:.1} deg");
        println!("{e}: {seen}");
        if touched > up && a_little > touched + 1.0 && floor > 80.0 { Ok(()) } else { Err(seen) }
    });
}

/// Without a position the motor lets go and the springs hold the plate where the engine still runs.
#[test]
fn a_lost_throttle_position_leaves_the_plate_to_its_springs() {
    all(ENGINES.iter().flat_map(|e| ["short_gnd", "short5v", "open"].map(|k| (*e, k))).collect(), |&(e, kind)| {
        let r = run(e, "typ", 90.0, 9.0, &format!("[[sensor_fault]]\nnet = \"AN4\"\nkind = \"{kind}\"\nat = \"6s\"\n"));
        let limp = r.mean(2, 7.5, 9.0);
        println!("{e} {kind}: {limp:.1} deg, {:.0} rpm", r.mean(1, 7.5, 9.0));
        if let Some(c) = r.s.checks.iter().find(|c| ["stall", "sensor_fault_detect"].contains(&c.name) && !c.passed) { return Err(format!("{} {:?}", c.name, c.detail)); }
        if (limp - 7.0).abs() < 1.0 && r.highest(6.0, 9.0) < 5500.0 { Ok(()) } else { Err(format!("{limp:.1} deg, {:.0} rpm", r.highest(6.0, 9.0))) }
    });
}
