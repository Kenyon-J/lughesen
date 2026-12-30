//! A simulated engine whose throttle, pedal, fuel and spark are all the firmware's, from key-on.
#![allow(dead_code)] // each test file uses its own part
use lughesen_core::table::Curve;
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::{RunSummary, run_one}, stub_fw::{StubConfig, StubFirmware}};
use rayon::prelude::*;
use std::{cell::{Cell, RefCell}, path::Path, sync::atomic::{AtomicUsize, Ordering}};

pub const ENGINES: [&str; 3] = ["ford_bob", "gm_ls1", "mazda_bp4w"];
pub const CORNERS: [&str; 3] = ["min", "typ", "max"];

pub struct Run {
    pub s: RunSummary,
    /// Time, rpm, throttle angle, gas torque.
    pub trace: Vec<[f64; 4]>,
    pub misfires: Vec<f64>,
    /// Time and lambda of every cycle that had fuel, from the walls or the injector.
    pub lambda: Vec<[f64; 2]>,
    pub injections: Vec<f64>,
    /// The same for each firing position.
    pub injections_of: Vec<Vec<f64>>,
    pub charges: Vec<Charge>,
    /// Idle speed for this coolant.
    pub target: f64,
}

/// What became of one cylinder's charge.
pub struct Charge {
    pub t: f64,
    /// Firing position.
    pub position: usize,
    pub lambda: f64,
    /// Empty when it burned.
    pub misfire: String,
}

impl Run {
    pub fn between(&self, t0: f64, t1: f64) -> impl Iterator<Item = &[f64; 4]> { self.trace.iter().filter(move |x| x[0] >= t0 && x[0] < t1) }
    pub fn mean(&self, col: usize, t0: f64, t1: f64) -> f64 {
        let (n, sum) = self.between(t0, t1).fold((0, 0.0), |(n, s), x| (n + 1, s + x[col]));
        sum / n as f64
    }
    /// When each firing position gets its first fuel after this moment.
    pub fn fuel_returns(&self, after: f64) -> Vec<f64> { self.injections_of.iter().filter_map(|t| t.iter().copied().find(|t| *t > after)).collect() }
    /// Charges too rich to burn over the stretch.
    pub fn flooded(&self, t0: f64, t1: f64) -> usize { self.charges.iter().filter(|c| c.t >= t0 && c.t < t1 && c.misfire == "rich").count() }
    /// Injections over the stretch.
    pub fn injected(&self, t0: f64, t1: f64) -> usize { self.injections.iter().filter(|t| **t >= t0 && **t < t1).count() }
    pub fn lowest(&self, t0: f64, t1: f64) -> f64 { self.between(t0, t1).map(|x| x[1]).fold(f64::MAX, f64::min) }
    pub fn highest(&self, t0: f64, t1: f64) -> f64 { self.between(t0, t1).map(|x| x[1]).fold(0.0, f64::max) }

    /// Alive, on target and steady over the stretch.
    pub fn idles(&self, t0: f64, t1: f64) -> Result<(), String> {
        self.sound()?;
        let (m, lo, hi) = (self.mean(1, t0, t1), self.lowest(t0, t1), self.highest(t0, t1));
        if (m - self.target).abs() < 30.0 && (hi - lo) / m < 0.15 { Ok(()) } else { Err(format!("{lo:.0} to {hi:.0} rpm, mean {m:.0}, for {:.0}", self.target)) }
    }
    pub fn sound(&self) -> Result<(), String> {
        for n in ["stall", "fuel_cut", "spark_phase", "coil_overdwell", "weak_spark", "crank_position", "scheduling", "sensor_false_fault", "bridge_current", "dbw_tracking"] {
            if let Some(c) = self.s.checks.iter().find(|c| c.name == n && !c.passed) { return Err(format!("{n} x{} {:?}", c.violations, c.detail)); }
        }
        Ok(())
    }
}

static N: AtomicUsize = AtomicUsize::new(0);

/// A start with the pedal up, at `clt` degC; the key is on for half a second before the starter turns, and is let go at 3 s. `then`: more profile.
pub fn run(engine: &str, corner: &str, clt: f64, seconds: f64, then: &str) -> Run { run_with("", engine, corner, clt, seconds, then) }

/// The same with other parts on the engine: lines for the `[engine]` section.
pub fn run_with(parts: &str, engine: &str, corner: &str, clt: f64, seconds: f64, then: &str) -> Run {
    let c = RunConfig::parse(&config(parts, engine, corner, clt, seconds, then), "idle test").unwrap();
    let base = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = out_dir();
    let target = Cell::new(0.0);
    let order = RefCell::new(vec![]);
    let s = run_one(&c, base, &out, &|b: &Board, p: &PlantInfo| {
        let speeds: Curve<8> = p.tune.as_ref().unwrap().settings.features.idle.get().expect("idle control in the base tune").target_rpm;
        order.replace(p.firing_order.clone());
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
    let lambda = csv("combustion.csv", &["time_s", "lambda"]).iter().map(|r| [r[0].parse().unwrap(), r[1].parse().unwrap()]).filter(|r: &[f64; 2]| r[1].is_finite()).collect();
    let injected = csv("cycles.csv", &["time_s", "kind", "output"]);
    let injected = || injected.iter().filter(|r| r[1] == "injection").map(|r| (r[0].parse::<f64>().unwrap(), &r[2]));
    let injections = injected().map(|(t, _)| t).collect();
    // the board's injectors are wired in firing order
    let order = order.into_inner();
    let injections_of = (1..=order.len()).map(|k| { let net = format!("INJ{k}_CMD"); injected().filter(|(_, n)| **n == net).map(|(t, _)| t).collect() }).collect();
    let charges = csv("combustion.csv", &["time_s", "cylinder", "lambda", "misfire"]).into_iter().map(|r| {
        let cylinder: u32 = r[1].parse().unwrap();
        Charge { t: r[0].parse().unwrap(), position: order.iter().position(|n| *n == cylinder).unwrap(), lambda: r[2].parse().unwrap(), misfire: r[3].clone() }
    }).collect();
    let _ = std::fs::remove_dir_all(&out);
    Run { s, trace, misfires, lambda, injections, injections_of, charges, target: target.get() }
}

pub fn out_dir() -> std::path::PathBuf { std::env::temp_dir().join(format!("lughesen-idle-{}-{}", std::process::id(), N.fetch_add(1, Ordering::SeqCst))) }

/// The run file of `run_with`.
pub fn config(parts: &str, engine: &str, corner: &str, clt: f64, seconds: f64, then: &str) -> String {
    format!(r#"seed = 1
duration = "{seconds}s"
corner = "{corner}"
board = "boards/generic.toml"
record_events = false
[engine]
fuel_film = {}
file = "engines/{engine}.toml"
log_period = "10ms"
{parts}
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
{then}"#, film_in_play(corner, clt), clt.min(25.0))
}

/// Runs every case and lists the ones that went wrong.
pub fn all<C: Sync + std::fmt::Debug>(cases: Vec<C>, f: impl Fn(&C) -> Result<(), String> + Sync) {
    let bad: Vec<String> = cases.par_iter().filter_map(|c| f(c).err().map(|e| format!("{c:?}: {e}"))).collect();
    assert!(bad.is_empty(), "{} of {} {bad:#?}", bad.len(), cases.len());
}

/// Every engine with every corner of its parts, at each of these temperatures.
pub fn everywhere(clt: &[f64]) -> Vec<(&'static str, &'static str, f64)> {
    ENGINES.iter().flat_map(|e| CORNERS.iter().flat_map(move |c| clt.iter().map(move |t| (*e, *c, *t)))).collect()
}

/// A cold engine whose port walls are unlike the ones its tune was made for floods or starves while cranking, before idle
/// control has a say (docs/firmware/2026-12-29-idle-design.md). That is for the fuel tune; the idle is tested without it.
pub fn film_in_play(corner: &str, clt: f64) -> bool { corner == "typ" || clt > 45.0 }

pub fn segment(at: f64, what: &str) -> String { format!("[[profile]]\nat = \"{at}s\"\n{what}\n") }

/// Held at a speed, as a car in gear holds it; pedal and speed go in straight lines from one entry to the next.
pub fn driven(points: &[(f64, f64, f64)]) -> String {
    points.iter().map(|(at, rpm, p)| segment(*at, &format!("pedal = {p:.1}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}"))).collect()
}
