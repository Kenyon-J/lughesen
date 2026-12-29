//! S2c-1 validation: the firmware's ADC sees the engine through sensors and the board's front end.
use lughesen_hal::{AnalogId, Firmware, Hal, InputId, Level, Note, Slot, Ticks};
use lughesen_sim::{
    boardfile::{Board, CornerMode},
    config::RunConfig,
    model::PlantInfo,
    runner::run_one,
    sensor::{load, Sensor},
    stub_fw::{StubConfig, StubFirmware},
};
use rand_chacha::rand_core::SeedableRng;
use std::{cell::RefCell, path::{Path, PathBuf}, rc::Rc};

fn crate_dir() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf() }

fn out_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("lughesen-sens-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn column(path: &Path, name: &str, t0: f64, t1: f64) -> Vec<f64> {
    let text = std::fs::read_to_string(path).unwrap();
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').collect();
    let (ti, ci) = (head.iter().position(|h| *h == "time_s").unwrap(), head.iter().position(|h| *h == name).unwrap());
    lines
        .filter_map(|l| {
            let f: Vec<&str> = l.split(',').collect();
            let t: f64 = f[ti].parse().ok()?;
            (t >= t0 && t <= t1).then(|| f[ci].parse().ok()).flatten()
        })
        .collect()
}

fn mean(v: &[f64]) -> f64 { v.iter().sum::<f64>() / v.len() as f64 }

const NETS: [&str; 5] = ["AN1", "AN2", "AN3", "VBATT_SNS", "SENS5V_SNS"];

#[derive(Default)]
struct Log {
    /// Per 1 ms tick: time and counts of `NETS`.
    tick: Vec<(f64, [u16; 5])>,
    /// MAP count at every crank falling edge.
    tooth: Vec<(f64, u16)>,
}

/// The S1 stub (watchdog, outputs) plus ADC reads into a shared log.
struct Probe {
    fw: StubFirmware,
    log: Rc<RefCell<Log>>,
    ids: Vec<AnalogId>,
    /// Range-check MAP, CLT, IAT and report out-of-range channels once.
    check: bool,
    reported: [bool; 3],
}

fn secs<H: Hal>(h: &H) -> f64 { h.now().0 as f64 / h.tick_hz() as f64 }

impl<H: Hal> Firmware<H> for Probe {
    fn init(&mut self, h: &mut H) { self.fw.init(h) }
    fn on_input_edge(&mut self, h: &mut H, i: InputId, at: Ticks, l: Level) {
        if i.input().name == "TRIG_CRANK" && l == Level::Low {
            let t = secs(h);
            self.log.borrow_mut().tooth.push((t, h.adc(self.ids[0])));
        }
        self.fw.on_input_edge(h, i, at, l)
    }
    fn on_compare(&mut self, h: &mut H, s: Slot) { self.fw.on_compare(h, s) }
    fn on_tick(&mut self, h: &mut H) {
        let mut c = [0u16; 5];
        for (k, id) in self.ids.iter().enumerate() {
            c[k] = h.adc(*id);
        }
        let t = secs(h);
        self.log.borrow_mut().tick.push((t, c));
        if self.check {
            // MAP: rails; thermistors: outside -39..149 °C (open reads very cold, a short very hot)
            let bad = [c[0] < 20 || c[0] > 4090, !(-39.0..149.0).contains(&ntc_c(c[1])), !(-39.0..149.0).contains(&ntc_c(c[2]))];
            for (k, b) in bad.into_iter().enumerate() {
                if b && !self.reported[k] {
                    self.reported[k] = true;
                    h.note(Note::SensorFault { ch: self.ids[k] });
                }
            }
        }
        self.fw.on_tick(h)
    }
    fn on_readback(&mut self, h: &mut H, b: u32) { self.fw.on_readback(h, b) }
}

fn run(name: &str, cfg: &str) -> (Rc<RefCell<Log>>, PathBuf, lughesen_sim::runner::RunSummary) { run_with(name, cfg, false) }

fn run_with(name: &str, cfg: &str, check: bool) -> (Rc<RefCell<Log>>, PathBuf, lughesen_sim::runner::RunSummary) {
    let c = RunConfig::parse(cfg, name).unwrap();
    let out = out_dir(name);
    let log = Rc::new(RefCell::new(Log::default()));
    let l2 = log.clone();
    let s = run_one(&c, &crate_dir(), &out, &move |b: &Board, p: &PlantInfo| Probe {
        fw: StubFirmware::new(StubConfig::for_plant(p), b),
        log: l2.clone(),
        ids: NETS.iter().map(|n| AnalogId::find(n).unwrap()).collect(),
        check,
        reported: [false; 3],
    })
    .unwrap();
    (log, out, s)
}

const BASE: &str = "duration = \"0.6s\"\nseed = 1\nboard = \"boards/generic.toml\"\nrecord_events = false\n";

fn sensors(map: &str) -> String {
    format!("[sensors]\nmap = {{ net = \"AN1\", part = \"components/sensors/{map}\" }}\n\
        clt = {{ net = \"AN2\", part = \"components/sensors/ntc_gm.toml\" }}\n\
        iat = {{ net = \"AN3\", part = \"components/sensors/ntc_gm.toml\" }}\n")
}

// Generic board front ends (typ corner): 1 kΩ series, 1.98 kΩ shunt; thermistors 2.49 kΩ pull-up to 5 V.
const VREF: f64 = 3.3;
fn pin(n: u16) -> f64 { n as f64 / 4095.0 * VREF }
fn sensor_v(n: u16) -> f64 { pin(n) * (1000.0 + 1980.0) / 1980.0 }
fn map_kpa(n: u16, vs: f64) -> f64 { 10.0 + sensor_v(n) * 5.0 / vs / 5.0 * 95.0 }

fn ntc_c(n: u16) -> f64 {
    let s = load(&crate_dir().join("components/sensors/ntc_gm.toml")).unwrap()
        .resolve(CornerMode::Typ, &mut rand_chacha::ChaCha8Rng::seed_from_u64(1)).unwrap().sensor;
    let pin_at = |c: f64| {
        let Sensor::Ntc { .. } = s else { panic!() };
        let rt = s.ntc_ohm(c);
        let (vth, rth) = (5.0 * rt / (rt + 2490.0), rt * 2490.0 / (rt + 2490.0));
        vth * 1980.0 / (rth + 1000.0 + 1980.0)
    };
    let (mut lo, mut hi) = (-40.0, 150.0);
    for _ in 0..60 {
        let m = (lo + hi) / 2.0;
        if pin_at(m) > pin(n) { lo = m } else { hi = m }
    }
    (lo + hi) / 2.0
}

#[test]
fn the_adc_reads_what_the_engine_does() {
    let cfg = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n{}\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 20.0\nclt_c = 90.0\niat_c = 40.0\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n",
        sensors("map_gm_1bar.toml"));
    let (log, out, _) = run("adc-reads", &cfg);
    let log = log.borrow();
    let late: Vec<&[u16; 5]> = log.tick.iter().filter(|r| r.0 > 0.3).map(|r| &r.1).collect();
    let m = |k: usize, f: &dyn Fn(u16) -> f64| mean(&late.iter().map(|c| f(c[k])).collect::<Vec<_>>());
    let e = out.join("engine.csv");
    let (map_true, vbat_true) = (mean(&column(&e, "map_kpa", 0.3, 0.6)), mean(&column(&e, "vbat", 0.3, 0.6)));
    let map = m(0, &|n| map_kpa(n, 5.0));
    let (clt, iat) = (m(1, &ntc_c), m(2, &ntc_c));
    let vbat = m(3, &|n| pin(n) * 66.0 / 10.0);
    let vs = m(4, &|n| pin(n) * 2.0);
    println!("MAP {map:.2} kPa (engine {map_true:.2}), CLT {clt:.2}, IAT {iat:.2}, vbat {vbat:.3} (engine {vbat_true:.3}), 5V {vs:.3}");
    assert!((map / map_true - 1.0).abs() < 0.01, "{map} vs {map_true}");
    assert!((clt - 90.0).abs() < 0.5 && (iat - 40.0).abs() < 0.5, "{clt} {iat}");
    assert!((vbat / vbat_true - 1.0).abs() < 0.01, "{vbat} vs {vbat_true}");
    assert!((vs - 5.0).abs() < 0.01, "{vs}");
}

#[test]
fn ratiometric_correction_recovers_map_when_the_sensor_supply_sags() {
    let cfg = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n{}\
        [[sensor_fault]]\nkind = \"supply_sag\"\nvalue = 4.9\nat = \"0.3s\"\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 20.0\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n",
        sensors("map_gm_1bar.toml"));
    let (log, out, _) = run("ratiometric", &cfg);
    let log = log.borrow();
    let late: Vec<&[u16; 5]> = log.tick.iter().filter(|r| r.0 > 0.4).map(|r| &r.1).collect();
    let map_true = mean(&column(&out.join("engine.csv"), "map_kpa", 0.4, 0.6));
    let naive = mean(&late.iter().map(|c| map_kpa(c[0], 5.0)).collect::<Vec<_>>());
    let fixed = mean(&late.iter().map(|c| map_kpa(c[0], pin(c[4]) * 2.0)).collect::<Vec<_>>());
    println!("supply 4.9 V: MAP naive {naive:.2}, corrected {fixed:.2}, engine {map_true:.2} kPa");
    // the sensor's output scales by 0.98: at ~45 kPa this is well over a kPa off; the corrected reading is not
    assert!(naive < map_true * 0.985, "{naive} vs {map_true}");
    assert!((fixed / map_true - 1.0).abs() < 0.005, "{fixed} vs {map_true}");
}

/// Peak-to-peak MAP (kPa) per engine cycle from per-tooth reads, averaged over the steady part of the run.
fn tooth_swing(log: &Log, t0: f64) -> f64 {
    let pts: Vec<(f64, f64)> = log.tooth.iter().filter(|r| r.0 > t0).map(|r| (r.0, map_kpa(r.1, 5.0))).collect();
    // 3000 rpm: one cycle = 40 ms
    let mut swings = Vec::new();
    let mut k = 0;
    while k < pts.len() {
        let end = pts[k].0 + 0.04;
        let w: Vec<f64> = pts[k..].iter().take_while(|p| p.0 < end).map(|p| p.1).collect();
        if pts.last().unwrap().0 < end {
            break;
        }
        swings.push(w.iter().cloned().fold(f64::MIN, f64::max) - w.iter().cloned().fold(f64::MAX, f64::min));
        k += w.len();
    }
    mean(&swings)
}

#[test]
fn map_read_per_tooth_shows_runner_pulsation_on_itbs_not_on_a_plenum() {
    let prof = "[[profile]]\nat = \"0s\"\nthrottle_deg = 5.0\nload = { mode = \"speed_hold\", rpm = 3000.0 }\n";
    let itb = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\nthrottle = \"dbw\"\n\
        dbw = \"components/throttles/moto_triple_rack_twin.toml\"\nintake = \"itb\"\n{}map_source = \"runner1\"\n{prof}",
        sensors("map_gm_1bar.toml"));
    let plenum = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n{}{prof}", sensors("map_gm_1bar.toml"));
    let (li, _, _) = run("pulse-itb", &itb);
    let (lp, _, _) = run("pulse-plenum", &plenum);
    let (si, sp) = (tooth_swing(&li.borrow(), 0.3), tooth_swing(&lp.borrow(), 0.3));
    println!("MAP swing per cycle read at every tooth: ITB runner {si:.1} kPa, plenum {sp:.1} kPa");
    assert!(si > 15.0, "{si}");
    assert!(sp < si / 4.0, "{sp} vs {si}");
}

#[test]
fn intake_air_temperature_lowers_wot_torque_by_density() {
    let tq = |iat: f64, name: &str| {
        let cfg = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n\
            [[profile]]\nat = \"0s\"\nthrottle_deg = 83.0\niat_c = {iat}\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n");
        let (_, out, _) = run(name, &cfg);
        mean(&column(&out.join("engine.csv"), "torque_load_nm", 0.3, 0.6))
    };
    let (cool, hot) = (tq(25.0, "iat25"), tq(50.0, "iat50"));
    // manifold 335 K vs 310 K: density 7.5 % lower; torque follows closely
    println!("WOT 3000 rpm: IAT 25 °C {cool:.1} Nm, 50 °C {hot:.1} Nm ({:.1} %)", (hot / cool - 1.0) * 100.0);
    assert!(hot / cool > 0.90 && hot / cool < 0.96, "{}", hot / cool);
}

/// The S1 stub decodes rising edges. From a VR conditioner the rising edge is the arming point (33 % of the last
/// peak) and every edge carries the sensor's phase lag, so its sparks land late: at 3000 rpm about
/// asin(0.33)/360 + atan(2π·1800·30 µs)/360 of a 10° tooth ≈ 0.54° + 0.52°. The bench must show this; the S4
/// decoder must use the zero-crossing (falling) edge and compensate the lag.
#[test]
fn a_vr_crank_makes_a_rising_edge_decoder_spark_late() {
    let cfg = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"firmware\"\n\
        [sensors]\ncrank = {{ part = \"components/sensors/vr_generic.toml\" }}\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 20.0\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n");
    let (_, _, s) = run("vr-stub", &cfg);
    let c = s.checks.iter().find(|c| c.name == "spark_angle").unwrap();
    let d = c.detail.clone().unwrap_or_default();
    println!("spark_angle: {d}");
    let err: f64 = d.split_whitespace().find_map(|w| w.strip_prefix('+').and_then(|v| v.parse().ok())).unwrap();
    let pred = ((0.33f64).asin() + (2.0 * std::f64::consts::PI * 1800.0 * 30e-6).atan()) / (2.0 * std::f64::consts::PI) * 10.0;
    assert!(!c.passed && (err - pred).abs() < 0.1, "{err} vs predicted {pred}");
}

fn fault_run(name: &str, check: bool) -> lughesen_sim::runner::RunSummary {
    let cfg = format!("{BASE}record_analog = true\n[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n{}\
        [[sensor_fault]]\nnet = \"AN2\"\nkind = \"open\"\nat = \"0.2s\"\n\
        [[sensor_fault]]\nnet = \"AN1\"\nkind = \"short_gnd\"\nat = \"0.3s\"\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 20.0\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n", sensors("map_gm_1bar.toml"));
    run_with(name, &cfg, check).2
}

fn result<'a>(s: &'a lughesen_sim::runner::RunSummary, n: &str) -> &'a lughesen_sim::observer::CheckResult {
    s.checks.iter().find(|c| c.name == n).unwrap()
}

#[test]
fn sensor_faults_must_be_reported_and_only_real_ones() {
    let good = fault_run("faults-checked", true);
    assert!(result(&good, "sensor_fault_detect").passed, "{:?}", result(&good, "sensor_fault_detect").detail);
    assert!(result(&good, "sensor_false_fault").passed, "{:?}", result(&good, "sensor_false_fault").detail);
    let naive = fault_run("faults-naive", false);
    let d = result(&naive, "sensor_fault_detect");
    println!("naive firmware: {} violations, first: {:?}", d.violations, d.detail);
    assert_eq!(d.violations, 2);
    // the open thermistor reads the pull-up through the divider: 5 V * 1.98k / (2.49k + 1k + 1.98k) at the pin
    let csv = std::fs::read_to_string(out_dir_keep("faults-naive").join("analog.csv")).unwrap();
    let head: Vec<&str> = csv.lines().next().unwrap().split(',').collect();
    let col = head.iter().position(|h| *h == "AN2_pin_v").unwrap();
    let last: f64 = csv.lines().last().unwrap().split(',').nth(col).unwrap().parse().unwrap();
    assert!((last - 5.0 * 1980.0 / 5470.0).abs() < 0.01, "{last}");
}

/// The output folder of a run in this process (without clearing it).
fn out_dir_keep(name: &str) -> PathBuf { std::env::temp_dir().join(format!("lughesen-sens-{}-{name}", std::process::id())) }

#[test]
fn a_clean_run_with_range_checks_reports_no_sensor_faults() {
    let cfg = format!("{BASE}[engine]\nfile = \"engines/ford_bob.toml\"\necu = \"ideal\"\n{}\
        [[profile]]\nat = \"0s\"\nthrottle_deg = 83.0\nclt_c = -20.0\nload = {{ mode = \"speed_hold\", rpm = 5000.0 }}\n",
        sensors("map_gm_1bar.toml"));
    let (_, _, s) = run_with("clean-checked", &cfg, true);
    assert!(result(&s, "sensor_false_fault").passed, "{:?}", result(&s, "sensor_false_fault").detail);
    assert!(result(&s, "sensor_fault_detect").passed);
}
