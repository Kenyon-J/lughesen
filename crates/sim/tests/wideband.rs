//! S2c-3: the exhaust path and the wideband (L9780 + LSU 4.9) in the world (spec §5, §9.5, §9.6).
use lughesen_hal::*;
use lughesen_sim::{
    boardfile::Board,
    config::RunConfig,
    model::PlantInfo,
    runner::{run_one, run_one_with},
    stub_fw::{StubConfig, StubFirmware},
    wideband::l9780::{inreg, status},
    world::World,
};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

static N: AtomicUsize = AtomicUsize::new(0);

fn crate_dir() -> PathBuf { Path::new(env!("CARGO_MANIFEST_DIR")).to_path_buf() }

fn out_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("lughesen-wb-{}-{name}-{}", std::process::id(), N.fetch_add(1, Ordering::SeqCst)));
    let _ = std::fs::remove_dir_all(&d);
    d
}

const WB: &str = "[sensors]\nwideband = { part = \"components/sensors/lsu49.toml\" }\n";

/// A run of `dur` on the generic board: `top` keys, then the plant and other tables in `tables`.
fn config(dur: &str, top: &str, tables: &str) -> RunConfig {
    let text = format!("duration = \"{dur}\"\nseed = 1\nboard = \"boards/generic.toml\"\nrecord_events = false\n{top}\n{tables}");
    RunConfig::parse(&text, "wideband").unwrap()
}

const WHEEL: &str = "[wheel]\nrpm = 3000.0\nteeth = 36\nmissing = 1\ncam_angle_deg = 650.0\n";

fn ls1(rpm: f64, throttle: f64) -> String {
    format!("[engine]\nfile = \"engines/gm_ls1.toml\"\necu = \"ideal\"\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = {throttle}\nload = {{ mode = \"speed_hold\", rpm = {rpm} }}\n")
}

/// Status frame (REG = 0, CB = 10, power-on configuration), with the 20 µA clean current (which lifts the pin of a
/// cold, open reference cell to VCCA: no short to ground then) and the INRC short-to-ground diagnostic on.
fn status_frame(ccs: bool, stginrc: bool) -> u64 {
    let w = inreg::VCCSPD.put(0, 1);
    let w = inreg::VCCSCAP.put(w, 0b11_1111);
    let w = inreg::CB.put(w, 0b10);
    let w = inreg::CCS.put(w, if ccs { 0b0010 } else { 0 });
    inreg::STGINRC.put(w, stginrc as u64)
}

/// Reads WB_LAMBDA every tick and sends `frame` to the L9780 (keeping each status reply); drives the heater pin
/// low (heater on) at init when asked.
#[derive(Default)]
struct Probe {
    frame: Option<u64>,
    /// From the 12th tick on (after the first measurement cycle start, 10 ms, applied the first frame's deferred
    /// bits), send this frame instead.
    later: Option<u64>,
    ticks: u32,
    heater_on: bool,
    adc: Vec<u16>,
    rx: Vec<u64>,
}

impl<H: Hal> Firmware<H> for Probe {
    fn init(&mut self, hal: &mut H) {
        if self.heater_on {
            hal.set_now(OutputId::find("WB_HTR").unwrap(), Level::Low);
        }
    }
    fn on_input_edge(&mut self, _h: &mut H, _i: InputId, _a: Ticks, _l: Level) {}
    fn on_compare(&mut self, _h: &mut H, _s: Slot) {}
    fn on_tick(&mut self, hal: &mut H) {
        self.adc.push(hal.adc(AnalogId::find("WB_LAMBDA").unwrap()));
        self.ticks += 1;
        if let Some(f) = self.later.filter(|_| self.ticks > 11).or(self.frame) {
            hal.start_spi(SpiDev::find("WB_CS").unwrap(), &f.to_be_bytes()).unwrap();
        }
    }
    fn on_readback(&mut self, _h: &mut H, _b: u32) {}
    fn on_spi_done(&mut self, hal: &mut H, dev: SpiDev) {
        self.rx.push(u64::from_be_bytes(hal.spi_rx(dev).try_into().unwrap()));
    }
}

fn probe(p: impl Fn() -> Probe) -> impl Fn(&Board, &PlantInfo) -> Probe { move |_b, _i| p() }

#[test]
fn fvout_reaches_the_adc_and_the_heater_stays_off() {
    let c = config("30ms", "", &format!("{WB}{WHEEL}"));
    let mut seen = None;
    run_one_with(&c, &crate_dir(), &out_dir("fvout"), &probe(Probe::default), |w: &World<Probe>| {
        let s = w.hal.wb.sensor().expect("wideband fitted");
        let ref2 = s.lsu().b.ref2;
        seen = Some((w.fw.adc.clone(), ref2, s.lsu().temp_c(), s.heater_duty()));
    })
    .unwrap();
    let (adc, ref2, temp, duty) = seen.unwrap();
    // VCCS off: C3 parks at REF2, FVOUT = REF2 through RFVOUT/CFVOUT to the 3.3 V ADC
    let want = (ref2 / 3.3 * 4095.0).round();
    assert!(adc.len() >= 29 && adc.iter().all(|&n| (n as f64 - want).abs() <= 6.0), "{want} {adc:?}");
    assert_eq!(duty, 0.0, "the heater pin idles high (heater off)");
    assert!((temp - 24.85).abs() < 0.5, "{temp}");
    // without a wideband there is no FVOUT channel
    let mut adc0 = Vec::new();
    run_one_with(&config("5ms", "", WHEEL), &crate_dir(), &out_dir("nofvout"), &probe(Probe::default), |w: &World<Probe>| {
        assert!(w.hal.wb.sensor().is_none());
        adc0 = w.fw.adc.clone();
    })
    .unwrap();
    assert!(adc0.iter().all(|&n| n == 0));
}

#[test]
fn heater_pin_low_heats_the_sensor() {
    let c = config("200ms", "", &format!("{WB}{WHEEL}"));
    run_one_with(&c, &crate_dir(), &out_dir("heat"), &probe(|| Probe { heater_on: true, ..Default::default() }), |w: &World<Probe>| {
        let s = w.hal.wb.sensor().unwrap();
        assert_eq!(s.heater_duty(), 1.0);
        assert!(s.lsu().heater_v_eff() > 10.0, "{}", s.lsu().heater_v_eff());
        assert!(s.lsu().temp_c() > 30.0, "{}", s.lsu().temp_c());
    })
    .unwrap();
}

#[test]
fn delay_at_6000_wot_is_at_least_5x_shorter_than_at_idle() {
    let mut d = Vec::new();
    for (rpm, thr) in [(800.0, 2.0), (6000.0, 83.0)] {
        let c = config("600ms", "", &format!("{WB}{}", ls1(rpm, thr)));
        run_one_with(&c, &crate_dir(), &out_dir("delay"), &probe(Probe::default), |w: &World<Probe>| {
            let x = w.hal.wb.sensor().unwrap().exhaust();
            let last = *w.plant.exhaust().unwrap().last().unwrap();
            println!("{rpm} rpm: delay {:.2} ms, gas at tip {:.0} °C, EVO gas {:.0} K, {:.3} g air", x.delay_s() * 1e3,
                x.gas().t_gas_c, last.t_gas_k, last.m_air * 1e3);
            assert!(last.burned && (700.0..1900.0).contains(&last.t_gas_k), "{last:?}");
            d.push(x.delay_s());
        })
        .unwrap();
    }
    assert!(d[0] / d[1] >= 5.0, "{d:?}");
}

/// (time_s, column) from wideband.csv (an empty field, Ri with open cells, reads as infinity).
fn column(out: &Path, name: &str) -> Vec<(f64, f64)> {
    let text = std::fs::read_to_string(out.join("wideband.csv")).unwrap();
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').collect();
    let i = head.iter().position(|h| *h == name).unwrap_or_else(|| panic!("no column {name} in {head:?}"));
    lines.map(|l| {
        let f: Vec<&str> = l.split(',').collect();
        (f[0].parse().unwrap(), if f[i].is_empty() { f64::INFINITY } else { f[i].parse().unwrap() })
    }).collect()
}

#[test]
fn running_reads_the_charge_and_fuel_cut_reads_air() {
    let prof = "[[profile]]\nat = \"0s\"\nthrottle_deg = 20.0\nload = { mode = \"speed_hold\", rpm = 3000.0 }\n\
        [[profile]]\nat = \"600ms\"\nkey = false\n";
    let tables = format!("{WB}[engine]\nfile = \"engines/gm_ls1.toml\"\necu = \"ideal\"\nideal_lambda = 0.9\n{prof}");
    let c = config("1200ms", "record_wideband = true", &tables);
    let out = out_dir("cut");
    run_one(&c, &crate_dir(), &out, &|b: &Board, p: &PlantInfo| StubFirmware::new(StubConfig::for_plant(p), b)).unwrap();
    let tip = column(&out, "lambda_tip");
    let at = |t: f64| tip.iter().find(|r| r.0 >= t).unwrap().1;
    assert!((at(0.55) - 0.9).abs() < 0.01, "{}", at(0.55));
    assert!(at(1.19) > 5.0, "{}", at(1.19));
    let valves = column(&out, "lambda_valves");
    assert!(valves.last().unwrap().1 > 1e3, "fuel cut passes air: {:?}", valves.last());
}

#[test]
fn wideband_faults_reach_the_l9780_pins() {
    let cases = [
        ("heater_open", false, false, status::OCH),
        ("heater_short_gnd", false, false, status::STGH),
        ("heater_short_vbat", true, false, status::STBH),
        ("sensor_short_vbat", false, false, status::STBS3),
        ("sensor_short_gnd", false, true, status::STGRC),
    ];
    let watched = [status::OCH, status::STGH, status::STBH, status::STBS3, status::STGRC];
    for (kind, heater_on, stginrc, bit) in cases {
        for faulty in [false, true] {
            let fault = if faulty { format!("[[sensor_fault]]\nnet = \"WB_LAMBDA\"\nkind = \"{kind}\"\nat = \"15ms\"\n") } else { String::new() };
            let c = config("130ms", "", &format!("{WB}{WHEEL}{fault}")); // past the 100 ms report deadline
            // the clean current first, the INRC diagnostic once it is on (a driver's order)
            let fw = probe(move || Probe { frame: Some(status_frame(stginrc, false)), later: Some(status_frame(stginrc, stginrc)),
                heater_on, ..Default::default() });
            let sum = run_one_with(&c, &crate_dir(), &out_dir("fault"), &fw, |w: &World<Probe>| {
                let s = *w.fw.rx.last().unwrap();
                let set: Vec<u64> = watched.iter().map(|f| f.get(s)).collect();
                if faulty {
                    assert_eq!(bit.get(s), 1, "{kind}: {set:?}");
                } else {
                    assert!(set.iter().all(|&b| b == 0), "{kind} healthy: {set:?}");
                }
            })
            .unwrap();
            // the probe reports nothing: an injected fault goes unreported, and nothing is reported falsely
            let check = |n: &str| sum.checks.iter().find(|c| c.name == n).unwrap_or_else(|| panic!("no {n}")).passed;
            assert_eq!(check("wb_fault_detect"), !faulty, "{kind}");
            assert!(check("wb_false_fault") && check("sensor_fault_detect"), "{kind}");
        }
    }
}

#[test]
fn wideband_fault_needs_the_wideband_net() {
    let f = "[[sensor_fault]]\nnet = \"AN1\"\nkind = \"heater_open\"\nat = \"5ms\"\n";
    let c = config("5ms", "", &format!("{WB}{WHEEL}{f}"));
    let e = run_one(&c, &crate_dir(), &out_dir("fnet"), &probe(Probe::default)).unwrap_err();
    assert!(format!("{e:#}").contains("WB_LAMBDA"), "{e:#}");
    let f = "[[sensor_fault]]\nnet = \"WB_LAMBDA\"\nkind = \"heater_open\"\nat = \"5ms\"\n";
    assert!(run_one(&config("5ms", "", &format!("{WHEEL}{f}")), &crate_dir(), &out_dir("fnowb"), &probe(Probe::default)).is_err());
}

#[test]
fn margins_must_name_a_parameter_the_run_uses() {
    let m = |p: &str| format!("[[margin]]\nparam = \"{p}\"\nk = 1.0\n");
    let fw = probe(Probe::default);
    let ok = config("5ms", "", &format!("{WB}{WHEEL}{}", m("exhaust.mix_tau_ms")));
    run_one(&ok, &crate_dir(), &out_dir("m1"), &fw).unwrap();
    let ok = config("5ms", "", &format!("{WB}{WHEEL}{}", m("lsu49.gas_t63_ms")));
    run_one(&ok, &crate_dir(), &out_dir("m2"), &fw).unwrap();
    let bad = config("5ms", "", &format!("{WB}{WHEEL}{}", m("exhaust.nope")));
    let e = run_one(&bad, &crate_dir(), &out_dir("m3"), &fw).unwrap_err();
    assert!(format!("{e:#}").contains("exhaust.nope"), "{e:#}");
    let no_wb = config("5ms", "", &format!("{WHEEL}{}", m("exhaust.mix_tau_ms")));
    assert!(run_one(&no_wb, &crate_dir(), &out_dir("m4"), &fw).is_err());
}

/// A margined parameter draws nothing from the random stream, so with `corner = "random"` every later pick would shift.
#[test]
fn margin_is_rejected_with_the_random_corner() {
    let fw = probe(Probe::default);
    let m = "[[margin]]\nparam = \"exhaust.mix_tau_ms\"\nk = 1.0\n";
    let c = config("5ms", "corner = \"random\"", &format!("{WB}{WHEEL}{m}"));
    let e = run_one(&c, &crate_dir(), &out_dir("mrand"), &fw).unwrap_err();
    assert!(format!("{e:#}").contains("random"), "{e:#}");
    // a fixed corner and a random corner without a margin are fine
    run_one(&config("5ms", "corner = \"max\"", &format!("{WB}{WHEEL}{m}")), &crate_dir(), &out_dir("mmax"), &fw).unwrap();
    run_one(&config("5ms", "corner = \"random\"", &format!("{WB}{WHEEL}")), &crate_dir(), &out_dir("mrnd"), &fw).unwrap();
}

#[test]
fn wideband_checks_only_with_a_wideband() {
    let fw = probe(Probe::default);
    let names = |c: &RunConfig| -> Vec<String> {
        run_one(c, &crate_dir(), &out_dir("spi"), &fw).unwrap().checks.into_iter().map(|c| c.name.to_string()).collect()
    };
    let wb = ["spi_timing", "wb_thermal_shock", "wb_heater_ramp", "wb_heater_before_start", "wb_overheat", "wb_lambda_accuracy",
        "wb_fault_detect", "wb_false_fault"];
    let without = names(&config("5ms", "", WHEEL));
    assert!(wb.iter().all(|w| !without.contains(&w.to_string())), "{without:?}");
    let with = names(&config("5ms", "", &format!("{WB}{WHEEL}")));
    assert!(wb.iter().all(|w| with.contains(&w.to_string())), "{with:?}");
}

/// Gas temperature at the tip and the last pulse's exhaust temperature after the LS1 has run `dur` at a speed hold.
fn tip_gas(rpm: f64, thr: f64, dur: &str) -> (f64, f64) {
    let c = config(dur, "", &format!("{WB}{}", ls1(rpm, thr)));
    let mut r = (0.0, 0.0);
    run_one_with(&c, &crate_dir(), &out_dir("tipgas"), &probe(Probe::default), |w: &World<Probe>| {
        r = (w.hal.wb.sensor().unwrap().exhaust().gas().t_gas_c, w.plant.exhaust().unwrap().last().unwrap().t_gas_k);
    })
    .unwrap();
    r
}

/// At steady state (2 s): with wall heat over the whole cycle, the residual model and the mass-averaged exhaust
/// temperature, idle exhaust is cooler than 6000 WOT.
#[test]
fn tip_gas_temperature_rises_from_idle_to_6000_wot() {
    let (idle, idle_k) = tip_gas(800.0, 2.0, "2s");
    let (wot, wot_k) = tip_gas(6000.0, 83.0, "2s");
    println!("tip gas after 2 s: idle {idle:.0} °C (exhaust {idle_k:.0} K), 6000 WOT {wot:.0} °C (exhaust {wot_k:.0} K)");
    assert!(idle < wot, "idle {idle:.0} °C, 6000 WOT {wot:.0} °C");
}

#[test]
#[ignore = "calibration: cargo test --release -p lughesen-sim --test wideband -- --ignored --nocapture dew_point_timing"]
fn dew_point_timing() {
    // the LS1 at warm idle, part load and WOT: exhaust heat delivered per second, the dew-point time it gives, and
    // the gas temperatures and heat losses after 600 ms and after 2 s
    for (rpm, thr) in [(800.0, 2.0), (2500.0, 15.0), (6000.0, 83.0)] {
        for (dur, secs) in [("600ms", 0.6), ("2s", 2.0)] {
            let c = config(dur, "", &format!("{WB}{}", ls1(rpm, thr)));
            let out = out_dir("dew");
            run_one_with(&c, &crate_dir(), &out, &probe(Probe::default), |w: &World<Probe>| {
                let x = w.hal.wb.sensor().unwrap().exhaust();
                let rate = x.heat_j() / secs;
                let last = *w.plant.exhaust().unwrap().last().unwrap();
                println!("{rpm} rpm thr {thr} after {dur}: {:.2} kW to the sensor, dew point after {:.0} s ({:.0} kJ); tip gas {:.0} °C, \
                    port (mass-averaged) {:.0} K, {:.3} g air, delay {:.1} ms", rate / 1e3, x.params().q_dew_j / rate, x.params().q_dew_j / 1e3,
                    x.gas().t_gas_c, last.t_gas_k, last.m_air * 1e3, x.delay_s() * 1e3);
            })
            .unwrap();
            // residual gas, IVC temperature and wall heat (share of the fuel energy) of the second half of the run
            let text = std::fs::read_to_string(out.join("combustion.csv")).unwrap();
            let mut lines = text.lines();
            let head: Vec<&str> = lines.next().unwrap().split(',').collect();
            let col = |n: &str| head.iter().position(|h| *h == n).unwrap();
            let ti = col("time_s");
            let cols = [col("residual"), col("t_ivc_k"), col("wall_heat_frac"), col("wall_heat_cycle_frac")];
            let rows: Vec<[f64; 4]> = lines.filter_map(|l| {
                let f: Vec<&str> = l.split(',').collect();
                (f[ti].parse::<f64>().ok()? > secs / 2.0).then(|| cols.map(|c| f[c].parse().unwrap()))
            }).collect();
            let m = |i: usize| rows.iter().map(|r| r[i]).sum::<f64>() / rows.len() as f64;
            println!("    residual {:.3}, T_ivc {:.0} K, wall heat {:.1} % closed cycle, {:.1} % whole cycle of the fuel energy",
                m(0), m(1), m(2) * 100.0, m(3) * 100.0);
        }
    }
}

// ---- the stub firmware's wideband driver (spec §9.4, §9.7) ----

/// The LS1 on a 36-1 crank and a single cam tooth (the stub decodes those), the ideal ECU fuelling for λ 1.
fn ls1_stub(rpm: f64, throttle: f64, more: &str) -> String {
    format!("[engine]\nfile = \"engines/gm_ls1.toml\"\necu = \"ideal\"\nideal_lambda = 1.0\nlog_period = \"100ms\"\n\
        crank = {{ kind = \"missing_tooth\", teeth = 36, missing = 1, first_tooth_deg = 270.0 }}\n\
        cam = {{ kind = \"single\", angle_deg = 600.0, width_deg = 5.0 }}\n\
        [[profile]]\nat = \"0s\"\nthrottle_deg = {throttle}\nload = {{ mode = \"speed_hold\", rpm = {rpm} }}\n{more}")
}

fn driver(mode: &str, dew_s: f64) -> String { format!("[stub]\nwideband = {{ mode = \"{mode}\", dew_s = {dew_s} }}\n") }

/// The stub firmware with the run's `[stub]` overrides (as the CLI builds it).
fn stub(c: &RunConfig) -> impl Fn(&Board, &PlantInfo) -> StubFirmware + Sync + use<> {
    let o = c.stub.clone();
    move |b: &Board, p: &PlantInfo| {
        let mut s = StubConfig::for_plant(p);
        o.apply(&mut s);
        StubFirmware::new(s, b)
    }
}

fn check<'a>(s: &'a lughesen_sim::runner::RunSummary, name: &str) -> &'a lughesen_sim::observer::CheckResult {
    s.checks.iter().find(|c| c.name == name).unwrap_or_else(|| panic!("no check {name}"))
}

const WB_CHECKS: [&str; 7] = ["wb_thermal_shock", "wb_heater_ramp", "wb_heater_before_start", "wb_overheat", "wb_lambda_accuracy",
    "wb_fault_detect", "wb_false_fault"];

/// Mean of a wideband.csv column over `from..to` s.
fn mean(col: &[(f64, f64)], from: f64, to: f64) -> f64 {
    let v: Vec<f64> = col.iter().filter(|r| r.0 >= from && r.0 < to).map(|r| r.1).collect();
    v.iter().sum::<f64>() / v.len() as f64
}

/// Spec §9.4 and §9.7, `examples/wideband_validation.toml`: cold start at idle (condensation phase 60 s), idle, a
/// fuelling step (λ 1 → 0.9 → 1.1 → 1), then 6000 rpm WOT. The Bosch driver passes every wideband check, lights off within 10 s of the end of the
/// condensation phase and holds 780 ± 10 °C at idle and at 6000 WOT.
#[test]
fn bosch_driver_from_cold_start_through_idle_fuel_step_and_wot() {
    let ex = crate_dir().join("examples");
    let mut c = RunConfig::load(&ex.join("wideband_validation.toml")).unwrap();
    c.record_wideband = true;
    let out = out_dir("bosch");
    let s = run_one(&c, &ex, &out, &stub(&c)).unwrap();
    for n in WB_CHECKS {
        assert!(check(&s, n).passed, "{n}: {:?}", check(&s, n));
    }
    assert!(s.passed, "{:?}", s.checks.iter().filter(|c| !c.passed).collect::<Vec<_>>());
    let acc = check(&s, "wb_lambda_accuracy").detail.clone().unwrap();
    let judged: u64 = acc.split(' ').next().unwrap().parse().unwrap();
    assert!(judged > 3000, "{acc}");
    // light-off: Ri 300 Ω within 10 s of the end of the condensation phase (the driver's 60 s after the engine ran)
    let ri = column(&out, "ri_ohm");
    let lit = ri.iter().find(|r| r.1 <= 300.0).unwrap().0;
    let temp = column(&out, "ceramic_c");
    let (idle, wot) = (mean(&temp, 76.0, 80.0), mean(&temp, 120.0, 130.0));
    println!("light-off {:.1} s after the condensation phase; ceramic idle {idle:.1} °C, 6000 WOT {wot:.1} °C; {acc}; \
        {:.0}x real time", lit - 60.0, s.sim_seconds / s.wall_seconds);
    assert!(lit - 60.0 <= 10.0, "{lit}");
    assert!((idle - 780.0).abs() <= 10.0 && (wot - 780.0).abs() <= 10.0, "{idle} {wot}");
}

/// Spec §9.7: full heater power at key-on breaks the condensation limit (and heats before the engine runs).
#[test]
fn naive_heater_fails_thermal_shock() {
    let c = config("2s", "", &format!("{WB}{}{}", driver("naive_heater", 60.0), ls1_stub(800.0, 2.0, "")));
    let s = run_one(&c, &crate_dir(), &out_dir("naive"), &stub(&c)).unwrap();
    assert!(!check(&s, "wb_thermal_shock").passed && !check(&s, "wb_heater_before_start").passed);
    assert!(check(&s, "wb_false_fault").passed);
}

/// Part load warms the pipe in about 4 s: condensation phase 8 s, light-off by 15 s; `fault` at 25 s.
fn warm_run(mode: &str, fault: Option<&str>) -> lughesen_sim::runner::RunSummary {
    let f = fault.map_or(String::new(), |k| format!("[[sensor_fault]]\nnet = \"WB_LAMBDA\"\nkind = \"{k}\"\nat = \"25s\"\n"));
    let c = config("25.5s", "", &format!("{WB}{}{}{f}", driver(mode, 8.0), ls1_stub(2500.0, 15.0, "")));
    run_one(&c, &crate_dir(), &out_dir("warm"), &stub(&c)).unwrap()
}

/// Spec §7 `wb_fault_detect` / `wb_false_fault`: the Bosch driver reports each wiring fault on WB_LAMBDA within the
/// deadline, and nothing on a healthy sensor.
#[test]
fn bosch_driver_reports_each_wideband_fault() {
    let kinds = [None, Some("heater_open"), Some("heater_short_gnd"), Some("heater_short_vbat"), Some("sensor_short_vbat"),
        Some("sensor_short_gnd")];
    let runs: Vec<_> = std::thread::scope(|sc| {
        let h: Vec<_> = kinds.iter().map(|k| sc.spawn(move || warm_run("bosch", *k))).collect();
        h.into_iter().map(|h| h.join().unwrap()).collect()
    });
    for (k, s) in kinds.iter().zip(&runs) {
        for n in ["wb_fault_detect", "wb_false_fault"] {
            assert!(check(s, n).passed, "{k:?} {n}: {:?}", check(s, n));
        }
        if k.is_none() {
            assert!(s.passed, "{:?}", s.checks.iter().filter(|c| !c.passed).collect::<Vec<_>>());
        }
    }
}

/// Spec §9.7: a driver that ignores the diagnostics misses an open heater.
#[test]
fn ignore_diag_misses_a_heater_open() {
    let s = warm_run("ignore_diag", Some("heater_open"));
    assert!(!check(&s, "wb_fault_detect").passed && check(&s, "wb_false_fault").passed);
}

/// Spec §12: the margin sweep finds where a parameter breaks the checks. The driver's condensation phase is 6 s at
/// part load, where the pipe passes the dew point after 3.55 s at typ (194 kJ at 54.7 kW): with more heat needed
/// (k > 0) the heater ramps too early once the dew point comes after 6 s, at k = (54.7 × 6 − 194) / 97 ≈ 1.4; with less (k < 0) nothing breaks.
#[test]
fn margin_sweep_finds_where_the_condensation_phase_is_too_short() {
    use lughesen_sim::runner::run_margin;
    let c = config("7s", "", &format!("{WB}{}{}", driver("bosch", 6.0), ls1_stub(2500.0, 15.0, "")));
    let out = out_dir("margin");
    let rows = run_margin(&c, &crate_dir(), &out, &stub(&c), &["exhaust.q_dew_kj".to_string()], 2.0).unwrap();
    println!("{rows:?}");
    assert_eq!(rows.len(), 2);
    let up = rows.iter().find(|r| r.side > 0).unwrap();
    assert!((up.k_pass - 1.38).abs() <= 0.15, "{up:?}");
    assert_eq!(up.first_fail.as_deref(), Some("wb_thermal_shock"));
    let down = rows.iter().find(|r| r.side < 0).unwrap();
    assert_eq!((down.k_pass, down.first_fail.as_deref()), (-2.0, None));
    // k = −2 takes 194 − 2 × 97 kJ to zero: clamped to stay positive, and said so
    assert_eq!((up.clamped_from, down.clamped_from), (None, Some(-2.0)));
    let csv = std::fs::read_to_string(out.join("margin.csv")).unwrap();
    assert!(csv.starts_with("param,side,k_pass,first_fail_check,clamped_from_k\n") && csv.contains("exhaust.q_dew_kj,-,-2.00,none,-2.00"),
        "{csv}");
    // a name the run does not pick is refused
    assert!(run_margin(&c, &crate_dir(), &out_dir("margin2"), &stub(&c), &["exhaust.nope".to_string()], 2.0).is_err());
}
