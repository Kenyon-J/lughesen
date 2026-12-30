//! The core's logs and its start status, on whole engines.
mod by_wire;
use by_wire::*;
use lughesen_core::{log::channels, pipeline::Pipeline, status::{Attempt, Status, Sync, Why}, wires::Wires};
use lughesen_hal::*;
use lughesen_sim::{boardfile::Board, config::RunConfig, model::PlantInfo, runner::run_one_with, stub_fw::{StubConfig, StubFirmware}};
use std::path::Path;

/// Runs it with both logs kept, the firmware told `lie`s about the engine, and hands the firmware to `look`.
fn logged<T>(text: &str, lie: impl Fn(&mut StubConfig), look: impl FnOnce(&StubFirmware) -> T) -> T {
    let (c, out) = (RunConfig::parse(text, "log test").unwrap(), out_dir());
    let mut seen = None;
    run_one_with(&c, Path::new(env!("CARGO_MANIFEST_DIR")), &out, &|b: &Board, p: &PlantInfo| {
        let mut sc = StubConfig::for_plant(p);
        c.stub.apply(&mut sc);
        sc.keep_log = true;
        lie(&mut sc);
        StubFirmware::new(sc, b)
    }, |w| seen = Some(look(&w.fw))).unwrap();
    let _ = std::fs::remove_dir_all(&out);
    seen.unwrap()
}

/// Nothing but a clock rate: a drive run again has no hardware.
struct Nowhere { hz: u32 }
impl Timebase for Nowhere { fn now(&self) -> Ticks { Ticks(0) } fn tick_hz(&self) -> u32 { self.hz } }
impl OutputScheduler for Nowhere {
    fn schedule(&mut self, _: Slot, _: OutputId, _: Level, _: Ticks) -> Result<(), ScheduleError> { Ok(()) }
    fn cancel(&mut self, _: Slot) -> bool { true }
    fn set_now(&mut self, _: OutputId, _: Level) {}
}
impl Pwm for Nowhere { fn set_pwm(&mut self, _: OutputId, _: f32) {} }
impl Telemetry for Nowhere { fn note(&mut self, _: Note) {} }
impl Watchdog for Nowhere { fn kick(&mut self) {} }

/// Steps whose gauges are not the same to the last bit, when the drive is run again with a tune changed like this.
fn differing(fw: &StubFirmware, change: impl Fn(&mut lughesen_core::tune::Tune)) -> usize {
    let mut cfg = fw.pipeline_config(fw.config().tune.as_ref().unwrap());
    change(&mut cfg.tune);
    let (mut wires, mut log) = (Wires::default(), Box::new(lughesen_core::log::Log::new()));
    let mut again = Pipeline::new(cfg, wires.split(&mut log).control).unwrap();
    let mut hal = Nowhere { hz: 100_000_000 /* the bench's own */ };
    let bits = |g: &lughesen_core::log::Gauges| g.map(f32::to_bits);
    fw.kept().inputs.iter().zip(&fw.kept().gauges).filter(|(i, g)| { again.run(i, &mut hal); bits(&again.gauges()) != bits(g) }).count()
}

/// Start, warm up, a snapped throttle, coasting with the fuel cut and its return, a broken sensor wire: run again from the log,
/// every gauge of every millisecond is the same.
#[test]
fn a_drive_runs_again_from_its_log() {
    let then = [(5.0, "pedal = 0.0"), (5.01, "pedal = 70.0"), (6.5, "pedal = 70.0"), (6.51, "pedal = 0.0"), (10.0, "pedal = 25.0"), (12.0, "pedal = 0.0")].map(|(t, w)| segment(t, w)).concat();
    all(ENGINES.iter().flat_map(|e| [0.0, 90.0].map(|clt| (*e, clt))).collect(), |&(e, clt)| logged(&config("", e, "typ", clt, 14.0, &then), |_| {}, |fw| {
        let k = fw.kept();
        let col = |name: &str| channels().position(|c| c.name == name).unwrap();
        let most = |name: &str| k.gauges.iter().map(|g| g[col(name)]).fold(0.0, f32::max);
        let (n, off) = (k.inputs.len(), differing(fw, |_| {}));
        let richer = differing(fw, |t| t.engine.ve.z.iter_mut().flatten().for_each(|v| *v *= 1.001));
        println!("{e} {clt}: {n} steps, {} edges, {off} differ; with 0.1 % more air in the tune {richer}; up to {:.0} rpm", k.teeth.len(), most("rpm"));
        if n < 13_900 || k.lost > 0 || k.teeth.len() < 5000 { return Err(format!("{n} steps, {} edges, {} lost", k.teeth.len(), k.lost)); }
        if off > 0 { return Err(format!("{off} of {n} steps differ")); }
        if richer < n / 2 { return Err("a changed tune should show".into()); }
        if most("idle.aim_rpm") < 500.0 { return Err("the gauges of the features are missing".into()); }
        if most("rpm") < 2500.0 || (clt > 80.0 && most("cut") == 0.0) { return Err("this drive shows too little".into()); }
        Ok(())
    }));
}

/// Two seconds of starter with one thing wrong.
#[test]
fn a_failed_start_names_the_cause() {
    let failed = |lie: fn(&mut StubConfig), pedal: f64| -> (Option<Attempt>, Status) {
        logged(&config("", "gm_ls1", "typ", 20.0, 5.5, "").replacen("clt_c =", &format!("pedal = {pedal:.1}\nclt_c ="), 1), lie, |fw| { let p = fw.pipeline().unwrap(); (p.failed_start(), p.status()) })
    };
    let good = failed(|_| {}, 0.0);
    assert_eq!((good.0, good.1.no_spark, good.1.no_fuel), (None, None, None));
    for (what, lie, sync, why) in [
        ("cam 90 degrees off", (|c| c.cam_deg += 90.0) as fn(&mut StubConfig), Sync::Crank, Why::CamMisplaced),
        ("told 60-2, is 36-1", |c| (c.teeth, c.missing) = (60, 2), Sync::Teeth, Why::NoGap),
        ("told 36-2, is 36-1", |c| c.missing = 2, Sync::Teeth, Why::NoGap),
    ] {
        let (a, now) = failed(lie, 0.0);
        println!("{what}: {a:?}");
        let a = a.unwrap_or_else(|| panic!("{what}: no failed start"));
        assert_eq!((a.closest.sync, a.closest.no_spark, a.closest.no_fuel, a.injections, a.ran), (sync, Some(why), Some(why), 0, false), "{what}");
        assert_eq!(now.no_spark, Some(Why::NotTurning), "{what}");
        assert!((2300..3500).contains(&a.ms) && a.least_battery_v < 12.0, "{what}: {a:?}");
    }

    // the pedal flat on the floor clears a flooded engine: sparks, and no fuel
    let (a, _) = failed(|_| {}, 100.0);
    let a = a.expect("a start without fuel");
    println!("pedal down: {a:?}");
    assert_eq!((a.closest, a.injections), (Status { sync: Sync::Cycle, no_spark: None, no_fuel: Some(Why::FloodClear) }, 0));
}
