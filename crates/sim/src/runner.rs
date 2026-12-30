//! One run: resolve the board, build the world, attach checks and the recorder, run, write the result files.
use crate::{
    boardfile::{Board, BoardFile},
    checks::standard_checks,
    config::{dur, RunConfig, ThrottleMode},
    fault::Fault,
    hal_sim::SimHal,
    observer::CheckResult,
    recorder::Recorder,
    bus::Bus,
    engine::{Intake, coil::CoilSpec, injector::InjectorSpec, supply::SupplySpec, checks::engine_checks, data::EngineData, profile::Profile, Engine, EngineOptions},
    model::{Plant, PlantInfo},
    wheel::{WheelConfig, WheelStub},
    world::{Latency, World, WorldConfig},
};
use anyhow::Context;
use crate::time::Time;
use lughesen_board as lb;
use lughesen_hal::Firmware;
use rand_chacha::{rand_core::{RngCore, SeedableRng}, ChaCha8Rng};
use serde::Serialize;
use std::fmt::Write as _;
use std::path::Path;
use std::time::Instant;

#[derive(Clone, Debug, Serialize)]
pub struct RunSummary {
    pub name: String,
    pub passed: bool,
    pub violations: u64,
    pub checks: Vec<CheckResult>,
    pub sim_seconds: f64,
    pub wall_seconds: f64,
    pub events: u64,
    /// The named ranges the run picked (the parameters a margin sweep can move), with their spread.
    pub params: Vec<(String, crate::range::Range)>,
    /// Names whose margined value was clamped to stay positive.
    pub clamped: Vec<String>,
}

/// The analog channels of a run: the fitted sensors plus battery and sensor-supply sense, and the wideband's FVOUT
/// through `wb_fe` when a wideband is fitted.
fn analog_bank(cfg: &RunConfig, base: &Path, board: &Board, seed: u64, wb_fe: Option<&crate::boardfile::AnalogParams>)
    -> anyhow::Result<crate::analog::AnalogBank> {
    use crate::{analog::{ChannelSpec, SensorFault, Src}, config::MapSource, model::Quantity, sensor::Sensor};
    let mut rng = ChaCha8Rng::seed_from_u64(seed);
    let s = &cfg.sensors;
    let map_q = match s.map_source { MapSource::Manifold => Quantity::MapKpa, MapSource::Runner1 => Quantity::RunnerKpa(0) };
    let mut specs = Vec::new();
    for (at, q) in [(&s.map, map_q), (&s.clt, Quantity::CltC), (&s.iat, Quantity::IatC), (&s.tps1, Quantity::ThrottleDeg),
        (&s.tps2, Quantity::ThrottleDeg), (&s.pps1, Quantity::PedalPct), (&s.pps2, Quantity::PedalPct)]
    {
        if let Some(at) = at {
            let r = crate::sensor::load(&base.join(&at.part))?.resolve(cfg.corner, &mut rng)?;
            specs.push(ChannelSpec { net: at.net.clone(), src: Src::Quantity(q), sensor: r.sensor, tau_s: r.tau_s });
        }
    }
    if let Some(fe) = wb_fe {
        specs.push(ChannelSpec { net: fe.net.clone(), src: Src::External, sensor: Sensor::Direct, tau_s: 0.0 });
    }
    let fitted = !specs.is_empty() || !cfg.sensor_fault.is_empty();
    for (net, src) in [("VBATT_SNS", Src::Quantity(Quantity::Vbat)), ("SENS5V_SNS", Src::SensorSupply)] {
        if fitted && board.analog.iter().any(|a| a.net == net) {
            specs.push(ChannelSpec { net: net.into(), src, sensor: Sensor::Direct, tau_s: 0.0 });
        }
    }
    let faults = cfg
        .sensor_fault
        .iter()
        .enumerate()
        .map(|(k, f)| Ok(SensorFault { at: dur(&f.at, &format!("sensor_fault[{k}].at"))?, net: f.net.clone(), kind: f.kind, value: f.value }))
        .collect::<anyhow::Result<Vec<_>>>()?;
    let mut fes = board.analog.clone();
    fes.extend(wb_fe.cloned());
    crate::analog::AnalogBank::new(&fes, specs, faults, board.vref, board.sensor_5v, seed)
}

/// A run's wideband, resolved: board network, sensor, exhaust path (each through the run's `Picker`).
struct WidebandParts {
    board: crate::boardfile::WidebandBoard,
    lsu: crate::wideband::lsu::LsuParams,
    exhaust: crate::wideband::exhaust::ExhaustParams,
    at: crate::config::WidebandAt,
}

/// What the run's `Picker` resolved: every named range, and the names a margin clamped.
type Picked = (Vec<(String, crate::range::Range)>, Vec<String>);

/// The engine file's own ranges, resolved.
type EngineParts = (crate::engine::data::HeatParams, crate::engine::film::FilmParams, Option<crate::engine::soak::SoakParams>);

/// Resolve the wideband (if fitted) and the engine's wall heat transfer, and check the run's `[[margin]]` names
/// against everything picked.
fn wideband_parts(cfg: &RunConfig, base: &Path, board: &Board, seed: u64, engine: Option<&EngineData>)
    -> anyhow::Result<(Option<WidebandParts>, Option<EngineParts>, Picked)> {
    use crate::range::Picker;
    let margins = cfg.margin_map()?;
    anyhow::ensure!(margins.is_empty() || cfg.corner != crate::boardfile::CornerMode::Random,
        "[[margin]] cannot be combined with corner = \"random\": a margined parameter draws nothing from the random stream, so every later random pick would shift; use a fixed corner");
    let mut rng = ChaCha8Rng::seed_from_u64(seed);
    let mut picker = Picker::new(cfg.corner, &mut rng, &margins);
    // the engine's heat first: it draws from the same stream, so a wideband (or its absence) must not change it
    let heat = engine.map(|d| d.heat.resolve(&mut picker));
    let parts = match &cfg.sensors.wideband {
        Some(at) => {
            let spec = board.wideband.as_ref()
                .ok_or_else(|| anyhow::anyhow!("[sensors] wideband: board '{}' has no [wideband] controller", board.name))?;
            let wb = spec.resolve(&mut picker);
            let path = base.join(&at.part);
            let prefix = path.file_stem().and_then(|s| s.to_str()).unwrap_or("lsu").to_string();
            let lsu = crate::wideband::lsu::LsuSpec::load(&path)?.resolve(&prefix, &mut picker)?;
            let exhaust = crate::wideband::exhaust::ExhaustSpec::default().resolve(&mut picker);
            at.check()?;
            Some(WidebandParts { board: wb, lsu, exhaust, at: at.clone() })
        }
        None => None,
    };
    // last, so that older runs keep their random picks
    let film = engine.map(|d| d.film.resolve(&mut picker));
    let soak = engine.filter(|_| cfg.engine.as_ref().is_some_and(|e| e.soak.is_some())).map(|d| d.soak.resolve(&mut picker));
    let heat = heat.zip(film).map(|(heat, film)| (heat, film, soak));
    picker.check_margins()?;
    for (k, f) in cfg.sensor_fault.iter().enumerate() {
        if f.kind.is_wideband() {
            let net = parts.as_ref().map(|p| p.board.fvout.as_str());
            anyhow::ensure!(net == Some(f.net.as_str()), "sensor_fault[{k}]: {:?} applies to the wideband's FVOUT net ({}), not '{}'",
                f.kind, net.unwrap_or("no wideband fitted"), f.net);
        }
    }
    let picked = (picker.used.iter().map(|(n, r, _)| (n.clone(), *r)).collect(), picker.clamped.clone());
    Ok((parts, heat, picked))
}

/// The knock channels of a run.
fn knock_bank(cfg: &RunConfig, base: &Path, board: &Board, seed: u64) -> anyhow::Result<crate::knock::KnockBank> {
    use crate::knock::{KnockBank, KnockChannelSpec, KnockSensorSpec};
    let mut rng = ChaCha8Rng::seed_from_u64(seed ^ 0x6b6e);
    let mut specs = Vec::new();
    for at in [&cfg.sensors.knock1, &cfg.sensors.knock2].into_iter().flatten() {
        let fe = board.knock.iter().find(|f| f.net == at.net)
            .ok_or_else(|| anyhow::anyhow!("knock sensor on '{}': the board file has no [[input.knock]] front end for it", at.net))?;
        anyhow::ensure!(specs.iter().all(|s: &KnockChannelSpec| s.fe.net != at.net), "knock net '{}' has two sensors", at.net);
        let sensor = KnockSensorSpec::load(&base.join(&at.part))?.resolve(cfg.corner, &mut rng);
        specs.push(KnockChannelSpec { fe: fe.clone(), sensor, cylinders: at.cylinders.clone() });
    }
    Ok(KnockBank::with_channels(specs, board.vref, seed))
}

pub fn run_one<F, M>(cfg: &RunConfig, base: &Path, out: &Path, make_fw: &M) -> anyhow::Result<RunSummary>
where
    F: Firmware<SimHal>,
    M: Fn(&Board, &PlantInfo) -> F,
{
    run_one_with(cfg, base, out, make_fw, |_| {})
}

/// `run_one`, handing the finished world to `inspect` (tests read the models' state through it).
pub fn run_one_with<F, M, I>(cfg: &RunConfig, base: &Path, out: &Path, make_fw: &M, inspect: I) -> anyhow::Result<RunSummary>
where
    F: Firmware<SimHal>,
    M: Fn(&Board, &PlantInfo) -> F,
    I: FnOnce(&World<F>),
{
    let started = Instant::now();
    let mut rng = ChaCha8Rng::seed_from_u64(cfg.seed);
    let board = BoardFile::load(&base.join(&cfg.board))?.resolve(cfg.corner, &mut rng)?;
    let wcfg = WorldConfig {
        end: dur(&cfg.duration, "duration")?,
        tick_hz: cfg.hal.tick_hz,
        compare_slots: cfg.hal.compare_slots.unwrap_or_else(|| {
            lb::TIMERS.iter().filter(|t| t.role == lb::TimerRole::CompareSlot).count()
        }),
        tick_period: dur(&cfg.hal.tick_period, "hal.tick_period")?,
        latency: Latency {
            fixed: dur(&cfg.hal.latency_fixed, "hal.latency_fixed")?,
            jitter: dur(&cfg.hal.latency_jitter, "hal.latency_jitter")?,
        },
    };
    let engine_seed = rng.next_u64();
    let (info, engine_data) = match (&cfg.engine, &cfg.wheel) {
        (Some(e), _) => {
            let mut d = EngineData::load(&base.join(&e.file))?;
            if let Some(c) = &e.crank {
                d.trigger.crank = c.clone();
            }
            if let Some(c) = &e.cam {
                d.trigger.cam = c.clone();
            }
            let info = d.plant_info().unwrap_or(PlantInfo { cylinders: d.geometry.cylinders, tdc_deg: d.tdc_deg(), firing_order: d.geometry.firing_order.clone(),
                teeth: 0, missing: 0, rev0_tooth_deg: 0.0, cam_deg: 0.0, max_rpm: d.geometry.max_rpm, tune: None });
            let mut info = info;
            if cfg.stub.tables == Some(true) {
                info.tune = Some(std::sync::Arc::new(crate::tune::Tune::for_run(cfg, base, &d)?));
            }
            (info, Some(d))
        }
        (None, Some(w)) => (WheelConfig::from(w).plant_info(), None),
        (None, None) => anyhow::bail!("run config needs [engine] or [wheel]"),
    };
    let faults = cfg
        .fault
        .iter()
        .enumerate()
        .map(|(k, f)| Ok(Fault { at: dur(&f.at, &format!("fault[{k}].at"))?, net: f.net.clone(), kind: f.kind }))
        .collect::<anyhow::Result<Vec<_>>>()?;
    let limits = cfg.checks.limits()?;
    let fw = make_fw(&board, &info);
    let analog_seed = rng.next_u64();
    let (wb, heat, (params, clamped)) = wideband_parts(cfg, base, &board, analog_seed ^ 0x77_6964_6562, engine_data.as_ref())?;
    std::fs::create_dir_all(out).with_context(|| format!("{}: cannot create", out.display()))?;
    let plant = |bus: &mut Bus| -> anyhow::Result<Box<dyn Plant>> {
        match (&cfg.engine, &engine_data) {
            (Some(e), Some(d)) => {
                let opts = EngineOptions {
                    step_deg: e.step_deg,
                    ecu: e.ecu,
                    ideal_lambda: e.ideal_lambda,
                    ideal_advance_deg: e.ideal_advance_deg,
                    injector: match &e.injector {
                        Some(p) => toml::from_str(&std::fs::read_to_string(base.join(p)).with_context(|| format!("{}: cannot read", p.display()))?)
                            .with_context(|| format!("{}: invalid injector file", p.display()))?,
                        None => InjectorSpec::default_for(d.injectors.flow_ccmin),
                    },
                    coil: match &e.coil {
                        Some(p) => toml::from_str(&std::fs::read_to_string(base.join(p)).with_context(|| format!("{}: cannot read", p.display()))?)
                            .with_context(|| format!("{}: invalid coil file", p.display()))?,
                        None => CoilSpec::bosch_p50m(),
                    },
                    supply: match &e.supply {
                        Some(p) => toml::from_str(&std::fs::read_to_string(base.join(p)).with_context(|| format!("{}: cannot read", p.display()))?)
                            .with_context(|| format!("{}: invalid supply file", p.display()))?,
                        None => SupplySpec::default(),
                    },
                    fuel: e.fuel_system,
                    rail_bar: e.rail_bar,
                    min_spark_mj: e.min_spark_mj,
                    overdwell: dur(&e.overdwell, "engine.overdwell")?,
                    corner: cfg.corner,
                    dbw: match (&e.dbw, e.throttle, e.intake) {
                        (Some(p), _, _) if e.throttle == ThrottleMode::Dbw || e.intake == Intake::Itb => Some(
                            toml::from_str(&std::fs::read_to_string(base.join(p)).with_context(|| format!("{}: cannot read", p.display()))?)
                                .with_context(|| format!("{}: invalid throttle file", p.display()))?,
                        ),
                        (None, ThrottleMode::Dbw, _) => anyhow::bail!("[engine] throttle = \"dbw\" needs dbw = <throttle file>"),
                        _ => None,
                    },
                    use_plant: e.throttle == ThrottleMode::Dbw,
                    dbw_control: e.dbw_control,
                    dbw_offset_deg: e.dbw_offset_deg,
                    intake: e.intake,
                    itb_runner_l: e.itb_runner_l,
                    fuel_ron: e.fuel_ron,
                    heat: heat.as_ref().expect("resolved with the engine").0,
                    film: if e.fuel_film { heat.as_ref().expect("resolved with the engine").1.clone() } else { crate::engine::film::FilmParams::none() },
                    soak: e.soak.zip(heat.as_ref().and_then(|h| h.2)),
                    vr: match &cfg.sensors.crank {
                        Some(c) => {
                            let text = std::fs::read_to_string(base.join(&c.part)).with_context(|| format!("{}: cannot read", c.part.display()))?;
                            let spec: crate::engine::trigger::VrSpec = toml::from_str(&text).with_context(|| format!("{}: invalid VR sensor file", c.part.display()))?;
                            Some(spec.resolve(cfg.corner, &mut ChaCha8Rng::seed_from_u64(engine_seed ^ 0x0a7e), c.reversed))
                        }
                        None => None,
                    },
                    log_dir: Some(out.to_path_buf()),
                    log_period: dur(&e.log_period, "engine.log_period")?,
                    pressure_cycles: e.pressure_cycles.clone(),
                    seed: engine_seed,
                    crank_net: "TRIG_CRANK".into(),
                    cam_net: "TRIG_CAM1".into(),
                };
                Ok(Box::new(Engine::new(d.clone(), opts, Profile::new(&cfg.profile)?, bus)?))
            }
            _ => Ok(Box::new(WheelStub::new(&WheelConfig::from(cfg.wheel.as_ref().unwrap()), bus)?)),
        }
    };
    let bank = analog_bank(cfg, base, &board, analog_seed, wb.as_ref().map(|w| &w.board.fvout_fe))?;
    let knock = knock_bank(cfg, base, &board, analog_seed ^ 0x6b6e_6f63_6b00)?;
    let mut world = World::new(wcfg, board, plant, faults, fw, rng)?;
    world.hal.analog = bank;
    if cfg.engine.as_ref().is_some_and(|e| !e.barometer) { world.hal.baro_kpa = None; }
    // the engine was shut off at 0 s on the clock
    if let Some(s) = cfg.engine.as_ref().and_then(|e| e.soak) { world.hal.clock_from_s = s.clock.then_some((s.minutes * 60.0) as u32); }
    world.hal.knock = knock;
    let wb_ch = wb.as_ref().map(|w| w.board.fvout_fe.id as u8);
    if let Some(w) = wb {
        let gas_tau_s = w.lsu.gas_tau_s;
        attach_wideband(&mut world, w, &info, cfg, analog_seed)?;
        world.add_check(Box::new(crate::checks::SpiTiming::new()));
        for c in crate::checks::wideband_checks(gas_tau_s, &limits) {
            world.add_check(c);
        }
        if cfg.record_wideband {
            let period = match &cfg.engine { Some(e) => dur(&e.log_period, "engine.log_period")?, None => Time::ms(1) };
            world.hal.wb.record_sensor(&out.join("wideband.csv"), period)?;
        }
    }
    if cfg.record_knock > 0 && !world.hal.knock.is_empty() {
        world.hal.knock.record(&out.join("knock.csv"), cfg.record_knock)?;
    }
    for c in standard_checks(&world.board, &mut world.bus, &limits) {
        world.add_check(c);
    }
    if let Some(d) = &engine_data {
        for c in engine_checks(d, &world.board, &mut world.bus) {
            world.add_check(c);
        }
        for c in crate::engine::checks::throttle_checks(&mut world.bus, 90.0 - d.air.throttle_closed_deg) {
            world.add_check(c);
        }
        if !world.hal.knock.is_empty() {
            use crate::checks::{KnockCheck, KnockKind};
            for k in [KnockKind::Detect, KnockKind::False, KnockKind::Sustained] {
                let c = KnockCheck::new(k, &d.geometry.firing_order, &mut world.bus, &limits);
                world.add_check(Box::new(c));
            }
        }
    }
    if !world.hal.analog.is_empty() {
        // faults the firmware is expected to report: wiring faults and track disagreement on a channel, a shorted
        // sensor supply (on SENS5V_SNS); offsets and a supply sag inside tolerance are not required
        use crate::analog::SensorFaultKind as K;
        let expected: Vec<(Time, u8)> = world.hal.analog.faults().iter().filter_map(|f| {
            let net = match f.kind {
                K::SupplyShort => "SENS5V_SNS",
                K::OffsetMv | K::SupplySag => return None,
                // wiring faults and track disagreement on the channel itself; the wideband's sensor and heater faults
                // are reported on the FVOUT net, which is the fault's net
                _ => f.net.as_str(),
            };
            Some((f.at, lb::analog_index(net)? as u8))
        }).collect();
        // the wideband's faults (on its FVOUT net) have their own pair, wb_fault_detect / wb_false_fault
        use crate::checks::{Channels, SensorFaultCheck};
        let generic = wb_ch.map_or(Channels::All, Channels::Except);
        world.add_check(Box::new(SensorFaultCheck::named("sensor_fault_detect", true, expected.clone(), generic, &limits)));
        world.add_check(Box::new(SensorFaultCheck::named("sensor_false_fault", false, expected.clone(), generic, &limits)));
        if let Some(c) = wb_ch {
            world.add_check(Box::new(SensorFaultCheck::named("wb_fault_detect", true, expected.clone(), Channels::Only(c), &limits)));
            world.add_check(Box::new(SensorFaultCheck::named("wb_false_fault", false, expected, Channels::Only(c), &limits)));
        }
        if cfg.record_analog {
            let period = match &cfg.engine { Some(e) => dur(&e.log_period, "engine.log_period")?, None => Time::ms(1) };
            world.hal.analog.record(&out.join("analog.csv"), period)?;
        }
    }
    world.recorder = Some(Recorder::new(out, &world.bus, &world.board, cfg.record_events)?);
    world.run()?;
    world.hal.analog.finish().context("writing analog.csv")?;
    world.hal.knock.finish().context("writing knock.csv")?;
    world.hal.wb.finish().context("writing wideband.csv")?;
    let mut rec = world.recorder.take().unwrap();
    if let Some(e) = rec.take_error() {
        return Err(e).context("writing run data");
    }
    inspect(&world);
    let checks = world.results();
    let violations = checks.iter().map(|c| c.violations).sum();
    let summary = RunSummary {
        name: String::new(),
        passed: violations == 0,
        violations,
        checks,
        sim_seconds: wcfg.end.as_secs_f64(),
        wall_seconds: started.elapsed().as_secs_f64(),
        events: rec.event_count,
        params,
        clamped,
    };
    std::fs::write(out.join("run.toml"), toml::to_string(cfg)?)?;
    std::fs::write(out.join("checks.json"), serde_json::to_string_pretty(&summary.checks)?)?;
    let mut s = String::new();
    let plant_name = match (&cfg.engine, &cfg.wheel) {
        (Some(e), _) => e.file.display().to_string(),
        (None, Some(w)) => format!("wheel stub {} rpm", w.rpm),
        _ => String::new(),
    };
    writeln!(s, "board {} ({}), corner {:?}, {plant_name}, seed {}", world.board.name, world.board.revision, cfg.corner, cfg.seed)?;
    writeln!(s, "simulated {:.3} s in {:.3} s wall ({:.0}x), {} events", summary.sim_seconds, summary.wall_seconds,
        summary.sim_seconds / summary.wall_seconds.max(1e-9), summary.events)?;
    for m in &cfg.margin {
        let clamp = if summary.clamped.contains(&m.param) { " (clamped to stay positive)" } else { "" };
        writeln!(s, "margin {} k = {}{clamp}", m.param, m.k)?;
    }
    for c in &summary.checks {
        writeln!(s, "{:<26} {} {:>6}  {}", c.name, if c.passed { "PASS" } else { "FAIL" }, c.violations, c.detail.as_deref().unwrap_or(""))?;
    }
    std::fs::write(out.join("summary.txt"), &s)?;
    Ok(summary)
}

/// Build the wideband's L9780, sensor and exhaust path and fit them to the world.
fn attach_wideband<F: Firmware<SimHal>>(world: &mut World<F>, w: WidebandParts, info: &PlantInfo, cfg: &RunConfig, seed: u64)
    -> anyhow::Result<()> {
    use crate::wideband::{exhaust::{ExhaustPath, ExhaustSetup}, l9780::{L9780, L9780Config}, lsu::Lsu, WbFault, WbSetup};
    use lughesen_hal::{AnalogId, OutputId, SpiDev};
    for c in &w.at.cylinders {
        anyhow::ensure!(info.firing_order.contains(&(*c as u32)), "[sensors] wideband.cylinders: no cylinder {c} on this engine");
    }
    let t_amb_c = world.plant.sense(crate::model::Quantity::IatC).unwrap_or(25.0);
    let vbat = world.plant.sense(crate::model::Quantity::Vbat).unwrap_or(14.0);
    let b = &w.board;
    let dev = SpiDev::find(&b.cs).expect("checked at board resolve");
    let heater = OutputId::find(&b.heater).expect("checked at board resolve");
    let n_feed = if w.at.cylinders.is_empty() { info.cylinders } else { w.at.cylinders.len() };
    let setup = ExhaustSetup { pipe_volume_m3: w.at.pipe_volume_l * 1e-3, cylinders: w.at.cylinders.clone(), n_feed,
        t_amb_k: t_amb_c + 273.15, p_pa: crate::engine::P_EXH };
    let faults = cfg.sensor_fault.iter().enumerate().filter_map(|(k, f)| {
        WbFault::of(f.kind).map(|kind| Ok((dur(&f.at, &format!("sensor_fault[{k}].at"))?, kind)))
    }).collect::<anyhow::Result<Vec<_>>>()?;
    let l9780 = L9780::new(L9780Config { fosc_hz: b.fosc_hz, vcca: b.vcca, ref2: b.ref2, ver: b.ver, seed: seed ^ 0x1978 }, Time::ZERO);
    let s = WbSetup {
        dev,
        lsu: Lsu::new(w.lsu, b.clone(), t_amb_c),
        exhaust: ExhaustPath::new(w.exhaust, setup, Time::ZERO),
        fvout_ch: AnalogId(b.fvout_fe.id as u8),
        heater_pwm_hz: b.heater_pwm_hz,
        faults,
        vbat,
    };
    world.attach_wideband(l9780, s, heater);
    Ok(())
}

/// Expand a config's [sweep] axes (empty axis = the base value) into named single runs.
pub fn expand_sweep(cfg: &RunConfig) -> Vec<(String, RunConfig)> {
    let sw = cfg.sweep.clone().unwrap_or_default();
    let sw_rpm_empty = sw.rpm.is_empty();
    let base_rpm = cfg.wheel.as_ref().map(|w| w.rpm).unwrap_or(0.0);
    let rpms = if sw.rpm.is_empty() { vec![base_rpm] } else { sw.rpm };
    let corners = if sw.corner.is_empty() { vec![cfg.corner] } else { sw.corner };
    let seeds = if sw.seed.is_empty() { vec![cfg.seed] } else { sw.seed };
    let mut runs = Vec::new();
    for &r in &rpms {
        for &c in &corners {
            for &s in &seeds {
                let mut one = cfg.clone();
                one.sweep = None;
                if !sw_rpm_empty {
                    if let Some(w) = &mut one.wheel {
                        w.rpm = r;
                    }
                    Profile::set_speed(&mut one.profile, r);
                }
                one.corner = c;
                one.seed = s;
                runs.push((format!("rpm{r}_{c:?}_seed{s}").to_lowercase(), one));
            }
        }
    }
    runs
}

/// Run every point of a sweep in parallel; writes `sweep.csv` and one directory per run.
pub fn run_sweep<F, M>(cfg: &RunConfig, base: &Path, out: &Path, make_fw: &M) -> anyhow::Result<Vec<RunSummary>>
where
    F: Firmware<SimHal>,
    M: Fn(&Board, &PlantInfo) -> F + Sync,
{
    use rayon::prelude::*;
    let runs = expand_sweep(cfg);
    let results = runs
        .par_iter()
        .map(|(name, c)| {
            let mut s = run_one(c, base, &out.join(name), make_fw).with_context(|| format!("run {name}"))?;
            s.name = name.clone();
            Ok(s)
        })
        .collect::<anyhow::Result<Vec<_>>>()?;
    let mut csv = String::from("name,passed,violations,sim_s,wall_s,events\n");
    for s in &results {
        writeln!(csv, "{},{},{},{:.3},{:.3},{}", s.name, s.passed, s.violations, s.sim_seconds, s.wall_seconds, s.events)?;
    }
    std::fs::create_dir_all(out)?;
    std::fs::write(out.join("sweep.csv"), csv)?;
    Ok(results)
}

/// One side of one parameter in a margin sweep.
#[derive(Clone, Debug, Serialize)]
pub struct MarginRow {
    pub param: String,
    /// +1 (towards max) or −1 (towards min).
    pub side: i8,
    /// Largest |k| with every check passing (signed), found to 0.1; `kmax` if none failed.
    pub k_pass: f64,
    /// The check that failed first in time at the smallest failing |k| found (or the run error); None to `kmax`.
    pub first_fail: Option<String>,
    /// The smallest |k| run on this side at which the value was clamped to stay positive (signed), if any: results
    /// from there on are for the clamped value.
    pub clamped_from: Option<f64>,
}

/// Spec §12: move each named range past its spread, one at a time, and find where the run's checks first fail.
/// Every run is in the typical corner (a margined pick draws nothing from the rng, so random corners would shift
/// the later picks). Sides with no spread are skipped. `params` empty: every range the k = 0 run picked with a
/// spread. Writes `margin.csv` and one directory per run under `out/runs`.
///
/// The bisection assumes failure is monotonic in |k| on each side (once a check fails it keeps failing further out);
/// a parameter that fails only in a band between passing values can be missed.
pub fn run_margin<F, M>(cfg: &RunConfig, base: &Path, out: &Path, make_fw: &M, params: &[String], kmax: f64)
    -> anyhow::Result<Vec<MarginRow>>
where
    F: Firmware<SimHal>,
    M: Fn(&Board, &PlantInfo) -> F + Sync,
{
    use rayon::prelude::*;
    anyhow::ensure!(kmax.is_finite() && kmax >= 1.0, "margin: --kmax must be at least 1");
    anyhow::ensure!(cfg.sweep.is_none() && cfg.margin.is_empty(), "margin: the run config must be a single run without [[margin]]");
    let mut base_cfg = cfg.clone();
    base_cfg.corner = crate::boardfile::CornerMode::Typ;
    // (passed, first failing check, value clamped)
    let at = |param: &str, k: f64| -> (bool, Option<String>, bool) {
        let mut c = base_cfg.clone();
        c.margin = vec![crate::config::MarginSpec { param: param.to_string(), k }];
        let dir = out.join("runs").join(param).join(format!("k{k:+.2}"));
        match run_one(&c, base, &dir, make_fw) {
            Ok(s) => {
                let clamped = s.clamped.iter().any(|n| n == param);
                let first = s.checks.iter().filter(|c| !c.passed)
                    .min_by(|a, b| a.first_s.unwrap_or(f64::INFINITY).total_cmp(&b.first_s.unwrap_or(f64::INFINITY)));
                (s.passed, first.map(|c| c.name.to_string()), clamped)
            }
            Err(e) => (false, Some(format!("error: {e:#}")), false),
        }
    };
    let k0 = run_one(&base_cfg, base, &out.join("runs").join("k0"), make_fw)?;
    if !k0.passed {
        let failed: Vec<&str> = k0.checks.iter().filter(|c| !c.passed).map(|c| c.name).collect();
        anyhow::bail!("margin: the run fails at k = 0 ({}); fix it before sweeping", failed.join(", "));
    }
    let ranges: Vec<(String, crate::range::Range)> = if params.is_empty() {
        k0.params.iter().filter(|(_, r)| r.max > r.min).cloned().collect()
    } else {
        params.iter().map(|p| k0.params.iter().find(|(n, _)| n == p).cloned()
            .ok_or_else(|| anyhow::anyhow!("margin: the run picks no parameter '{p}'"))).collect::<anyhow::Result<_>>()?
    };
    let sides: Vec<(String, i8)> = ranges.iter().flat_map(|(n, r)| {
        [(1i8, r.max - r.typ), (-1, r.typ - r.min)].into_iter().filter(|(_, d)| *d > 0.0).map(|(s, _)| (n.clone(), s))
    }).collect();
    let rows: Vec<MarginRow> = sides.par_iter().map(|(param, side)| {
        let sgn = *side as f64;
        // the largest passing and smallest failing |k| so far
        let (mut lo, mut hi, mut fail, mut clamped) = (0.0, None::<f64>, None::<String>, None::<f64>);
        let mut try_k = |k: f64, lo: &mut f64, hi: &mut Option<f64>, fail: &mut Option<String>| {
            let (ok, f, c) = at(param, sgn * k);
            if c {
                clamped = Some(clamped.map_or(k, |m: f64| m.min(k)));
            }
            if ok { *lo = k } else { (*hi, *fail) = (Some(k), f) }
            ok
        };
        let ends: &[f64] = if kmax > 1.0 { &[1.0, kmax] } else { &[1.0] };
        for &k in ends {
            if !try_k(k, &mut lo, &mut hi, &mut fail) {
                break;
            }
        }
        while let Some(h) = hi.filter(|h| h - lo > 0.1 + 1e-9) {
            let mid = ((lo + h) / 2.0 * 20.0).round() / 20.0;
            try_k(mid, &mut lo, &mut hi, &mut fail);
        }
        MarginRow { param: param.clone(), side: *side, k_pass: sgn * lo, first_fail: fail, clamped_from: clamped.map(|k| sgn * k) }
    }).collect();
    let mut csv = String::from("param,side,k_pass,first_fail_check,clamped_from_k\n");
    for r in &rows {
        writeln!(csv, "{},{},{:.2},{},{}", r.param, if r.side > 0 { "+" } else { "-" }, r.k_pass,
            r.first_fail.as_deref().map_or("none".to_string(), |f| f.replace(',', ";")),
            r.clamped_from.map_or(String::new(), |k| format!("{k:.2}")))?;
    }
    std::fs::create_dir_all(out)?;
    std::fs::write(out.join("margin.csv"), csv)?;
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::CornerMode;
    use crate::config::SweepSpec;

    #[test]
    fn sweep_is_the_cartesian_product() {
        let mut c = RunConfig::parse(
            "duration = \"1s\"\nseed = 1\nboard = \"b\"\n[wheel]\nrpm = 3000.0\nteeth = 36\nmissing = 1\ncam_angle_deg = 650.0\n",
            "t",
        )
        .unwrap();
        c.sweep = Some(SweepSpec { rpm: vec![1000.0, 6000.0], corner: vec![CornerMode::Min, CornerMode::Max], seed: vec![] });
        let runs = expand_sweep(&c);
        assert_eq!(runs.len(), 4);
        assert_eq!(runs[0].0, "rpm1000_min_seed1");
        assert!(runs.iter().all(|(_, r)| r.sweep.is_none()));
    }

    fn heat_run(extra: &str) -> RunConfig {
        RunConfig::parse(&format!("duration = \"1s\"\nseed = 7\nboard = \"boards/generic.toml\"\ncorner = \"random\"\n{extra}\n\
            [engine]\nfile = \"engines/gm_ls1.toml\"\necu = \"ideal\"\n\
            [[profile]]\nat = \"0s\"\nthrottle_deg = 10.0\nload = {{ mode = \"speed_hold\", rpm = 3000.0 }}\n"), "t").unwrap()
    }

    /// The engine's wall-heat picks come first, so they do not depend on whether a wideband is fitted (random corner).
    #[test]
    fn engine_heat_does_not_depend_on_the_wideband() {
        let base = Path::new(env!("CARGO_MANIFEST_DIR"));
        let d = EngineData::load(&base.join("engines/gm_ls1.toml")).unwrap();
        let board = BoardFile::load(&base.join("boards/generic.toml")).unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let heat = |extra: &str| wideband_parts(&heat_run(extra), base, &board, 99, Some(&d)).unwrap().1.unwrap();
        let without = heat("");
        let with = heat("[sensors]\nwideband = { part = \"components/sensors/lsu49.toml\" }\n");
        assert_eq!(without.0, with.0);
    }
}
