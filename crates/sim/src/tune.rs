//! A base calibration for the firmware core's fuel, spark and dwell tables, from an engine file and the typical values of
//! the fitted parts: what a tuner would arrive at on a dyno with nominal parts. It never sees the values a run's corner
//! picks, so sensor, injector, coil and board tolerances show up as errors, as they would on a car.
//! The enrichment and spark numbers are estimates; see docs/firmware/2026-12-29-tables-design.md.
use crate::{
    boardfile::{Board, BoardFile, CornerMode},
    config::{RunConfig, SensorAt},
    engine::{air::Throttle, throttle::ThrottleSpec, coil::{Coil, CoilSpec}, cylinder::P_ATM, data::EngineData, soak, flame, residual::ResidualModel, injector::{Injector, InjectorSpec}, FuelSystem, Intake, AFR_ST, FULL_LOAD_RPM},
    sensor::SensorSpec,
    stub_fw::StubConfig,
};
use anyhow::{bail, Context};
use lughesen_core::{
    cal::{Group, Switch},
    features::{Settings, cranking_spark, driver, idle, least_air, overrun}, throttle::ThrottleCal,
    film::FilmCal,
    heat::{AtShutOff, HeatCal},
    control::{Calibration, LoadSource, Wired},
    injector::{FuelPressure, Injector as InjectorCal},
    sensors::{AnalogInput, CltSensor, FrontEnd, IatSensor, MapPlace, MapSensor, NTC_POINTS, PedalSensor, SensorInputs, SensorsCal, SupplyConfig, TpsSensor, thermistor_curve},
    table::{Curve, Table},
};
use lughesen_hal::AnalogId;
use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
use std::{array::from_fn, path::Path};

/// Everything the firmware needs to run the tables on this engine and board.
#[derive(Clone, Debug)]
pub struct Tune {
    /// The electronic throttle with `throttle = "dbw"` and `dbw_control = "firmware"`; idle control and the pedal come with it.
    pub settings: lughesen_core::tune::Tune,
    pub inputs: SensorInputs,
    /// With `[engine] soak`: what the firmware noted when the engine was shut off, long ago.
    pub kept: Option<AtShutOff>,
}

/// Beyond this the spark meets a charge too thin and too cool to light reliably. Estimate.
const MOST_ADVANCE: f64 = 42.0;

const VOLTS: [f32; 8] = [6.0, 8.0, 10.0, 11.0, 12.0, 13.0, 14.0, 16.0];
const CLT: [f32; 8] = [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0];

/// Speed axis with more points at the bottom.
fn speeds<const N: usize>(max_rpm: f64) -> [f32; N] {
    from_fn(|i| (500.0 + (max_rpm - 500.0) * (i as f64 / (N - 1) as f64).powf(1.5)) as f32)
}

fn grid<const X: usize, const Y: usize>(x: [f32; X], y: [f32; Y], f: impl Fn(f64, f64) -> f64) -> Table<X, Y> {
    Table { x, y, z: from_fn(|j| from_fn(|i| f(x[i] as f64, y[j] as f64) as f32)) }
}

fn lerp(t: &[(f64, f64)], x: f64) -> f64 {
    let i = t.partition_point(|p| p.0 <= x).clamp(1, t.len() - 1);
    let (a, b) = (t[i - 1], t[i]);
    a.1 + ((x - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) * (b.1 - a.1)
}

/// Steady manifold pressure (Pa) with the throttle `open_deg` open.
fn steady_map(d: &EngineData, thr: &Throttle, rpm: f64, open_deg: f64) -> f64 {
    let (mut lo, mut hi) = (5e3, P_ATM);
    for _ in 0..50 {
        let p = 0.5 * (lo + hi);
        let drawn = d.ve(rpm, p) * p / (crate::engine::air::R_AIR * d.air.temperature_k) * d.geometry().displacement() * rpm / 120.0;
        if thr.mass_flow(open_deg, P_ATM, crate::engine::air::T_AMB, p) > drawn { lo = p } else { hi = p }
    }
    0.5 * (lo + hi)
}

fn read<T: serde::de::DeserializeOwned>(path: &Path) -> anyhow::Result<T> {
    toml::from_str(&std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?)
        .with_context(|| format!("{}: invalid component file", path.display()))
}

impl Tune {
    pub fn for_run(cfg: &RunConfig, base: &Path, d: &EngineData) -> anyhow::Result<Tune> {
        let e = cfg.engine.as_ref().context("the firmware tables need an [engine]")?;
        let ours = e.throttle == crate::config::ThrottleMode::Dbw && e.dbw_control == crate::engine::DbwControl::Firmware;
        if e.intake == Intake::Itb || (e.dbw.is_some() && !ours) {
            bail!("[stub] tables: the base tune knows one throttle on a plenum: the engine file's own, or a `dbw` part with throttle = \"dbw\" and dbw_control = \"firmware\"");
        }
        let mut rng = ChaCha8Rng::seed_from_u64(0);
        let board = BoardFile::load(&base.join(&cfg.board))?.resolve(CornerMode::Typ, &mut rng)?;
        let injector = match &e.injector { Some(p) => read(&base.join(p))?, None => InjectorSpec::default_for(d.injectors.flow_ccmin) };
        let coil = match &e.coil { Some(p) => read(&base.join(p))?, None => CoilSpec::bosch_p50m() };
        let plate: Option<ThrottleSpec> = e.dbw.as_ref().map(|p| read(&base.join(p))).transpose()?;
        let mut d = d.clone();
        if let Some(t) = &plate { d.air.throttle_bore_mm = t.bore_mm; }
        let d = &d;
        let cal = calibration(d, &injector, &coil, e.fuel_system, e.rail_bar, e.fuel_film, plate.is_some());
        let start = crate::engine::profile::Profile::new(&cfg.profile)?.at(0.0);
        let kept = e.soak.filter(|s| s.remembered).map(|_| {
            let (clt, air) = (start.clt_c, start.iat_c.unwrap_or(crate::engine::air::T_AMB - 273.15));
            AtShutOff { air_c: air as f32, sensor_c: air as f32, injector_c: (air + soak::COOLANT_SHARE * (clt - air)) as f32, clock_s: Some(0) }
        });
        let mut features = Settings { cranking_spark: Switch::on(cranking_spark::Settings { latest_btdc: 8.0 }), ..Settings::default() };
        if plate.is_some() {
            let idle = idle(d);
            (features.driver, features.overrun) = (Switch::on(pedal()), Switch::on(overrun(&idle, d.geometry.cylinders)));
            // 2.75 is enough for every throttle snapped shut from 4500 and 5800 rpm, 0 to 90 degC
            features.least_air = Switch::on(least_air::Settings { most_pct: Curve { y: idle.torque_pct.y.map(|t| 3.0 * t), ..idle.torque_pct } });
            features.idle = Switch::on(idle);
        }
        let throttle = plate.map_or_else(Switch::off, |t| Switch::on(position(&t, d)));
        let (inputs, sensors) = sensors(cfg, base, &board, d)?;
        let trigger = StubConfig::for_plant(&d.plant_info()?).trigger();
        let settings = lughesen_core::tune::Tune { trigger, sensors, engine: cal, features, throttle };
        if let Err(p) = settings.check() { bail!("base tune: {p}"); }
        Ok(Tune { settings, inputs, kept })
    }
}

/// What the injectors and the air sensor do after a stand, as found with typical parts and petrol, at idle.
fn heat(typ: &soak::SoakParams, fuel: FuelSystem, rail_bar: f64) -> HeatCal {
    const IDLE_KPA: f64 = 40.0;
    let across_bar = match fuel { FuelSystem::Return => rail_bar, FuelSystem::Returnless => rail_bar + (P_ATM / 1e3 - IDLE_KPA) / 100.0 };
    let at = [20.0, 50.0, 65.0, 80.0, 95.0, 110.0];
    HeatCal { hot_from_c: 60.0, coolant_share: soak::COOLANT_SHARE as f32, injector_stand_s: typ.injector_stand_s() as f32, injector_pace: typ.injector_pace() as f32,
        return_s: (fuel == FuelSystem::Return).then_some(typ.return_s as f32), sensor_air_g: soak::SENSOR_AIR_G as f32,
        injector_fuel_g: typ.injector_fuel_g() as f32, flow: Curve { x: at.map(|t| t as f32), y: at.map(|t| typ.passes(t, across_bar, IDLE_KPA * 1e3) as f32) } }
}

fn calibration(d: &EngineData, inj: &InjectorSpec, coil: &CoilSpec, fuel: FuelSystem, rail_bar: f64, film: bool, idle_control: bool) -> Calibration {
    let mut rng = ChaCha8Rng::seed_from_u64(0);
    let max = d.geometry.max_rpm;
    let idle = d.geometry.idle_rpm;
    let kpa: [f32; 16] = from_fn(|i| 15.0 + 6.0 * i as f32);
    let thr = Throttle { bore: d.air.throttle_bore_mm * 1e-3, closed_deg: d.air.throttle_closed_deg, cd: d.air.throttle_cd, leak: d.air.leak_mm2 * 1e-6 };
    let open = 90.0 - d.air.throttle_closed_deg;
    let spark = |rpm: f64, kpa: f64| {
        let road = road_spark(d, rpm, kpa);
        // idle control holds the spark back itself, and needs to know what there is to hold back
        if idle_control { return road; }
        // Without it the advance falls around idle as the speed rises, so that a dip in speed is answered with torque.
        let at_idle = 14.0 - (rpm - idle) * 0.02;
        let share = ((rpm - 1.3 * idle) / (0.7 * idle)).clamp(0.0, 1.0);
        at_idle.clamp(8.0, 20.0) * (1.0 - share) + road * share
    };
    let typ_inj = Injector::new(inj, CornerMode::Typ, &mut rng);
    let typ_coil = Coil::new(coil, CornerMode::Typ, &mut rng);
    // 80 % of the typical current limit, so that even a fast coil spends little time limiting
    let amps = 0.8 * coil.i_limit_a.typ;
    let curve = |x: [f32; 8], y: [f64; 8]| Curve { x, y: y.map(|v| v as f32) };
    let with_film = film;
    let film = if film { d.film.typical() } else { crate::engine::film::FilmParams::none() };
    // what never burns must be added: at the wall temperature of the moment, which climbs after starting
    let need = |wall: f64| 1.0 / (1.0 - film.lost(wall));
    let hot = |clt: f32| need(clt as f64 + film.rise_k);
    const WALL: [f32; 8] = [-30.0, -10.0, 0.0, 20.0, 45.0, 65.0, 80.0, 110.0];
    Calibration {
        displacement_cc: (d.geometry().vd * 1e6) as f32,
        cylinders: d.geometry.cylinders as u8,
        firing_order: from_fn(|k| d.geometry.firing_order.get(k).map_or(0, |c| *c as u8)),
        tdc_deg: from_fn(|k| d.tdc_deg().get(k).map_or(0.0, |t| *t as f32)),
        banks: from_fn(|c| d.geometry.bank2.contains(&(c as u32 + 1)) as u8),
        wired: Wired::ByFiringOrder,
        full_kpa: 101.3,
        stoich_afr: AFR_ST as f32,
        load: LoadSource::ManifoldPressure,
        ve: grid(speeds(max), kpa, |r, p| d.ve(r, p * 1e3)),
        lambda: grid(speeds(max), from_fn(|i| [20.0, 40.0, 60.0, 70.0, 80.0, 88.0, 95.0, 105.0][i]), |_, p| lerp(&[(0.0, 1.0), (70.0, 1.0), (95.0, 0.88), (110.0, 0.88)], p)),
        advance: grid(speeds(max), kpa, spark),
        // to be found on a dyno; the bench tune does without, and knock does not hold its table back by much
        best_spark: Switch::off(),
        look_ahead: true,
        // a dyno sweep of the bench engines, at idle and at part load: 2.8e-4 per degree squared fits all three within 3 %
        late_spark: { let late = [0.0, 6.0, 12.0, 18.0, 24.0, 30.0]; Curve { x: late, y: late.map(|deg| 1.0 - 2.8e-4 * deg * deg) } },
        fallback_tps_pct: (0..200).map(|i| i as f64 * 0.05).find(|p| steady_map(d, &thr, idle, p / 100.0 * open) > 22e3).unwrap_or(1.0) as f32,
        map_estimate: grid(speeds(max), from_fn(|i| [0.0, 1.5, 3.0, 5.0, 8.0, 12.0, 17.0, 24.0, 35.0, 50.0, 70.0, 100.0][i]),
            |r, pct| steady_map(d, &thr, r, pct / 100.0 * open) / 1e3),
        // the bench manifold warms the air by a fixed amount: 12 K of the 60 K between 25 degC air and 85 degC coolant
        coolant_share: Curve { x: [0.0, 5.0, 15.0, 40.0, 100.0, 300.0], y: [0.2; 6] },
        manifold_l: d.air.manifold_l as f32,
        ivc_btdc_deg: -d.ivc_local() as f32,
        injector: InjectorCal {
            flow_mg_ms: (typ_inj.flow_kg_s(inj.ref_bar) * 1e3) as f32,
            ref_bar: inj.ref_bar as f32,
            rail_bar: rail_bar as f32,
            pressure: match fuel { FuelSystem::Return => FuelPressure::ManifoldReferenced, FuelSystem::Returnless => FuelPressure::Fixed },
            // what a data sheet gives: slope and corner of the short pulses, dead time by voltage and pressure
            open_ms: { let ms = [0.0, 0.5, 0.75, 1.0, 2.0, 4.0].map(|k| k * inj.short_until_ms);
                Curve { x: ms.map(|t| (typ_inj.open_kg(t * 1e-3, inj.ref_bar) * 1e6) as f32), y: ms.map(|t| t as f32) } },
            dead_ms: grid(VOLTS, [2.0, 3.0, 4.0, 5.0], |v, bar| typ_inj.dead_s(v, bar) * 1e3),
            // Shorter than what repeats: at 0.4 ms the fuel varies by some 9 %, but rounding up to 0.7 ms would add 75 %.
            shortest_ms: 0.4,
            max_duty: 0.75,
        },
        richest: 0.75,
        // one angle at every speed, until an engine is measured
        inj_end_btdc_deg: Curve { x: speeds(max), y: [400.0; 8] },
        film: Switch { on: with_film, with: FilmCal { stick: curve(WALL, WALL.map(|t| film.stick(t as f64))), dry_s: curve(WALL, WALL.map(|t| film.dry_s(t as f64))),
            // Estimates. Warm, 3 to 6 do about equally well: docs/firmware/2026-12-30-fuelling-architecture.md, section 1.
            may_dry_faster: curve(WALL, [1.25, 1.25, 1.25, 1.25, 1.25, 4.8, 6.0, 6.0]), leanest: 1.1, richest: 0.7, rise_c: film.rise_k as f32, rise_s: film.rise_s as f32 } },
        heat: Switch::on(heat(&d.soak.typical(), fuel, rail_bar)),
        dwell_ms: curve(VOLTS, VOLTS.map(|v| typ_coil.time_to(amps, v as f64).unwrap_or(7.5e-3).min(7.5e-3) * 1e3)),
        // a little rich, for the first sparks
        crank: curve(CLT, CLT.map(|t| 1.1 * need(t as f64))),
        after_start: curve(CLT, CLT.map(|t| need(t as f64) / hot(t) - 1.0 + 0.02)),
        after_start_s: 2.0 * film.rise_s as f32,
        warm_up: curve(CLT, CLT.map(hot)),
        run_rpm: 400.0,
        crank_rpm: 200.0,
        flood_clear_pct: 90.0,
    }
}

/// Full load: a little short of best torque. At part load the charge burns more slowly, and half of what that adds to the burn
/// goes before the spark, so that half the fuel is still burned at the same angle.
fn road_spark(d: &EngineData, rpm: f64, kpa: f64) -> f64 {
    let full_load = lerp(&[(500.0, 8.0), (1000.0, 12.0), (2000.0, 17.0), (3000.0, 21.0), (4000.0, 23.0), (6000.0, 26.0), (7500.0, 27.0)], rpm);
    let burn = d.combustion.burn_deg_base + d.combustion.burn_deg_per_krpm * rpm / 1000.0;
    (full_load + 0.5 * burn * (slowness(d, rpm, kpa * 1e3) - 1.0).max(0.0)).min(MOST_ADVANCE)
}

/// How much longer than at full load the charge burns at this speed and manifold pressure (Pa).
fn slowness(d: &EngineData, rpm: f64, p: f64) -> f64 {
    let model = ResidualModel::new(&d.geometry(), d.geometry.compression, d.combustion.gamma, &d.valves.gear());
    flame::slowness(d.steady_charge(&model, rpm, p), d.steady_charge(&model, FULL_LOAD_RPM, P_ATM))
}

/// Pedal to torque: gentle at first, all of it on the floor.
fn pedal() -> driver::Settings {
    driver::Settings { pedal: Curve { x: [0.0, 5.0, 15.0, 30.0, 45.0, 60.0, 80.0, 100.0], y: [0.0, 0.03, 0.1, 0.24, 0.4, 0.57, 0.8, 1.0] }, release_s: 0.4 }
}

/// Speeds are estimates; the rest follows from the engine's size, its inertia and its manifold. Sweeps on the bench put
/// these gains in the middle of what works on every engine (docs/firmware/2026-12-29-idle-design.md).
fn idle(d: &EngineData) -> idle::Settings {
    const LOAD_NM: f64 = 10.0; // what may come along unannounced
    let warm = d.geometry.idle_rpm;
    let target = [600.0, 550.0, 450.0, 300.0, 200.0, 80.0, 20.0, 0.0].map(|above| warm + above);
    // the bench engines idle at about this pressure whatever the speed
    let torque = target.map(|rpm| 95.0 * d.ve(rpm, 25e3) * 25.0 / (d.ve(rpm, 101.3e3) * 101.3));
    let curve = |y: [f64; 8]| Curve { x: CLT, y: y.map(|v| v as f32) };
    let displacement = d.geometry().displacement();
    // one percent of torque in Nm (full load is about 12.5 bar of mean pressure), and the rpm per second it gives
    let nm = 12.5e5 * displacement / (4.0 * std::f64::consts::PI) / 100.0;
    let agility = nm / d.inertia.kg_m2 * 30.0 / std::f64::consts::PI;
    // the manifold's time constant: its volume against what the cylinders draw
    let fill_s = d.air.manifold_l / (d.ve(warm, 25e3) * displacement * 1e3 * warm / 120.0);
    let p = 6.0 / agility;
    idle::Settings { target_rpm: curve(target), torque_pct: curve(torque), start_pct: curve([10.0; 8]), start_s: 1.5, reserve_pct: (LOAD_NM / nm) as f32,
        p: p as f32, i: (2.2 * p) as f32, most_trim_pct: 8.0, learn_within_rpm: 300.0, learn_after_s: 3.0, lead_s: (0.7 * fill_s) as f32, least_charge: 0.8 }
}

/// Estimates. A cold engine keeps its fuel: its port walls take many seconds to dry and to wet again.
fn overrun(idle: &idle::Settings, cylinders: usize) -> overrun::Settings {
    const NEVER: f32 = 20_000.0;
    let target = idle.target_rpm;
    let back = |i: usize| if target.x[i] < 20.0 { NEVER } else { target.y[i] + 500.0 };
    overrun::Settings { back_rpm: Curve { x: target.x, y: from_fn(back) }, margin_rpm: 300.0, within_rpm: 250.0, delay_s: 0.3, after_start_s: 5.0,
        // 100 and 30 ms a cylinder, as US 5,119,781 has it
        coasting_s: 0.1 * cylinders as f32, pressed_s: 0.03 * cylinders as f32 }
}

fn position(t: &ThrottleSpec, d: &EngineData) -> ThrottleCal {
    // volts at the motor that balance a torque at the plate
    let volts = |nm: f64| (nm / (t.gear.typ * t.kt_nm_per_a.typ) * t.r_ohm.typ) as f32;
    let deg = std::f64::consts::PI / 180.0;
    let travel = 90.0 - d.air.throttle_closed_deg;
    // the motor's rated current, through the least winding resistance
    let max_v = 0.95 * t.max_current_a * t.r_ohm.min;
    let inertia = t.j_kgm2.typ * if t.linked.is_some() { 2.0 } else { 1.0 };
    let stalled = max_v / t.r_ohm.typ * t.kt_nm_per_a.typ * t.gear.typ / inertia / deg;
    ThrottleCal {
        deg_per_pct: (travel / 100.0) as f32,
        max_deg: travel.min(t.max_deg) as f32,
        limp_deg: t.limp_deg.typ as f32,
        hold_open_v: (volts(t.preload_open_nm.typ), volts(t.k_open_nm_per_rad.typ * deg)),
        hold_close_v: (volts(t.preload_close_nm.typ), volts(t.k_close_nm_per_rad.typ * deg)),
        kp: (90.0 * deg) as f32, ki: (1000.0 * deg) as f32, kd: (1.6 * deg) as f32, speed_ms: 2.0,
        // the rest is for springs, friction, a weak motor and a low battery
        accel: (stalled / 3.0) as f32, trail_ms: 8.0,
        back_v: (t.kt_nm_per_a.typ * t.gear.typ * deg) as f32,
        max_v: max_v as f32,
    }
}

/// What the board has for the sensors of this run, and what the firmware is told of them.
fn sensors(cfg: &RunConfig, base: &Path, board: &Board, d: &EngineData) -> anyhow::Result<(SensorInputs, SensorsCal)> {
    let input = |net: &str| -> anyhow::Result<AnalogInput> {
        let a = board.analog.iter().find(|a| a.net == net).with_context(|| format!("the firmware tables need '{net}' in the board's [[input.analog]]"))?;
        Ok(AnalogInput { ch: AnalogId(a.id as u8), fe: FrontEnd { series_ohm: a.r_series_ohm as f32, shunt_ohm: a.r_shunt_ohm.map(|r| r as f32), pull_up_ohm: a.pull_up_ohm.map(|r| r as f32) } })
    };
    let supply = |net: &str, valid| -> anyhow::Result<SupplyConfig> { let AnalogInput { ch, fe } = input(net)?; Ok(SupplyConfig { ch, fe, valid }) };
    let s = &cfg.sensors;
    let at = |at: &Option<SensorAt>| at.as_ref().map(|a| input(&a.net)).transpose();
    let inputs = SensorInputs { adc_vref: 3.3, battery: supply("VBATT_SNS", (5.5, 18.0))?, sensor_supply: supply("SENS5V_SNS", (4.5, 5.5))?,
        map: at(&s.map)?, tps: at(&s.tps1)?, pedal: at(&s.pps1)?, clt: at(&s.clt)?, iat: at(&s.iat)? };

    // `$scale` turns the sensor file's unit into the firmware's
    macro_rules! straight {
        ($type:ident, $at:expr, $scale:expr, $smooth_ms:expr) => { match $at {
            None => Switch::off(),
            Some(at) => match crate::sensor::load(&base.join(&at.part))? {
                SensorSpec::Linear { min, max, at_min_v, at_max_v, .. } => Switch::on($type { low: (min * $scale) as f32, low_v: at_min_v as f32, high: (max * $scale) as f32, high_v: at_max_v as f32,
                    valid_v: ((at_min_v.min(at_max_v) - 0.25).max(0.1) as f32, (at_min_v.max(at_max_v) + 0.25).min(4.94) as f32), smooth_ms: $smooth_ms }),
                SensorSpec::Ntc { name, .. } => bail!("{name}: a thermistor where the firmware expects a voltage"),
            },
        } };
    }
    macro_rules! thermistor {
        ($type:ident, $at:expr) => { match $at {
            None => Switch::off(),
            Some(at) => match crate::sensor::load(&base.join(&at.part))? {
                SensorSpec::Ntc { table, name, .. } => {
                    let points: Vec<(f32, f32)> = table.iter().map(|p| (p[0] as f32, p[1] as f32)).collect();
                    Switch::on($type { ohm: thermistor_curve(&points).with_context(|| format!("{name}: the firmware takes 2 to {NTC_POINTS} points"))?, valid_c: (-39.0, 149.0), smooth_ms: 100.0 })
                }
                SensorSpec::Linear { name, .. } => bail!("{name}: a voltage where the firmware expects a thermistor"),
            },
        } };
    }
    let by_wire = cfg.engine.as_ref().is_some_and(|e| e.dbw.is_some());
    Ok((inputs, SensorsCal {
        map: straight!(MapSensor, &s.map, 1.0, 0.0),
        map_place: MapPlace::Plenum,
        tps: straight!(TpsSensor, &s.tps1, 100.0 / (90.0 - d.air.throttle_closed_deg), if by_wire { 1.0 } else { 5.0 }),
        pedal: straight!(PedalSensor, &s.pps1, 1.0, 5.0),
        clt: thermistor!(CltSensor, &s.clt),
        iat: thermistor!(IatSensor, &s.iat),
        fallback_v: 13.5,
        fallback_clt_c: 80.0,
        fallback_iat_c: 30.0,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Read from the engine's file and passed on as a tuner would enter it.
    #[test]
    fn the_tune_knows_what_the_engine_is() {
        let base = Path::new(env!("CARGO_MANIFEST_DIR"));
        for (engine, order, banks, spacing) in [("ford_bob", [1, 4, 2, 5, 3, 6, 0, 0], [0, 0, 0, 1, 1, 1, 0, 0], 120.0), ("gm_ls1", [1, 8, 7, 2, 6, 5, 4, 3], [0, 1, 0, 1, 0, 1, 0, 1], 90.0)] {
            let c = RunConfig::parse(&format!("duration = \"1s\"\nseed = 1\nboard = \"boards/generic.toml\"\n[engine]\nfile = \"engines/{engine}.toml\"\n"), "tune test").unwrap();
            let mut d = EngineData::load(&base.join(format!("engines/{engine}.toml"))).unwrap();
            d.trigger.crank = crate::engine::trigger::PatternSpec::MissingTooth { teeth: 60, missing: 2, first_tooth_deg: 100.0 };
            d.trigger.cam = crate::engine::trigger::PatternSpec::Single { angle_deg: 400.0, width_deg: 20.0 };
            let t = Tune::for_run(&c, base, &d).unwrap().settings;
            assert_eq!((t.engine.firing_order, t.engine.banks, t.engine.tdc_deg[1]), (order, banks, spacing), "{engine}");
            assert_eq!((t.trigger.teeth, t.trigger.missing, t.trigger.first_tooth_deg, t.trigger.cam.with.angle_deg), (60, 2, 460.0, 400.0));
        }
    }

    /// Best sparks from sweeps of the bench engines on the dyno (steps of 4 deg): rpm, kPa, deg BTDC.
    #[test]
    fn the_spark_table_is_near_best_torque_at_part_load() {
        for (engine, best) in [
            ("ford_bob", [(800.0, 26.0, 24.0), (800.0, 36.0, 20.0), (1500.0, 40.0, 24.0), (1500.0, 55.0, 20.0), (2000.0, 36.0, 28.0)]),
            ("gm_ls1", [(800.0, 27.0, 40.0), (1500.0, 29.0, 36.0), (1500.0, 38.0, 28.0), (2000.0, 26.0, 40.0), (3000.0, 101.0, 24.0)]),
            ("mazda_bp4w", [(800.0, 30.0, 20.0), (800.0, 40.0, 16.0), (1500.0, 43.0, 20.0), (1500.0, 59.0, 20.0), (2000.0, 38.0, 24.0)]),
        ] {
            let d = EngineData::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("engines/{engine}.toml"))).unwrap();
            for (rpm, kpa, deg) in best {
                let ours = road_spark(&d, rpm, kpa);
                assert!((ours - deg).abs() <= 4.5, "{engine} {rpm} rpm {kpa} kPa: {ours:.1} against {deg}");
            }
        }
    }
}
