use super::*;
use lughesen_cal::Group;
use crate::injector::FuelPressure;

fn curve(x: [f32; 8], y: [f32; 8]) -> Curve<8> { Curve { x, y } }

fn flat<const X: usize, const Y: usize>(x0: f32, dx: f32, y0: f32, dy: f32, z: f32) -> Table<X, Y> {
    Table { x: core::array::from_fn(|i| x0 + i as f32 * dx), y: core::array::from_fn(|i| y0 + i as f32 * dy), z: [[z; X]; Y] }
}

const CLT: [f32; 8] = [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0];
const VOLTS: [f32; 8] = [6.0, 8.0, 10.0, 12.0, 13.0, 14.0, 15.0, 16.0];

pub fn cal() -> Calibration {
    let mut advance = flat(500.0, 500.0, 20.0, 6.0, 20.0);
    advance.z[0] = [30.0; 16];
    let mut map_estimate = flat(500.0, 600.0, 0.0, 9.0, 40.0);
    map_estimate.z[11] = [98.0; 12];
    Calibration {
        displacement_cc: 500.0, cylinders: 4, firing_order: [1, 3, 4, 2, 0, 0, 0, 0], tdc_deg: [0.0, 180.0, 360.0, 540.0, 0.0, 0.0, 0.0, 0.0], banks: [0; MAX_CYLINDERS], wired: Wired::ByFiringOrder, full_kpa: 101.3, stoich_afr: 14.7, load: LoadSource::ManifoldPressure, fallback_tps_pct: 1.0,
        ve: flat(500.0, 500.0, 20.0, 6.0, 0.8), lambda: flat(500.0, 900.0, 20.0, 12.0, 1.0), advance, map_estimate,
        late_spark: Curve { x: [0.0, 6.0, 12.0, 18.0, 24.0, 30.0], y: [1.0, 0.99, 0.95, 0.9, 0.8, 0.7] },
        coolant_share: Curve { x: [0.0, 5.0, 10.0, 20.0, 50.0, 100.0], y: [0.25; 6] }, manifold_l: 2.0, ivc_btdc_deg: 120.0,
        injector: Injector { flow_mg_ms: 4.0, ref_bar: 3.0, rail_bar: 3.0, pressure: FuelPressure::ManifoldReferenced,
            open_ms: Curve { x: core::array::from_fn(|i| 4.0 * i as f32), y: core::array::from_fn(|i| i as f32) },
            dead_ms: Table { x: VOLTS, y: [1.0, 3.0, 3.5, 4.0], z: [-0.06, 0.0, 0.015, 0.03].map(|more| [3.2, 2.0, 1.25, 0.85, 0.7, 0.55, 0.47, 0.4].map(|v| v + more)) },
            shortest_ms: 0.4, max_duty: 0.75 },
        richest: 0.75,
        inj_end_btdc_deg: Curve { x: core::array::from_fn(|i| 1000.0 * i as f32), y: [400.0; 8] },
        film: Switch::on(FilmCal { stick: curve(CLT, [0.0; 8]), dry_s: curve(CLT, [1.0; 8]), may_dry_faster: curve(CLT, [3.0; 8]), leanest: 1.05, richest: 0.7, rise_c: 0.0, rise_s: 1.0 }), heat: Switch::off(), best_spark: Switch::off(), look_ahead: true, dwell_ms: curve(VOLTS, [6.0, 3.8, 2.8, 2.2, 2.0, 1.8, 1.65, 1.5]),
        crank: curve(CLT, [4.0, 3.0, 2.0, 1.5, 1.3, 1.15, 1.1, 1.05]), after_start: curve(CLT, [0.5, 0.4, 0.3, 0.2, 0.1, 0.05, 0.05, 0.05]),
        after_start_s: 10.0, warm_up: curve(CLT, [1.7, 1.5, 1.35, 1.2, 1.1, 1.03, 1.0, 1.0]),
        run_rpm: 400.0, crank_rpm: 200.0, flood_clear_pct: 90.0,
    }
}

fn warm() -> Readings { Readings { map_kpa: Some(50.0), tps_pct: Some(10.0), clt_c: 85.0, iat_c: 25.0, battery_v: 14.0, rpm: 2000.0, ..Readings::default() } }

/// The facts and the demand of the last millisecond, side by side.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Held { state: EngineState, map_kpa: f32, charge_c: f32, air_mg: f32, enrichment: f32, fuel_mg: f32, inj_ms: f32, advance_deg: f32, dwell_ms: f32 }

fn hold(c: &mut Controller, r: Readings, ms: u32) -> Held {
    for _ in 0..ms { c.judge(&r); c.propose(); }
    let (f, d) = (c.facts, c.now);
    Held { state: f.state, map_kpa: f.map_kpa, charge_c: f.charge_c, air_mg: f.air_mg, enrichment: d.enrichment, fuel_mg: d.fuel_mg,
        inj_ms: d.inj_ms, advance_deg: d.advance_deg, dwell_ms: d.dwell_ms }
}

fn plan(c: &Controller, i: usize) -> Plan { c.plan(i, 20.0, true, 1_000_000) }

fn close(a: f32, b: f32) { assert!((a / b - 1.0).abs() < 1e-3, "{a} against {b}"); }

#[test]
fn speed_density_by_hand() {
    let mut c = Controller::new(cal(), None);
    let d = hold(&mut c, warm(), 11_000);
    assert_eq!((d.state, d.enrichment, d.advance_deg), (EngineState::Running, 1.0, 20.0));
    close(d.charge_c, 40.0);
    // 0.8 x 50 kPa x 500 cc at 313.15 K
    let air = 0.8 * 50e3 * 500e-6 / (287.05 * 313.15) * 1e6;
    close(d.air_mg, air);
    close(d.fuel_mg, air / 14.7);
    close(d.inj_ms, air / 14.7 / 4.0 + 0.55);
    let p = plan(&c, 0);
    assert_eq!((p.advance_deg, p.dwell_ticks, p.inj_end_btdc_deg), (20.0, 1800, 400.0));
    let none = c.plan(0, f32::NAN, true, 1_000_000);
    assert_eq!((none.dwell_ticks, none.inj_ticks), (0, 0), "neither spark nor fuel");
    assert!(p.inj_ticks.abs_diff((d.inj_ms * 1000.0) as u32) <= 1);
}

#[test]
fn low_battery_lengthens_dwell_and_pulse() {
    let mut c = Controller::new(cal(), None);
    let a = hold(&mut c, warm(), 11_000);
    let b = hold(&mut c, Readings { battery_v: 10.0, ..warm() }, 1);
    close(b.dwell_ms, 2.8);
    close(b.inj_ms - a.inj_ms, 0.7);
}

#[test]
fn fixed_rail_pressure_shortens_the_pulse_in_vacuum() {
    let mut k = cal();
    k.injector.pressure = FuelPressure::Fixed;
    let mut c = Controller::new(k, None);
    let d = hold(&mut c, warm(), 11_000);
    let dp = 3.0 + (101.3 - 50.0) / 100.0;
    close(d.inj_ms, d.fuel_mg / (4.0 * (dp / 3.0f32).sqrt()) + 0.55 + 0.03 * (dp - 3.0));
}

#[test]
fn cranking_running_and_back() {
    let mut c = Controller::new(cal(), None);
    let at = |rpm| Readings { rpm, clt_c: 20.0, ..warm() };
    let d = hold(&mut c, at(220.0), 100);
    assert_eq!((d.state, d.enrichment), (EngineState::Cranking, 1.5));
    let d = hold(&mut c, at(450.0), 1);
    assert_eq!(d.state, EngineState::Running);
    close(d.enrichment, 1.2 * 1.2);
    let d = hold(&mut c, at(300.0), 5000);
    assert_eq!((d.state, d.advance_deg), (EngineState::Running, 20.0));
    close(d.enrichment, 1.2 * 1.1); // half the after-start time gone
    close(hold(&mut c, at(300.0), 6000).enrichment, 1.2);
    assert_eq!(hold(&mut c, at(150.0), 1).state, EngineState::Cranking);
    assert_eq!(hold(&mut c, at(0.0), 1).state, EngineState::Stopped);
    assert_eq!(c.now, Demand::default());
}

#[test]
fn flood_clear_stops_the_fuel_only_while_cranking() {
    let mut c = Controller::new(cal(), None);
    let open = |rpm| Readings { rpm, tps_pct: Some(98.0), ..warm() };
    let d = hold(&mut c, open(220.0), 10);
    assert_eq!((d.inj_ms, d.fuel_mg), (0.0, 0.0));
    assert!(d.dwell_ms > 0.0 && plan(&c, 0).fuel_mg.is_none());
    assert!(hold(&mut c, open(500.0), 10).inj_ms > 0.0);
}

#[test]
fn throttle_stands_in_for_a_lost_manifold_sensor() {
    let mut c = Controller::new(cal(), None);
    assert_eq!(hold(&mut c, Readings { map_kpa: None, tps_pct: Some(99.0), ..warm() }, 10).map_kpa, 98.0);
    close(hold(&mut c, Readings { map_kpa: None, tps_pct: None, ..warm() }, 2000).map_kpa, 40.0);
    let mut c = Controller::new(Calibration { load: LoadSource::Throttle, ..cal() }, None);
    assert_eq!(hold(&mut c, Readings { tps_pct: Some(99.0), ..warm() }, 10).map_kpa, 98.0);
}

#[test]
fn atmospheric_pressure_is_learned_only_at_rest() {
    let mut c = Controller::new(Calibration { load: LoadSource::Throttle, ..cal() }, None);
    let rest = Readings { rpm: 0.0, map_kpa: Some(80.0), ..warm() };
    hold(&mut c, rest, 500);
    assert_eq!(hold(&mut c, warm(), 1).map_kpa, 40.0, "not still for long enough");
    hold(&mut c, rest, 1500);
    close(hold(&mut c, warm(), 5000).map_kpa, 40.0 * 80.0 / 101.3);
}

#[test]
fn very_small_pulses_are_held_at_the_metering_minimum_and_reported() {
    let mut c = Controller::new(cal(), None);
    let d = hold(&mut c, Readings { map_kpa: Some(3.0), ..warm() }, 11_000);
    close(d.inj_ms, 0.55 + 0.4);
    close(d.fuel_mg, 0.4 * 4.0);
}

#[test]
fn bad_calibrations_are_refused() {
    let bad = |f: fn(&mut Calibration)| { let mut k = cal(); f(&mut k); k.check().err().map(|p| p.setting) };
    assert_eq!(bad(|_| {}), None);
    assert_eq!(bad(|k| k.ve.z[3][3] = f32::NAN), Some("ve"));
    assert_eq!(bad(|k| k.lambda.z[0][0] = 0.0), Some("lambda"));
    assert_eq!(bad(|k| k.advance.x[4] = 0.0), Some("advance"));
    assert_eq!(bad(|k| k.injector.flow_mg_ms = 0.0), Some("injector.flow_mg_ms"));
    assert_eq!(bad(|k| k.banks[1] = 2), Some("banks"));
    assert_eq!(bad(|k| k.cylinders = 9), Some("cylinders"));
    for order in [[1, 3, 4, 4], [1, 3, 5, 2], [1, 3, 4, 0], [0, 1, 3, 4]] {
        let mut k = cal();
        k.firing_order[..4].copy_from_slice(&order);
        assert_eq!(k.check().unwrap_err().to_string(), "firing_order does not name each cylinder once", "{order:?}");
    }
    assert_eq!(bad(|k| k.firing_order[4] = 5), Some("firing_order"));
    assert_eq!(bad(|k| k.tdc_deg[2] = 180.0), Some("tdc_deg"));
    assert_eq!(bad(|k| k.tdc_deg[0] = 10.0), Some("tdc_deg"));
    assert_eq!(bad(|k| k.full_kpa = 0.0), Some("full_kpa"));
    assert_eq!(bad(|k| k.inj_end_btdc_deg.y[7] = 100.0), Some("inj_end_btdc_deg"));
    assert_eq!(bad(|k| k.richest = 0.4), Some("richest"));
    assert_eq!(bad(|k| k.heat = Switch::on(HeatCal { injector_pace: 0.0, ..crate::heat::tests::cal() })), Some("heat.injector_pace"));
    assert_eq!(bad(|k| k.crank_rpm = 500.0), Some("run_rpm"));
    assert_eq!(bad(|k| k.late_spark.y[0] = 0.99), Some("late_spark"));
    assert_eq!(bad(|k| k.late_spark.y[4] = 0.95), Some("late_spark"));
    assert_eq!(bad(|k| k.late_spark.y[5] = 0.0), Some("late_spark"));
}

/// Throttle snapped open against a manifold that fills with its own lag: the fuel must fit the air that is there when the
/// cylinder closes, not the air there now. Judged without the prediction as well, to show what it is worth.
#[test]
fn an_opening_throttle_is_fuelled_for_the_air_to_come() {
    let k = cal();
    let mut c = Controller::new(k, None);
    let fill_ms = 2.0 / (0.8 * 0.5 * 4.0 * 2000.0 / 120.0) * 1e3;
    let steady = |tps: f32| k.map_estimate.at(2000.0, tps);
    let mut p = steady(80.0);
    let (mut used, mut truth) = (vec![], vec![]);
    for ms in 0..1500 {
        let tps = 80.0 + 20.0 * ((ms as f32 - 1000.0) / 20.0).clamp(0.0, 1.0);
        p += (steady(tps) - p) / fill_ms;
        used.push(hold(&mut c, Readings { tps_pct: Some(tps), map_kpa: Some(p), ..warm() }, 1).map_kpa);
        truth.push(p);
    }
    // 280 degrees and the pulse at 2000 rpm
    let lead = (280.0 / 12.0 + c.now.inj_ms) as usize;
    // from the moment the throttle is open: nothing can foresee the driver's foot
    let worst = |f: &dyn Fn(usize) -> f32| (1020..1400).map(|i| (f(i) / truth[i + lead] - 1.0).abs()).fold(0.0, f32::max);
    let (with, without) = (worst(&|i| used[i]), worst(&|i| truth[i]));
    println!("worst error {:.1} %, unpredicted {:.1} %", with * 100.0, without * 100.0);
    assert!(without > 0.2 && with < 0.25 * without);
    close(*used.last().unwrap(), *truth.last().unwrap());
}

#[test]
fn a_dry_wall_is_wetted_first() {
    let mut k = cal();
    k.film.with.stick = curve(CLT, [0.5; 8]);
    let mut c = Controller::new(k, None);
    let want = hold(&mut c, warm(), 11_000).fuel_mg;
    let first = plan(&c, 1).fuel_mg.unwrap();
    assert!(first > 1.8 * want, "{first} for {want}");
    // cylinder 1 is injected every 60 ms, cylinder 0 never
    for ms in 0..24_000 { if ms % 60 == 0 { c.injected(1); } c.judge(&warm()); c.propose(); }
    let p = |i| plan(&c, i).fuel_mg.unwrap();
    assert!((p(1) / want - 1.0).abs() < 0.05 && p(0) == first, "{} for {want}", p(1));
}

#[test]
fn the_injector_gets_time_to_close_and_tiny_pulses_are_left_out() {
    let mut c = Controller::new(cal(), None);
    let r = Readings { map_kpa: Some(100.0), rpm: 7500.0, clt_c: -40.0, ..warm() };
    let d = hold(&mut c, r, 1);
    // 16 ms cycle
    close(d.inj_ms, 12.0);
    close(d.fuel_mg, (12.0 - 0.55) * 4.0);
    c.now.fuel_mg = 0.79;
    assert_eq!(c.pulse(0.79), Pulse::default());
    close(c.pulse(0.81).fuel_mg, 1.6);
}

/// After a closing throttle the walls go on feeding the cylinders for the load that was.
#[test]
fn wet_walls_are_known_for_the_air_they_need() {
    let mut film = cal();
    (film.film.with.stick, film.film.with.dry_s) = (curve(CLT, [0.8; 8]), curve(CLT, [5.0; 8]));
    let mut c = Controller::new(film, None);
    let run = |c: &mut Controller, kpa: f32, cycles: u32| for _ in 0..cycles {
        hold(c, Readings { map_kpa: Some(kpa), ..warm() }, 60);
        for i in 0..4 { c.injected(i); }
    };
    run(&mut c, 80.0, 400);
    let loaded = c.torque_pct(80.0);
    assert!((0.4..0.75).contains(&(c.facts.burnable_pct / loaded)), "steady: always less than there is, {} of {loaded}", c.facts.burnable_pct);
    run(&mut c, 20.0, 3);
    assert!(c.facts.burnable_pct > 1.2 * c.torque_pct(20.0), "{} against {}", c.facts.burnable_pct, c.torque_pct(20.0));
    run(&mut c, 20.0, 1000);
    assert!(c.facts.burnable_pct < c.torque_pct(20.0));
}

/// Fuel on the walls needs air that dies away with it. Fuel still to be injected does not: it would hold the throttle open, be
/// injected again, and an engine without a load would run away.
#[test]
fn fuel_that_can_be_left_out_asks_for_no_air() {
    let mut k = cal();
    k.injector.shortest_ms = 4.0;
    let mut c = Controller::new(k, None);
    hold(&mut c, warm(), 11_000);
    assert_eq!(c.facts.burnable_pct, 0.0);
}

/// The manifold takes its time to fill, with a sensor or without.
#[test]
fn the_stand_in_for_the_manifold_sensor_fills_like_a_manifold() {
    let mut c = Controller::new(cal(), None);
    let blind = Readings { map_kpa: None, ..warm() };
    close(hold(&mut c, blind, 1000).map_kpa, 40.0);
    let open = Readings { tps_pct: Some(99.0), ..blind };
    let (first, later) = (hold(&mut c, open, 1).map_kpa, hold(&mut c, open, 60).map_kpa);
    assert!(first < 65.0 && later > first + 10.0 && later < 97.0, "{first} then {later}");
    close(hold(&mut c, open, 1000).map_kpa, 98.0);
}

#[test]
fn the_trend_of_the_speed_is_known_but_a_start_is_no_trend() {
    let mut c = Controller::new(cal(), None);
    hold(&mut c, Readings { rpm: 200.0, ..warm() }, 1000);
    hold(&mut c, Readings { rpm: 0.0, ..warm() }, 10);
    hold(&mut c, Readings { rpm: 800.0, ..warm() }, 1);
    assert_eq!(c.facts.rpm_per_s, 0.0);
    for ms in 0..500 { hold(&mut c, Readings { rpm: 2800.0 - 2.0 * ms as f32, ..warm() }, 1); }
    close(c.facts.rpm_per_s, -2000.0);
}

/// What is on the port walls still comes in and must burn.
#[test]
fn without_fuel_the_sparks_go_on() {
    let mut c = Controller::new(cal(), None);
    hold(&mut c, warm(), 100);
    let (with, without) = (plan(&c, 0), c.plan(0, 20.0, false, 1_000_000));
    assert!(with.inj_ticks > 0 && with.fuel_mg.is_some());
    assert_eq!(without, Plan { inj_ticks: 0, fuel_mg: None, ..with });
}

#[test]
fn a_hot_restart_believes_neither_the_sensor_nor_the_injectors() {
    let hot = Calibration { heat: Switch::on(crate::heat::tests::cal()), ..cal() };
    let kept = AtShutOff { air_c: 25.0, sensor_c: 25.0, injector_c: 48.4, clock_s: None };
    let first = |cal, kept, iat_c| { let mut c = Controller::new(cal, kept); let d = hold(&mut c, Readings { clt_c: 90.0, iat_c, ..warm() }, 1); (d, c.at_shut_off()) };
    let (cool, _) = first(hot, Some(kept), 25.0);
    let (soaked, held) = first(hot, Some(kept), 70.0);
    // the same air, the same fuel in the cylinder, and a longer pulse to get it there
    close(soaked.charge_c, cool.charge_c);
    close(soaked.fuel_mg, cool.fuel_mg);
    close((soaked.inj_ms - 0.55) / (cool.inj_ms - 0.55), 1.0 / 0.9429);
    assert_eq!(held, None);
    // with nothing kept, or nothing set, it is all taken at its word
    let believes = first(cal(), None, 70.0).0;
    assert!(believes.charge_c > soaked.charge_c + 30.0);
    assert_eq!((first(hot, None, 70.0).0, first(cal(), Some(kept), 70.0).0), (believes, believes));
}

#[test]
fn an_engine_that_stops_is_remembered() {
    let mut c = Controller::new(Calibration { heat: Switch::on(crate::heat::tests::cal()), ..cal() }, None);
    hold(&mut c, warm(), 10);
    hold(&mut c, Readings { rpm: 0.0, ..warm() }, 1);
    let kept = c.at_shut_off().unwrap();
    assert_eq!((kept.air_c, kept.sensor_c), (25.0, 25.0));
    // standing changes nothing that was kept
    hold(&mut c, Readings { rpm: 0.0, iat_c: 70.0, ..warm() }, 100);
    assert_eq!(c.at_shut_off(), Some(kept));
    close(hold(&mut c, Readings { iat_c: 70.0, ..warm() }, 1).charge_c, 40.0);
}

/// The heat goes with the air and the fuel that pass, so an engine that works sheds it sooner.
#[test]
fn the_heat_of_a_stand_leaves_as_the_engine_runs() {
    let kept = AtShutOff { air_c: 25.0, sensor_c: 25.0, injector_c: 48.4, clock_s: None };
    let mut c = Controller::new(Calibration { heat: Switch::on(crate::heat::tests::cal()), ..cal() }, Some(kept));
    let r = Readings { iat_c: 70.0, ..warm() };
    let (first, later) = (hold(&mut c, r, 1), hold(&mut c, r, 10_000));
    assert!(later.charge_c > first.charge_c + 1.0, "the sensor is believed again, bit by bit");
    let ms = |c: &Controller| c.pulse(10.0).ms;
    let before = ms(&c);
    for i in 0..4000 { c.injected(i % 4); }
    assert!(ms(&c) < before);
}

/// The clock is read at both ends of the stand, and the pump runs while the engine turns.
#[test]
fn a_stand_is_timed_and_a_return_line_cools() {
    let with = |return_s| Calibration { heat: Switch::on(HeatCal { return_s, ..crate::heat::tests::cal() }), ..cal() };
    let at = |s, rpm| Readings { clock_s: Some(s), rpm, clt_c: 90.0, ..warm() };
    let ms = |c: &Controller| c.pulse(10.0).ms;
    let mut c = Controller::new(with(None), None);
    hold(&mut c, at(100, 2000.0), 10);
    let usual = ms(&c);
    hold(&mut c, at(100, 0.0), 1);
    assert_eq!(c.at_shut_off().unwrap().clock_s, Some(100));
    hold(&mut c, at(1900, 0.0), 10);
    let mut cooled = Controller::new(with(Some(5.0)), c.at_shut_off());
    for c in [&mut c, &mut cooled] { hold(c, at(1900, 2000.0), 1); }
    let hot = ms(&c);
    // the air sensor has not moved at all, and still half an hour is half an hour
    assert!(hot > 1.05 * usual, "{hot} {usual}");
    for c in [&mut c, &mut cooled] { hold(c, at(1920, 2000.0), 20_000); }
    assert!(ms(&c) > 1.05 * usual && ms(&cooled) < 1.01 * usual, "{} {} {usual}", ms(&c), ms(&cooled));
}

/// Up a mountain without a stop: with a sensor for the air pressure the fuel follows; without one it is that of the last stop.
#[test]
fn the_air_pressure_is_followed_while_the_engine_runs() {
    let run = |baro_kpa, ms| {
        let mut c = Controller::new(cal(), None);
        hold(&mut c, Readings { rpm: 0.0, map_kpa: Some(101.0), baro_kpa: Some(101.0), ..warm() }, 1500);
        hold(&mut c, Readings { baro_kpa, ..warm() }, ms);
        c.baro_kpa
    };
    close(run(Some(80.0), 8000), 80.0);
    assert!(run(Some(80.0), 20) > 100.0, "but not in a blink");
    assert_eq!((run(None, 8000), run(Some(10.0), 8000)), (101.0, 101.0));
    // at key-on at once, before anything has stood for long
    let mut c = Controller::new(cal(), None);
    hold(&mut c, Readings { rpm: 0.0, baro_kpa: Some(75.0), ..warm() }, 1);
    assert_eq!(c.baro_kpa, 75.0);
}

/// By speed, for the pulse and for what the port walls have given by the time the valve closes.
#[test]
fn the_end_of_injection_goes_by_the_speed() {
    let k = cal();
    let mut inj_end_btdc_deg = k.inj_end_btdc_deg;
    inj_end_btdc_deg.y[4..].fill(500.0);
    let mut c = Controller::new(Calibration { inj_end_btdc_deg, ..k }, None);
    let mut end = |rpm| { hold(&mut c, Readings { rpm, ..warm() }, 1); (plan(&c, 0).inj_end_btdc_deg, c.lead()) };
    assert_eq!((end(2000.0), end(3500.0).0, end(5000.0)), ((400.0, 280.0 / 720.0), 450.0, (500.0, 380.0 / 720.0)));
}

/// A blown engine: torque is a share of what it makes at its own full pressure, and a pressure on its way past the air's is looked
/// ahead to.
#[test]
fn full_torque_may_need_more_than_the_air_pressure() {
    let mut map_estimate = flat(500.0, 600.0, 0.0, 9.0, 40.0);
    map_estimate.z[11] = [200.0; 12];
    let mut c = Controller::new(Calibration { full_kpa: 200.0, map_estimate, ..cal() }, None);
    hold(&mut c, warm(), 100);
    close(c.torque_pct(100.0), 50.0);
    assert!(c.throttle_pct(99.0) > 97.0);
    let ahead = hold(&mut c, Readings { tps_pct: Some(100.0), map_kpa: Some(95.0), ..warm() }, 5).map_kpa;
    assert!(ahead > 105.0, "{ahead}");
}

/// The manifold's sensor reads 2 kPa high: so must the air pressure, at rest and up the mountain, or an idling engine is given
/// the wrong throttle. A sensor that is far off is broken, and is not followed.
#[test]
fn two_pressure_sensors_that_differ_are_made_to_agree() {
    let run = |map, up| {
        let mut c = Controller::new(cal(), None);
        hold(&mut c, Readings { rpm: 0.0, map_kpa: Some(map), baro_kpa: Some(100.0), ..warm() }, 1500);
        let at_rest = c.baro_kpa;
        hold(&mut c, Readings { baro_kpa: Some(up), ..warm() }, 9000);
        (at_rest, c.baro_kpa)
    };
    let (rest, up) = run(102.0, 80.0);
    close(rest, 102.0);
    close(up, 82.0);
    close(run(60.0, 80.0).1, 80.0);
}

/// While the starter turns an engine whose speed is not known yet, its manifold is no measure of the air outside.
#[test]
fn a_cranked_manifold_is_not_the_air_pressure() {
    for baro_kpa in [None, Some(101.0)] {
        let mut c = Controller::new(cal(), None);
        let rest = Readings { rpm: 0.0, map_kpa: Some(99.0), baro_kpa, ..warm() };
        hold(&mut c, rest, 1200);
        hold(&mut c, Readings { turning: true, map_kpa: Some(96.5), ..rest }, 2000);
        close(c.baro_kpa, 99.0);
        // and the wait begins again when it stops
        hold(&mut c, Readings { map_kpa: Some(96.5), ..rest }, 900);
        close(c.baro_kpa, 99.0);
    }
}

/// Where knock holds the spark back, the engine gives less than the air could, and loses more by a still later spark.
#[test]
fn torque_is_reckoned_from_the_best_spark() {
    let best = |deg: f32| Switch::on(BestSpark { btdc: Table { z: core::array::from_fn(|j| [if j > 10 { deg } else { 20.0 }; 16]), ..cal().advance } });
    let at = |best_spark, kpa| {
        let mut c = Controller::new(Calibration { best_spark, full_kpa: 95.0, ..cal() }, None);
        hold(&mut c, Readings { map_kpa: Some(kpa), ..warm() }, 11_000);
        (c.offer().best_btdc, c.torque_pct(kpa))
    };
    let (none, as_table, early) = (at(Switch::off(), 50.0), at(best(20.0), 50.0), at(best(32.0), 50.0));
    assert_eq!((none, as_table), ((20.0, none.1), none), "off is the same as a copy of the spark table");
    // full torque is what there is at 12 degrees late: 0.95 of the best
    assert_eq!(early.0, 20.0);
    close(early.1, none.1 / 0.95);
    let full = at(best(32.0), 95.0);
    assert_eq!(full.0, 32.0);
    close(full.1, 100.0);
    assert_eq!(at(best(5.0), 95.0).0, 20.0, "best is never later than the spark that is used");
}

/// To map an engine, or to find out which model is wrong, each can be taken out of the way.
#[test]
fn every_model_can_be_switched_off() {
    let mut k = cal();
    k.film.with.stick = curve(CLT, [0.5; 8]);
    let fuel = |k: Calibration| {
        let mut c = Controller::new(k, None);
        hold(&mut c, warm(), 100);
        c.injected(0);
        let burnable = c.judge(&warm()).burnable_pct;
        (c.injection(0).fuel_mg / c.now.fuel_mg, burnable)
    };
    assert!(fuel(k).0 > 1.2 && fuel(k).1 > 0.0);
    k.film.on = false;
    assert_eq!(fuel(k), (1.0, 0.0));

    let ahead = |look_ahead| {
        let mut c = Controller::new(Calibration { look_ahead, ..cal() }, None);
        hold(&mut c, Readings { tps_pct: Some(5.0), ..warm() }, 2000);
        hold(&mut c, Readings { tps_pct: Some(99.0), ..warm() }, 5).map_kpa
    };
    assert!(ahead(true) > 55.0);
    assert_eq!(ahead(false), 50.0);
    // the model behind it still stands in for a lost sensor
    let mut c = Controller::new(Calibration { look_ahead: false, ..cal() }, None);
    close(hold(&mut c, Readings { map_kpa: None, tps_pct: Some(99.0), ..warm() }, 10).map_kpa, 98.0);
}

/// An LS1: fires 1-8-7-2-6-5-4-3, even numbers on the second bank.
#[test]
fn every_cylinder_gets_the_outputs_it_is_wired_to() {
    let ls1 = Calibration { cylinders: 8, firing_order: [1, 8, 7, 2, 6, 5, 4, 3], tdc_deg: core::array::from_fn(|i| 90.0 * i as f32), banks: [0, 1, 0, 1, 0, 1, 0, 1], ..cal() };
    assert_eq!(ls1.check(), Ok(()));
    let (ign, inj): (Vec<_>, Vec<_>) = (0..8).map(|i| (OutputId(i), OutputId(10 + i))).unzip();
    let wired = |wired| { let k = Calibration { wired, ..ls1 }; (0..8).map(|i| { let c = k.cylinder(i, &ign, &inj).unwrap(); (c.ign.0, c.inj.0 - 10, c.tdc_deg) }).collect::<Vec<_>>() };
    assert_eq!(wired(Wired::ByFiringOrder)[..3], [(0, 0, 0.0), (1, 1, 90.0), (2, 2, 180.0)]);
    assert_eq!(wired(Wired::ByCylinder)[..3], [(0, 0, 0.0), (7, 7, 90.0), (6, 6, 180.0)]);
    assert_eq!(ls1.banks_in_order(), [0, 1, 0, 1, 1, 0, 1, 0]);
    assert_eq!(Controller::new(ls1, None).offer().cut_order, cut_order(&[0, 1, 0, 1, 1, 0, 1, 0], 8), "a cut takes from both banks as they fire");
    assert!(ls1.cylinder(8, &ign, &inj).is_none() && ls1.cylinder(7, &ign[..7], &inj).is_none(), "no such cylinder, no such output");
    assert!(cal().cylinder(4, &ign, &inj).is_none());
}

/// An electronic throttle opens only after the pedal, and by then there would be fuel: what counts is the foot.
#[test]
fn a_flooded_engine_is_cleared_by_the_pedal_if_there_is_one() {
    let clears = |pedal_pct, tps_pct| {
        let mut c = Controller::new(cal(), None);
        hold(&mut c, Readings { rpm: 200.0, pedal_pct, tps_pct, ..warm() }, 10);
        assert_eq!(c.demand().clearing, c.demand().fuel_mg == 0.0);
        c.demand().clearing
    };
    assert!(clears(Some(100.0), Some(5.0)), "the plate is still shut");
    assert!(!clears(Some(0.0), Some(100.0)), "the plate is open, but nobody asked for it");
    assert!(clears(None, Some(100.0)) && !clears(None, Some(5.0)), "a throttle on a cable");
}

/// A slow engine is full long before the throttle is. Between nearly all torque and all of it the plate must not jump, or the noise
/// of the pedal's sensor shakes it.
#[test]
fn the_last_of_the_torque_opens_the_throttle_the_rest_of_the_way() {
    // all the air there is from half open on; with a restriction on the way it never comes up to what the settings call full
    for most in [101.4, 99.0] {
        let mut k = cal();
        for (row, pct) in k.map_estimate.z.iter_mut().zip(k.map_estimate.y) { *row = [30.0 + (pct * 1.45).min(most - 30.0); 12]; }
        let mut c = Controller::new(k, None);
        hold(&mut c, warm(), 10);
        let at: Vec<f32> = (0..=1000).map(|i| c.throttle_pct(i as f32 * 0.1)).collect();
        let jump = at.windows(2).map(|w| w[1] - w[0]).fold(0.0, f32::max);
        assert!(jump < 1.5 && at.windows(2).all(|w| w[1] >= w[0]), "{jump} % at once, {most} kPa at most");
        assert_eq!(at[1000], 100.0);
        assert!(at[900] < 50.0, "no more than it takes: {}", at[900]);
    }
}
