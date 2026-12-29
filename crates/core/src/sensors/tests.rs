use super::*;
use crate::turn::Share;

struct Hal { adc: [u16; 32], faults: Vec<&'static str> }
impl Adc for Hal {
    fn adc(&self, ch: AnalogId) -> u16 { self.adc[ch.0 as usize] }
    fn adc_vref(&self) -> f32 { 3.3 }
}
impl Telemetry for Hal {
    fn note(&mut self, n: Note) { if let Note::SensorFault { ch } = n { self.faults.push(ch.analog().name); } }
}
fn id(n: &str) -> AnalogId { AnalogId::find(n).unwrap() }

const PLAIN: FrontEnd = FrontEnd { series_ohm: 1000.0, shunt_ohm: Some(1980.0), pull_up_ohm: None };
const PULLED: FrontEnd = FrontEnd { pull_up_ohm: Some(2490.0), ..PLAIN };

fn ntc() -> Transfer {
    let pts = [(-40.0, 100_700.0), (0.0, 9420.0), (20.0, 3520.0), (40.0, 1459.0), (80.0, 332.0), (100.0, 177.0), (150.0, 47.0)];
    Transfer::Thermistor(core::array::from_fn(|i| pts[i.min(6)]))
}

pub fn cfg() -> SensorsConfig {
    let temp = |ch| Some(SensorConfig { ch: id(ch), fe: PULLED, transfer: ntc(), valid: (-39.0, 149.0), smooth_ms: 20.0 });
    SensorsConfig {
        adc_vref: 3.3,
        battery: SupplyConfig { ch: id("VBATT_SNS"), fe: FrontEnd { series_ohm: 56e3, shunt_ohm: Some(10e3), pull_up_ohm: None }, valid: (5.0, 18.0) },
        sensor_supply: SupplyConfig { ch: id("SENS5V_SNS"), fe: FrontEnd { series_ohm: 10e3, shunt_ohm: Some(10e3), pull_up_ohm: None }, valid: (4.5, 5.5) },
        map: Some(SensorConfig { ch: id("AN1"), fe: PLAIN, transfer: Transfer::Linear { min: 10.0, at_min_v: 0.0, max: 105.0, at_max_v: 5.0 }, valid: (0.2, 4.94), smooth_ms: 0.0 }),
        pedal: Some(SensorConfig { ch: id("AN5"), fe: PLAIN, transfer: Transfer::Linear { min: 0.0, at_min_v: 0.8, max: 100.0, at_max_v: 4.2 }, valid: (0.55, 4.45), smooth_ms: 0.0 }),
        tps: Some(SensorConfig { ch: id("AN4"), fe: PLAIN, transfer: Transfer::Linear { min: 0.0, at_min_v: 0.5, max: 100.0, at_max_v: 4.5 }, valid: (0.25, 4.75), smooth_ms: 0.0 }),
        clt: temp("AN2"), iat: temp("AN3"), map_window_deg: 120.0, fallback_v: 13.5, fallback_clt_c: 80.0, fallback_iat_c: 30.0,
    }
}

/// Pin counts for connector volts through a front end.
fn counts(v: f32, fe: FrontEnd) -> u16 { (v / fe.gain() / 3.3 * 4095.0).round() as u16 }

/// Connector volts of a thermistor of `r` ohm.
fn ntc_volts(r: f32, vs: f32) -> f32 {
    let load = 1000.0 + 1980.0;
    let g = 1.0 / r + 1.0 / load + 1.0 / 2490.0;
    vs / 2490.0 / g
}

/// Everything healthy with sensor supply `vs`: 57.5 kPa, 50 % throttle, 80 degC coolant, 20 degC air, 13 V.
fn hal(vs: f32) -> Hal {
    let mut h = Hal { adc: [0; 32], faults: vec![] };
    let mut set = |n: &str, c: u16| h.adc[id(n).0 as usize] = c;
    set("SENS5V_SNS", counts(vs, cfg().sensor_supply.fe));
    set("VBATT_SNS", counts(13.0, cfg().battery.fe));
    set("AN1", counts(2.5 * vs / 5.0, PLAIN));
    set("AN4", counts(2.5 * vs / 5.0, PLAIN));
    set("AN5", counts(1.65 * vs / 5.0, PLAIN));
    set("AN2", counts(ntc_volts(332.0, vs), PULLED));
    set("AN3", counts(ntc_volts(3520.0, vs), PULLED));
    h
}

fn run(s: &mut Sensors, h: &mut Hal, ms: u32) -> Readings { for _ in 0..ms { s.on_tick(h, &Turn::default(), None); } s.readings() }

#[test]
fn values_do_not_depend_on_the_sensor_supply() {
    for vs in [4.8, 5.0, 5.2] {
        let (mut s, mut h) = (Sensors::new(cfg()), hal(vs));
        let r = run(&mut s, &mut h, 200);
        assert!((r.map_kpa.unwrap() - 57.5).abs() < 0.15 && (r.tps_pct.unwrap() - 50.0).abs() < 0.15, "{vs} V: {r:?}");
        assert!((r.clt_c - 80.0).abs() < 0.3 && (r.iat_c - 20.0).abs() < 0.2 && (r.battery_v - 13.0).abs() < 0.03, "{vs} V: {r:?}");
        assert!(h.faults.is_empty());
    }
}

#[test]
fn a_broken_wire_is_reported_once_and_replaced() {
    for (net, counts) in [("AN1", 0), ("AN4", 4095), ("AN2", 0), ("AN3", counts(5.0 * 2980.0 / 5470.0, PULLED)), ("VBATT_SNS", 0)] {
        let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
        let before = run(&mut s, &mut h, 200);
        h.adc[id(net).0 as usize] = counts;
        let held = run(&mut s, &mut h, 40);
        assert_eq!(held.tps_suspect, net == "AN4");
        assert_eq!(Readings { tps_suspect: false, ..held }, before, "{net}: the last good value stands meanwhile");
        assert!(h.faults.is_empty());
        let r = run(&mut s, &mut h, 1000);
        assert_eq!(h.faults, [net]);
        match net {
            "AN1" => assert_eq!(r.map_kpa, None),
            "AN4" => assert_eq!(r.tps_pct, None),
            "AN2" => assert_eq!(r.clt_c, 80.0),
            "AN3" => assert_eq!(r.iat_c, 30.0),
            _ => assert_eq!(r.battery_v, 13.5),
        }
    }
}

#[test]
fn short_glitches_are_ridden_out_and_repairs_accepted() {
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    let before = run(&mut s, &mut h, 200);
    let map = h.adc[id("AN1").0 as usize];
    for _ in 0..20 {
        h.adc[id("AN1").0 as usize] = 0;
        run(&mut s, &mut h, 30);
        h.adc[id("AN1").0 as usize] = map;
        run(&mut s, &mut h, 5);
    }
    assert_eq!((s.readings().map_kpa, h.faults.len()), (before.map_kpa, 0));
    h.adc[id("AN1").0 as usize] = 0;
    run(&mut s, &mut h, 100);
    h.adc[id("AN1").0 as usize] = map;
    assert_eq!(run(&mut s, &mut h, 400).map_kpa, None);
    assert!(run(&mut s, &mut h, 200).map_kpa.is_some());
}

#[test]
fn a_shorted_sensor_supply_is_one_fault() {
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    run(&mut s, &mut h, 200);
    for n in ["SENS5V_SNS", "AN1", "AN2", "AN3", "AN4"] { h.adc[id(n).0 as usize] = 0; }
    let r = run(&mut s, &mut h, 500);
    assert_eq!(h.faults, ["SENS5V_SNS"]);
    assert_eq!((r.map_kpa, r.tps_pct, r.clt_c, r.iat_c), (None, None, 80.0, 30.0));
}

/// Pin counts of the pressure sensor at `v` connector volts, over those of a 5 V supply.
fn share(v: f32) -> f32 { counts(v, PLAIN) as f32 / counts(5.0, cfg().sensor_supply.fe) as f32 }

#[test]
fn a_turning_engine_gives_the_mean_over_the_window() {
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    let mut turn = Turn { teeth: 0, rpm: 900.0, map: Some(Share { mean: share(3.0), low: share(1.0), high: share(4.5) }) };
    let mut run = |s: &mut Sensors, turn: &mut Turn, ms: u32, teeth: u32| {
        for _ in 0..ms { turn.teeth = turn.teeth.wrapping_add(teeth); s.on_tick(&mut h, turn, None); }
        s.readings()
    };
    let r = run(&mut s, &mut turn, 100, 1);
    assert!((r.map_kpa.unwrap() - 67.0).abs() < 0.2 && r.rpm == 900.0, "{r:?}: 3 V, though the input reads 2.5 V now");
    // the wire shorts to 5 V during a window: the old mean stands
    turn.map = Some(Share { mean: share(4.8), low: share(3.0), high: share(5.0) });
    assert_eq!(run(&mut s, &mut turn, 40, 1).map_kpa, r.map_kpa);
    // no teeth for a while: still believed, then not turning and read directly
    assert_eq!(run(&mut s, &mut turn, 240, 0).rpm, 900.0);
    let r = run(&mut s, &mut turn, 20, 0);
    assert!(r.rpm == 0.0 && (r.map_kpa.unwrap() - 57.5).abs() < 0.2, "{r:?}");
}

#[test]
fn a_reading_below_range_is_believed_only_in_deep_vacuum() {
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    run(&mut s, &mut h, 200);
    h.adc[id("AN1").0 as usize] = 5;
    for _ in 0..1000 { s.on_tick(&mut h, &Turn::default(), Some(15.0)); }
    let r = s.readings().map_kpa.unwrap();
    assert!((r - 13.8).abs() < 0.1 && h.faults.is_empty(), "{r}: the bottom of the range (0.2 V), and no fault");
    for _ in 0..60 { s.on_tick(&mut h, &Turn::default(), Some(40.0)); }
    assert_eq!((s.readings().map_kpa, h.faults.as_slice()), (None, ["AN1"].as_slice()), "the throttle says 40 kPa");
    // above the range is always a fault
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    h.adc[id("AN1").0 as usize] = 4095;
    for _ in 0..60 { s.on_tick(&mut h, &Turn::default(), Some(15.0)); }
    assert_eq!(h.faults, ["AN1"]);
}

#[test]
fn the_value_held_is_from_before_the_wire_broke() {
    let (mut s, mut h) = (Sensors::new(cfg()), hal(5.0));
    let before = run(&mut s, &mut h, 200);
    // the input filter takes a few milliseconds to reach the rail
    for v in [3.4, 4.2] { h.adc[id("AN4").0 as usize] = counts(v, PLAIN); run(&mut s, &mut h, 1); }
    h.adc[id("AN4").0 as usize] = 4095;
    assert_eq!(run(&mut s, &mut h, 30).tps_pct, before.tps_pct);
}
