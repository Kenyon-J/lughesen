use super::*;
use crate::decoder::{CamConfig, DecoderConfig};

struct Hal { now: u32, map: u16, supply: u16 }
const MAP: AnalogId = AnalogId(0);
const SUPPLY: AnalogId = AnalogId(1);
impl Adc for Hal {
    fn adc(&self, ch: AnalogId) -> u16 { if ch == MAP { self.map } else { self.supply } }
    fn adc_vref(&self) -> f32 { 3.3 }
}
impl Timebase for Hal {
    fn now(&self) -> Ticks { Ticks(self.now) }
    fn tick_hz(&self) -> u32 { 1_000_000 }
}

/// A 36-1 wheel; the pressure swings by 1000 counts and the speed by 30 % every 120 degrees.
struct Rig { hal: Hal, dec: Decoder, avg: Averager, t: f64, deg: u32 }

impl Rig {
    fn new() -> Rig {
        Rig { hal: Hal { now: 0, map: 0, supply: 4000 }, t: 0.0, deg: 0,
            avg: Averager::new(TurnConfig { window_deg: 120.0, map: Some(MAP), sensor_supply: SUPPLY }),
            dec: Decoder::new(DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 270.0, cam: Some(CamConfig { angle_deg: 600.0, tol_deg: 30.0 }),
                gaps_to_sync: 2, sensor_delay_ticks: 0, stall_ticks: 250_000 }).unwrap() }
    }

    /// Turn by `deg` at about `rpm`.
    fn turn(&mut self, deg: u32, rpm: f64, mut each: impl FnMut(&mut Hal, Turn)) {
        for _ in 0..deg {
            let swing = (self.deg as f64 * 3.0).to_radians().sin();
            self.t += 1e6 / (6.0 * rpm) * (1.0 + 0.3 * swing);
            (self.hal.now, self.hal.map) = (self.t as u32, (2000.0 + 1000.0 * swing) as u16);
            each(&mut self.hal, self.avg.turn());
            if self.deg % 720 == 600 { self.dec.on_cam_edge(Ticks(self.hal.now)); }
            if self.deg.is_multiple_of(10) && self.deg % 360 != 260 {
                self.dec.on_crank_edge(Ticks(self.hal.now));
                self.avg.on_tooth(&self.hal, &self.dec);
            }
            self.deg += 1;
        }
    }
}

#[test]
fn it_crosses_whole() {
    for map in [None, Some(Share { mean: 0.5, low: 0.25, high: f32::INFINITY })] {
        let t = Turn { teeth: 7, rpm: 812.5, map };
        assert_eq!(Turn::from_words(t.to_words()), t);
    }
}

#[test]
fn a_swing_within_the_window_averages_out() {
    let mut r = Rig::new();
    r.turn(720 * 3, 1000.0, |_, _| ());
    let mut windows = 0;
    r.turn(720 * 2, 1000.0, |_, t| {
        let m = t.map.unwrap();
        assert!((m.mean - 0.5).abs() < 0.02 && m.low < 0.27 && m.high > 0.73, "{m:?}");
        assert!((t.rpm - 1000.0).abs() < 40.0, "{}", t.rpm);
        windows += 1;
    });
    assert!(windows > 0);
}

/// Sensor and supply sag together: the share stays, whatever the supply is by the time anyone looks.
#[test]
fn a_sagging_supply_does_not_move_a_ratiometric_sensor() {
    let mut r = Rig::new();
    r.turn(720 * 3, 1000.0, |_, _| ());
    r.turn(720, 1000.0, |h, t| {
        let sag = 1.0 - 0.1 * (h.now % 20_000) as f32 / 20_000.0;
        (h.map, h.supply) = ((h.map as f32 * sag) as u16, (4000.0 * sag) as u16);
        assert!((t.map.unwrap().mean - 0.5).abs() < 0.02, "{t:?}");
    });
}

#[test]
fn a_dead_supply_shows_in_the_extremes() {
    let mut r = Rig::new();
    r.turn(720 * 3, 1000.0, |_, _| ());
    r.turn(360, 1000.0, |h, _| (h.map, h.supply) = (0, 0));
    assert_eq!(r.avg.turn().map.unwrap().high, f32::INFINITY);
}

#[test]
fn after_a_loss_nothing_of_the_old_speed_is_left() {
    let mut r = Rig::new();
    // up to and with the tooth at 50 degrees
    r.turn(720 * 4 + 51, 3000.0, |_, _| ());
    let before = r.avg.turn();
    r.avg.on_position_lost();
    assert_eq!(r.avg.turn(), Turn { teeth: before.teeth, ..Turn::default() });
    r.turn(20, 2100.0, |_, _| ());
    assert!(r.avg.turn().rpm > 0.0 && r.avg.turn().rpm < 2600.0, "{}", r.avg.turn().rpm);
    assert!(r.avg.turn().teeth > before.teeth && r.avg.turn().map.is_none());
}
