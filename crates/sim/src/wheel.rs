//! Constant-speed N-M crank wheel with a single-tooth cam (S1 stub; S2 replaces it with the engine model).
//! Tooth k of each revolution rises at k * 360/N degrees and falls half a pitch later; the first tooth after the
//! gap is at cycle angle 0. The cam rises once per 720 degrees at `cam_angle_deg`.
use crate::{bus::{Bus, SignalId}, model::{EngineClock, Model}, time::Time};
use anyhow::ensure;

#[derive(Clone, Debug)]
pub struct WheelConfig {
    pub rpm: f64,
    pub teeth: u32,
    pub missing: u32,
    pub cam_angle_deg: f64,
    pub crank_net: String,
    pub cam_net: String,
}

pub struct WheelStub {
    ps_per_deg: f64,
    rpm: f64,
    edges: Vec<(f64, SignalId, f64)>,
    cycle: i64,
    idx: usize,
}

impl WheelStub {
    pub fn new(cfg: &WheelConfig, bus: &mut Bus) -> anyhow::Result<Self> {
        ensure!(cfg.rpm > 0.0, "wheel.rpm must be positive");
        ensure!(cfg.teeth >= 2 && cfg.missing < cfg.teeth, "wheel: need teeth >= 2 and missing < teeth");
        let pitch = 360.0 / cfg.teeth as f64;
        ensure!(
            cfg.cam_angle_deg >= 0.0 && cfg.cam_angle_deg + pitch / 2.0 < 720.0,
            "wheel.cam_angle_deg must leave the cam tooth inside 0..720"
        );
        let crank = bus.signal(&format!("sensor.{}", cfg.crank_net));
        let cam = bus.signal(&format!("sensor.{}", cfg.cam_net));
        let mut edges = Vec::new();
        for rev in 0..2 {
            for k in 0..(cfg.teeth - cfg.missing) {
                let a = rev as f64 * 360.0 + k as f64 * pitch;
                edges.push((a, crank, 1.0));
                edges.push((a + pitch / 2.0, crank, 0.0));
            }
        }
        edges.push((cfg.cam_angle_deg, cam, 1.0));
        edges.push((cfg.cam_angle_deg + pitch / 2.0, cam, 0.0));
        edges.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        Ok(WheelStub { ps_per_deg: 1e12 / (cfg.rpm / 60.0 * 360.0), rpm: cfg.rpm, edges, cycle: 0, idx: 0 })
    }

    fn time_of(&self, cycle: i64, angle: f64) -> Time {
        Time(((cycle as f64 * 720.0 + angle) * self.ps_per_deg).round() as i64)
    }
}

impl Model for WheelStub {
    fn next_event(&self) -> Option<Time> {
        Some(self.time_of(self.cycle, self.edges[self.idx].0))
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        loop {
            let (a, id, v) = self.edges[self.idx];
            if self.time_of(self.cycle, a) > t {
                break;
            }
            bus.set(t, id, v);
            self.idx += 1;
            if self.idx == self.edges.len() {
                self.idx = 0;
                self.cycle += 1;
            }
        }
    }
}

impl EngineClock for WheelStub {
    fn angle_deg(&self, t: Time) -> f64 {
        (t.0 as f64 / self.ps_per_deg).rem_euclid(720.0)
    }
    fn rpm(&self) -> f64 {
        self.rpm
    }
}

impl crate::model::Plant for WheelStub {}

impl WheelConfig {
    /// The S1 stub frame: first tooth after the gap at 0, eight evenly spaced cylinders.
    pub fn plant_info(&self) -> crate::model::PlantInfo {
        crate::model::PlantInfo { cylinders: 8, tdc_deg: (0..8).map(|i| i as f64 * 90.0).collect(), firing_order: (1..=8).collect(), teeth: self.teeth,
            missing: self.missing, rev0_tooth_deg: 0.0, cam_deg: self.cam_angle_deg, max_rpm: 9000.0, tune: None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> WheelConfig {
        WheelConfig { rpm: 6000.0, teeth: 36, missing: 1, cam_angle_deg: 650.0,
            crank_net: "TRIG_CRANK".into(), cam_net: "TRIG_CAM1".into() }
    }

    #[test]
    fn one_cycle_has_70_crank_teeth_and_one_cam_tooth() {
        let mut bus = Bus::new();
        let mut w = WheelStub::new(&cfg(), &mut bus).unwrap();
        let end = Time::ms(20); // 720 degrees at 6000 rpm
        while let Some(t) = w.next_event() {
            if t >= end {
                break;
            }
            w.advance(t, &mut bus);
        }
        let log = bus.drain();
        let crank = bus.lookup("sensor.TRIG_CRANK").unwrap();
        let cam = bus.lookup("sensor.TRIG_CAM1").unwrap();
        assert_eq!(log.iter().filter(|c| c.id == crank && c.value == 1.0).count(), 70);
        assert_eq!(log.iter().filter(|c| c.id == cam && c.value == 1.0).count(), 1);
        assert_eq!(log[0].t, Time::ZERO);
        let second_rise = log.iter().filter(|c| c.id == crank && c.value == 1.0).nth(1).unwrap().t;
        assert_eq!(second_rise, Time(277_777_778)); // 10 degrees at 36000 deg/s
    }

    #[test]
    fn angle_tracks_time() {
        let mut bus = Bus::new();
        let w = WheelStub::new(&cfg(), &mut bus).unwrap();
        assert!((w.angle_deg(Time::us(2500)) - 90.0).abs() < 1e-6);
        assert!((w.angle_deg(Time::ms(21)) - 36.0).abs() < 1e-6);
    }

    #[test]
    fn rejects_cam_outside_cycle() {
        let mut c = cfg();
        c.cam_angle_deg = 719.0;
        assert!(WheelStub::new(&c, &mut Bus::new()).is_err());
    }
}
