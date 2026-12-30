//! Teeth and a plan in, every cylinder's edges out.
use super::*;
use crate::{capture::Capture, decoder::CamConfig, scheduler::{Plan, tests::{cylinders, plan, scfg}}, test_hal::Hal, wires::{PositionOut, Wires}};
use lughesen_hal::{OutputId, Slot, Ticks};

/// A 36-1 wheel at constant speed on a 1 MHz clock; the plan is already there.
struct Rig {
    hal: Hal,
    capture: Capture<'static>,
    planner: Planner<'static>,
    position: PositionOut<'static>,
    us_per_deg: f64,
    teeth: u32,
    cams: u32,
}

impl Rig {
    fn new(rpm: f64, plan: Plan) -> Rig {
        let mut ends = Box::leak(Box::<Wires>::default()).split(Box::leak(Box::new(crate::log::Log::new())));
        ends.control.1.write([plan; MAX_CYLINDERS]);
        let decoder = DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 0.0, cam: Some(CamConfig { angle_deg: 200.0, tol_deg: 30.0 }),
            gaps_to_sync: 2, sensor_delay_ticks: 0, stall_ticks: 100_000 };
        Rig { hal: Hal::default(), capture: Capture::new(ends.edge),
            planner: Planner::new(PlannerConfig { decoder, scheduler: scfg(), turn: TurnConfig { window_deg: 120.0, map: None, sensor_supply: lughesen_hal::AnalogId(0) } }, &cylinders(), ends.angle).unwrap(),
            position: ends.control.0, us_per_deg: 1e6 / (6.0 * rpm), teeth: 0, cams: 0 }
    }

    fn at(&self, deg: u32) -> u32 { (deg as f64 * self.us_per_deg) as u32 }

    fn run(&mut self, cycles: u32) {
        let end = self.hal.now + self.at(720 * cycles);
        loop {
            let compare = self.hal.slots.iter().enumerate().filter_map(|(i, s)| s.map(|s| (s.2.0, i))).min();
            let (tooth, cam) = (self.at(self.teeth / 35 * 360 + self.teeth % 35 * 10), self.at(self.cams * 720 + 205));
            let next = tooth.min(cam).min(compare.map_or(u32::MAX, |c| c.0));
            if next >= end { break; }
            self.hal.now = self.hal.now.max(next);
            if next == tooth {
                self.teeth += 1;
                self.capture.crank(Ticks(tooth));
            } else if next == cam {
                self.cams += 1;
                self.capture.cam(Ticks(cam));
            } else if let Some((_, i)) = compare {
                let (out, level, _) = self.hal.slots[i].take().unwrap();
                self.hal.write(out, level);
                self.capture.fired(Slot(i as u8));
            }
            self.planner.run(&mut self.hal);
        }
        self.hal.now = end;
    }

    /// Times `out` was switched on (or off).
    fn edges(&self, out: OutputId, on: bool) -> Vec<u32> { self.hal.log.iter().filter(|l| l.1 == out && l.2 == on).map(|l| l.0).collect() }
    fn on(&self) -> usize { cylinders().iter().flat_map(|c| [c.ign, c.inj]).filter(|&o| self.edges(o, true).len() > self.edges(o, false).len()).count() }
}

#[test]
fn every_cylinder_gets_its_spark_and_its_fuel() {
    let mut r = Rig::new(3000.0, plan());
    r.run(20);
    for c in cylinders() {
        for (out, off_btdc) in [(c.ign, plan().advance_deg), (c.inj, plan().inj_end_btdc_deg)] {
            let off = r.edges(out, false);
            assert!(off.len() >= 17, "{}: {}", out.output().name, off.len());
            for t in &off[1..] {
                let error = (t.to_owned() as f64 / r.us_per_deg - (c.tdc_deg - off_btdc) as f64 + 360.0).rem_euclid(720.0) - 360.0;
                assert!(error.abs() < 0.2, "{} off by {error:.2} degrees", out.output().name);
            }
        }
    }
}

#[test]
fn injections_are_counted_for_the_cylinder_that_got_them() {
    // more of them than a count can hold
    let mut r = Rig::new(3000.0, plan());
    r.run(300);
    let counted = r.position.read().injections;
    for (c, n) in cylinders().iter().zip(counted) {
        let given = r.edges(c.inj, true).len();
        assert!(given > 256);
        // one more may be armed and still to come
        assert!((given as u8).wrapping_sub(n) == 0 || n.wrapping_sub(given as u8) == 1, "{given} given, counted to {n}");
    }
}

#[test]
fn lost_edges_turn_every_output_off() {
    // long enough for several injectors to be open together
    let mut r = Rig::new(3000.0, Plan { inj_ticks: 14_000, ..plan() });
    r.run(4);
    assert!(r.on() >= 2, "{}", r.on());
    for _ in 0..crate::wires::EVENTS + 1 { r.capture.crank(Ticks(r.hal.now)); }
    r.planner.run(&mut r.hal);
    assert_eq!(r.on(), 0);
    assert!(r.hal.slots.iter().all(|s| s.is_none()));
}
