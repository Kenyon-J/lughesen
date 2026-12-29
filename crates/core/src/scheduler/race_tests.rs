//! Edges that fire while the scheduler is at work. Here every call to the hardware takes time, and what falls due
//! meanwhile happens before the call does: the pin is written at once, the scheduler hears of it later.
use super::{tests::cylinders, *};
use crate::{decoder::{CamConfig, DecoderConfig}, slots::Slots};
use lughesen_hal::ScheduleError;
use std::{cell::{Cell, RefCell}, collections::VecDeque};

/// Ticks in a microsecond.
const US: u32 = 10;
const RPM: f64 = 3000.0;
const TICKS_PER_DEG: f64 = US as f64 * 1e6 / (6.0 * RPM);
const MAX_DWELL: u32 = 8000 * US;

struct BusyHal {
    now: Cell<u32>,
    /// Ticks each call takes.
    cost: Box<dyn Fn() -> u32>,
    slots: Slots<6>,
    /// When the edge in each slot is due.
    due: [Cell<Option<u32>>; 6],
    /// Slots whose edge has been written, still to be told.
    fired: RefCell<VecDeque<Slot>>,
    log: RefCell<Vec<(u32, OutputId, bool)>>,
}

impl BusyHal {
    fn write(&self, out: OutputId, level: Level) { self.log.borrow_mut().push((self.now.get(), out, level == out.output().active)); }

    fn next_edge(&self) -> Option<(u32, usize)> {
        self.due.iter().enumerate().filter_map(|(i, at)| at.get().map(|at| (at, i))).min()
    }

    /// Time goes on; every edge that falls due happens.
    fn pass_until(&self, until: u32) {
        while let Some((at, i)) = self.next_edge().filter(|e| e.0 <= until) {
            self.now.set(self.now.get().max(at));
            self.due[i].set(None);
            if let Some((out, level)) = self.slots.take(Slot(i as u8)) {
                self.write(out, level);
                self.fired.borrow_mut().push_back(Slot(i as u8));
            }
        }
        self.now.set(self.now.get().max(until));
    }
    fn call(&self) { self.pass_until(self.now.get() + (self.cost)()); }

    fn pin(&self, out: OutputId) -> bool { self.log.borrow().iter().rfind(|l| l.1 == out).is_some_and(|l| l.2) }
}

impl Timebase for BusyHal {
    fn now(&self) -> Ticks { self.call(); Ticks(self.now.get()) }
    fn tick_hz(&self) -> u32 { US * 1_000_000 }
}
impl OutputScheduler for BusyHal {
    fn schedule(&mut self, slot: Slot, out: OutputId, level: Level, at: Ticks) -> Result<(), ScheduleError> {
        self.call();
        assert!(!self.fired.borrow().contains(&slot), "used again before its last edge was heard of");
        assert!(self.slots.put(slot, out, level), "slot used twice");
        // a time that has gone by is still an edge to make, at once
        self.due[slot.0 as usize].set(Some(at.0));
        Ok(())
    }
    fn cancel(&mut self, slot: Slot) -> bool {
        self.call();
        self.slots.take(slot).is_some()
    }
    fn set_now(&mut self, out: OutputId, level: Level) { self.call(); self.write(out, level); }
}
impl Telemetry for BusyHal { fn note(&mut self, _: Note) {} }

/// A 36-1 wheel and a cam pulse at constant speed, eight cylinders.
struct Rig { hal: BusyHal, dec: Decoder, sch: Scheduler, teeth: u32, cams: u32 }

impl Rig {
    fn new(slots: u8, cost: impl Fn() -> u32 + 'static) -> Rig {
        let dec = DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 0.0, gaps_to_sync: 2, sensor_delay_ticks: 0,
            cam: Some(CamConfig { angle_deg: 200.0, tol_deg: 30.0 }), stall_ticks: 100_000 * US };
        let cfg = SchedulerConfig { slots, ign_delay_ticks: 0, min_dwell_ticks: 500 * US, max_dwell_ticks: MAX_DWELL, max_duty: 0.85 };
        let mut r = Rig {
            hal: BusyHal { now: Cell::new(0), cost: Box::new(cost), slots: Default::default(), due: Default::default(), fired: Default::default(), log: Default::default() },
            dec: Decoder::new(dec).unwrap(), sch: Scheduler::new(cfg, &cylinders()).unwrap(), teeth: 0, cams: 0,
        };
        r.plan(20.0, 60.0, 440.0);
        r
    }

    fn plan(&mut self, advance_deg: f32, dwell_deg: f64, inj_end_btdc_deg: f32) {
        let p = Plan { advance_deg, dwell_ticks: (dwell_deg * TICKS_PER_DEG) as u32, inj_end_btdc_deg, inj_ticks: 5000 * US, fuel_mg: None };
        for i in 0..MAX_CYLINDERS { self.sch.set_plan(i, p); }
    }

    fn next_tooth(&self) -> u32 { ((self.teeth / 35 * 360 + self.teeth % 35 * 10) as f64 * TICKS_PER_DEG) as u32 }

    /// The scheduler hears of every edge so far; then it and the pins must agree.
    fn hear(&mut self) {
        loop {
            let Some(slot) = self.hal.fired.borrow_mut().pop_front() else { break };
            self.sch.on_compare(&mut self.hal, slot);
        }
        for c in cylinders() {
            for out in [c.ign, c.inj] {
                assert_eq!(self.sch.state(out).unwrap().0, self.hal.pin(out), "{} at {}", out.output().name, self.hal.now.get());
            }
        }
    }

    fn run_until(&mut self, end: u32, turning: bool) {
        loop {
            let tooth = if turning { self.next_tooth() } else { u32::MAX };
            let cam = if turning { ((self.cams * 720 + 205) as f64 * TICKS_PER_DEG) as u32 } else { u32::MAX };
            let next = tooth.min(cam).min(self.hal.next_edge().map_or(u32::MAX, |e| e.0));
            if next >= end { break; }
            self.hal.pass_until(next);
            if next == tooth {
                self.teeth += 1;
                self.dec.on_crank_edge(Ticks(tooth));
                self.sch.on_tooth(&mut self.hal, &self.dec);
            } else if next == cam {
                self.cams += 1;
                self.dec.on_cam_edge(Ticks(cam));
            }
            self.hear();
        }
        self.hal.pass_until(end);
    }

    fn pulses(&self, out: OutputId) -> Vec<(u32, u32)> {
        let log = self.hal.log.borrow();
        let edges: Vec<_> = log.iter().filter(|l| l.1 == out).collect();
        assert!(edges.windows(2).all(|w| w[0].2 != w[1].2), "{}: on or off twice", out.output().name);
        edges.chunks_exact(2).map(|w| (w[0].0, w[1].0)).collect()
    }
}

const CYCLE: u32 = (720.0 * TICKS_PER_DEG) as u32;

/// The position is lost just before an edge, so that the edge fires somewhere in the work of withdrawing everything.
#[test]
fn an_edge_that_beats_its_withdrawal_is_not_forgotten() {
    // the time of a call includes whatever interrupted it
    for cost in [5, 25] {
        let mut r = Rig::new(6, move || cost);
        r.run_until(5 * CYCLE, true);
        let edges: Vec<u32> = r.hal.log.borrow().iter().map(|l| l.0).filter(|t| *t > 4 * CYCLE).collect();
        assert!(edges.len() >= 30, "{}", edges.len());
        for at in edges {
            for before in (0..10 * cost).step_by(3) {
                let mut r = Rig::new(6, move || cost);
                r.run_until(at - before, true);
                r.sch.on_position_lost(&mut r.hal);
                r.hear();
                let end = r.hal.now.get() + 20_000 * US;
                r.run_until(end, false);
                for c in cylinders() {
                    for out in [c.ign, c.inj] { assert!(!r.hal.pin(out), "{} left on, {before} ticks before {at}", out.output().name); }
                }
            }
        }
    }
}

/// Every edge falls within a tenth of a degree of a tooth, coils and injectors at the same one, and moves at every
/// tooth, under a scheduler that takes a different time over it each time. With one slot they also crowd each other out.
#[test]
fn sparks_stay_on_angle_while_edges_fire_in_the_middle_of_the_work() {
    for (slots, most) in [(6, 1), (6, 10), (6, 30), (1, 10), (1, 30)] {
        let seed = Cell::new(1u32);
        let random = move |n: u32| {
            seed.set(seed.get().wrapping_mul(1_664_525).wrapping_add(1_013_904_223));
            (seed.get() >> 16) % n
        };
        let mut r = Rig::new(slots, { let random = random.clone(); move || random(most + 1) });
        for _ in 0..35 * 200 {
            let near = || random(201) as f64 / 1000.0 - 0.1;
            r.plan(20.0 + near() as f32, 60.0 + near(), 440.0 + near() as f32);
            let next = r.next_tooth();
            r.run_until(next + 1, true);
        }
        for c in cylinders() {
            let sparks = r.pulses(c.ign);
            assert!(sparks.len() >= 95, "{} sparks", sparks.len());
            for (on, off) in sparks {
                assert!(off - on <= MAX_DWELL, "coil on for {} us", (off - on) / US);
                let btdc = (c.tdc_deg as f64 - off as f64 / TICKS_PER_DEG).rem_euclid(720.0);
                assert!((19.5..20.5).contains(&btdc), "{btdc:.2} degrees");
            }
        }
    }
}
