use super::*;
use crate::decoder::{CamConfig, DecoderConfig, Event};
use lughesen_hal::ScheduleError;

/// Six compare slots on a 1 MHz clock; records every output edge.
struct Hal { now: u32, slots: [Option<(OutputId, Level, Ticks)>; 6], log: Vec<(u32, OutputId, bool)>, most: usize }

impl Hal {
    fn write(&mut self, out: OutputId, l: Level) { self.log.push((self.now, out, l == out.output().active)); }
}
impl Timebase for Hal {
    fn now(&self) -> Ticks { Ticks(self.now) }
    fn tick_hz(&self) -> u32 { 1_000_000 }
}
impl OutputScheduler for Hal {
    fn schedule(&mut self, out: OutputId, level: Level, at: Ticks) -> Result<Slot, ScheduleError> {
        assert!(at.is_ahead_of(self.now()), "scheduled in the past");
        let i = self.slots.iter().position(|s| s.is_none()).expect("more edges than slots");
        self.slots[i] = Some((out, level, at));
        self.most = self.most.max(self.slots.iter().flatten().count());
        Ok(Slot(i as u8))
    }
    fn cancel(&mut self, s: Slot) { self.slots[s.0 as usize] = None; }
    fn set_now(&mut self, out: OutputId, level: Level) { self.write(out, level); }
}
impl Telemetry for Hal { fn note(&mut self, _: Note) {} }

const N: usize = 8;

fn cylinders() -> Vec<Cylinder> {
    (0..N).map(|i| Cylinder { ign: OutputId::find(&format!("IGN{}_CMD", i + 1)).unwrap(),
        inj: OutputId::find(&format!("INJ{}_CMD", i + 1)).unwrap(), tdc_deg: i as f32 * 90.0 }).collect()
}

fn scfg() -> SchedulerConfig {
    SchedulerConfig { slots: 6, ign_delay_ticks: 0, min_dwell_ticks: 500, max_dwell_ticks: 8000, max_duty: 0.85 }
}

fn plan() -> Plan { Plan { advance_deg: 13.0, dwell_ticks: 3000, inj_end_btdc_deg: 400.0, inj_ticks: 4000, fuel_mg: None } }

struct Rig { hal: Hal, dec: Decoder, sch: Scheduler, angle: f64, track: Vec<(u32, f64)>, t: f64, frozen: bool }

impl Rig {
    fn new(cfg: SchedulerConfig, p: Plan) -> Rig {
        let dec = Decoder::new(DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 270.0,
            cam: Some(CamConfig { angle_deg: 600.0, tol_deg: 30.0 }), gaps_to_sync: 2, sensor_delay_ticks: 0,
            stall_ticks: 250_000 }).unwrap();
        let mut sch = Scheduler::new(cfg, &cylinders()).unwrap();
        for i in 0..N { sch.set_plan(i, p); }
        Rig { hal: Hal { now: 0, slots: [None; 6], log: vec![], most: 0 }, dec, sch, angle: 0.0, track: vec![], t: 0.0, frozen: false }
    }

    /// Run compares up to `until` (us).
    fn compares(&mut self, until: u32) {
        while let Some(i) = (0..6).filter(|&i| self.hal.slots[i].is_some_and(|s| s.2.0 <= until)).min_by_key(|&i| self.hal.slots[i].unwrap().2.0) {
            let (out, l, at) = self.hal.slots[i].take().unwrap();
            self.hal.now = self.hal.now.max(at.0);
            self.hal.write(out, l);
            assert!(self.sch.on_compare(&mut self.hal, Slot(i as u8)));
        }
        self.hal.now = until;
    }

    /// Turn the crank by `deg` at `speed` (degrees per us, by angle). `frozen`: no edges reach the decoder.
    fn turn(&mut self, deg: f64, speed: impl Fn(f64) -> f64) {
        let step = 0.05;
        let end = self.angle + deg;
        while self.angle < end {
            self.t += step / speed(self.angle);
            let (a, b) = (self.angle, self.angle + step);
            self.angle = b;
            self.compares(self.t as u32);
            self.track.push((self.t as u32, b));
            let hit = |at: f64, per: f64| ((a - at) / per).floor() != ((b - at) / per).floor();
            if self.frozen { continue; }
            if hit(600.0, 720.0) { self.dec.on_cam_edge(Ticks(self.t as u32)); }
            if (0..35).any(|k| hit(270.0 + k as f64 * 10.0, 360.0)) {
                if let Event::Lost(_) = self.dec.on_crank_edge(Ticks(self.t as u32)) { self.sch.on_position_lost(&mut self.hal); }
                self.sch.on_tooth(&mut self.hal, &self.dec);
            }
        }
    }

    fn angle_at(&self, t: u32) -> f64 { self.track[self.track.partition_point(|x| x.0 < t).min(self.track.len() - 1)].1 }

    /// Finished pulses of an output: (start, end).
    fn pulses(&self, out: OutputId) -> Vec<(u32, u32)> {
        let e: Vec<_> = self.hal.log.iter().filter(|x| x.1 == out).collect();
        for w in e.windows(2) { assert_ne!(w[0].2, w[1].2, "{} written twice", out.output().name); }
        e.chunks(2).filter(|c| c.len() == 2).map(|c| { assert!(c[0].2); (c[0].0, c[1].0) }).collect()
    }

    /// Largest spark error (degrees) over all cylinders; also checks dwell and pulse lengths, and one event per cycle.
    fn judge(&self, p: Plan, dwell_tol: u32) -> f64 {
        let mut worst: f64 = 0.0;
        for c in cylinders() {
            let s = self.pulses(c.ign);
            for (k, &(on, off)) in s.iter().enumerate() {
                let e = (self.angle_at(off) - (c.tdc_deg - p.advance_deg) as f64).rem_euclid(720.0);
                worst = worst.max(e.min(720.0 - e));
                // the first one after sync may start late
                assert!((off - on).abs_diff(p.dwell_ticks) <= dwell_tol || (k == 0 && off - on >= 500 && off - on < p.dwell_ticks), "dwell {} us", off - on);
            }
            for w in s.windows(2) {
                let d = self.angle_at(w[1].1) - self.angle_at(w[0].1);
                assert!((d - 720.0).abs() < 20.0, "sparks {d:.0} degrees apart");
            }
            for (on, off) in self.pulses(c.inj) { assert!((off - on).abs_diff(p.inj_ticks) <= 2, "pulse {} us", off - on); }
        }
        worst
    }
}

const RPM: f64 = 6.0e-6; // degrees per us for 1 rpm

#[test]
fn steady_speeds_fire_every_cylinder_on_angle() {
    for rpm in [250.0, 1000.0, 3000.0, 6000.0] {
        // 4 ms of injection would pass the duty limit above 6000 rpm
        let mut r = Rig::new(scfg(), plan());
        r.turn(720.0 * 8.0, |_| rpm * RPM);
        let e = r.judge(plan(), 60);
        assert!(e < 0.15, "{rpm} rpm: {e:.2} deg");
        for c in cylinders() { assert!(r.pulses(c.ign).len() >= 5 && r.pulses(c.inj).len() >= 5, "{rpm}"); }
        assert_eq!(r.sch.skipped().injections, 0);
    }
}

#[test]
fn cranking_ripple_is_followed() {
    let mut r = Rig::new(scfg(), plan());
    r.turn(720.0 * 6.0, |a| 220.0 * RPM * (1.0 + 0.35 * (a * 4.0).to_radians().sin()));
    let e = r.judge(plan(), 150);
    assert!(e < 0.35, "{e:.2} deg");
}

#[test]
fn hard_acceleration_and_braking() {
    // 1000 to 6000 rpm and back within three cycles each way
    let v = |a: f64| RPM * (1000.0 + 5000.0 * (1.0 - ((a - 2160.0) / 2160.0).abs().min(1.0)));
    let mut r = Rig::new(scfg(), plan());
    r.turn(720.0 * 7.0, v);
    let e = r.judge(plan(), 400);
    assert!(e < 0.5, "{e:.2} deg");
}

#[test]
fn six_slots_serve_sixteen_outputs() {
    // 6000 rpm, 14 ms injections: about six injectors open at any time, plus the coils
    let p = Plan { inj_ticks: 14_000, dwell_ticks: 4000, ..plan() };
    let mut r = Rig::new(scfg(), p);
    r.turn(720.0 * 8.0, |_| 6000.0 * RPM);
    assert_eq!(r.hal.most, 6);
    assert!(r.judge(p, 60) < 0.15);
}

#[test]
fn injection_is_capped_below_the_whole_cycle() {
    let p = Plan { inj_ticks: 40_000, ..plan() };
    let mut r = Rig::new(scfg(), p);
    r.turn(720.0 * 8.0, |_| 6000.0 * RPM); // 20 ms a cycle
    for (on, off) in r.pulses(cylinders()[0].inj) { assert!((off - on).abs_diff(17_000) < 50, "{}", off - on); }
    assert_eq!(r.sch.skipped().injections, 0);
}

#[test]
fn nothing_stays_on_when_the_crank_signal_dies_at_any_tooth() {
    for k in 0..72 {
        let mut r = Rig::new(scfg(), plan());
        r.turn(720.0 * 3.0 + k as f64 * 10.0 + 5.0, |_| 3000.0 * RPM);
        r.frozen = true;
        let t = r.hal.now;
        r.turn(720.0 * 12.0, |_| 3000.0 * RPM); // 480 ms
        if let Event::Lost(_) = r.dec.on_tick(r.hal.now()) { r.sch.on_position_lost(&mut r.hal); } else { panic!("no stall") }
        for c in cylinders() {
            for o in [c.ign, c.inj] {
                assert_eq!(r.sch.state(o).unwrap().0, false);
                assert!(r.hal.log.iter().filter(|x| x.1 == o).count() % 2 == 0, "{} left on", o.output().name);
            }
        }
        assert!(r.hal.log.iter().all(|x| x.0 < t + 12_000), "an edge long after the last tooth");
        assert!(r.hal.slots.iter().all(|s| s.is_none()));
    }
}

#[test]
fn a_moving_plan_gives_one_spark_per_cycle() {
    // the advance jumps between 5 and 35 degrees at every tooth
    let mut r = Rig::new(scfg(), plan());
    r.turn(720.0 * 3.0, |_| 3000.0 * RPM);
    for k in 0..360 {
        for i in 0..N { r.sch.set_plan(i, Plan { advance_deg: if k % 2 == 0 { 5.0 } else { 35.0 }, ..plan() }); }
        r.turn(10.0, |_| 3000.0 * RPM);
    }
    for c in cylinders() {
        let s = r.pulses(c.ign);
        for w in s.windows(2) {
            let d = r.angle_at(w[1].1) - r.angle_at(w[0].1);
            assert!((d - 720.0).abs() < 31.0, "sparks {d:.0} degrees apart");
        }
        // a spark pulled forward may have to start charging late
        for (on, off) in s { assert!((500..3060).contains(&(off - on))); }
    }
}

#[test]
fn delay_compensation_and_dwell_limits() {
    let mut r = Rig::new(SchedulerConfig { ign_delay_ticks: 100, ..scfg() }, plan());
    r.turn(720.0 * 5.0, |_| 3000.0 * RPM); // 100 us = 1.8 degrees early at the pin
    let e = r.judge(plan(), 60);
    assert!((e - 1.8).abs() < 0.15, "{e:.2}");
    let p = Plan { dwell_ticks: 20_000, ..plan() };
    let mut r = Rig::new(scfg(), p);
    r.turn(720.0 * 5.0, |_| 1000.0 * RPM);
    for (on, off) in r.pulses(cylinders()[0].ign) { assert!((off - on).abs_diff(8000) <= 60, "{}", off - on); }
}

#[test]
fn a_zero_plan_does_nothing_and_bad_settings_are_refused() {
    let mut r = Rig::new(scfg(), Plan::default());
    r.turn(720.0 * 4.0, |_| 3000.0 * RPM);
    assert!(r.dec.phased() && r.hal.log.is_empty());
    r.sch.set_plan(0, Plan { advance_deg: f32::NAN, inj_end_btdc_deg: f32::INFINITY, ..plan() });
    r.turn(720.0 * 2.0, |_| 3000.0 * RPM);
    assert!(r.hal.log.is_empty());
    assert!(Scheduler::new(scfg(), &[]).is_none());
    assert!(Scheduler::new(SchedulerConfig { slots: 0, ..scfg() }, &cylinders()).is_none());
    assert!(Scheduler::new(SchedulerConfig { max_duty: 1.0, ..scfg() }, &cylinders()).is_none());
    assert!(Scheduler::new(SchedulerConfig { min_dwell_ticks: 9000, ..scfg() }, &cylinders()).is_none());
}

/// Injection timed by its end: the start moves by hundreds of degrees when the pulse length changes with the throttle.
#[test]
fn a_moving_injection_start_neither_skips_nor_repeats_a_cylinder() {
    let long = Plan { inj_ticks: 13_900, ..plan() };
    let short = Plan { inj_ticks: 2_000, ..plan() };
    let mut skipped = 0;
    let mut doubled = 0;
    for teeth in [40, 71, 97] {
        let mut r = Rig::new(scfg(), short);
        r.turn(720.0 * 3.0, |_| 3000.0 * RPM);
        for k in 0..12 {
            for i in 0..N { r.sch.set_plan(i, if k % 2 == 0 { long } else { short }); }
            r.turn(10.0 * teeth as f64, |_| 3000.0 * RPM);
        }
        for c in cylinders() {
            // one injection per combustion cycle, judged where the pulse ends
            let ends: Vec<f64> = r.pulses(c.inj).iter().map(|p| r.angle_at(p.1)).collect();
            for w in ends.windows(2) {
                if w[1] - w[0] > 1100.0 { skipped += 1; }
                if w[1] - w[0] < 360.0 { doubled += 1; }
            }
            let turned = (r.angle_at(r.hal.now) - ends[0]) / 720.0;
            assert!((ends.len() as f64 - turned).abs() <= 1.6, "{} injections in {turned:.1} cycles", ends.len());
        }
        assert_eq!(r.sch.skipped().injections, 0);
    }
    assert_eq!((skipped, doubled), (0, 0), "(skipped, doubled)");
}

#[test]
fn injections_end_where_planned() {
    for (rpm, ticks) in [(800.0, 3000), (3000.0, 12_000), (6000.0, 9000)] {
        let p = Plan { inj_ticks: ticks, ..plan() };
        let mut r = Rig::new(scfg(), p);
        r.turn(720.0 * 8.0, |_| rpm * RPM);
        for c in cylinders() {
            // the first may have been late
            for &(_, off) in &r.pulses(c.inj)[1..] {
                let e = (r.angle_at(off) - (c.tdc_deg - 400.0) as f64 + 360.0).rem_euclid(720.0) - 360.0;
                // the 1 us clock here rounds a tooth at 6000 rpm by 0.4 %, 1.3 degrees a revolution
                assert!(e.abs() < 3.0, "{rpm} rpm: ends {e:.1} degrees off");
            }
        }
    }
}
