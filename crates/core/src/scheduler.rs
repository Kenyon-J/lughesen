//! Spark and injection scheduling: angles from the crank decoder to timed output edges.
//! Design and the measurements behind it: docs/firmware/2026-12-29-scheduler-design.md.
use crate::decoder::{Decoder, wrap};
use lughesen_hal::{Level, Note, OutputId, OutputScheduler, Slot, Telemetry, Ticks, Timebase};

pub const MAX_CYLINDERS: usize = 8;
const CHANNELS: usize = 2 * MAX_CYLINDERS;
/// Each cylinder gets one injection per engine cycle. Its cycle ends this many degrees after the planned end of
/// injection: until then an injection whose start has gone by is still made, at once.
const LATE_INJECTION_DEG: f32 = 120.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    pub ign: OutputId,
    pub inj: OutputId,
    /// Compression TDC, engine-cycle degrees.
    pub tdc_deg: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SchedulerConfig {
    /// Compare slots the hardware offers.
    pub slots: u8,
    /// Constant delay from an ignition command to the coil.
    pub ign_delay_ticks: u32,
    pub min_dwell_ticks: u32,
    pub max_dwell_ticks: u32,
    /// Largest share of the engine cycle one injection may take, 0..1.
    pub max_duty: f32,
}

/// What to do for one cylinder. May change at any time; an event already armed keeps its angle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Plan {
    pub advance_deg: f32,
    /// 0: no spark.
    pub dwell_ticks: u32,
    /// Where the injection ends; the start follows from the pulse length and the speed.
    pub inj_end_btdc_deg: f32,
    /// 0: no injection.
    pub inj_ticks: u32,
    /// Fuel mass the injection is meant to deliver, for logging.
    pub fuel_mg: Option<f32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Skipped {
    /// Sparks left out because too little dwell remained.
    pub sparks: u16,
    /// Injections left out because the injector was open until it was too late.
    pub injections: u16,
}

/// One output with at most one pulse planned or running.
#[derive(Clone, Copy, Debug)]
struct Channel {
    out: OutputId,
    on_at: Option<Ticks>,
    off_at: Option<Ticks>,
    is_on: bool,
    changed: Option<Ticks>,
    /// The edge held in a compare slot: slot, time, switching on. The slot is ours until the edge is withdrawn for
    /// certain or we have heard that it fired.
    loaded: Option<(Slot, Ticks, bool)>,
}

impl Channel {
    fn new(out: OutputId) -> Self { Channel { out, on_at: None, off_at: None, is_on: false, changed: None, loaded: None } }

    /// The next edge: time, switching on.
    fn next(&self) -> Option<(Ticks, bool)> { self.on_at.map(|t| (t, true)).or(self.off_at.map(|t| (t, false))) }

    fn busy(&self) -> bool { self.is_on || self.on_at.is_some() || self.off_at.is_some() }

    fn level(&self, on: bool) -> Level { if on { self.out.output().active } else { self.out.output().idle } }

    fn done(&mut self, on: bool, now: Ticks) {
        if on { self.on_at = None } else { self.off_at = None }
        self.is_on = on;
        self.changed = Some(now);
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    Waiting,
    /// Armed for this engine-cycle angle.
    Armed(f32),
    /// Done; waiting until the angle is well behind, so that a moved plan cannot repeat it.
    Spent,
}

pub struct Scheduler {
    cfg: SchedulerConfig,
    cyl: [Option<Cylinder>; MAX_CYLINDERS],
    plan: [Plan; MAX_CYLINDERS],
    spark: [Phase; MAX_CYLINDERS],
    inj: [Phase; MAX_CYLINDERS],
    /// Degrees into its injection cycle at the last tooth, by cylinder.
    inj_pos: [f32; MAX_CYLINDERS],
    /// Ignition of cylinder i at 2i, injection at 2i + 1.
    ch: [Option<Channel>; CHANNELS],
    skipped: Skipped,
    /// Injections armed since last asked, a bit per cylinder.
    injected: u8,
}

impl Scheduler {
    /// None with no or too many cylinders, no slots, a duty outside 0..1, or `min_dwell` above `max_dwell`.
    pub fn new(cfg: SchedulerConfig, cylinders: &[Cylinder]) -> Option<Self> {
        let ok = !cylinders.is_empty() && cylinders.len() <= MAX_CYLINDERS && cfg.slots > 0
            && cfg.max_duty > 0.0 && cfg.max_duty < 1.0 && cfg.min_dwell_ticks <= cfg.max_dwell_ticks
            && cylinders.iter().all(|c| c.tdc_deg.is_finite());
        if !ok {
            return None;
        }
        let (mut cyl, mut ch) = ([None; MAX_CYLINDERS], [None; CHANNELS]);
        for (i, c) in cylinders.iter().enumerate() {
            cyl[i] = Some(*c);
            ch[2 * i] = Some(Channel::new(c.ign));
            ch[2 * i + 1] = Some(Channel::new(c.inj));
        }
        Some(Scheduler { cfg, cyl, plan: [Plan::default(); MAX_CYLINDERS], spark: [Phase::Waiting; MAX_CYLINDERS],
            inj: [Phase::Waiting; MAX_CYLINDERS], inj_pos: [0.0; MAX_CYLINDERS], ch, skipped: Skipped::default(), injected: 0 })
    }

    /// Set the plan of firing position `i`. Angles that are not numbers switch the event off.
    pub fn set_plan(&mut self, i: usize, mut p: Plan) {
        if !p.advance_deg.is_finite() { p.dwell_ticks = 0; }
        if !p.inj_end_btdc_deg.is_finite() { p.inj_ticks = 0; }
        if let Some(q) = self.plan.get_mut(i) { *q = p; }
    }

    /// Whether `out` is commanded on, and when that last changed. None for outputs this scheduler does not drive.
    pub fn state(&self, out: OutputId) -> Option<(bool, Option<Ticks>)> {
        self.ch.iter().flatten().find(|c| c.out == out).map(|c| (c.is_on, c.changed))
    }

    /// The cylinders (a bit each) that were given an injection since the last call.
    pub fn take_injected(&mut self) -> u8 { core::mem::take(&mut self.injected) }

    pub fn skipped(&self) -> Skipped { self.skipped }

    /// Call after every crank edge the decoder accepted.
    pub fn on_tooth<H: Timebase + OutputScheduler + Telemetry>(&mut self, hal: &mut H, dec: &Decoder) {
        if let Some(w) = dec.window() {
            let now = hal.now();
            // arm what starts before the next tooth, with half a tooth in hand
            let horizon = dec.ticks_to(w.span_deg).saturating_add(dec.ticks_to(w.span_deg / 2.0) / 2);
            for i in 0..MAX_CYLINDERS {
                if let Some(c) = self.cyl[i] {
                    self.tooth_spark(hal, dec, i, &c, (w.at, w.angle_deg, horizon), now);
                    self.tooth_injection(hal, dec, i, &c, (w.at, w.angle_deg, horizon), now);
                }
            }
        }
        self.pump(hal);
    }

    fn tooth_spark<H: Telemetry>(&mut self, hal: &mut H, dec: &Decoder, i: usize, c: &Cylinder,
        (at, angle, horizon): (Ticks, f32, u32), now: Ticks) {
        let Some(ch) = &mut self.ch[2 * i] else { return };
        let plan = self.plan[i];
        let time = |d: f32| Ticks(at.0.wrapping_add(dec.ticks_to(d)).wrapping_sub(self.cfg.ign_delay_ticks));
        if let Phase::Armed(spark) = self.spark[i] {
            if !ch.busy() {
                self.spark[i] = Phase::Spent;
            } else {
                let d = wrap(spark - angle, 720.0);
                if d > 360.0 {
                    // this tooth is past the spark angle
                    if ch.is_on { ch.off_at = Some(now); } else { (ch.on_at, ch.off_at) = (None, None); }
                    self.spark[i] = Phase::Spent;
                    return;
                }
                let mut off = time(d);
                if ch.on_at.is_some() {
                    ch.on_at = Some(Ticks(off.0.wrapping_sub(plan.dwell_ticks.min(self.cfg.max_dwell_ticks))));
                }
                if let Some(start) = ch.on_at.or(ch.changed) {
                    let latest = start.add(self.cfg.max_dwell_ticks);
                    if off.is_ahead_of(latest) { off = latest; }
                }
                if ch.off_at.is_some() { ch.off_at = Some(off); }
                return;
            }
        }
        let spark = wrap(c.tdc_deg - plan.advance_deg, 720.0);
        let d = wrap(spark - angle, 720.0);
        if self.spark[i] == Phase::Spent {
            if !(180.0..540.0).contains(&d) { return; }
            self.spark[i] = Phase::Waiting;
        }
        if plan.dwell_ticks == 0 || d > 360.0 || ch.busy() {
            return;
        }
        let dwell = plan.dwell_ticks.min(self.cfg.max_dwell_ticks);
        let off = time(d);
        let on = Ticks(off.0.wrapping_sub(dwell));
        if on.is_ahead_of(at.add(horizon)) {
            return;
        }
        let on = if on.is_ahead_of(now) { on } else { now };
        if !off.is_ahead_of(on) || off.since(on) < self.cfg.min_dwell_ticks.min(dwell) {
            self.skipped.sparks = self.skipped.sparks.saturating_add(1);
            self.spark[i] = Phase::Spent;
            return;
        }
        (ch.on_at, ch.off_at) = (Some(on), Some(off));
        self.spark[i] = Phase::Armed(spark);
        hal.note(Note::SparkPlanned { out: c.ign, angle_deg: spark });
    }

    fn tooth_injection<H: Telemetry>(&mut self, hal: &mut H, dec: &Decoder, i: usize, c: &Cylinder,
        (at, angle, horizon): (Ticks, f32, u32), now: Ticks) {
        let Some(ch) = &mut self.ch[2 * i + 1] else { return };
        let plan = self.plan[i];
        let end = 720.0 - LATE_INJECTION_DEG;
        let pos = wrap(angle - (c.tdc_deg - plan.inj_end_btdc_deg) + end, 720.0);
        let new_cycle = pos < self.inj_pos[i];
        self.inj_pos[i] = pos;
        if let (Phase::Armed(start), Some(on), Some(off)) = (self.inj[i], ch.on_at, ch.off_at) {
            // not started yet: move the whole pulse
            let d = start - pos;
            let new = if d < 0.0 || new_cycle { now } else { at.add(dec.ticks_to(d)) };
            (ch.on_at, ch.off_at) = (Some(new), Some(new.add(off.since(on))));
            return;
        }
        if new_cycle {
            if self.inj[i] == Phase::Waiting && plan.inj_ticks > 0 && ch.busy() {
                self.skipped.injections = self.skipped.injections.saturating_add(1);
            }
            self.inj[i] = Phase::Waiting;
        }
        // an open injector delays the next pulse
        if self.inj[i] != Phase::Waiting || plan.inj_ticks == 0 || ch.busy() {
            return;
        }
        let turn = dec.ticks_to(360.0).max(1) as f32;
        let pulse = plan.inj_ticks.min((2.0 * turn * self.cfg.max_duty) as u32);
        let start = (end - 360.0 * pulse as f32 / turn).max(0.0);
        let on = if start <= pos { now } else { at.add(dec.ticks_to(start - pos)) };
        if on.is_ahead_of(at.add(horizon)) {
            return;
        }
        let on = if on.is_ahead_of(now) { on } else { now };
        (ch.on_at, ch.off_at) = (Some(on), Some(on.add(pulse)));
        self.inj[i] = Phase::Armed(start);
        self.injected |= 1 << i;
        if let Some(mass_mg) = plan.fuel_mg {
            hal.note(Note::FuelPlanned { out: c.inj, mass_mg });
        }
    }

    /// The position is no longer valid: start nothing more. A running pulse ends when it was going to.
    pub fn on_position_lost<H: Timebase + OutputScheduler>(&mut self, hal: &mut H) {
        for ch in self.ch.iter_mut().flatten() {
            if ch.on_at.take().is_some() {
                ch.off_at = None;
            }
        }
        self.spark = [Phase::Waiting; MAX_CYLINDERS];
        self.inj = [Phase::Waiting; MAX_CYLINDERS];
        self.pump(hal);
    }

    /// Withdraw everything and turn every output off, whatever its state was thought to be. The plans stay.
    pub fn start_again<H: Timebase + OutputScheduler>(&mut self, hal: &mut H) {
        for i in 0..self.cfg.slots { let _ = hal.cancel(Slot(i)); }
        for ch in self.ch.iter_mut().flatten() {
            hal.set_now(ch.out, ch.level(false));
            *ch = Channel { changed: Some(hal.now()), ..Channel::new(ch.out) };
        }
        self.spark = [Phase::Waiting; MAX_CYLINDERS];
        self.inj = [Phase::Waiting; MAX_CYLINDERS];
    }

    /// A compare fired. Returns false when the slot is not one of ours.
    pub fn on_compare<H: Timebase + OutputScheduler>(&mut self, hal: &mut H, slot: Slot) -> bool {
        let now = hal.now();
        let Some((ch, on)) = self.ch.iter_mut().flatten().find_map(|c| match c.loaded {
            Some((s, _, on)) if s == slot => Some((c, on)),
            _ => None,
        }) else { return false };
        ch.loaded = None;
        if on && ch.on_at.is_none() && ch.off_at.is_none() {
            // withdrawn in the instant it fired: straight off again
            ch.is_on = true;
            ch.off_at = Some(now);
        } else {
            ch.done(on, now);
        }
        self.pump(hal);
        true
    }

    fn free_slot(&self) -> Option<Slot> {
        let taken = |s| self.ch.iter().flatten().any(|c| c.loaded.is_some_and(|l| l.0 == s));
        (0..self.cfg.slots).map(Slot).find(|s| !taken(*s))
    }

    /// Bring the compare slots in line with the plan: write what is due, hold the earliest edges.
    fn pump<H: Timebase + OutputScheduler>(&mut self, hal: &mut H) {
        let now = hal.now();
        // closer than this an edge may pass before it is loaded, so it is written directly (or left to fire)
        let soon = now.add(hal.tick_hz() / 1_000_000 + 1);
        let due = |t: Ticks| !t.is_ahead_of(soon);
        for ch in self.ch.iter_mut().flatten() {
            if let Some((slot, t, on)) = ch.loaded {
                // an edge that beat us to it stays until we hear of it
                if ch.next() == Some((t, on)) || !hal.cancel(slot) {
                    continue;
                }
                ch.loaded = None;
            }
            while let Some((t, on)) = ch.next().filter(|n| due(n.0)) {
                let _ = t;
                hal.set_now(ch.out, ch.level(on));
                ch.done(on, now);
            }
        }
        loop {
            let ahead = |t: Ticks| if t.is_ahead_of(now) { t.since(now) } else { 0 };
            let loaded = self.ch.iter().flatten().filter(|c| c.loaded.is_some()).count();
            let first = self.ch.iter().enumerate().filter_map(|(k, c)| c.as_ref().map(|c| (k, c)))
                .filter(|(_, c)| c.loaded.is_none()).filter_map(|(k, c)| c.next().map(|n| (k, ahead(n.0))))
                .min_by_key(|x| x.1);
            let Some((k, a)) = first else { return };
            if loaded >= self.cfg.slots as usize {
                // full: the latest edge makes room for an earlier one
                let last = self.ch.iter().enumerate().filter_map(|(k, c)| c.as_ref().and_then(|c| c.loaded).map(|l| (k, l)))
                    .max_by_key(|(_, l)| ahead(l.1));
                let Some((v, (slot, t, _))) = last else { return };
                if ahead(t) <= a || due(t) || !hal.cancel(slot) {
                    return;
                }
                if let Some(c) = &mut self.ch[v] { c.loaded = None; }
            }
            let Some(slot) = self.free_slot() else { return };
            let Some(ch) = &mut self.ch[k] else { return };
            let Some((t, on)) = ch.next() else { return };
            match hal.schedule(slot, ch.out, ch.level(on), t) {
                Ok(()) => ch.loaded = Some((slot, t, on)),
                // cannot happen with `slots` set to what the hardware has; the next compare or tooth tries again
                Err(_) => return,
            }
        }
    }
}

#[cfg(test)]
mod race_tests;
#[cfg(test)]
pub(crate) mod tests;
