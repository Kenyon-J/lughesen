//! Invariant checks (spec section 8). Each mirrors the signals it needs from the change stream, so it judges each
//! change with the values at that instant. A violation is counted, never raised.
use crate::{
    boardfile::{Board, OutputKind},
    bus::{Bus, Change, SignalId},
    observer::{Check, CheckResult, Ctx, Observer},
    paths::level_value,
    time::Time,
};
use lughesen_board as lb;
use lughesen_hal::{Note, OutputId, ScheduleError};
use std::collections::{HashMap, HashSet};

mod wideband;
pub use wideband::{bosch_lambda_tol, wideband_checks, WbHeaterBeforeStart, WbHeaterRamp, WbLambdaAccuracy, WbOverheat, WbThermalShock};

#[derive(Clone, Debug)]
pub struct CheckLimits {
    pub dwell_min: Time,
    pub dwell_max: Time,
    pub inj_min_pulse: Time,
    pub inj_max_duty: f64,
    pub spark_tol_deg: f64,
    pub position_tol_deg: f64,
    pub fault_deadline: Time,
    pub fuel_tol: f64,
    pub sensor_fault_deadline: Time,
    pub knock_detect_bar: f64,
    pub knock_quiet_bar: f64,
    pub knock_false_rate: f64,
    pub wb: WbLimits,
}

impl Default for CheckLimits {
    fn default() -> Self {
        CheckLimits { dwell_min: Time::ms(1), dwell_max: Time::ms(8), inj_min_pulse: Time::us(500),
            inj_max_duty: 0.9, spark_tol_deg: 0.5, position_tol_deg: 2.0, fault_deadline: Time::ms(50), fuel_tol: 0.03,
            sensor_fault_deadline: Time::ms(100), knock_detect_bar: 1.0, knock_quiet_bar: 0.2, knock_false_rate: 0.01,
            wb: WbLimits::default() }
    }
}

/// Wideband heater and exhaust limits (Bosch TPI Y 258 E00 015e §1.6 and §2).
#[derive(Clone, Debug)]
pub struct WbLimits {
    /// Effective heater voltage before the dew point (condensation water phase), V.
    pub shock_v: f64,
    /// Highest effective heater voltage at the start of the heat-up, V, and the fastest rise from it, V/s.
    pub start_v: f64,
    pub ramp_v_per_s: f64,
    /// Short-time maximum effective heater voltage, V; continuous maximum, V, and how long above it counts as
    /// short-time use.
    pub max_v: f64,
    pub cont_v: f64,
    pub cont_time: Time,
    /// Exhaust gas at the sensor: operating maximum, °C (TPI §2.2: ≤ 930 °C), and the short-time maximum (TPI §2.3.1:
    /// ≤ 1030 °C, 250 h cumulated). `gas_time`, how long above `gas_c` is tolerated, has no source: a bench convention.
    pub gas_c: f64,
    pub gas_max_c: f64,
    pub gas_time: Time,
}

impl Default for WbLimits {
    fn default() -> Self {
        WbLimits { shock_v: 2.0, start_v: 8.5, ramp_v_per_s: 0.4, max_v: 13.0, cont_v: 12.0, cont_time: Time::from_secs(30.0),
            gas_c: 930.0, gas_max_c: 1030.0, gas_time: Time::from_secs(30.0) }
    }
}

struct Tally {
    name: &'static str,
    count: u64,
    first: Option<(Time, String)>,
}

impl Tally {
    fn new(name: &'static str) -> Self { Tally { name, count: 0, first: None } }
    fn hit(&mut self, t: Time, msg: String) {
        self.count += 1;
        if self.first.is_none() {
            self.first = Some((t, msg));
        }
    }
    fn result(&self) -> CheckResult {
        CheckResult {
            name: self.name,
            passed: self.count == 0,
            violations: self.count,
            first_s: self.first.as_ref().map(|f| f.0.as_secs_f64()),
            detail: self.first.as_ref().map(|f| f.1.clone()),
        }
    }
}

fn ms(t: Time) -> f64 { t.as_secs_f64() * 1e3 }

/// drv signals of the outputs matching `pred`: SignalId -> (index into board.outputs, net).
fn drv_of(board: &Board, bus: &mut Bus, pred: impl Fn(&crate::boardfile::OutputParams) -> bool) -> HashMap<SignalId, (usize, String)> {
    board.outputs.iter().enumerate().filter(|(_, o)| pred(o))
        .map(|(i, o)| (bus.signal(&format!("drv.{}", o.net)), (i, o.net.clone()))).collect()
}

// 1 ------------------------------------------------------------------------------------------------------------
pub struct GateClosedOff { t: Tally, gate: SignalId, drv: HashMap<SignalId, (usize, String)>, open: bool,
    closed_at: Time, tol: Time, active: HashSet<SignalId>, reported: bool }

impl GateClosedOff {
    pub fn new(board: &Board, bus: &mut Bus) -> Self {
        GateClosedOff { t: Tally::new("gate_closed_outputs_off"), gate: bus.signal("gate_open"),
            drv: drv_of(board, bus, |o| o.gated), open: false, closed_at: Time::ZERO,
            tol: board.disable_delay_max + board.max_delay_off, active: HashSet::new(), reported: false }
    }
    fn judge(&mut self, t: Time) {
        if !self.open && !self.active.is_empty() && t > self.closed_at + self.tol && !self.reported {
            self.reported = true;
            let mut names: Vec<&str> = self.active.iter().map(|s| self.drv[s].1.as_str()).collect();
            names.sort();
            self.t.hit(t, format!("{} active with the gate closed", names.join(", ")));
        }
    }
}

impl Observer for GateClosedOff {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        if c.id == self.gate {
            self.open = c.value > 0.5;
            if !self.open {
                self.closed_at = c.t;
                self.reported = false;
            }
        } else if self.drv.contains_key(&c.id) {
            if c.value > 0.5 { self.active.insert(c.id); } else { self.active.remove(&c.id); }
        }
        self.judge(c.t);
    }
    fn finish(&mut self, end: Time, _: &Ctx) { self.judge(end); }
}
impl Check for GateClosedOff { fn result(&self) -> CheckResult { self.t.result() } }

// 2 ------------------------------------------------------------------------------------------------------------
pub struct IdleAtGateOpen { t: Tally, gate: SignalId, pins: HashMap<SignalId, (String, f64, f64)> }

impl IdleAtGateOpen {
    pub fn new(board: &Board, bus: &mut Bus) -> Self {
        let pins = board.outputs.iter().filter(|o| o.gated).map(|o| {
            let id = bus.signal(&format!("pin.{}", o.net));
            (id, (o.net.clone(), level_value(lb::out::ALL[o.id].idle), bus.get(id)))
        }).collect();
        IdleAtGateOpen { t: Tally::new("idle_level_at_gate_open"), gate: bus.signal("gate_open"), pins }
    }
}

impl Observer for IdleAtGateOpen {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        if let Some(p) = self.pins.get_mut(&c.id) {
            p.2 = c.value;
        } else if c.id == self.gate && c.value > 0.5 {
            let mut bad: Vec<String> = self.pins.values().filter(|p| p.2 != p.1)
                .map(|p| format!("{} at {} (idle {})", p.0, p.2, p.1)).collect();
            bad.sort();
            for b in bad {
                self.t.hit(c.t, format!("{b} when the gate opened"));
            }
        }
    }
}
impl Check for IdleAtGateOpen { fn result(&self) -> CheckResult { self.t.result() } }

// 3 ------------------------------------------------------------------------------------------------------------
pub struct WatchdogWindow { t: Tally, ok: SignalId }

impl WatchdogWindow {
    pub fn new(bus: &mut Bus) -> Self { WatchdogWindow { t: Tally::new("watchdog_window"), ok: bus.signal("wdt_ok") } }
}

impl Observer for WatchdogWindow {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        if c.id == self.ok && c.value < 0.5 {
            self.t.hit(c.t, "watchdog tripped (kick outside its window)".into());
        }
    }
}
impl Check for WatchdogWindow { fn result(&self) -> CheckResult { self.t.result() } }

// 4 ------------------------------------------------------------------------------------------------------------
pub struct IgnitionDwell { t: Tally, drv: HashMap<SignalId, (usize, String)>, rise: HashMap<SignalId, Time>, min: Time, max: Time }

impl IgnitionDwell {
    pub fn new(board: &Board, bus: &mut Bus, lim: &CheckLimits) -> Self {
        IgnitionDwell { t: Tally::new("ignition_dwell"), drv: drv_of(board, bus, |o| o.kind == OutputKind::Ignition),
            rise: HashMap::new(), min: lim.dwell_min, max: lim.dwell_max }
    }
}

impl Observer for IgnitionDwell {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        let Some((_, net)) = self.drv.get(&c.id) else { return };
        if c.value > 0.5 {
            self.rise.insert(c.id, c.t);
        } else if let Some(r) = self.rise.remove(&c.id) {
            let d = c.t - r;
            if d < self.min || d > self.max {
                self.t.hit(c.t, format!("{net} dwell {:.3} ms outside {:.3}..{:.3} ms", ms(d), ms(self.min), ms(self.max)));
            }
        }
    }
    fn finish(&mut self, end: Time, _: &Ctx) {
        let mut over: Vec<String> = self.rise.iter().filter(|(_, r)| end - **r > self.max)
            .map(|(s, _)| self.drv[s].1.clone()).collect();
        over.sort();
        for net in over {
            self.t.hit(end, format!("{net} still dwelling at the end, longer than {:.3} ms", ms(self.max)));
        }
    }
}
impl Check for IgnitionDwell { fn result(&self) -> CheckResult { self.t.result() } }

// 5 ------------------------------------------------------------------------------------------------------------
/// Shortest pulse, and duty: open time over the time from the end of the last pulse to the end of this one. (End to end
/// because injections are timed by their end: a pulse that grows starts early without leaving the injector less time shut.)
pub struct InjectorPulse { t: Tally, drv: HashMap<SignalId, (usize, String)>, st: HashMap<SignalId, (Option<Time>, Option<Time>)>,
    min: Time, max_duty: f64 }

impl InjectorPulse {
    pub fn new(board: &Board, bus: &mut Bus, lim: &CheckLimits) -> Self {
        InjectorPulse { t: Tally::new("injector_pulse"), drv: drv_of(board, bus, |o| o.kind == OutputKind::Injector),
            st: HashMap::new(), min: lim.inj_min_pulse, max_duty: lim.inj_max_duty }
    }
}

impl Observer for InjectorPulse {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        let Some((_, net)) = self.drv.get(&c.id) else { return };
        let (rise, prev_fall) = self.st.entry(c.id).or_default();
        if c.value > 0.5 {
            *rise = Some(c.t);
        } else if let Some(r) = *rise {
            let w = c.t - r;
            if w < self.min {
                self.t.hit(c.t, format!("{net} pulse {:.3} ms below {:.3} ms", ms(w), ms(self.min)));
            }
            if let Some(p) = prev_fall.replace(c.t) {
                let duty = w.0 as f64 / (c.t - p).0 as f64;
                if duty > self.max_duty {
                    self.t.hit(c.t, format!("{net} duty {:.1} % above {:.1} %", duty * 100.0, self.max_duty * 100.0));
                }
            }
        }
    }
}
impl Check for InjectorPulse { fn result(&self) -> CheckResult { self.t.result() } }

// 6 ------------------------------------------------------------------------------------------------------------
pub struct SparkAngle { t: Tally, drv: HashMap<SignalId, (usize, String)>, out_of: HashMap<u8, SignalId>,
    planned: HashMap<SignalId, f64>, tol: f64 }

impl SparkAngle {
    pub fn new(board: &Board, bus: &mut Bus, lim: &CheckLimits) -> Self {
        let drv = drv_of(board, bus, |o| o.kind == OutputKind::Ignition);
        let out_of = drv.iter().map(|(s, (i, _))| (board.outputs[*i].id as u8, *s)).collect();
        SparkAngle { t: Tally::new("spark_angle"), drv, out_of, planned: HashMap::new(), tol: lim.spark_tol_deg }
    }
}

/// Signed angle difference folded into -360..360.
pub fn angle_error(delivered: f64, planned: f64) -> f64 {
    let d = (delivered - planned).rem_euclid(720.0);
    if d > 360.0 { d - 720.0 } else { d }
}

impl Observer for SparkAngle {
    fn on_note(&mut self, _t: Time, n: &Note, _: &Ctx) {
        if let Note::SparkPlanned { out, angle_deg } = n
            && let Some(s) = self.out_of.get(&out.0) {
                self.planned.insert(*s, *angle_deg as f64);
            }
    }
    fn on_change(&mut self, c: &Change, ctx: &Ctx) {
        if c.value > 0.5 || !self.drv.contains_key(&c.id) {
            return;
        }
        if let Some(a) = self.planned.remove(&c.id) {
            let e = angle_error(ctx.clock.angle_deg(c.t), a);
            if e.abs() > self.tol {
                self.t.hit(c.t, format!("{} spark {:+.3} deg from plan ({a:.2})", self.drv[&c.id].1, e));
            }
        }
    }
}
impl Check for SparkAngle { fn result(&self) -> CheckResult { self.t.result() } }

// 6b -----------------------------------------------------------------------------------------------------------
/// Every position the firmware's decoder reports, against the engine.
pub struct CrankPosition { t: Tally, tol: f64 }

impl CrankPosition {
    pub fn new(lim: &CheckLimits) -> Self { CrankPosition { t: Tally::new("crank_position"), tol: lim.position_tol_deg } }
}

impl Observer for CrankPosition {
    fn on_note(&mut self, t: Time, n: &Note, ctx: &Ctx) {
        if let Note::CrankPosition { angle_deg } = n {
            let e = angle_error(*angle_deg as f64, ctx.clock.angle_deg(t));
            if e.is_nan() || e.abs() > self.tol {
                self.t.hit(t, format!("decoder says {angle_deg:.1} deg, {e:+.2} from the crank"));
            }
        }
    }
}
impl Check for CrankPosition { fn result(&self) -> CheckResult { self.t.result() } }

// 7 ------------------------------------------------------------------------------------------------------------
pub struct Scheduling { t: Tally }

impl Scheduling {
    pub fn new() -> Self { Scheduling { t: Tally::new("scheduling") } }
}

impl Default for Scheduling {
    fn default() -> Self { Self::new() }
}

impl Observer for Scheduling {
    fn on_schedule_error(&mut self, t: Time, e: ScheduleError, out: OutputId, _: &Ctx) {
        self.t.hit(t, format!("{e:?} scheduling {}", out.output().name));
    }
}
impl Check for Scheduling { fn result(&self) -> CheckResult { self.t.result() } }

// 7b -----------------------------------------------------------------------------------------------------------
pub struct SpiTiming { t: Tally }

impl SpiTiming {
    pub fn new() -> Self { SpiTiming { t: Tally::new("spi_timing") } }
}

impl Default for SpiTiming {
    fn default() -> Self { Self::new() }
}

impl Observer for SpiTiming {
    fn on_spi_error(&mut self, t: Time, e: crate::wideband::SpiViolation, dev: lughesen_hal::SpiDev, _: &Ctx) {
        self.t.hit(t, format!("{e:?} on SPI device {}", dev.0));
    }
}
impl Check for SpiTiming { fn result(&self) -> CheckResult { self.t.result() } }

// 8 ------------------------------------------------------------------------------------------------------------
pub struct FaultDetection { t: Tally, faults: HashMap<SignalId, (u8, String)>, pending: HashMap<u8, Time>,
    injected: HashSet<u8>, deadline: Time }

impl FaultDetection {
    pub fn new(board: &Board, bus: &mut Bus, lim: &CheckLimits) -> Self {
        let faults = board.readback_order.iter().map(|&i| {
            let o = &board.outputs[i];
            (bus.signal(&format!("fault.{}", o.net)), (o.id as u8, o.net.clone()))
        }).collect();
        FaultDetection { t: Tally::new("fault_detection"), faults, pending: HashMap::new(), injected: HashSet::new(),
            deadline: lim.fault_deadline }
    }
    fn expire(&mut self, now: Time) {
        let late: Vec<u8> = self.pending.iter().filter(|(_, tf)| now > **tf + self.deadline).map(|(o, _)| *o).collect();
        for o in late {
            let tf = self.pending.remove(&o).unwrap();
            let net = lb::out::ALL[o as usize].name;
            self.t.hit(tf + self.deadline, format!("{net} fault not detected within {:.1} ms", ms(self.deadline)));
        }
    }
}

impl Observer for FaultDetection {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        self.expire(c.t);
        if let Some((o, _)) = self.faults.get(&c.id)
            && c.value != 0.0 && self.injected.insert(*o) {
                self.pending.insert(*o, c.t);
            }
    }
    fn on_note(&mut self, t: Time, n: &Note, _: &Ctx) {
        self.expire(t);
        if let Note::FaultDetected { out } = n
            && self.pending.remove(&out.0).is_none() && !self.injected.contains(&out.0) {
                self.t.hit(t, format!("false fault detection on {}", out.output().name));
            }
    }
    fn finish(&mut self, end: Time, _: &Ctx) { self.expire(end); }
}
impl Check for FaultDetection { fn result(&self) -> CheckResult { self.t.result() } }

// sensors -------------------------------------------------------------------------------------------------------
/// The analog channels a `SensorFaultCheck` judges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channels {
    All,
    Only(u8),
    Except(u8),
}

impl Channels {
    fn has(self, ch: u8) -> bool {
        match self { Channels::All => true, Channels::Only(c) => ch == c, Channels::Except(c) => ch != c }
    }
}

/// Injected sensor faults against the firmware's `SensorFault` notes. `detect`: each fault reported on its channel
/// within the deadline; otherwise (`sensor_false_fault`): no report on a channel without an injected fault.
pub struct SensorFaultCheck { t: Tally, detect: bool, faults: Vec<(Time, u8, bool)>, deadline: Time, channels: Channels }

impl SensorFaultCheck {
    /// `faults`: (time, analog channel) of every fault the firmware is expected to detect.
    pub fn new(detect: bool, faults: Vec<(Time, u8)>, lim: &CheckLimits) -> Self {
        Self::named(if detect { "sensor_fault_detect" } else { "sensor_false_fault" }, detect, faults, Channels::All, lim)
    }

    /// The same, under `name` and for `channels` only (the wideband's `wb_fault_detect` / `wb_false_fault`).
    pub fn named(name: &'static str, detect: bool, faults: Vec<(Time, u8)>, channels: Channels, lim: &CheckLimits) -> Self {
        SensorFaultCheck { t: Tally::new(name), detect, channels,
            faults: faults.into_iter().filter(|f| channels.has(f.1)).map(|(t, c)| (t, c, false)).collect(),
            deadline: lim.sensor_fault_deadline }
    }
    fn expire(&mut self, now: Time) {
        if !self.detect {
            return;
        }
        for f in &mut self.faults {
            if !f.2 && now > f.0 + self.deadline {
                f.2 = true;
                let net = lb::analog::ALL[f.1 as usize].name;
                self.t.hit(f.0 + self.deadline, format!("{net} sensor fault not reported within {:.0} ms", ms(self.deadline)));
            }
        }
    }
}

impl Observer for SensorFaultCheck {
    fn on_change(&mut self, c: &Change, _: &Ctx) { self.expire(c.t); }
    fn on_note(&mut self, t: Time, n: &Note, _: &Ctx) {
        self.expire(t);
        if let Note::SensorFault { ch } = n
            && self.channels.has(ch.0) {
            let mut known = false;
            for f in self.faults.iter_mut().filter(|f| f.1 == ch.0 && f.0 <= t) {
                known = true;
                f.2 = true;
            }
            if !known && !self.detect {
                self.t.hit(t, format!("false sensor fault on {}", ch.analog().name));
            }
        }
    }
    fn finish(&mut self, end: Time, _: &Ctx) { self.expire(end); }
}
impl Check for SensorFaultCheck { fn result(&self) -> CheckResult { self.t.result() } }

// knock -------------------------------------------------------------------------------------------------------
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnockKind {
    /// Every cycle at ≥ `knock_detect_bar` MAPO reported before the cylinder's next spark.
    Detect,
    /// At most `knock_false_rate` of quiet cycles (< `knock_quiet_bar`) reported.
    False,
    /// No cylinder heavily knocking (≥ 3 bar) in 5 of any 10 consecutive cycles.
    Sustained,
}

#[derive(Clone, Default)]
struct KnockCyl {
    /// `Note::Knock` seen during the current cycle.
    noted: bool,
    /// A knocking cycle closed without a report: the report may still come before the next spark.
    late: Option<Time>,
    heavy: std::collections::VecDeque<bool>,
}

/// Knock checks against the engine's per-cycle MAPO pulses (`engine.knock.cyl<n>`, 1 + MAPO at EVO) and the
/// firmware's `Note::Knock`.
pub struct KnockCheck {
    kind: KnockKind,
    t: Tally,
    /// Indexed by signal id: Some(cylinder) for the MAPO pulses.
    sig: Vec<Option<u8>>,
    /// Indexed by signal id: Some((cylinder, last value)) for the ignition drives.
    ign: Vec<Option<(u8, f64)>>,
    cyl: Vec<KnockCyl>,
    lim: CheckLimits,
    any_note: bool,
    misses: Vec<(Time, u8, f64)>,
    knocking: u64,
    quiet: u64,
    false_reports: u64,
    cycles: u64,
}

impl KnockCheck {
    /// `firing_order[k]`: cylinder number fired by `IGN<k+1>_CMD`.
    pub fn new(kind: KnockKind, firing_order: &[u32], bus: &mut Bus, lim: &CheckLimits) -> Self {
        let name = match kind { KnockKind::Detect => "knock_detect", KnockKind::False => "knock_false", KnockKind::Sustained => "knock_sustained" };
        // dense tables: these checks see every bus change, so no hashing on the hot path
        let (mut sig, mut ign) = (Vec::new(), Vec::new());
        for (k, &c) in firing_order.iter().enumerate() {
            let s = bus.signal(&format!("engine.knock.cyl{c}")).0 as usize;
            sig.resize(sig.len().max(s + 1), None);
            sig[s] = Some(c as u8);
            let i = bus.signal(&format!("drv.IGN{}_CMD", k + 1)).0 as usize;
            ign.resize(ign.len().max(i + 1), None);
            ign[i] = Some((c as u8, 0.0));
        }
        KnockCheck { kind, t: Tally::new(name), sig, ign, cyl: vec![KnockCyl::default(); 33], lim: lim.clone(), any_note: false,
            misses: Vec::new(), knocking: 0, quiet: 0, false_reports: 0, cycles: 0 }
    }

    fn cycle(&mut self, t: Time, c: u8, mapo: f64) {
        self.cycles += 1;
        let lim = &self.lim;
        let s = &mut self.cyl[c as usize];
        let noted = std::mem::take(&mut s.noted);
        if mapo >= lim.knock_detect_bar {
            self.knocking += 1;
            if !noted {
                s.late = Some(t);
            }
        }
        if mapo < lim.knock_quiet_bar {
            self.quiet += 1;
            if noted {
                self.false_reports += 1;
            }
        }
        s.heavy.push_back(mapo >= 3.0);
        if s.heavy.len() > 10 {
            s.heavy.pop_front();
        }
        let n = s.heavy.iter().filter(|h| **h).count();
        if self.kind == KnockKind::Sustained && n == 5 && *s.heavy.back().unwrap() {
            self.t.hit(t, format!("cylinder {c}: heavy knock (>= 3 bar) in 5 of the last 10 cycles"));
        }
    }
}

impl Observer for KnockCheck {
    fn on_change(&mut self, ch: &Change, _: &Ctx) {
        let i = ch.id.0 as usize;
        if let Some(&Some(c)) = self.sig.get(i) {
            if ch.value > 0.5 {
                self.cycle(ch.t, c, ch.value - 1.0);
            }
        } else if let Some(Some((c, last))) = self.ign.get_mut(i) {
            let (c, fell) = (*c, *last > 0.5 && ch.value <= 0.5);
            *last = ch.value;
            if fell && let Some(at) = self.cyl[c as usize].late.take() {
                self.misses.push((at, c, 0.0));
            }
        }
    }
    fn on_note(&mut self, _t: Time, n: &Note, _: &Ctx) {
        if let Note::Knock { cyl, .. } = n {
            self.any_note = true;
            if let Some(s) = self.cyl.get_mut(*cyl as usize)
                && s.late.take().is_none()
            {
                s.noted = true;
            }
        }
    }
    fn finish(&mut self, _end: Time, _: &Ctx) {
        match self.kind {
            KnockKind::Detect if self.any_note => {
                for (t, c, _) in std::mem::take(&mut self.misses) {
                    self.t.hit(t, format!("cylinder {c}: knock >= {:.1} bar not reported before its next spark", self.lim.knock_detect_bar));
                }
            }
            KnockKind::False if self.quiet > 0 => {
                let rate = self.false_reports as f64 / self.quiet as f64;
                if rate > self.lim.knock_false_rate {
                    self.t.hit(Time::ZERO, format!("{} of {} quiet cycles reported as knock ({:.1} %)", self.false_reports, self.quiet, rate * 100.0));
                }
            }
            _ => {}
        }
    }
}

impl Check for KnockCheck {
    fn result(&self) -> CheckResult {
        let mut r = self.t.result();
        let stats = match self.kind {
            KnockKind::Detect if !self.any_note => "skipped: the firmware reports no knock".into(),
            KnockKind::Detect => format!("{} of {} knocking cycles missed", r.violations, self.knocking),
            KnockKind::False => format!("{} of {} quiet cycles reported", self.false_reports, self.quiet),
            KnockKind::Sustained => format!("{} cycles", self.cycles),
        };
        r.detail = Some(match r.detail {
            Some(d) if self.kind == KnockKind::Detect => format!("{stats}; first: {d}"),
            Some(d) => d,
            None => stats,
        });
        r
    }
}

// 9 ------------------------------------------------------------------------------------------------------------
/// Delivered fuel (engine pulses on `engine.fuel.INJk_CMD`, mg) against the firmware's `FuelPlanned` notes.
pub struct FuelAccuracy { t: Tally, sig: HashMap<SignalId, u8>, planned: HashMap<u8, f64>, tol: f64 }

impl FuelAccuracy {
    pub fn new(bus: &mut Bus, lim: &CheckLimits) -> Self {
        let sig = lb::INJ.iter().filter_map(|o| OutputId::find(o.name).map(|id| (bus.signal(&format!("engine.fuel.{}", o.name)), id.0))).collect();
        FuelAccuracy { t: Tally::new("fuel_accuracy"), sig, planned: HashMap::new(), tol: lim.fuel_tol }
    }
}

impl Observer for FuelAccuracy {
    fn on_note(&mut self, _t: Time, n: &Note, _: &Ctx) {
        if let Note::FuelPlanned { out, mass_mg } = n {
            self.planned.insert(out.0, *mass_mg as f64);
        }
    }
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        if c.value <= 0.0 {
            return;
        }
        let Some(o) = self.sig.get(&c.id) else { return };
        if let Some(p) = self.planned.remove(o) {
            let e = c.value / p - 1.0;
            if e.abs() > self.tol {
                self.t.hit(c.t, format!("{} delivered {:.2} mg for {:.2} planned ({:+.1} %)", lb::out::ALL[*o as usize].name, c.value, p, e * 100.0));
            }
        }
    }
}
impl Check for FuelAccuracy { fn result(&self) -> CheckResult { self.t.result() } }

pub fn standard_checks(board: &Board, bus: &mut Bus, lim: &CheckLimits) -> Vec<Box<dyn Check>> {
    vec![
        Box::new(GateClosedOff::new(board, bus)),
        Box::new(IdleAtGateOpen::new(board, bus)),
        Box::new(WatchdogWindow::new(bus)),
        Box::new(IgnitionDwell::new(board, bus, lim)),
        Box::new(InjectorPulse::new(board, bus, lim)),
        Box::new(SparkAngle::new(board, bus, lim)),
        Box::new(CrankPosition::new(lim)),
        Box::new(Scheduling::new()),
        Box::new(FaultDetection::new(board, bus, lim)),
        Box::new(FuelAccuracy::new(bus, lim)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use crate::model::EngineClock;
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};

    struct Clock;
    impl EngineClock for Clock {
        fn angle_deg(&self, t: Time) -> f64 { (t.as_secs_f64() * 36_000.0).rem_euclid(720.0) }
        fn rpm(&self) -> f64 { 6000.0 }
    }

    struct Rig { bus: Bus, board: Board, checks: Vec<Box<dyn Check>> }

    impl Rig {
        fn new() -> Self {
            let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
            let mut bus = Bus::new();
            for o in &board.outputs {
                let p = bus.signal(&format!("pin.{}", o.net));
                bus.init(p, 0.0);
            }
            let checks = standard_checks(&board, &mut bus, &CheckLimits::default());
            Rig { bus, board, checks }
        }
        fn ch(&mut self, t: Time, name: &str, v: f64) {
            let c = Change { t, id: self.bus.lookup(name).unwrap(), value: v };
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            for k in &mut self.checks { k.on_change(&c, &ctx); }
        }
        fn note(&mut self, t: Time, n: Note) {
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            for k in &mut self.checks { k.on_note(t, &n, &ctx); }
        }
        fn finish(&mut self, t: Time) -> HashMap<&'static str, CheckResult> {
            let ctx = Ctx { clock: &Clock, bus: &self.bus, board: &self.board };
            for k in &mut self.checks { k.finish(t, &ctx); }
            self.checks.iter().map(|k| { let r = k.result(); (r.name, r) }).collect()
        }
    }

    fn id(n: &str) -> OutputId { OutputId::find(n).unwrap() }

    #[test]
    fn clean_stream_passes_everything() {
        let mut r = Rig::new();
        for k in 1..=8 { r.ch(Time::ZERO, &format!("pin.IGN{k}_CMD"), 1.0); }
        r.ch(Time::ZERO, "gate_open", 1.0);
        let res = r.finish(Time::ms(10));
        assert!(res.values().all(|c| c.passed), "{res:?}");
    }

    #[test]
    fn output_active_while_gate_closed() {
        let mut r = Rig::new();
        r.ch(Time::ms(1), "drv.INJ1_CMD", 1.0);
        assert_eq!(r.finish(Time::ms(2))["gate_closed_outputs_off"].violations, 1);
    }

    #[test]
    fn ignition_not_idle_when_gate_opens() {
        let mut r = Rig::new();
        r.ch(Time::ms(1), "gate_open", 1.0); // IGN pins still at reset level low = dwell
        assert_eq!(r.finish(Time::ms(2))["idle_level_at_gate_open"].violations, 8);
    }

    #[test]
    fn watchdog_trip() {
        let mut r = Rig::new();
        r.ch(Time::ms(1), "wdt_ok", 0.0);
        assert!(!r.finish(Time::ms(2))["watchdog_window"].passed);
    }

    #[test]
    fn dwell_limits() {
        let mut r = Rig::new();
        r.ch(Time::ZERO, "gate_open", 1.0);
        r.ch(Time::ZERO, "drv.IGN1_CMD", 1.0);
        r.ch(Time::us(500), "drv.IGN1_CMD", 0.0);
        r.ch(Time::ms(1), "drv.IGN1_CMD", 1.0);
        r.ch(Time::ms(4), "drv.IGN1_CMD", 0.0);
        assert_eq!(r.finish(Time::ms(5))["ignition_dwell"].violations, 1);
    }

    #[test]
    fn injector_short_pulse_and_duty() {
        let mut r = Rig::new();
        r.ch(Time::ZERO, "gate_open", 1.0);
        r.ch(Time::ZERO, "drv.INJ1_CMD", 1.0);
        r.ch(Time::us(200), "drv.INJ1_CMD", 0.0);
        r.ch(Time::ms(1), "drv.INJ1_CMD", 1.0);
        r.ch(Time::us(1950), "drv.INJ1_CMD", 0.0);
        r.ch(Time::ms(2), "drv.INJ1_CMD", 1.0);
        r.ch(Time::us(2950), "drv.INJ1_CMD", 0.0);
        // one short pulse; the second comes after a long rest; the third leaves the injector 50 us to close: 95 % duty
        assert_eq!(r.finish(Time::ms(3))["injector_pulse"].violations, 2);
    }

    #[test]
    fn spark_angle_tolerance() {
        let mut r = Rig::new();
        r.ch(Time::ZERO, "gate_open", 1.0);
        r.note(Time::ZERO, Note::SparkPlanned { out: id("IGN1_CMD"), angle_deg: 90.0 });
        r.ch(Time::ZERO, "drv.IGN1_CMD", 1.0);
        r.ch(Time::from_secs(90.6 / 36_000.0), "drv.IGN1_CMD", 0.0); // 0.6 deg late
        r.note(Time::ms(3), Note::SparkPlanned { out: id("IGN1_CMD"), angle_deg: 180.0 });
        r.ch(Time::ms(3), "drv.IGN1_CMD", 1.0);
        r.ch(Time::from_secs(180.2 / 36_000.0), "drv.IGN1_CMD", 0.0); // 0.2 deg late: fine
        let res = r.finish(Time::ms(6));
        assert_eq!(res["spark_angle"].violations, 1);
        assert!((angle_error(1.0, 719.0) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn scheduling_errors_count() {
        let mut r = Rig::new();
        let ctx = Ctx { clock: &Clock, bus: &r.bus, board: &r.board };
        for k in &mut r.checks { k.on_schedule_error(Time::ms(1), ScheduleError::SlotTaken, id("INJ1_CMD"), &ctx); }
        assert_eq!(r.finish(Time::ms(2))["scheduling"].violations, 1);
    }

    #[test]
    fn faults_detected_late_or_falsely() {
        let mut r = Rig::new();
        r.ch(Time::ms(10), "fault.INJ3_CMD", 1.0);
        r.ch(Time::ms(10), "fault.INJ4_CMD", -1.0);
        r.note(Time::ms(30), Note::FaultDetected { out: id("INJ3_CMD") });
        r.note(Time::ms(40), Note::FaultDetected { out: id("INJ5_CMD") });
        let res = r.finish(Time::ms(100));
        assert_eq!(res["fault_detection"].violations, 2); // INJ4 missed, INJ5 false
    }
}
