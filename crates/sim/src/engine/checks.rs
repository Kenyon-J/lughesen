//! Engine checks: unexpected misfires, sparks outside any compression window, overspeed, stall.
use super::data::EngineData;
use crate::{bus::{Bus, Change, SignalId}, observer::{Check, CheckResult, Ctx, Observer}, time::Time};

struct Tally { name: &'static str, count: u64, first: Option<(Time, String)> }

impl Tally {
    fn hit(&mut self, t: Time, m: String) {
        self.count += 1;
        if self.first.is_none() {
            self.first = Some((t, m));
        }
    }
    fn result(&self) -> CheckResult {
        CheckResult { name: self.name, passed: self.count == 0, violations: self.count,
            first_s: self.first.as_ref().map(|f| f.0.as_secs_f64()), detail: self.first.as_ref().map(|f| f.1.clone()) }
    }
}

pub struct EngineCheck { t: Tally, kind: Kind, sig: SignalId, run: SignalId, running: bool, limit: f64, stalled: bool }

enum Kind { Misfire, Phase, Overspeed, Stall, WeakSpark, Pulse(&'static str), Current }

impl Observer for EngineCheck {
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        if c.id == self.run {
            self.running = c.value > 0.5;
            return;
        }
        if c.id != self.sig {
            return;
        }
        match self.kind {
            Kind::Misfire if c.value > 0.5 => self.t.hit(c.t, format!("misfire code {}", c.value)),
            Kind::Phase if c.value > 0.5 => self.t.hit(c.t, "spark outside every compression window".into()),
            Kind::WeakSpark if (c.value - 6.0).abs() < 1e-9 => self.t.hit(c.t, "spark energy below the minimum".into()),
            Kind::Pulse(what) if c.value > 0.5 => self.t.hit(c.t, what.into()),
            Kind::Current if c.value > self.limit => self.t.hit(c.t, format!("{:.2} A above the driver rating {:.2} A", c.value, self.limit)),
            Kind::Overspeed if c.value > self.limit => self.t.hit(c.t, format!("{:.0} rpm above {:.0}", c.value, self.limit)),
            Kind::Stall => {
                if c.value < 50.0 && self.running && !self.stalled {
                    self.stalled = true;
                    self.t.hit(c.t, "engine stopped while expected to run".into());
                } else if c.value >= 50.0 {
                    self.stalled = false;
                }
            }
            _ => {}
        }
    }
}

impl Check for EngineCheck {
    fn result(&self) -> CheckResult { self.t.result() }
}

/// Throttle checks: limp return after the bridge is cut, tracking against the target, motor current, ITB bank balance.
pub struct ThrottleCheck { t: Tally, kind: TKind, s: [SignalId; 5], angle: f64, target: f64, fw_target: bool, limp: f64, imax: f64,
    pending: Option<Time>, err_from: Option<Time>, over: bool, hist: std::collections::VecDeque<f64> }

#[derive(Clone, Copy)]
enum TKind { Limp, Track, Current, Bank }

impl Observer for ThrottleCheck {
    /// The firmware's own target, once it states one, replaces the profile's.
    fn on_note(&mut self, _: Time, n: &lughesen_hal::Note, _: &Ctx) {
        if let lughesen_hal::Note::ThrottleTarget { deg } = n { (self.target, self.fw_target) = (*deg as f64, true); }
    }
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        let [angle, target, off, i, bank] = self.s;
        match self.kind {
            TKind::Limp => {
                if c.id == off && c.value > 0.5 {
                    self.pending = Some(c.t + Time::ms(300));
                } else if c.id == angle {
                    self.angle = c.value;
                }
                if let Some(dl) = self.pending {
                    if (self.angle - self.limp).abs() <= 1.0 {
                        self.pending = None;
                    } else if c.t > dl {
                        self.pending = None;
                        self.t.hit(c.t, format!("throttle at {:.1} deg, not back at limp {:.1} deg 300 ms after the bridge was cut", self.angle, self.limp));
                    }
                }
            }
            TKind::Track => {
                if c.id == angle { self.angle = c.value; }
                if c.id == target && !self.fw_target { self.target = c.value; }
                if c.id == angle || c.id == target {
                    if (self.angle - self.target).abs() > 2.0 {
                        let from = *self.err_from.get_or_insert(c.t);
                        if c.t - from > Time::ms(200) && !self.over {
                            self.over = true;
                            self.t.hit(c.t, format!("throttle {:.1} deg vs target {:.1} deg for over 200 ms", self.angle, self.target));
                        }
                    } else {
                        self.err_from = None;
                        self.over = false;
                    }
                }
            }
            TKind::Current => {
                if c.id == i {
                    if c.value.abs() > self.imax && !self.over {
                        self.over = true;
                        self.t.hit(c.t, format!("motor current {:.2} A above {:.2} A", c.value.abs(), self.imax));
                    } else if c.value.abs() <= self.imax {
                        self.over = false;
                    }
                }
            }
            TKind::Bank => {
                // steady-state balance: running mean over 10 engine cycles (opening transients are not a sync fault)
                if c.id == bank && c.value > 0.0 {
                    self.hist.push_back(c.value);
                    if self.hist.len() > 10 {
                        self.hist.pop_front();
                    }
                    let m = self.hist.iter().sum::<f64>() / self.hist.len() as f64;
                    if self.hist.len() == 10 && (m - 1.0).abs() > 0.05 && !self.over {
                        self.over = true;
                        self.t.hit(c.t, format!("bank 1 / bank 2 trapped air {m:.3} (10-cycle mean)"));
                    } else if (m - 1.0).abs() <= 0.05 {
                        self.over = false;
                    }
                }
            }
        }
    }
    fn finish(&mut self, end: Time, _: &Ctx) {
        if let (TKind::Limp, Some(dl)) = (self.kind, self.pending)
            && end > dl && (self.angle - self.limp).abs() > 1.0 {
                self.t.hit(end, "throttle not back at limp after the bridge was cut".into());
            }
    }
}

impl Check for ThrottleCheck {
    fn result(&self) -> CheckResult { self.t.result() }
}

pub fn throttle_checks(bus: &mut Bus) -> Vec<Box<dyn Check>> {
    let s = ["dbw.angle", "dbw.target", "dbw.off", "dbw.i", "engine.bank_air"].map(|n| bus.signal(n));
    let (l, m) = (bus.signal("dbw.limp"), bus.signal("dbw.imax"));
    let (limp, imax) = (bus.get(l), bus.get(m));
    [("throttle_limp_return", TKind::Limp), ("dbw_tracking", TKind::Track), ("bridge_current", TKind::Current), ("bank_imbalance", TKind::Bank)]
        .into_iter()
        .map(|(name, kind)| -> Box<dyn Check> {
            Box::new(ThrottleCheck { t: Tally { name, count: 0, first: None }, kind, s, angle: limp, target: 0.0, fw_target: false, limp, imax,
                pending: None, err_from: None, over: false, hist: Default::default() })
        })
        .collect()
}

pub fn engine_checks(d: &EngineData, board: &crate::boardfile::Board, bus: &mut Bus) -> Vec<Box<dyn Check>> {
    let run = bus.signal("profile.run");
    let mk = |name, kind, sig, limit| -> Box<dyn Check> {
        Box::new(EngineCheck { t: Tally { name, count: 0, first: None }, kind, sig, run, running: false, limit, stalled: false })
    };
    let (mis, ph, rpm) = (bus.signal("engine.misfire"), bus.signal("engine.spark_phase"), bus.signal("engine.rpm"));
    let mut v = vec![
        mk("misfire", Kind::Misfire, mis, 0.0),
        mk("spark_phase", Kind::Phase, ph, 0.0),
        mk("overspeed", Kind::Overspeed, rpm, d.geometry.max_rpm * 1.05),
        mk("stall", Kind::Stall, rpm, 0.0),
        mk("weak_spark", Kind::WeakSpark, mis, 0.0),
        mk("coil_overdwell", Kind::Pulse("coil held at its current limit too long"), bus.signal("engine.coil_overdwell"), 0.0),
        mk("injector_small_pulse", Kind::Pulse("injection inside the non-linear small-pulse region"), bus.signal("engine.inj_small"), 0.0),
    ];
    for k in 0..d.geometry.cylinders {
        let net = format!("INJ{}_CMD", k + 1);
        if let Some(lim) = board.outputs.iter().find(|o| o.net == net).and_then(|o| o.current_limit_a) {
            v.push(mk("driver_current", Kind::Current, bus.signal(&format!("engine.inj_current.{net}")), lim));
        }
    }
    v
}
