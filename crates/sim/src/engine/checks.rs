//! Engine checks: unexpected misfires, sparks outside any compression window, overspeed, stall.
use super::{Misfire, data::EngineData};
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

enum Kind { Phase, Overspeed, Stall, WeakSpark, Pulse(&'static str), Current }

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

/// Cylinders that did not burn their fuel, but for the last vapour off the port walls while the firmware keeps the fuel off.
struct MisfireCheck { t: Tally, by_position: Vec<SignalId>, cut: Cut }

impl Observer for MisfireCheck {
    fn on_note(&mut self, _: Time, n: &lughesen_hal::Note, _: &Ctx) {
        if let lughesen_hal::Note::FuelOff { cylinders } = n { self.cut.fuel(*cylinders); }
    }
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        let Some(k) = self.by_position.iter().position(|s| *s == c.id) else { return };
        if c.value > 0.5 && !self.cut.excuses(k, c.value) { self.t.hit(c.t, format!("misfire code {}", c.value)); }
    }
}

impl Check for MisfireCheck {
    fn result(&self) -> CheckResult { self.t.result() }
}

/// A fuel cut, and what of a misfire it explains: a charge too lean to burn. When its fuel returns, a cylinder may have
/// one such charge that was drawn in before its first injection. A bit for each place in the firing order.
#[derive(Default)]
struct Cut { off: u8, one_more: u8 }

impl Cut {
    fn fuel(&mut self, off: u8) { (self.off, self.one_more) = (off, self.one_more | self.off); }
    fn excuses(&mut self, position: usize, code: f64) -> bool {
        let bit = 1 << position;
        if code != Misfire::Lean.code() || (self.off | self.one_more) & bit == 0 { return false; }
        if self.off & bit == 0 { self.one_more &= !bit; }
        true
    }
}

/// Injections into cylinders that the firmware says it keeps without fuel. That claim excuses misfires, so it has to be true.
struct FuelCutCheck { t: Tally, injectors: Vec<SignalId>, off: SaidOff }

impl Observer for FuelCutCheck {
    fn on_note(&mut self, t: Time, n: &lughesen_hal::Note, _: &Ctx) {
        if let lughesen_hal::Note::FuelOff { cylinders } = n { self.off.fuel(*cylinders, t); }
    }
    fn on_change(&mut self, c: &Change, _: &Ctx) {
        let Some(k) = self.injectors.iter().position(|s| *s == c.id) else { return };
        if c.value > 0.5 && self.off.belied(k, c.t) { self.t.hit(c.t, format!("fuel for firing position {k}, which was to have none")); }
    }
}

impl Check for FuelCutCheck {
    fn result(&self) -> CheckResult { self.t.result() }
}

/// Since when each firing position is said to have no fuel.
#[derive(Default)]
struct SaidOff([Option<Time>; 8]);

impl SaidOff {
    fn fuel(&mut self, off: u8, t: Time) {
        for (k, since) in self.0.iter_mut().enumerate() { *since = if off >> k & 1 == 0 { None } else { since.or(Some(t)) }; }
    }
    /// An injection now belies it, unless it can have been on its way: one engine cycle takes 0.12 s at 1000 rpm.
    fn belied(&self, position: usize, t: Time) -> bool { self.0[position].is_some_and(|since| t - since > Time::ms(200)) }
}

/// Throttle checks: limp return after the bridge is cut, tracking against the target, motor current, ITB bank balance.
pub struct ThrottleCheck { t: Tally, kind: TKind, s: [SignalId; 5], angle: f64, target: f64, fw_target: bool, limp: f64, imax: f64, wide_open: f64,
    pending: Option<Time>, err_from: Option<Time>, over: bool, hist: std::collections::VecDeque<f64> }

#[derive(Clone, Copy)]
enum TKind { Limp, Track, Current, Bank }

impl Observer for ThrottleCheck {
    /// The firmware's own target, once it states one, replaces the profile's.
    fn on_note(&mut self, t: Time, n: &lughesen_hal::Note, _: &Ctx) {
        if let lughesen_hal::Note::ThrottleTarget { deg } = n {
            (self.target, self.fw_target) = (*deg as f64, true);
            // every millisecond, so a plate that hangs is seen too
            if let TKind::Track = self.kind { self.track(t); }
        }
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
                if c.id == angle || c.id == target { self.track(c.t); }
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

impl ThrottleCheck {
    fn track(&mut self, t: Time) {
        // the plate can turn a little past wide open, where its sensor reads 100 % and no more air gets in
        if (self.angle.min(self.wide_open) - self.target.min(self.wide_open)).abs() <= 2.0 {
            (self.err_from, self.over) = (None, false);
        } else if t - *self.err_from.get_or_insert(t) > Time::ms(200) && !self.over {
            self.over = true;
            self.t.hit(t, format!("throttle {:.1} deg vs target {:.1} deg for over 200 ms", self.angle, self.target));
        }
    }
}

impl Check for ThrottleCheck {
    fn result(&self) -> CheckResult { self.t.result() }
}

/// `wide_open`: the plate angle beyond which no more air gets in.
pub fn throttle_checks(bus: &mut Bus, wide_open: f64) -> Vec<Box<dyn Check>> {
    let s = ["dbw.angle", "dbw.target", "dbw.off", "dbw.i", "engine.bank_air"].map(|n| bus.signal(n));
    let (l, m) = (bus.signal("dbw.limp"), bus.signal("dbw.imax"));
    let (limp, imax) = (bus.get(l), bus.get(m));
    [("throttle_limp_return", TKind::Limp), ("dbw_tracking", TKind::Track), ("bridge_current", TKind::Current), ("bank_imbalance", TKind::Bank)]
        .into_iter()
        .map(|(name, kind)| -> Box<dyn Check> {
            Box::new(ThrottleCheck { t: Tally { name, count: 0, first: None }, kind, s, angle: limp, target: 0.0, fw_target: false, limp, imax, wide_open,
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
    let mut v: Vec<Box<dyn Check>> = vec![
        Box::new(MisfireCheck { t: Tally { name: "misfire", count: 0, first: None }, cut: Cut::default(),
            by_position: d.geometry.firing_order.iter().map(|n| bus.signal(&format!("engine.misfire.cyl{n}"))).collect() }),
        Box::new(FuelCutCheck { t: Tally { name: "fuel_cut", count: 0, first: None }, off: SaidOff::default(),
            injectors: (1..=d.geometry.cylinders).map(|k| bus.signal(&format!("drv.INJ{k}_CMD"))).collect() }),
        mk("spark_phase", Kind::Phase, ph, 0.0),
        mk("overspeed", Kind::Overspeed, rpm, d.geometry.max_rpm * 1.05),
        mk("stall", Kind::Stall, rpm, 0.0),
        mk("weak_spark", Kind::WeakSpark, mis, 0.0),
        mk("coil_overdwell", Kind::Pulse("coil held at its current limit too long"), bus.signal("engine.coil_overdwell"), 0.0),
        mk("injector_small_pulse", Kind::Pulse("injection too short to repeat"), bus.signal("engine.inj_small"), 0.0),
    ];
    for k in 0..d.geometry.cylinders {
        let net = format!("INJ{}_CMD", k + 1);
        if let Some(lim) = board.outputs.iter().find(|o| o.net == net).and_then(|o| o.current_limit_a) {
            v.push(mk("driver_current", Kind::Current, bus.signal(&format!("engine.inj_current.{net}")), lim));
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fuel_cut_explains_lean_charges_of_its_own_cylinders_and_one_more_each_but_nothing_else() {
        let (lean, rich) = (Misfire::Lean.code(), Misfire::Rich.code());
        let mut c = Cut::default();
        assert!(!c.excuses(0, lean));
        c.fuel(0b0101);
        assert!((0..100).all(|_| c.excuses(0, lean) && c.excuses(2, lean)));
        assert!(!c.excuses(1, lean), "it had its fuel");
        assert!(!c.excuses(0, rich));
        c.fuel(0b0001);
        assert!(!c.excuses(2, rich));
        assert_eq!((0..100).filter(|_| c.excuses(2, lean)).count(), 1);
        assert!(c.excuses(0, lean), "still off");
        c.fuel(0);
        assert_eq!((0..100).filter(|_| c.excuses(0, lean)).count(), 1);
    }

    #[test]
    fn a_cylinder_said_to_have_no_fuel_must_get_none() {
        let mut c = SaidOff::default();
        assert!(!c.belied(0, Time::ms(5)));
        c.fuel(0b01, Time::ms(10));
        assert!(!c.belied(0, Time::ms(100)), "already on its way");
        assert!(!c.belied(1, Time::ms(900)));
        c.fuel(0b11, Time::ms(900));
        assert!(c.belied(0, Time::ms(901)), "off since 10 ms");
        assert!(!c.belied(1, Time::ms(901)));
        c.fuel(0, Time::ms(950));
        assert!(!c.belied(0, Time::ms(2000)));
    }

    /// Nothing moves, so only the firmware's own words show the time passing.
    #[test]
    fn a_throttle_plate_that_hangs_is_seen() {
        use crate::boardfile::{BoardFile, CornerMode, GENERIC};
        use rand_chacha::{ChaCha8Rng, rand_core::SeedableRng};
        struct Clock;
        impl crate::model::EngineClock for Clock {
            fn angle_deg(&self, _: Time) -> f64 { 0.0 }
            fn rpm(&self) -> f64 { 0.0 }
        }
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let fails = |deg: f32| {
            let mut bus = Bus::new();
            let mut checks = throttle_checks(&mut bus, 83.0);
            let ctx = Ctx { clock: &Clock, bus: &bus, board: &board };
            for ms in 0..300 { for c in &mut checks { c.on_note(Time::ms(ms), &lughesen_hal::Note::ThrottleTarget { deg }, &ctx); } }
            checks.iter().map(|c| c.result()).find(|r| r.name == "dbw_tracking").unwrap().violations
        };
        assert_eq!((fails(0.0), fails(20.0)), (0, 1), "the plate stays at 0");
    }
}
