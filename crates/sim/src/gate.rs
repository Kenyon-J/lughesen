//! External window watchdog and output-enable gate. `wdt_ok` drops (and stays down) when a kick (an edge on the kick
//! pin, of the kind the board's watchdog counts) comes earlier than `win_min` after the previous one or no kick arrives within `win_max`.
//! `gate_open` follows (output_enable active AND wdt_ok) through the enable/disable delays.
use crate::{boardfile::{Board, KickEdge}, bus::{Bus, SignalId}, delay::DelayLine, model::Model, paths::level_value, time::Time};
use lughesen_board::{self as lb, Level};

#[derive(Clone, Debug)]
pub struct GateParams {
    pub oe_net: String,
    pub oe_active: Level,
    pub kick_net: String,
    pub kick_edge: KickEdge,
    pub win_min: Time,
    pub win_max: Time,
    pub enable_delay: Time,
    pub disable_delay: Time,
}

impl GateParams {
    pub fn from_board(b: &Board) -> Self {
        let oe = &b.outputs[b.output_enable];
        GateParams {
            oe_net: oe.net.clone(),
            oe_active: lb::out::ALL[oe.id].active,
            kick_net: b.outputs[b.watchdog_kick].net.clone(),
            kick_edge: b.watchdog_edge,
            win_min: b.watchdog_min,
            win_max: b.watchdog_max,
            enable_delay: b.enable_delay,
            disable_delay: b.disable_delay,
        }
    }
}

pub struct Gate {
    oe: SignalId,
    kick: SignalId,
    wdt_ok: SignalId,
    gate_open: SignalId,
    oe_active: f64,
    p: GateParams,
    kick_level: f64,
    last_kick: Option<Time>,
    deadline: Time,
    tripped: bool,
    line: DelayLine,
}

impl Gate {
    pub fn new(p: GateParams, bus: &mut Bus) -> Self {
        let oe = bus.signal(&format!("pin.{}", p.oe_net));
        let kick = bus.signal(&format!("pin.{}", p.kick_net));
        let wdt_ok = bus.signal("wdt_ok");
        bus.init(wdt_ok, 1.0);
        let gate_open = bus.signal("gate_open");
        Gate {
            oe,
            kick,
            wdt_ok,
            gate_open,
            oe_active: level_value(p.oe_active),
            kick_level: bus.get(kick),
            last_kick: None,
            deadline: p.win_max,
            tripped: false,
            line: DelayLine::new(0.0),
            p,
        }
    }

    fn trip(&mut self, t: Time, bus: &mut Bus) {
        self.tripped = true;
        bus.set(t, self.wdt_ok, 0.0);
    }
}

impl Model for Gate {
    fn next_event(&self) -> Option<Time> {
        [self.line.next_event(), (!self.tripped).then_some(self.deadline)].into_iter().flatten().min()
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        if !self.tripped {
            let k = bus.get(self.kick);
            if k != self.kick_level {
                self.kick_level = k;
                let counts = match self.p.kick_edge {
                    KickEdge::Any => true,
                    KickEdge::Falling => k < 0.5,
                    KickEdge::Rising => k > 0.5,
                };
                if !counts {
                    // not a kick for this watchdog
                } else if self.last_kick.is_some_and(|lk| t - lk < self.p.win_min) {
                    self.trip(t, bus);
                } else {
                    self.last_kick = Some(t);
                    self.deadline = t + self.p.win_max;
                }
            }
            if !self.tripped && t >= self.deadline {
                self.trip(t, bus);
            }
        }
        let want = bus.get(self.oe) == self.oe_active && bus.get(self.wdt_ok) > 0.5;
        let (v, d) = if want { (1.0, self.p.enable_delay) } else { (0.0, self.p.disable_delay) };
        self.line.feed(t, v, d);
        if let Some(v) = self.line.due(t) {
            bus.set(t, self.gate_open, v);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> GateParams {
        GateParams { oe_net: "OUT_ENABLE".into(), oe_active: Level::High, kick_net: "WDT_KICK".into(), kick_edge: KickEdge::Any,
            win_min: Time::ms(1), win_max: Time::ms(100), enable_delay: Time::us(5), disable_delay: Time::ZERO }
    }

    struct Rig { bus: Bus, g: Gate, oe: SignalId, kick: SignalId }

    impl Rig {
        fn new() -> Self {
            let mut bus = Bus::new();
            let g = Gate::new(params(), &mut bus);
            let (oe, kick) = (bus.lookup("pin.OUT_ENABLE").unwrap(), bus.lookup("pin.WDT_KICK").unwrap());
            Rig { bus, g, oe, kick }
        }
        fn at(&mut self, t: Time) { self.g.advance(t, &mut self.bus); }
        fn val(&self, n: &str) -> f64 { self.bus.get(self.bus.lookup(n).unwrap()) }
    }

    #[test]
    fn opens_after_enable_delay_and_stays_open_with_kicks() {
        let mut r = Rig::new();
        r.bus.set(Time::ZERO, r.oe, 1.0);
        r.at(Time::ZERO);
        assert_eq!(r.val("gate_open"), 0.0);
        assert_eq!(r.g.next_event(), Some(Time::us(5)));
        r.at(Time::us(5));
        assert_eq!(r.val("gate_open"), 1.0);
        for k in 1..=20 {
            let t = Time::ms(10 * k);
            r.bus.set(t, r.kick, (k % 2) as f64);
            r.at(t);
        }
        assert_eq!(r.val("wdt_ok"), 1.0);
        assert_eq!(r.val("gate_open"), 1.0);
    }

    #[test]
    fn missing_kick_trips_at_window_max() {
        let mut r = Rig::new();
        r.bus.set(Time::ZERO, r.oe, 1.0);
        r.at(Time::ZERO);
        r.at(Time::us(5));
        assert_eq!(r.g.next_event(), Some(Time::ms(100)));
        r.at(Time::ms(100));
        assert_eq!(r.val("wdt_ok"), 0.0);
        assert_eq!(r.val("gate_open"), 0.0);
    }

    #[test]
    fn early_kick_trips() {
        let mut r = Rig::new();
        r.bus.set(Time::ms(10), r.kick, 1.0);
        r.at(Time::ms(10));
        r.bus.set(Time::us(10_500), r.kick, 0.0);
        r.at(Time::us(10_500));
        assert_eq!(r.val("wdt_ok"), 0.0);
    }

    #[test]
    fn a_falling_edge_watchdog_ignores_rising_edges() {
        let mut bus = Bus::new();
        let g = Gate::new(GateParams { kick_edge: KickEdge::Falling, ..params() }, &mut bus);
        let (oe, kick) = (bus.lookup("pin.OUT_ENABLE").unwrap(), bus.lookup("pin.WDT_KICK").unwrap());
        let mut r = Rig { bus, g, oe, kick };
        // a 0.1 ms pulse every 50 ms: both edges would be an early kick, the falling edges alone are in the window
        for k in 1..=5 {
            let t = Time::ms(50 * k);
            r.bus.set(t, r.kick, 1.0);
            r.at(t);
            let f = t + Time::us(100);
            r.bus.set(f, r.kick, 0.0);
            r.at(f);
        }
        assert_eq!(r.val("wdt_ok"), 1.0);
        // a rising edge does not restart the window
        r.bus.set(Time::ms(300), r.kick, 1.0);
        r.at(Time::ms(300));
        assert_eq!(r.g.next_event(), Some(Time::ms(250) + Time::us(100) + Time::ms(100)));
    }
}
