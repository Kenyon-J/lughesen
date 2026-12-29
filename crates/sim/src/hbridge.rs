//! Integrated H-bridge (VNH-class) on the board: direction inputs, PWM duty (averaged), enable from the output gate,
//! latch-off over its current limit until both direction inputs go low. Outputs the averaged bridge voltage
//! (`hbridge.v`) and whether the bridge is off / high impedance (`hbridge.off`).
use crate::{boardfile::HBridgeParams, bus::{Bus, SignalId}, model::Model, time::Time};

pub struct HBridge {
    ina: SignalId,
    inb: SignalId,
    pwm: SignalId,
    gate: SignalId,
    vbat: SignalId,
    current: SignalId,
    out_v: SignalId,
    out_off: SignalId,
    r_on: f64,
    limit: Option<f64>,
    fault: bool,
    seen: u64,
}

impl HBridge {
    pub fn new(p: &HBridgeParams, bus: &mut Bus) -> Self {
        let out_off = bus.signal("hbridge.off");
        bus.init(out_off, 1.0);
        HBridge {
            ina: bus.signal(&format!("drv.{}", p.in_a)),
            inb: bus.signal(&format!("drv.{}", p.in_b)),
            pwm: bus.signal(&format!("drv.{}", p.pwm)),
            gate: bus.signal("gate_open"),
            vbat: bus.signal("supply.vbat"),
            current: bus.signal("dbw.i"),
            out_v: bus.signal("hbridge.v"),
            out_off,
            r_on: p.r_on_ohm,
            limit: p.current_limit_a,
            fault: false,
            seen: u64::MAX,
        }
    }
}

impl Model for HBridge {
    fn next_event(&self) -> Option<Time> { None }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        if bus.version() == self.seen {
            return;
        }
        let (a, b) = (bus.get(self.ina) > 0.5, bus.get(self.inb) > 0.5);
        let i = bus.get(self.current);
        if self.limit.is_some_and(|l| i.abs() > l) {
            self.fault = true;
        }
        if self.fault && !a && !b {
            self.fault = false;
        }
        let en = bus.get(self.gate) > 0.5 && !self.fault;
        let d = bus.get(self.pwm).clamp(0.0, 1.0);
        let vb = bus.get(self.vbat);
        let (v, off) = if !en {
            (0.0, 1.0)
        } else if a && !b {
            (d * vb, 0.0)
        } else if b && !a {
            (-d * vb, 0.0)
        } else {
            (0.0, 0.0)
        };
        bus.set(t, self.out_v, v - i * self.r_on);
        bus.set(t, self.out_off, off);
        self.seen = bus.version();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use crate::paths::OutputPaths;
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};

    struct Rig { bus: Bus, outs: OutputPaths, hb: HBridge }

    impl Rig {
        fn new(limit: Option<f64>) -> Rig {
            let mut b = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
            b.hbridge.as_mut().unwrap().current_limit_a = limit;
            let mut bus = Bus::new();
            let outs = OutputPaths::new(&b, &mut bus);
            let hb = HBridge::new(b.hbridge.as_ref().unwrap(), &mut bus);
            let vb = bus.signal("supply.vbat");
            bus.init(vb, 14.0);
            Rig { bus, outs, hb }
        }
        fn set(&mut self, n: &str, v: f64) {
            let id = self.bus.signal(n);
            self.bus.set(Time::ZERO, id, v);
        }
        fn run(&mut self) -> (f64, f64) {
            self.outs.advance(Time::ZERO, &mut self.bus);
            self.hb.advance(Time::ZERO, &mut self.bus);
            let g = |s: &Self, n: &str| s.bus.get(s.bus.lookup(n).unwrap());
            (g(self, "hbridge.v"), g(self, "hbridge.off"))
        }
    }

    #[test]
    fn truth_table_gate_and_pwm_duty() {
        let mut r = Rig::new(None);
        r.set("pin.DBW_INA", 1.0);
        r.set("pin.DBW_PWM", 0.5);
        assert_eq!(r.run(), (0.0, 1.0), "gate closed: bridge off");
        r.set("gate_open", 1.0);
        assert_eq!(r.run(), (7.0, 0.0), "forward, half duty");
        r.set("pin.DBW_INA", 0.0);
        r.set("pin.DBW_INB", 1.0);
        assert_eq!(r.run(), (-7.0, 0.0), "reverse");
        r.set("pin.DBW_INA", 1.0);
        assert_eq!(r.run(), (0.0, 0.0), "INA = INB: brake");
        assert_eq!(r.bus.get(r.bus.lookup("drv.DBW_PWM").unwrap()), 0.5, "PWM duty reaches the driver");
    }

    #[test]
    fn latches_off_over_current_until_inputs_cycle() {
        let mut r = Rig::new(Some(10.0));
        r.set("gate_open", 1.0);
        r.set("pin.DBW_INA", 1.0);
        r.set("pin.DBW_PWM", 1.0);
        assert_eq!(r.run().1, 0.0);
        r.set("dbw.i", 12.0);
        assert_eq!(r.run().1, 1.0, "over the limit: off");
        r.set("dbw.i", 0.0);
        assert_eq!(r.run().1, 1.0, "stays latched");
        r.set("pin.DBW_INA", 0.0);
        r.run();
        r.set("pin.DBW_INA", 1.0);
        assert_eq!(r.run(), (14.0, 0.0), "reset by INA = INB = 0");
    }
}
