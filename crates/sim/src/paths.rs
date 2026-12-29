//! Board paths. Output: MCU pin -> (gate) -> driver delay -> `drv.<NET>` (1 = function active). Input:
//! `sensor.<NET>` -> front-end delay -> `mcu.<NET>`.
use crate::{boardfile::Board, bus::{Bus, SignalId}, delay::DelayLine, model::Model, time::Time};
use lughesen_board::{self as lb, Level};

pub fn level_value(l: Level) -> f64 {
    match l {
        Level::High => 1.0,
        Level::Low => 0.0,
    }
}

struct OutPath {
    pin: SignalId,
    drv: SignalId,
    active: f64,
    gated: bool,
    delay_on: Time,
    delay_off: Time,
    line: DelayLine,
    /// Timer output: the pin carries a duty (0..1), passed straight to the driver.
    pwm: bool,
}

pub struct OutputPaths {
    gate_open: SignalId,
    paths: Vec<OutPath>,
    seen: u64,
}

impl OutputPaths {
    pub fn new(board: &Board, bus: &mut Bus) -> Self {
        let gate_open = bus.signal("gate_open");
        let paths = board
            .outputs
            .iter()
            .map(|p| {
                let pin = bus.signal(&format!("pin.{}", p.net));
                bus.init(pin, level_value(p.reset_level));
                OutPath {
                    pin,
                    drv: bus.signal(&format!("drv.{}", p.net)),
                    active: level_value(lb::out::ALL[p.id].active),
                    gated: p.gated,
                    delay_on: p.delay_on,
                    delay_off: p.delay_off,
                    line: DelayLine::new(0.0),
                    pwm: matches!(lb::out::ALL[p.id].mode, lb::Mode::Alt { signal, .. } if signal.starts_with("TIM")),
                }
            })
            .collect();
        OutputPaths { gate_open, paths, seen: u64::MAX }
    }
}

impl Model for OutputPaths {
    fn next_event(&self) -> Option<Time> {
        self.paths.iter().filter_map(|p| p.line.next_event()).min()
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        if bus.version() == self.seen && self.next_event().is_none_or(|n| n > t) {
            return;
        }
        let open = bus.get(self.gate_open) > 0.5;
        for p in &mut self.paths {
            if p.pwm {
                let pin = bus.get(p.pin);
                let duty = if p.active > 0.5 { pin } else { 1.0 - pin };
                bus.set(t, p.drv, if !p.gated || open { duty } else { 0.0 });
                continue;
            }
            let on = bus.get(p.pin) == p.active && (!p.gated || open);
            let (v, d) = if on { (1.0, p.delay_on) } else { (0.0, p.delay_off) };
            p.line.feed(t, v, d);
            if let Some(v) = p.line.due(t) {
                bus.set(t, p.drv, v);
            }
        }
        self.seen = bus.version();
    }
}

struct InPath {
    sensor: SignalId,
    mcu: SignalId,
    delay: Time,
    line: DelayLine,
}

pub struct InputPaths {
    paths: Vec<InPath>,
    seen: u64,
}

impl InputPaths {
    pub fn new(board: &Board, bus: &mut Bus) -> Self {
        let paths = board
            .inputs
            .iter()
            .map(|p| InPath {
                sensor: bus.signal(&format!("sensor.{}", p.net)),
                mcu: bus.signal(&format!("mcu.{}", p.net)),
                delay: p.delay,
                line: DelayLine::new(0.0),
            })
            .collect();
        InputPaths { paths, seen: u64::MAX }
    }
}

impl Model for InputPaths {
    fn next_event(&self) -> Option<Time> {
        self.paths.iter().filter_map(|p| p.line.next_event()).min()
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        if bus.version() == self.seen && self.next_event().is_none_or(|n| n > t) {
            return;
        }
        for p in &mut self.paths {
            p.line.feed(t, bus.get(p.sensor), p.delay);
            if let Some(v) = p.line.due(t) {
                bus.set(t, p.mcu, v);
            }
        }
        self.seen = bus.version();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};

    fn board_with_delays() -> Board {
        let t = GENERIC
            .replace("delay_on = { min = \"0ns\", typ = \"0ns\", max = \"0ns\" }", "delay_on = { min = \"11us\", typ = \"11us\", max = \"11us\" }")
            .replace("delay = { min = \"0ns\", typ = \"0ns\", max = \"0ns\" }", "delay = { min = \"2us\", typ = \"2us\", max = \"2us\" }");
        BoardFile::parse(&t, "t").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap()
    }

    #[test]
    fn ignition_dwells_on_low_pin_only_while_gate_open() {
        let b = board_with_delays();
        let mut bus = Bus::new();
        let mut m = OutputPaths::new(&b, &mut bus);
        let (pin, drv, gate) = (bus.lookup("pin.IGN1_CMD").unwrap(), bus.lookup("drv.IGN1_CMD").unwrap(), bus.lookup("gate_open").unwrap());
        assert_eq!(bus.get(pin), 0.0); // reset level low = dwell level, but the gate is closed
        m.advance(Time::ZERO, &mut bus);
        assert_eq!(bus.get(drv), 0.0);
        bus.set(Time::us(1), gate, 1.0);
        m.advance(Time::us(1), &mut bus);
        assert_eq!(m.next_event(), Some(Time::us(12)));
        m.advance(Time::us(12), &mut bus);
        assert_eq!(bus.get(drv), 1.0);
        bus.set(Time::us(20), pin, 1.0);
        m.advance(Time::us(20), &mut bus);
        assert_eq!(bus.get(drv), 0.0); // delay_off is zero
    }

    #[test]
    fn inputs_are_delayed() {
        let b = board_with_delays();
        let mut bus = Bus::new();
        let mut m = InputPaths::new(&b, &mut bus);
        let (s, o) = (bus.lookup("sensor.TRIG_CRANK").unwrap(), bus.lookup("mcu.TRIG_CRANK").unwrap());
        bus.set(Time::us(5), s, 1.0);
        m.advance(Time::us(5), &mut bus);
        assert_eq!(bus.get(o), 0.0);
        assert_eq!(m.next_event(), Some(Time::us(7)));
        m.advance(Time::us(7), &mut bus);
        assert_eq!(bus.get(o), 1.0);
    }
}
