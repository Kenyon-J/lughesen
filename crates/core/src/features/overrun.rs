//! No fuel while the car or its own momentum turns the engine: foot off, and well above idle. It comes back a
//! cylinder at a time, so that the torque does not jump.
//! Design: docs/firmware/2026-12-29-overrun-design.md.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}, table::Curve};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// The fuel begins to come back at this speed, by coolant temperature. Where it is out of reach, the fuel is never shut off.
    pub back_rpm: Curve<8>,
    /// It is shut off only above that speed and this much more, so that it does not go on and off.
    pub margin_rpm: f32,
    /// All of it is back by this much below, before idle has to catch the engine.
    pub within_rpm: f32,
    /// Foot off for this long first: a gear change is no overrun.
    pub delay_s: f32,
    /// Never this soon after a start: the port walls are still being wetted.
    pub after_start_s: f32,
    /// To bring all of it back while the foot stays off.
    pub coasting_s: f32,
    /// The same for a foot on the pedal.
    pub pressed_s: f32,
}

/// Turns of the crank from the decision until the fuel has been injected, drawn in, compressed and burned.
const TURNS_TO_RETURN: f32 = 2.0;

pub struct Overrun {
    s: Settings,
    /// Foot off, and the driver's torque gone, for this long.
    waited_s: f32,
    off: bool,
    /// Share of the cylinders without fuel.
    cut: f32,
}

impl Feature for Overrun {
    type Settings = Settings;

    fn new(s: Settings) -> Result<Self, &'static str> {
        let usable = s.back_rpm.valid(500.0, 20_000.0) && [s.margin_rpm, s.within_rpm, s.coasting_s, s.pressed_s].iter().all(|v| v.is_finite() && *v > 0.0)
            && [s.delay_s, s.after_start_s].iter().all(|v| v.is_finite() && *v >= 0.0);
        if usable { Ok(Overrun { s, waited_s: 0.0, off: false, cut: 0.0 }) } else { Err("overrun fuel cut") }
    }

    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request {
        if facts.state != EngineState::Running {
            (self.waited_s, self.off, self.cut) = (0.0, false, 0.0);
            return Request::NOTHING;
        }
        let (s, rpm) = (&self.s, facts.readings.rpm);
        let nobody_wants_torque = facts.foot_off && last.torque_pct <= last.at_least_pct;
        self.waited_s = if nobody_wants_torque { self.waited_s + 1e-3 } else { 0.0 };

        // the speed at which torque asked for now would arrive
        let then = rpm + facts.rpm_per_s * TURNS_TO_RETURN * 60.0 / rpm.max(1.0);
        let back = s.back_rpm.at(facts.readings.clt_c);
        let fast_enough = then > if self.off { back } else { back + s.margin_rpm };
        self.off = fast_enough && self.waited_s > s.delay_s && facts.running_s > s.after_start_s;

        self.cut = if self.off { 1.0 } else {
            // back by the clock, or by the speed if that falls sooner: slowly in gear, all at once in neutral
            let by_the_clock = self.cut - 1e-3 / if facts.foot_off { s.coasting_s } else { s.pressed_s };
            let by_the_speed = (then - (back - s.within_rpm)) / s.within_rpm;
            by_the_clock.min(by_the_speed).max(0.0)
        };
        Request { cut: self.cut, ..Request::NOTHING }
    }
}

#[cfg(test)]
mod tests;
