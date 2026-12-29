//! Idle speed: the torque that keeps the engine going, and a reserve for what comes along.
//! The throttle carries the steady part. The reserve lets the spark answer within a firing, before the air has moved.
//! Design: docs/firmware/2026-12-29-idle-design.md.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}, table::Curve};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// By coolant temperature.
    pub target_rpm: Curve<8>,
    /// Torque expected to hold that speed, by coolant temperature.
    pub torque_pct: Curve<8>,
    /// Torque added while cranking; it fades over `start_s` once the engine runs.
    pub start_pct: f32,
    pub start_s: f32,
    pub reserve_pct: f32,
    /// Percent per rpm too slow; percent per rpm and second; the most the latter may learn.
    pub p: f32,
    pub i: f32,
    pub most_trim_pct: f32,
    /// Further from the target than this the engine is being driven, and its speed teaches nothing.
    pub learn_within_rpm: f32,
    /// How long the air takes to follow the throttle at idle.
    pub lead_s: f32,
}

/// Every stroke gets at least this share of idle's charge, however little torque is wanted; the late spark takes care of
/// the rest. With less the cylinders hold mostly exhaust gas, nothing burns, and the unburned fuel floods the ports.
const LEAST_CHARGE: f32 = 0.8;
/// Wet ports give their fuel whatever is injected, so they get the air for it, up to this share of idle's charge.
const MOST_WET: f32 = 2.0;
/// A speed that will have moved further than this by the time the air arrives teaches nothing: a flare or a stumble does
/// not mean the expected torque is wrong.
const STEADY_RPM: f32 = 50.0;
/// The trend of the speed is taken over this long: a few firings, which each make the speed jump.
const TREND_S: f32 = 0.05;

pub struct Idle {
    s: Settings,
    trim_pct: f32,
    /// The speed a while ago; none when the engine was not running.
    past_rpm: Option<f32>,
}

impl Feature for Idle {
    type Settings = Settings;

    fn new(s: Settings) -> Result<Self, &'static str> {
        let usable = s.target_rpm.valid(300.0, 3000.0) && s.torque_pct.valid(0.0, 60.0) && s.start_s > 0.0
            && [s.start_pct, s.reserve_pct, s.p, s.i, s.most_trim_pct, s.learn_within_rpm, s.lead_s].iter().all(|v| v.is_finite() && *v >= 0.0);
        if usable { Ok(Idle { s, trim_pct: 0.0, past_rpm: None }) } else { Err("idle") }
    }

    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request {
        let clt = facts.readings.clt_c;
        let rpm = facts.readings.rpm;
        let ahead = self.ahead(rpm, facts.state == EngineState::Running);
        let s = &self.s;
        let target = s.target_rpm.at(clt);
        let starting = (1.0 - facts.running_s / s.start_s).max(0.0);
        // Idle's air by the second, not by the stroke, so that the throttle stays put while the speed wanders. The same
        // torque at any speed would open it as the engine speeds up, and close it as a load drags the engine down.
        let steady = s.torque_pct.at(clt) + self.trim_pct;
        let expected = (steady + s.start_pct * starting) * (target / ahead.max(0.5 * target));
        let least = facts.wet_pct.clamp((LEAST_CHARGE * steady).max(0.0), (MOST_WET * steady).max(0.0));
        if facts.state != EngineState::Running || !facts.foot_off { return Request { at_least_pct: expected.max(least), ..Request::NOTHING }; }

        // while the driver's request still wins, the speed says nothing about ours
        let in_charge = last.torque_pct <= last.at_least_pct;
        if in_charge && starting <= 0.0 && (ahead - rpm).abs() < STEADY_RPM && (target - rpm).abs() < s.learn_within_rpm {
            self.trim_pct = (self.trim_pct + s.i * (target - rpm) * 1e-3).clamp(-s.most_trim_pct, s.most_trim_pct);
        }
        let torque = (expected + s.p * (target - ahead)).max(0.0);
        Request { at_least_pct: torque, reserve_pct: s.reserve_pct.max(least - torque), ..Request::NOTHING }
    }
}

impl Idle {
    /// The speed to expect by the time air let in now is in the cylinders.
    fn ahead(&mut self, rpm: f32, running: bool) -> f32 {
        let past = self.past_rpm.unwrap_or(rpm);
        self.past_rpm = running.then_some(past + (rpm - past) * 1e-3 / TREND_S);
        (rpm + (rpm - past) * self.s.lead_s / TREND_S).max(0.0)
    }
}

#[cfg(test)]
mod tests;
