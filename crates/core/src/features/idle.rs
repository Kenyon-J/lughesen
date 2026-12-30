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
    /// Torque added while cranking, by coolant temperature; it fades over `start_s` once the engine runs.
    pub start_pct: Curve<8>,
    pub start_s: f32,
    pub reserve_pct: f32,
    /// Percent per rpm too slow; percent per rpm and second; the most the latter may learn.
    pub p: f32,
    pub i: f32,
    pub most_trim_pct: f32,
    /// Further from the target than this the engine is being driven, and its speed teaches nothing.
    pub learn_within_rpm: f32,
    /// Unless the least air has held it above the target for this long: then nobody is driving, and idle asks for too much.
    pub learn_after_s: f32,
    /// How long the air takes to follow the throttle at idle.
    pub lead_s: f32,
    /// Every stroke gets at least this share of idle's charge, however little torque is wanted; the late spark takes care of
    /// the rest. With less the cylinders hold mostly exhaust gas, nothing burns, and the unburned fuel floods the ports.
    pub least_charge: f32,
}

/// A speed that will have moved further than this by the time the air arrives teaches nothing: a flare or a stumble does
/// not mean the expected torque is wrong.
const STEADY_RPM: f32 = 50.0;

pub struct Idle {
    s: Settings,
    trim_pct: f32,
    /// For how long the least air has held the engine above its target.
    held_up_s: f32,
}

impl Feature for Idle {
    type Settings = Settings;

    fn new(s: Settings) -> Result<Self, &'static str> {
        let usable = s.target_rpm.valid(300.0, 3000.0) && s.torque_pct.valid(0.0, 60.0) && s.start_pct.valid(0.0, 60.0) && s.start_s > 0.0
            && [s.reserve_pct, s.p, s.i, s.most_trim_pct, s.learn_within_rpm, s.learn_after_s, s.lead_s, s.least_charge].iter().all(|v| v.is_finite() && *v >= 0.0);
        if usable { Ok(Idle { s, trim_pct: 0.0, held_up_s: 0.0 }) } else { Err("idle") }
    }

    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request {
        let clt = facts.readings.clt_c;
        let rpm = facts.readings.rpm;
        let s = &self.s;
        // the speed to expect by the time air let in now is in the cylinders
        let ahead = (rpm + facts.rpm_per_s * s.lead_s).max(0.0);
        let target = s.target_rpm.at(clt);
        let starting = (1.0 - facts.running_s / s.start_s).max(0.0);
        // Idle's air by the second, not by the stroke, so that the throttle stays put while the speed wanders. The same
        // torque at any speed would open it as the engine speeds up, and close it as a load drags the engine down.
        let steady = s.torque_pct.at(clt) + self.trim_pct;
        let expected = (steady + s.start_pct.at(clt) * starting) * (target / ahead.max(0.5 * target));
        if facts.state != EngineState::Running { return Request { at_least_pct: expected, ..Request::NOTHING }; }
        let air_at_least_pct = (s.least_charge * steady).max(0.0);
        if !facts.foot_off {
            self.held_up_s = 0.0;
            return Request { at_least_pct: expected, air_at_least_pct, ..Request::NOTHING };
        }

        // while the driver's request still wins, or some cylinders have no fuel, the speed says nothing about ours
        let in_charge = last.torque_pct <= last.at_least_pct && last.cut_by.is_none();
        self.held_up_s = if in_charge && last.air_by.is_some() && rpm > target { self.held_up_s + 1e-3 } else { 0.0 };
        let ours = (target - rpm).abs() < s.learn_within_rpm || self.held_up_s > s.learn_after_s;
        if in_charge && starting <= 0.0 && (ahead - rpm).abs() < STEADY_RPM && ours {
            self.trim_pct = (self.trim_pct + s.i * (target - rpm) * 1e-3).clamp(-s.most_trim_pct, s.most_trim_pct);
        }
        let torque = (expected + s.p * (target - ahead)).max(0.0);
        Request { at_least_pct: torque, reserve_pct: s.reserve_pct, air_at_least_pct, ..Request::NOTHING }
    }
}

#[cfg(test)]
mod tests;
