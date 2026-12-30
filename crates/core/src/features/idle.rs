//! Idle speed: the torque that keeps the engine going, and a reserve for what comes along.
//! The throttle carries the steady part. The reserve lets the spark answer within a firing, before the air has moved.
//! Design: docs/firmware/2026-12-29-idle-design.md.
use super::Feature;
use crate::{log::{Channel, YES_NO}, facts::{EngineState, Facts}, request::{Decision, Request}, table::Curve};
use lughesen_cal::settings;

settings! {
    /// Idle speed, held by the electronic throttle and the spark.
    pub struct Settings in "idle." on Idle {
        /// By coolant temperature.
        pub target_rpm: Curve<8> ["rpm", 300.0..=3000.0, by "°C"; tables],
        /// Torque expected to hold that speed, by coolant temperature.
        pub torque_pct: Curve<8> ["%", 0.0..=60.0, by "°C"],
        /// Torque added while cranking, by coolant temperature; it fades over `start_s` once the engine runs.
        pub start_pct: Curve<8> ["%", 0.0..=60.0, by "°C"],
        /// How long `start_pct` lasts.
        pub start_s: f32 ["s", 0.1..=60.0],
        /// Torque kept ready by a late spark, for a load that comes unannounced.
        pub reserve_pct: f32 ["%", 0.0..=50.0],
        /// Torque for each rpm too slow.
        pub p: f32 ["%/rpm", 0.0..=1.0; expert],
        /// The same for each second that it lasts.
        pub i: f32 ["%/(rpm s)", 0.0..=1.0; expert],
        /// The most that `i` may learn.
        pub most_trim_pct: f32 ["%", 0.0..=30.0; expert],
        /// Further from the target than this the engine is being driven, and its speed teaches nothing.
        pub learn_within_rpm: f32 ["rpm", 0.0..=3000.0; expert],
        /// Unless the least air has held it above the target for this long: then nobody is driving, and idle asks for too much.
        pub learn_after_s: f32 ["s", 0.0..=60.0; expert],
        /// How long the air takes to follow the throttle at idle.
        pub lead_s: f32 ["s", 0.0..=5.0; expert],
        /// Every stroke gets at least this share of idle's charge, however little torque is wanted; the late spark takes care of
        /// the rest. With less the cylinders hold mostly exhaust gas, nothing burns, and the unburned fuel floods the ports.
        pub least_charge: f32 ["share", 0.0..=1.0; expert],
    }
}

/// A speed that will have moved further than this by the time the air arrives teaches nothing: a flare or a stumble does
/// not mean the expected torque is wrong.
const STEADY_RPM: f32 = 50.0;

pub struct Idle {
    s: Settings,
    trim_pct: f32,
    /// For how long the least air has held the engine above its target.
    held_up_s: f32,
    target_rpm: f32,
}

impl Feature for Idle {
    type Settings = Settings;

    fn new(s: Settings) -> Self { Idle { s, trim_pct: 0.0, held_up_s: 0.0, target_rpm: 0.0 } }

    const CHANNELS: &'static [Channel] = &[
        Channel { name: "idle.aim_rpm", unit: "rpm", help: "Speed that idle control aims for", words: &[] },
        Channel { name: "idle.trim_pct", unit: "%", help: "Torque that idle control has learned to add", words: &[] },
        Channel { name: "idle.trim_at_limit", unit: "", help: "It would learn more, but may not (idle.most_trim_pct)", words: YES_NO },
    ];
    fn show(&self, put: &mut dyn FnMut(f32)) {
        [self.target_rpm, self.trim_pct, (self.trim_pct.abs() >= self.s.most_trim_pct) as u8 as f32].into_iter().for_each(put);
    }

    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request {
        let clt = facts.readings.clt_c;
        let rpm = facts.readings.rpm;
        let s = &self.s;
        // the speed to expect by the time air let in now is in the cylinders
        let ahead = (rpm + facts.rpm_per_s * s.lead_s).max(0.0);
        let target = s.target_rpm.at(clt);
        self.target_rpm = target;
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
