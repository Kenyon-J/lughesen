//! Everything a tuner can set.
use crate::{control::{Calibration, LoadSource}, decoder::TriggerCal, features, sensors::SensorsCal, throttle::ThrottleCal};
use lughesen_cal::{Switch, Tuned, settings};

settings! {
    pub struct Tune in "" on Engine {
        pub trigger: TriggerCal,
        pub sensors: SensorsCal,
        pub engine: Calibration,
        pub features: features::Settings,
        /// Off: a throttle on a cable, which the firmware only watches.
        pub throttle: Switch<ThrottleCal>,
    }
    rules(s) {
        s.sensors.tps.on || !s.throttle.on => "throttle.on" is "needs its position sensor (tps.on)",
        s.sensors.tps.on || s.engine.load != LoadSource::Throttle => "load" is "needs the throttle's position sensor (tps.on)",
        s.sensors.pedal.on || !s.features.driver.on => "driver.on" is "needs the pedal's sensor (pedal.on)",
        // without a pedal the foot would always seem to be off
        s.throttle.on && s.sensors.pedal.on || !s.features.overrun.on => "overrun.on" is "needs an electronic throttle and its pedal",
    }
}

/// How many settings there are.
pub const SETTINGS: usize = 141;

/// A tune, and what is known of where its values come from.
pub type CarTune = Tuned<Tune, SETTINGS>;

#[cfg(test)]
pub(crate) mod tests;
