//! Everything a tuner can set.
use crate::{control::Calibration, features, throttle::ThrottleCal};
use lughesen_cal::{Switch, Tuned, settings};

settings! {
    pub struct Tune in "" on Engine {
        pub engine: Calibration,
        pub features: features::Settings,
        /// Off: a throttle on a cable, which the firmware only watches.
        pub throttle: Switch<ThrottleCal>,
    }
    rules(s) {
        // a throttle on a cable has no pedal sensor, so the foot would always seem to be off
        s.throttle.on || !s.features.overrun.on => "overrun.on" is "needs an electronic throttle and its pedal",
    }
}

/// How many settings there are.
pub const SETTINGS: usize = 93;

/// A tune, and what is known of where its values come from.
pub type CarTune = Tuned<Tune, SETTINGS>;

#[cfg(test)]
pub(crate) mod tests;
