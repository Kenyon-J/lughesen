//! Holds the spark late while the starter turns the engine, so that it cannot kick back.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}};
use lughesen_cal::settings;

settings! {
    /// A late spark while cranking, so that the engine does not kick back.
    pub struct Settings in "cranking_spark." on Start {
        /// No earlier than this.
        pub latest_btdc: f32 ["° BTDC", -10.0..=20.0],
    }
}

pub struct CrankingSpark(Settings);

impl Feature for CrankingSpark {
    type Settings = Settings;

    fn new(s: Settings) -> Self { CrankingSpark(s) }

    fn ask(&mut self, facts: &Facts, _last: &Decision) -> Request {
        match facts.state {
            EngineState::Cranking => Request { latest_spark_btdc: self.0.latest_btdc, ..Request::NOTHING },
            _ => Request::NOTHING,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asks_only_while_cranking() {
        let ask = |state| CrankingSpark::new(Settings { latest_btdc: 8.0 }).ask(&Facts { state, ..Facts::default() }, &Decision::default());
        assert_eq!(ask(EngineState::Cranking), Request { latest_spark_btdc: 8.0, ..Request::NOTHING });
        assert_eq!(ask(EngineState::Running), Request::NOTHING);
        assert_eq!(ask(EngineState::Stopped), Request::NOTHING);
    }

    /// Its settings are there, but it is off.
    #[test]
    fn a_feature_that_is_off_asks_for_nothing() {
        use crate::features::{Features, Settings as All};
        let asks = |on| {
            let settings = All { cranking_spark: lughesen_cal::Switch { on, with: Settings { latest_btdc: 8.0 } }, ..All::default() };
            Features::new(&settings).ask(&Facts { state: EngineState::Cranking, ..Facts::default() }, &Decision::default()).iter().any(|(_, r)| *r != Request::NOTHING)
        };
        assert_eq!((asks(true), asks(false)), (true, false));
    }
}
