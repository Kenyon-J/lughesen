//! Holds the spark late while the starter turns the engine, so that it cannot kick back.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings { pub latest_btdc: f32 }

impl Default for Settings {
    fn default() -> Self { Settings { latest_btdc: 8.0 } }
}

pub struct CrankingSpark(Settings);

impl Feature for CrankingSpark {
    type Settings = Settings;

    fn new(s: Settings) -> Result<Self, &'static str> {
        if (-10.0..=20.0).contains(&s.latest_btdc) { Ok(CrankingSpark(s)) } else { Err("cranking spark") }
    }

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
        let ask = |state| CrankingSpark::new(Settings::default()).unwrap().ask(&Facts { state, ..Facts::default() }, &Decision::default());
        assert_eq!(ask(EngineState::Cranking), Request { latest_spark_btdc: 8.0, ..Request::NOTHING });
        assert_eq!(ask(EngineState::Running), Request::NOTHING);
        assert_eq!(ask(EngineState::Stopped), Request::NOTHING);
    }
}
