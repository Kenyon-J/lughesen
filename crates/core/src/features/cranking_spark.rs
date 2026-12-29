//! Holds the spark late while the starter turns the engine, so that it cannot kick back.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}};

pub struct CrankingSpark { latest_btdc: f32 }

impl Default for CrankingSpark {
    fn default() -> Self { CrankingSpark { latest_btdc: 8.0 } }
}

impl Feature for CrankingSpark {
    fn ask(&mut self, facts: &Facts, _last: &Decision) -> Request {
        match facts.state {
            EngineState::Cranking => Request { latest_spark_btdc: self.latest_btdc },
            _ => Request::NOTHING,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asks_only_while_cranking() {
        let ask = |state| CrankingSpark::default().ask(&Facts { state, ..Facts::default() }, &Decision { spark_btdc: 20.0, spark_by: None });
        assert_eq!(ask(EngineState::Cranking), Request { latest_spark_btdc: 8.0 });
        assert_eq!(ask(EngineState::Running), Request::NOTHING);
        assert_eq!(ask(EngineState::Stopped), Request::NOTHING);
    }
}
