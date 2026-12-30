//! Air enough for every charge to burn, whatever torque is wanted. Fuel comes off wet port walls whether it is injected or
//! not, and a throttle shut on it floods the cylinders. The late spark takes away the torque that nobody asked for.
//! Design: docs/firmware/2026-12-30-injector-design.md.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}, table::Curve};
use lughesen_cal::settings;

settings! {
    /// Air enough to burn the fuel that comes off wet port walls, when the foot is lifted from a cold engine.
    pub struct Settings in "least_air." on PortWalls {
        /// Never more air than this, by coolant temperature: a driver who lifts must feel it, however wet the walls are. In
        /// percent of torque, like every request for air.
        pub most_pct: Curve<8> ["%", 0.0..=100.0, by "°C"],
    }
}

pub struct LeastAir { s: Settings }

impl Feature for LeastAir {
    type Settings = Settings;

    fn new(s: Settings) -> Self { LeastAir { s } }

    fn ask(&mut self, facts: &Facts, _: &Decision) -> Request {
        if facts.state != EngineState::Running { return Request::NOTHING; }
        Request { air_at_least_pct: facts.burnable_pct.min(self.s.most_pct.at(facts.readings.clt_c)), ..Request::NOTHING }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lughesen_cal::Group;
    use crate::sensors::Readings;

    fn most(y: [f32; 8]) -> Settings { Settings { most_pct: Curve { x: [-40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 70.0, 90.0], y } } }
    fn asked(burnable_pct: f32, clt_c: f32, state: EngineState) -> Request {
        let facts = Facts { state, burnable_pct, readings: Readings { clt_c, ..Readings::default() }, ..Facts::default() };
        LeastAir::new(most([50.0, 50.0, 50.0, 40.0, 40.0, 30.0, 30.0, 30.0])).ask(&facts, &Decision::default())
    }

    #[test]
    fn asks_for_the_air_that_burns_and_for_no_torque() {
        assert_eq!(asked(22.0, 90.0, EngineState::Running), Request { air_at_least_pct: 22.0, ..Request::NOTHING });
    }

    #[test]
    fn has_a_limit_by_temperature() {
        assert_eq!(asked(80.0, 90.0, EngineState::Running).air_at_least_pct, 30.0);
        assert_eq!(asked(80.0, 0.0, EngineState::Running).air_at_least_pct, 50.0);
    }

    #[test]
    fn leaves_a_start_alone() {
        for state in [EngineState::Stopped, EngineState::Cranking] { assert_eq!(asked(22.0, 90.0, state), Request::NOTHING); }
    }

    #[test]
    fn refuses_a_limit_that_is_none() {
        for bad in [f32::NAN, -1.0, 100.1] { assert!(most([bad; 8]).check().is_err(), "{bad}"); }
    }
}
