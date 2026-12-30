//! The pedal, as torque. It starts from the least the engine makes without a foot on it, so it has no dead travel.
use super::Feature;
use crate::{facts::Facts, request::{Decision, Request}, table::Curve};
use lughesen_cal::settings;

settings! {
    /// The driver's pedal asks for torque.
    pub struct Settings in "driver." on Pedal {
        /// Share of the torque above idle, by pedal.
        pub pedal: Curve<8> ["share", 0.0..=1.0, by "%"],
        /// Lifting off takes at least this long from full torque to none, so that the air does not run out before idle
        /// control has the engine.
        pub release_s: f32 ["s", 0.01..=10.0],
    }
}

pub struct Driver { s: Settings, share: f32 }

impl Feature for Driver {
    type Settings = Settings;

    fn new(s: Settings) -> Self { Driver { s, share: 0.0 } }

    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request {
        let pressed = facts.readings.pedal_pct.filter(|_| !facts.foot_off).map_or(0.0, |p| self.s.pedal.at(p));
        self.share = pressed.max(self.share - 1e-3 / self.s.release_s);
        if self.share <= 0.0 { return Request::NOTHING; }
        Request { wanted_pct: last.lowest_pct + self.share * (100.0 - last.lowest_pct), ..Request::NOTHING }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensors::Readings;

    fn driver() -> Driver {
        Driver::new(Settings { pedal: Curve { x: core::array::from_fn(|i| i as f32 * 100.0 / 7.0), y: core::array::from_fn(|i| i as f32 / 7.0) }, release_s: 0.5 })
    }
    fn wanted(d: &mut Driver, pedal: Option<f32>) -> f32 {
        let facts = Facts { readings: Readings { pedal_pct: pedal, ..Readings::default() }, foot_off: pedal.is_none_or(|p| p < 2.0), ..Facts::default() };
        d.ask(&facts, &Decision { at_least_pct: 15.0, lowest_pct: 20.0, ..Decision::default() }).wanted_pct
    }

    #[test]
    fn starts_at_the_idle_level_and_ends_at_all_there_is() {
        let mut d = driver();
        assert_eq!(wanted(&mut d, Some(0.0)), 0.0);
        assert!((wanted(&mut d, Some(5.0)) - 24.0).abs() < 0.01, "already more than the 20 there are without a foot");
        assert_eq!(wanted(&mut d, Some(100.0)), 100.0);
    }

    #[test]
    fn lets_go_gradually_even_when_the_pedal_is_lost() {
        let mut d = driver();
        wanted(&mut d, Some(100.0));
        let after: [f32; 501] = core::array::from_fn(|_| wanted(&mut d, None));
        assert!((after[249] - 60.0).abs() < 0.5, "{}", after[249]);
        assert_eq!(after[500], 0.0);
    }
}
