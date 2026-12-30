//! Heat that has crept where it does not belong while a hot engine stood: into the air sensor, which then speaks of air that is not
//! there, and into the injectors, where the fuel boils and less of it gets through.
//! Design: docs/firmware/2026-12-30-hot-restart-design.md.
use crate::table::Curve;
use lughesen_cal::settings;

/// What to remember when the engine is shut off.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AtShutOff {
    pub air_c: f32,
    /// What the air sensor read. After a hot restart that is more than the air's temperature, for a while.
    pub sensor_c: f32,
    pub injector_c: f32,
    /// When: seconds on the clock that runs with the key off.
    pub clock_s: Option<u32>,
}

settings! {
    /// Hot restarts: longer pulses while the fuel boils in the injectors, and an air sensor that is not believed until it has
    /// cooled down.
    pub struct HeatCal in "heat." on HotRestart {
        /// With the coolant colder than this at a start, whatever heat there was has gone.
        pub hot_from_c: f32 ["°C", -40.0..=120.0; expert],
        /// Injectors of a running engine are this far from the air's temperature towards the coolant's.
        pub coolant_share: f32 ["share", 0.0..=1.0; expert],
        /// Standing, the injectors come all but a third of the way to the coolant's temperature in this time.
        pub injector_stand_s: f32 ["s", 10.0..=36000.0; expert],
        /// For when no clock can tell how long that was: how fast they do so against the air sensor.
        pub injector_pace: f32 ["x", 0.02..=10.0; expert],
        /// Air that must pass to take away all but a third of the sensor's extra heat.
        pub sensor_air_g: f32 ["g", 0.1..=100000.0; expert],
        /// Fuel that must pass to take away all but a third of the injectors'.
        pub injector_fuel_g: f32 ["g", 0.01..=1000.0; expert],
        /// With a return line the pump sends far more past the injectors than they inject: the seconds in which that does it. 0: no
        /// return line.
        pub return_s: Option<f32> ["s", 1.0..=600.0; expert],
        /// Fuel through an injector by its temperature, against cold. At 0.4 the pulse is two and a half times as long: no more than
        /// that, whatever the sensors say.
        pub flow: Curve<6> ["share", 0.4..=1.2, by "°C"; expert],
    }
}

pub struct Heat {
    cal: HeatCal,
    kept: Option<AtShutOff>,
    /// The air sensor above the air, and the air before the stand.
    sensor_k: f32,
    was_c: f32,
    /// None: as usual, for the coolant and the air of the moment.
    injector_c: Option<f32>,
}

impl Heat {
    pub fn new(cal: HeatCal, kept: Option<AtShutOff>) -> Self { Heat { cal, kept, sensor_k: 0.0, was_c: 0.0, injector_c: None } }

    /// The engine has stopped. What is known of it now, to be kept.
    pub fn on_stop(&mut self, sensor_c: f32, clt_c: f32, clock_s: Option<u32>) {
        let air_c = self.air_c(sensor_c);
        self.kept = Some(AtShutOff { air_c, sensor_c, injector_c: self.injector_c(air_c, clt_c), clock_s });
    }

    /// None while the engine turns.
    pub fn kept(&self) -> Option<AtShutOff> { self.kept }

    /// The engine begins to turn. The clock says for how long the injectors have been on their way to the coolant's temperature.
    /// Without it, the sensor's own way there does: they have gone less of theirs in the same time, whatever time that was.
    pub fn on_start(&mut self, sensor_c: f32, clt_c: f32, clock_s: Option<u32>) {
        let kept = self.kept.take().filter(|_| clt_c > self.cal.hot_from_c);
        (self.sensor_k, self.injector_c) = (0.0, None);
        let Some(kept) = kept else { return };
        let stood_s = clock_s.zip(kept.clock_s).and_then(|(now, then)| now.checked_sub(then));
        let way = ((sensor_c - kept.sensor_c) / (clt_c - kept.sensor_c).max(1.0)).clamp(0.0, 1.0);
        (self.sensor_k, self.was_c) = ((sensor_c - kept.air_c).max(0.0), kept.air_c);
        let left = stood_s.map_or_else(|| libm::powf(1.0 - way, self.cal.injector_pace), |s| libm::expf(-(s as f32) / self.cal.injector_stand_s));
        self.injector_c = Some(clt_c - (clt_c - kept.injector_c) * left);
    }

    /// So much air has passed the sensor, g.
    pub fn on_air(&mut self, g: f32) { self.sensor_k *= (1.0 - g / self.cal.sensor_air_g).max(0.0); }

    /// So much fuel has passed the injectors, g, all of them together.
    pub fn on_fuel(&mut self, g: f32, air_c: f32, clt_c: f32) { self.cool(g / self.cal.injector_fuel_g, air_c, clt_c); }

    /// The fuel pump has run this much longer.
    pub fn on_pump(&mut self, s: f32, air_c: f32, clt_c: f32) {
        if let Some(return_s) = self.cal.return_s { self.cool(s / return_s, air_c, clt_c); }
    }

    fn cool(&mut self, share: f32, air_c: f32, clt_c: f32) {
        let usual = self.usual_c(air_c, clt_c);
        if let Some(t) = &mut self.injector_c { *t += (usual - *t) * share.min(1.0); }
    }

    fn usual_c(&self, air_c: f32, clt_c: f32) -> f32 { air_c + self.cal.coolant_share * (clt_c - air_c) }

    /// The air, going by a sensor that reads this. No colder than before the stand, unless the sensor itself says so.
    pub fn air_c(&self, sensor_c: f32) -> f32 { (sensor_c - self.sensor_k).max(self.was_c.min(sensor_c)) }

    pub fn injector_c(&self, air_c: f32, clt_c: f32) -> f32 { self.injector_c.unwrap_or(self.usual_c(air_c, clt_c)) }

    /// Fuel through the injectors against the usual, which the rest of the tune was made with.
    pub fn flow(&self, air_c: f32, clt_c: f32) -> f32 {
        self.cal.flow.at(self.injector_c(air_c, clt_c)) / self.cal.flow.at(self.usual_c(air_c, clt_c))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use lughesen_cal::Group;

    pub fn cal() -> HeatCal {
        HeatCal { hot_from_c: 60.0, coolant_share: 0.36, injector_stand_s: 1200.0, return_s: None, injector_pace: 0.45, sensor_air_g: 300.0, injector_fuel_g: 90.0,
            flow: Curve { x: [20.0, 50.0, 65.0, 80.0, 95.0, 110.0], y: [1.0, 0.95, 0.9, 0.85, 0.75, 0.6] } }
    }
    const KEPT: AtShutOff = AtShutOff { air_c: 25.0, sensor_c: 25.0, injector_c: 48.4, clock_s: Some(1000) };
    /// The clock has failed.
    fn started(sensor_c: f32, clt_c: f32) -> Heat { started_at(sensor_c, clt_c, None) }
    fn started_at(sensor_c: f32, clt_c: f32, clock_s: Option<u32>) -> Heat { let mut h = Heat::new(cal(), Some(KEPT)); h.on_start(sensor_c, clt_c, clock_s); h }
    fn near(a: f32, b: f32) -> bool { (a - b).abs() < 0.1 }

    /// The stand itself, as physics has it: both go towards the coolant, the sensor in 9 minutes and the injectors in 20.
    #[test]
    fn tells_the_injectors_temperature_without_a_clock() {
        for minutes in [0.0f32, 5.0, 10.0, 30.0, 60.0] {
            let after = |from: f32, tau: f32| 90.0 - (90.0 - from) * libm::expf(-minutes / tau);
            let h = started(after(25.0, 9.0), 90.0);
            assert!(near(h.injector_c(25.0, 90.0), after(48.4, 20.0)), "{minutes} min: {}", h.injector_c(25.0, 90.0));
            assert!(near(h.air_c(after(25.0, 9.0)), 25.0));
        }
    }

    /// Wherever the air sensor sits, and even if it has failed and 25 degC stands in for it.
    #[test]
    fn a_clock_tells_it_whatever_the_sensor_says() {
        for (minutes, sensor_c) in [(0, 25.0), (10, 45.0), (30, 60.0), (30, 25.0), (60, 90.0)] {
            let h = started_at(sensor_c, 90.0, Some(1000 + minutes * 60));
            let want = 90.0 - (90.0 - 48.4) * libm::expf(-(minutes as f32) / 20.0);
            assert!(near(h.injector_c(25.0, 90.0), want), "{minutes} min, {sensor_c}: {}", h.injector_c(25.0, 90.0));
        }
        // a clock that has begun again, or that was not running then, tells nothing
        let by_sensor = started(70.0, 90.0).injector_c;
        assert_eq!(started_at(70.0, 90.0, Some(999)).injector_c, by_sensor);
        let mut h = Heat::new(cal(), Some(AtShutOff { clock_s: None, ..KEPT }));
        h.on_start(70.0, 90.0, Some(2800));
        assert_eq!(h.injector_c, by_sensor);
    }

    /// With a return line the injectors cool whether much is injected or little; without one the pump changes nothing.
    #[test]
    fn a_return_line_cools_the_injectors_by_the_clock() {
        let extra = |h: &Heat| h.injector_c(25.0, 90.0) - 48.4;
        let after_30_s = |return_s| {
            let mut h = started(70.0, 90.0);
            h.cal.return_s = return_s;
            let before = extra(&h);
            for _ in 0..30_000 { h.on_pump(1e-3, 25.0, 90.0); }
            extra(&h) / before
        };
        assert!((after_30_s(Some(30.0)) - 0.368).abs() < 0.01 && after_30_s(None) == 1.0);
    }

    #[test]
    fn hot_injectors_give_less() {
        // 65.5 degC against 48.4: 0.898 of cold fuel's flow against 0.953
        assert!((started(70.0, 90.0).flow(25.0, 90.0) - 0.943).abs() < 0.002);
    }

    #[test]
    fn the_heat_leaves_with_what_passes() {
        let mut h = started(70.0, 90.0);
        let extra = |h: &Heat| h.injector_c(25.0, 90.0) - 48.4;
        let injector_k = extra(&h);
        for _ in 0..3000 { h.on_air(0.1); }
        assert!((h.sensor_k / 45.0 - 0.368).abs() < 0.01 && extra(&h) == injector_k);
        for _ in 0..9000 { h.on_fuel(0.01, 25.0, 90.0); }
        assert!((extra(&h) / injector_k - 0.368).abs() < 0.01);
        h.on_air(1e6);
        h.on_fuel(1e6, 30.0, 90.0);
        assert_eq!((h.air_c(30.0), h.flow(30.0, 90.0)), (30.0, 1.0));
    }

    /// The sensor fails with its heat still counted, and a fixed 25 degC stands in for it. Or it is cold rain that it meets.
    #[test]
    fn a_reading_that_falls_is_not_corrected_into_a_frost() {
        let h = started(70.0, 90.0);
        assert_eq!((h.air_c(25.0), h.air_c(40.0), h.air_c(10.0)), (25.0, 25.0, 10.0));
    }

    /// The coolant is soon warm again; the injectors are none the hotter for that.
    #[test]
    fn injectors_do_not_follow_the_coolant() {
        let h = started(66.0, 80.0);
        assert_eq!(h.injector_c(25.0, 80.0), h.injector_c(25.0, 90.0));
    }

    /// The restart fails, or the engine is shut off again at once: what was hot still is, and no hotter for it.
    #[test]
    fn a_second_start_knows_what_the_first_did() {
        let mut h = started(70.0, 90.0);
        let before = (h.air_c(70.0), h.injector_c(25.0, 90.0));
        assert_eq!(h.kept(), None);
        h.on_stop(70.0, 90.0, Some(2000));
        assert!(h.kept().is_some());
        h.on_start(70.0, 90.0, Some(2000));
        assert!(near(h.air_c(70.0), before.0) && near(h.injector_c(25.0, 90.0), before.1));
        // and after a night, nothing is left of it
        h.on_stop(70.0, 90.0, Some(2000));
        h.on_start(20.0, 20.0, Some(40_000));
        assert_eq!((h.air_c(20.0), h.flow(20.0, 20.0)), (20.0, 1.0));
    }

    /// Never shut off before, stood overnight, or a colder day.
    #[test]
    fn corrects_nothing_without_a_reason() {
        let mut new = Heat::new(cal(), None);
        new.on_start(70.0, 90.0, Some(5000));
        for h in [new, started(35.0, 35.0)] { assert_eq!((h.air_c(40.0), h.flow(40.0, 90.0)), (40.0, 1.0)); }
        let colder = started(5.0, 90.0);
        assert_eq!(colder.air_c(5.0), 5.0);
    }

    #[test]
    fn refuses_settings_that_make_no_sense() {
        assert!(cal().check().is_ok());
        for c in [HeatCal { coolant_share: 1.2, ..cal() }, HeatCal { injector_pace: 0.0, ..cal() }, HeatCal { injector_stand_s: 0.0, ..cal() }, HeatCal { return_s: Some(0.0), ..cal() }, HeatCal { sensor_air_g: f32::NAN, ..cal() },
            HeatCal { injector_fuel_g: 0.0, ..cal() }, HeatCal { flow: Curve { y: [0.0; 6], ..cal().flow }, ..cal() }] { assert!(c.check().is_err(), "{c:?}"); }
    }
}
