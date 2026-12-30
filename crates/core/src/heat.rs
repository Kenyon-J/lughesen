//! Heat that has crept where it does not belong while a hot engine stood: into the air sensor, which then speaks of air that is not
//! there, and into the injectors, where the fuel boils and less of it gets through.
//! Design: docs/firmware/2026-12-30-hot-restart-design.md.
use crate::table::Curve;

/// What to remember when the engine is shut off.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AtShutOff {
    pub air_c: f32,
    /// What the air sensor read. After a hot restart that is more than the air's temperature, for a while.
    pub sensor_c: f32,
    pub injector_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeatCal {
    /// With the coolant colder than this at a start, whatever heat there was has gone.
    pub hot_from_c: f32,
    /// Injectors of a running engine are this far from the air's temperature towards the coolant's.
    pub coolant_share: f32,
    /// How fast the injectors take on heat as the engine stands, against the air sensor.
    pub injector_pace: f32,
    /// Air that must pass to take away all but a third of the sensor's extra heat, and fuel for the injectors', g.
    pub sensor_air_g: f32,
    pub injector_fuel_g: f32,
    /// Fuel through an injector by its temperature, against cold.
    pub flow: Curve<6>,
}

impl HeatCal {
    pub fn usable(&self) -> bool {
        (0.0..=1.0).contains(&self.coolant_share) && self.hot_from_c.is_finite() && self.flow.valid(0.2, 1.2)
            && [self.injector_pace, self.sensor_air_g, self.injector_fuel_g].iter().all(|v| v.is_finite() && *v > 0.0)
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
    pub fn on_stop(&mut self, sensor_c: f32, clt_c: f32) {
        let air_c = self.air_c(sensor_c);
        self.kept = Some(AtShutOff { air_c, sensor_c, injector_c: self.injector_c(air_c, clt_c) });
    }

    /// None while the engine turns.
    pub fn kept(&self) -> Option<AtShutOff> { self.kept }

    /// The engine begins to turn. The sensor has gone some of the way to the coolant's temperature; the injectors have gone
    /// less of theirs in the same time, whatever time that was.
    pub fn on_start(&mut self, sensor_c: f32, clt_c: f32) {
        let kept = self.kept.take().filter(|_| clt_c > self.cal.hot_from_c);
        (self.sensor_k, self.injector_c) = (0.0, None);
        let Some(kept) = kept else { return };
        let way = ((sensor_c - kept.sensor_c) / (clt_c - kept.sensor_c).max(1.0)).clamp(0.0, 1.0);
        (self.sensor_k, self.was_c) = ((sensor_c - kept.air_c).max(0.0), kept.air_c);
        self.injector_c = Some(clt_c - (clt_c - kept.injector_c) * libm::powf(1.0 - way, self.cal.injector_pace));
    }

    /// So much air has passed the sensor, g.
    pub fn on_air(&mut self, g: f32) { self.sensor_k *= (1.0 - g / self.cal.sensor_air_g).max(0.0); }

    /// So much fuel has passed the injectors, g, all of them together.
    pub fn on_fuel(&mut self, g: f32, air_c: f32, clt_c: f32) {
        let (usual, share) = (self.usual_c(air_c, clt_c), (g / self.cal.injector_fuel_g).min(1.0));
        if let Some(t) = &mut self.injector_c { *t += (usual - *t) * share; }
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

    pub fn cal() -> HeatCal {
        HeatCal { hot_from_c: 60.0, coolant_share: 0.36, injector_pace: 0.45, sensor_air_g: 300.0, injector_fuel_g: 90.0,
            flow: Curve { x: [20.0, 50.0, 65.0, 80.0, 95.0, 110.0], y: [1.0, 0.95, 0.9, 0.85, 0.75, 0.6] } }
    }
    const KEPT: AtShutOff = AtShutOff { air_c: 25.0, sensor_c: 25.0, injector_c: 48.4 };
    fn started(sensor_c: f32, clt_c: f32) -> Heat { let mut h = Heat::new(cal(), Some(KEPT)); h.on_start(sensor_c, clt_c); h }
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
        h.on_stop(70.0, 90.0);
        assert!(h.kept().is_some());
        h.on_start(70.0, 90.0);
        assert!(near(h.air_c(70.0), before.0) && near(h.injector_c(25.0, 90.0), before.1));
        // and after a night, nothing is left of it
        h.on_stop(70.0, 90.0);
        h.on_start(20.0, 20.0);
        assert_eq!((h.air_c(20.0), h.flow(20.0, 20.0)), (20.0, 1.0));
    }

    /// Never shut off before, stood overnight, or a colder day.
    #[test]
    fn corrects_nothing_without_a_reason() {
        let mut new = Heat::new(cal(), None);
        new.on_start(70.0, 90.0);
        for h in [new, started(35.0, 35.0)] { assert_eq!((h.air_c(40.0), h.flow(40.0, 90.0)), (40.0, 1.0)); }
        let colder = started(5.0, 90.0);
        assert_eq!(colder.air_c(5.0), 5.0);
    }

    #[test]
    fn refuses_settings_that_make_no_sense() {
        assert!(cal().usable());
        for c in [HeatCal { coolant_share: 1.2, ..cal() }, HeatCal { injector_pace: 0.0, ..cal() }, HeatCal { sensor_air_g: f32::NAN, ..cal() },
            HeatCal { injector_fuel_g: 0.0, ..cal() }, HeatCal { flow: Curve { y: [0.0; 6], ..cal().flow }, ..cal() }] { assert!(!c.usable(), "{c:?}"); }
    }
}
