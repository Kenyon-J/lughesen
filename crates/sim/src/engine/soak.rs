//! A hot engine that has stood with the key off. With no air, fuel or coolant moving, its heat creeps into the injectors, the
//! intake manifold and the air sensor. After the restart the fuel boils in the injectors, so less of it gets through, and the
//! air sensor speaks of air that is not there. Numbers and sources: docs/bench/2026-12-30-heat-soak-design.md.
use crate::range::{Picker, Range};
use serde::{Deserialize, Serialize};

/// `[engine] soak`: the engine the profile starts with, coolant and air as given there, has stood this long since it was shut off.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Stood {
    pub minutes: f64,
    /// The firmware still knows how things were when the engine was shut off.
    #[serde(default = "yes")]
    pub remembered: bool,
    /// And its clock ran on.
    #[serde(default = "yes")]
    pub clock: bool,
}

fn yes() -> bool { true }

/// Engine file `[soak]`.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct SoakSpec {
    /// Time constants of standing, minutes: injectors, and sensor and manifold, towards the coolant; the coolant towards the air.
    pub injector_min: Range,
    pub sensor_min: Range,
    pub coolant_min: Range,
    /// Heat an injector holds with the fuel beside it, J/K.
    pub injector_j_k: Range,
    /// Reid vapour pressure of the fuel: summer to winter petrol.
    pub rvp_kpa: Range,
    /// How much of the loss by boiling, as it would be with time to reach equilibrium, comes about in an injector.
    pub boils: Range,
    /// The air sensor's surroundings, from the air's temperature (0) to the coolant's (1): the manifold, or a pipe under the bonnet.
    pub sensor_share: Range,
    /// With a return line the pump's flow cools the injectors, all but a third of the way in this time, s.
    pub return_s: Range,
}

impl Default for SoakSpec {
    fn default() -> Self {
        SoakSpec {
            injector_min: Range { min: 30.0, typ: 20.0, max: 12.0 },
            sensor_min: Range { min: 14.0, typ: 9.0, max: 6.0 },
            coolant_min: Range { min: 90.0, typ: 120.0, max: 180.0 },
            injector_j_k: Range { min: 200.0, typ: 300.0, max: 400.0 },
            rvp_kpa: Range { min: 45.0, typ: 60.0, max: 90.0 },
            boils: Range { min: 0.3, typ: 0.5, max: 0.8 },
            sensor_share: Range { min: 0.5, typ: 1.0, max: 1.0 },
            return_s: Range { min: 15.0, typ: 30.0, max: 60.0 },
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SoakParams { injector_min: f64, sensor_min: f64, coolant_min: f64, injector_j_k: f64, rvp_kpa: f64, boils: f64, sensor_share: f64, pub return_s: f64 }

impl SoakSpec {
    /// What a tuner would find with typical parts and petrol.
    pub fn typical(&self) -> SoakParams {
        SoakParams { injector_min: self.injector_min.typ, sensor_min: self.sensor_min.typ, coolant_min: self.coolant_min.typ,
            injector_j_k: self.injector_j_k.typ, rvp_kpa: self.rvp_kpa.typ, boils: self.boils.typ, sensor_share: self.sensor_share.typ, return_s: self.return_s.typ }
    }

    pub fn resolve(&self, p: &mut Picker) -> SoakParams {
        SoakParams { injector_min: p.pick_pos("engine.soak.injector_min", &self.injector_min), sensor_min: p.pick_pos("engine.soak.sensor_min", &self.sensor_min),
            coolant_min: p.pick_pos("engine.soak.coolant_min", &self.coolant_min), injector_j_k: p.pick_pos("engine.soak.injector_j_k", &self.injector_j_k),
            rvp_kpa: p.pick_pos("engine.soak.rvp_kpa", &self.rvp_kpa), boils: p.pick("engine.soak.boils", &self.boils).max(0.0),
            sensor_share: p.pick("engine.soak.sensor_share", &self.sensor_share), return_s: p.pick_pos("engine.soak.return_s", &self.return_s) }
    }
}

/// Coolant's share in the temperature of a running engine's injectors; the rest is the air's. US 6,877,486.
pub const COOLANT_SHARE: f64 = 0.36;
/// Petrol, J per g and K; idle fuel of the whole engine, g/s, at which that share holds.
const FUEL_J_G_K: f64 = 2.2;
const IDLE_FUEL_G_S: f64 = 0.5;
/// Estimates: the manifold's heat above its usual, the share of it that air takes on at next to no flow, the flow at which that
/// halves, and how fast the sensor follows the air at 5 g/s.
const MANIFOLD_J_K: f64 = 4000.0;
const WARMS_AIR: f64 = 0.3;
const WARMS_HALF_G_S: f64 = 10.0;
const SENSOR_S: f64 = 60.0;
/// The coolant of a running engine is back at its usual temperature with this time constant.
const COOLANT_S: f64 = 120.0;

/// Vapour pressure of petrol, kPa: EPA AP-42, section 7.1, with a distillation slope of 3.
fn vapour_kpa(t_c: f64, rvp_kpa: f64) -> f64 {
    let (s, r) = (3f64.sqrt(), (rvp_kpa / 6.895).ln());
    let (a, b) = (15.64 - 1.854 * s - (0.8742 - 0.3280 * s) * r, 8742.0 - 1042.0 * s - (1049.0 - 179.4 * s) * r);
    (a - b / ((t_c + 273.15) * 1.8)).exp() * 6.895
}

impl SoakParams {
    /// Injectors warm this many times as fast as the air sensor while the engine stands.
    pub fn injector_pace(&self) -> f64 { self.sensor_min / self.injector_min }

    /// Standing, the injectors come all but a third of the way to the coolant's temperature in this time.
    pub fn injector_stand_s(&self) -> f64 { self.injector_min * 60.0 }

    /// Fuel, g, in which the injectors of an idling engine lose all but a third of their extra heat.
    pub fn injector_fuel_g(&self) -> f64 { self.injector_j_k * (1.0 - COOLANT_SHARE) / FUEL_J_G_K }

    /// Fuel through an injector, against cold fuel. A liquid that boils on its way out flows as if it went no lower than its
    /// vapour pressure, given the time; and warm fuel is thinner.
    pub fn passes(&self, t_c: f64, across_bar: f64, p_man: f64) -> f64 {
        let (inlet, vapour) = (p_man / 1e3 + across_bar * 100.0, vapour_kpa(t_c, self.rvp_kpa));
        let boiling = ((inlet - vapour).max(0.0) / (across_bar * 100.0)).min(1.0).sqrt();
        (1.0 - 0.00115 * (t_c - 15.0)).sqrt() * (1.0 - self.boils * (1.0 - boiling))
    }
}

/// Air, g, in which the sensor loses all but a third of its extra heat.
pub const SENSOR_AIR_G: f64 = SENSOR_S * 5.0;

/// Temperatures after a stand, and how they go back to normal.
#[derive(Clone, Debug)]
pub struct Soak {
    p: SoakParams,
    pub coolant_c: f64,
    pub injector_c: f64,
    /// What the air sensor is at.
    pub sensor_c: f64,
    /// The manifold above its usual temperature, K.
    pub manifold_k: f64,
    /// Injectors of the same engine that has not stood.
    usual_c: f64,
    returns: bool,
}

impl Soak {
    /// `returns`: the fuel system has a return line.
    pub fn after(p: SoakParams, stood: Stood, coolant_c: f64, air_c: f64, returns: bool) -> Soak {
        let left = |tau: f64| (-stood.minutes / tau).exp();
        let usual_c = air_c + COOLANT_SHARE * (coolant_c - air_c);
        let now = air_c + (coolant_c - air_c) * left(p.coolant_min);
        let follow = |from: f64, tau: f64| now - (now - from) * left(tau);
        let manifold_k = follow(air_c, p.sensor_min) - air_c;
        let sensor_c = air_c + p.sensor_share * manifold_k;
        Soak { coolant_c: now, injector_c: follow(usual_c, p.injector_min), sensor_c, manifold_k, usual_c, returns, p }
    }

    /// The engine turns, and draws this much air. Coolant and air as the profile has them.
    pub fn run(&mut self, dt: f64, air_g_s: f64, coolant_c: f64, air_c: f64) {
        self.coolant_c += (coolant_c - self.coolant_c) * (dt / COOLANT_S).min(1.0);
        let by_fuel = air_g_s / 14.7 * FUEL_J_G_K;
        let by_engine = IDLE_FUEL_G_S * FUEL_J_G_K * COOLANT_SHARE / (1.0 - COOLANT_SHARE);
        self.injector_c += (by_engine * (self.coolant_c - self.injector_c) + by_fuel * (air_c - self.injector_c)) * dt / self.p.injector_j_k;
        if self.returns { self.injector_c += (self.usual_c - self.injector_c) * (dt / self.p.return_s).min(1.0); }
        self.sensor_c += (air_c - self.sensor_c) * (dt / SENSOR_S * air_g_s / 5.0).min(1.0);
        self.manifold_k -= self.warms_air(air_g_s) * air_g_s * dt / MANIFOLD_J_K;
    }

    /// How much warmer than usual the charge gets on its way, K.
    pub fn warms_air(&self, air_g_s: f64) -> f64 { self.manifold_k * WARMS_AIR / (1.0 + air_g_s / WARMS_HALF_G_S) }

    /// Fuel through an injector, against what the same pulse usually gives.
    pub fn flow(&self, across_bar: f64, p_man: f64) -> f64 {
        self.p.passes(self.injector_c, across_bar, p_man) / self.p.passes(self.usual_c, across_bar, p_man)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn typ() -> SoakParams { SoakSpec::default().typical() }
    fn stood(minutes: f64) -> Soak { Soak::after(typ(), Stood { minutes, remembered: true, clock: true }, 90.0, 25.0, false) }

    /// The Reid test is at 37.8 degC; petrol at 4 bar absolute boils a little above 100.
    #[test]
    fn petrol_boils_where_it_should() {
        for rvp in [45.0, 60.0, 90.0] { assert!((vapour_kpa(37.8, rvp) / rvp - 1.0).abs() < 0.08, "{rvp}"); }
        assert!(vapour_kpa(105.0, 60.0) < 401.0 && vapour_kpa(115.0, 60.0) > 401.0);
    }

    /// Published: an air sensor 40 to 50 K above the air after ten minutes.
    #[test]
    fn the_sensor_warms_first_and_the_injectors_most_after_half_an_hour() {
        assert!((38.0..50.0).contains(&(stood(10.0).sensor_c - 25.0)), "{:?}", stood(10.0));
        let t = |m| stood(m).injector_c;
        assert!((t(0.0) - 48.4).abs() < 0.1 && t(10.0) > 60.0 && t(30.0) > t(10.0) && t(600.0) < 30.0);
    }

    #[test]
    fn a_hot_injector_gives_less_and_one_that_has_not_stood_the_same() {
        let flow = |m| stood(m).flow(3.6, 40e3);
        assert!((flow(0.0) - 1.0).abs() < 1e-9);
        assert!((0.75..0.95).contains(&flow(30.0)), "{}", flow(30.0));
        // winter petrol on a hot day; published: lambda beyond 1.5
        let p = SoakParams { injector_min: 12.0, coolant_min: 180.0, rvp_kpa: 90.0, boils: 0.8, ..typ() };
        let lean = 1.0 / Soak::after(p, Stood { minutes: 30.0, remembered: true, clock: true }, 95.0, 40.0, false).flow(3.6, 40e3);
        assert!((1.4..1.9).contains(&lean), "{lean}");
    }

    /// Published: lean for several minutes.
    #[test]
    fn an_idling_engine_is_back_to_normal_after_some_minutes() {
        let mut s = stood(30.0);
        for _ in 0..60 { s.run(1.0, 7.35, 90.0, 25.0); }
        assert!(s.flow(3.6, 40e3) < 0.97, "not yet: {s:?}");
        let warmed = s.warms_air(7.35);
        for _ in 0..1200 { s.run(1.0, 7.35, 90.0, 25.0); }
        assert!((s.injector_c - s.usual_c).abs() < 1.5 && (s.sensor_c - 25.0).abs() < 0.1, "{s:?}");
        assert!(warmed > 5.0 && s.warms_air(7.35) < 0.8 * warmed, "the manifold gives its heat away: {warmed}");
    }
}
