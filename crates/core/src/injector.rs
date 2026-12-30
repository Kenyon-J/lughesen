//! The injector: how long to open it for a mass of fuel. Short pulses flow more than their share, so open time is a curve.
//! Design: docs/firmware/2026-12-30-injector-design.md.
use crate::table::{Curve, Table};
use lughesen_cal::{choice, settings};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FuelPressure {
    #[default]
    /// Regulator referenced to the manifold: constant pressure across the injector.
    ManifoldReferenced,
    /// Constant above atmosphere: the pressure across the injector rises with vacuum.
    Fixed,
}

choice!(FuelPressure { ManifoldReferenced = "above the manifold's", Fixed = "above the air's" });

settings! {
    /// The injectors, by their data sheet or a flow bench.
    pub struct Injector in "injector." on Injectors {
        /// Pressure across the injector at which it was measured.
        pub ref_bar: f32 ["bar", 0.5..=20.0; setup],
        /// Rail pressure: above the manifold or above atmosphere, by `pressure`.
        pub rail_bar: f32 ["bar", 0.5..=20.0; setup],
        /// What the regulator keeps the rail pressure constant to.
        pub pressure: FuelPressure ["", 0.0..=1.0; setup],
        /// Open time beyond the dead time, by fuel, at `ref_bar`. From 0 at 0.
        pub open_ms: Curve<6> ["ms", 0.0..=100.0, by "mg"; setup],
        /// Flow beyond the end of that curve, at `ref_bar`.
        pub flow_mg_ms: f32 ["mg/ms", 0.1..=200.0; setup],
        /// Dead time by battery voltage and by the pressure across the injector.
        pub dead_ms: Table<8, 4> ["ms", 0.0..=20.0, by "V", "bar"; setup],
        /// Shortest open time asked for. Shorter pulses vary too much from one to the next.
        pub shortest_ms: f32 ["ms", 0.0..=5.0; expert],
        /// Longest pulse, as a share of the engine cycle: the injector must have time to close.
        pub max_duty: f32 ["share", 0.05..=0.95; expert],
    }
    rules(s) {
        (s.open_ms.x[0], s.open_ms.y[0]) == (0.0, 0.0) => "injector.open_ms" is "does not begin at 0",
        s.open_ms.y.windows(2).all(|w| w[0] < w[1]) => "injector.open_ms" is "does not rise",
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulse {
    /// Dead time included. 0: no injection.
    pub ms: f32,
    /// What it gives.
    pub fuel_mg: f32,
    pub held: Held,
}

/// Whether a pulse is as long as was asked for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Held { #[default] No, Shortest, Longest }

impl Injector {
    /// Pressure across the injector, bar.
    pub fn across_bar(&self, map_kpa: f32, baro_kpa: f32) -> f32 {
        match self.pressure {
            FuelPressure::ManifoldReferenced => self.rail_bar,
            FuelPressure::Fixed => (self.rail_bar + (baro_kpa - map_kpa) / 100.0).max(0.1),
        }
    }

    /// The pulse for this much fuel, or the nearest there is: the shortest, the longest, or none.
    pub fn pulse(&self, fuel_mg: f32, across_bar: f32, battery_v: f32, cycle_s: f32) -> Pulse {
        let more_flow = self.more_flow(across_bar);
        let open = self.open_for(fuel_mg / more_flow);
        // not a number asks for nothing either
        if fuel_mg.is_nan() || fuel_mg <= 0.0 || open < 0.5 * self.shortest_ms { return Pulse::default(); }
        let dead = self.dead_ms.at(battery_v, across_bar);
        let longest = self.max_duty * cycle_s * 1e3 - dead;
        // too fast, or too little battery, to open and close at all
        if longest < self.shortest_ms { return Pulse::default(); }
        let held = if open < self.shortest_ms { Held::Shortest } else if open > longest { Held::Longest } else { Held::No };
        let open = open.clamp(self.shortest_ms, longest);
        Pulse { held, ms: dead + open, fuel_mg: self.fuel_in(open) * more_flow }
    }

    /// Flow against that at the reference pressure.
    fn more_flow(&self, across_bar: f32) -> f32 { libm::sqrtf(across_bar / self.ref_bar) }

    /// Open time for this much fuel, at the reference pressure.
    fn open_for(&self, mg: f32) -> f32 {
        let end = self.open_ms.x[self.open_ms.x.len() - 1];
        self.open_ms.at(mg) + (mg - end).max(0.0) / self.flow_mg_ms
    }

    /// The reverse: fuel in this much open time, at the reference pressure.
    fn fuel_in(&self, open_ms: f32) -> f32 {
        let c = &self.open_ms;
        Curve { x: c.y, y: c.x }.at(open_ms) + (open_ms - c.y[c.y.len() - 1]).max(0.0) * self.flow_mg_ms
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use lughesen_cal::Group;

    /// Ford's M-9593-M39, from its data sheet: 6.145 mg/ms up to 6.922 mg, 5.050 beyond; at least 0.696 ms.
    fn m39() -> Injector {
        let (low, high, corner) = (6.145, 5.050, 6.922);
        let mg = [0.0, 2.0, 4.0, corner, 15.0, 30.0];
        Injector { ref_bar: 2.7, rail_bar: 3.0, pressure: FuelPressure::Fixed, flow_mg_ms: high,
            open_ms: Curve { x: mg, y: mg.map(|m: f32| m.min(corner) / low + (m - corner).max(0.0) / high) },
            dead_ms: Table { x: [6.0, 8.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0], y: [1.38, 2.7, 3.45, 4.14],
                z: [0.715, 1.0, 1.0595, 1.1518].map(|k| [4.413, 2.303, 1.579, 1.351, 1.177, 1.037, 0.904, 0.821].map(|v| k * v)) },
            shortest_ms: 0.696, max_duty: 0.75 }
    }

    fn close(a: f32, b: f32) { assert!((a / b - 1.0).abs() < 1e-3, "{a} against {b}"); }

    #[test]
    fn small_and_large_injections_each_get_their_slope() {
        let i = m39();
        for (mg, open) in [(5.0, 5.0 / 6.145), (20.0, 6.922 / 6.145 + (20.0 - 6.922) / 5.05), (60.0, 6.922 / 6.145 + (60.0 - 6.922) / 5.05)] {
            let p = i.pulse(mg, 2.7, 14.0, 0.12);
            close(p.ms, open + 0.904);
            close(p.fuel_mg, mg);
        }
    }

    #[test]
    fn flow_goes_with_the_root_of_the_pressure_across_the_injector() {
        let i = m39();
        close(i.across_bar(30.0, 100.0), 3.7);
        close(Injector { pressure: FuelPressure::ManifoldReferenced, ..i }.across_bar(30.0, 100.0), 3.0);
        assert!(i.across_bar(900.0, 100.0) > 0.0, "never backwards");
        let root = (4.14f32 / 2.7).sqrt();
        // twice the slope's corner is still twice the corner
        close(i.pulse(5.0 * root, 4.14, 14.0, 0.12).ms, 5.0 / 6.145 + 0.904 * 1.1518);
        close(i.pulse(20.0 * root, 4.14, 14.0, 0.12).ms, 6.922 / 6.145 + 13.078 / 5.05 + 0.904 * 1.1518);
    }

    #[test]
    fn a_weak_battery_opens_it_later() {
        let i = m39();
        close(i.pulse(5.0, 2.7, 10.0, 0.12).ms - i.pulse(5.0, 2.7, 14.0, 0.12).ms, 1.579 - 0.904);
    }

    /// And the fuel it says it gives is what it gives: the port walls' account depends on it.
    #[test]
    fn what_it_cannot_give_it_comes_nearest_to() {
        let i = m39();
        let least = 0.696 * 6.145;
        assert_eq!(i.pulse(0.45 * least, 2.7, 14.0, 0.12), Pulse::default(), "nothing is nearer");
        let p = i.pulse(0.55 * least, 2.7, 14.0, 0.12);
        close(p.ms, 0.696 + 0.904);
        close(p.fuel_mg, least);
        let p = i.pulse(500.0, 2.7, 14.0, 0.02);
        close(p.ms, 15.0);
        close(p.fuel_mg, 6.922 + (15.0 - 0.904 - 6.922 / 6.145) * 5.05);
        for nothing in [0.0, -3.0, f32::NAN] { assert_eq!(i.pulse(nothing, 2.7, 14.0, 0.02), Pulse::default()); }
    }

    #[test]
    fn refuses_what_cannot_be_an_injector() {
        let i = m39();
        assert!(i.check().is_ok());
        let bad: [fn(&mut Injector); 9] = [|i| i.flow_mg_ms = 0.0, |i| i.ref_bar = 0.0, |i| i.rail_bar = f32::NAN, |i| i.shortest_ms = -0.1, |i| i.max_duty = 1.0,
            |i| i.open_ms.y[0] = 0.1, |i| i.open_ms.y[3] = i.open_ms.y[2], |i| i.open_ms.x[1] = 0.0, |i| i.dead_ms.z[0][0] = -1.0];
        for (n, f) in bad.into_iter().enumerate() { let mut b = i; f(&mut b); assert!(b.check().is_err(), "number {n}"); }
    }

    /// Never longer than its share of the cycle, however short that leaves it: an injector that cannot close would pour.
    #[test]
    fn no_pulse_outlasts_its_share_of_the_cycle() {
        let i = m39();
        for ms in 1..60 {
            let cycle_s = ms as f32 * 1e-3;
            let p = i.pulse(30.0, 3.0, 8.0, cycle_s);
            assert!(p.ms <= i.max_duty * cycle_s * 1e3 + 1e-4, "{} ms of {ms}", p.ms);
        }
        assert_eq!(i.pulse(30.0, 3.0, 8.0, 2e-3), Pulse::default());
    }
}
