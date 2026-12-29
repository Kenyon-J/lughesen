//! Fuel on the intake port walls, one estimate per cylinder: what sticks from each injection, what evaporates into the next
//! charge, and so how much to inject to get a wanted mass into the cylinder. The inverse of the two-parameter film model of
//! Aquino (SAE 810494). Design: docs/firmware/2026-12-29-fuel-film-design.md.
use crate::{scheduler::MAX_CYLINDERS, table::Curve};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilmCal {
    /// Share of an injection that sticks to the wall, by wall temperature (degC). 0 everywhere: no compensation.
    pub stick: Curve<8>,
    /// Time constant of its evaporation, s.
    pub dry_s: Curve<8>,
    /// Most of a charge's fuel the wall is trusted to supply, 0..1. A warm wall dries within a few cycles, so an estimate
    /// that is off soon leaves the cylinder lean; a cold one really does supply everything for a while.
    pub most_from_wall: Curve<8>,
    /// The wall starts at coolant temperature and climbs this far above it while the engine runs, with this time constant.
    pub rise_c: f32,
    pub rise_s: f32,
}

impl FilmCal {
    pub fn usable(&self) -> bool {
        self.stick.valid(0.0, 0.97) && self.dry_s.valid(0.01, 100.0) && self.most_from_wall.valid(0.0, 1.0) && self.rise_c.is_finite() && self.rise_s > 0.0
    }
}

/// Largest share assumed to stay on the wall until its own charge is drawn: bounds the first injections.
const MAX_STUCK: f32 = 0.9;

pub struct Film {
    cal: FilmCal,
    wall_mg: [f32; MAX_CYLINDERS],
    rise_c: f32,
    stick: f32,
    dry_s: f32,
    most: f32,
}

impl Film {
    pub fn new(cal: FilmCal) -> Self { Film { cal, wall_mg: [0.0; MAX_CYLINDERS], rise_c: 0.0, stick: 0.0, dry_s: 1.0, most: 1.0 } }

    /// Every millisecond, engine running or not.
    pub fn on_tick(&mut self, clt_c: f32, running: bool) {
        let c = &self.cal;
        self.rise_c += (if running { c.rise_c } else { 0.0 } - self.rise_c) * 1e-3 / c.rise_s;
        let wall = clt_c + self.rise_c;
        (self.stick, self.dry_s, self.most) = (c.stick.at(wall), c.dry_s.at(wall), c.most_from_wall.at(wall));
        let keep = 1.0 - 1e-3 / self.dry_s;
        for m in &mut self.wall_mg { *m *= keep; }
    }

    /// An injection of `mg` into cylinder `i` was made.
    pub fn injected(&mut self, i: usize, mg: f32) {
        if let Some(m) = self.wall_mg.get_mut(i) { *m += self.stick * mg; }
    }

    /// What to inject so that `want_mg` is in the charge. `cycle_s`: one engine cycle; `lead`: the share of it from the
    /// injection to intake valve closing.
    pub fn compensate(&self, i: usize, want_mg: f32, cycle_s: f32, lead: f32) -> f32 {
        let cycles = (cycle_s / self.dry_s).min(4.0);
        let from_wall = self.from_wall(i, cycle_s, lead).min(self.most * want_mg);
        let stuck = (self.stick * libm::expf(-lead * cycles)).min(MAX_STUCK);
        ((want_mg - from_wall) / (1.0 - stuck)).max(0.0)
    }

    /// What the wall gives the next charge of cylinder `i`: evaporated between the last intake valve closing and the next.
    pub fn from_wall(&self, i: usize, cycle_s: f32, lead: f32) -> f32 {
        let cycles = (cycle_s / self.dry_s).min(4.0);
        self.wall_mg(i) * (libm::expf((1.0 - lead) * cycles) - libm::expf(-lead * cycles))
    }

    pub fn wall_mg(&self, i: usize) -> f32 { self.wall_mg.get(i).copied().unwrap_or(0.0) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cal() -> FilmCal {
        FilmCal { stick: Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [0.9, 0.8, 0.7, 0.6, 0.5, 0.45, 0.4, 0.4] },
            dry_s: Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [5.0, 2.5, 1.2, 0.8, 0.5, 0.3, 0.3, 0.3] },
            most_from_wall: Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [1.0; 8] }, rise_c: 25.0, rise_s: 20.0 }
    }

    /// Against a port that behaves as the model says: the charge gets what was asked for from the first injection, through a
    /// step in demand, at any temperature and speed.
    #[test]
    fn the_charge_gets_what_was_asked_for() {
        for clt in [5.0, 20.0, 85.0] {
            for cycle_ms in [20usize, 160, 600] {
                let (lead, mut f, mut worst) = (0.4f32, Film::new(cal()), 0f32);
                let (mut wall, mut vapour) = (0f32, 0f32);
                let mut want = 20.0;
                for ms in 0..cycle_ms * 60 {
                    f.on_tick(clt, true);
                    let gone = wall * (1.0 - libm::expf(-1e-3 / f.dry_s));
                    (wall, vapour) = (wall - gone, vapour + gone);
                    if ms % cycle_ms == 0 {
                        want = if ms / cycle_ms < 30 { 20.0 } else { 45.0 };
                        let m = f.compensate(0, want, cycle_ms as f32 * 1e-3, lead);
                        f.injected(0, m);
                        (wall, vapour) = (wall + f.stick * m, vapour + (1.0 - f.stick) * m);
                    }
                    if ms % cycle_ms == (cycle_ms as f32 * lead) as usize {
                        worst = worst.max((vapour / want - 1.0).abs());
                        vapour = 0.0;
                    }
                }
                assert!(worst < 0.03, "{clt} degC, {cycle_ms} ms: {worst}");
            }
        }
    }

    #[test]
    fn a_fuel_cut_lets_the_wall_dry() {
        let mut f = Film::new(cal());
        f.on_tick(85.0, false);
        f.injected(2, 100.0);
        assert!(f.compensate(2, 10.0, 0.1, 0.4) < f.compensate(0, 10.0, 0.1, 0.4));
        for _ in 0..5000 { f.on_tick(85.0, false); }
        assert!(f.wall_mg(2) < 0.01);
    }
}
