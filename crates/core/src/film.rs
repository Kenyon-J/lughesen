//! Fuel on the intake port walls, one estimate per cylinder: what sticks from each injection, what evaporates into the next
//! charge, and so how much to inject to get a wanted mass into the cylinder. The inverse of the two-parameter film model of
//! Aquino (SAE 810494). Design: docs/firmware/2026-12-29-fuel-film-design.md.
use crate::{scheduler::MAX_CYLINDERS, table::Curve};
use lughesen_cal::settings;

settings! {
    /// Fuel for the port walls: what sticks to them is added, what they give is left out. Off: every injection is taken to reach
    /// its cylinder whole.
    pub struct FilmCal in "film." on PortWalls {
        /// Share of an injection that sticks to the wall, by wall temperature.
        pub stick: Curve<8> ["share", 0.0..=0.97, by "°C"; expert],
        /// Time constant of its evaporation, by wall temperature.
        pub dry_s: Curve<8> ["s", 0.01..=100.0, by "°C"; expert],
        /// The walls may dry this many times faster than `dry_s` says, by wall temperature. Even then a charge gets no leaner than
        /// `leanest`, unless that breaks the limit below. Little doubt for a cold wall: most of what is added in doubt sticks, and
        /// keeps it wet.
        pub may_dry_faster: Curve<8> ["x", 1.0..=20.0, by "°C"; expert],
        /// In doubt a charge gets no leaner than this.
        pub leanest: f32 ["λ", 1.0..=1.5; expert],
        /// That doubt never makes a charge richer than this, should the wall give all that was expected.
        pub richest: f32 ["λ", 0.6..=1.0; expert],
        /// The wall starts at coolant temperature and climbs this far above it while the engine runs.
        pub rise_c: f32 ["°C", 0.0..=150.0; expert],
        /// In this time it climbs all but a third of that.
        pub rise_s: f32 ["s", 0.1..=3600.0; expert],
    }
}

/// Largest share assumed to stay on the wall until its own charge is drawn: bounds the first injections.
const MAX_STUCK: f32 = 0.9;

/// Cycles longer than this many drying times count as this long: such a wall is dry, and the exponentials stay in range.
const MOST_DRYING: f32 = 20.0;

/// What the walls hold, should they dry with this time constant.
struct Walls { mg: [f32; MAX_CYLINDERS], dry_s: f32 }

impl Walls {
    fn new() -> Self { Walls { mg: [0.0; MAX_CYLINDERS], dry_s: 1.0 } }

    fn on_tick(&mut self, dry_s: f32) {
        self.dry_s = dry_s;
        let keep = (1.0 - 1e-3 / dry_s).max(0.0);
        for m in &mut self.mg { *m *= keep; }
    }

    /// Evaporated between the last intake valve closing and the next.
    fn give(&self, i: usize, cycle_s: f32, lead: f32) -> f32 {
        let cycles = (cycle_s / self.dry_s).min(MOST_DRYING);
        self.mg.get(i).map_or(0.0, |m| m * (libm::expf((1.0 - lead) * cycles) - libm::expf(-lead * cycles)))
    }

    /// What to inject for this much in the charge. Negative when the wall gives more than that.
    fn need(&self, i: usize, charge_mg: f32, stick: f32, cycle_s: f32, lead: f32) -> f32 {
        let stuck = (stick * libm::expf(-lead * (cycle_s / self.dry_s).min(MOST_DRYING))).min(MAX_STUCK);
        (charge_mg - self.give(i, cycle_s, lead)) / (1.0 - stuck)
    }
}

pub struct Film {
    cal: FilmCal,
    /// As the calibration says.
    expected: Walls,
    /// The same injections, on walls that dry `may_dry_faster`. In steady running both give back what they take, so the doubt
    /// between them matters only after a change.
    fast: Walls,
    rise_c: f32,
    stick: f32,
}

impl Film {
    pub fn new(cal: FilmCal) -> Self { Film { cal, expected: Walls::new(), fast: Walls::new(), rise_c: 0.0, stick: 0.0 } }

    /// Every millisecond, engine running or not.
    pub fn on_tick(&mut self, clt_c: f32, running: bool) {
        let c = &self.cal;
        self.rise_c += (if running { c.rise_c } else { 0.0 } - self.rise_c) * 1e-3 / c.rise_s;
        let wall_c = clt_c + self.rise_c;
        self.stick = c.stick.at(wall_c);
        self.expected.on_tick(c.dry_s.at(wall_c));
        self.fast.on_tick(c.dry_s.at(wall_c) / c.may_dry_faster.at(wall_c));
    }

    /// An injection of `mg` into cylinder `i` was made.
    pub fn injected(&mut self, i: usize, mg: f32) {
        for walls in [&mut self.expected, &mut self.fast] {
            if let Some(m) = walls.mg.get_mut(i) { *m += self.stick * mg; }
        }
    }

    /// What to inject so that `want_mg` is in the charge. `cycle_s`: one engine cycle; `lead`: the share of it from the
    /// injection to intake valve closing.
    pub fn compensate(&self, i: usize, want_mg: f32, cycle_s: f32, lead: f32) -> f32 {
        let c = &self.cal;
        let need = |walls: &Walls, lambda: f32| walls.need(i, want_mg / lambda, self.stick, cycle_s, lead);
        // a flooded port gets nothing; one that may have dried gets enough to burn either way
        let in_doubt = need(&self.fast, c.leanest).min(need(&self.expected, c.richest));
        need(&self.expected, 1.0).max(in_doubt).max(0.0)
    }

    /// Whether the doubt about the wall, and not the wall as expected, sets what cylinder `i` gets.
    pub fn in_doubt(&self, i: usize, want_mg: f32, cycle_s: f32, lead: f32) -> bool {
        want_mg > 0.0 && self.compensate(i, want_mg, cycle_s, lead) != self.expected.need(i, want_mg, self.stick, cycle_s, lead)
    }

    /// What the wall is expected to give the next charge of cylinder `i`.
    pub fn from_wall(&self, i: usize, cycle_s: f32, lead: f32) -> f32 { self.expected.give(i, cycle_s, lead) }

    pub fn wall_mg(&self, i: usize) -> f32 { self.expected.mg.get(i).copied().unwrap_or(0.0) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lughesen_cal::Group;

    fn doubt(times: f32) -> Curve<8> { Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [times; 8] } }

    fn cal() -> FilmCal {
        FilmCal { stick: Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [0.9, 0.8, 0.7, 0.6, 0.5, 0.45, 0.4, 0.4] },
            dry_s: Curve { x: core::array::from_fn(|i| i as f32 * 20.0), y: [5.0, 2.5, 1.2, 0.8, 0.5, 0.3, 0.3, 0.3] },
            may_dry_faster: Curve { y: [1.25, 1.25, 1.25, 2.0, 3.0, 3.0, 3.0, 3.0], ..doubt(1.0) }, leanest: 1.05, richest: 0.7, rise_c: 25.0, rise_s: 20.0 }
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
                    let gone = wall * (1.0 - libm::expf(-1e-3 / f.expected.dry_s));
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

    /// Lambda of each charge after the throttle shuts and a fifth of the fuel is wanted, from a port that dries `faster` than the calibration says.
    fn snapped_shut(cal: FilmCal, clt: f32, faster: f32) -> impl Iterator<Item = f32> {
        const CYCLE_MS: usize = 30;
        let (lead, mut f, mut wall, mut vapour) = (0.4f32, Film::new(cal), 0f32, 0f32);
        (0..400).filter_map(move |cycle| {
            let want = if cycle < 300 { 25.0 } else { 5.0 };
            let mut lambda = None;
            for ms in 0..CYCLE_MS {
                f.on_tick(clt, true);
                let gone = wall * (1.0 - libm::expf(-1e-3 * faster / f.expected.dry_s));
                (wall, vapour) = (wall - gone, vapour + gone);
                if ms == 0 {
                    let m = f.compensate(0, want, CYCLE_MS as f32 * 1e-3, lead);
                    f.injected(0, m);
                    (wall, vapour) = (wall + f.stick * m, vapour + (1.0 - f.stick) * m);
                }
                if ms == (CYCLE_MS as f32 * lead) as usize { (lambda, vapour) = ((cycle >= 300).then_some(want / vapour), 0.0); }
            }
            lambda
        })
    }

    #[test]
    fn a_flooded_port_is_given_nothing() {
        let mut f = Film::new(cal());
        f.on_tick(85.0, true);
        for _ in 0..5 { f.injected(0, 100.0); }
        assert!(f.from_wall(0, 0.1, 0.4) > 20.0);
        assert_eq!(f.compensate(0, 10.0, 0.1, 0.4), 0.0);
    }

    /// Up to twice as fast. Beyond, and in colder ports, what may be a flood or nothing at all has no injection that burns
    /// either way, and `richest` wins.
    #[test]
    fn a_wall_that_dries_faster_than_expected_leaves_no_charge_too_lean() {
        for (clt, faster, limit) in [(85.0, 1.5, 1.25), (85.0, 2.0, 1.25), (50.0, 1.5, 1.25), (50.0, 2.0, 1.6)] {
            let leanest = snapped_shut(cal(), clt, faster).fold(0.0, f32::max);
            assert!(leanest < limit, "{clt} degC, {faster} times faster: lambda {leanest}");
        }
    }

    /// The price of doubt, when the wall was as expected after all: never a flood, however great the doubt.
    #[test]
    fn doubt_does_not_flood_a_wall_that_is_as_expected() {
        let richest = |times| snapped_shut(FilmCal { may_dry_faster: doubt(times), ..cal() }, 85.0, 1.0).skip(12).fold(9.0, f32::min);
        for times in [1.0, 3.0, 20.0] { assert!(richest(times) > 0.69, "{times}: lambda {}", richest(times)); }
        assert!(richest(20.0) < 0.75, "the limit is what holds it");
    }

    #[test]
    fn refuses_limits_that_do_not_burn() {
        assert!(cal().check().is_ok());
        for c in [FilmCal { may_dry_faster: doubt(0.9), ..cal() }, FilmCal { may_dry_faster: doubt(f32::NAN), ..cal() }, FilmCal { leanest: 0.9, ..cal() }, FilmCal { leanest: 1.7, ..cal() },
            FilmCal { richest: 0.5, ..cal() }, FilmCal { richest: 1.1, ..cal() }] { assert!(c.check().is_err(), "{c:?}"); }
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
