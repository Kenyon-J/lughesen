//! Liquid fuel in the intake port. Part of every injection sticks to the port wall and the valve and evaporates with a time
//! constant (the "X-tau" form of Aquino, SAE 810494); some never burns: it enters the cylinder as liquid and ends in the oil
//! or the exhaust. All three fall as the wall warms. The wall starts at coolant temperature and rises above it while the
//! engine fires. Numbers and sources: docs/bench/2026-12-29-fuel-film-design.md.
use crate::range::{Picker, Range};
use serde::{Deserialize, Serialize};

/// Engine file `[film]`: `points` = [wall temperature degC, share that sticks, drying time constant s, share that never burns].
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct FilmSpec {
    pub points: Vec<[f64; 4]>,
    /// Spread on the three columns.
    pub stick_scale: Range,
    pub dry_scale: Range,
    pub lost_scale: Range,
    /// How far the wall ends up above the coolant while firing (K), and how fast (time constant, s).
    pub rise_k: Range,
    pub rise_s: f64,
}

impl Default for FilmSpec {
    fn default() -> Self {
        FilmSpec {
            points: vec![[-30.0, 0.95, 12.0, 0.60], [0.0, 0.88, 5.0, 0.40], [20.0, 0.80, 2.5, 0.27], [45.0, 0.68, 1.2, 0.14], [80.0, 0.52, 0.5, 0.04], [110.0, 0.45, 0.3, 0.0]],
            stick_scale: Range { min: 0.7, typ: 1.0, max: 1.15 },
            dry_scale: Range { min: 0.5, typ: 1.0, max: 2.0 },
            lost_scale: Range { min: 0.7, typ: 1.0, max: 1.3 },
            rise_k: Range { min: 15.0, typ: 25.0, max: 35.0 },
            rise_s: 20.0,
        }
    }
}

/// `FilmSpec` resolved for one run.
#[derive(Clone, Debug, PartialEq)]
pub struct FilmParams {
    points: Vec<[f64; 4]>,
    scale: [f64; 3],
    pub rise_k: f64,
    pub rise_s: f64,
}

impl FilmSpec {
    pub fn check(&self) -> anyhow::Result<()> {
        let p = &self.points;
        anyhow::ensure!(p.len() >= 2 && p.windows(2).all(|w| w[0][0] < w[1][0]), "film.points: temperatures must increase");
        anyhow::ensure!(p.iter().all(|p| (0.0..1.0).contains(&p[1]) && p[2] > 0.0 && (0.0..1.0).contains(&p[3])), "film.points: shares within 0..1, times above 0");
        anyhow::ensure!(self.rise_s > 0.0, "film.rise_s must be above 0");
        Ok(())
    }

    pub fn resolve(&self, p: &mut Picker) -> FilmParams {
        FilmParams { points: self.points.clone(), scale: [p.pick("engine.film.stick_scale", &self.stick_scale).max(0.0),
            p.pick_pos("engine.film.dry_scale", &self.dry_scale), p.pick("engine.film.lost_scale", &self.lost_scale).max(0.0)],
            rise_k: p.pick("engine.film.rise_k", &self.rise_k), rise_s: self.rise_s }
    }

    pub fn typical(&self) -> FilmParams {
        FilmParams { points: self.points.clone(), scale: [self.stick_scale.typ, self.dry_scale.typ, self.lost_scale.typ], rise_k: self.rise_k.typ, rise_s: self.rise_s }
    }
}

impl FilmParams {
    /// No film: every drop injected is in the next charge.
    pub fn none() -> FilmParams { FilmParams { points: vec![[0.0, 0.0, 1.0, 0.0]; 2], scale: [1.0; 3], rise_k: 0.0, rise_s: 1.0 } }

    fn at(&self, col: usize, wall_c: f64) -> f64 {
        let t = &self.points;
        let i = t.partition_point(|p| p[0] <= wall_c).clamp(1, t.len() - 1);
        let (a, b) = (t[i - 1], t[i]);
        let f = if b[0] > a[0] { ((wall_c - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 0.0 };
        (a[col] + f * (b[col] - a[col])) * self.scale[col - 1]
    }

    pub fn stick(&self, wall_c: f64) -> f64 { self.at(1, wall_c).min(0.97) }
    pub fn dry_s(&self, wall_c: f64) -> f64 { self.at(2, wall_c) }
    pub fn lost(&self, wall_c: f64) -> f64 { self.at(3, wall_c).min(0.95) }
}

/// One port.
#[derive(Clone, Copy, Debug, Default)]
pub struct Port {
    /// Fuel on the wall, and vapour waiting for the intake valve, kg.
    pub liquid: f64,
    vapour: f64,
    t: f64,
}

impl Port {
    fn dry(&mut self, p: &FilmParams, wall_c: f64, t: f64) {
        let gone = self.liquid * (1.0 - (-(t - self.t).max(0.0) / p.dry_s(wall_c)).exp());
        self.liquid -= gone;
        self.vapour += gone;
        self.t = self.t.max(t);
    }

    pub fn inject(&mut self, p: &FilmParams, wall_c: f64, t: f64, m: f64) {
        self.dry(p, wall_c, t);
        let stuck = m * p.stick(wall_c);
        self.liquid += stuck;
        self.vapour += m - stuck;
    }

    /// The intake valve closes: the fuel in the charge that can burn.
    pub fn draw(&mut self, p: &FilmParams, wall_c: f64, t: f64) -> f64 {
        self.dry(p, wall_c, t);
        std::mem::take(&mut self.vapour) * (1.0 - p.lost(wall_c))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `n` injections of 1, each drawn 0.05 s later, 0.1 s apart.
    fn drawn(wall: f64, n: usize) -> Vec<f64> {
        let p = FilmSpec::default().typical();
        let mut port = Port::default();
        (0..n).map(|i| { let t = i as f64 * 0.1; port.inject(&p, wall, t, 1.0); port.draw(&p, wall, t + 0.05) }).collect()
    }

    #[test]
    fn a_warm_port_gives_back_what_it_took_a_cold_one_keeps_some() {
        let warm = drawn(110.0, 100);
        assert!((0.55..0.75).contains(&warm[0]) && (warm[99] - 1.0).abs() < 1e-9, "{} then {}", warm[0], warm[99]);
        let cold = drawn(0.0, 1000);
        assert!(cold[0] < 0.1 && (cold[999] - 0.6).abs() < 1e-3, "{} then {}", cold[0], cold[999]);
    }

    #[test]
    fn no_film_passes_everything_and_mass_is_conserved() {
        let (p, mut a) = (FilmParams::none(), Port::default());
        a.inject(&p, 20.0, 1.0, 3.0);
        assert_eq!(a.draw(&p, 20.0, 1.0), 3.0);
        let mut p = FilmSpec::default().typical();
        p.scale[2] = 0.0;
        let mut a = Port::default();
        let out: f64 = (0..50).map(|i| { a.inject(&p, 20.0, i as f64 * 0.1, 1.0); a.draw(&p, 20.0, i as f64 * 0.1 + 0.03) }).sum();
        assert!((out + a.liquid - 50.0).abs() < 1e-9);
    }
}
