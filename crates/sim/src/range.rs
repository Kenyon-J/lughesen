//! A component value with its spread: min / typ / max, resolved per run like the board corners.
use crate::boardfile::CornerMode;
use rand_chacha::{rand_core::RngCore, ChaCha8Rng};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Range {
    pub min: f64,
    pub typ: f64,
    pub max: f64,
}

impl Range {
    pub const fn fixed(v: f64) -> Range { Range { min: v, typ: v, max: v } }

    pub fn pick(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> f64 {
        match mode {
            CornerMode::Min => self.min,
            CornerMode::Typ => self.typ,
            CornerMode::Max => self.max,
            CornerMode::Random => {
                let u = (rng.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
                self.min + u * (self.max - self.min)
            }
        }
    }
}

/// Smallest value `Picker::pick_pos` returns.
const POS_FLOOR: f64 = 1e-12;

/// Resolves named ranges for one run. A `[[margin]]` entry with factor `k` pins its parameter to
/// `typ + k*(max-typ)` (k >= 0) or `typ + |k|*(min-typ)` (k < 0), whatever the corner mode, so a value can be
/// pushed past its range. Everything else resolves as `Range::pick` (same rng draws, same order).
pub struct Picker<'a> {
    mode: CornerMode,
    rng: &'a mut ChaCha8Rng,
    margins: &'a HashMap<String, f64>,
    /// Every pick: name, its range, the value returned.
    pub used: Vec<(String, Range, f64)>,
    /// Names whose value `pick_pos` clamped up to the positive floor.
    pub clamped: Vec<String>,
}

impl<'a> Picker<'a> {
    pub fn new(mode: CornerMode, rng: &'a mut ChaCha8Rng, margins: &'a HashMap<String, f64>) -> Self {
        Picker { mode, rng, margins, used: Vec::new(), clamped: Vec::new() }
    }

    fn resolve(&mut self, name: &str, r: &Range) -> f64 {
        match self.margins.get(name) {
            Some(&k) if k >= 0.0 => r.typ + k * (r.max - r.typ),
            Some(&k) => r.typ + -k * (r.min - r.typ),
            None => r.pick(self.mode, self.rng),
        }
    }

    pub fn pick(&mut self, name: &str, r: &Range) -> f64 {
        let v = self.resolve(name, r);
        self.used.push((name.to_string(), *r, v));
        v
    }

    /// Like `pick`, for quantities that must stay positive: a margin that drives the value to zero or below is
    /// clamped to a tiny positive number and the name recorded in `clamped`.
    pub fn pick_pos(&mut self, name: &str, r: &Range) -> f64 {
        let raw = self.resolve(name, r);
        let v = if raw > POS_FLOOR { raw } else { self.clamped.push(name.to_string()); POS_FLOOR };
        self.used.push((name.to_string(), *r, v));
        v
    }

    /// Error if a margin names a parameter that was never picked (call after the run's components resolved).
    pub fn check_margins(&self) -> anyhow::Result<()> {
        let mut unknown: Vec<&str> = self
            .margins
            .keys()
            .filter(|k| !self.used.iter().any(|(n, _, _)| n == *k))
            .map(String::as_str)
            .collect();
        unknown.sort_unstable();
        if unknown.is_empty() { Ok(()) } else { anyhow::bail!("unknown margin parameter(s): {}", unknown.join(", ")) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_chacha::rand_core::SeedableRng;

    #[test]
    fn picks_corners_and_random_inside() {
        let r = Range { min: 1.0, typ: 2.0, max: 4.0 };
        let mut g = ChaCha8Rng::seed_from_u64(1);
        assert_eq!(r.pick(CornerMode::Max, &mut g), 4.0);
        for _ in 0..100 {
            let v = r.pick(CornerMode::Random, &mut g);
            assert!((1.0..=4.0).contains(&v));
        }
    }

    fn margins(v: &[(&str, f64)]) -> HashMap<String, f64> { v.iter().map(|(n, k)| (n.to_string(), *k)).collect() }
    const R: Range = Range { min: 1.0, typ: 2.0, max: 4.0 };

    #[test]
    fn margin_factors_scale_from_typ() {
        let m = margins(&[("a", 0.0), ("b", 1.0), ("c", -1.0), ("d", 2.0), ("e", -2.0)]);
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = Picker::new(CornerMode::Random, &mut g, &m);
        assert_eq!(p.pick("a", &R), 2.0);
        assert_eq!(p.pick("b", &R), 4.0);
        assert_eq!(p.pick("c", &R), 1.0);
        assert_eq!(p.pick("d", &R), 6.0);
        assert_eq!(p.pick("e", &R), 0.0);
        assert_eq!(p.used.len(), 5);
        assert_eq!(p.used[3], ("d".to_string(), R, 6.0));
    }

    #[test]
    fn unmargined_picks_match_range_pick() {
        let m = HashMap::new();
        let (mut g1, mut g2) = (ChaCha8Rng::seed_from_u64(7), ChaCha8Rng::seed_from_u64(7));
        let mut p = Picker::new(CornerMode::Random, &mut g1, &m);
        for _ in 0..10 {
            assert_eq!(p.pick("x", &R), R.pick(CornerMode::Random, &mut g2));
        }
    }

    #[test]
    fn pick_pos_clamps_and_records() {
        let m = margins(&[("a", -2.0)]);
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = Picker::new(CornerMode::Typ, &mut g, &m);
        let v = p.pick_pos("a", &R);
        assert!(v > 0.0 && v < 1e-9);
        assert_eq!(p.clamped, vec!["a".to_string()]);
        assert_eq!(p.used[0].2, v);
        assert_eq!(p.pick_pos("b", &R), 2.0);
        assert_eq!(p.clamped.len(), 1);
    }

    #[test]
    fn unknown_margin_name_rejected() {
        let m = margins(&[("a", 1.0), ("typo", 1.0)]);
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = Picker::new(CornerMode::Typ, &mut g, &m);
        p.pick("a", &R);
        let e = p.check_margins().unwrap_err().to_string();
        assert!(e.contains("typo") && !e.contains(" a"), "{e}");
        p.pick("typo", &R);
        p.check_margins().unwrap();
    }
}
