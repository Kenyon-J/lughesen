//! Calibration curves and tables with linear interpolation, held at the ends of their axes.

/// Position of `v` on `axis`: lower index and the fraction towards the next point. Values that are not numbers read
/// as the first point.
fn locate(axis: &[f32], v: f32) -> (usize, f32) {
    let last = axis.len() - 1;
    if v.is_nan() || v <= axis[0] {
        return (0, 0.0);
    }
    if v >= axis[last] {
        return (last - 1, 1.0);
    }
    let i = axis.partition_point(|&p| p <= v) - 1;
    (i, (v - axis[i]) / (axis[i + 1] - axis[i]))
}

/// Where in `lo..=hi` the never falling `f` reaches `target`; the nearer end when it does not.
pub fn solve(f: impl Fn(f32) -> f32, target: f32, lo: f32, hi: f32) -> f32 {
    let (mut lo, mut hi) = (lo, hi);
    if f(lo) >= target { return lo; }
    if f(hi) < target { return hi; }
    // to 1/65536 of the range
    for _ in 0..16 {
        let mid = 0.5 * (lo + hi);
        if f(mid) < target { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

fn rising(axis: &[f32]) -> bool { axis.len() >= 2 && axis.iter().all(|v| v.is_finite()) && axis.windows(2).all(|w| w[0] < w[1]) }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Curve<const N: usize> {
    pub x: [f32; N],
    pub y: [f32; N],
}

impl<const N: usize> Curve<N> {
    pub fn at(&self, x: f32) -> f32 {
        let (i, f) = locate(&self.x, x);
        self.y[i] + f * (self.y[i + 1] - self.y[i])
    }

    /// The axis rises strictly and every value lies in `lo..=hi`.
    pub fn valid(&self, lo: f32, hi: f32) -> bool { rising(&self.x) && self.y.iter().all(|v| (lo..=hi).contains(v)) }
}

/// `z[row][column]`, rows along `y`, columns along `x`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Table<const X: usize, const Y: usize> {
    pub x: [f32; X],
    pub y: [f32; Y],
    pub z: [[f32; X]; Y],
}

impl<const X: usize, const Y: usize> Table<X, Y> {
    pub fn at(&self, x: f32, y: f32) -> f32 {
        let ((i, f), (j, g)) = (locate(&self.x, x), locate(&self.y, y));
        let row = |r: &[f32; X]| r[i] + f * (r[i + 1] - r[i]);
        let (a, b) = (row(&self.z[j]), row(&self.z[j + 1]));
        a + g * (b - a)
    }

    /// Both axes rise strictly and every value lies in `lo..=hi`.
    pub fn valid(&self, lo: f32, hi: f32) -> bool {
        rising(&self.x) && rising(&self.y) && self.z.iter().flatten().all(|v| (lo..=hi).contains(v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curve_interpolates_and_holds_its_ends() {
        let c = Curve { x: [0.0, 10.0, 30.0], y: [1.0, 2.0, 6.0] };
        assert_eq!([c.at(-5.0), c.at(0.0), c.at(5.0), c.at(10.0), c.at(20.0), c.at(30.0), c.at(99.0)], [1.0, 1.0, 1.5, 2.0, 4.0, 6.0, 6.0]);
        assert_eq!([c.at(f32::NAN), c.at(f32::INFINITY), c.at(f32::NEG_INFINITY)], [1.0, 6.0, 1.0]);
    }

    #[test]
    fn table_interpolates_both_ways() {
        let t = Table { x: [0.0, 10.0], y: [0.0, 1.0, 3.0], z: [[0.0, 10.0], [100.0, 110.0], [300.0, 310.0]] };
        assert_eq!(t.at(5.0, 0.5), 55.0);
        assert_eq!(t.at(5.0, 2.0), 205.0);
        assert_eq!([t.at(-1.0, -1.0), t.at(99.0, 99.0)], [0.0, 310.0]);
    }

    #[test]
    fn solving_a_curve_undoes_it() {
        let c = Curve { x: [0.0, 10.0, 30.0], y: [1.0, 2.0, 6.0] };
        for x in [0.5, 9.0, 17.0, 29.9] { assert!((solve(|x| c.at(x), c.at(x), 0.0, 30.0) - x).abs() < 1e-3); }
        assert_eq!([solve(|x| c.at(x), 0.5, 0.0, 30.0), solve(|x| c.at(x), 7.0, 0.0, 30.0)], [0.0, 30.0]);
    }

    #[test]
    fn bad_axes_and_values_are_refused() {
        let c = Curve { x: [0.0, 1.0], y: [1.0, 2.0] };
        assert!(c.valid(0.0, 2.0) && !c.valid(0.0, 1.5));
        assert!(!Curve { x: [1.0, 1.0], ..c }.valid(0.0, 9.0));
        assert!(!Curve { x: [0.0, f32::NAN], ..c }.valid(0.0, 9.0));
        assert!(!Curve { y: [0.0, f32::NAN], ..c }.valid(0.0, 9.0));
        let t = Table { x: [0.0, 1.0], y: [0.0, 1.0], z: [[0.0; 2]; 2] };
        assert!(t.valid(0.0, 1.0) && !Table { y: [2.0, 1.0], ..t }.valid(0.0, 1.0));
    }
}
