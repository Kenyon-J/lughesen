//! Slider-crank kinematics. Angles in degrees, 0 = top dead centre.
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Geometry {
    /// Bore, m.
    pub bore: f64,
    pub r: f64,
    pub rod: f64,
    pub stroke: f64,
    pub area: f64,
    pub vd: f64,
    pub vc: f64,
    pub cylinders: usize,
    /// (s, ds/dφ) at every 0.25° from −360° to +360°: the engine steps land on this grid.
    table: Vec<(f64, f64)>,
}

impl Geometry {
    pub fn new(bore_mm: f64, stroke_mm: f64, rod_mm: f64, compression: f64, cylinders: usize) -> Self {
        let (b, s) = (bore_mm * 1e-3, stroke_mm * 1e-3);
        let area = PI * b * b / 4.0;
        let vd = area * s;
        let mut g = Geometry { bore: b, r: s / 2.0, rod: rod_mm * 1e-3, stroke: s, area, vd, vc: vd / (compression - 1.0), cylinders,
            table: Vec::new() };
        g.table = (0..=2880).map(|i| { let phi = i as f64 / 4.0 - 360.0; (g.s_exact(phi), g.ds_exact(phi)) }).collect();
        g
    }

    fn grid(&self, phi: f64) -> Option<usize> {
        let x = (phi + 360.0) * 4.0;
        let i = x.round();
        ((x - i).abs() < 1e-9 && i >= 0.0 && (i as usize) < self.table.len()).then_some(i as usize)
    }

    /// Piston distance from TDC (m).
    pub fn s(&self, phi: f64) -> f64 {
        match self.grid(phi) {
            Some(i) => self.table[i].0,
            None => self.s_exact(phi),
        }
    }

    fn s_exact(&self, phi: f64) -> f64 {
        let a = phi.to_radians();
        let (r, l) = (self.r, self.rod);
        r + l - (r * a.cos() + (l * l - (r * a.sin()).powi(2)).sqrt())
    }

    pub fn volume(&self, phi: f64) -> f64 {
        self.vc + self.area * self.s(phi)
    }

    /// ds/dφ per radian.
    pub fn ds_dphi(&self, phi: f64) -> f64 {
        match self.grid(phi) {
            Some(i) => self.table[i].1,
            None => self.ds_exact(phi),
        }
    }

    fn ds_exact(&self, phi: f64) -> f64 {
        let a = phi.to_radians();
        let (r, l) = (self.r, self.rod);
        let sa = a.sin();
        r * sa * (1.0 + r * a.cos() / (l * l - r * r * sa * sa).sqrt())
    }

    /// dV/dφ per degree.
    pub fn dv_ddeg(&self, phi: f64) -> f64 {
        self.area * self.ds_dphi(phi) * PI / 180.0
    }

    pub fn displacement(&self) -> f64 {
        self.vd * self.cylinders as f64
    }

    pub fn mean_piston_speed(&self, rpm: f64) -> f64 {
        2.0 * self.stroke * rpm / 60.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bob() -> Geometry { Geometry::new(93.0, 72.0, 130.55, 9.7, 6) }

    #[test]
    fn end_points_and_displacement() {
        let g = bob();
        assert!(g.s(0.0).abs() < 1e-12);
        assert!((g.s(180.0) - 0.072).abs() < 1e-12);
        assert!((g.vd / g.vc - 8.7).abs() < 1e-9);
        assert!((g.displacement() - 2.935e-3).abs() < 2e-6);
    }

    #[test]
    fn table_matches_exact() {
        let g = bob();
        for phi in [-360.0, -117.75, 0.0, 22.5, 359.75] {
            assert_eq!(g.s(phi), g.s_exact(phi));
            assert_eq!(g.ds_dphi(phi), g.ds_exact(phi));
        }
        assert_eq!(g.s(12.3), g.s_exact(12.3));
    }

    #[test]
    fn derivative_matches_numeric() {
        let g = bob();
        for phi in [-300.0, -37.0, 15.0, 90.0, 171.0] {
            let h = 1e-4;
            let num = (g.s_exact(phi + h) - g.s_exact(phi - h)) / (2.0 * h.to_radians());
            assert!((num - g.ds_dphi(phi)).abs() < 1e-7, "{phi}");
        }
    }
}
