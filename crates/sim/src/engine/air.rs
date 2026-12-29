//! Throttle as a compressible orifice and the intake manifold as an isothermal plenum (mean-value model).
use super::cylinder::P_ATM;
use std::f64::consts::PI;

pub const R_AIR: f64 = 287.0;
pub const T_AMB: f64 = 298.0;

#[derive(Clone, Debug)]
pub struct Throttle {
    pub bore: f64,
    pub closed_deg: f64,
    pub cd: f64,
    pub leak: f64,
}

impl Throttle {
    /// Open area for a plate opened `open_deg` past its closed angle: πD²/4 (1 − cos ψ / cos ψ0) + leak.
    pub fn area(&self, open_deg: f64) -> f64 {
        let psi0 = self.closed_deg.to_radians();
        let psi = (self.closed_deg + open_deg.clamp(0.0, 90.0 - self.closed_deg)).to_radians();
        PI * self.bore * self.bore / 4.0 * (1.0 - psi.cos() / psi0.cos()) + self.leak
    }

    pub fn mass_flow(&self, open_deg: f64, p_up: f64, t_up: f64, p_down: f64) -> f64 {
        let g: f64 = 1.4;
        let pr = (p_down / p_up).clamp(0.0, 1.0);
        let crit = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
        let psi = if pr <= crit {
            g.sqrt() * (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)))
        } else {
            (2.0 * g / (g - 1.0) * (pr.powf(2.0 / g) - pr.powf((g + 1.0) / g))).max(0.0).sqrt()
        };
        self.cd * self.area(open_deg) * p_up / (R_AIR * t_up).sqrt() * psi
    }
}

#[derive(Clone, Debug)]
pub struct Manifold {
    pub p: f64,
    pub volume: f64,
    pub temp: f64,
}

impl Manifold {
    pub fn step(&mut self, dt: f64, m_in: f64, m_out: f64) {
        self.p = (self.p + dt * R_AIR * self.temp / self.volume * (m_in - m_out)).clamp(2_000.0, P_ATM);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn throttle_area_and_choking() {
        let t = Throttle { bore: 0.07, closed_deg: 7.0, cd: 0.8, leak: 0.0 };
        assert!(t.area(0.0).abs() < 1e-12);
        assert!((t.area(83.0) - PI * 0.07 * 0.07 / 4.0).abs() < 1e-9);
        let choked = t.mass_flow(5.0, P_ATM, T_AMB, 20_000.0);
        assert!((t.mass_flow(5.0, P_ATM, T_AMB, 30_000.0) - choked).abs() < 1e-12);
        assert!(t.mass_flow(5.0, P_ATM, T_AMB, P_ATM) < 1e-9);
    }

    #[test]
    fn manifold_fills_towards_balance() {
        let mut m = Manifold { p: 30_000.0, volume: 0.004, temp: 310.0 };
        m.step(1e-3, 0.01, 0.0);
        assert!((m.p - (30_000.0 + 1e-3 * R_AIR * 310.0 / 0.004 * 0.01)).abs() < 1e-6);
        m.step(10.0, 1.0, 0.0);
        assert_eq!(m.p, P_ATM);
    }
}
