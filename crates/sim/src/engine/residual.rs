//! Residual gas fraction at IVC: the Fox, Cheng & Heywood model (SAE 931025) in the ideal-cycle form of Cavina et
//! al. as written out by Maldonado & Kaul (Int. J. Engine Research 23(2), 2022, eqs. 2–8): the burned gas left in
//! the cylinder at IVO (exhaust pressure, clearance volume) plus the exhaust gas that flows back through the valves
//! during the overlap, driven by the exhaust-to-intake pressure difference. The fitted regression constants of the
//! SAE paper itself could not be confirmed here (the paper was not available), so the physical form is used.
use super::geometry::Geometry;
use super::knock::R_GAS;
use std::f64::consts::PI;

/// The engine's valve gear, as the overlap factor needs it.
#[derive(Clone, Copy, Debug)]
pub struct ValveGear {
    pub ivo_btdc: f64,
    pub ivc_abdc: f64,
    pub evo_bbdc: f64,
    pub evc_atdc: f64,
    /// Valve (seat) diameters, m, maximum lifts, m, and valves per cylinder.
    pub d_in: f64,
    pub d_ex: f64,
    pub lift_in: f64,
    pub lift_ex: f64,
    pub z_in: f64,
    pub z_ex: f64,
}

impl ValveGear {
    /// Intake lift at crank angle `th` (degrees from gas-exchange TDC): a (1 − cos)/2 event between the seat timings
    /// (estimate: no published lift curves).
    fn lift_in(&self, th: f64) -> f64 {
        let dur = 180.0 + self.ivo_btdc + self.ivc_abdc;
        let x = (th + self.ivo_btdc) / dur;
        if (0.0..=1.0).contains(&x) { self.lift_in * 0.5 * (1.0 - (2.0 * PI * x).cos()) } else { 0.0 }
    }

    fn lift_ex(&self, th: f64) -> f64 {
        let dur = 180.0 + self.evo_bbdc + self.evc_atdc;
        let x = (th + 180.0 + self.evo_bbdc) / dur;
        if (0.0..=1.0).contains(&x) { self.lift_ex * 0.5 * (1.0 - (2.0 * PI * x).cos()) } else { 0.0 }
    }

    /// Overlap factor (Maldonado & Kaul eq. 8), deg/m: `(Z_i D_i ∫_IVO^ϑ L_i dθ + Z_e D_e ∫_ϑ^EVC L_e dθ) / V_d`, ϑ where
    /// the two lifts are equal. Zero without overlap.
    pub fn overlap_factor(&self, vd: f64) -> f64 {
        let (a, b) = (-self.ivo_btdc, self.evc_atdc);
        if b <= a {
            return 0.0;
        }
        // ϑ: the intake lift rises and the exhaust lift falls through the overlap
        let (mut lo, mut hi) = (a, b);
        for _ in 0..60 {
            let m = 0.5 * (lo + hi);
            if self.lift_in(m) < self.lift_ex(m) { lo = m } else { hi = m }
        }
        let th = 0.5 * (lo + hi);
        let integral = |f: &dyn Fn(f64) -> f64, x0: f64, x1: f64| {
            let n = 400;
            let h = (x1 - x0) / n as f64;
            (0..n).map(|i| 0.5 * (f(x0 + i as f64 * h) + f(x0 + (i + 1) as f64 * h)) * h).sum::<f64>()
        };
        (self.z_in * self.d_in * integral(&|x| self.lift_in(x), a, th) + self.z_ex * self.d_ex * integral(&|x| self.lift_ex(x), th, b)) / vd
    }
}

/// What the residual model needs per cycle.
#[derive(Clone, Copy, Debug)]
pub struct GasExchange {
    /// Intake (manifold) and exhaust pressure, Pa; intake temperature, K; speed, rpm.
    pub p_int: f64,
    pub p_exh: f64,
    pub t_int: f64,
    pub rpm: f64,
    /// Fresh air and fuel of the cycle, kg; the heat the fuel releases per kg of fuel burned (LHV × combustion
    /// efficiency), J/kg.
    pub m_air: f64,
    pub m_fuel_burned: f64,
    pub q_fuel: f64,
}

/// Per-engine constants of the model.
#[derive(Clone, Copy, Debug)]
pub struct ResidualModel {
    /// Compression ratio, ratio of specific heats, overlap factor (deg/m), V_IVO / V_d.
    pub rc: f64,
    pub gamma: f64,
    pub of: f64,
    pub v_ivo_vd: f64,
}

/// Numerical guard, not part of the model: upper bound on the fraction (deep vacuum, where the ideal-cycle mixing
/// temperature of eq. 4 breaks down).
const X_MAX: f64 = 0.6;

impl ResidualModel {
    pub fn new(g: &Geometry, rc: f64, gamma: f64, v: &ValveGear) -> Self {
        ResidualModel { rc, gamma, of: v.overlap_factor(g.vd), v_ivo_vd: g.volume(-v.ivo_btdc) / g.vd }
    }

    /// Residual mass fraction at IVC (mass of residual over trapped mass), and its two parts (at IVO, overlap
    /// backflow). Eqs. 3–7 solved by fixed-point iteration (λ_in = 1).
    pub fn fraction(&self, s: &GasExchange) -> (f64, f64, f64) {
        let (rc, g) = (self.rc, self.gamma);
        let pe_pi = s.p_exh / s.p_int.max(1.0);
        let cv = R_GAS / (g - 1.0);
        let m_fresh = s.m_air + s.m_fuel_burned.max(0.0);
        // overlap backflow without the 1/C factor: eq. 7
        let n = s.rpm.max(1.0);
        let vo0 = (rc - 1.0) / rc * (R_GAS * s.t_int * (s.p_exh - s.p_int).abs() / s.p_exh).sqrt() * PI * 2f64.sqrt() / 6.0 * self.of / n
            * pe_pi.powf((g + 1.0) / (2.0 * g));
        // at IVO without the 1/C factor: eq. 6
        let ivo0 = (rc - 1.0) / rc * self.v_ivo_vd * pe_pi.powf(1.0 / g);
        // ideal-cycle mixing temperature (eq. 4); the 0.2 floor on the denominator is a numerical guard (not part of
        // the model) that keeps it positive at deep vacuum (p_exh/p_int above ~9)
        let den = (1.0 - (pe_pi + g - 1.0) / (g * rc)).max(0.2);
        let mut x: f64 = 0.1;
        let (mut a, mut b) = (0.0, 0.0);
        for _ in 0..30 {
            let m_tot = m_fresh / (1.0 - x);
            let q = if m_tot > 0.0 { s.q_fuel * s.m_fuel_burned / m_tot } else { 0.0 };
            let t1 = s.t_int * (1.0 - x) / den;
            let c = (1.0 + q / (cv * t1 * rc.powf(g - 1.0))).powf(1.0 / g);
            (a, b) = (ivo0 / c, vo0 / c);
            let nx = (a + b).min(X_MAX);
            if (nx - x).abs() < 1e-7 {
                x = nx;
                break;
            }
            x = nx;
        }
        (x, a, b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// LS1 geometry and the bench's estimate valve timing; Summit Racing valve sizes and 1997–2000 lifts.
    fn ls1() -> (Geometry, ResidualModel) {
        let g = Geometry::new(99.0, 92.0, 154.9, 10.1, 8);
        let v = ValveGear { ivo_btdc: 20.0, ivc_abdc: 55.0, evo_bbdc: 60.0, evc_atdc: 15.0, d_in: 0.0508, d_ex: 0.03937,
            lift_in: 0.0120, lift_ex: 0.0122, z_in: 1.0, z_ex: 1.0 };
        let m = ResidualModel::new(&g, 10.1, 1.3, &v);
        (g, m)
    }

    fn at(g: &Geometry, p_int: f64, rpm: f64, ve: f64) -> GasExchange {
        let m_air = ve * p_int * g.vd / (R_GAS * 310.0);
        GasExchange { p_int, p_exh: 1.05 * 101_325.0, t_int: 310.0, rpm, m_air, m_fuel_burned: m_air / 14.7, q_fuel: 44e6 * 0.965 }
    }

    #[test]
    fn idle_residual_is_in_the_light_load_range_and_falls_at_wot() {
        let (g, m) = ls1();
        let (idle, a, b) = m.fraction(&at(&g, 35e3, 800.0, 0.66));
        let (wot, ..) = m.fraction(&at(&g, 98e3, 6000.0, 0.89));
        println!("LS1 residual: idle {idle:.3} (at IVO {a:.3}, backflow {b:.3}), 6000 WOT {wot:.3}, OF {:.3} deg/m", m.of);
        // Heywood §6.4: residual about 20 % at light load, falling to about 7 % at full load
        assert!((0.10..=0.30).contains(&idle), "{idle}");
        assert!(wot < 0.5 * idle && (0.01..=0.10).contains(&wot), "{wot}");
        assert!(b > 0.0 && (a + b - idle).abs() < 1e-6);
    }

    #[test]
    fn overlap_adds_backflow_and_none_without_it() {
        let g = Geometry::new(99.0, 92.0, 154.9, 10.1, 8);
        let v = |ivo: f64, evc: f64| ValveGear { ivo_btdc: ivo, ivc_abdc: 55.0, evo_bbdc: 60.0, evc_atdc: evc, d_in: 0.05, d_ex: 0.04,
            lift_in: 0.012, lift_ex: 0.012, z_in: 1.0, z_ex: 1.0 };
        assert_eq!(v(-5.0, 0.0).overlap_factor(g.vd), 0.0);
        let x = |ivo: f64, evc: f64| ResidualModel::new(&g, 10.1, 1.3, &v(ivo, evc)).fraction(&at(&g, 35e3, 800.0, 0.66));
        let (none, short, long) = (x(0.0, 0.0), x(20.0, 15.0), x(40.0, 35.0));
        assert_eq!(none.2, 0.0);
        assert!(short.0 > none.0 && long.0 > short.0, "{none:?} {short:?} {long:?}");
        // the overlap factor by hand for a symmetric overlap: ϑ at the middle, each half the same integral
        let s = v(20.0, 20.0);
        let half = |l: f64, dur: f64| (0..2000).map(|i| { let t = (i as f64 + 0.5) * 20.0 / 2000.0; l * 0.5 * (1.0 - (2.0 * PI * t / dur).cos()) * 20.0 / 2000.0 }).sum::<f64>();
        let hand = (0.05 * half(0.012, 255.0) + 0.04 * half(0.012, 260.0)) / g.vd;
        assert!((s.overlap_factor(g.vd) / hand - 1.0).abs() < 0.02, "{} vs {hand}", s.overlap_factor(g.vd));
    }

    #[test]
    fn residual_rises_with_lower_speed_and_lower_manifold_pressure() {
        let (g, m) = ls1();
        let f = |p: f64, rpm: f64| m.fraction(&at(&g, p, rpm, 0.8)).0;
        assert!(f(35e3, 800.0) > f(35e3, 2500.0));
        assert!(f(35e3, 2500.0) > f(70e3, 2500.0));
    }
}
