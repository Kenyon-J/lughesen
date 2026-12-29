//! Friction (speed terms of the Chen-Flynn FMEP correlation), starter motor, simple vehicle.

/// Friction torque (N·m, positive) from FMEP = a + b·Sp + c·Sp² (bar, Sp in m/s); four-stroke: T = FMEP·Vd/(4π).
pub fn friction_nm(coef: (f64, f64, f64), sp: f64, displacement: f64) -> f64 {
    let fmep = (coef.0 + coef.1 * sp + coef.2 * sp * sp) * 1e5;
    fmep * displacement / (4.0 * std::f64::consts::PI)
}

/// Series-wound starter seen at the crank: linear torque-speed line.
pub fn starter_nm(stall_nm: f64, no_load_rpm: f64, rpm: f64) -> f64 {
    (stall_nm * (1.0 - rpm / no_load_rpm)).max(0.0)
}

#[derive(Clone, Debug, serde::Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub struct Vehicle {
    pub mass_kg: f64,
    pub tyre_radius_m: f64,
    pub final_drive: f64,
    pub crr: f64,
    pub cda_m2: f64,
}

impl Vehicle {
    fn ratio(&self, gear: f64) -> f64 { gear * self.final_drive }

    /// Road load at the crank (N·m).
    pub fn load_nm(&self, gear: f64, rpm: f64) -> f64 {
        let w = rpm * std::f64::consts::PI / 30.0;
        let v = w * self.tyre_radius_m / self.ratio(gear);
        let f = self.crr * self.mass_kg * 9.81 + 0.5 * 1.2 * self.cda_m2 * v * v;
        f * self.tyre_radius_m / self.ratio(gear)
    }

    /// Vehicle mass reflected to the crank (kg·m²).
    pub fn inertia(&self, gear: f64) -> f64 {
        self.mass_kg * (self.tyre_radius_m / self.ratio(gear)).powi(2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn friction_and_starter() {
        let t = friction_nm((1.0, 0.0, 0.0), 10.0, 4.0 * std::f64::consts::PI * 1e-5);
        assert!((t - 1.0).abs() < 1e-9); // 1 bar over Vd = 4π·1e-5 m³ gives 1 N·m
        assert_eq!(starter_nm(150.0, 400.0, 0.0), 150.0);
        assert_eq!(starter_nm(150.0, 400.0, 500.0), 0.0);
    }

    #[test]
    fn vehicle_reflects_mass_and_drag() {
        let v = Vehicle { mass_kg: 1400.0, tyre_radius_m: 0.3, final_drive: 3.6, crr: 0.012, cda_m2: 0.7 };
        assert!((v.inertia(1.0) - 1400.0 * (0.3f64 / 3.6).powi(2)).abs() < 1e-9);
        assert!(v.load_nm(1.0, 3000.0) > v.load_nm(1.0, 1000.0));
    }
}
