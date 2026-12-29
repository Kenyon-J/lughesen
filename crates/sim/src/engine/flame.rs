//! How much slower than at full load a charge burns: thin charges and ones diluted with residual gas burn slowly, which
//! is why an idling engine wants far more advance than its full-load table suggests.
//!
//! Laminar flame speed: Rhodes & Keck (SAE 850047), gasoline, as written out in a Brunel PhD thesis (bura.brunel.ac.uk
//! 2438/5143, eqs. 3.18-3.20). Burn angles follow it as in Hires, Tabaczynski & Novak (SAE 780232): viscosity^(1/3) and
//! flame speed^(-2/3); those two exponents are from memory, the paper was not available.
//!
//! Charge temperature is left out. It is worth 5 % at idle, and with it the knock limit moved 7 deg for 30 K of intake air,
//! where 1.5 to 4.5 is expected: the knock model was calibrated on burn angles that did not depend on it.

/// The dilution law falls to nothing at 39 % residual gas; it was measured only up to about 30 %. Estimate.
const LEAST_DILUTION: f64 = 0.2;

/// The charge when the inlet valve closes: pressure Pa, residual gas share.
#[derive(Clone, Copy, Debug)]
pub struct Charge {
    pub p: f64,
    pub residual: f64,
}

/// Burn angle relative to `full`, the engine's own full-load charge, where its file's burn angle was calibrated. Both are
/// compressed alike, so the ratios at inlet closing serve at the spark.
pub fn slowness(c: Charge, full: Charge) -> f64 {
    let dilution = |x: f64| (1.0 - 2.06 * x.max(0.0).powf(0.77)).max(LEAST_DILUTION);
    let p = c.p / full.p;
    // near lambda 1: beta = -0.357 + 0.14
    let speed = p.powf(-0.217) * dilution(c.residual) / dilution(full.residual);
    // kinematic: the same gas, thinner
    let viscosity = 1.0 / p;
    viscosity.cbrt() / speed.cbrt().powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;

    const FULL: Charge = Charge { p: 101_325.0, residual: 0.035 };
    fn slowness(c: Charge) -> f64 { super::slowness(c, FULL) }

    #[test]
    fn a_full_load_charge_burns_as_calibrated() { assert!((slowness(FULL) - 1.0).abs() < 1e-12); }

    #[test]
    fn vacuum_and_residual_gas_slow_the_flame() {
        let idle = slowness(Charge { p: 30e3, residual: 0.15 });
        assert!((1.3..2.0).contains(&idle), "{idle}");
        assert!(slowness(Charge { p: 50e3, ..FULL }) > 1.05);
        assert!(slowness(Charge { residual: 0.2, ..FULL }) > 1.3);
        // beyond the measured range: slow, never infinite
        assert!(slowness(Charge { residual: 0.6, ..FULL }) < 3.0);
    }
}
