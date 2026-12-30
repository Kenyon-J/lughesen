//! The electronic throttle on a running engine. Design: docs/firmware/2026-12-30-throttle-design.md.
mod by_wire;
use by_wire::*;

/// A slow engine has all its air from a plate half open. There the noise of the pedal's sensor used to throw the plate about.
#[test]
fn a_pedal_on_the_floor_leaves_the_plate_at_rest() {
    all(ENGINES.iter().flat_map(|e| [1000.0, 1500.0, 2500.0].map(|rpm| (*e, rpm))).collect(), |&(e, rpm)| {
        let r = run(e, "typ", 90.0, 12.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, rpm, 100.0), (12.0, rpm, 100.0)]));
        let plate: Vec<f64> = r.trace.iter().filter(|x| x[0] > 9.5).map(|x| x[2]).collect();
        let (lo, hi) = plate.iter().fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(*x), hi.max(*x)));
        println!("{e} at {rpm} rpm, pedal on the floor: plate {lo:.2} to {hi:.2} deg");
        if hi - lo > 1.0 || lo < 75.0 { return Err(format!("plate {lo:.2} to {hi:.2} deg")); }
        Ok(())
    });
}
