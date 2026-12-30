//! Overrun fuel cut on the bench: foot off at speed, and the fuel back in time.
mod by_wire;
use by_wire::*;

fn pedal(points: &[(f64, f64)]) -> String { points.iter().map(|(at, p)| segment(*at, &format!("pedal = {p:.1}"))).collect() }

/// Held at a speed, as a car in gear holds it; pedal and speed go in straight lines from one entry to the next.
fn driven(points: &[(f64, f64, f64)]) -> String {
    points.iter().map(|(at, rpm, p)| segment(*at, &format!("pedal = {p:.1}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}"))).collect()
}

/// Coasting down in gear from 4500 to 1000 rpm: no fuel, and then fuel that burns from the first turns on, though the port
/// walls have dried and must be wetted again.
#[test]
fn coasts_without_fuel_and_burns_it_again_at_once() {
    all(everywhere(&[20.0, 90.0]), |&(e, c, clt)| {
        let r = run(e, c, clt, 26.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, 4500.0, 60.0), (12.0, 4500.0, 60.0), (12.01, 4500.0, 0.0), (15.0, 4000.0, 0.0), (23.0, 1000.0, 0.0)]));
        r.sound()?;
        let n = r.injected(13.0, 19.0);
        if n > 0 { return Err(format!("{n} injections while coasting")); }
        let back = *r.injections.iter().find(|t| **t > 19.0).ok_or("the fuel stays off")?;
        let rpm = r.mean(1, back - 0.02, back + 0.02);
        // fuel injected now burns within two turns
        let burns = back + 120.0 / rpm;
        let l: Vec<f64> = r.lambda.iter().filter(|x| x[0] > burns + 120.0 / rpm && x[0] < back + 2.0).map(|x| x[1]).collect();
        let (lo, hi) = l.iter().fold((f64::MAX, 0.0f64), |(a, b), x| (a.min(*x), b.max(*x)));
        let step = r.mean(3, back + 0.3, back + 0.6) - r.mean(3, back - 0.3, back);
        println!("{e} {c} {clt}: back at {rpm:.0} rpm, lambda {lo:.2} to {hi:.2}, torque steps by {step:.0} Nm");
        if rpm < r.target + 400.0 { return Err(format!("back only at {rpm:.0} rpm")); }
        if lo < 0.75 || hi > 1.35 { return Err(format!("lambda {lo:.2} to {hi:.2}")); }
        // As the plate shuts the walls flood the last charges, and those are misfires. What the cut leaves unburned is not.
        if c == "typ" && clt == 90.0 {
            let before = r.misfires.iter().filter(|t| **t < 12.6).count();
            let counted = r.s.checks.iter().find(|c| c.name == "misfire").map_or(0, |c| c.violations as usize);
            if counted != before || r.misfires.len() < 10 * before { return Err(format!("{counted} misfires counted, {before} before the cut, {} in all", r.misfires.len())); }
        }
        Ok(())
    });
}

/// Revved in neutral and let go: nothing but the fuel's return stops the fall. Half-warm engines only with the port walls their
/// tune was made for; with others they can stall, with or without the cut (docs/firmware/2026-12-29-overrun-design.md).
#[test]
fn a_falling_engine_is_caught() {
    let half_warm = everywhere(&[35.0, 50.0, 65.0, 80.0]).into_iter().filter(|x| x.1 == "typ");
    all(everywhere(&[20.0, 90.0]).into_iter().chain(half_warm).collect(), |&(e, c, clt)| {
        let r = run(e, c, clt, 20.0, &pedal(&[(9.0, 0.0), (9.01, 60.0), (9.8, 60.0), (9.81, 0.0)]));
        println!("{e} {c} {clt}: from {:.0} rpm, {} injections on the way, lowest {:.0} for {:.0}", r.highest(9.0, 11.0), r.injected(10.4, 11.0), r.lowest(10.5, 20.0), r.target);
        r.idles(17.0, 20.0)?;
        if r.injected(10.4, 11.0) > 0 { return Err("fuel while falling".into()); }
        if r.lowest(10.5, 20.0) < 0.85 * r.target { return Err(format!("dips to {:.0}", r.lowest(10.5, 20.0))); }
        Ok(())
    });
}

#[test]
fn a_gear_change_and_a_cold_engine_keep_their_fuel() {
    all(ENGINES.to_vec(), |&e| {
        // foot off for 0.3 s; the driver's torque takes 0.4 s to go
        let r = run(e, "typ", 90.0, 14.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, 4000.0, 40.0), (11.0, 4000.0, 40.0), (11.01, 4000.0, 0.0), (11.3, 4000.0, 0.0), (11.31, 4000.0, 40.0)]));
        let (before, during) = (r.injected(10.5, 11.0), r.injected(11.0, 11.5));
        if during < before - 2 { return Err(format!("{during} injections in a gear change, {before} before")); }
        // cold port walls feed the engine by themselves for a while, but not this long
        let r = run(e, "typ", -20.0, 40.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, 3000.0, 20.0), (10.0, 3000.0, 20.0), (10.01, 3000.0, 0.0)]));
        if r.injected(30.0, 40.0) == 0 { return Err("a cold engine without fuel".into()); }
        Ok(())
    });
}
