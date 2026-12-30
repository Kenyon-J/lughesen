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
        let returns = r.fuel_returns(19.0);
        if returns.len() != r.injections_of.len() { return Err("some fuel stays off".into()); }
        let back = returns.iter().copied().fold(f64::MAX, f64::min);
        let rpm = r.mean(1, back - 0.02, back + 0.02);
        // fuel injected now burns within two turns; from the next charge on, each cylinder has its mixture
        let settled = |c: &&Charge| c.t > returns[c.position] + 240.0 / rpm && c.t < back + 2.0;
        let (lo, hi) = r.charges.iter().filter(settled).fold((f64::MAX, 0.0f64), |(a, b), c| (a.min(c.lambda), b.max(c.lambda)));
        let step = r.mean(3, back + 0.3, back + 0.6) - r.mean(3, back - 0.3, back);
        println!("{e} {c} {clt}: back at {rpm:.0} rpm, lambda {lo:.2} to {hi:.2}, torque steps by {step:.0} Nm");
        if rpm < r.target + 400.0 { return Err(format!("back only at {rpm:.0} rpm")); }
        if lo < 0.75 || hi > 1.35 { return Err(format!("lambda {lo:.2} to {hi:.2}")); }
        // The snapped-shut throttle must not flood a warm cylinder, and what the cut leaves unburned is no misfire. (Cold walls
        // flood it with nothing injected: docs/firmware/2026-12-29-fuel-film-design.md.)
        if c == "typ" && clt == 90.0 {
            let counted = r.s.checks.iter().find(|c| c.name == "misfire").map_or(0, |c| c.violations);
            let from_lift = r.misfires.iter().filter(|t| (12.0..12.6).contains(*t)).count();
            println!("{e} {c} {clt}: {} misfires, {from_lift} as the throttle shuts, {counted} counted", r.misfires.len());
            if from_lift > 0 || counted > 3 || r.misfires.len() < 100 { return Err(format!("{counted} misfires counted, {from_lift} as the throttle shuts, {} in all", r.misfires.len())); }
        }
        Ok(())
    });
}

/// A cylinder at a time, so that a car in gear feels no blow: 100 ms apart while it coasts, 30 ms apart for a foot on the pedal.
/// An engine falling freely cannot wait for that.
#[test]
fn the_fuel_returns_a_cylinder_at_a_time() {
    let coast = driven(&[(7.0, 1000.0, 0.0), (8.0, 4500.0, 60.0), (12.0, 4500.0, 60.0), (12.01, 4500.0, 0.0), (15.0, 4000.0, 0.0), (23.0, 1000.0, 0.0)]);
    let press = driven(&[(7.0, 1000.0, 0.0), (8.0, 3000.0, 30.0), (12.0, 3000.0, 30.0), (12.01, 3000.0, 0.0), (16.0, 3000.0, 0.0), (16.02, 3000.0, 8.0)]);
    let neutral = pedal(&[(9.0, 0.0), (9.01, 60.0), (9.8, 60.0), (9.81, 0.0)]);
    let cases = ENGINES.iter().flat_map(|e| [("coast", 19.0, &coast), ("press", 16.0, &press), ("neutral", 11.1, &neutral)].map(|c| (*e, c)));
    all(cases.collect(), |&(e, (how, cut_by, profile))| {
        let r = run(e, "typ", 90.0, 25.0, profile);
        r.sound()?;
        let mut back = r.fuel_returns(cut_by);
        back.sort_by(f64::total_cmp);
        let (n, took) = (back.len(), back.last().unwrap() - back[0]);
        let together = back.iter().map(|t| back.iter().filter(|u| (0.0..0.08).contains(&(**u - t))).count()).max().unwrap();
        println!("{e} {how}: {n} cylinders in {:.0} ms, up to {together} within 80 ms; torque {:.0} Nm, then {:.0}, {:.0}, {:.0}, {:.0} every 0.1 s", took * 1e3,
            r.mean(3, back[0] - 0.1, back[0]), r.mean(3, back[0], back[0] + 0.1), r.mean(3, back[0] + 0.1, back[0] + 0.2), r.mean(3, back[0] + 0.2, back[0] + 0.3), r.mean(3, back[0] + 0.3, back[0] + 0.4));
        let as_meant = match how {
            "coast" => took > 0.07 * n as f64 && together <= 2,
            "press" => (0.02 * n as f64..0.045 * n as f64).contains(&took),
            // an engine cycle takes 0.1 s here, so sooner is hardly possible
            _ => took < 0.05 * n as f64,
        };
        if as_meant { Ok(()) } else { Err(format!("{n} cylinders in {:.0} ms, {together} together", took * 1e3)) }
    });
}

/// Revved in neutral and let go: nothing but the fuel's return stops the fall. Half-warm engines only with the port walls their
/// tune was made for; with others they can stall, with or without the cut (docs/firmware/2026-12-29-overrun-design.md).
#[test]
fn a_falling_engine_is_caught() {
    let half_warm = everywhere(&[35.0, 50.0, 65.0, 80.0]).into_iter().filter(|x| x.1 == "typ");
    // the one engine whose dip is a matter of luck has a test of its own, below
    let cases = everywhere(&[20.0, 90.0]).into_iter().chain(half_warm).filter(|x| *x != LUCKY).collect();
    all(cases, |&(e, c, clt)| {
        let r = run(e, c, clt, 20.0, &pedal(&[(9.0, 0.0), (9.01, 60.0), (9.8, 60.0), (9.81, 0.0)]));
        println!("{e} {c} {clt}: from {:.0} rpm, {} injections on the way, lowest {:.0} for {:.0}", r.highest(9.0, 11.0), r.injected(10.4, 11.0), r.lowest(10.5, 20.0), r.target);
        r.idles(17.0, 20.0)?;
        if r.injected(10.4, 11.0) > 0 { return Err("fuel while falling".into()); }
        if r.lowest(10.5, 20.0) < 0.85 * r.target { return Err(format!("dips to {:.0}", r.lowest(10.5, 20.0))); }
        Ok(())
    });
}

/// Low friction, little inertia: how far it dips depends on which cylinder gets the first fuel.
const LUCKY: (&str, &str, f64) = ("gm_ls1", "min", 90.0);

#[test]
fn whatever_the_moment_the_pedal_is_released() {
    let (e, c, clt) = LUCKY;
    let lowest = std::sync::Mutex::new(vec![]);
    all((0..16).collect(), |k| {
        let t = 9.8 + *k as f64 * 0.013;
        let r = run(e, c, clt, 14.0, &pedal(&[(9.0, 0.0), (9.01, 60.0), (t, 60.0), (t + 0.01, 0.0)]));
        lowest.lock().unwrap().push(r.lowest(10.5, 14.0) / r.target);
        Ok(())
    });
    let mut l = lowest.into_inner().unwrap();
    l.sort_by(f64::total_cmp);
    println!("{e} {c} {clt}: dips to {l:.2?} of the idle speed");
    // no setting of idle's or the cut's moves this much: so little friction and inertia, and it is only caught on the way down
    assert!(l[0] > 0.65 && l[8] > 0.8, "{l:.2?}");
}

#[test]
fn a_gear_change_and_a_cold_engine_keep_their_fuel() {
    all(ENGINES.to_vec(), |&e| {
        // foot off for 0.3 s; the driver's torque takes 0.4 s to go
        let r = run(e, "typ", 90.0, 14.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, 4000.0, 40.0), (11.0, 4000.0, 40.0), (11.01, 4000.0, 0.0), (11.3, 4000.0, 0.0), (11.31, 4000.0, 40.0)]));
        // a port still wet may do without an injection or two, but every charge burns
        let failed = r.misfires.iter().filter(|t| (11.0..12.0).contains(*t)).count();
        let (lo, hi) = r.lambda.iter().filter(|x| x[0] > 11.0 && x[0] < 12.0).fold((f64::MAX, 0.0f64), |(a, b), x| (a.min(x[1]), b.max(x[1])));
        println!("{e}: {} injections in a gear change, {} before, lambda {lo:.2} to {hi:.2}", r.injected(11.0, 11.5), r.injected(10.5, 11.0));
        if failed > 0 || hi > 1.3 { return Err(format!("{failed} misfires in a gear change, lambda {lo:.2} to {hi:.2}")); }
        // cold port walls feed the engine by themselves for a while, but not this long
        let r = run(e, "typ", -20.0, 40.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, 3000.0, 20.0), (10.0, 3000.0, 20.0), (10.01, 3000.0, 0.0)]));
        if r.injected(30.0, 40.0) == 0 { return Err("a cold engine without fuel".into()); }
        Ok(())
    });
}

/// Let go at full throttle, held at speed as a car in gear holds it: every charge gets the air to burn the fuel that comes off
/// its port wall, and the driver still feels the foot come off.
#[test]
fn a_throttle_snapped_shut_floods_no_cylinder() {
    // not 0 degC and 5800 rpm: the injectors then cannot wet the walls fast enough for full throttle, and nothing burns to begin with
    let cases = ENGINES.iter().flat_map(|e| [(0.0, 4500.0), (20.0, 4500.0), (20.0, 5800.0), (90.0, 4500.0), (90.0, 5800.0)].map(|(t, n)| (*e, t, n)));
    all(cases.collect(), |&(e, clt, rpm)| {
        let r = run(e, "typ", clt, 15.0, &driven(&[(7.0, 1000.0, 0.0), (8.0, rpm, 100.0), (12.0, rpm, 100.0), (12.01, rpm, 0.0)]));
        let flooded = r.flooded(12.0, 13.5);
        let plate = |t: f64| r.mean(2, t, t + 0.1);
        println!("{e} {clt} {rpm}: {flooded} misfires; {:.0} Nm, then {:.0}, {:.0}, {:.0} after 0.5, 1.5, 2.5 s", r.mean(3, 11.0, 12.0), r.mean(3, 12.4, 12.6), r.mean(3, 13.4, 13.6), r.mean(3, 14.4, 14.6));
        if flooded > 0 { return Err(format!("{flooded} misfires")); }
        if let Some(k) = (4..28).map(|k| 12.0 + k as f64 * 0.1).find(|t| plate(t + 0.1) > plate(*t) + 0.5) { return Err(format!("the plate opens again at {k:.1} s")); }
        Ok(())
    });
}
