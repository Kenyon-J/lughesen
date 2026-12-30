//! Idle speed control on the bench: the firmware's own electronic throttle, pedal and spark, from key-on.
mod by_wire;
use by_wire::*;

#[test]
fn holds_its_speed_on_every_engine_cold_and_hot() {
    all(everywhere(&[-20.0, 0.0, 20.0, 50.0, 90.0]), |&(e, c, clt)| {
        let r = run(e, c, clt, 14.0, "");
        println!("{e} {c} {clt}: {:.0} for {:.0} rpm, lowest {:.0}, flare {:.0}, {:.2} deg, {} misfires", r.mean(1, 11.0, 14.0), r.target, r.lowest(2.0, 14.0), r.highest(1.0, 4.0), r.mean(2, 11.0, 14.0), r.misfires.len());
        r.idles(11.0, 14.0)?;
        if r.misfires.iter().any(|t| *t > 5.0) { return Err(format!("misfires at {:?}", r.misfires)); }
        Ok(())
    });
}

/// An alternator or air conditioning compressor switches in, and out again.
#[test]
fn carries_a_load_it_was_not_told_about() {
    all(everywhere(&[20.0, 90.0]), |&(e, c, clt)| {
        let r = run(e, c, clt, 20.0, &(segment(11.0, "load = { mode = \"brake\", nm = 10.0 }") + &segment(16.0, "load = { mode = \"free\" }")));
        println!("{e} {c} {clt}: {:.0} rpm, down to {:.0}, up to {:.0}", r.target, r.lowest(11.0, 14.0), r.highest(16.0, 20.0));
        r.idles(14.0, 16.0)?;
        r.idles(18.5, 20.0)?;
        if r.lowest(11.0, 14.0) < 0.7 * r.target { return Err(format!("dips to {:.0}", r.lowest(11.0, 14.0))); }
        Ok(())
    });
}

/// At -20 degC the blip leaves the ports wet for some 12 s. Until they are dry the speed hunts; it must not stall.
#[test]
fn comes_back_to_idle_after_the_pedal() {
    all(everywhere(&[-20.0, 20.0, 90.0]), |&(e, c, clt)| {
        let dry = if clt < 0.0 { 34.0 } else { 15.0 };
        let r = run(e, c, clt, dry + 3.0, &(segment(9.0, "pedal = 0.0") + &segment(9.01, "pedal = 50.0") + &segment(9.5, "pedal = 50.0") + &segment(9.51, "pedal = 0.0")));
        println!("{e} {c} {clt}: up to {:.0}, down to {:.0} for {:.0} rpm", r.highest(9.0, 11.0), r.lowest(9.5, dry), r.target);
        r.idles(dry, dry + 3.0)?;
        if r.highest(9.0, 11.0) < r.target + 700.0 { return Err("the pedal does nothing".into()); }
        if r.lowest(9.5, dry) < 0.65 * r.target { return Err(format!("dips to {:.0}", r.lowest(9.5, dry))); }
        Ok(())
    });
}

/// Judged by torque: near the closed stop the spark does much of the work and the plate hardly moves. Touching the pedal
/// already gives torque, since idle lets its reserve go, so the pedal's own share shows between two small openings.
/// Real parts, from their data sheets: the smaller is a little large for these engines, the larger twice too large.
#[test]
fn idles_on_real_injectors() {
    let mut cases: Vec<_> = ["ford_m39", "ford_lu60"].iter().flat_map(|p| everywhere(&[-20.0, 20.0, 90.0]).into_iter().filter(|x| x.1 == "typ").map(move |x| (*p, x.0, x.1, x.2))).collect();
    // the least air once held this one at 1800 rpm for good
    cases.push(("ford_m39", "ford_bob", "min", -20.0));
    all(cases, |&(part, e, corner, clt)| {
        let r = run_with(&format!("injector = \"components/injectors/{part}.toml\""), e, corner, clt, 44.0, "");
        let l: Vec<f64> = r.lambda.iter().filter(|x| x[0] > 42.0).map(|x| x[1]).collect();
        let l = l.iter().sum::<f64>() / l.len() as f64;
        println!("{part} {e} {corner} {clt}: {:.0} for {:.0} rpm, lambda {l:.3}", r.mean(1, 40.0, 44.0), r.target);
        r.idles(40.0, 44.0)?;
        // a cold engine is meant to run rich
        if clt == 90.0 && (l - 1.0).abs() > 0.03 { return Err(format!("lambda {l:.3}")); }
        Ok(())
    });
}

#[test]
fn the_pedal_has_no_dead_travel_and_reaches_full_throttle() {
    all(ENGINES.to_vec(), |&e| {
        // pedal and speed go in straight lines from one entry to the next
        let r = run(e, "typ", 90.0, 16.0, &[(7.0, 1000.0, 0.0), (9.0, 1000.0, 0.0), (9.01, 1000.0, 3.0), (11.0, 1000.0, 3.0), (11.01, 1000.0, 5.0), (13.0, 1000.0, 5.0), (13.5, 3000.0, 100.0)]
            .map(|(at, rpm, pedal)| segment(at, &format!("pedal = {pedal:.1}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}"))).concat());
        let (up, touched, a_little, floor) = (r.mean(3, 8.0, 9.0), r.mean(3, 10.0, 11.0), r.mean(3, 12.0, 13.0), r.mean(2, 15.0, 16.0));
        let seen = format!("{up:.1} Nm, {touched:.1} Nm, {a_little:.1} Nm, {floor:.1} deg");
        println!("{e}: {seen}");
        if touched > up && a_little > touched + 1.0 && floor > 80.0 { Ok(()) } else { Err(seen) }
    });
}

/// Without a position the motor lets go and the springs hold the plate where the engine still runs. That is far more air than
/// idling takes: the overrun cut keeps the speed down while the foot is off.
#[test]
fn a_lost_throttle_position_leaves_the_plate_to_its_springs() {
    all(ENGINES.iter().flat_map(|e| ["short_gnd", "short5v", "open"].map(|k| (*e, k))).collect(), |&(e, kind)| {
        let r = run(e, "typ", 90.0, 9.0, &format!("[[sensor_fault]]\nnet = \"AN4\"\nkind = \"{kind}\"\nat = \"6s\"\n"));
        let limp = r.mean(2, 7.5, 9.0);
        println!("{e} {kind}: {limp:.1} deg, {:.0} to {:.0} rpm", r.lowest(7.5, 9.0), r.highest(6.0, 9.0));
        if let Some(c) = r.s.checks.iter().find(|c| ["stall", "sensor_fault_detect"].contains(&c.name) && !c.passed) { return Err(format!("{} {:?}", c.name, c.detail)); }
        if (limp - 7.0).abs() < 1.0 && r.highest(6.0, 9.0) < r.target + 1300.0 { Ok(()) } else { Err(format!("{limp:.1} deg, {:.0} rpm", r.highest(6.0, 9.0))) }
    });
}

/// A board without its own sensor for the air pressure, or one whose sensor is lost, takes the manifold's at rest.
#[test]
fn idles_without_a_barometer() {
    all(ENGINES.iter().flat_map(|e| ["min", "max"].map(|c| (*e, c))).collect(), |&(e, c)| {
        let [with, without] = ["", "barometer = false"].map(|b| run_with(b, e, c, 90.0, 14.0, ""));
        without.idles(11.0, 14.0)?;
        // the same air and the same sensor for the manifold: the second one makes little difference
        let (a, b) = (with.mean(2, 11.0, 14.0), without.mean(2, 11.0, 14.0));
        println!("{e} {c}: plate at {a:.3} deg with, {b:.3} without");
        if a == b || (a - b).abs() > 0.05 * b { return Err(format!("{a:.3} and {b:.3} deg")); }
        Ok(())
    });
}
