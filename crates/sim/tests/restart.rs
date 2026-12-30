//! Hot restarts: the engine has stood with the key off, and its heat has crept into the injectors and the air sensor.
//! Design: docs/bench/2026-12-30-heat-soak-design.md, docs/firmware/2026-12-30-hot-restart-design.md.
mod by_wire;
use by_wire::*;

/// A restart after so many minutes, of an engine that was shut off at 90 degC in air of 25.
fn restart(e: &str, c: &str, minutes: f64, remembered: bool, seconds: f64, then: &str) -> Run {
    run_with(&format!("soak = {{ minutes = {minutes:.1}, remembered = {remembered} }}"), e, c, 90.0, seconds, then)
}

fn cases(minutes: &[f64]) -> Vec<(&'static str, &'static str, f64)> { everywhere(minutes) }

/// The injectors are timed by a clock. Without it the air sensor must do, and does if it sits on the hot engine; if it sits in a pipe
/// that only gets half as warm, much of the correction is lost.
#[test]
fn the_stand_is_timed_by_the_clock_or_else_by_the_air_sensor() {
    all(ENGINES.to_vec(), |&e| {
        let run = |clock: bool, sensor: f64| {
            let r = run_with(&format!("soak = {{ minutes = 30.0, clock = {clock} }}"), e, "typ", 90.0, 10.0, &format!("[[margin]]\nparam = \"engine.soak.sensor_share\"\nk = {sensor:.1}\n"));
            r.sound().map(|_| lambda(&r, 5.0, 10.0).0)
        };
        let [near, far, no_clock, neither] = [run(true, 0.0)?, run(true, -1.0)?, run(false, 0.0)?, run(false, -1.0)?];
        println!("{e}: with the clock {near:.2}, sensor far off {far:.2}; without {no_clock:.2}, sensor far off {neither:.2}");
        if (near - far).abs() > 0.02 || (near - no_clock).abs() > 0.02 || neither < far + 0.04 { return Err(format!("{near:.2} {far:.2} {no_clock:.2} {neither:.2}")); }
        Ok(())
    });
}

/// The pump's whole flow passes the injectors on its way back to the tank, and they are cool again much sooner.
#[test]
fn restarts_with_a_return_line() {
    all(cases(&[30.0]), |&(e, c, minutes)| {
        let r = run_with(&format!("fuel_system = \"return\"\nsoak = {{ minutes = {minutes:.1} }}"), e, c, 90.0, 60.0, "");
        let (first, later) = (lambda(&r, 5.0, 10.0).0, lambda(&r, 50.0, 60.0).0);
        println!("{e} {c}: lambda {first:.2}, then {later:.2}");
        r.sound()?;
        // a firmware that knew nothing of the return line would still be correcting for hot injectors
        if c == "typ" && later < 0.96 { return Err(format!("still at lambda {later:.2} after a minute")); }
        // the injectors of the last corner cool half as fast as the tune believes
        let most = if c == "max" { 1.2 } else { 1.0 };
        // one: among the first charges of the worst LS1
        if missed(&r, "lean") > 1 || !(0.85..most).contains(&first) || !(0.9..1.06).contains(&later) { return Err(format!("lambda {first:.2}, then {later:.2}")); }
        Ok(())
    });
}

/// Mean lambda, and the leanest single charge.
fn lambda(r: &Run, t0: f64, t1: f64) -> (f64, f64) {
    let v: Vec<f64> = r.charges.iter().filter(|c| c.t >= t0 && c.t < t1).map(|c| c.lambda.min(3.0)).collect();
    (v.iter().sum::<f64>() / v.len() as f64, v.iter().copied().fold(0.0, f64::max))
}

fn missed(r: &Run, why: &str) -> usize { r.charges.iter().filter(|c| c.misfire == why).count() }

#[test]
fn a_hot_engine_starts_and_idles_after_any_stand() {
    // after two hours the coolant is at 40 to 60 degC, where walls unlike the tune's flood any start (`film_in_play`)
    let cases = cases(&[0.0, 3.0, 10.0, 20.0, 30.0, 60.0, 120.0]).into_iter().filter(|c| c.1 == "typ" || c.2 < 120.0);
    all(cases.collect(), |&(e, c, minutes)| {
        let r = restart(e, c, minutes, true, 22.0, "");
        let ((at_first, _), (mean, leanest)) = (lambda(&r, 2.0, 3.0), lambda(&r, 5.0, 22.0));
        let (lean, rich) = (missed(&r, "lean"), missed(&r, "rich"));
        println!("{e} {c} {minutes:.0} min: lambda {at_first:.2}, then {mean:.2}, leanest {leanest:.2}; misfires {lean} lean, {rich} rich; {:.0} rpm for {:.0}", r.mean(1, 15.0, 22.0), r.target);
        r.sound()?;
        // after an hour or two the coolant has cooled, and the idle is faster for it
        let (rpm, faster) = (r.mean(1, 15.0, 22.0), if minutes > 30.0 { 200.0 } else { 30.0 });
        if rpm < r.target - 30.0 || rpm > r.target + faster { return Err(format!("{rpm:.0} rpm for {:.0}", r.target)); }
        if lean > 0 || rich > 12 { return Err(format!("misfires: {lean} lean, {rich} rich")); }
        if !(0.85..1.12).contains(&mean) { return Err(format!("lambda {mean:.2}")); }
        Ok(())
    });
}

/// What the correction is for: the same restarts by a firmware that has forgotten the shut-off. Keeps the bench honest too.
#[test]
fn a_forgotten_stand_leaves_the_engine_lean() {
    all(ENGINES.to_vec(), |&e| {
        let [(knows, _), (forgot, _)] = [true, false].map(|k| lambda(&restart(e, "typ", 30.0, k, 10.0, ""), 5.0, 10.0));
        let worst = restart(e, "max", 30.0, false, 10.0, "");
        println!("{e}: lambda {knows:.2} against {forgot:.2}; with the worst parts {:.2} and {} misfires", lambda(&worst, 5.0, 10.0).0, missed(&worst, "lean"));
        if forgot < knows + 0.12 || forgot < 1.08 || missed(&worst, "lean") == 0 { return Err("the stand does nothing".into()); }
        // the hot manifold thins the air, which the firmware leaves out: some 3 % richer than the 0.96 to 0.97 without it
        if knows > 0.95 { return Err("the manifold does nothing".into()); }
        Ok(())
    });
}

/// Straight off: full pedal seconds after a restart, when the injectors matter most.
#[test]
fn pulls_away_after_a_hot_restart() {
    all(cases(&[30.0]), |&(e, c, minutes)| {
        let go = [(6.0, 1500.0, 0.0), (6.5, 2500.0, 0.0), (6.6, 2500.0, 100.0), (12.0, 4500.0, 100.0)].map(|(at, rpm, p)| segment(at, &format!("pedal = {p:.1}\nload = {{ mode = \"speed_hold\", rpm = {rpm:.1} }}")));
        let r = restart(e, c, minutes, true, 12.0, &go.concat());
        let (mean, leanest) = lambda(&r, 7.5, 12.0);
        println!("{e} {c}: full load at lambda {mean:.2}, leanest {leanest:.2}");
        r.sound()?;
        // the table asks for 0.88; winter petrol in the hottest injectors boils more than any fixed tune can know
        let most = if c == "max" { (1.15, 1.25) } else { (0.95, 1.0) };
        if mean < 0.75 || mean > most.0 || leanest > most.1 { return Err(format!("lambda {mean:.2}, leanest {leanest:.2}")); }
        // the fuel was off until the pedal went down
        let missed = r.misfires.iter().filter(|t| **t > 7.5).count();
        if missed > 0 { return Err(format!("{missed} misfires")); }
        Ok(())
    });
}

/// Shut off again seconds after the restart, and started once more: the firmware saw that stop itself.
#[test]
fn restarts_twice() {
    all(cases(&[30.0]), |&(e, c, minutes)| {
        let again = segment(8.0, "key = false\nexpect_running = false") + &segment(13.0, "key = true") + &segment(13.5, "starter = true") + &segment(16.0, "starter = false\nexpect_running = true");
        let r = restart(e, c, minutes, true, 26.0, &again);
        let ((first, _), (second, _)) = (lambda(&r, 5.0, 8.0), lambda(&r, 18.0, 26.0));
        println!("{e} {c}: lambda {first:.2}, then {second:.2}; stood still at {:.0} rpm", r.lowest(11.0, 13.0));
        r.sound()?;
        if r.lowest(11.0, 13.0) > 0.0 || (first - second).abs() > 0.06 { return Err(format!("lambda {first:.2}, then {second:.2}")); }
        Ok(())
    });
}

/// The air sensor fails while its heat is still being counted out.
#[test]
fn an_air_sensor_that_fails_after_the_restart_does_no_harm() {
    all(ENGINES.to_vec(), |&e| {
        let r = restart(e, "typ", 30.0, true, 15.0, "[[sensor_fault]]\nnet = \"AN3\"\nkind = \"open\"\nat = \"6s\"\n");
        let ((before, _), (after, _)) = (lambda(&r, 5.0, 6.0), lambda(&r, 8.0, 15.0));
        println!("{e}: lambda {before:.2}, then {after:.2}");
        r.sound()?;
        if (before - after).abs() > 0.06 { return Err(format!("lambda {before:.2}, then {after:.2}")); }
        Ok(())
    });
}

/// With the engine stopped and the key on, the throttle rests about where it was: the manifold has filled, and the air pressure
/// that the firmware then measures is that of the air.
#[test]
fn the_throttle_stays_put_while_the_engine_stands() {
    all(cases(&[0.0]), |&(e, c, _)| {
        let r = run_with("", e, c, 90.0, 14.0, &segment(8.0, "key = false\nexpect_running = false"));
        let most = r.between(8.0, 14.0).map(|x| x[2]).fold(0.0, f64::max);
        println!("{e} {c}: {most:.1} degrees at most");
        r.sound()?;
        if most > 12.0 { return Err(format!("{most:.1} degrees open")); }
        Ok(())
    });
}
