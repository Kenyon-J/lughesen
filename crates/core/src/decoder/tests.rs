use super::*;

const CAM: f32 = 600.0;

/// 36-1, first tooth after the gap at 270 and 630, cam at 600 (the BOB wheel); 1 tick = 1 us.
fn cfg() -> DecoderConfig {
    DecoderConfig { teeth: 36, missing: 1, first_tooth_deg: 270.0, cam: Some(CamConfig { angle_deg: CAM, tol_deg: 30.0 }),
        gaps_to_sync: 2, sensor_delay_ticks: 0, stall_ticks: 500_000 }
}

/// Edges over `cycles` engine cycles from `start` degrees at a speed (degrees per tick) given by angle.
/// Returns (time, angle, is_cam).
fn edges(c: &DecoderConfig, start: f64, cycles: f64, t0: u32, speed: impl Fn(f64) -> f64) -> Vec<(Ticks, f64, bool)> {
    let pitch = 360.0 / c.teeth as f64;
    let (mut a, mut t, mut out) = (start, 0.0f64, Vec::new());
    let step = 0.05;
    let hits = |x: f64, at: f64, per: f64| ((x - at) / per).floor() != ((x + step - at) / per).floor();
    while a < start + cycles * 720.0 {
        t += step / speed(a);
        let now = Ticks(t0.wrapping_add(t as u32));
        if let Some(cam) = c.cam && hits(a, cam.angle_deg as f64, 720.0) {
            out.push((now, a + step, true));
        }
        if (0..c.teeth - c.missing).any(|k| hits(a, c.first_tooth_deg as f64 + k as f64 * pitch, 360.0)) {
            out.push((now, a + step, false));
        }
        a += step;
    }
    out
}

fn err(d: &Decoder, now: Ticks, truth: f64) -> Option<f64> {
    d.cycle_deg(now).map(|x| { let e = (x as f64 - truth).rem_euclid(720.0); e.min(720.0 - e) })
}

/// Feed edges; panic on any wrong position. Returns the angle at which the phase was first known.
fn feed(d: &mut Decoder, e: &[(Ticks, f64, bool)]) -> Option<f64> {
    let mut first = None;
    for &(t, a, cam) in e {
        if cam { d.on_cam_edge(t) } else { d.on_crank_edge(t); }
        if !cam && let Some(x) = err(d, t, a) {
            assert!(x < 0.2, "{x} deg off at {a}");
            first.get_or_insert(a);
        }
    }
    first
}

#[test]
fn syncs_from_any_start_angle_and_the_clock_may_wrap() {
    for start in (0..720).step_by(7) {
        for t0 in [0, u32::MAX - 100_000] {
            let mut d = Decoder::new(cfg()).unwrap();
            let e = edges(&cfg(), start as f64, 3.0, t0, |_| 0.0015); // 250 rpm
            let first = feed(&mut d, &e).expect("no sync");
            assert!(first - start as f64 <= 3.0 * 360.0 + 20.0, "start {start}: synced after {:.0}", first - start as f64);
            assert_eq!(d.counters(), Counters::default());
        }
    }
}

#[test]
fn a_cam_pulse_before_sync_gives_the_phase_with_the_second_gap() {
    // start just before the cam: cam 600, gaps end at 630 and 990; confirmed one tooth later
    let mut d = Decoder::new(cfg()).unwrap();
    let first = feed(&mut d, &edges(&cfg(), 560.0, 2.0, 0, |_| 0.0015)).unwrap();
    assert!((first - 1000.0).abs() < 1.0, "{first}");
}

#[test]
fn strong_ripple_does_not_lose_sync() {
    // +-40 % speed, three compressions per revolution
    let mut d = Decoder::new(cfg()).unwrap();
    let e = edges(&cfg(), 0.0, 6.0, 0, |a| 0.0012 * (1.0 + 0.4 * (a * 3.0).to_radians().sin()));
    feed(&mut d, &e).expect("no sync");
    assert_eq!(d.counters().sync_losses, 0);
}

#[test]
fn every_wheel_and_every_cam_angle() {
    for (teeth, missing) in [(36, 1), (60, 2), (36, 2), (24, 1), (12, 1)] {
        for cam in (0..720).step_by(45) {
            let c = DecoderConfig { teeth, missing, cam: Some(CamConfig { angle_deg: cam as f32 + 1.0, tol_deg: 30.0 }), ..cfg() };
            let mut d = Decoder::new(c).unwrap();
            assert!(feed(&mut d, &edges(&c, 100.0, 4.0, 0, |_| 0.006)).is_some(), "{teeth}-{missing} cam {cam}");
            assert_eq!(d.counters(), Counters::default(), "{teeth}-{missing} cam {cam}");
        }
    }
}

#[test]
fn a_dropped_tooth_costs_sync_and_never_gives_a_wrong_position() {
    let mut e = edges(&cfg(), 0.0, 8.0, 0, |_| 0.018);
    let k = e.iter().position(|x| x.1 > 1500.0 && !x.2).unwrap();
    e.remove(k);
    let mut d = Decoder::new(cfg()).unwrap();
    let mut lost = None;
    for (i, &(t, a, cam)) in e.iter().enumerate() {
        if cam { d.on_cam_edge(t); continue }
        if let Event::Lost(r) = d.on_crank_edge(t) {
            lost.get_or_insert((i, r));
        }
        assert!(err(&d, t, a).is_none_or(|x| x < 0.2), "at {a}");
    }
    assert_eq!(lost, Some((k + 1, LossReason::UnexpectedGap)));
    assert!(d.phased());
}

#[test]
fn a_tooth_lost_right_after_the_gap_is_not_taken_for_the_first() {
    // 200 ticks a tooth, then a gap and a lost tooth whose lengths just pass the gap test (430² > 2·200·410)
    for gaps_to_sync in [1, 2] {
        let mut d = Decoder::new(DecoderConfig { gaps_to_sync, cam: None, ..cfg() }).unwrap();
        let mut t = Ticks(0);
        let mut go = |d: &mut Decoder, p: u32| { t = t.add(p); d.on_crank_edge(t); d.crank_deg(t).is_some() };
        for _ in 0..2 {
            for _ in 0..34 { go(&mut d, 200); }
            go(&mut d, 400);
        }
        for _ in 0..34 { assert!(go(&mut d, 200)); }
        go(&mut d, 430);
        for p in [410, 210, 200, 200] { assert!(!go(&mut d, p), "position reported with the count one tooth out"); }
        // the wheel comes round (33 teeth were left from the lost one), and the next clean gap restores it
        for _ in 0..29 { assert!(!go(&mut d, 200)); }
        for _ in 0..3 {
            go(&mut d, 400);
            for _ in 0..34 { go(&mut d, 200); }
        }
        assert!(d.crank_deg(t).is_some());
    }
}

#[test]
fn an_extra_edge_costs_sync_at_the_latest_at_the_next_gap() {
    for frac in [0.1, 0.25, 0.5, 0.75, 0.9] {
        let mut e = edges(&cfg(), 0.0, 8.0, 0, |_| 0.018);
        let k = e.iter().position(|x| x.1 > 1400.0 && !x.2).unwrap();
        let mid = Ticks(e[k].0.0 + ((e[k + 1].0.0 - e[k].0.0) as f64 * frac) as u32);
        e.insert(k + 1, (mid, e[k].1, false));
        let mut d = Decoder::new(cfg()).unwrap();
        let mut lost = None;
        for (i, &(t, a, cam)) in e.iter().enumerate() {
            if cam { d.on_cam_edge(t); continue }
            if matches!(d.on_crank_edge(t), Event::Lost(_)) { lost.get_or_insert(a); }
            // the extra edge itself may look like an early tooth; nothing after it may be wrong
            if i != k + 1 { assert!(err(&d, t, a).is_none_or(|x| x < 0.2), "{frac}: {:?} at {a}", err(&d, t, a)); }
        }
        assert!(lost.is_some_and(|a| a < 1400.0 + 380.0), "{frac}: {lost:?}");
        assert!(d.phased());
        assert!(err(&d, e.last().unwrap().0, e.last().unwrap().1).unwrap() < 11.0);
    }
}

#[test]
fn a_stopped_engine_loses_sync_on_the_tick() {
    let e = edges(&cfg(), 0.0, 3.0, 0, |_| 0.018);
    let mut d = Decoder::new(cfg()).unwrap();
    feed(&mut d, &e);
    let t = e.last().unwrap().0;
    assert_eq!(d.on_tick(t.add(499_000)), Event::None);
    assert_eq!(d.on_tick(t.add(500_000)), Event::Lost(LossReason::Stall));
    assert!(!d.synced() && d.rpm(1_000_000) == 0.0 && d.counters().sync_losses == 0);
}

#[test]
fn cam_faults() {
    let split = |cam_shift: f64| {
        let c = cfg();
        let e = edges(&DecoderConfig { cam: Some(CamConfig { angle_deg: CAM + cam_shift as f32, tol_deg: 30.0 }), ..c }, 0.0, 4.0, 0, |_| 0.018);
        let mut d = Decoder::new(c).unwrap();
        for &(t, _, cam) in &e { if cam { d.on_cam_edge(t) } else { d.on_crank_edge(t); } }
        d
    };
    assert!(split(20.0).phased(), "inside the tolerance");
    let d = split(90.0);
    assert!(d.synced() && !d.phased() && d.counters().cam_misplaced > 0, "misplaced cam gives no phase");

    // the cam stops: phase stays, and the missing signal shows
    let mut d = Decoder::new(cfg()).unwrap();
    let e: Vec<_> = edges(&cfg(), 0.0, 6.0, 0, |_| 0.018).into_iter().filter(|x| !x.2 || x.1 < 1500.0).collect();
    feed(&mut d, &e);
    assert!(d.phased() && d.revs_since_cam() > 2);

    // a pulse in the other revolution contradicts the phase: position is withdrawn
    let mut d = Decoder::new(cfg()).unwrap();
    let e = edges(&cfg(), 0.0, 3.35, 0, |_| 0.018); // ends at 2412 = 252 deg in the cycle
    feed(&mut d, &e);
    assert!(d.phased());
    d.on_cam_edge(e.last().unwrap().0);
    assert!(d.synced() && !d.phased() && d.counters().cam_conflicts == 1);
}

#[test]
fn without_a_cam_only_the_crank_angle_is_reported() {
    let c = DecoderConfig { cam: None, ..cfg() };
    let e = edges(&c, 0.0, 2.0, 0, |_| 0.018);
    let mut d = Decoder::new(c).unwrap();
    for &(t, ..) in &e { d.on_crank_edge(t); }
    let (t, a, _) = *e.last().unwrap();
    assert!((d.crank_deg(t).unwrap() as f64 - a.rem_euclid(360.0)).abs() < 0.2);
    assert!(d.cycle_deg(t).is_none() && d.window().is_none());
}

#[test]
fn speed_window_and_sensor_delay() {
    let c = DecoderConfig { sensor_delay_ticks: 50, ..cfg() };
    // edges arrive 50 us late
    let e: Vec<_> = edges(&c, 0.0, 3.0, 0, |_| 0.018).into_iter().map(|(t, a, m)| (t.add(50), a, m)).collect();
    let mut d = Decoder::new(c).unwrap();
    for &(t, _, cam) in &e {
        if cam { d.on_cam_edge(t) } else { d.on_crank_edge(t); }
        if let Some(w) = d.window() {
            let at_gap = (w.angle_deg - 250.0).rem_euclid(360.0) < 0.1;
            assert_eq!(w.span_deg, if at_gap { 20.0 } else { 10.0 }, "{w:?}");
            assert_eq!(w.at.add(50), d.last.unwrap());
        }
    }
    assert!((d.rpm(1_000_000) - 3000.0).abs() < 15.0, "{}", d.rpm(1_000_000));
    // at the late edge the engine is already 0.9 deg past the tooth
    let (t, a, _) = *e.iter().rfind(|x| !x.2).unwrap();
    assert!(err(&d, t, a + 0.9).unwrap() < 0.2);
}

#[test]
fn bad_configurations_are_refused() {
    let bad = |c: DecoderConfig| Decoder::new(c).err().unwrap();
    assert_eq!(bad(DecoderConfig { missing: 0, ..cfg() }), ConfigError::Wheel);
    assert_eq!(bad(DecoderConfig { teeth: 4, ..cfg() }), ConfigError::Wheel);
    assert_eq!(bad(DecoderConfig { missing: 40, ..cfg() }), ConfigError::Wheel);
    assert_eq!(bad(DecoderConfig { first_tooth_deg: f32::NAN, ..cfg() }), ConfigError::Angle);
    assert_eq!(bad(DecoderConfig { cam: Some(CamConfig { angle_deg: 0.0, tol_deg: 180.0 }), ..cfg() }), ConfigError::Angle);
    assert_eq!(bad(DecoderConfig { gaps_to_sync: 0, ..cfg() }), ConfigError::Limits);
    assert_eq!(bad(DecoderConfig { stall_ticks: u32::MAX, ..cfg() }), ConfigError::Limits);
}

pub fn trigger() -> TriggerCal {
    TriggerCal { teeth: 36, missing: 1, edge: Edge::Falling, first_tooth_deg: 270.0, delay_us: 30.0,
        cam: Switch::on(CamCal { wheel: CamWheel::OneTooth, edge: Edge::Rising, angle_deg: CAM, tol_deg: 30.0 }) }
}

#[test]
fn the_wheel_settings_become_what_the_decoder_needs() {
    assert_eq!(trigger().decoder(1_000_000), DecoderConfig { sensor_delay_ticks: 30, stall_ticks: 250_000, ..cfg() });
    assert_eq!(trigger().decoder(240_000_000).sensor_delay_ticks, 7200);
    assert_eq!(TriggerCal { cam: Switch::off(), ..trigger() }.decoder(1_000_000).cam, None);
    assert_eq!((Edge::Rising.level(), Edge::Falling.level()), (Level::High, Level::Low));
}

/// Settings are checked in one place. What passes there must never be refused here.
#[test]
fn the_check_lets_through_exactly_the_wheels_that_can_be_decoded() {
    use lughesen_cal::Group;
    let mut good = 0;
    for teeth in 0..=255 {
        for missing in 0..=255 {
            let t = TriggerCal { teeth, missing, ..trigger() };
            let (ours, theirs) = (t.check().is_ok(), Decoder::new(t.decoder(100_000_000)).is_ok());
            assert_eq!(ours, theirs, "{teeth}-{missing}");
            good += ours as u32;
        }
    }
    assert!(good > 5000, "{good}");
    for (first_tooth_deg, angle_deg, tol_deg, delay_us) in [(0.0, 0.0, 1.0, 0.0), (720.0, 720.0, 179.0, 1000.0)] {
        let t = TriggerCal { first_tooth_deg, delay_us, cam: Switch::on(CamCal { angle_deg, tol_deg, ..trigger().cam.with }), ..trigger() };
        assert!(t.check().is_ok() && Decoder::new(t.decoder(1_000_000)).is_ok());
    }
    let named = |t: TriggerCal| t.check().unwrap_err().setting;
    assert_eq!(named(TriggerCal { teeth: 8, missing: 5, ..trigger() }), "trigger.teeth");
    assert_eq!(named(TriggerCal { cam: Switch::on(CamCal { tol_deg: 180.0, ..trigger().cam.with }), ..trigger() }), "trigger.cam.tol_deg");
}
