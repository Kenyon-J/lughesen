use super::*;

pub fn cal() -> ThrottleCal {
    ThrottleCal { deg_per_pct: 0.83, max_deg: 83.0, limp_deg: 7.0, hold_open_v: (0.85, 0.007), hold_close_v: (0.5, 0.018), kp: 1.57, ki: 17.5, kd: 0.028, accel: 40_000.0, trail_ms: 8.0,
        speed_ms: 2.0, back_v: 0.0072, max_v: 11.0 }
}

/// Motor, gear, springs and friction, by hand; a sensor that reads `offset` too much.
#[derive(Clone, Copy)]
struct Plate { deg: f32, speed: f32, offset: f32, build: Build, battery_v: f32 }

/// Inertia kg m2, friction Nm, winding ohm: the ranges of the bench's Bosch throttle.
#[derive(Clone, Copy, Debug)]
struct Build { inertia: f32, friction: f32, ohm: f32 }
const TYPICAL: Build = Build { inertia: 1.5e-3, friction: 0.04, ohm: 1.4 };
const BUILDS: [Build; 3] = [Build { inertia: 1.2e-3, friction: 0.03, ohm: 1.15 }, TYPICAL, Build { inertia: 1.8e-3, friction: 0.06, ohm: 1.6 }];

/// Where the plate meets its open stop: a little before the settings say, as half of all throttles do.
const OPEN_STOP: f32 = 82.0;

impl Plate {
    fn step(&mut self, v: f32) {
        for _ in 0..50 {
            let amps = (v - 0.0072 * self.speed) / self.build.ohm;
            let spring = if self.deg > 7.0 { -0.25 - 0.0021 * (self.deg - 7.0) } else { 0.15 + 0.0052 * (7.0 - self.deg) };
            let (drive, dt) = (0.4136 * amps + spring, 2e-5f32);
            if self.speed.abs() < 0.1 && drive.abs() < self.build.friction { self.speed = 0.0; continue; }
            let friction = self.build.friction * if self.speed != 0.0 { self.speed.signum() } else { drive.signum() };
            self.speed += (drive - friction) / self.build.inertia * 57.3 * dt;
            self.deg += self.speed * dt;
            if !(0.0..=OPEN_STOP).contains(&self.deg) { (self.deg, self.speed) = (self.deg.clamp(0.0, OPEN_STOP), 0.0); }
        }
    }
    fn seen(&self, rpm: f32) -> Readings { Readings { tps_pct: Some((self.deg + self.offset) / 0.83), battery_v: self.battery_v, rpm, ..Readings::default() } }
}

#[test]
fn learns_the_closed_stop_then_follows_the_target() {
    for offset in [-0.9, 0.0, 0.9] {
        let (mut t, mut p) = (Throttle::new(cal()), Plate { deg: 7.0, speed: 0.0, offset, build: TYPICAL, battery_v: 13.5 });
        let mut ms = 0;
        while t.seeking() { p.step(t.on_tick(1.0, &p.seen(0.0)).unwrap()); ms += 1; }
        assert!(ms < 300 && (t.zero_deg() - offset).abs() < 0.05, "{ms} ms, {} for {offset}", t.zero_deg());
        for (target, settle) in [(0.8, 300), (1.5, 300), (60.0, 500), (7.0, 300), (3.0, 300)] {
            for _ in 0..settle { p.step(t.on_tick(target, &p.seen(800.0)).unwrap()); }
            assert!((p.deg - target).abs() < 0.15, "{} for {target}", p.deg);
        }
    }
}

#[test]
fn lets_go_without_a_position_and_does_not_seek_while_turning() {
    let mut t = Throttle::new(cal());
    let p = Plate { deg: 7.0, speed: 0.0, offset: 0.0, build: TYPICAL, battery_v: 13.5 };
    assert!(t.on_tick(10.0, &p.seen(900.0)).unwrap() > 0.0 && !t.seeking());
    assert_eq!(t.on_tick(10.0, &Readings { tps_pct: None, ..p.seen(900.0) }), None);
    let held = t.on_tick(80.0, &Readings { tps_suspect: true, ..p.seen(900.0) }).unwrap();
    assert!(held.abs() < 1.0, "{held}");
}

/// Every build, on a good battery and on a weak one.
fn plates() -> impl Iterator<Item = Plate> {
    BUILDS.into_iter().flat_map(|build| [13.5, 9.0].map(|battery_v| Plate { deg: 7.0, speed: 0.0, offset: 0.0, build, battery_v }))
}

/// Held at `from` for two seconds, then the target goes to `to` in `ms` and stays there.
struct Followed { trails: f32, past: f32, there_ms: usize }

fn follow(mut p: Plate, from: f32, to: f32, ms: usize) -> Followed {
    let mut t = Throttle::new(cal());
    while t.seeking() { p.step(t.on_tick(1.0, &p.seen(0.0)).unwrap()); }
    for _ in 0..2000 { p.step(t.on_tick(from, &p.seen(800.0)).unwrap()); }
    let way = (to - from).signum();
    let mut f = Followed { trails: 0.0, past: 0.0, there_ms: usize::MAX };
    for i in 1..=ms + 500 {
        let target = from + (to - from) * (i as f32 / ms as f32).min(1.0);
        p.step(t.on_tick(target, &p.seen(800.0)).unwrap());
        // it has to get going first
        if i > 30 && i <= ms { f.trails = f.trails.max((target - p.deg) * way); }
        f.past = f.past.max((p.deg - to) * way);
        if (p.deg - to).abs() < 1.0 { f.there_ms = f.there_ms.min(i); }
    }
    assert!((p.deg - to).abs() < 0.15, "{} for {to}", p.deg);
    f
}

#[test]
fn follows_a_moving_target() {
    for (from, to, ms) in [(70.0, 20.0, 200), (20.0, 70.0, 200), (70.0, 20.0, 500), (30.0, 2.0, 200), (2.0, 30.0, 200)] {
        for p in plates() {
            let (what, f) = (format!("{from} to {to} in {ms} ms, {:?}, {} V", p.build, p.battery_v), follow(p, from, to, ms));
            // as long behind as it is told to be
            let trail = (to - from).abs() / ms as f32 * cal().trail_ms;
            assert!(f.trails < trail + 0.3 && f.past < 0.3, "{what}: trails by {}, goes past by {}", f.trails, f.past);
        }
    }
}

/// No motor follows a pedal let go in a hundredth of a second. It must still stop where it should.
#[test]
fn a_target_faster_than_the_motor_is_not_passed() {
    for (from, to, ms) in [(10.0, 60.0, 1), (60.0, 10.0, 1), (70.0, 2.0, 1), (3.0, 12.0, 1), (83.0, 45.0, 32)] {
        for p in plates() {
            let (what, f) = (format!("{from} to {to} in {ms} ms, {:?}, {} V", p.build, p.battery_v), follow(p, from, to, ms));
            assert!(f.there_ms < 100 && f.past < 1.0, "{what}: there in {} ms, past by {}", f.there_ms, f.past);
        }
    }
}

/// The plate cannot get to the target, and the longer it rests against the stop the more it would be pressed.
#[test]
fn stores_no_force_against_a_stop() {
    for (open, stop) in plates().zip(plates()) {
        let free = follow(open, 78.0, 20.0, 300);
        let pressed = follow(stop, 83.0, 20.0, 300);
        assert!((pressed.trails - free.trails).abs() < 0.3 && (pressed.past - free.past).abs() < 0.2,
            "trails by {} and goes past by {}, {} and {} from the stop", free.trails, free.past, pressed.trails, pressed.past);
    }
}

#[test]
fn a_path_never_asks_for_more_than_it_may_and_stops_at_its_target() {
    let (accel, trail_ms) = (40_000.0, 8.0);
    for to in [0.5, 5.0, 80.0] {
        let mut m = Motion::default();
        for _ in 0..300 {
            let next = m.towards(to, accel, trail_ms);
            assert!((next.speed - m.speed).abs() <= accel * 1.001e-3 && next.deg <= to + 0.01, "{m:?} to {next:?}, for {to}");
            m = next;
        }
        assert!((m.deg - to).abs() < 0.01 && m.speed.abs() < 0.1, "{m:?} for {to}");
    }
}

/// Springs stiffer than the settings say, and a sensor that shivers: the integrator has to carry the difference, and keep it.
#[test]
fn holds_still_with_other_springs_and_a_noisy_sensor() {
    let soft = ThrottleCal { hold_open_v: (0.25, 0.007), ..cal() };
    let (mut t, mut p) = (Throttle::new(soft), plates().nth(2).unwrap());
    while t.seeking() { p.step(t.on_tick(1.0, &p.seen(0.0)).unwrap()); }
    let mut worst = 0.0f32;
    for i in 0..3000 {
        let shiver = [0.12, -0.05, -0.12, 0.05][i % 4];
        let seen = Plate { offset: shiver, ..p }.seen(800.0);
        p.step(t.on_tick(30.0, &seen).unwrap());
        if i > 1000 { worst = worst.max((p.deg - 30.0).abs()); }
    }
    assert!(worst < 0.15, "{worst} off");
}

/// While the position is in doubt or lost, the plate goes where its springs take it. The way on starts there.
#[test]
fn takes_over_gently_when_the_position_returns() {
    for lost in [false, true] {
        let (mut t, mut p) = (Throttle::new(cal()), plates().nth(2).unwrap());
        while t.seeking() { p.step(t.on_tick(1.0, &p.seen(0.0)).unwrap()); }
        for _ in 0..500 { p.step(t.on_tick(60.0, &p.seen(800.0)).unwrap()); }
        for _ in 0..100 { t.on_tick(60.0, &Readings { tps_suspect: !lost, tps_pct: p.seen(800.0).tps_pct.filter(|_| !lost), ..p.seen(800.0) }); }
        p.deg = 7.0;
        // the first reading back is still in doubt
        t.on_tick(60.0, &Readings { tps_suspect: true, ..p.seen(800.0) });
        for _ in 0..20 { t.on_tick(60.0, &Readings { tps_suspect: !lost, tps_pct: p.seen(800.0).tps_pct.filter(|_| !lost), ..p.seen(800.0) }); }
        let v = t.on_tick(60.0, &p.seen(800.0)).unwrap();
        assert!(v.abs() < 4.0, "{v} V at once, lost: {lost}");
    }
}

/// A plate that has to work against the limit all the way must not arrive with force to spare.
#[test]
fn a_motor_at_its_limit_stores_nothing() {
    let (mut t, mut p) = (Throttle::new(ThrottleCal { accel: 400_000.0, ..cal() }), plates().last().unwrap());
    while t.seeking() { p.step(t.on_tick(1.0, &p.seen(0.0)).unwrap()); }
    for _ in 0..25 { p.step(t.on_tick(80.0, &p.seen(800.0)).unwrap()); }
    assert!(p.deg < 60.0 && t.integral_v.abs() < 0.5, "{} V at {}", t.integral_v, p.deg);
}
