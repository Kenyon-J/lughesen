use super::*;

fn cal() -> ThrottleCal {
    ThrottleCal { deg_per_pct: 0.83, max_deg: 83.0, limp_deg: 7.0, hold_open_v: (0.85, 0.007), hold_close_v: (0.5, 0.018), kp: 1.57, ki: 17.5, kd: 0.028,
        speed_ms: 2.0, back_v: 0.0072, max_v: 11.0 }
}

/// Motor, gear, springs and friction, by hand; a sensor that reads `offset` too much.
struct Plate { deg: f32, speed: f32, offset: f32 }

impl Plate {
    fn step(&mut self, v: f32) {
        for _ in 0..50 {
            let amps = (v - 0.0072 * self.speed) / 1.4;
            let spring = if self.deg > 7.0 { -0.25 - 0.0021 * (self.deg - 7.0) } else { 0.15 + 0.0052 * (7.0 - self.deg) };
            let (drive, dt) = (0.4136 * amps + spring, 2e-5f32);
            if self.speed.abs() < 0.1 && drive.abs() < 0.04 { self.speed = 0.0; continue; }
            let friction = 0.04 * if self.speed != 0.0 { self.speed.signum() } else { drive.signum() };
            self.speed += (drive - friction) / 1.5e-3 * 57.3 * dt;
            self.deg += self.speed * dt;
            if self.deg < 0.0 { (self.deg, self.speed) = (0.0, 0.0); }
        }
    }
    fn seen(&self, rpm: f32) -> Readings { Readings { tps_pct: Some((self.deg + self.offset) / 0.83), battery_v: 13.5, rpm, ..Readings::default() } }
}

#[test]
fn learns_the_closed_stop_then_follows_the_target() {
    for offset in [-0.9, 0.0, 0.9] {
        let (mut t, mut p) = (Throttle::new(cal()).unwrap(), Plate { deg: 7.0, speed: 0.0, offset });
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
    let mut t = Throttle::new(cal()).unwrap();
    let p = Plate { deg: 7.0, speed: 0.0, offset: 0.0 };
    assert!(t.on_tick(10.0, &p.seen(900.0)).unwrap() > 0.0 && !t.seeking());
    assert_eq!(t.on_tick(10.0, &Readings { tps_pct: None, ..p.seen(900.0) }), None);
    let held = t.on_tick(80.0, &Readings { tps_suspect: true, ..p.seen(900.0) }).unwrap();
    assert!(held.abs() < 1.0, "{held}");
}
