//! Electronic throttle position: spring compensation, the speed the target moves at, and PID on what is left, at 1 kHz.
//! Design: docs/firmware/2026-12-30-throttle-design.md. The pedal and throttle cross-checks a car needs are NOT here yet: for
//! the bench only.
use crate::sensors::Readings;
use lughesen_cal::settings;
use lughesen_hal::{Level, OutputId, OutputScheduler, Pwm};

settings! {
    /// The electronic throttle.
    pub struct ThrottleCal in "throttle." on Throttle {
        /// Plate angle per % of the throttle reading.
        pub deg_per_pct: f32 ["°/%", 0.1..=2.0; setup],
        /// The plate fully open.
        pub max_deg: f32 ["°", 10.0..=100.0; setup],
        /// Where the springs leave the plate.
        pub limp_deg: f32 ["°", 0.0..=45.0; setup],
        /// Motor volts that hold the plate against the springs just above that angle, and what each further degree adds.
        pub hold_open_v: (f32, f32) ["V", 0.0..=12.0; setup],
        /// The same just below it, closing.
        pub hold_close_v: (f32, f32) ["V", 0.0..=12.0; setup],
        /// Volts for each degree off the target.
        pub kp: f32 ["V/°", 0.0..=100.0; expert],
        /// The same for each second that it lasts.
        pub ki: f32 ["V/(° s)", 0.0..=1000.0; expert],
        /// Volts for each deg/s that the plate is too slow or too fast.
        pub kd: f32 ["V s/°", 0.0..=10.0; expert],
        /// How hard the plate is asked to speed up and to brake. More than a weak motor on a low battery can do, and the plate
        /// goes past its target.
        pub accel: f32 ["°/s²", 1000.0..=1000000.0; expert],
        /// How far the plate trails a moving target. Less than it needs to stop, and it goes past one that stops at once.
        pub trail_ms: f32 ["ms", 1.0..=100.0; expert],
        /// Smoothing of the speed signal.
        pub speed_ms: f32 ["ms", 0.0..=100.0; expert],
        /// Motor volts per deg/s: its back-EMF.
        pub back_v: f32 ["V s/°", 0.0..=1.0; expert],
        /// The most to apply beyond that: the current limit.
        pub max_v: f32 ["V", 0.1..=16.0; setup],
    }
    rules(s) { s.max_deg > s.limp_deg => "throttle.limp_deg" is "is not below max_deg" }
}

/// The integrator gives at most this.
const MAX_INTEGRAL_V: f32 = 4.0;
/// A target this far away is one to move to, not the sensor's noise.
const AWAY_DEG: f32 = 0.3;
/// Finding the closed stop: extra closing volts, how long the plate must rest, when to give up, largest believable offset.
const SEAT_V: f32 = 1.5;
const REST_MS: u16 = 40;
const GIVE_UP_MS: u16 = 600;
const MAX_ZERO_DEG: f32 = 3.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Zero { Seeking { ms: u16, rest_ms: u16, at: f32, mean: f32 }, Done }

pub struct Throttle {
    cal: ThrottleCal,
    zero: Zero,
    /// Reading at the closed stop.
    zero_deg: f32,
    last: Option<f32>,
    speed: f32,
    /// Where the plate should be by now. None: wherever it is.
    path: Option<Motion>,
    integral_v: f32,
}

/// An angle and how fast it moves, °/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Motion { deg: f32, speed: f32 }

impl Motion {
    /// A millisecond further on the way to `target`, no harder than `accel` and in time to stop there: at a speed in
    /// proportion to the distance when near, and at one that can still be braked when far.
    fn towards(self, target: f32, accel: f32, trail_ms: f32) -> Motion {
        let (off, per_s) = (target - self.deg, 1e3 / trail_ms);
        let (far, near) = (off.abs(), accel / (per_s * per_s));
        let fastest = if far <= near { per_s * far } else { libm::sqrtf(accel * (2.0 * far - near)) };
        let speed = self.speed + (fastest.copysign(off) - self.speed).clamp(-accel * 1e-3, accel * 1e-3);
        Motion { deg: self.deg + speed * 1e-3, speed }
    }
}

impl Throttle {
    pub fn new(cal: ThrottleCal) -> Self {
        Throttle { cal, zero: Zero::Seeking { ms: 0, rest_ms: 0, at: f32::MAX, mean: 0.0 }, zero_deg: 0.0, last: None, speed: 0.0, path: None, integral_v: 0.0 }
    }

    pub fn zero_deg(&self) -> f32 { self.zero_deg }
    pub fn seeking(&self) -> bool { self.zero != Zero::Done }

    fn hold(&self, deg: f32) -> f32 {
        let (c, d) = (&self.cal, deg - self.cal.limp_deg);
        // blend across the limp angle, where the springs change sides
        let f = (d / 0.5).clamp(-1.0, 1.0);
        if d >= 0.0 { f * c.hold_open_v.0 + c.hold_open_v.1 * d } else { f * c.hold_close_v.0 + c.hold_close_v.1 * d }
    }

    /// Plate angle for a share of the travel.
    pub fn deg(&self, pct: f32) -> f32 { (pct * self.cal.deg_per_pct).clamp(0.0, self.cal.max_deg) }

    /// What the position sensor would read with the plate left to its springs.
    pub fn limp_pct(&self) -> f32 { (self.cal.limp_deg + self.zero_deg) / self.cal.deg_per_pct }

    /// Every millisecond: motor volts, positive opening. None: leave the plate to its springs (no position signal).
    pub fn on_tick(&mut self, target_deg: f32, r: &Readings) -> Option<f32> {
        let c = self.cal;
        let Some(raw) = r.tps_pct.map(|p| p * c.deg_per_pct) else {
            (self.last, self.speed, self.path, self.integral_v) = Default::default();
            return None;
        };
        let deg = raw - self.zero_deg;
        let target = target_deg.clamp(0.0, c.max_deg);
        self.speed += ((deg - self.last.unwrap_or(deg)) * 1e3 - self.speed) / (1.0 + c.speed_ms);
        self.last = Some(deg);
        if let Some(v) = self.seek(raw, r.rpm > 0.0) { return Some(v); }
        // the wire may be breaking: only hold until the sensor code has made up its mind
        if r.tps_suspect { self.path = None; return Some(self.hold(deg).clamp(-c.max_v, c.max_v)); }
        let off = target - deg;
        // force stored against a stop would hold the plate back when it has to leave; friction turns round with it as well
        if off.abs() > AWAY_DEG && off * self.integral_v < 0.0 { self.integral_v = 0.0; }
        let path = self.path.unwrap_or(Motion { deg, speed: self.speed }).towards(target, c.accel, c.trail_ms);
        self.path = Some(path);
        let e = path.deg - deg;
        let back = c.back_v * self.speed;
        let limit = |v: f32| v.clamp(back - c.max_v, back + c.max_v).clamp(-r.battery_v, r.battery_v);
        let pd = self.hold(deg) + c.back_v * path.speed + c.kp * e + c.kd * (path.speed - self.speed);
        let v = pd + self.integral_v;
        if limit(v) == v {
            self.integral_v = (self.integral_v + c.ki * e * 1e-3).clamp(-MAX_INTEGRAL_V, MAX_INTEGRAL_V);
        }
        Some(limit(pd + self.integral_v))
    }

    /// At key-on, with the engine at rest, press the plate shut to learn what the sensor reads there.
    fn seek(&mut self, raw: f32, turning: bool) -> Option<f32> {
        let Zero::Seeking { ms, rest_ms, at, mean } = &mut self.zero else { return None };
        *ms += 1;
        if (raw - *at).abs() > 0.3 { (*rest_ms, *at, *mean) = (0, raw, 0.0); }
        *rest_ms += 1;
        *mean += (raw - *mean) / *rest_ms as f32;
        if *rest_ms >= REST_MS && mean.abs() < MAX_ZERO_DEG { (self.zero_deg, self.zero) = (*mean, Zero::Done); }
        else if turning || *ms >= GIVE_UP_MS { self.zero = Zero::Done; }
        if self.zero == Zero::Done { self.last = Some(raw - self.zero_deg); return None; }
        // against the full closing spring wherever the plate is: near the limp angle it holds itself, and would only creep
        Some((self.hold(0.0) - SEAT_V).clamp(-self.cal.max_v, 0.0))
    }
}

/// The board's motor bridge: two direction pins and a duty.
pub struct Bridge { open: OutputId, close: OutputId, pwm: OutputId }

impl Bridge {
    pub fn find() -> Option<Self> {
        Some(Bridge { open: OutputId::find("DBW_INA")?, close: OutputId::find("DBW_INB")?, pwm: OutputId::find("DBW_PWM")? })
    }

    /// `volts`: positive opens. None lets the springs have the plate.
    pub fn drive<H: OutputScheduler + Pwm>(&self, hal: &mut H, volts: Option<f32>, battery_v: f32) {
        let v = volts.unwrap_or(0.0);
        let on = |yes| if yes { Level::High } else { Level::Low };
        hal.set_now(self.open, on(v > 0.0));
        hal.set_now(self.close, on(v < 0.0));
        hal.set_pwm(self.pwm, (v.abs() / battery_v.max(1.0)).min(1.0));
    }
}

#[cfg(test)]
pub(crate) mod tests;
