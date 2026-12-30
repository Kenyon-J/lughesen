//! Crank and cam decoder: missing-tooth crank wheel plus one cam pulse per cycle.
//! Design and the measurements behind it: docs/firmware/2026-12-29-crank-decoder-design.md.
use crate::status::Sync;
use lughesen_cal::{Switch, choice, settings};
use lughesen_hal::{Level, Ticks};

/// Most tooth positions on a wheel.
pub const MAX_TEETH: usize = 128;

/// Gaps in a row before a position is believed. With one, a tooth that a weak sensor dropped would pass for the gap.
const GAPS_TO_SYNC: u8 = 2;
/// No crank edge for this share of a second: the engine has stopped.
const STALL_HZ: u32 = 4;

/// Which edge of a sensor's signal marks the tooth.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Edge { #[default] Rising, Falling }
choice!(Edge { Rising = "rising", Falling = "falling" });

impl Edge {
    /// The input's level just after it.
    pub fn level(self) -> Level { match self { Edge::Rising => Level::High, Edge::Falling => Level::Low } }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CamWheel { #[default] OneTooth, HalfMoon }
choice!(CamWheel { OneTooth = "one tooth", HalfMoon = "half moon" });

settings! {
    /// Camshaft sensor: which of the two turns of the crank it is. Off: that is never known, and nothing is injected or fired.
    pub struct CamCal in "trigger.cam." on Trigger {
        /// A half moon covers half a turn of the camshaft. Both kinds are read by their edge so far; the level of a half moon could
        /// tell the turn sooner.
        pub wheel: CamWheel ["", 0.0..=1.0; setup],
        /// The one that comes at `angle_deg`. The other is ignored.
        pub edge: Edge ["", 0.0..=1.0; setup],
        /// Where that edge comes, after the compression TDC of the cylinder that fires first.
        pub angle_deg: f32 ["°", 0.0..=720.0; setup],
        /// An edge further than this from there is ignored: tolerance of the sensor, and the range of a variable camshaft.
        pub tol_deg: f32 ["°", 1.0..=179.0; setup, expert],
    }
}

settings! {
    /// Crankshaft wheel and sensor.
    pub struct TriggerCal in "trigger." on Trigger {
        /// Places for teeth on the crank wheel, the missing ones included: 36 for a 36-1.
        pub teeth: u8 ["", 5.0..=128.0; setup],
        /// Teeth missing side by side: 1 for a 36-1.
        pub missing: u8 ["", 1.0..=124.0; setup],
        /// The middle of the tooth for a magnetic sensor, usually the falling one.
        pub edge: Edge ["", 0.0..=1.0; setup],
        /// Where that edge of the first tooth after the gap comes, after the compression TDC of the cylinder that fires first. In
        /// either turn. To be checked with a timing light.
        pub first_tooth_deg: f32 ["°", 0.0..=720.0; setup],
        /// How late the sensor and its input are, at any speed. If the spark drifts later as the engine turns faster: more.
        pub delay_us: f32 ["µs", 0.0..=1000.0; setup, expert],
        pub cam: Switch<CamCal>,
    }
    rules(s) {
        s.teeth >= s.missing.saturating_add(4) => teeth is "leaves fewer than four real teeth",
    }
}

impl TriggerCal {
    /// For a clock of `hz`.
    pub fn decoder(&self, hz: u32) -> DecoderConfig {
        DecoderConfig { teeth: self.teeth as u16, missing: self.missing as u16, first_tooth_deg: self.first_tooth_deg,
            cam: self.cam.get().map(|c| CamConfig { angle_deg: c.angle_deg, tol_deg: c.tol_deg }),
            gaps_to_sync: GAPS_TO_SYNC, sensor_delay_ticks: (self.delay_us * (hz as f32 * 1e-6) + 0.5) as u32, stall_ticks: hz / STALL_HZ }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CamConfig {
    /// Engine-cycle angle of the cam pulse's active edge.
    pub angle_deg: f32,
    /// A pulse further than this from `angle_deg` is ignored (sensor tolerance, and the range of a variable cam).
    pub tol_deg: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecoderConfig {
    /// Tooth positions on the wheel, the missing ones included (36 for a 36-1).
    pub teeth: u16,
    pub missing: u16,
    /// Engine-cycle angle of the active edge of the first tooth after the gap (either revolution).
    pub first_tooth_deg: f32,
    pub cam: Option<CamConfig>,
    /// Gaps in a row, correctly spaced, before a position is reported.
    pub gaps_to_sync: u8,
    /// Constant delay of the crank sensor and its input circuit.
    pub sensor_delay_ticks: u32,
    /// No crank edge for this long means the engine has stopped. At most 2^30.
    pub stall_ticks: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    /// Fewer than four real teeth, no gap, or more than `MAX_TEETH`.
    Wheel,
    /// An angle or a tolerance is not a number, or the tolerance is outside 0..180.
    Angle,
    /// `stall_ticks` is zero or above 2^30, `gaps_to_sync` is zero, or the sensor delay is not below the stall time.
    Limits,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LossReason {
    /// A gap where the tooth count expects a tooth.
    UnexpectedGap,
    /// No gap where the tooth count expects one.
    MissingGap,
    /// No crank edge within `stall_ticks`.
    Stall,
}

/// What an edge or a tick changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    None,
    /// In step with the wheel; `crank_deg` and `window` give positions whenever the tooth count is certain.
    Synced,
    /// A reported position is no longer valid: cancel what was scheduled from it.
    Lost(LossReason),
}

/// The stretch from the last crank edge to the next, for scheduling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToothWindow {
    /// When the tooth passed (sensor delay removed).
    pub at: Ticks,
    /// Engine-cycle angle of the tooth, 0..720.
    pub angle_deg: f32,
    /// Angle to the next tooth (wider in front of the gap).
    pub span_deg: f32,
    pub ticks_per_deg: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// Losses of a reported position while turning (stalls excluded).
    pub sync_losses: u16,
    /// Cam pulses at an angle where none belongs.
    pub cam_misplaced: u16,
    /// Cam pulses that contradicted the known revolution.
    pub cam_conflicts: u16,
}

/// The tooth count is in doubt: no position is reported until it is proven.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Hold {
    None,
    /// Until the next edge, whose gap test settles it.
    Edge,
    /// Until a gap turns up where the count puts it.
    Gap,
}

pub struct Decoder {
    cfg: DecoderConfig,
    pitch: f32,
    /// Real teeth per revolution.
    real: u16,
    last: Option<Ticks>,
    /// The last three intervals, oldest first; 0 = not seen yet.
    hist: [u32; 3],
    /// Ticks per tooth pitch.
    period: u32,
    /// Consecutive good gaps; 0 = searching.
    gaps: u8,
    hold: Hold,
    /// Teeth since the first tooth after the gap.
    tooth: u16,
    /// Revolution of the cycle (0 = the one `first_tooth_deg` names).
    rev: Option<u8>,
    /// Crank edges since a cam pulse that arrived while searching.
    cam_edges_ago: Option<u16>,
    revs_since_cam: u8,
    counters: Counters,
    /// When each tooth last passed, and how many edges in a row have been filed.
    stamps: [Ticks; MAX_TEETH],
    filed: u16,
    /// One revolution ago: when the current tooth passed, and the one before it.
    here: Ticks,
    before: Ticks,
}

fn bump(n: &mut u16) { *n = n.saturating_add(1); }

/// Fold into 0..`m`. `core` has no float remainder that is always positive.
pub(crate) fn wrap(a: f32, m: f32) -> f32 {
    let r = a % m;
    if r < 0.0 { r + m } else { r }
}

impl Decoder {
    pub fn new(cfg: DecoderConfig) -> Result<Self, ConfigError> {
        if cfg.missing == 0 || cfg.teeth as usize > MAX_TEETH || cfg.missing >= cfg.teeth || cfg.teeth - cfg.missing < 4 {
            return Err(ConfigError::Wheel);
        }
        let cam_ok = cfg.cam.is_none_or(|c| c.angle_deg.is_finite() && c.tol_deg > 0.0 && c.tol_deg < 180.0);
        if !cfg.first_tooth_deg.is_finite() || !cam_ok {
            return Err(ConfigError::Angle);
        }
        if cfg.gaps_to_sync == 0 || cfg.stall_ticks == 0 || cfg.stall_ticks > 1 << 30 || cfg.sensor_delay_ticks >= cfg.stall_ticks {
            return Err(ConfigError::Limits);
        }
        Ok(Decoder { pitch: 360.0 / cfg.teeth as f32, real: cfg.teeth - cfg.missing, last: None, hist: [0; 3], period: 0,
            gaps: 0, hold: Hold::None, tooth: 0, rev: None, cam_edges_ago: None, revs_since_cam: 0, counters: Counters::default(),
            stamps: [Ticks(0); MAX_TEETH], filed: 0, here: Ticks(0), before: Ticks(0), cfg })
    }

    /// The middle of the last three intervals is a gap: B² > g·A·C.
    fn is_gap(&self) -> bool {
        let [a, b, c] = self.hist.map(u64::from);
        // intervals are below 2^30 (`stall_ticks`), so B² and A·C fit; g goes on the other side of the division
        a != 0 && b * b / (self.cfg.missing as u64 + 1) > a * c
    }

    /// Active edge of the crank sensor, captured at `at`.
    pub fn on_crank_edge(&mut self, at: Ticks) -> Event {
        let Some(last) = self.last else {
            self.last = Some(at);
            return Event::None;
        };
        let p = at.since(last);
        if p == 0 {
            return Event::None;
        }
        if p >= self.cfg.stall_ticks {
            let e = self.stop();
            self.last = Some(at);
            return e;
        }
        self.last = Some(at);
        self.hist = [self.hist[1], self.hist[2], p];
        let expected = self.period;
        self.period = p;
        if let Some(n) = &mut self.cam_edges_ago {
            *n = n.saturating_add(1);
        }
        let gap = self.is_gap();
        if self.gaps == 0 {
            if gap {
                self.start_candidate();
                return self.reached();
            }
            return Event::None;
        }
        self.tooth += 1;
        if self.tooth == self.real {
            self.tooth = 0;
            self.period = p / (self.cfg.missing as u32 + 1);
            self.rev = self.rev.map(|r| r ^ 1);
            self.revs_since_cam = self.revs_since_cam.saturating_add(1);
        }
        self.file(at);
        self.judge(expected);
        match (gap, self.tooth == 1) {
            (false, false) => Event::None,
            (true, true) => {
                let before = self.gaps;
                self.hold = self.hold_after_gap();
                self.gaps = self.gaps.saturating_add(1);
                if before < self.cfg.gaps_to_sync { self.reached() } else { Event::None }
            }
            (true, false) => {
                let e = self.lose(LossReason::UnexpectedGap);
                self.start_candidate();
                e
            }
            (false, true) => self.lose(LossReason::MissingGap),
        }
    }

    /// Compare the new tooth period with the one before. Off by more than √2 either way it is nearer to a dropped tooth
    /// (2) or an extra edge (1/2) than to a steady tooth (1).
    fn judge(&mut self, expected: u32) {
        let (p2, e2) = (self.period as u64 * self.period as u64, expected as u64 * expected as u64);
        let (long, short) = (p2 > 2 * e2, 2 * p2 < e2);
        self.hold = match self.hold {
            Hold::Gap => Hold::Gap,
            // the gap itself is tested on the next edge
            _ if self.tooth == 0 && (long || short) => Hold::Edge,
            // a dropped tooth fails the gap test on the next edge; an extra edge may not
            _ if long => Hold::Edge,
            _ if short => Hold::Gap,
            _ => Hold::None,
        };
    }

    /// A gap was just found. If the interval after it is much longer than a tooth of that gap, the first tooth after the
    /// gap may have been lost (VR conditioners do that), and the count may be one out: wait for a clean gap.
    fn hold_after_gap(&self) -> Hold {
        let e = self.hist[1] as u64 / (self.cfg.missing as u64 + 1);
        let c = self.hist[2] as u64;
        if c * c > 2 * e * e { Hold::Gap } else { Hold::None }
    }

    fn reached(&self) -> Event {
        if self.synced() { Event::Synced } else { Event::None }
    }

    /// The edge just handled is the second tooth after a gap.
    fn start_candidate(&mut self) {
        self.gaps = 1;
        self.hold = self.hold_after_gap();
        self.tooth = 1;
        self.rev = None;
        if let Some(l) = self.last {
            let first = Ticks(l.0.wrapping_sub(self.hist[2]));
            self.stamps[self.real as usize - 1] = Ticks(first.0.wrapping_sub(self.hist[1]));
            self.stamps[0] = first;
            self.stamps[1] = l;
            self.filed = 3;
        }
        self.revs_since_cam = 0;
        // a cam pulse seen while searching lies between edges 1-n and 2-n, counted from the first tooth after the gap
        let Some(n) = self.cam_edges_ago.take().map(i32::from) else { return };
        let j = 1 - n;
        if n == 0 || j < -(self.real as i32) {
            return;
        }
        let rel = if j == -1 {
            -self.pitch * (self.cfg.missing + 1) as f32 / 2.0
        } else if j < 0 {
            (self.real as i32 + j) as f32 * self.pitch - 360.0 + self.pitch / 2.0
        } else {
            self.pitch / 2.0
        };
        self.apply_cam(rel);
    }

    /// As new, but for the counters: they never go back.
    pub fn start_again(&mut self) {
        let mut counters = self.counters;
        if self.synced() { bump(&mut counters.sync_losses); }
        if let Ok(new) = Decoder::new(self.cfg) { *self = Decoder { counters, ..new }; }
    }

    fn lose(&mut self, r: LossReason) -> Event {
        let was = self.synced();
        self.gaps = 0;
        self.tooth = 0;
        self.filed = 0;
        self.rev = None;
        self.cam_edges_ago = None;
        if !was {
            return Event::None;
        }
        if r != LossReason::Stall {
            bump(&mut self.counters.sync_losses);
        }
        Event::Lost(r)
    }

    fn stop(&mut self) -> Event {
        let e = self.lose(LossReason::Stall);
        self.last = None;
        self.hist = [0; 3];
        self.period = 0;
        e
    }

    /// Active edge of the cam sensor, captured at `at`.
    pub fn on_cam_edge(&mut self, at: Ticks) {
        if self.cfg.cam.is_none() {
            return;
        }
        if self.gaps == 0 {
            self.cam_edges_ago = Some(0);
            return;
        }
        self.apply_cam(self.tooth as f32 * self.pitch + self.since_tooth_deg(at));
    }

    /// A cam pulse at `rel` degrees from the first tooth of the current revolution (negative: before it).
    fn apply_cam(&mut self, rel: f32) {
        let Some(cam) = self.cfg.cam else { return };
        let c = wrap(cam.angle_deg - self.cfg.first_tooth_deg, 720.0);
        let (cam_rev, within) = if c >= 360.0 { (1, c - 360.0) } else { (0, c) };
        // rel = within + 360 k + error, k one of -1, 0, 1 (-2 cannot pass the tolerance)
        let Some(k) = [0i32, -1, 1].into_iter().find(|k| (rel - within - 360.0 * *k as f32).abs() <= cam.tol_deg) else {
            bump(&mut self.counters.cam_misplaced);
            return;
        };
        let rev = (cam_rev - k).rem_euclid(2) as u8;
        self.revs_since_cam = 0;
        if self.rev.is_some_and(|r| r != rev) {
            bump(&mut self.counters.cam_conflicts);
            self.rev = None;
        } else {
            self.rev = Some(rev);
        }
    }

    /// Call at least every few milliseconds: notices that the engine has stopped.
    pub fn on_tick(&mut self, now: Ticks) -> Event {
        match self.last {
            Some(l) if now.since(l) >= self.cfg.stall_ticks && now.is_ahead_of(l) => self.stop(),
            _ => Event::None,
        }
    }

    fn file(&mut self, at: Ticks) {
        let slot = &mut self.stamps[self.tooth as usize];
        self.before = self.here;
        self.here = core::mem::replace(slot, at);
        self.filed = self.filed.saturating_add(1);
    }

    /// Ticks from the last tooth (`window().at`) until the crank has turned `deg` further, 0..360. Taken from the
    /// previous revolution, scaled to the present speed.
    pub fn ticks_to(&self, deg: f32) -> u32 {
        let deg = deg.clamp(0.0, 360.0);
        self.from_last_revolution(deg).unwrap_or((deg * self.ticks_per_deg() + 0.5) as u32)
    }

    fn from_last_revolution(&self, deg: f32) -> Option<u32> {
        // the revolution's `real` teeth, the current tooth and the one before it, one revolution ago
        if self.filed < self.real + 2 {
            return None;
        }
        let last = self.last?;
        let scale = self.hist[2] as f32 / self.here.since(self.before) as f32;
        if !(0.25..=4.0).contains(&scale) {
            return None;
        }
        let mut x = self.tooth as f32 + deg / self.pitch;
        let turned = x >= self.cfg.teeth as f32;
        if turned {
            x -= self.cfg.teeth as f32;
        }
        // the edge at or before the target, counted from the current tooth
        let real = self.real as usize;
        let a = (x as usize).min(real - 1);
        if turned && a >= self.tooth as usize {
            return Some((last.since(self.here) as f32 * scale + 0.5) as u32);
        }
        let k = (a + real - self.tooth as usize) % real;
        // tooth pitches from edge k to the next, and the ticks they took
        let slots = |k: usize| if (self.tooth as usize + k) % real == real - 1 { (self.cfg.missing + 1) as f32 } else { 1.0 };
        let old = |k: usize| match k {
            0 => self.here,
            k if k >= real => last,
            k => self.stamps[(self.tooth as usize + k) % real],
        };
        let (t0, h) = (old(k), slots(k));
        let dt = old(k + 1).since(t0) as f32;
        let (hp, dp) = if k == 0 { (slots(real - 1), t0.since(self.before) as f32) } else { (slots(k - 1), t0.since(old(k - 1)) as f32) };
        let (hn, dn) = if k + 1 < real { (slots(k + 1), old(k + 2).since(old(k + 1)) as f32) } else { (h, dt) };
        // cubic through both edges, its slopes from the neighbouring intervals: speed changes inside a tooth, and much
        // more so inside the gap
        let (s, sp, sn) = (dt / h, dp / hp, dn / hn);
        let m0 = (sp * h + s * hp) / (h + hp) * h;
        let m1 = (s * hn + sn * h) / (h + hn) * h;
        let u = (x - a as f32) / h;
        let part = u * (m0 + u * (3.0 * dt - 2.0 * m0 - m1 + u * (m0 + m1 - 2.0 * dt)));
        let took = t0.since(self.here) as f32 + part;
        Some((took * self.speed_factor(deg, took, scale) + 0.5) as u32)
    }

    /// How much longer a stretch of `deg` takes now than the `took` ticks of one revolution ago. Compression and friction
    /// take about the same energy each time, so the difference of the squared speeds carries over, not their ratio.
    fn speed_factor(&self, deg: f32, took: f32, scale: f32) -> f32 {
        // speeds relative to the last interval one revolution ago; `scale` is that interval's time now against then
        let slots = if self.tooth == 0 { (self.cfg.missing + 1) as f32 } else { 1.0 };
        let mean = deg / took * (self.here.since(self.before) as f32 / (slots * self.pitch));
        let now = 1.0 / scale;
        let v2 = mean * mean + now * now - 1.0;
        let by_energy = mean / libm::sqrtf(v2);
        // about to stall by that reckoning, or far from the plain ratio: use the ratio
        if took > 0.0 && v2 > 0.0 && by_energy > scale / 2.0 && by_energy < scale * 2.0 { by_energy } else { scale }
    }

    fn ticks_per_deg(&self) -> f32 { self.period as f32 / self.pitch }

    fn since_tooth_deg(&self, now: Ticks) -> f32 {
        // an edge captured while `now` was being read is not negative time
        let d = self.last.filter(|l| now.is_ahead_of(*l)).map_or(0, |l| now.since(l));
        if self.period == 0 { 0.0 } else { (d + self.cfg.sensor_delay_ticks) as f32 / self.ticks_per_deg() }
    }

    /// Crank edges keep coming, whether or not they make sense yet.
    pub fn turning(&self) -> bool { self.last.is_some() }

    pub fn sync(&self) -> Sync {
        match (self.turning(), self.synced(), self.rev) {
            (false, ..) => Sync::Still,
            (_, false, _) => Sync::Teeth,
            (_, _, None) => Sync::Crank,
            _ => Sync::Cycle,
        }
    }

    /// In step with the wheel. Positions may still be withheld for a moment, while the tooth count is in doubt.
    pub fn synced(&self) -> bool { self.gaps >= self.cfg.gaps_to_sync }

    fn certain(&self) -> bool { self.synced() && self.hold == Hold::None }

    /// Crank position and the revolution of the cycle are known, and the tooth count is not in doubt.
    pub fn phased(&self) -> bool { self.certain() && self.rev.is_some() }

    /// Crank angle at `now`, 0..360 (the engine-cycle angle modulo one revolution).
    pub fn crank_deg(&self, now: Ticks) -> Option<f32> {
        self.certain().then(|| wrap(self.cfg.first_tooth_deg + self.tooth as f32 * self.pitch + self.since_tooth_deg(now), 360.0))
    }

    /// Engine-cycle angle at `now`, 0..720.
    pub fn cycle_deg(&self, now: Ticks) -> Option<f32> {
        let w = self.window()?;
        Some(wrap(w.angle_deg + self.since_tooth_deg(now), 720.0))
    }

    /// The last tooth and the stretch to the next one, once phased.
    pub fn window(&self) -> Option<ToothWindow> {
        let (true, Some(rev), Some(last)) = (self.certain(), self.rev, self.last) else { return None };
        let slots = if self.tooth + 1 == self.real { self.cfg.missing + 1 } else { 1 };
        Some(ToothWindow {
            at: Ticks(last.0.wrapping_sub(self.cfg.sensor_delay_ticks)),
            angle_deg: wrap(self.cfg.first_tooth_deg + rev as f32 * 360.0 + self.tooth as f32 * self.pitch, 720.0),
            span_deg: slots as f32 * self.pitch,
            ticks_per_deg: self.ticks_per_deg(),
        })
    }

    /// Engine speed over the last tooth (0 until synced).
    pub fn rpm(&self, tick_hz: u32) -> f32 {
        if !self.synced() || self.period == 0 { 0.0 } else { tick_hz as f32 / self.ticks_per_deg() / 6.0 }
    }

    /// Revolutions since the last accepted cam pulse; above 2 the cam signal is missing.
    pub fn revs_since_cam(&self) -> u8 { self.revs_since_cam }

    pub fn counters(&self) -> Counters { self.counters }
}

#[cfg(test)]
pub(crate) mod tests;
