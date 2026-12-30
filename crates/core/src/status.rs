//! Why there is no spark or no fuel, and what became of the last start that failed.
//! Design: docs/firmware/2026-12-30-status-and-logs-design.md.
use crate::{facts::Facts, scheduler::MAX_CYLINDERS, wires::EnginePlan};

/// How much is known of where the crank is. Each needs the one before it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum Sync {
    /// No teeth come.
    #[default]
    Still,
    /// Teeth come, but the gap does not turn up where the settings of the wheel put it.
    Teeth,
    /// The angle of the crank is known, but not which of its two turns it is in.
    Crank,
    /// All of it.
    Cycle,
}

impl Sync {
    pub fn from_place(n: u8) -> Sync { match n { 0 => Sync::Still, 1 => Sync::Teeth, 2 => Sync::Crank, _ => Sync::Cycle } }
}

/// Words with a place, for logs and gauges.
macro_rules! reasons {
    ($(#[doc = $about:literal])* $type:ident { $($(#[doc = $help:literal])* $variant:ident = $word:literal),* $(,)? }) => {
        $(#[doc = $about])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum $type { $($(#[doc = $help])* $variant),* }
        impl $type {
            /// By place.
            pub const WORDS: &'static [&'static str] = &[$($word),*];
            pub fn word(self) -> &'static str { Self::WORDS[self as usize] }
        }
    };
}

reasons! {
    /// What stands in the way. The first of these that is true, in this order: whoever clears it comes to the next.
    Why {
        NotTurning = "the crank does not turn, or its sensor gives no teeth",
        NoGap = "teeth come, but no gap where the trigger settings put it",
        CamOff = "the cam sensor is switched off",
        CamMisplaced = "the cam signal comes at another angle than trigger.cam.angle_deg",
        NoCam = "no cam signal",
        NoSpeed = "the speed is not measured yet",
        /// Something made of the settings or the sensors is not a number. A fault of this firmware.
        BadSpark = "the spark angle is not a number",
        NoDwell = "dwell_ms gives the coils no time",
        FloodClear = "pedal or throttle fully open while cranking, to clear a flooded engine",
        FuelCut = "a feature has cut the fuel",
        NoPulse = "no pulse fits: battery too low, speed too high, or tables that ask for nothing",
        WetWalls = "the port walls give enough by themselves",
    }
}

/// None: there is some. Made from the plan as it was sent, so it cannot speak of a spark that is not there.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Status {
    pub sync: Sync,
    pub no_spark: Option<Why>,
    /// In no cylinder. A cut of only some of them is in the decision.
    pub no_fuel: Option<Why>,
}

/// What the plan does not say by itself.
#[derive(Clone, Copy, Debug)]
pub struct Evidence<'a> {
    pub sync: Sync,
    pub cam_fitted: bool,
    /// Cam pulses have come where none belongs since the crank began to turn.
    pub cam_misplaced: bool,
    pub rpm: f32,
    pub spark_btdc: f32,
    pub clearing: bool,
    /// The cylinders whose fuel was cut, a bit each.
    pub cut: u8,
    /// Fuel wanted in each cylinder.
    pub fuel_mg: f32,
    pub cylinders: u8,
    pub plan: &'a EnginePlan,
}

impl Status {
    pub fn of(e: &Evidence) -> Status {
        let plan = &e.plan[..(e.cylinders as usize).min(MAX_CYLINDERS)];
        let lost = match e.sync {
            Sync::Still => Some(Why::NotTurning),
            Sync::Teeth => Some(Why::NoGap),
            Sync::Crank if !e.cam_fitted => Some(Why::CamOff),
            Sync::Crank if e.cam_misplaced => Some(Why::CamMisplaced),
            Sync::Crank => Some(Why::NoCam),
            Sync::Cycle if e.rpm <= 0.0 => Some(Why::NoSpeed),
            Sync::Cycle => None,
        };
        let dark = plan.iter().all(|p| p.dwell_ticks == 0);
        let no_spark = lost.or(dark.then_some(if e.spark_btdc.is_finite() { Why::NoDwell } else { Why::BadSpark }));
        let dry = plan.iter().all(|p| p.inj_ticks == 0);
        let no_fuel = lost.or(dry.then(|| match () {
            _ if !e.spark_btdc.is_finite() => Why::BadSpark,
            _ if e.clearing => Why::FloodClear,
            _ if e.cut.count_ones() >= e.cylinders as u32 => Why::FuelCut,
            _ if e.fuel_mg <= 0.0 => Why::NoPulse,
            _ => Why::WetWalls,
        }));
        Status { sync: e.sync, no_spark, no_fuel }
    }

    /// How near to running.
    fn rank(&self) -> (Sync, bool, bool) { (self.sync, self.no_spark.is_none(), self.no_fuel.is_none()) }
}

/// The engine has started once it has run for this long. Before that it only fired.
const STARTED_S: f32 = 2.0;
/// Teeth for less than this were no attempt: a knock on the engine, or the noise of a relay.
const ATTEMPT_MS: u32 = 500;
/// The crank has come to rest when no tooth came for this long. When edges get lost the decoder begins anew, and knows of no
/// teeth until the next.
const REST_MS: u32 = 100;

/// One try to start the engine, from the first tooth to the last.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Attempt {
    pub ms: u32,
    /// The nearest it came. With neither reason: it had spark and fuel, and the cause is elsewhere (mixture, timing, compression).
    pub closest: Status,
    pub most_rpm: f32,
    pub least_battery_v: f32,
    /// How often a position that was known got lost.
    pub sync_losses: u16,
    /// Given to all cylinders together.
    pub injections: u16,
    /// It fired up, and died within two seconds.
    pub ran: bool,
}

/// Counters as Angle has them, which never go back.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Counts { pub sync_losses: u16, pub cam_misplaced: u16 }

#[derive(Clone, Copy, Debug, Default)]
pub struct Starts {
    /// Under way. None at rest, and once the engine has started.
    now: Option<Attempt>,
    started: bool,
    still_ms: u32,
    /// The counters when the crank was last at rest.
    at_rest: Counts,
    failed: Option<Attempt>,
}

impl Starts {
    /// The last one that failed. A start that succeeds does not wipe it out.
    pub fn failed(&self) -> Option<Attempt> { self.failed }

    pub fn cam_misplaced(&self, c: Counts) -> bool { c.cam_misplaced != self.at_rest.cam_misplaced }

    /// Every millisecond. `injections`: given since the last.
    pub fn on_tick(&mut self, s: &Status, facts: &Facts, c: Counts, injections: u16) {
        if s.sync == Sync::Still {
            self.still_ms = self.still_ms.saturating_add(1);
            if self.still_ms < REST_MS { return; }
            self.failed = self.now.take().filter(|a| a.ms >= ATTEMPT_MS).or(self.failed);
            (self.started, self.at_rest) = (false, c);
            return;
        }
        self.still_ms = 0;
        if self.started { return; }
        let r = &facts.readings;
        let a = self.now.get_or_insert(Attempt { least_battery_v: r.battery_v, closest: *s, ..Attempt::default() });
        a.ms = a.ms.saturating_add(1);
        if s.rank() >= a.closest.rank() { a.closest = *s; }
        (a.most_rpm, a.least_battery_v) = (a.most_rpm.max(r.rpm), a.least_battery_v.min(r.battery_v));
        a.sync_losses = c.sync_losses.wrapping_sub(self.at_rest.sync_losses);
        a.injections = a.injections.saturating_add(injections);
        a.ran |= facts.running_s > 0.0;
        if facts.running_s >= STARTED_S { (self.now, self.started) = (None, true); }
    }
}

#[cfg(test)]
mod tests;
