//! What is known of a setting besides its value.
use core::{fmt, ops::RangeInclusive};

/// Where the tuning software shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page { Engine, Trigger, Sensors, Air, Fuel, Injectors, PortWalls, Spark, Start, Idle, Pedal, Overrun, HotRestart, Throttle }

/// Who needs it, and when. Not the same as the page: most pages have something for an expert.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// Must be right before the first start: what the engine is, and what is fitted to it.
    Setup,
    /// What a tuner maps on every engine.
    Tables,
    /// How it drives.
    Drivability,
    /// What the models believe. Good as they come, until measured.
    Expert,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meta {
    /// Permanent: tunes are stored by it. A setting that changes its meaning gets a new name.
    pub name: &'static str,
    help: &'static str,
    pub unit: &'static str,
    /// Units of the axes of a curve (one) or a table (x and y).
    pub axes: [&'static str; 2],
    pub least: f32,
    pub most: f32,
    pub page: Page,
    pub level: Level,
    /// Only to be changed while the engine stands.
    pub standing: bool,
}

impl Meta {
    pub const fn new(name: &'static str, help: &'static str, unit: &'static str, range: RangeInclusive<f32>, page: Page) -> Meta {
        Meta { name, help, unit, axes: [""; 2], least: *range.start(), most: *range.end(), page, level: Level::Drivability, standing: false }
    }
    pub const fn by(self, axes: [&'static str; 2]) -> Meta { Meta { axes, ..self } }
    /// What the engine is made of is not changed while it runs.
    pub const fn setup(self) -> Meta { Meta { level: Level::Setup, standing: true, ..self } }
    pub const fn tables(self) -> Meta { Meta { level: Level::Tables, ..self } }
    pub const fn expert(self) -> Meta { Meta { level: Level::Expert, ..self } }

    pub fn help(&self) -> &'static str { self.help.trim() }
    pub fn allows(&self, v: f32) -> bool { v >= self.least && v <= self.most }
}

/// Which setting is wrong, and how.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Problem { pub setting: &'static str, pub why: &'static str }

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result { write!(f, "{} {}", self.setting, self.why) }
}
