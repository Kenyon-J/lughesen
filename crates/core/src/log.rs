//! Two logs. **Gauges:** the latest of everything worth seeing, for a screen or a slow log; what is not read in time is gone.
//! **Inputs:** everything the pipeline goes by, every millisecond and in order, and every tooth. With the tune and what was kept
//! from the last stop, they let the bench run the same drive again.
//! Design: docs/firmware/2026-12-30-status-and-logs-design.md.
use crate::{cross::{Newest, NewestReader, NewestWriter, Queue, QueueReader, QueueWriter, Words, level::{Angle, Control, Service}},
    features::Features, sensors::{Raw, SensorInputs}, status::{Sync, Why}, wires::{Event, POSITION_WORDS, Position}};
use lughesen_hal::{Adc, Barometer, WallClock};

/// All that the pipeline takes from outside in one step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    /// Counts the steps from key-on, wrapping. One that is missing shows here.
    pub step: u32,
    pub position: Position,
    pub raw: Raw,
    pub clock_s: Option<u32>,
    pub baro_kpa: Option<f32>,
}

impl Inputs {
    pub fn read<H: Adc + Barometer + WallClock>(hal: &H, at: &SensorInputs, position: Position, step: u32) -> Self {
        Inputs { step, position, raw: Raw::read(hal, at), clock_s: hal.clock_s(), baro_kpa: hal.baro_kpa() }
    }
}

const INPUT_WORDS: usize = 7 + POSITION_WORDS;

impl Words<INPUT_WORDS> for Inputs {
    fn to_words(self) -> [u32; INPUT_WORDS] {
        let Raw { sensor_supply, battery, map, tps, pedal, clt, iat } = self.raw;
        let two = |a: u16, b: u16| (a as u32) << 16 | b as u32;
        let position = self.position.to_words();
        core::array::from_fn(|i| match i {
            0 => self.step,
            1 => two(sensor_supply, battery),
            2 => two(map, tps),
            3 => two(pedal, clt),
            4 => two(iat, self.clock_s.is_some() as u16),
            5 => self.clock_s.unwrap_or(0),
            // a pressure that is not there is not a number
            6 => self.baro_kpa.unwrap_or(f32::NAN).to_bits(),
            _ => position[i - 7],
        })
    }
    fn from_words(w: [u32; INPUT_WORDS]) -> Self {
        let two = |w: u32| ((w >> 16) as u16, w as u16);
        let ((sensor_supply, battery), (map, tps), (pedal, clt), (iat, clock)) = (two(w[1]), two(w[2]), two(w[3]), two(w[4]));
        Inputs { step: w[0], position: Position::from_words(core::array::from_fn(|i| w[7 + i])), raw: Raw { sensor_supply, battery, map, tps, pedal, clt, iat },
            clock_s: (clock != 0).then_some(w[5]), baro_kpa: Some(f32::from_bits(w[6])).filter(|p| !p.is_nan()) }
    }
}

/// What is known of a gauge besides its value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Channel {
    /// Permanent, like the names of settings.
    pub name: &'static str,
    pub unit: &'static str,
    pub help: &'static str,
    /// When its values are places in a list of words, from 0. "Not a number" is none of them.
    pub words: &'static [&'static str],
}

impl Channel {
    /// The word for a value, if it has one.
    pub fn word(&self, v: f32) -> Option<&'static str> { if v >= 0.0 { self.words.get(v as usize).copied() } else { None } }
}

pub const YES_NO: &[&str] = &["no", "yes"];
pub const SYNC: &[&str] = &["no teeth", "teeth, no gap", "crank angle known", "cycle angle known"];
pub const STATE: &[&str] = &["stopped", "cranking", "running"];
pub const PULSE: &[&str] = &["as asked", "held at the shortest", "held at the longest"];

/// The values of all gauges, in the order of [`channels`].
pub type Gauges = [f32; GAUGES];
pub const GAUGES: usize = crate::pipeline::OWN_GAUGES + Features::GAUGES;

impl Words<GAUGES> for Gauges {
    fn to_words(self) -> [u32; GAUGES] { self.map(f32::to_bits) }
    fn from_words(w: [u32; GAUGES]) -> Self { w.map(f32::from_bits) }
}

pub fn channels() -> impl Iterator<Item = &'static Channel> { crate::pipeline::CHANNELS.iter().chain(Features::channels()) }

/// What there is of an optional value.
pub(crate) fn some(v: Option<f32>) -> f32 { v.unwrap_or(f32::NAN) }
pub(crate) fn why(w: Option<Why>) -> f32 { some(w.map(|w| w as u8 as f32)) }
pub(crate) fn sync(s: Sync) -> f32 { s as u8 as f32 }

/// A second of inputs, and the teeth of half a second at 8000 rpm on a 60-2 wheel, for the moments when an SD card is busy. How long
/// those last depends on the card, and is still to be measured.
pub const INPUTS: usize = 1024;
pub const TEETH: usize = 4096;

pub type GaugesIn<'a> = NewestWriter<'a, Gauges, Control, Service, GAUGES>;
pub type GaugesOut<'a> = NewestReader<'a, Gauges, Control, Service, GAUGES>;
pub type InputsIn<'a> = QueueWriter<'a, Inputs, Control, Service, INPUT_WORDS, INPUTS>;
pub type InputsOut<'a> = QueueReader<'a, Inputs, Control, Service, INPUT_WORDS, INPUTS>;
pub type TeethIn<'a> = QueueWriter<'a, Event, Angle, Service, 2, TEETH>;
pub type TeethOut<'a> = QueueReader<'a, Event, Angle, Service, 2, TEETH>;

/// The crossings to whoever writes the logs. Some 100 KB, so it is made in place, as a `static`, and never on a stack.
pub struct Log {
    gauges: Newest<Gauges, Control, Service, GAUGES>,
    inputs: Queue<Inputs, Control, Service, INPUT_WORDS, INPUTS>,
    teeth: Queue<Event, Angle, Service, 2, TEETH>,
}

pub struct LogEnds<'a> {
    pub angle: TeethIn<'a>,
    pub control: (GaugesIn<'a>, InputsIn<'a>),
    pub service: LogOut<'a>,
}

pub struct LogOut<'a> {
    pub gauges: GaugesOut<'a>,
    /// A queue counts what did not fit. A drive with inputs missing cannot be run again beyond the hole.
    pub inputs: InputsOut<'a>,
    pub teeth: TeethOut<'a>,
}

impl Log {
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self { Log { gauges: Newest::zero(), inputs: Queue::new(), teeth: Queue::new() } }
    pub fn split(&mut self) -> LogEnds<'_> {
        let ((gauges_in, gauges), (inputs_in, inputs), (teeth_in, teeth)) = (self.gauges.split(), self.inputs.split(), self.teeth.split());
        LogEnds { angle: teeth_in, control: (gauges_in, inputs_in), service: LogOut { gauges, inputs, teeth } }
    }
}

#[cfg(test)]
mod tests;
