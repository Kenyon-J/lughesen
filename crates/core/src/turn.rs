//! What only Angle can measure: speed and manifold pressure averaged over a stretch of rotation, so that neither swings
//! with each cylinder. Raw readings only; what they mean is for `sensors` to say.
use crate::{cross::Words, decoder::Decoder};
use lughesen_hal::{Adc, AnalogId, Ticks, Timebase};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnConfig {
    /// The firing interval, or 720 for one runner of individual throttles.
    pub window_deg: f32,
    pub map: Option<AnalogId>,
    pub sensor_supply: AnalogId,
}

/// A sensor's reading as a share of its supply's, both at the pin, taken together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Share {
    pub mean: f32,
    /// The extremes: one bad sample spoils the mean, because a breaking wire leaves believable values beside it.
    pub low: f32,
    pub high: f32,
}

/// The last full window.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Turn {
    /// Counts the teeth with a known position, wrapping. When it stands still, the rest is old.
    pub teeth: u32,
    /// Until the first window is full, the speed over one tooth. 0: not known yet.
    pub rpm: f32,
    pub map: Option<Share>,
}

impl Words<5> for Turn {
    fn to_words(self) -> [u32; 5] {
        let m = self.map.unwrap_or(Share { mean: f32::NAN, low: f32::NAN, high: f32::NAN });
        [self.teeth, self.rpm.to_bits(), m.mean.to_bits(), m.low.to_bits(), m.high.to_bits()]
    }
    fn from_words([teeth, rpm, mean, low, high]: [u32; 5]) -> Self {
        let map = Share { mean: f32::from_bits(mean), low: f32::from_bits(low), high: f32::from_bits(high) };
        Turn { teeth, rpm: f32::from_bits(rpm), map: Some(map).filter(|m| !m.mean.is_nan()) }
    }
}

/// The window being filled. Pressure is weighted by the degrees each sample stands for.
#[derive(Clone, Copy)]
struct Window { deg: f32, ticks: f32, map_deg: f32, low: f32, high: f32 }

impl Window { const EMPTY: Window = Window { deg: 0.0, ticks: 0.0, map_deg: 0.0, low: f32::INFINITY, high: 0.0 }; }

pub struct Averager {
    cfg: TurnConfig,
    turn: Turn,
    window: Window,
    /// Time of the last tooth and the degrees to the next.
    last: Option<(Ticks, f32)>,
}

impl Averager {
    pub fn new(cfg: TurnConfig) -> Self { Averager { cfg, turn: Turn::default(), window: Window::EMPTY, last: None } }
    pub fn turn(&self) -> Turn { self.turn }
    /// Call after every crank edge the decoder accepted.
    pub fn on_tooth<H: Adc + Timebase>(&mut self, hal: &H, dec: &Decoder) {
        let Some(tooth) = dec.window() else { self.last = None; return };
        self.turn.teeth = self.turn.teeth.wrapping_add(1);
        if self.turn.rpm == 0.0 { self.turn.rpm = dec.rpm(hal.tick_hz()); }
        if let Some((at, span)) = self.last.replace((tooth.at, tooth.span_deg)) {
            let w = &mut self.window;
            w.deg += span;
            w.ticks += tooth.at.since(at) as f32;
            if let Some(map) = self.cfg.map {
                let share = match hal.adc(self.cfg.sensor_supply) {
                    0 => f32::INFINITY,
                    supply => hal.adc(map) as f32 / supply as f32,
                };
                w.map_deg += share * span;
                (w.low, w.high) = (w.low.min(share), w.high.max(share));
            }
            if w.deg >= self.cfg.window_deg - 0.5 * span {
                if w.ticks > 0.0 { self.turn.rpm = w.deg / w.ticks * hal.tick_hz() as f32 / 6.0; }
                self.turn.map = self.cfg.map.map(|_| Share { mean: w.map_deg / w.deg, low: w.low, high: w.high });
                *w = Window::EMPTY;
            }
        }
    }
    /// Begin a new window; the speed is not known until the next tooth.
    pub fn on_position_lost(&mut self) {
        *self = Averager { turn: Turn { teeth: self.turn.teeth, ..Turn::default() }, ..Averager::new(self.cfg) };
    }
}

#[cfg(test)]
mod tests;
