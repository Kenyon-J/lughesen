//! Lughesen board description: which pin does what, its alternate function, ADC channels, output polarity and the
//! timer allocation.
//!
//! The data lives in `generated.rs`, written by the hardware project's generator from the pin allocation (the single
//! authority for pins) after checking every entry against ST's open pin data. Never edit it by hand: the firmware
//! and the board cannot drift apart only while it stays generated.
//!
//! This crate is plain data with no HAL dependency, so the target firmware, the host simulation and tests all share
//! the same description.

#![no_std]

mod generated;
pub use generated::*;

/// GPIO port letter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Port {
    A,
    B,
    C,
    D,
    E,
    F,
    G,
    H,
}

/// One package pin. `PC2_C` / `PC3_C` (the H7 analog-switch pads) appear as port C pins 2 and 3; on this package
/// they are analog-only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Pin {
    pub port: Port,
    pub num: u8,
}

impl Pin {
    pub const fn new(port: Port, num: u8) -> Self {
        Self { port, num }
    }

    /// EXTI lines are shared by pin number across ports.
    pub const fn exti_line(self) -> u8 {
        self.num
    }
}

/// Logic level at the MCU pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Level {
    Low,
    High,
}

impl Level {
    pub const fn inverted(self) -> Self {
        match self {
            Level::Low => Level::High,
            Level::High => Level::Low,
        }
    }
}

/// How a pin is driven: plain GPIO or an alternate function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Gpio,
    Alt { af: u8, signal: &'static str },
}

/// A digital output. `active` is the level that turns the function on. `idle` is the level firmware must drive
/// while the function is off, and on every output before it asserts the output enable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    pub name: &'static str,
    pub pin: Pin,
    pub mode: Mode,
    pub active: Level,
    pub idle: Level,
}

impl Output {
    /// Pin level for a logical on/off command.
    pub const fn level(&self, on: bool) -> Level {
        if on { self.active } else { self.idle }
    }
}

/// A digital input. `exti` inputs are edge interrupts timestamped on the master timer; the others are timer
/// captures, break inputs or polled. `active` is the level read when the signal is asserted, where the hardware
/// defines one (trigger and digital inputs are configured per engine instead).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    pub name: &'static str,
    pub pin: Pin,
    pub mode: Mode,
    pub exti: bool,
    pub active: Option<Level>,
}

/// One ADC channel a pin can reach (`adc` 1-3, positive input `channel`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdcChannel {
    pub adc: u8,
    pub channel: u8,
}

/// An analog input and every ADC channel its pin reaches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AnalogIn {
    pub name: &'static str,
    pub pin: Pin,
    pub channels: &'static [AdcChannel],
}

/// A peripheral pin (SPI, CAN, SDMMC, USB, ...). `af` is `None` for additional functions that need no AF number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Periph {
    pub name: &'static str,
    pub pin: Pin,
    pub signal: &'static str,
    pub af: Option<u8>,
}

/// Timer channel: CHn, complementary CHnN, the break input, or the timer as a whole.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TimerChannel {
    Ch(u8),
    ChN(u8),
    Break,
    None,
}

/// What a timer (channel) is allocated to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimerRole {
    /// Input capture of a trigger signal.
    Capture,
    /// Hardware PWM or frequency output.
    Pwm,
    /// Break input that stops the timer's outputs in hardware.
    Break,
    /// Output-scheduling compare slot (timer compare interrupt writes the GPIO).
    CompareSlot,
    /// Optional extra compare slot on a timer shared with PWM.
    OverflowSlot,
    /// The async runtime's time driver.
    TimeDriver,
    Free,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerAlloc {
    pub timer: u8,
    pub bits: u8,
    pub channel: TimerChannel,
    pub role: TimerRole,
    /// The signal on the pin, for pin-bound channels.
    pub net: Option<&'static str>,
}

/// Chip selects (peripherals whose signal ends `_NSS`), in `periph::ALL` order. A `SpiDev` indexes this list.
pub fn chip_selects() -> impl Iterator<Item = &'static Periph> {
    periph::ALL.iter().filter(|p| p.signal.ends_with("_NSS"))
}

/// Index of an output in `out::ALL` by net name.
pub fn output_index(name: &str) -> Option<usize> {
    out::ALL.iter().position(|o| o.name == name)
}

/// Index of an input in `input::ALL` by net name.
pub fn input_index(name: &str) -> Option<usize> {
    input::ALL.iter().position(|i| i.name == name)
}

/// Index of an analog input in `analog::ALL` by net name.
pub fn analog_index(name: &str) -> Option<usize> {
    analog::ALL.iter().position(|a| a.name == name)
}
