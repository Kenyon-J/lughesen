//! Hardware abstraction for the Lughesen firmware core. The MCU build implements it with real timers; the
//! simulator on the host implements it with virtual time. IDs index the generated board description.
#![cfg_attr(not(test), no_std)]

pub use lughesen_board::{AnalogIn, Input, Level, Output};
use lughesen_board::{analog, input, out};

/// An output, as its index in `lughesen_board::out::ALL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct OutputId(pub u8);

impl OutputId {
    pub fn find(name: &str) -> Option<Self> {
        lughesen_board::output_index(name).map(|i| OutputId(i as u8))
    }
    pub fn output(self) -> &'static Output {
        &out::ALL[self.0 as usize]
    }
}

/// An input, as its index in `lughesen_board::input::ALL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct InputId(pub u8);

impl InputId {
    pub fn find(name: &str) -> Option<Self> {
        lughesen_board::input_index(name).map(|i| InputId(i as u8))
    }
    pub fn input(self) -> &'static Input {
        &input::ALL[self.0 as usize]
    }
}

/// An analog input, as its index in `lughesen_board::analog::ALL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AnalogId(pub u8);

impl AnalogId {
    pub fn find(name: &str) -> Option<Self> {
        lughesen_board::analog_index(name).map(|i| AnalogId(i as u8))
    }
    pub fn analog(self) -> &'static AnalogIn {
        &analog::ALL[self.0 as usize]
    }
}

/// A compare slot (one timer compare channel used by the scheduler).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Slot(pub u8);

/// Master timer counter value. Wraps at 2^32: compare with `since` / `is_ahead_of`, never with `<`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Ticks(pub u32);

impl Ticks {
    pub const fn add(self, d: u32) -> Ticks {
        Ticks(self.0.wrapping_add(d))
    }
    /// Ticks from `earlier` to `self`, assuming they are less than half a wrap apart.
    pub const fn since(self, earlier: Ticks) -> u32 {
        self.0.wrapping_sub(earlier.0)
    }
    /// True when `self` is at or after `now` (less than half a wrap ahead).
    pub const fn is_ahead_of(self, now: Ticks) -> bool {
        self.since(now) < 1 << 31
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScheduleError {
    /// The requested tick is already in the past.
    InPast,
    /// The slot still holds an edge, or there is no such slot.
    SlotTaken,
}

/// Facts the firmware reports for logging and for the simulator's checks. A no-op on the MCU unless logging.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Note {
    /// A spark was scheduled at this engine-cycle angle (0..720, trigger-wheel frame).
    SparkPlanned { out: OutputId, angle_deg: f32 },
    /// The fuel mass the firmware means to deliver with the injection it just scheduled.
    FuelPlanned { out: OutputId, mass_mg: f32 },
    /// Output diagnostics flagged this output as faulty.
    FaultDetected { out: OutputId },
    /// Sensor diagnostics flagged this analog input as faulty (out of range, implausible).
    SensorFault { ch: AnalogId },
    /// Knock detected on a cylinder (cylinder number, as in the firing order), intensity on the firmware's own scale.
    Knock { cyl: u8, intensity: f32 },
    /// Engine-cycle angle (0..720) the crank decoder reports at the time of the note.
    CrankPosition { angle_deg: f32 },
    /// Where the firmware wants the throttle plate, degrees from the closed stop.
    ThrottleTarget { deg: f32 },
    /// The cylinders the firmware now gives no fuel on purpose, a bit for each place in the firing order. 0: all have fuel.
    FuelOff { cylinders: u8 },
    /// The measured lambda the firmware decoded from the wideband controller.
    Lambda { value: f32 },
}

pub trait Timebase {
    fn now(&self) -> Ticks;
    fn tick_hz(&self) -> u32;
}

pub trait WallClock {
    /// Whole seconds on the clock that runs with the key off, from any beginning. None: there is none, or it has lost its
    /// supply since the engine last ran, and so cannot say how long that is ago.
    fn clock_s(&self) -> Option<u32>;
}

pub trait Barometer {
    /// Air pressure, kPa, by the board's own sensor. None: there is none, or it does not answer.
    fn baro_kpa(&self) -> Option<f32>;
}

pub trait OutputScheduler {
    /// Drive `out` to `level` when the master timer reaches `at`, and tell `Firmware::on_compare`. The caller picks
    /// the slot, because only the caller knows which `on_compare` it has yet to hear. An edge whose time goes by
    /// while it is being loaded happens at once, not a turn of the counter later.
    fn schedule(&mut self, slot: Slot, out: OutputId, level: Level, at: Ticks) -> Result<(), ScheduleError>;
    /// Withdraw the edge in `slot`. True: it will not happen. False: it already has, or there was none; if it has, its
    /// `on_compare` is on the way and the slot must not be used again before then.
    #[must_use]
    fn cancel(&mut self, slot: Slot) -> bool;
    fn set_now(&mut self, out: OutputId, level: Level);
}

pub trait Gpio {
    fn read(&self, input: InputId) -> Level;
}

pub trait Watchdog {
    /// Toggle the external window watchdog input.
    fn kick(&mut self);
}

pub trait Readback {
    /// Start an output readback; the result arrives through `Firmware::on_readback`.
    fn start_readback(&mut self);
}

pub trait Telemetry {
    fn note(&mut self, note: Note);
}

/// Timer PWM outputs (frequency fixed by the timer configuration).
pub trait Pwm {
    /// Duty 0..1 at the pin (active-high sense).
    fn set_pwm(&mut self, out: OutputId, duty: f32);
}

/// ADCs scanning their channels continuously (DMA); the firmware reads the latest conversion.
pub trait Adc {
    /// Latest raw conversion of `ch`, 12-bit right-aligned (0..4095).
    fn adc(&self, ch: AnalogId) -> u16;
    /// ADC full scale at the pin, volts.
    fn adc_vref(&self) -> f32;
}

/// One buffered conversion run of a knock input (timer-triggered ADC + DMA on the MCU).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KnockWindow {
    pub ch: AnalogId,
    /// Time of the first conversion.
    pub start: Ticks,
    pub samples: u16,
    pub rate_hz: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnockError {
    /// A capture on this channel is still running.
    Busy,
    /// The channel has no knock front end.
    NotKnockChannel,
    /// More than `KNOCK_MAX_SAMPLES` samples (or none).
    TooLong,
    /// `start` is already in the past.
    InPast,
    /// Rate outside `KNOCK_RATE_HZ`.
    BadRate,
}

pub const KNOCK_MAX_SAMPLES: u16 = 1024;
pub const KNOCK_RATE_HZ: (u32, u32) = (10_000, 200_000);

/// Knock inputs: one capture per channel at a time; the knock channels sit on separate ADCs, so they run together.
pub trait KnockCapture {
    /// Arm a capture; the result arrives through `Firmware::on_knock_done`.
    fn start_knock(&mut self, w: KnockWindow) -> Result<(), KnockError>;
    /// The finished capture of `ch` (12-bit counts), valid until the next `start_knock` on `ch`.
    fn knock_samples(&self, ch: AnalogId) -> &[u16];
}

/// An SPI device, as its index among `lughesen_board::chip_selects()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SpiDev(pub u8);

impl SpiDev {
    pub fn find(name: &str) -> Option<Self> {
        lughesen_board::chip_selects().position(|p| p.name == name).map(|i| SpiDev(i as u8))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpiError {
    /// A transfer on this device is still running.
    Busy,
    /// No device behind this chip select.
    NoDevice,
    /// Zero bytes, or more than `SPI_MAX_BYTES`.
    TooLong,
}

pub const SPI_MAX_BYTES: usize = 64;

/// SPI devices (DMA-driven transfers, one at a time per device).
pub trait Spi {
    /// Start a transfer of `tx`; the response arrives through `Firmware::on_spi_done`.
    fn start_spi(&mut self, dev: SpiDev, tx: &[u8]) -> Result<(), SpiError>;
    /// The bytes received by the last finished transfer of `dev`, valid until the next `start_spi` on it.
    fn spi_rx(&self, dev: SpiDev) -> &[u8];
}

pub trait Hal: Timebase + WallClock + Barometer + OutputScheduler + Gpio + Watchdog + Readback + Telemetry + Pwm + Adc + KnockCapture + Spi {}
impl<T: Timebase + WallClock + Barometer + OutputScheduler + Gpio + Watchdog + Readback + Telemetry + Pwm + Adc + KnockCapture + Spi> Hal for T {}

/// Entry points the HAL calls (interrupt handlers on the MCU).
pub trait Firmware<H: Hal> {
    /// Once after reset, before any other entry point.
    fn init(&mut self, hal: &mut H);
    /// Input edge. `at` is the capture time for timer-capture inputs and the handler entry time for EXTI inputs.
    fn on_input_edge(&mut self, hal: &mut H, input: InputId, at: Ticks, level: Level);
    /// A scheduled compare fired; its pin edge has already been written.
    fn on_compare(&mut self, hal: &mut H, slot: Slot);
    /// Periodic 1 kHz tick.
    fn on_tick(&mut self, hal: &mut H);
    /// Readback finished: bit n is readback channel n, 1 = output conducting.
    fn on_readback(&mut self, hal: &mut H, bits: u32);
    /// A knock capture on `ch` finished; read it with `KnockCapture::knock_samples`.
    fn on_knock_done(&mut self, _hal: &mut H, _ch: AnalogId) {}
    /// A transfer on `dev` finished; read it with `Spi::spi_rx`.
    fn on_spi_done(&mut self, _hal: &mut H, _dev: SpiDev) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_wrap() {
        assert_eq!(Ticks(u32::MAX).add(2), Ticks(1));
        assert_eq!(Ticks(1).since(Ticks(u32::MAX)), 2);
    }

    #[test]
    fn ahead_and_past() {
        let now = Ticks(u32::MAX - 5);
        assert!(Ticks(3).is_ahead_of(now));
        assert!(now.is_ahead_of(now));
        assert!(!Ticks(u32::MAX - 6).is_ahead_of(now));
    }

    #[test]
    fn ids_resolve_through_board() {
        let ign = OutputId::find("IGN1_CMD").unwrap();
        assert_eq!(ign.output().active, Level::Low);
        assert!(OutputId::find("NOPE").is_none());
        assert_eq!(InputId::find("TRIG_CRANK").unwrap().input().name, "TRIG_CRANK");
        assert_eq!(AnalogId::find("VBATT_SNS").unwrap().analog().name, "VBATT_SNS");
        assert!(AnalogId::find("NOPE").is_none());
        assert_eq!(SpiDev::find("WB_CS"), Some(SpiDev(0)));
        assert!(SpiDev::find("NOPE").is_none());
    }
}
