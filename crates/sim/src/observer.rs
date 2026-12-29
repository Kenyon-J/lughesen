//! What the world tells the recorder and the checks.
use crate::{boardfile::Board, bus::{Bus, Change}, model::EngineClock, time::Time};
use lughesen_hal::{Note, OutputId, ScheduleError};
use serde::Serialize;

pub struct Ctx<'a> {
    pub clock: &'a dyn EngineClock,
    pub bus: &'a Bus,
    pub board: &'a Board,
}

pub trait Observer {
    fn on_change(&mut self, _c: &Change, _ctx: &Ctx) {}
    fn on_note(&mut self, _t: Time, _n: &Note, _ctx: &Ctx) {}
    fn on_schedule_error(&mut self, _t: Time, _e: ScheduleError, _out: OutputId, _ctx: &Ctx) {}
    /// An SPI transfer started sooner than the device's chip-select high time after the previous one.
    fn on_spi_error(&mut self, _t: Time, _e: crate::wideband::SpiViolation, _dev: lughesen_hal::SpiDev, _ctx: &Ctx) {}
    /// The wideband sensor's truth at the end of each thermal step (only with a sensor fitted).
    fn on_wb_sample(&mut self, _s: &crate::wideband::WbSample, _ctx: &Ctx) {}
    fn finish(&mut self, _end: Time, _ctx: &Ctx) {}
}

#[derive(Clone, Debug, Serialize)]
pub struct CheckResult {
    pub name: &'static str,
    pub passed: bool,
    pub violations: u64,
    pub first_s: Option<f64>,
    pub detail: Option<String>,
}

pub trait Check: Observer {
    fn result(&self) -> CheckResult;
}
