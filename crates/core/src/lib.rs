//! Lughesen firmware core. No hardware access: everything goes through `lughesen-hal`, so the same code runs on the
//! MCU and on the virtual engine bench.
#![cfg_attr(not(test), no_std)]

pub mod capture;
pub mod control;
pub mod cross;
pub mod decoder;
pub mod facts;
pub mod features;
pub mod film;
pub mod heat;
pub mod injector;
pub mod log;
pub mod pipeline;
pub mod planner;
pub mod request;
pub mod scheduler;
pub mod sensors;
pub mod slots;
pub mod status;
pub mod throttle;
pub mod tune;
pub mod turn;
pub mod wires;

pub use lughesen_cal::{self as cal, table};

#[cfg(test)]
mod test_hal;
