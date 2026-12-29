//! Lughesen firmware core. No hardware access: everything goes through `lughesen-hal`, so the same code runs on the
//! MCU and on the virtual engine bench.
#![cfg_attr(not(test), no_std)]

pub mod control;
pub mod decoder;
pub mod film;
pub mod scheduler;
pub mod sensors;
pub mod table;
