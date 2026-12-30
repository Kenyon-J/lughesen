//! Settings. Each is declared once, next to the code that uses it, with [`settings!`]: its comment is the tuner's help, and its
//! unit, range, page and level come along. Checks, storage and the tuning software's pages all follow from that.
//! Design: docs/firmware/2026-12-30-settings-design.md.
#![cfg_attr(not(test), no_std)]

mod cells;
mod group;
mod meta;
pub mod table;
mod tuned;

pub use cells::{Cells, Shape, Switch};
pub use group::{Group, Switched, find};
pub use meta::{Level, Meta, Page, Problem};
pub use tuned::{Origin, Tuned};

#[cfg(test)]
mod tests;
