//! The edges waiting in the compare slots, shared by Edge, which makes them happen, and Angle, which may change its
//! mind. Whoever takes an edge out has it alone, so it either happens or is withdrawn, and both sides know which.
//! Design section 3.
use core::sync::atomic::Ordering::*;
use lughesen_hal::{Level, OutputId, Slot};

#[cfg(not(test))]
use core::sync::atomic::AtomicU32;
#[cfg(test)]
use crate::cross::interrupts::AtomicU32;

const EMPTY: u32 = 0;
const HELD: u32 = 1 << 31;
const HIGH: u32 = 1 << 8;

/// One word per slot: empty, or the output and the level it is to be driven to.
pub struct Slots<const N: usize>([AtomicU32; N]);

impl<const N: usize> Default for Slots<N> {
    fn default() -> Self { Slots(core::array::from_fn(|_| AtomicU32::new(EMPTY))) }
}

impl<const N: usize> Slots<N> {
    /// False when there is no such slot, or it still holds an edge.
    pub fn put(&self, slot: Slot, out: OutputId, level: Level) -> bool {
        let Some(word) = self.0.get(slot.0 as usize) else { return false };
        if word.load(Relaxed) != EMPTY { return false; }
        word.store(HELD | if level == Level::High { HIGH } else { 0 } | out.0 as u32, Release);
        true
    }

    /// Take the edge out of `slot`: Edge to make it happen, Angle to withdraw it. None when the other was first.
    pub fn take(&self, slot: Slot) -> Option<(OutputId, Level)> {
        let word = self.0.get(slot.0 as usize)?;
        let w = word.swap(EMPTY, AcqRel);
        (w != EMPTY).then_some((OutputId(w as u8), if w & HIGH != 0 { Level::High } else { Level::Low }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cross::interrupts::at_every_access;
    use std::{cell::Cell, rc::Rc};

    #[test]
    fn a_slot_gives_back_what_was_put_in_once() {
        let s = Slots::<2>::default();
        for (out, level) in [(OutputId(0), Level::Low), (OutputId(255), Level::High)] {
            assert_eq!(s.take(Slot(1)), None);
            assert!(s.put(Slot(1), out, level));
            assert!(!s.put(Slot(1), out, level), "still held");
            assert_eq!(s.take(Slot(1)), Some((out, level)));
        }
        assert!(!s.put(Slot(2), OutputId(0), Level::Low), "no such slot");
        assert_eq!(s.take(Slot(2)), None);
    }

    /// The edge falls due at every moment of its withdrawal.
    #[test]
    fn an_edge_happens_or_is_withdrawn_never_both() {
        let (happened, withdrawn) = (Rc::new(Cell::new(0)), Rc::new(Cell::new(0)));
        let moments = at_every_access(|| {
            let s: &'static Slots<1> = Box::leak(Box::default());
            s.put(Slot(0), OutputId(3), Level::High);
            let before = happened.get() + withdrawn.get();
            let (h, h2, w) = (happened.clone(), happened.clone(), withdrawn.clone());
            (Box::new(move || if s.take(Slot(0)).is_some() { h.set(h.get() + 1) }), Box::new(move || {
                if s.take(Slot(0)).is_some() { w.set(w.get() + 1) }
                assert_eq!(h2.get() + w.get(), before + 1);
            }))
        });
        assert!(moments >= 1 && happened.get() >= 1 && withdrawn.get() >= 1, "both orders tried");
    }
}
