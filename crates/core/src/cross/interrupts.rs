//! Interrupts for tests: an atomic word that lets one in just before any access, so that a test can try every moment
//! at which a higher priority could cut in.
use core::sync::atomic::Ordering;
use std::cell::{Cell, RefCell};

type Isr = Box<dyn FnMut()>;

thread_local! {
    static PENDING: RefCell<Option<Isr>> = const { RefCell::new(None) };
    static ACCESSES_LEFT: Cell<usize> = const { Cell::new(0) };
}

fn interruption_point() {
    let left = ACCESSES_LEFT.get();
    if left > 0 {
        ACCESSES_LEFT.set(left - 1);
        return;
    }
    // taken out first: the interrupt is not itself interrupted
    if let Some(mut isr) = PENDING.take() { isr(); }
}

/// Runs `scenario` again and again, its interrupt one access later each time, until the work ends before the interrupt
/// comes. The scenario sets up afresh and returns the interrupt and the work. Gives the number of moments tried.
pub fn at_every_access(mut scenario: impl FnMut() -> (Isr, Box<dyn FnOnce()>)) -> usize {
    for moment in 0.. {
        let (isr, work) = scenario();
        ACCESSES_LEFT.set(moment);
        PENDING.set(Some(isr));
        work();
        if PENDING.take().is_some() { return moment; }
    }
    unreachable!()
}

pub struct AtomicU32(core::sync::atomic::AtomicU32);

impl AtomicU32 {
    pub const fn new(v: u32) -> Self { AtomicU32(core::sync::atomic::AtomicU32::new(v)) }
    pub fn load(&self, o: Ordering) -> u32 { interruption_point(); self.0.load(o) }
    pub fn store(&self, v: u32, o: Ordering) { interruption_point(); self.0.store(v, o) }
    pub fn swap(&self, v: u32, o: Ordering) -> u32 { interruption_point(); self.0.swap(v, o) }
}
