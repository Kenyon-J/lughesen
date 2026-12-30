//! Crossings: how data passes between priorities. Design section 3.
//!
//! | From -> to | Tool | Why it is safe |
//! |---|---|---|
//! | higher -> lower | [`Newest`] | the reader is the one interrupted, so the reader retries |
//! | lower -> higher | [`Handover`] | the reader cannot be interrupted by the writer |
//! | a stream of events | [`Queue`] | nothing is shared but the two ends; overflow is counted |
//!
//! Each crossing names its two levels and splits into one writer and one reader. A part takes the halves of its own
//! level, so data cannot be sent the wrong way:
//!
//! ```compile_fail
//! # use lughesen_core::cross::{Newest, level::{Angle, Control}};
//! // Angle would wait forever for the Control it interrupted
//! let _ = Newest::<u32, Control, Angle, 1>::new(0);
//! ```
//!
//! ```
//! # use lughesen_core::cross::{Newest, level::{Angle, Control}};
//! let _ = Newest::<u32, Angle, Control, 1>::new(0);
//! ```
use core::{marker::PhantomData, sync::atomic::{fence, Ordering::*}};

#[cfg(not(test))]
use core::sync::atomic::AtomicU32;
#[cfg(test)]
use interrupts::AtomicU32;

/// The priorities, as types.
pub mod level {
    pub trait Level { const PRIORITY: u8; }
    /// Writes the pin that is due, timestamps a tooth.
    pub enum Edge {}
    /// Turns a tooth into a position, plans the next edges.
    pub enum Angle {}
    /// Runs the pipeline every millisecond.
    pub enum Control {}
    /// Everything that can wait.
    pub enum Service {}
    impl Level for Edge { const PRIORITY: u8 = 3; }
    impl Level for Angle { const PRIORITY: u8 = 2; }
    impl Level for Control { const PRIORITY: u8 = 1; }
    impl Level for Service { const PRIORITY: u8 = 0; }
}
use level::Level;

/// A value that crosses as `N` atomic words. Ordinary memory would be a data race.
pub trait Words<const N: usize>: Copy {
    fn to_words(self) -> [u32; N];
    fn from_words(w: [u32; N]) -> Self;
}

impl Words<1> for u32 {
    fn to_words(self) -> [u32; 1] { [self] }
    fn from_words([w]: [u32; 1]) -> Self { w }
}

/// `N` words, each read and written whole.
struct Cells<const N: usize>([AtomicU32; N]);

impl<const N: usize> Cells<N> {
    const fn zero() -> Self { Cells([const { AtomicU32::new(0) }; N]) }
    fn new(w: [u32; N]) -> Self { Cells(w.map(AtomicU32::new)) }
    fn load(&self) -> [u32; N] { core::array::from_fn(|i| self.0[i].load(Relaxed)) }
    fn store(&self, w: [u32; N]) { for (c, w) in self.0.iter().zip(w) { c.store(w, Relaxed) } }
}

/// Ties a half to its value and levels without owning either.
type Names<T, From, To> = PhantomData<fn() -> (T, From, To)>;

/// The newest value from a higher priority (a seqlock).
pub struct Newest<T, From, To, const N: usize> {
    /// Odd while a write is under way.
    seq: AtomicU32,
    value: Cells<N>,
    names: Names<T, From, To>,
}
pub struct NewestWriter<'a, T, From, To, const N: usize>(&'a Newest<T, From, To, N>);
pub struct NewestReader<'a, T, From, To, const N: usize>(&'a Newest<T, From, To, N>);

impl<T: Words<N>, From: Level, To: Level, const N: usize> Newest<T, From, To, N> {
    const DOWNWARD: () = assert!(From::PRIORITY > To::PRIORITY, "a Newest carries data to a lower priority; use a Handover");

    /// Beginning with the value whose words are all 0.
    pub const fn zero() -> Self {
        let () = Self::DOWNWARD;
        Newest { seq: AtomicU32::new(0), value: Cells::zero(), names: PhantomData }
    }
    pub fn new(v: T) -> Self {
        let () = Self::DOWNWARD;
        Newest { seq: AtomicU32::new(0), value: Cells::new(v.to_words()), names: PhantomData }
    }
    pub fn split(&mut self) -> (NewestWriter<'_, T, From, To, N>, NewestReader<'_, T, From, To, N>) {
        (NewestWriter(self), NewestReader(self))
    }
}

impl<T: Words<N>, From, To, const N: usize> NewestWriter<'_, T, From, To, N> {
    pub fn write(&mut self, v: T) {
        let n = self.0.seq.load(Relaxed);
        self.0.seq.store(n.wrapping_add(1), Relaxed);
        fence(Release);
        self.0.value.store(v.to_words());
        self.0.seq.store(n.wrapping_add(2), Release);
    }
}

impl<T: Words<N>, From, To, const N: usize> NewestReader<'_, T, From, To, N> {
    /// Repeats while a write cuts in. Writes are at least a tooth apart and a read takes far less, so once is enough.
    pub fn read(&mut self) -> T {
        loop {
            let before = self.0.seq.load(Acquire);
            let w = self.0.value.load();
            fence(Acquire);
            if before.is_multiple_of(2) && self.0.seq.load(Relaxed) == before { return T::from_words(w); }
        }
    }
}

/// The latest value from a lower priority (two buffers and an index).
pub struct Handover<T, From, To, const N: usize> {
    current: AtomicU32,
    values: [Cells<N>; 2],
    names: Names<T, From, To>,
}
pub struct HandoverWriter<'a, T, From, To, const N: usize>(&'a Handover<T, From, To, N>);
pub struct HandoverReader<'a, T, From, To, const N: usize>(&'a Handover<T, From, To, N>);

impl<T: Words<N>, From: Level, To: Level, const N: usize> Handover<T, From, To, N> {
    pub fn new(v: T) -> Self {
        const { assert!(From::PRIORITY < To::PRIORITY, "a Handover carries data to a higher priority; use a Newest") }
        Handover { current: AtomicU32::new(0), values: [Cells::new(v.to_words()), Cells::new(v.to_words())], names: PhantomData }
    }
    pub fn split(&mut self) -> (HandoverWriter<'_, T, From, To, N>, HandoverReader<'_, T, From, To, N>) {
        (HandoverWriter(self), HandoverReader(self))
    }
}

impl<T: Words<N>, From, To, const N: usize> HandoverWriter<'_, T, From, To, N> {
    pub fn write(&mut self, v: T) {
        let spare = self.0.current.load(Relaxed) ^ 1;
        self.0.values[spare as usize].store(v.to_words());
        self.0.current.store(spare, Release);
    }
}

impl<T: Words<N>, From, To, const N: usize> HandoverReader<'_, T, From, To, N> {
    pub fn read(&mut self) -> T { T::from_words(self.0.values[self.0.current.load(Acquire) as usize].load()) }
}

/// Events in order, one producer and one consumer, in either direction. Holds `LEN` of them; what does not fit is
/// counted, not kept.
pub struct Queue<T, From, To, const N: usize, const LEN: usize> {
    /// Events ever pushed and ever popped; both wrap.
    pushed: AtomicU32,
    popped: AtomicU32,
    lost: AtomicU32,
    slots: [Cells<N>; LEN],
    names: Names<T, From, To>,
}
pub struct QueueWriter<'a, T, From, To, const N: usize, const LEN: usize>(&'a Queue<T, From, To, N, LEN>);
pub struct QueueReader<'a, T, From, To, const N: usize, const LEN: usize>(&'a Queue<T, From, To, N, LEN>);

impl<T: Words<N>, From: Level, To: Level, const N: usize, const LEN: usize> Queue<T, From, To, N, LEN> {
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        const { assert!(LEN.is_power_of_two(), "the counters wrap, so the length must be a power of two") }
        Queue { pushed: AtomicU32::new(0), popped: AtomicU32::new(0), lost: AtomicU32::new(0),
            slots: [const { Cells::zero() }; LEN], names: PhantomData }
    }
    pub fn split(&mut self) -> (QueueWriter<'_, T, From, To, N, LEN>, QueueReader<'_, T, From, To, N, LEN>) {
        (QueueWriter(self), QueueReader(self))
    }
}

impl<T: Words<N>, From, To, const N: usize, const LEN: usize> QueueWriter<'_, T, From, To, N, LEN> {
    pub fn push(&mut self, v: T) {
        let n = self.0.pushed.load(Relaxed);
        if n.wrapping_sub(self.0.popped.load(Acquire)) as usize >= LEN {
            self.0.lost.store(self.0.lost.load(Relaxed).wrapping_add(1), Relaxed);
            return;
        }
        self.0.slots[n as usize % LEN].store(v.to_words());
        self.0.pushed.store(n.wrapping_add(1), Release);
    }
}

impl<T: Words<N>, From, To, const N: usize, const LEN: usize> QueueReader<'_, T, From, To, N, LEN> {
    pub fn pop(&mut self) -> Option<T> {
        let n = self.0.popped.load(Relaxed);
        if self.0.pushed.load(Acquire) == n { return None; }
        let v = T::from_words(self.0.slots[n as usize % LEN].load());
        self.0.popped.store(n.wrapping_add(1), Release);
        Some(v)
    }
    /// Events lost so far, wrapping.
    pub fn lost(&self) -> u32 { self.0.lost.load(Relaxed) }
}

#[cfg(test)]
pub(crate) mod interrupts;
#[cfg(test)]
mod tests;
