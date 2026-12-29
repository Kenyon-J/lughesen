//! Hardware for unit tests.
use lughesen_hal::{Level, Note, OutputId, OutputScheduler, ScheduleError, Slot, Telemetry, Ticks, Timebase, Watchdog};

/// Six compare slots on a 1 MHz clock; records every output edge.
#[derive(Default)]
pub struct Hal {
    pub now: u32,
    pub slots: [Option<(OutputId, Level, Ticks)>; 6],
    pub log: Vec<(u32, OutputId, bool)>,
    pub most: usize,
    pub kicks: u32,
}

impl Hal {
    pub fn write(&mut self, out: OutputId, l: Level) { self.log.push((self.now, out, l == out.output().active)); }
}
impl Timebase for Hal {
    fn now(&self) -> Ticks { Ticks(self.now) }
    fn tick_hz(&self) -> u32 { 1_000_000 }
}
impl OutputScheduler for Hal {
    fn schedule(&mut self, out: OutputId, level: Level, at: Ticks) -> Result<Slot, ScheduleError> {
        assert!(at.is_ahead_of(self.now()), "scheduled in the past");
        let i = self.slots.iter().position(|s| s.is_none()).expect("more edges than slots");
        self.slots[i] = Some((out, level, at));
        self.most = self.most.max(self.slots.iter().flatten().count());
        Ok(Slot(i as u8))
    }
    fn cancel(&mut self, s: Slot) { self.slots[s.0 as usize] = None; }
    fn set_now(&mut self, out: OutputId, level: Level) { self.write(out, level); }
}
impl Telemetry for Hal { fn note(&mut self, _: Note) {} }
impl Watchdog for Hal { fn kick(&mut self) { self.kicks += 1; } }
