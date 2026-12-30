//! Hardware for unit tests.
use lughesen_hal::{Adc, AnalogId, Barometer, Level, Note, OutputId, OutputScheduler, Pwm, ScheduleError, Slot, Telemetry, Ticks, Timebase, WallClock, Watchdog};

/// Six compare slots on a 1 MHz clock; records every output edge.
#[derive(Default)]
pub struct Hal {
    pub now: u32,
    pub slots: [Option<(OutputId, Level, Ticks)>; 6],
    pub log: Vec<(u32, OutputId, bool)>,
    pub most: usize,
    pub kicks: u32,
    pub baro_kpa: Option<f32>,
}

impl Hal {
    pub fn write(&mut self, out: OutputId, l: Level) { self.log.push((self.now, out, l == out.output().active)); }
}
impl Timebase for Hal {
    fn now(&self) -> Ticks { Ticks(self.now) }
    fn tick_hz(&self) -> u32 { 1_000_000 }
}
impl WallClock for Hal { fn clock_s(&self) -> Option<u32> { Some(self.now / 1_000_000) } }
impl Barometer for Hal { fn baro_kpa(&self) -> Option<f32> { self.baro_kpa } }
impl OutputScheduler for Hal {
    fn schedule(&mut self, slot: Slot, out: OutputId, level: Level, at: Ticks) -> Result<(), ScheduleError> {
        assert!(at.is_ahead_of(self.now()), "scheduled in the past");
        let held = self.slots[slot.0 as usize].replace((out, level, at));
        assert_eq!(held, None, "slot used twice");
        self.most = self.most.max(self.slots.iter().flatten().count());
        Ok(())
    }
    fn cancel(&mut self, s: Slot) -> bool { self.slots[s.0 as usize].take().is_some() }
    fn set_now(&mut self, out: OutputId, level: Level) { self.write(out, level); }
}
/// Nothing is wired to it.
impl Adc for Hal {
    fn adc(&self, _: AnalogId) -> u16 { 0 }
    fn adc_vref(&self) -> f32 { 3.3 }
}
impl Telemetry for Hal { fn note(&mut self, _: Note) {} }
impl Pwm for Hal { fn set_pwm(&mut self, _: OutputId, _: f32) {} }
impl Watchdog for Hal { fn kick(&mut self) { self.kicks += 1; } }
