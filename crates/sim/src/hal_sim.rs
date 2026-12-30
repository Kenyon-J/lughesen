//! `lughesen-hal` implemented on virtual time. Calls made by the firmware during a handler are queued here and
//! applied by the world at the handler's time.
use crate::time::Time;
use lughesen_board::{self as lb, Level};
use lughesen_hal::*;

#[derive(Clone, Copy, Debug)]
pub struct Compare {
    pub at: Time,
    pub out: OutputId,
    pub level: Level,
    pub fired: bool,
}

pub struct SimHal {
    pub(crate) now: Time,
    tick_hz: u32,
    ps_per_tick: i64,
    pub(crate) slots: Vec<Option<Compare>>,
    /// Pin writes queued by handlers: 0/1 for levels, 0..1 for PWM duties.
    pub(crate) pin_writes: Vec<(OutputId, f64)>,
    pub(crate) input_levels: Vec<Level>,
    kick_level: Level,
    wdt: Option<OutputId>,
    pub(crate) readback_req: bool,
    pub(crate) notes: Vec<(Time, Note)>,
    pub(crate) errors: Vec<(Time, ScheduleError, OutputId)>,
    /// What the clock that runs with the key off shows as the run begins.
    pub clock_from_s: Option<u32>,
    pub baro_kpa: Option<f32>,
    pub analog: crate::analog::AnalogBank,
    pub knock: crate::knock::KnockBank,
    pub wb: crate::wideband::WidebandBank,
}

impl SimHal {
    pub fn new(tick_hz: u32, slots: usize, watchdog_kick: &str) -> anyhow::Result<Self> {
        anyhow::ensure!(tick_hz > 0 && 1_000_000_000_000i64 % tick_hz as i64 == 0, "tick_hz {tick_hz} must divide 1 THz");
        Ok(SimHal {
            now: Time::ZERO,
            tick_hz,
            ps_per_tick: 1_000_000_000_000 / tick_hz as i64,
            slots: vec![None; slots],
            pin_writes: Vec::new(),
            input_levels: vec![Level::Low; lb::input::ALL.len()],
            kick_level: Level::Low,
            wdt: OutputId::find(watchdog_kick),
            readback_req: false,
            notes: Vec::new(),
            errors: Vec::new(),
            clock_from_s: Some(0),
            baro_kpa: Some((crate::engine::cylinder::P_ATM / 1e3) as f32),
            analog: crate::analog::AnalogBank::default(),
            knock: crate::knock::KnockBank::default(),
            wb: crate::wideband::WidebandBank::default(),
        })
    }

    pub fn ticks_at(&self, t: Time) -> Ticks {
        Ticks(t.0.div_euclid(self.ps_per_tick) as u64 as u32)
    }

    /// Time of the tick boundary at or after `now` where the counter reads `at`.
    fn time_of(&self, at: Ticks) -> Time {
        let base = self.now.0.div_euclid(self.ps_per_tick);
        let d = at.since(self.ticks_at(self.now)) as i64;
        Time((base + d) * self.ps_per_tick)
    }

    pub(crate) fn next_compare(&self) -> Option<Time> {
        self.slots.iter().flatten().filter(|c| !c.fired).map(|c| c.at).min()
    }
}

impl Timebase for SimHal {
    fn now(&self) -> Ticks { self.ticks_at(self.now) }
    fn tick_hz(&self) -> u32 { self.tick_hz }
}

impl WallClock for SimHal {
    fn clock_s(&self) -> Option<u32> { self.clock_from_s.map(|s| s + self.now.as_secs_f64() as u32) }
}

impl Barometer for SimHal {
    fn baro_kpa(&self) -> Option<f32> { self.baro_kpa }
}

impl OutputScheduler for SimHal {
    fn schedule(&mut self, slot: Slot, out: OutputId, level: Level, at: Ticks) -> Result<(), ScheduleError> {
        let r = if !at.is_ahead_of(self.now()) {
            Err(ScheduleError::InPast)
        } else {
            let t = self.time_of(at).max(self.now);
            match self.slots.get_mut(slot.0 as usize) {
                Some(s @ None) => {
                    *s = Some(Compare { at: t, out, level, fired: false });
                    Ok(())
                }
                _ => Err(ScheduleError::SlotTaken),
            }
        };
        if let Err(e) = r {
            self.errors.push((self.now, e, out));
        }
        r
    }

    /// The pin is written when the compare interrupt runs, so until then an edge can still be withdrawn.
    fn cancel(&mut self, slot: Slot) -> bool { self.slots.get_mut(slot.0 as usize).is_some_and(|s| s.take().is_some()) }

    fn set_now(&mut self, out: OutputId, level: Level) { self.pin_writes.push((out, crate::paths::level_value(level))); }
}

impl Gpio for SimHal {
    fn read(&self, input: InputId) -> Level { self.input_levels[input.0 as usize] }
}

impl Watchdog for SimHal {
    fn kick(&mut self) {
        if let Some(w) = self.wdt {
            self.kick_level = self.kick_level.inverted();
            self.pin_writes.push((w, crate::paths::level_value(self.kick_level)));
        }
    }
}

impl Pwm for SimHal {
    fn set_pwm(&mut self, out: OutputId, duty: f32) { self.pin_writes.push((out, (duty as f64).clamp(0.0, 1.0))); }
}

impl Adc for SimHal {
    fn adc(&self, ch: AnalogId) -> u16 { self.analog.read(ch, self.now) }
    fn adc_vref(&self) -> f32 { self.analog.vref as f32 }
}

impl KnockCapture for SimHal {
    fn start_knock(&mut self, w: KnockWindow) -> Result<(), KnockError> {
        // validate the channel and arguments before the time, so errors do not depend on when they are asked
        self.knock.check(&w)?;
        if !w.start.is_ahead_of(self.now()) {
            return Err(KnockError::InPast);
        }
        let t = self.time_of(w.start).max(self.now);
        self.knock.start(&w, t)
    }
    fn knock_samples(&self, ch: AnalogId) -> &[u16] { self.knock.samples(ch) }
}

impl Spi for SimHal {
    fn start_spi(&mut self, dev: SpiDev, tx: &[u8]) -> Result<(), SpiError> { self.wb.start(dev, tx, self.now) }
    fn spi_rx(&self, dev: SpiDev) -> &[u8] { self.wb.rx(dev) }
}

impl Readback for SimHal {
    fn start_readback(&mut self) { self.readback_req = true; }
}

impl Telemetry for SimHal {
    fn note(&mut self, note: Note) { self.notes.push((self.now, note)); }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_and_compare_times() {
        let mut h = SimHal::new(100_000_000, 2, "WDT_KICK").unwrap();
        h.now = Time(12_345); // 1.2345 ticks of 10 ns
        assert_eq!(h.now(), Ticks(1));
        let inj = OutputId::find("INJ1_CMD").unwrap();
        h.schedule(Slot(1), inj, Level::High, Ticks(101)).unwrap();
        assert_eq!(h.slots[1].unwrap().at, Time::ns(1010));
        assert_eq!(h.schedule(Slot(1), inj, Level::Low, Ticks(300)), Err(ScheduleError::SlotTaken));
        assert_eq!(h.schedule(Slot(2), inj, Level::Low, Ticks(300)), Err(ScheduleError::SlotTaken));
        assert!(h.cancel(Slot(1)));
        assert!(!h.cancel(Slot(1)) && !h.cancel(Slot(2)));
        assert_eq!(h.schedule(Slot(0), inj, Level::Low, Ticks(0)), Err(ScheduleError::InPast));
        assert_eq!(h.errors.len(), 3);
        assert_eq!(h.ticks_at(Time(42_949_672_960_000 + 10_000)), Ticks(1)); // wrap after 2^32 ticks
    }

    fn spi_hal() -> (SimHal, SpiDev) {
        use crate::wideband::*;
        let mut h = SimHal::new(100_000_000, 1, "WDT_KICK").unwrap();
        let dev = SpiDev::find("WB_CS").unwrap();
        h.wb = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        (h, dev)
    }

    #[test]
    fn spi_rejects_bad_transfers() {
        let (mut h, dev) = spi_hal();
        assert_eq!(h.start_spi(SpiDev(7), &[0]), Err(SpiError::NoDevice));
        assert_eq!(h.start_spi(dev, &[]), Err(SpiError::TooLong));
        assert_eq!(h.start_spi(dev, &[0; SPI_MAX_BYTES + 1]), Err(SpiError::TooLong));
        assert_eq!(SimHal::new(100_000_000, 1, "WDT_KICK").unwrap().start_spi(dev, &[0]), Err(SpiError::NoDevice));
        assert!(h.start_spi(dev, &[0; SPI_MAX_BYTES]).is_ok());
        assert_eq!(h.start_spi(dev, &[0]), Err(SpiError::Busy));
    }

    #[test]
    fn spi_transfer_takes_lead_bits_and_lag() {
        let (mut h, dev) = spi_hal();
        h.now = Time::us(10);
        h.start_spi(dev, &[0xAA; 8]).unwrap();
        let done = Time::us(10) + Time::ns(375) + Time::us(16) + Time::ns(50);
        assert_eq!(h.wb.next_done(), Some(done));
        assert_eq!(h.start_spi(dev, &[0]), Err(SpiError::Busy));
        assert_eq!(h.wb.complete(done - Time(1)), None);
        assert_eq!(h.wb.complete(done), Some(dev));
        assert_eq!(h.wb.next_done(), None);
        assert_eq!(h.spi_rx(dev), &[0u8; 8]);
    }

    #[test]
    fn spi_tcsn_violation_is_recorded() {
        let (mut h, dev) = spi_hal();
        h.start_spi(dev, &[1]).unwrap();
        let done = h.wb.next_done().unwrap();
        h.wb.complete(done);
        h.now = done + Time::ns(1900);
        h.start_spi(dev, &[1]).unwrap(); // still starts, but is flagged
        assert_eq!(h.wb.errors, vec![(done + Time::ns(1900), crate::wideband::SpiViolation::TcsnTooShort, dev)]);
        let done = h.wb.next_done().unwrap();
        h.wb.complete(done);
        h.now = done + Time::us(2);
        h.start_spi(dev, &[1]).unwrap();
        assert_eq!(h.wb.errors.len(), 1);
    }

    #[test]
    fn kick_toggles_the_watchdog_pin() {
        let mut h = SimHal::new(100_000_000, 1, "WDT_KICK").unwrap();
        h.kick();
        h.kick();
        let w = OutputId::find("WDT_KICK").unwrap();
        assert_eq!(h.pin_writes, vec![(w, 1.0), (w, 0.0)]);
        let pwm = OutputId::find("DBW_PWM").unwrap();
        h.set_pwm(pwm, 1.7);
        h.set_pwm(pwm, 0.25);
        assert_eq!(&h.pin_writes[2..], &[(pwm, 1.0), (pwm, 0.25)]);
    }
}
