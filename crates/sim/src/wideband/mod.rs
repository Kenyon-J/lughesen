//! The wideband controller on SPI: transfer timing and, on the L9780's chip select, the register model. With a sensor
//! fitted (`WbSensor`) the bank also runs the LSU (`lsu`) in the exhaust (`exhaust`), the heater pin's PWM as edges
//! on the L9780's PW input, the injected wiring faults on its pins, and FVOUT for the ADC.
pub mod exhaust;
pub mod l9780;
pub mod lsu;
mod l9780_diag;
pub mod sensor;

use crate::{engine::ExhaustPulse, time::Time};
use l9780::L9780;
use lughesen_hal::{AnalogId, SpiDev, SpiError, SPI_MAX_BYTES};
pub use sensor::{WbFault, WbSample, WbSensor, WbSetup, SENSOR_STEP, THERMAL_STEP};

/// L9780 data sheet table 18.
pub const SPI_CLOCK_HZ: u32 = 4_000_000;
pub const T_LEAD: Time = Time::ns(375);
pub const T_LAG: Time = Time::ns(50);
pub const T_CSN: Time = Time::us(2);

/// A run error of the SPI timing, reported like scheduling errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpiViolation {
    /// A transfer started sooner than tCSN after the previous one ended.
    TcsnTooShort,
}

#[derive(Debug)]
struct Device {
    dev: SpiDev,
    done_at: Option<Time>,
    last_end: Option<Time>,
    tx: Vec<u8>,
    rx: Vec<u8>,
    /// The L9780 on this chip select, if the board has one there.
    l9780: Option<L9780>,
}

/// The SPI devices on the board. No devices means no wideband configured.
#[derive(Debug, Default)]
pub struct WidebandBank {
    devs: Vec<Device>,
    /// The sensor on the L9780, when a run fits one.
    sensor: Option<WbSensor>,
    clock_hz: u32,
    t_lead: Time,
    t_lag: Time,
    pub errors: Vec<(Time, SpiViolation, SpiDev)>,
}

impl WidebandBank {
    pub fn with_device(dev: SpiDev, clock_hz: u32, t_lead: Time, t_lag: Time) -> Self {
        WidebandBank {
            devs: vec![Device { dev, done_at: None, last_end: None, tx: Vec::new(), rx: Vec::new(), l9780: None }],
            sensor: None,
            clock_hz,
            t_lead,
            t_lag,
            errors: Vec::new(),
        }
    }

    /// Begin a transfer. Checks run device, idle, length; a start inside tCSN of the previous end still runs but is
    /// recorded in `errors`.
    pub fn start(&mut self, dev: SpiDev, tx: &[u8], now: Time) -> Result<(), SpiError> {
        let d = self.devs.iter_mut().find(|d| d.dev == dev).ok_or(SpiError::NoDevice)?;
        if d.done_at.is_some() {
            return Err(SpiError::Busy);
        }
        if tx.is_empty() || tx.len() > SPI_MAX_BYTES {
            return Err(SpiError::TooLong);
        }
        if d.last_end.is_some_and(|e| now - e < T_CSN) {
            self.errors.push((now, SpiViolation::TcsnTooShort, dev));
        }
        let bits_ps = (tx.len() as i64 * 8 * 1_000_000_000_000 + self.clock_hz as i64 - 1) / self.clock_hz as i64;
        d.done_at = Some(now + self.t_lead + Time(bits_ps) + self.t_lag);
        d.rx = vec![0; tx.len()];
        d.tx = tx.to_vec();
        if let Some(l) = &mut d.l9780 {
            l.cs_fall(now);
        }
        Ok(())
    }

    /// Bytes received by the last transfer: what the L9780 clocked out, or zeros on a device without one.
    pub fn rx(&self, dev: SpiDev) -> &[u8] {
        self.devs.iter().find(|d| d.dev == dev).map_or(&[], |d| &d.rx)
    }

    /// Put an L9780 on `dev`'s chip select. Panics if the bank has no such device.
    pub fn attach_l9780(&mut self, dev: SpiDev, l: L9780) {
        self.devs.iter_mut().find(|d| d.dev == dev).expect("no SPI device for the L9780").l9780 = Some(l);
    }

    pub fn l9780(&self, dev: SpiDev) -> Option<&L9780> {
        self.devs.iter().find(|d| d.dev == dev)?.l9780.as_ref()
    }

    /// For the world to advance it (to each `next_event`, and to a transfer's start before `start`).
    pub fn l9780_mut(&mut self, dev: SpiDev) -> Option<&mut L9780> {
        self.devs.iter_mut().find(|d| d.dev == dev)?.l9780.as_mut()
    }

    /// Fit the sensor to the L9780 on its chip select. Panics if there is no L9780 there.
    pub fn attach_sensor(&mut self, s: WbSensor) {
        assert!(self.l9780(s.dev).is_some(), "the wideband sensor needs an L9780 on its chip select");
        self.sensor = Some(s);
    }

    /// The fitted sensor and its exhaust, for checks and records.
    pub fn sensor(&self) -> Option<&WbSensor> { self.sensor.as_ref() }

    /// The L9780 the sensor is on and the sensor, for the bank's own stepping.
    fn parts(&mut self) -> Option<(&mut L9780, &mut WbSensor)> {
        let s = self.sensor.as_mut()?;
        let l = self.devs.iter_mut().find(|d| d.dev == s.dev)?.l9780.as_mut()?;
        Some((l, s))
    }

    /// Run the sensor, its exhaust and the L9780 to `t` (the heater pin as last set), taking the plant's new exhaust
    /// pulses and the battery voltage. Call before any transfer starts at `t`, so the status latched at chip select
    /// is current. Idempotent at the same `t`.
    pub fn advance(&mut self, t: Time, pulses: Option<&[ExhaustPulse]>, vbat: f64) {
        if let Some((l, s)) = self.parts() {
            s.advance(l, t, pulses, vbat);
        }
    }

    /// The heater pin (PW) carries `duty` (fraction of the time high) from `t` on.
    pub fn set_heater_pin(&mut self, t: Time, duty: f64) {
        if let Some((l, s)) = self.parts() {
            s.set_duty(l, t, duty);
        }
    }

    /// When the sensor side next needs `advance`: an L9780 step, a PW edge, a sensor or thermal step, an exhaust
    /// pulse or plug arrival, or an injected fault.
    pub fn next_event(&self) -> Option<Time> {
        let s = self.sensor.as_ref()?;
        let l = self.l9780(s.dev)?;
        s.next_event(l)
    }

    /// The sensor's samples since the last call (none without a sensor).
    pub fn take_samples(&mut self) -> Vec<WbSample> { self.sensor.as_mut().map_or_else(Vec::new, |s| s.take_samples()) }

    /// FVOUT for the ADC: its analog channel and voltage.
    pub fn fvout(&self) -> Option<(AnalogId, f64)> {
        let s = self.sensor.as_ref()?;
        Some((s.fvout_ch, self.l9780(s.dev)?.fvout(l9780::WbAnalog::fv(&s.lsu))))
    }

    /// Write wideband.csv every `period` (no-op without a sensor).
    pub fn record_sensor(&mut self, path: &std::path::Path, period: Time) -> anyhow::Result<()> {
        self.sensor.as_mut().map_or(Ok(()), |s| s.record(path, period))
    }

    /// Flush wideband.csv.
    pub fn finish(&mut self) -> anyhow::Result<()> { self.sensor.as_mut().map_or(Ok(()), |s| s.finish()) }

    pub fn next_done(&self) -> Option<Time> {
        self.devs.iter().filter_map(|d| d.done_at).min()
    }

    /// The device whose transfer has finished by `t`, if any (call again for more).
    pub fn complete(&mut self, t: Time) -> Option<SpiDev> {
        let d = self.devs.iter_mut().find(|d| d.done_at.is_some_and(|e| e <= t))?;
        let end = d.done_at.take()?;
        d.last_end = Some(end);
        if let Some(l) = &mut d.l9780 {
            d.rx = l.cs_rise(&d.tx, d.tx.len() * 8, end);
        }
        Some(d.dev)
    }
}

#[cfg(test)]
mod tests {
    use super::{l9780::{status, L9780Config}, *};
    use lughesen_hal::AnalogId;

    fn bank() -> (WidebandBank, SpiDev) {
        let dev = SpiDev::find("WB_CS").unwrap();
        let mut b = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        let cfg = L9780Config { fosc_hz: 4e6, vcca: 5.0, ref2: 2.5, ver: 3, seed: 1 };
        b.attach_l9780(dev, L9780::new(cfg, Time::ZERO));
        (b, dev)
    }

    fn transfer(b: &mut WidebandBank, dev: SpiDev, tx: u64, at: Time) -> u64 {
        b.start(dev, &tx.to_be_bytes(), at).unwrap();
        assert_eq!(b.rx(dev), &[0u8; 8], "nothing received before the transfer ends");
        let done = b.next_done().unwrap();
        assert_eq!(b.complete(done), Some(dev));
        u64::from_be_bytes(b.rx(dev).try_into().unwrap())
    }

    #[test]
    fn l9780_answers_transfers_on_its_device() {
        let (mut b, dev) = bank();
        // REG = 1, CB = 10, power-on defaults.
        let echo_req = (1u64 << 59) | (1 << 52) | (0b11_1111 << 34) | (0b10 << 14);
        let s = transfer(&mut b, dev, echo_req, Time::us(10));
        assert_eq!(status::VER.get(s), 3);
        assert_eq!(status::CB.get(s), 0b10);
        assert_eq!(transfer(&mut b, dev, echo_req, Time::us(50)), echo_req, "echo of the previous frame");
        assert!(b.l9780(dev).is_some());
    }

    /// A bank with the generic board's L9780 and an LSU in still air.
    fn sensor_bank(faults: Vec<(Time, WbFault)>) -> WidebandBank {
        use crate::{boardfile::{BoardFile, CornerMode, GENERIC}, range::Picker};
        use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
        let m = std::collections::HashMap::new();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        let mut p = Picker::new(CornerMode::Typ, &mut g, &m);
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let b = board.wideband.unwrap().resolve(&mut p);
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/sensors/lsu49.toml");
        let lp = lsu::LsuSpec::load(&path).unwrap().resolve("lsu49", &mut p).unwrap();
        let xp = exhaust::ExhaustSpec::default().resolve(&mut p);
        let setup = exhaust::ExhaustSetup { pipe_volume_m3: 1.2e-3, cylinders: vec![], n_feed: 8, t_amb_k: 298.0, p_pa: 1.05e5 };
        let dev = SpiDev::find("WB_CS").unwrap();
        let mut bank = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        let cfg = L9780Config { fosc_hz: b.fosc_hz, vcca: b.vcca, ref2: b.ref2, ver: b.ver, seed: 1 };
        bank.attach_l9780(dev, L9780::new(cfg, Time::ZERO));
        bank.attach_sensor(WbSensor::new(WbSetup {
            dev,
            lsu: lsu::Lsu::new(lp, b.clone(), 25.0),
            exhaust: exhaust::ExhaustPath::new(xp, setup, Time::ZERO),
            fvout_ch: AnalogId(b.fvout_fe.id as u8),
            heater_pwm_hz: b.heater_pwm_hz,
            faults,
            vbat: 14.0,
        }));
        bank
    }

    fn run_to(b: &mut WidebandBank, t: Time) {
        while let Some(e) = b.next_event().filter(|&e| e <= t) {
            b.advance(e, None, 14.0);
        }
        b.advance(t, None, 14.0);
    }

    #[test]
    fn heater_on_time_is_the_low_fraction_of_the_pin() {
        let mut b = sensor_bank(vec![]);
        b.set_heater_pin(Time::ZERO, 0.25); // active low: on 75 % of each 10 ms period
        // each 1 ms thermal step gets the gate's on-time in it: over whole periods, 75 %
        let mut sum = 0.0;
        for ms in 1..=50 {
            run_to(&mut b, Time::ms(ms));
            sum += b.sensor().unwrap().heater_duty();
        }
        assert!((sum / 50.0 - 0.75).abs() < 0.01, "{}", sum / 50.0);
        b.set_heater_pin(Time::ms(50), 1.0);
        run_to(&mut b, Time::ms(60));
        assert_eq!(b.sensor().unwrap().heater_duty(), 0.0);
    }

    #[test]
    fn heater_faults_set_what_the_element_gets() {
        let mut b = sensor_bank(vec![(Time::ms(5), WbFault::HeaterShortGnd)]);
        run_to(&mut b, Time::ms(4));
        assert_eq!(b.sensor().unwrap().faults(), &[]);
        run_to(&mut b, Time::ms(10));
        assert_eq!(b.sensor().unwrap().heater_duty(), 1.0, "shorted low side: on with the gate off");
        assert_eq!(b.sensor().unwrap().faults(), &[WbFault::HeaterShortGnd]);
        for f in [WbFault::HeaterOpen, WbFault::HeaterShortVbat] {
            let mut b = sensor_bank(vec![(Time::ms(5), f)]);
            b.set_heater_pin(Time::ZERO, 0.0); // gate on throughout
            run_to(&mut b, Time::ms(4));
            assert_eq!(b.sensor().unwrap().heater_duty(), 1.0);
            run_to(&mut b, Time::ms(10));
            assert_eq!(b.sensor().unwrap().heater_duty(), 0.0, "{f:?}: no heater current");
        }
    }

    #[test]
    fn no_l9780_means_zeros() {
        let dev = SpiDev::find("WB_CS").unwrap();
        let mut b = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        assert_eq!(transfer(&mut b, dev, u64::MAX, Time::us(10)), 0);
        assert!(b.l9780(dev).is_none());
    }
}
