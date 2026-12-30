//! Analog sensors: raw conversions to physical values, wiring faults and what is used instead.
//! Design: docs/firmware/2026-12-29-tables-design.md.
use crate::turn::{Turn, TurnConfig};
use lughesen_hal::{Adc, AnalogId, Note, Telemetry};

/// Ticks of 1 ms an input must be out of range before it is reported, and in range before it is trusted again.
const FAULT_MS: u16 = 50;
const RECOVER_MS: u16 = 500;
/// Without a tooth for this long, manifold pressure is read directly instead of averaged by angle.
const STILL_MS: u16 = 250;
/// A manifold reading below the sensor's range is a fault only when the throttle and speed say the pressure should be at
/// least this far above the bottom of the range. In deep vacuum it may simply be true, and the bottom of the range is the
/// best value there is.
const DEEP_VACUUM_KPA: f32 = 10.0;
const COUNTS: f32 = 4095.0;

/// The resistors between the connector and the ADC pin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrontEnd {
    pub series_ohm: f32,
    /// None: no divider.
    pub shunt_ohm: Option<f32>,
    /// To the sensor supply.
    pub pull_up_ohm: Option<f32>,
}

impl FrontEnd {
    /// Connector volts per pin volt.
    fn gain(&self) -> f32 { self.shunt_ohm.map_or(1.0, |r| (self.series_ohm + r) / r) }

    /// Sensor resistance to ground for a connector voltage given as a share of the sensor supply. Infinite when open.
    fn resistance(&self, share: f32) -> f32 {
        let Some(rp) = self.pull_up_ohm else { return f32::INFINITY };
        let through = (1.0 - share) / rp - self.shunt_ohm.map_or(0.0, |r| share / (self.series_ohm + r));
        if through <= 0.0 { f32::INFINITY } else { share / through }
    }
}

pub const NTC_POINTS: usize = 24;

/// What a sensor does. Voltages are given for a 5 V sensor supply, which these sensors follow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Transfer {
    Linear { min: f32, at_min_v: f32, max: f32, at_max_v: f32 },
    /// (degC, ohm), temperature rising. Unused points at the end repeat the last one.
    Thermistor([(f32, f32); NTC_POINTS]),
}

impl Transfer {
    /// Value of a rising linear sensor at `v`.
    fn kpa_at(&self, v: f32) -> Option<f32> {
        match self {
            Transfer::Linear { min, at_min_v, max, at_max_v } if at_max_v > at_min_v => Some(min + (v - at_min_v) / (at_max_v - at_min_v) * (max - min)),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorConfig {
    pub ch: AnalogId,
    pub fe: FrontEnd,
    pub transfer: Transfer,
    /// Outside this the wiring is faulty: volts (at a 5 V supply) for a linear sensor, degC for a thermistor.
    pub valid: (f32, f32),
    /// Smoothing time constant, ms (0: none).
    pub smooth_ms: f32,
}

impl SensorConfig {
    /// Value and whether it is inside the valid range, for a connector voltage as a share of the supply.
    fn convert(&self, share: f32) -> (f32, bool) {
        let (x, judged) = match &self.transfer {
            Transfer::Linear { min, at_min_v, max, at_max_v } => {
                let v = share * 5.0;
                (min + (v - at_min_v) / (at_max_v - at_min_v) * (max - min), v)
            }
            Transfer::Thermistor(t) => {
                let c = thermistor(t, self.fe.resistance(share));
                (c, c)
            }
        };
        (x, judged >= self.valid.0 && judged <= self.valid.1)
    }
}

/// Temperature for a resistance, straight in ln R against 1/T between the table's points and beyond its ends.
fn thermistor(t: &[(f32, f32); NTC_POINTS], ohm: f32) -> f32 {
    if ohm.is_infinite() { return -273.0; }
    if ohm <= 0.0 { return 1000.0; }
    let used = 1 + t.windows(2).take_while(|w| w[1].0 > w[0].0).count();
    let i = t[..used].partition_point(|p| p.1 >= ohm).clamp(1, used - 1);
    let (a, b) = (t[i - 1], t[i]);
    let inv = |c: f32| 1.0 / (c + 273.15);
    let f = libm::logf(ohm / a.1) / libm::logf(b.1 / a.1);
    let y = inv(a.0) + f * (inv(b.0) - inv(a.0));
    if y > 1e-4 { 1.0 / y - 273.15 } else { 1000.0 }
}

/// Good values kept, one a millisecond: when a wire breaks the voltage passes through believable values on its way out of
/// range, so the value held is the one from before that.
const HISTORY: usize = 4;

/// One input: last good value, and how long it has been bad or good.
#[derive(Clone, Copy, Debug)]
struct Channel {
    cfg: SensorConfig,
    value: Option<f32>,
    /// Older values, latest first.
    past: [f32; HISTORY],
    count: u16,
    faulty: bool,
}

impl Channel {
    fn new(cfg: SensorConfig) -> Self { Channel { cfg, value: None, past: [0.0; HISTORY], count: 0, faulty: false } }

    fn read<H: Adc>(&self, hal: &H, supply_pin_share: f32) -> (f32, bool) {
        self.cfg.convert(hal.adc(self.cfg.ch) as f32 / COUNTS * self.cfg.fe.gain() / supply_pin_share)
    }

    /// Every millisecond. Between the first bad reading and the fault report the last good value stands.
    fn tick<H: Adc + Telemetry>(&mut self, hal: &mut H, supply: f32) {
        let (x, ok) = self.read(hal, supply);
        if ok == self.faulty {
            self.count += 1;
            if !ok && self.count == 1 && self.value.is_some() { self.value = Some(self.past[HISTORY - 1]); }
            if self.count >= if ok { RECOVER_MS } else { FAULT_MS } {
                (self.faulty, self.count, self.value) = (!ok, 0, ok.then_some(x));
                self.past = [x; HISTORY];
                if !ok { hal.note(Note::SensorFault { ch: self.cfg.ch }); }
            }
            return;
        }
        self.count = 0;
        if ok {
            let old = self.value.unwrap_or(x);
            if self.value.is_none() { self.past = [x; HISTORY]; }
            self.past.rotate_right(1);
            self.past[0] = old;
            self.value = Some(old + (x - old) / (1.0 + self.cfg.smooth_ms));
        }
    }

    fn good(&self) -> Option<f32> { self.value.filter(|_| !self.faulty) }
}

/// Inputs that are always there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupplyConfig {
    pub ch: AnalogId,
    pub fe: FrontEnd,
    /// Connector volts outside this are a fault.
    pub valid: (f32, f32),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorsConfig {
    /// ADC full scale, V. Matters for the battery and the supply check only: the sensors are measured against their
    /// supply by the same ADC.
    pub adc_vref: f32,
    pub battery: SupplyConfig,
    pub sensor_supply: SupplyConfig,
    pub map: Option<SensorConfig>,
    pub tps: Option<SensorConfig>,
    /// Accelerator pedal, %.
    pub pedal: Option<SensorConfig>,
    pub clt: Option<SensorConfig>,
    pub iat: Option<SensorConfig>,
    /// Manifold pressure is averaged over this much crank rotation: the firing interval, or 720 for one runner of
    /// individual throttles.
    pub map_window_deg: f32,
    /// Used when the battery, coolant or air temperature reading is missing or faulty.
    pub fallback_v: f32,
    pub fallback_clt_c: f32,
    pub fallback_iat_c: f32,
}

/// Sensor values, already replaced where a fallback exists.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Readings {
    /// kPa. None: no sensor, or a faulty one.
    pub map_kpa: Option<f32>,
    /// 0..100 %, or a little less than 0 when the sensor reads low at the closed stop.
    pub tps_pct: Option<f32>,
    /// The latest throttle reading was out of range, but not for long enough to be a fault: `tps_pct` is an older value.
    pub tps_suspect: bool,
    /// 0..100 %. None: no pedal sensor, or a faulty one.
    pub pedal_pct: Option<f32>,
    pub clt_c: f32,
    pub iat_c: f32,
    pub battery_v: f32,
    /// Mean over the same rotation as the manifold pressure. 0: not turning, or not known yet.
    pub rpm: f32,
    /// Seconds on the clock that runs with the key off, when it can be relied on.
    pub clock_s: Option<u32>,
    /// Air pressure by the board's own sensor.
    pub baro_kpa: Option<f32>,
    /// The crank turns, though its speed may not be known yet.
    pub turning: bool,
}

pub struct Sensors {
    cfg: SensorsConfig,
    map: Option<Channel>,
    tps: Option<Channel>,
    pedal: Option<Channel>,
    clt: Option<Channel>,
    iat: Option<Channel>,
    battery: Option<f32>,
    /// Bad readings in a row; the fault stands from `FAULT_MS` on.
    battery_bad: u16,
    supply_bad: u16,
    /// Sensor supply at its pin, as a share of the ADC range, for a connector voltage of one supply.
    supply: f32,
    /// Of the last `Turn` taken.
    teeth: u32,
    map_mean: Option<f32>,
    /// The bottom of the sensor's range, while the pressure is credibly below it.
    deep_vacuum: Option<f32>,
    rpm: f32,
    still_ms: u16,
}

impl SensorsConfig {
    /// What Angle has to measure for these sensors.
    pub fn turn(&self) -> TurnConfig {
        TurnConfig { window_deg: self.map_window_deg, map: self.map.map(|m| m.ch), sensor_supply: self.sensor_supply.ch }
    }
}

impl Sensors {
    pub fn new(cfg: SensorsConfig) -> Self {
        let c = |s: Option<SensorConfig>| s.map(Channel::new);
        Sensors { map: c(cfg.map), tps: c(cfg.tps), pedal: c(cfg.pedal), clt: c(cfg.clt), iat: c(cfg.iat), battery: None, battery_bad: 0, supply_bad: 0,
            supply: 5.0 / cfg.adc_vref, teeth: 0, map_mean: None, deep_vacuum: None, rpm: 0.0, still_ms: STILL_MS, cfg }
    }

    /// Volts at the connector.
    fn volts<H: Adc>(&self, hal: &H, s: &SupplyConfig) -> f32 { hal.adc(s.ch) as f32 / COUNTS * self.cfg.adc_vref * s.fe.gain() }

    /// Every millisecond. `turn`: the latest from Angle. `expected_map_kpa`: what throttle and speed suggest, if known.
    pub fn on_tick<H: Adc + Telemetry>(&mut self, hal: &mut H, turn: &Turn, expected_map_kpa: Option<f32>) {
        let v = self.volts(hal, &self.cfg.sensor_supply);
        let report = |bad: &mut u16, ok: bool, ch, hal: &mut H| {
            *bad = if ok { 0 } else { bad.saturating_add(1) };
            if *bad == FAULT_MS { hal.note(Note::SensorFault { ch }); }
        };
        let supply_ok = in_range(v, self.cfg.sensor_supply.valid);
        report(&mut self.supply_bad, supply_ok, self.cfg.sensor_supply.ch, hal);
        if supply_ok { self.supply = v / self.cfg.adc_vref; }

        let v = self.volts(hal, &self.cfg.battery);
        let ok = in_range(v, self.cfg.battery.valid);
        report(&mut self.battery_bad, ok, self.cfg.battery.ch, hal);
        if ok {
            let old = self.battery.unwrap_or(v);
            self.battery = Some(old + (v - old) / 4.0);
        }

        // With the supply gone every sensor on it reads nonsense: that is one fault, not five.
        if supply_ok {
            let share = self.supply;
            self.deep_vacuum = match (&self.map, expected_map_kpa) {
                (Some(m), Some(expected)) if !m.faulty => m.cfg.transfer.kpa_at(m.cfg.valid.0).filter(|&bottom| {
                    let (x, ok) = m.read(hal, share);
                    !ok && x < bottom + 1.0 && expected < bottom + DEEP_VACUUM_KPA
                }),
                _ => None,
            };
            if self.deep_vacuum.is_none() && let Some(m) = &mut self.map { m.tick(hal, share); }
            for c in [&mut self.tps, &mut self.pedal, &mut self.clt, &mut self.iat].into_iter().flatten() { c.tick(hal, share); }
        }
        self.follow(turn);
    }

    /// Speed and manifold pressure over the last stretch of rotation.
    fn follow(&mut self, turn: &Turn) {
        if turn.teeth != self.teeth { (self.teeth, self.still_ms, self.rpm) = (turn.teeth, 0, turn.rpm); }
        self.still_ms = self.still_ms.saturating_add(1);
        if self.still_ms >= STILL_MS {
            (self.map_mean, self.rpm) = (None, 0.0);
        } else if self.supply_bad == 0 && let (Some(m), Some(share)) = (&self.map, &turn.map) {
            let of_supply = m.cfg.fe.gain() / self.cfg.sensor_supply.fe.gain();
            let good = |x: f32| m.cfg.convert(x * of_supply).1;
            // with a bad sample in the window the old mean stands
            if good(share.low) && good(share.high) { self.map_mean = Some(m.cfg.convert(share.mean * of_supply).0); }
        }
    }

    pub fn readings(&self) -> Readings {
        let supply_lost = self.supply_bad >= FAULT_MS;
        let good = |c: &Option<Channel>| c.as_ref().filter(|_| !supply_lost).and_then(|c| c.good());
        Readings {
            map_kpa: good(&self.map).map(|direct| self.deep_vacuum.or(self.map_mean).unwrap_or(direct)),
            tps_pct: good(&self.tps).map(|x| x.clamp(-5.0, 100.0)),
            tps_suspect: self.supply_bad > 0 || self.tps.as_ref().is_some_and(|c| !c.faulty && c.count > 0),
            pedal_pct: good(&self.pedal).map(|x| x.clamp(0.0, 100.0)),
            clt_c: good(&self.clt).unwrap_or(self.cfg.fallback_clt_c),
            iat_c: good(&self.iat).unwrap_or(self.cfg.fallback_iat_c),
            battery_v: self.battery.filter(|_| self.battery_bad < FAULT_MS).unwrap_or(self.cfg.fallback_v),
            rpm: self.rpm,
            clock_s: None,
            baro_kpa: None,
            turning: false,
        }
    }
}

fn in_range(v: f32, r: (f32, f32)) -> bool { v >= r.0 && v <= r.1 }

#[cfg(test)]
pub(crate) mod tests;
