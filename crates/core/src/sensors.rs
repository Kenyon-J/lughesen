//! Analog sensors: raw conversions to physical values, wiring faults and what is used instead.
//! Design: docs/firmware/2026-12-29-tables-design.md.
use crate::{table::Curve, turn::{Turn, TurnConfig}};
use lughesen_cal::{Problem, Switch, choice, settings};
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
enum Transfer {
    Linear { min: f32, at_min_v: f32, max: f32, at_max_v: f32 },
    /// Ohm by degC.
    Thermistor(Curve<NTC_POINTS>),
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

/// What a tuner tells of a sensor whose voltage goes straight with what it measures. A macro, because every setting has a name of
/// its own.
macro_rules! straight_sensor {
    ($(#[doc = $about:literal])* $name:ident in $prefix:literal, $unit:literal, $range:expr) => {
        settings! {
            $(#[doc = $about])*
            pub struct $name in $prefix on Sensors {
                /// What it measures at `low_v`.
                pub low: f32 [$unit, $range; setup],
                /// With a 5 V supply, which these sensors follow.
                pub low_v: f32 ["V", 0.0..=5.0; setup],
                /// What it measures at `high_v`.
                pub high: f32 [$unit, $range; setup],
                /// Below `low_v` for a sensor whose voltage falls.
                pub high_v: f32 ["V", 0.0..=5.0; setup],
                /// Outside these two voltages the wiring is faulty.
                pub valid_v: (f32, f32) ["V", 0.0..=5.0; setup],
                /// Smoothing, as a time constant. 0: none.
                pub smooth_ms: f32 ["ms", 0.0..=1000.0; expert],
            }
            rules(s) {
                s.high > s.low => high is "is not above low",
                s.high_v != s.low_v => high_v is "is the same as low_v",
                s.valid_v.1 > s.valid_v.0 => valid_v is "leaves nothing valid",
            }
        }

        impl $name {
            fn on(&self, input: AnalogInput) -> SensorConfig {
                SensorConfig { input, valid: self.valid_v, smooth_ms: self.smooth_ms,
                    transfer: Transfer::Linear { min: self.low, at_min_v: self.low_v, max: self.high, at_max_v: self.high_v } }
            }
        }
    };
}

/// The same for a thermistor.
macro_rules! thermistor {
    ($(#[doc = $about:literal])* $name:ident in $prefix:literal) => {
        settings! {
            $(#[doc = $about])*
            pub struct $name in $prefix on Sensors {
                /// Its resistance by temperature, from the data sheet. Between the points it follows the law of thermistors.
                pub ohm: Curve<NTC_POINTS> ["Ω", 0.1..=1e7, by "°C"; setup],
                /// Outside these two temperatures the wiring is faulty.
                pub valid_c: (f32, f32) ["°C", -100.0..=300.0; setup],
                /// Smoothing, as a time constant. 0: none.
                pub smooth_ms: f32 ["ms", 0.0..=1000.0; expert],
            }
            rules(s) {
                s.ohm.x[0] > -273.0 => ohm is "goes below absolute zero",
                s.ohm.y.windows(2).all(|w| w[1] < w[0]) => ohm is "does not fall with temperature",
                s.valid_c.1 > s.valid_c.0 => valid_c is "leaves nothing valid",
            }
        }

        impl $name {
            fn on(&self, input: AnalogInput) -> SensorConfig {
                SensorConfig { input, valid: self.valid_c, smooth_ms: self.smooth_ms, transfer: Transfer::Thermistor(self.ohm) }
            }
        }
    };
}

straight_sensor!(
    /// Manifold pressure sensor.
    MapSensor in "map.", "kPa", -100.0..=1000.0);
straight_sensor!(
    /// Throttle position sensor.
    TpsSensor in "tps.", "%", -100.0..=200.0);
straight_sensor!(
    /// Accelerator pedal sensor.
    PedalSensor in "pedal.", "%", -100.0..=200.0);
thermistor!(
    /// Coolant temperature sensor.
    CltSensor in "clt.");
thermistor!(
    /// Intake air temperature sensor.
    IatSensor in "iat.");

/// Whose pressure the manifold sensor sees.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MapPlace {
    #[default]
    /// Averaged over one firing interval.
    Plenum,
    /// Averaged over the whole cycle.
    Runner,
}
choice!(MapPlace { Plenum = "all cylinders", Runner = "one cylinder" });

settings! {
    /// What is fitted to the engine.
    pub struct SensorsCal in "" on Sensors {
        pub map: Switch<MapSensor>,
        /// How many cylinders draw from where manifold pressure is taken: all from a common plenum, one from its own throttle.
        pub map_place: MapPlace ["", 0.0..=1.0; setup],
        pub tps: Switch<TpsSensor>,
        pub pedal: Switch<PedalSensor>,
        pub clt: Switch<CltSensor>,
        /// Coolant temperature assumed without a good sensor.
        pub fallback_clt_c: f32 ["°C", -40.0..=150.0; expert],
        pub iat: Switch<IatSensor>,
        /// Intake air temperature assumed without a good sensor.
        pub fallback_iat_c: f32 ["°C", -40.0..=150.0; expert],
        /// Battery voltage assumed when it cannot be read.
        pub fallback_v: f32 ["V", 6.0..=18.0; expert],
    }
}

/// A data sheet's points (degC, ohm), temperature rising, as a full curve: beyond the last it goes on as the last two do. None
/// for fewer than two, too many, or a table that is not a thermistor's.
pub fn thermistor_curve(points: &[(f32, f32)]) -> Option<Curve<NTC_POINTS>> {
    let mut c = Curve::default();
    if points.len() < 2 || points.len() > NTC_POINTS { return None; }
    for (i, p) in points.iter().enumerate() { (c.x[i], c.y[i]) = *p; }
    let (a, b) = (points[points.len() - 2], points[points.len() - 1]);
    let inv = |t: f32| 1.0 / (t + 273.15);
    for (k, i) in (points.len()..NTC_POINTS).enumerate() {
        c.x[i] = b.0 + 1.0 + k as f32;
        c.y[i] = b.1 * libm::expf(libm::logf(b.1 / a.1) * (inv(c.x[i]) - inv(b.0)) / (inv(b.0) - inv(a.0)));
    }
    (c.rises() && c.y.windows(2).all(|w| w[1] < w[0] && w[1] > 0.0)).then_some(c)
}

/// Where the board has an input for a sensor, and what is between the connector and the converter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnalogInput {
    pub ch: AnalogId,
    pub fe: FrontEnd,
}

/// One sensor on one input.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SensorConfig {
    input: AnalogInput,
    transfer: Transfer,
    /// Outside this the wiring is faulty: volts (at a 5 V supply) for a linear sensor, degC for a thermistor.
    valid: (f32, f32),
    smooth_ms: f32,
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
                let c = thermistor(t, self.input.fe.resistance(share));
                (c, c)
            }
        };
        (x, judged >= self.valid.0 && judged <= self.valid.1)
    }
}

/// Temperature for a resistance, straight in ln R against 1/T between the table's points and beyond its ends.
fn thermistor(t: &Curve<NTC_POINTS>, ohm: f32) -> f32 {
    if ohm.is_infinite() { return -273.0; }
    if ohm <= 0.0 { return 1000.0; }
    let i = t.y.partition_point(|r| *r >= ohm).clamp(1, NTC_POINTS - 1);
    let (a, b) = ((t.x[i - 1], t.y[i - 1]), (t.x[i], t.y[i]));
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

    fn read(&self, raw: u16, supply_pin_share: f32) -> (f32, bool) {
        self.cfg.convert(raw as f32 / COUNTS * self.cfg.input.fe.gain() / supply_pin_share)
    }

    /// Every millisecond. Between the first bad reading and the fault report the last good value stands.
    fn tick(&mut self, raw: u16, hal: &mut impl Telemetry, supply: f32) {
        let (x, ok) = self.read(raw, supply);
        if ok == self.faulty {
            self.count += 1;
            if !ok && self.count == 1 && self.value.is_some() { self.value = Some(self.past[HISTORY - 1]); }
            if self.count >= if ok { RECOVER_MS } else { FAULT_MS } {
                (self.faulty, self.count, self.value) = (!ok, 0, ok.then_some(x));
                self.past = [x; HISTORY];
                if !ok { hal.note(Note::SensorFault { ch: self.cfg.input.ch }); }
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

/// The board's side of the sensors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorInputs {
    /// ADC full scale, V. Matters for the battery and the supply check only: the sensors are measured against their
    /// supply by the same ADC.
    pub adc_vref: f32,
    pub battery: SupplyConfig,
    pub sensor_supply: SupplyConfig,
    /// None: this board has no input for it.
    pub map: Option<AnalogInput>,
    pub tps: Option<AnalogInput>,
    pub pedal: Option<AnalogInput>,
    pub clt: Option<AnalogInput>,
    pub iat: Option<AnalogInput>,
}

/// The converters' counts, by sensor. 0 for one that is not connected.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Raw {
    pub sensor_supply: u16,
    pub battery: u16,
    pub map: u16,
    pub tps: u16,
    pub pedal: u16,
    pub clt: u16,
    pub iat: u16,
}

impl Raw {
    pub fn read(hal: &impl Adc, at: &SensorInputs) -> Raw {
        let of = |i: Option<AnalogInput>| i.map_or(0, |i| hal.adc(i.ch));
        Raw { sensor_supply: hal.adc(at.sensor_supply.ch), battery: hal.adc(at.battery.ch), map: of(at.map), tps: of(at.tps), pedal: of(at.pedal), clt: of(at.clt), iat: of(at.iat) }
    }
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
    inputs: SensorInputs,
    cal: SensorsCal,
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

impl SensorsCal {
    /// What Angle has to measure for these sensors, on an engine of so many cylinders.
    pub fn turn(&self, inputs: &SensorInputs, cylinders: u8) -> TurnConfig {
        let window_deg = match self.map_place { MapPlace::Plenum => 720.0 / cylinders as f32, MapPlace::Runner => 720.0 };
        TurnConfig { window_deg, map: inputs.map.filter(|_| self.map.on).map(|m| m.ch), sensor_supply: inputs.sensor_supply.ch }
    }
}

impl Sensors {
    /// `cal` has been checked. An error names a sensor for which the board has no input.
    pub fn new(inputs: SensorInputs, cal: SensorsCal) -> Result<Self, Problem> {
        // a sensor that is fitted, on the input that there must then be
        macro_rules! channel {
            ($sensor:ident, $type:ty) => {
                match (cal.$sensor.get(), inputs.$sensor) {
                    (None, _) => None,
                    (Some(s), Some(input)) => Some(Channel::new(s.on(input))),
                    (Some(_), None) => return Err(Problem { setting: <$type as lughesen_cal::Switched>::switch().name, why: "needs an input that this board does not have" }),
                }
            };
        }
        Ok(Sensors { map: channel!(map, MapSensor), tps: channel!(tps, TpsSensor), pedal: channel!(pedal, PedalSensor), clt: channel!(clt, CltSensor), iat: channel!(iat, IatSensor),
            battery: None, battery_bad: 0, supply_bad: 0, supply: 5.0 / inputs.adc_vref, teeth: 0, map_mean: None, deep_vacuum: None, rpm: 0.0, still_ms: STILL_MS, inputs, cal })
    }

    pub fn inputs(&self) -> &SensorInputs { &self.inputs }

    /// Volts at the connector.
    fn volts(&self, raw: u16, s: &SupplyConfig) -> f32 { raw as f32 / COUNTS * self.inputs.adc_vref * s.fe.gain() }

    /// Every millisecond. `turn`: the latest from Angle. `expected_map_kpa`: what throttle and speed suggest, if known.
    pub fn on_tick<H: Telemetry>(&mut self, raw: &Raw, hal: &mut H, turn: &Turn, expected_map_kpa: Option<f32>) {
        let v = self.volts(raw.sensor_supply, &self.inputs.sensor_supply);
        let report = |bad: &mut u16, ok: bool, ch, hal: &mut H| {
            *bad = if ok { 0 } else { bad.saturating_add(1) };
            if *bad == FAULT_MS { hal.note(Note::SensorFault { ch }); }
        };
        let supply_ok = in_range(v, self.inputs.sensor_supply.valid);
        report(&mut self.supply_bad, supply_ok, self.inputs.sensor_supply.ch, hal);
        if supply_ok { self.supply = v / self.inputs.adc_vref; }

        let v = self.volts(raw.battery, &self.inputs.battery);
        let ok = in_range(v, self.inputs.battery.valid);
        report(&mut self.battery_bad, ok, self.inputs.battery.ch, hal);
        if ok {
            let old = self.battery.unwrap_or(v);
            self.battery = Some(old + (v - old) / 4.0);
        }

        // With the supply gone every sensor on it reads nonsense: that is one fault, not five.
        if supply_ok {
            let share = self.supply;
            self.deep_vacuum = match (&self.map, expected_map_kpa) {
                (Some(m), Some(expected)) if !m.faulty => m.cfg.transfer.kpa_at(m.cfg.valid.0).filter(|&bottom| {
                    let (x, ok) = m.read(raw.map, share);
                    !ok && x < bottom + 1.0 && expected < bottom + DEEP_VACUUM_KPA
                }),
                _ => None,
            };
            if self.deep_vacuum.is_none() && let Some(m) = &mut self.map { m.tick(raw.map, hal, share); }
            for (c, raw) in [(&mut self.tps, raw.tps), (&mut self.pedal, raw.pedal), (&mut self.clt, raw.clt), (&mut self.iat, raw.iat)] {
                if let Some(c) = c { c.tick(raw, hal, share); }
            }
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
            let of_supply = m.cfg.input.fe.gain() / self.inputs.sensor_supply.fe.gain();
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
            clt_c: good(&self.clt).unwrap_or(self.cal.fallback_clt_c),
            iat_c: good(&self.iat).unwrap_or(self.cal.fallback_iat_c),
            battery_v: self.battery.filter(|_| self.battery_bad < FAULT_MS).unwrap_or(self.cal.fallback_v),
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
