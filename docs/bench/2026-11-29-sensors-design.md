# Virtual engine bench: sensors and ADC (S2c-1) — design

Date: 2026-11-29. Status: draft for review. Builds on S1, S2a, S2b. Knock sensing and the LSU 4.9 wideband (both run
by the MCU's own ADC/DAC on this board class) are S2c-2.

## 1. Goal

Give the firmware what a real ECU sees from its sensors: raw ADC counts through the board's analog front end, and
crank/cam edges through a VR conditioner or Hall sensor, with the imperfections firmware has to handle (quantisation,
filter lag, noise, supply ratiometry, MAP pulsation, VR amplitude and threshold effects at cranking speed, sensor
faults). Every sensor and front-end value is a min/typ/max range with a source, so runs can sweep part spread.

## 2. HAL: ADC

```rust
/// An analog input, as its index in `lughesen_board::analog::ALL`.
pub struct AnalogId(pub u8);            // find(name), analog()
pub trait Adc {
    /// Latest raw conversion of `ch` (12-bit right-aligned, 0..4095), from the continuous scan.
    fn adc(&self, ch: AnalogId) -> u16;
    /// ADC full scale in volts at the pin (the reference).
    fn adc_vref(&self) -> f32;
}
```

`Adc` joins the `Hal` bundle. This matches the standard STM32H7 arrangement: the ADCs scan their regular channels
continuously into memory by DMA and the firmware reads the latest value. Firmware reads in `on_tick` (1 kHz) for slow
signals and in `on_input_edge` for angle-synchronous sampling (MAP at a fixed crank angle, as production ECUs and
rusEFI do). Callbacks per conversion are not offered (YAGNI; S2c-2 adds the buffered knock window).

On the bench a read is evaluated lazily: the value is the front-end output at the most recent scan instant of that
channel (`floor(t / period) · period + phase`), quantised. A fast scan costs nothing unless read.

## 3. Board: analog front end

`[[input.analog]]` entries in the board file (nets must be analog inputs of the board description), each value a
range:

| Field | Meaning |
|---|---|
| `nets` | analog nets sharing this front end |
| `pull_up_ohm`, `pull_up_to` (`"5v"` / `"3v3"`) | thermistor bias (optional) |
| `r_series_ohm`, `r_shunt_ohm` | divider: pin = source · shunt / (series + shunt) (series alone = protection) |
| `c_filter_nf` | RC filter at the pin, τ = (series ‖ shunt) · C |
| `noise_mv_rms`, `offset_mv` | white noise and offset at the pin (seeded) |
| `scan_period_us` | time between conversions of one channel |

Board-wide: `[adc] vref` (range, default 3.3 V ± 0.5 %), 12 bits, `[sensor_supply] nominal` (5.0 V ± 2 %, one value
per run; sag and short come from faults). Ratiometric sensors use the actual sensor supply, so a firmware that reads `SENS5V_SNS` can
correct. Sensor lag and the RC filter are two first-order stages, integrated exactly over piecewise-constant input: fast
sources (MAP, throttle) are updated every engine step, all channels before every firmware handler, and a read
interpolates to its scan instant.

The generic board gets textbook values (10 kΩ/100 nF style filters, 2.49 kΩ pull-ups, 1:6.6 battery divider), flagged
as estimates. S3 replaces them with the Lughesen board's values from its SPICE results, stored with that
board.

## 4. Sensor components

Component files under `components/sensors/` with ranges and sources:

* **MAP** (ratiometric, V = Vs · (a · p + b), first-order response τ ~ 1 ms): GM 1-bar, Bosch 2.5-bar TMAP class,
  GM 3-bar. Fed from the plenum pressure, or for ITB from a chosen runner or a vacuum log (mean of runners); per-
  sample pressure comes from the engine's step, so intake pulsation reaches the ADC.
* **Thermistors** (NTC, the published resistance table interpolated in ln R against 1/T, exact at the table
  points; thermal time constant): GM CLT/IAT class, Bosch NTC M12 class. CLT and IAT read the profile's coolant and intake temperatures.
* **Throttle position**: the throttle component's two tracks (Bosch style 0–5 V / 5–0 V over 0–90°, already in its
  file), from the plant angle (twin racks: the motorised rack).
* **Pedal**: dual track, track 2 at half the voltage of track 1 (common Bosch/Hella layout), from the profile's
  pedal position.
* **Battery sense**: `supply.vbat` through the board divider.
* **Crank VR sensor**: per tooth, voltage ∝ engine speed × tooth shape (a sinusoid per tooth, larger at the gap
  next to the missing teeth), coefficient from a range (estimate checked against published amplitude-vs-rpm data),
  coil resistance and inductance with the conditioner's input filter giving a speed-dependent phase lag.
  Conditioner modelled after the MAX9926 data sheet: adaptive arming threshold (the data sheet's fraction of the
  previous peak, with its minimum), output edge at the zero crossing; teeth below the minimum threshold produce no edge, so cranking
  at low speed loses teeth.
* **Cam Hall sensor**: clean edges; its small delay is the board's input-path delay.

`[engine] sensors = { map = "...", clt = "...", iat = "...", crank = "vr:..." | "hall", cam = ... }`; omitted =
S1 behaviour (ideal edges, no analog).

## 5. Engine and profile

* Profile segments gain `clt_c`, `iat_c` (defaults 85 °C, 25 °C) and `pedal` (0..1). IAT sets the intake air
  temperature used by the air path; CLT is reported only (no thermal model; an optional warm-up curve
  `clt_c = { from, to, tau_s }`).
* With `throttle = "dbw"` and `dbw_control = "firmware"`, the profile drives the pedal; the firmware sets the
  throttle (S4). The ideal controller keeps using the profile angle.
* The engine publishes `engine.map_pa` and the runner pressures each step (cheap bus writes; sensors read them
  lazily).

## 6. Faults

Scheduled like output faults: `{ at, net, kind }` with kinds `open`, `short_gnd`, `short_5v`, `short_vbat`,
`offset { mv }` on analog nets; `sensor_supply_sag { v }`, `sensor_supply_short`; `track_disagree { deg }` on TPS or
pedal (its firmware-response check is S4); a reversed VR crank sensor is a wiring option (`[sensors] crank = { ..., reversed = true }`). Faults act at the sensor/front-end junction, so the board's divider and filter
shape what the ADC sees.

## 7. Checks

| Check | Fails when |
|---|---|
| `sensor_fault_detect` | an analog fault was injected and the firmware did not report it with a new `Note::SensorFault { ch: AnalogId }` within a set time (default 100 ms); expected for wiring faults, track disagreement and a shorted sensor supply (offsets and a sag inside tolerance are not required) |
| `sensor_false_fault` | the firmware reports a sensor fault that was not injected |

## 8. Data

`analog.csv` (opt-in, decimated): per channel the physical value, pin voltage, and the last count read by the
firmware. `combustion.csv` gains MAP sampled at the firmware's read angle when the firmware reads one. `trigger.csv`
(opt-in): VR voltage, threshold and output edges for chosen cycles.

## 9. Validation

1. MAP and thermistor transfer curves reproduce their data sheet tables within 1 % (MAP) and 2 % of resistance
   (thermistor).
2. A step into an RC front end reaches 63 % in τ ± 2 %; quantisation is one count; noise rms matches the setting.
3. Ratiometry: with the sensor supply at 4.9 V, raw MAP counts drop by 2 % and a firmware that divides by the
   sensor supply reading recovers the pressure within 0.5 %.
4. A test firmware that samples MAP at one crank angle per cylinder sees the runner pulsation on ITBs and a much
   smaller ripple on the plenum.
5. VR: amplitude vs rpm follows the configured coefficient; edge timing lag grows with speed as the filter predicts;
   below a set cranking speed teeth are lost, and with `vr_reversed` the edges move by about half a tooth.
6. Faults: open/short on a thermistor drives the count to the rail as the front end predicts; a test firmware with
   range checks passes `sensor_fault_detect`, one without fails it.
7. S1/S2a/S2b tests unchanged; V8 6000 rpm speed test still ≥ 20× real time with all sensors fitted.

## 10. Sources

* STM32H7 reference manual (ADC 12/16-bit, DMA continuous scan) — via ST documentation saved locally.
* GM 1-bar / 3-bar MAP and GM CLT/IAT tables (widely published, e.g. MegaSquirt and Speeduino documentation);
  Bosch TMAP and NTC M12 data sheets (Bosch Motorsport).
* Bosch Motorsport ETB and pedal data sheets (dual-track layouts).
* Maxim MAX9924–MAX9927 data sheet (adaptive threshold, zero-crossing detection, minimum threshold).
* VR amplitude vs speed: published sensor data (values flagged as estimates until checked).
