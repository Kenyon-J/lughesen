//! The engine by its tables: what the readings mean (`judge`), what the tables want (`propose`), and the pulses that give
//! it (`plan`). The pipeline calls them in that order.
//! Design: docs/firmware/2026-12-29-tables-design.md.
use crate::{facts::{EngineState, Facts}, film::{Film, FilmCal}, heat::{AtShutOff, Heat, HeatCal}, injector::{Injector, Pulse}, request::{Offer, cut_order}, scheduler::{MAX_CYLINDERS, Plan}, sensors::Readings, table::{Curve, Table, solve}};

/// Gas constant of air, J/(kg K).
const R_AIR: f32 = 287.05;
/// Air pressure a car can meet, kPa. It changes no faster than this, s: a mountain road.
const BARO_KPA: core::ops::RangeInclusive<f32> = 50.0..=110.0;
const BARO_S: f32 = 1.0;
/// Two good sensors differ by no more than this, kPa. More is a fault, and nothing to correct for.
const SENSORS_APART_KPA: f32 = 5.0;
/// Without a sensor for it: the engine must have stood still this long before the manifold is taken to be at that pressure.
const BARO_SETTLE_MS: u16 = 1000;
/// The trend of the speed is taken over this long: a few firings, which each make the speed jump.
const TREND_S: f32 = 0.05;
/// Pedal below this, %: the driver's foot is off it.
const FOOT_OFF_PCT: f32 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadSource {
    /// Manifold pressure sensor; the estimate from throttle and speed stands in when it fails.
    ManifoldPressure,
    /// Always the estimate from throttle and speed (alpha-N), for engines without a steady manifold pressure.
    Throttle,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    /// Of one cylinder.
    pub displacement_cc: f32,
    pub cylinders: u8,
    /// The cylinder bank of each firing position, 0 or 1: a cut takes from both alike.
    pub banks: [u8; MAX_CYLINDERS],
    /// Manifold pressure of full torque, kPa. Every torque in % is a share of what the engine makes on it.
    pub full_kpa: f32,
    pub stoich_afr: f32,
    pub load: LoadSource,
    /// Volumetric efficiency referred to manifold pressure and charge temperature, by rpm and kPa.
    pub ve: Table<16, 16>,
    pub lambda: Table<8, 8>,
    /// Degrees before TDC, by rpm and kPa.
    pub advance: Table<16, 16>,
    /// Share of the torque left, by degrees later than the advance table. Falls from 1.
    pub late_spark: Curve<6>,
    /// Manifold pressure (kPa) by rpm and throttle %.
    pub map_estimate: Table<12, 12>,
    /// Throttle assumed when its sensor is lost as well as the manifold's: about where it idles.
    pub fallback_tps_pct: f32,
    /// Charge temperature: the coolant's share against the intake air's, by air flow in g/s.
    pub coolant_share: Curve<6>,
    /// Intake manifold behind the throttle, litres. Sets how fast its pressure follows the throttle.
    pub manifold_l: f32,
    /// Intake valve closing, degrees before compression TDC: when a cylinder's air is settled.
    pub ivc_btdc_deg: f32,
    pub injector: Injector,
    /// Richest lambda that still burns well. Below 1 also so that air for the fuel on the walls is always less than the air
    /// that wetted them: it must die away, not feed itself.
    pub richest: f32,
    /// When the injector closes, by rpm.
    pub inj_end_btdc_deg: Curve<8>,
    pub film: FilmCal,
    /// None: a hot restart gets no correction.
    pub heat: Option<HeatCal>,
    /// By battery voltage.
    pub dwell_ms: Curve<8>,
    /// Fuel multipliers by coolant temperature. `crank` stands alone and is referred to lambda 1; `after_start` (an addition) fades to nothing over
    /// `after_start_s` and comes on top of `warm_up`.
    pub crank: Curve<8>,
    pub after_start: Curve<8>,
    pub after_start_s: f32,
    pub warm_up: Curve<8>,
    /// Running above `run_rpm`, cranking again below `crank_rpm`.
    pub run_rpm: f32,
    pub crank_rpm: f32,
    /// Throttle beyond this while cranking: no fuel, to clear a flooded engine.
    pub flood_clear_pct: f32,
}

impl Calibration {
    /// None when usable, else what is wrong.
    pub fn problem(&self) -> Option<&'static str> {
        let rules = [
            (self.displacement_cc > 0.0 && (1..=MAX_CYLINDERS).contains(&(self.cylinders as usize)) && self.stoich_afr > 1.0, "engine size or fuel"),
            (self.banks.iter().all(|b| *b < 2), "cylinder banks"),
            ((80.0..=400.0).contains(&self.full_kpa), "pressure of full torque"),
            (self.ve.valid(0.0, 2.0), "volumetric efficiency table"),
            (self.lambda.valid(0.5, 1.5), "lambda table"),
            (self.advance.valid(-20.0, 60.0), "advance table"),
            (self.late_spark.valid(0.0, 1.0) && self.late_spark.x[0] == 0.0 && self.late_spark.y[0] == 1.0 && self.late_spark.y.windows(2).all(|w| w[0] >= w[1]), "late spark curve"),
            (self.map_estimate.valid(1.0, 500.0), "manifold pressure estimate"),
            (self.fallback_tps_pct >= 0.0 && self.fallback_tps_pct <= 100.0, "fallback throttle"),
            (self.coolant_share.valid(0.0, 1.0), "coolant share"),
            (self.injector.usable(), "injector"),
            ((0.6..=0.95).contains(&self.richest), "richest mixture"),
            (self.manifold_l > 0.0, "manifold volume"),
            (self.ivc_btdc_deg.is_finite() && self.inj_end_btdc_deg.valid(self.ivc_btdc_deg, 719.0), "end of injection"),
            (self.film.usable(), "fuel film"),
            (self.heat.is_none_or(|h| h.usable()), "heat after a stand"),
            (self.dwell_ms.valid(0.0, 20.0), "dwell"),
            (self.crank.valid(0.0, 10.0) && self.warm_up.valid(0.0, 5.0) && self.after_start.valid(0.0, 5.0), "enrichment"),
            (self.after_start_s > 0.0, "after-start time"),
            (self.crank_rpm > 0.0 && self.run_rpm > self.crank_rpm, "cranking speeds"),
            (self.flood_clear_pct > 0.0, "flood clear"),
        ];
        rules.into_iter().find(|r| !r.0).map(|r| r.1)
    }
}

/// What the tables want for one cylinder. All zero when the engine is stopped.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Demand {
    /// Target from the table, before enrichment.
    pub lambda: f32,
    pub enrichment: f32,
    /// Fuel wanted in the cylinder; each injection differs from it by what the port walls take or give.
    pub fuel_mg: f32,
    /// Whole pulse for that mass, dead time included. 0: no injection.
    pub inj_ms: f32,
    pub advance_deg: f32,
    pub dwell_ms: f32,
}

pub struct Controller {
    cal: Calibration,
    /// The last answers.
    facts: Facts,
    now: Demand,
    still_ms: u16,
    baro_kpa: f32,
    /// What the manifold's sensor reads above the air pressure's with the engine at rest, kPa.
    map_over_baro: f32,
    /// Firing positions in the order in which they lose their fuel.
    cut_order: [u8; MAX_CYLINDERS],
    /// Manifold pressure by the filling model alone: follows the estimate with the manifold's lag.
    model_kpa: Option<f32>,
    film: Film,
    heat: Option<Heat>,
    /// The speed a while ago; none when the engine was not running.
    past_rpm: Option<f32>,
    battery_v: f32,
    /// One engine cycle, s.
    cycle_s: f32,
}

impl Controller {
    /// `kept`: what `at_shut_off` gave when this engine last stopped, if that was before the power went.
    pub fn new(cal: Calibration, kept: Option<AtShutOff>) -> Result<Self, &'static str> {
        if let Some(p) = cal.problem() { return Err(p); }
        Ok(Controller { cut_order: cut_order(&cal.banks, cal.cylinders), film: Film::new(cal.film), heat: cal.heat.map(|h| Heat::new(h, kept)), battery_v: 0.0, cycle_s: 1.0, cal, facts: Facts::default(), now: Demand::default(), still_ms: 0, baro_kpa: 101.3, map_over_baro: 0.0, model_kpa: None, past_rpm: None })
    }

    fn estimate(&self, rpm: f32, tps_pct: f32) -> f32 { self.cal.map_estimate.at(rpm, tps_pct) * self.baro_kpa / 101.3 }

    /// Manifold pressure to expect from throttle and speed, for judging the sensor. None at rest or without a throttle signal.
    pub fn expected_map(&self, r: &Readings) -> Option<f32> {
        r.tps_pct.filter(|_| r.rpm > 0.0).map(|t| self.estimate(r.rpm, t))
    }

    /// What to keep until the next start. None while the engine turns, or when nothing would use it.
    pub fn at_shut_off(&self) -> Option<AtShutOff> { self.heat.as_ref().and_then(Heat::kept) }

    /// JUDGE: every millisecond.
    pub fn judge(&mut self, r: &Readings) -> Facts {
        self.film.on_tick(r.clt_c, self.facts.state == EngineState::Running);
        let still = r.rpm <= 0.0;
        // a starter that turns the engine empties the manifold long before the speed is known
        self.still_ms = if still && !r.turning { self.still_ms.saturating_add(1) } else { 0 };
        self.follow_baro(r, still);
        let c = &self.cal;
        let turned = self.facts.state != EngineState::Stopped;
        if let Some(h) = &mut self.heat {
            match (turned, r.rpm > 0.0) {
                (true, false) => h.on_stop(r.iat_c, r.clt_c, r.clock_s),
                (false, true) => h.on_start(r.iat_c, r.clt_c, r.clock_s),
                _ => {}
            }
        }
        if still {
            (self.facts, self.model_kpa, self.past_rpm) = (Facts { readings: *r, foot_off: foot_off(r), ..Facts::default() }, None, None);
            return self.facts;
        }
        let state = match self.facts.state {
            EngineState::Running if r.rpm >= c.crank_rpm => EngineState::Running,
            _ if r.rpm >= c.run_rpm => EngineState::Running,
            _ => EngineState::Cranking,
        };
        let running_s = if state == EngineState::Running { self.facts.running_s + 1e-3 } else { 0.0 };

        let past = self.past_rpm.unwrap_or(r.rpm);
        self.past_rpm = (state == EngineState::Running).then_some(past + (r.rpm - past) * 1e-3 / TREND_S);
        let rpm_per_s = (r.rpm - past) / TREND_S;

        let estimate = self.estimate(r.rpm, r.tps_pct.unwrap_or(c.fallback_tps_pct));
        // without a sensor the pressure is where the filling model has got to, on its way to the estimate
        let filling = self.model_kpa.unwrap_or(estimate);
        let map = match c.load { LoadSource::ManifoldPressure => r.map_kpa.unwrap_or(filling), LoadSource::Throttle => filling };
        let map = (map + self.map_ahead(estimate, r, map)).clamp(5.0, map.max(estimate).max(self.baro_kpa));
        let c = &self.cal;
        let flow_g_s = self.facts.air_mg * 1e-3 * c.cylinders as f32 * r.rpm / 120.0;
        if let Some(h) = &mut self.heat {
            h.on_air(flow_g_s * 1e-3);
            h.on_pump(1e-3, h.air_c(r.iat_c), r.clt_c);
        }
        let air_c = self.air_c(r);
        let charge_c = air_c + c.coolant_share.at(flow_g_s) * (r.clt_c - air_c);
        let air_mg = c.ve.at(r.rpm, map) * map * c.displacement_cc / (R_AIR * (charge_c + 273.15)) * 1e3;
        self.facts = Facts { state, readings: *r, rpm_per_s, map_kpa: map, charge_c, air_mg, foot_off: foot_off(r), running_s, burnable_pct: 0.0 };
        self.facts.burnable_pct = self.burnable_pct();
        self.facts
    }

    /// By its sensor, going uphill too, but as the manifold's sensor would read it: what they differ by at rest is an error of one of
    /// them, and torque goes by the manifold's. For lack of a sensor the last stop's reading serves until the next.
    fn follow_baro(&mut self, r: &Readings, still: bool) {
        let filled = r.map_kpa.filter(|p| self.still_ms >= BARO_SETTLE_MS && BARO_KPA.contains(p));
        let sensed = r.baro_kpa.filter(|p| BARO_KPA.contains(p));
        if let (Some(map), Some(baro)) = (filled, sensed) && (map - baro).abs() <= SENSORS_APART_KPA { self.map_over_baro = map - baro; }
        if let Some(p) = sensed.map(|p| p + self.map_over_baro).or(filled) {
            self.baro_kpa += (p - self.baro_kpa) * if still { 1.0 } else { 1e-3 / BARO_S };
        }
    }

    /// What the tables want, given the facts just judged.
    pub fn propose(&mut self) -> Demand {
        let (c, f, r) = (&self.cal, &self.facts, &self.facts.readings);
        if f.state == EngineState::Stopped {
            self.now = Demand::default();
            return self.now;
        }
        let cranking = f.state == EngineState::Cranking;
        let lambda = if cranking { 1.0 } else { c.lambda.at(r.rpm, f.map_kpa) };
        let enrichment = if cranking {
            c.crank.at(r.clt_c)
        } else {
            let left = (1.0 - f.running_s / c.after_start_s).max(0.0);
            c.warm_up.at(r.clt_c) * (1.0 + c.after_start.at(r.clt_c) * left)
        };
        let clearing = cranking && r.tps_pct.is_some_and(|t| t > c.flood_clear_pct);
        let fuel_mg = if clearing { 0.0 } else { f.air_mg / (c.stoich_afr * lambda) * enrichment };

        (self.battery_v, self.cycle_s) = (r.battery_v, 120.0 / r.rpm);
        let pulse = self.pulse(fuel_mg);
        self.now = Demand { lambda, enrichment, fuel_mg: pulse.fuel_mg, inj_ms: pulse.ms, advance_deg: c.advance.at(r.rpm, f.map_kpa),
            dwell_ms: c.dwell_ms.at(r.battery_v) };
        self.now
    }

    /// Torque with this manifold pressure and the table's spark, as a share of the engine's best.
    fn torque_pct(&self, kpa: f32) -> f32 {
        let (ve, rpm) = (&self.cal.ve, self.facts.readings.rpm);
        100.0 * ve.at(rpm, kpa) * kpa / (ve.at(rpm, self.cal.full_kpa) * self.cal.full_kpa)
    }

    /// The least torque whose air burns the fuel coming off the port walls, which cannot be kept out. Of the fuel for a cold
    /// engine only a part burns: the enrichment says how much.
    fn burnable_pct(&self) -> f32 {
        let (c, f) = (&self.cal, &self.facts);
        if f.air_mg <= 0.0 || self.now.enrichment <= 0.0 { return 0.0; }
        let n = c.cylinders as usize;
        let walls_mg = (0..n).map(|i| self.film.from_wall(i, self.cycle_s, self.lead())).sum::<f32>() / n as f32;
        let air_mg = walls_mg / self.now.enrichment * c.stoich_afr * c.richest;
        self.torque_pct(f.map_kpa) * air_mg / f.air_mg
    }

    /// From the end of an injection to the intake valve closing, as a share of the cycle.
    fn lead(&self) -> f32 { (self.inj_end_btdc() - self.cal.ivc_btdc_deg) / 720.0 }

    fn inj_end_btdc(&self) -> f32 { self.cal.inj_end_btdc_deg.at(self.facts.readings.rpm) }

    /// What the engine can do right now, for DECIDE.
    pub fn offer(&self) -> Offer<'_> {
        Offer { spark_btdc: self.now.advance_deg, torque_pct: self.torque_pct(self.facts.map_kpa), late_spark: &self.cal.late_spark, cut_order: &self.cut_order[..self.cal.cylinders as usize] }
    }

    /// Throttle opening, %, that lets in the air for this torque at the present speed.
    pub fn throttle_pct(&self, air_pct: f32) -> f32 {
        if air_pct >= 100.0 { return 100.0; }
        let kpa = solve(|kpa| self.torque_pct(kpa), air_pct, 0.0, self.cal.full_kpa);
        solve(|pct| self.estimate(self.facts.readings.rpm, pct), kpa, 0.0, 100.0)
    }

    /// How much the manifold pressure will have changed by the time the next fuel's air is in the cylinder. Zero in steady
    /// running; only the change comes from the estimate, never its level.
    fn map_ahead(&mut self, estimate: f32, r: &Readings, map: f32) -> f32 {
        let c = &self.cal;
        let drawn_l_s = c.ve.at(r.rpm, map) * c.displacement_cc * 1e-3 * c.cylinders as f32 * r.rpm / 120.0;
        let fill_ms = (c.manifold_l / drawn_l_s.max(1e-3) * 1e3).max(1.0);
        let model = self.model_kpa.unwrap_or(estimate);
        let deg_per_ms = r.rpm * 6e-3;
        let lead_ms = (c.inj_end_btdc_deg.at(r.rpm) - c.ivc_btdc_deg) / deg_per_ms + self.now.inj_ms;
        self.model_kpa = Some(model + (estimate - model) / (1.0 + fill_ms));
        // without a throttle signal there is nothing to look ahead with
        if r.tps_pct.is_none() || self.facts.state != EngineState::Running { return 0.0; }
        (estimate - model) * (1.0 - libm::expf(-lead_ms / fill_ms))
    }

    /// The air on its way in: what the sensor says, less the heat it holds from a stand.
    fn air_c(&self, r: &Readings) -> f32 { self.heat.as_ref().map_or(r.iat_c, |h| h.air_c(r.iat_c)) }

    /// The pulse that gets this much fuel through the injectors as hot as they are.
    fn pulse(&self, fuel_mg: f32) -> Pulse {
        let (i, r) = (&self.cal.injector, &self.facts.readings);
        let flow = self.heat.as_ref().map_or(1.0, |h| h.flow(self.air_c(r), r.clt_c));
        let p = i.pulse(fuel_mg / flow, i.across_bar(self.facts.map_kpa, self.baro_kpa), self.battery_v, self.cycle_s);
        Pulse { fuel_mg: p.fuel_mg * flow, ..p }
    }

    /// The pulse for cylinder `i`: the demand, corrected for the fuel on its port wall.
    fn injection(&self, i: usize) -> Pulse { self.pulse(self.film.compensate(i, self.now.fuel_mg, self.cycle_s, self.lead())) }

    /// Cylinder `i` has been given the injection last planned for it.
    pub fn injected(&mut self, i: usize) {
        let mg = self.injection(i).fuel_mg;
        self.film.injected(i, mg);
        let r = &self.facts.readings;
        if let Some(h) = &mut self.heat { h.on_fuel(mg * 1e-3, h.air_c(r.iat_c), r.clt_c); }
    }

    /// The present demand for the scheduler, for cylinder `i`, with the spark that was decided. Without a usable spark there
    /// is no fuel either: it would leave unburned.
    pub fn plan(&self, i: usize, spark_btdc: f32, fuel: bool, tick_hz: u32) -> Plan {
        if !spark_btdc.is_finite() { return Plan { inj_end_btdc_deg: self.inj_end_btdc(), ..Plan::default() }; }
        let ticks = |ms: f32| (ms * 1e-3 * tick_hz as f32 + 0.5) as u32;
        let d = &self.now;
        let pulse = if fuel && d.fuel_mg > 0.0 { self.injection(i) } else { Pulse::default() };
        Plan { advance_deg: spark_btdc, dwell_ticks: ticks(d.dwell_ms), inj_end_btdc_deg: self.inj_end_btdc(),
            inj_ticks: ticks(pulse.ms), fuel_mg: (pulse.fuel_mg > 0.0).then_some(pulse.fuel_mg) }
    }
}

/// Without a pedal, or a signal from it, there is no foot on it.
fn foot_off(r: &Readings) -> bool { r.pedal_pct.is_none_or(|p| p < FOOT_OFF_PCT) }

#[cfg(test)]
pub(crate) mod tests;
