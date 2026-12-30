//! Control priority: sense, judge, ask, decide, limit, act; then earn the watchdog. Design section 5.
use crate::{control::Controller, facts::{EngineState, Facts}, heat::AtShutOff, features::Features, request::{Decision, decide},
    scheduler::MAX_CYLINDERS, sensors::{Readings, SensorInputs, Sensors}, throttle::{Bridge, Throttle}, tune::Tune, wires::{PlanIn, PositionOut}};
use crate::{log::{Channel, GAUGES, Gauges, GaugesIn, Inputs, InputsIn, PULSE, STATE, SYNC, YES_NO, some, sync, why}, request::Id, status::{Attempt, Evidence, Starts, Status, Sync, Why}, wires::{EnginePlan, Position}};
use lughesen_cal::{Group, Problem};
use lughesen_hal::{Adc, Barometer, Note, OutputScheduler, Pwm, Telemetry, Timebase, WallClock, Watchdog};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipelineConfig {
    pub inputs: SensorInputs,
    pub tune: Tune,
    /// What `Pipeline::at_shut_off` gave when the engine last stopped, if the power has gone since.
    pub kept: Option<AtShutOff>,
    /// Good milliseconds in a row that earn one kick.
    pub kick_every: u8,
}

/// No table, feature or fault can move the spark outside this.
const SPARK_BTDC: core::ops::RangeInclusive<f32> = -10.0..=45.0;
/// How fast the spark may advance, degrees per ms: one moved past the crank in a single step would be lost.
const ADVANCE_PER_MS: f32 = 0.5;

const NO_MOTOR: Problem = Problem { setting: "throttle.on", why: "needs a board with a throttle motor" };

pub struct Pipeline<'a> {
    position: PositionOut<'a>,
    plan_in: PlanIn<'a>,
    gauges_in: GaugesIn<'a>,
    inputs_in: InputsIn<'a>,
    sensors: Sensors,
    engine: Controller,
    features: Features,
    throttle: Option<(Throttle, Bridge)>,
    facts: Facts,
    decision: Decision,
    /// The spark after its limits.
    spark_btdc: f32,
    /// What Angle had done by the last step.
    injections: [u8; MAX_CYLINDERS],
    angle_runs: u32,
    kick_every: u8,
    good_ms: u8,
    /// As it was last sent.
    plan: EnginePlan,
    steps: u32,
    cam_fitted: bool,
    status: Status,
    starts: Starts,
}

impl<'a> Pipeline<'a> {
    /// An error names the setting that is wrong.
    pub fn new(cfg: PipelineConfig, (position, plan_in, (gauges_in, inputs_in)): (PositionOut<'a>, PlanIn<'a>, (GaugesIn<'a>, InputsIn<'a>))) -> Result<Self, Problem> {
        cfg.tune.check()?;
        let Tune { trigger, sensors, engine, features, throttle } = &cfg.tune;
        let throttle = throttle.get().map(|cal| Ok((Throttle::new(*cal), Bridge::find().ok_or(NO_MOTOR)?))).transpose()?;
        Ok(Pipeline { position, plan_in, gauges_in, inputs_in, sensors: Sensors::new(cfg.inputs, *sensors)?, engine: Controller::new(*engine, cfg.kept), features: Features::new(features),
            throttle, facts: Facts::default(), decision: Decision::default(), spark_btdc: 0.0, injections: [0; MAX_CYLINDERS], angle_runs: 0,
            kick_every: cfg.kick_every, good_ms: 0, plan: EnginePlan::default(), steps: 0, cam_fitted: trigger.cam.on, status: Status::default(), starts: Starts::default() })
    }

    pub fn facts(&self) -> &Facts { &self.facts }
    pub fn decision(&self) -> Decision { self.decision }
    /// To be stored before the power goes, for the next start. None while the engine turns.
    pub fn at_shut_off(&self) -> Option<AtShutOff> { self.engine.at_shut_off() }

    /// One millisecond. Whoever calls this then wakes Angle.
    pub fn step<H: Adc + Barometer + WallClock + Outputs>(&mut self, hal: &mut H) {
        self.steps = self.steps.wrapping_add(1);
        let inputs = Inputs::read(hal, self.sensors.inputs(), self.position.read(), self.steps);
        self.inputs_in.push(inputs);
        self.run(&inputs, hal);
    }

    /// The step itself, on inputs taken just now or long ago. It asks nothing else of the outside, which is what lets a logged
    /// drive be run again.
    pub fn run<H: Outputs>(&mut self, inputs: &Inputs, hal: &mut H) {
        let mut flow = Flow::default();
        let position = &inputs.position;
        let injections = self.account_for(position.injections);
        let expected_map = self.engine.expected_map(&self.sensors.readings());
        self.sensors.on_tick(&inputs.raw, hal, &position.turn, expected_map);
        flow.pass(Stage::Sense);
        self.facts = self.engine.judge(&Readings { clock_s: inputs.clock_s, baro_kpa: inputs.baro_kpa, turning: position.sync > Sync::Still, ..self.believed() });
        flow.pass(Stage::Judge);
        let requests = self.features.ask(&self.facts, &self.decision);
        flow.pass(Stage::Ask);
        self.engine.propose();
        let was_cut = self.decision.cut;
        self.decision = decide(&self.engine.offer(), requests);
        if self.decision.cut != was_cut { hal.note(Note::FuelOff { cylinders: self.decision.cut }); }
        flow.pass(Stage::Decide);
        self.spark_btdc = limit(&self.decision, &self.facts, self.spark_btdc);
        flow.pass(Stage::Limit);
        self.plan = core::array::from_fn(|i| self.engine.plan(i, self.spark_btdc, self.decision.cut >> i & 1 == 0, hal.tick_hz()));
        self.plan_in.write(self.plan);
        self.move_throttle(hal);
        flow.pass(Stage::Act);

        let angle_ran = position.runs != self.angle_runs;
        self.angle_runs = position.runs;
        self.serve_watchdog(hal, flow.complete() && angle_ran);
        self.take_stock(position, injections);
        self.gauges_in.write(self.gauges());
    }

    /// Why there is no spark or no fuel, if so.
    fn take_stock(&mut self, position: &Position, injections: u16) {
        let d = self.engine.demand();
        self.status = Status::of(&Evidence { sync: position.sync, cam_fitted: self.cam_fitted, cam_misplaced: self.starts.cam_misplaced(position.counts), rpm: self.facts.readings.rpm,
            spark_btdc: self.spark_btdc, clearing: d.clearing, cut: self.decision.cut, fuel_mg: d.fuel_mg, cylinders: self.engine.cylinders(), plan: &self.plan });
        self.starts.on_tick(&self.status, &self.facts, position.counts, injections);
    }

    pub fn status(&self) -> Status { self.status }
    /// The last start that failed since key-on.
    pub fn failed_start(&self) -> Option<Attempt> { self.starts.failed() }
    pub fn plan(&self) -> &EnginePlan { &self.plan }

    pub fn gauges(&self) -> Gauges {
        let mut all = [f32::NAN; GAUGES];
        let mut next = all.iter_mut();
        let mut put = |v: f32| if let Some(g) = next.next() { *g = v; };
        self.own_gauges().into_iter().for_each(&mut put);
        self.features.show(&mut put);
        all
    }

    /// Injections given since the last step, and how many. They were made to the last plan, so this comes before the next one.
    fn account_for(&mut self, given: [u8; MAX_CYLINDERS]) -> u16 {
        let new = given.iter().zip(self.injections).map(|(now, before)| now.wrapping_sub(before) as u16).sum();
        for (i, _) in given.iter().zip(self.injections).enumerate().filter(|(_, (now, before))| *now != before) { self.engine.injected(i); }
        self.injections = given;
        new
    }

    /// The readings, and what is known without them: a throttle whose position is lost has been let go, and its springs take it
    /// to a known place. The fuel can then be ready for the air that is coming.
    fn believed(&self) -> Readings {
        let r = self.sensors.readings();
        Readings { tps_pct: r.tps_pct.or(self.throttle.as_ref().map(|(t, _)| t.limp_pct())), ..r }
    }

    fn move_throttle<H: OutputScheduler + Pwm + Telemetry>(&mut self, hal: &mut H) {
        let Some((throttle, bridge)) = &mut self.throttle else { return };
        let target = throttle.deg(self.engine.throttle_pct(self.decision.air_pct));
        let volts = throttle.on_tick(target, &self.sensors.readings());
        if volts.is_some() && !throttle.seeking() { hal.note(Note::ThrottleTarget { deg: target }); }
        bridge.drive(hal, volts, self.facts.readings.battery_v);
    }

    /// One bad millisecond and the count starts again; enough of them and the watchdog turns the outputs off.
    fn serve_watchdog(&mut self, hal: &mut impl Watchdog, good: bool) {
        self.good_ms = if good { self.good_ms + 1 } else { 0 };
        if self.good_ms >= self.kick_every {
            self.good_ms = 0;
            hal.kick();
        }
    }
}

/// All that a step does to the outside.
pub trait Outputs: OutputScheduler + Pwm + Telemetry + Timebase + Watchdog {}
impl<T: OutputScheduler + Pwm + Telemetry + Timebase + Watchdog> Outputs for T {}

/// The gauges that every engine has: one line each.
macro_rules! gauges {
    ($p:ident: $(#[doc = $help:literal] $name:literal, $unit:literal $(, $words:expr)? => $value:expr),* $(,)?) => {
        pub const CHANNELS: &[Channel] = &[$(Channel { name: $name, unit: $unit, help: $help, words: gauges!(@words $($words)?) }),*];
        pub const OWN_GAUGES: usize = CHANNELS.len();
        impl Pipeline<'_> {
            fn own_gauges(&self) -> [f32; OWN_GAUGES] { let $p = self; [$($value),*] }
        }
    };
    (@words $words:expr) => { $words };
    (@words) => { &[] };
}

fn by(id: Option<Id>) -> f32 { some(id.map(|i| i.0 as f32)) }
fn yes(is: bool) -> f32 { is as u8 as f32 }

gauges! { p:
    /// Engine speed
    "rpm", "rpm" => p.facts.readings.rpm,
    /// What the engine is doing
    "state", "", STATE => p.facts.state as u8 as f32,
    /// How much is known of where the crank is
    "sync", "", SYNC => sync(p.status.sync),
    /// Why there is no spark. Empty when there is
    "no_spark", "", Why::WORDS => why(p.status.no_spark),
    /// Why no cylinder has fuel. Empty when any has
    "no_fuel", "", Why::WORDS => why(p.status.no_fuel),
    /// Since the engine last started
    "running_s", "s" => p.facts.running_s,
    /// Manifold pressure by its sensor
    "map_kpa", "kPa" => some(p.facts.readings.map_kpa),
    /// Manifold pressure that the fuel is made for
    "map_used_kpa", "kPa" => p.facts.map_kpa,
    /// Air pressure
    "baro_kpa", "kPa" => p.engine.baro_kpa(),
    /// Throttle position by its sensor
    "tps_pct", "%" => some(p.facts.readings.tps_pct),
    /// Accelerator pedal
    "pedal_pct", "%" => some(p.facts.readings.pedal_pct),
    /// Coolant temperature
    "clt_c", "°C" => p.facts.readings.clt_c,
    /// Intake air temperature by its sensor
    "iat_c", "°C" => p.facts.readings.iat_c,
    /// Temperature of the air in the cylinders
    "charge_c", "°C" => p.facts.charge_c,
    /// Battery voltage
    "battery_v", "V" => p.facts.readings.battery_v,
    /// Air that one cylinder draws
    "air_mg", "mg" => p.facts.air_mg,
    /// Mixture aimed for, before enrichment
    "lambda_target", "λ" => p.engine.demand().lambda,
    /// Fuel for a cold or just started engine
    "enrichment", "x" => p.engine.demand().enrichment,
    /// Fuel wanted in one cylinder
    "fuel_mg", "mg" => p.engine.demand().fuel_mg,
    /// Pulse for that fuel, before what the port walls take or give
    "pulse_ms", "ms" => p.engine.demand().inj_ms,
    /// Whether that pulse is as long as was asked for
    "pulse_held", "", PULSE => p.engine.demand().held as u8 as f32,
    /// Some cylinder's fuel is set by how much its port wall may have dried, not by how much is expected
    "walls_in_doubt", "", YES_NO => yes(p.engine.walls_in_doubt()),
    /// Spark by the table
    "spark_table_btdc", "° BTDC" => p.engine.demand().advance_deg,
    /// Spark as decided, after all limits
    "spark_btdc", "° BTDC" => p.spark_btdc,
    /// Whether an outer limit holds the spark
    "spark_held", "", YES_NO => yes(p.facts.state != EngineState::Stopped && p.spark_btdc != p.decision.spark_btdc),
    /// Coil charging time
    "coil_ms", "ms" => p.engine.demand().dwell_ms,
    /// Torque decided on, as a share of the engine's best
    "torque_pct", "%" => p.decision.torque_pct,
    /// Torque that the throttle lets in air for
    "air_pct", "%" => p.decision.air_pct,
    /// Cylinders without fuel by request, as a sum of 1, 2, 4 ... in firing order
    "cut", "" => p.decision.cut as f32,
    /// Which feature set the torque
    "torque_by", "", Features::NAMES => by(p.decision.torque_by),
    /// Which feature set the air
    "air_by", "", Features::NAMES => by(p.decision.air_by),
    /// Which feature set the spark. Empty when the table or the torque did
    "spark_by", "", Features::NAMES => by(p.decision.spark_by),
    /// Which feature cut the fuel
    "cut_by", "", Features::NAMES => by(p.decision.cut_by),
    /// Last failed start: how much was known of where the crank is, at best
    "failed.sync", "", SYNC => some(p.starts.failed().map(|a| sync(a.closest.sync))),
    /// Last failed start: why there was no spark, at best
    "failed.no_spark", "", Why::WORDS => why(p.starts.failed().and_then(|a| a.closest.no_spark)),
    /// Last failed start: why there was no fuel, at best
    "failed.no_fuel", "", Why::WORDS => why(p.starts.failed().and_then(|a| a.closest.no_fuel)),
    /// Last failed start: highest speed. 0 when the crank angle was never known
    "failed.most_rpm", "rpm" => some(p.starts.failed().map(|a| a.most_rpm)),
    /// Last failed start: lowest battery voltage
    "failed.least_battery_v", "V" => some(p.starts.failed().map(|a| a.least_battery_v)),
    /// Last failed start: how often the crank's position was lost
    "failed.sync_losses", "" => some(p.starts.failed().map(|a| a.sync_losses as f32)),
    /// Last failed start: injections given
    "failed.injections", "" => some(p.starts.failed().map(|a| a.injections as f32)),
    /// Last failed start: whether the engine fired up and died
    "failed.ran", "", YES_NO => some(p.starts.failed().map(|a| yes(a.ran))),
}

/// LIMIT: the spark that was decided, or later. `was_btdc`: the last one.
fn limit(d: &Decision, facts: &Facts, was_btdc: f32) -> f32 {
    let spark = d.spark_btdc.clamp(*SPARK_BTDC.start(), *SPARK_BTDC.end());
    match facts.state {
        EngineState::Stopped => 0.0,
        EngineState::Cranking => spark,
        // not `f32::min`, which would hide a spark that is not a number
        EngineState::Running if spark > was_btdc + ADVANCE_PER_MS => was_btdc + ADVANCE_PER_MS,
        EngineState::Running => spark,
    }
}

/// Proof that every stage ran, once and in order.
#[derive(Default)]
struct Flow { passed: u8, broken: bool }

#[derive(Clone, Copy)]
enum Stage { Sense, Judge, Ask, Decide, Limit, Act }

impl Flow {
    fn pass(&mut self, s: Stage) {
        self.broken |= s as u8 != self.passed;
        self.passed += 1;
    }
    fn complete(&self) -> bool { !self.broken && self.passed == Stage::Act as u8 + 1 }
}

#[cfg(test)]
mod tests;
