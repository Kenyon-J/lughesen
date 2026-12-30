//! Control priority: sense, judge, ask, decide, limit, act; then earn the watchdog. Design section 5.
use crate::{control::{Calibration, Controller}, facts::{EngineState, Facts}, heat::AtShutOff, features::{self, Features}, request::{Decision, decide},
    scheduler::MAX_CYLINDERS, sensors::{Readings, Sensors, SensorsConfig}, throttle::{Bridge, Throttle, ThrottleCal}, wires::{PlanIn, PositionOut}};
use lughesen_hal::{Adc, Barometer, Note, OutputScheduler, Pwm, Telemetry, Timebase, WallClock, Watchdog};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipelineConfig {
    pub sensors: SensorsConfig,
    pub calibration: Calibration,
    pub features: features::Settings,
    /// None: a throttle on a cable, which the firmware only watches.
    pub throttle: Option<ThrottleCal>,
    /// What `Pipeline::at_shut_off` gave when the engine last stopped, if the power has gone since.
    pub kept: Option<AtShutOff>,
    /// Good milliseconds in a row that earn one kick.
    pub kick_every: u8,
}

/// No table, feature or fault can move the spark outside this.
const SPARK_BTDC: core::ops::RangeInclusive<f32> = -10.0..=45.0;
/// How fast the spark may advance, degrees per ms: one moved past the crank in a single step would be lost.
const ADVANCE_PER_MS: f32 = 0.5;

pub struct Pipeline<'a> {
    position: PositionOut<'a>,
    plan: PlanIn<'a>,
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
}

impl<'a> Pipeline<'a> {
    /// An error names what is wrong with the calibration.
    pub fn new(cfg: PipelineConfig, (position, plan): (PositionOut<'a>, PlanIn<'a>)) -> Result<Self, &'static str> {
        // a throttle on a cable has no pedal sensor, so the foot would always seem to be off
        if cfg.throttle.is_none() && cfg.features.overrun.is_some() { return Err("overrun fuel cut without a pedal"); }
        let throttle = cfg.throttle.map(|cal| Ok::<_, &'static str>((Throttle::new(cal)?, Bridge::find().ok_or("a board without a throttle motor")?))).transpose()?;
        Ok(Pipeline { position, plan, sensors: Sensors::new(cfg.sensors), engine: Controller::new(cfg.calibration, cfg.kept)?, features: Features::new(&cfg.features)?,
            throttle, facts: Facts::default(), decision: Decision::default(), spark_btdc: 0.0, injections: [0; MAX_CYLINDERS], angle_runs: 0,
            kick_every: cfg.kick_every, good_ms: 0 })
    }

    pub fn facts(&self) -> &Facts { &self.facts }
    pub fn decision(&self) -> Decision { self.decision }
    /// To be stored before the power goes, for the next start. None while the engine turns.
    pub fn at_shut_off(&self) -> Option<AtShutOff> { self.engine.at_shut_off() }

    /// One millisecond. Whoever calls this then wakes Angle.
    pub fn step<H: Adc + Barometer + OutputScheduler + Pwm + Telemetry + Timebase + WallClock + Watchdog>(&mut self, hal: &mut H) {
        let mut flow = Flow::default();

        let position = self.position.read();
        self.account_for(position.injections);
        let expected_map = self.engine.expected_map(&self.sensors.readings());
        self.sensors.on_tick(hal, &position.turn, expected_map);
        flow.pass(Stage::Sense);
        self.facts = self.engine.judge(&Readings { clock_s: hal.clock_s(), baro_kpa: hal.baro_kpa(), turning: position.turning, ..self.believed() });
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
        self.plan.write(core::array::from_fn(|i| self.engine.plan(i, self.spark_btdc, self.decision.cut >> i & 1 == 0, hal.tick_hz())));
        self.move_throttle(hal);
        flow.pass(Stage::Act);

        let angle_ran = position.runs != self.angle_runs;
        self.angle_runs = position.runs;
        self.serve_watchdog(hal, flow.complete() && angle_ran);
    }

    /// Injections given since the last step. They were made to the last plan, so this comes before the next one.
    fn account_for(&mut self, given: [u8; MAX_CYLINDERS]) {
        for (i, _) in given.iter().zip(self.injections).enumerate().filter(|(_, (now, before))| *now != before) { self.engine.injected(i); }
        self.injections = given;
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
