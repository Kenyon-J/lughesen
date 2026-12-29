//! Control priority: sense, judge, ask, decide, limit, act; then earn the watchdog. Design section 5.
use crate::{features::Features, request::{Decision, decide}, scheduler::{MAX_CYLINDERS, Plan},
    wires::{PlanIn, Position, PositionOut}};
use lughesen_hal::Watchdog;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineState {
    /// Not turning, or its position is not known.
    Stopped,
    Cranking,
    Running,
}

/// What is believed true, this millisecond.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Facts {
    pub state: EngineState,
    pub rpm: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipelineConfig {
    /// Stands in for the spark table.
    pub table_btdc: f32,
    pub dwell_ticks: u32,
    /// Good milliseconds in a row that earn one kick.
    pub kick_every: u8,
}

/// Faster than any starter.
const RUNNING_RPM: f32 = 500.0;
/// Slower than any idle.
const CRANKING_RPM: f32 = 300.0;
/// No table, feature or fault can move the spark outside this.
const SPARK_BTDC: core::ops::RangeInclusive<f32> = -10.0..=45.0;

pub struct Pipeline<'a> {
    cfg: PipelineConfig,
    position: PositionOut<'a>,
    plan: PlanIn<'a>,
    features: Features,
    facts: Facts,
    decision: Decision,
    angle_runs: u32,
    good_ms: u8,
}

impl<'a> Pipeline<'a> {
    pub fn new(cfg: PipelineConfig, (position, plan): (PositionOut<'a>, PlanIn<'a>)) -> Self {
        Pipeline { cfg, position, plan, features: Features::default(), facts: Facts { state: EngineState::Stopped, rpm: 0.0 },
            decision: decide(cfg.table_btdc, []), angle_runs: 0, good_ms: 0 }
    }

    pub fn facts(&self) -> Facts { self.facts }
    pub fn decision(&self) -> Decision { self.decision }

    /// One millisecond. Whoever calls this then wakes Angle.
    pub fn step(&mut self, hal: &mut impl Watchdog) {
        let mut flow = Flow::default();

        let position = self.position.read();
        flow.pass(Stage::Sense);
        self.facts = judge(self.facts.state, position);
        flow.pass(Stage::Judge);
        let requests = self.features.ask(&self.facts, &self.decision);
        flow.pass(Stage::Ask);
        self.decision = decide(self.cfg.table_btdc, requests);
        flow.pass(Stage::Decide);
        let plan = limit(self.decision, &self.facts, self.cfg.dwell_ticks);
        flow.pass(Stage::Limit);
        self.plan.write([plan; MAX_CYLINDERS]);
        flow.pass(Stage::Act);

        let angle_ran = position.runs != self.angle_runs;
        self.angle_runs = position.runs;
        self.serve_watchdog(hal, flow.complete() && angle_ran);
    }

    /// One bad millisecond and the count starts again; enough of them and the watchdog turns the outputs off.
    fn serve_watchdog(&mut self, hal: &mut impl Watchdog, good: bool) {
        self.good_ms = if good { self.good_ms + 1 } else { 0 };
        if self.good_ms >= self.cfg.kick_every {
            self.good_ms = 0;
            hal.kick();
        }
    }
}

/// JUDGE: what the snapshot means, given what the engine was doing.
fn judge(was: EngineState, p: Position) -> Facts {
    let state = match was {
        _ if !p.phased => EngineState::Stopped,
        EngineState::Running if p.rpm >= CRANKING_RPM => EngineState::Running,
        _ if p.rpm >= RUNNING_RPM => EngineState::Running,
        _ => EngineState::Cranking,
    };
    Facts { state, rpm: p.rpm }
}

/// LIMIT: the same decision or less.
fn limit(d: Decision, facts: &Facts, dwell_ticks: u32) -> Plan {
    let allowed = facts.state != EngineState::Stopped && !d.spark_btdc.is_nan();
    Plan {
        advance_deg: d.spark_btdc.clamp(*SPARK_BTDC.start(), *SPARK_BTDC.end()),
        dwell_ticks: if allowed { dwell_ticks } else { 0 },
        ..Plan::default()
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
