//! What passes between the priorities, and the crossings that carry it.
use crate::cross::{Handover, HandoverReader, HandoverWriter, Newest, NewestReader, NewestWriter, Queue, QueueReader,
    QueueWriter, Words, level::{Angle, Control, Edge}};
use lughesen_hal::{Slot, Ticks};

/// Something Edge saw happen.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    Crank(Ticks),
    Cam(Ticks),
    /// The pin edge held in this compare slot has been written.
    Fired(Slot),
}

impl Words<2> for Event {
    fn to_words(self) -> [u32; 2] {
        match self {
            Event::Crank(t) => [0, t.0],
            Event::Cam(t) => [1, t.0],
            Event::Fired(s) => [2, s.0 as u32],
        }
    }
    fn from_words([kind, v]: [u32; 2]) -> Self {
        match kind {
            0 => Event::Crank(Ticks(v)),
            1 => Event::Cam(Ticks(v)),
            _ => Event::Fired(Slot(v as u8)),
        }
    }
}

/// What Angle knows of the crank.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Position {
    pub rpm: f32,
    /// The place in the engine cycle is known.
    pub phased: bool,
    /// Counts Angle's runs, wrapping: a sign of life.
    pub runs: u32,
}

impl Words<3> for Position {
    fn to_words(self) -> [u32; 3] { [self.rpm.to_bits(), self.phased as u32, self.runs] }
    fn from_words([rpm, phased, runs]: [u32; 3]) -> Self { Position { rpm: f32::from_bits(rpm), phased: phased != 0, runs } }
}

/// What Control wants of each spark.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SparkPlan {
    pub btdc: f32,
    /// 0: no spark.
    pub dwell_ticks: u32,
}

impl Words<2> for SparkPlan {
    fn to_words(self) -> [u32; 2] { [self.btdc.to_bits(), self.dwell_ticks] }
    fn from_words([btdc, dwell_ticks]: [u32; 2]) -> Self { SparkPlan { btdc: f32::from_bits(btdc), dwell_ticks } }
}

/// Room for this many events while Angle is busy.
pub const EVENTS: usize = 32;

pub type EventsIn<'a> = QueueWriter<'a, Event, Edge, Angle, 2, EVENTS>;
pub type EventsOut<'a> = QueueReader<'a, Event, Edge, Angle, 2, EVENTS>;
pub type PositionIn<'a> = NewestWriter<'a, Position, Angle, Control, 3>;
pub type PositionOut<'a> = NewestReader<'a, Position, Angle, Control, 3>;
pub type PlanIn<'a> = HandoverWriter<'a, SparkPlan, Control, Angle, 2>;
pub type PlanOut<'a> = HandoverReader<'a, SparkPlan, Control, Angle, 2>;

/// Every crossing there is. The only memory two priorities share.
pub struct Wires {
    events: Queue<Event, Edge, Angle, 2, EVENTS>,
    position: Newest<Position, Angle, Control, 3>,
    plan: Handover<SparkPlan, Control, Angle, 2>,
}

/// The ends each part holds.
pub struct Ends<'a> {
    pub edge: EventsIn<'a>,
    pub angle: (EventsOut<'a>, PositionIn<'a>, PlanOut<'a>),
    pub control: (PositionOut<'a>, PlanIn<'a>),
}

impl Default for Wires {
    fn default() -> Self {
        Wires { events: Queue::new(), position: Newest::new(Position::default()), plan: Handover::new(SparkPlan::default()) }
    }
}

impl Wires {
    pub fn split(&mut self) -> Ends<'_> {
        let ((edge, events), (position_in, position), (plan, plan_out)) = (self.events.split(), self.position.split(), self.plan.split());
        Ends { edge, angle: (events, position_in, plan_out), control: (position, plan) }
    }
}

#[cfg(test)]
mod tests;
