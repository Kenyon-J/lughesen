//! What passes between the priorities, and the crossings that carry it.
use crate::{cross::{Handover, HandoverReader, HandoverWriter, Newest, NewestReader, NewestWriter, Queue, QueueReader,
    QueueWriter, Words, level::{Angle, Control, Edge}}, log::{GaugesIn, InputsIn, Log, LogOut, TeethIn}, scheduler::{MAX_CYLINDERS, Plan}, status::{Counts, Sync}, turn::Turn};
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

/// What Angle has seen and done.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Position {
    /// Counts Angle's runs, wrapping: a sign of life.
    pub runs: u32,
    /// Counts the injections given to each cylinder, wrapping. A count, so that none is missed or taken twice however
    /// often it is read.
    pub injections: [u8; MAX_CYLINDERS],
    pub sync: Sync,
    pub counts: Counts,
    pub turn: Turn,
}
pub const POSITION_WORDS: usize = 9;

impl Words<POSITION_WORDS> for Position {
    fn to_words(self) -> [u32; POSITION_WORDS] {
        let [a, b, c, d, e, f, g, h] = self.injections;
        let [t0, t1, t2, t3, t4] = self.turn.to_words();
        [self.runs, u32::from_le_bytes([a, b, c, d]), u32::from_le_bytes([e, f, g, h]), self.sync as u32 | (self.counts.sync_losses as u32) << 8 | (self.counts.cam_misplaced as u32) << 24, t0, t1, t2, t3, t4]
    }
    fn from_words([runs, low, high, sync, t0, t1, t2, t3, t4]: [u32; POSITION_WORDS]) -> Self {
        let ([a, b, c, d], [e, f, g, h]) = (low.to_le_bytes(), high.to_le_bytes());
        Position { runs, injections: [a, b, c, d, e, f, g, h], sync: Sync::from_place(sync as u8), counts: Counts { sync_losses: (sync >> 8) as u16, cam_misplaced: (sync >> 24) as u16 },
            turn: Turn::from_words([t0, t1, t2, t3, t4]) }
    }
}

/// What every cylinder is to get. It crosses whole, so no cylinder runs on half of an old plan.
pub type EnginePlan = [Plan; MAX_CYLINDERS];
const PLAN_WORDS: usize = 5;
const ENGINE_WORDS: usize = PLAN_WORDS * MAX_CYLINDERS;

impl Words<PLAN_WORDS> for Plan {
    fn to_words(self) -> [u32; PLAN_WORDS] {
        // no mass to log is not a number
        [self.advance_deg.to_bits(), self.dwell_ticks, self.inj_end_btdc_deg.to_bits(), self.inj_ticks, self.fuel_mg.unwrap_or(f32::NAN).to_bits()]
    }
    fn from_words([advance, dwell_ticks, inj_end, inj_ticks, fuel]: [u32; PLAN_WORDS]) -> Self {
        Plan { advance_deg: f32::from_bits(advance), dwell_ticks, inj_end_btdc_deg: f32::from_bits(inj_end), inj_ticks,
            fuel_mg: Some(f32::from_bits(fuel)).filter(|mg| !mg.is_nan()) }
    }
}

impl Words<ENGINE_WORDS> for EnginePlan {
    fn to_words(self) -> [u32; ENGINE_WORDS] {
        let cylinders = self.map(Plan::to_words);
        core::array::from_fn(|i| cylinders[i / PLAN_WORDS][i % PLAN_WORDS])
    }
    fn from_words(w: [u32; ENGINE_WORDS]) -> Self {
        core::array::from_fn(|c| Plan::from_words(core::array::from_fn(|i| w[c * PLAN_WORDS + i])))
    }
}

/// Room for this many events while Angle is busy.
pub const EVENTS: usize = 32;

pub type EventsIn<'a> = QueueWriter<'a, Event, Edge, Angle, 2, EVENTS>;
pub type EventsOut<'a> = QueueReader<'a, Event, Edge, Angle, 2, EVENTS>;
pub type PositionIn<'a> = NewestWriter<'a, Position, Angle, Control, POSITION_WORDS>;
pub type PositionOut<'a> = NewestReader<'a, Position, Angle, Control, POSITION_WORDS>;
pub type PlanIn<'a> = HandoverWriter<'a, EnginePlan, Control, Angle, ENGINE_WORDS>;
pub type PlanOut<'a> = HandoverReader<'a, EnginePlan, Control, Angle, ENGINE_WORDS>;

/// Every crossing there is, but for the logs. The only memory two priorities share.
pub struct Wires {
    events: Queue<Event, Edge, Angle, 2, EVENTS>,
    position: Newest<Position, Angle, Control, POSITION_WORDS>,
    plan: Handover<EnginePlan, Control, Angle, ENGINE_WORDS>,
}

/// The ends each part holds.
pub struct Ends<'a> {
    pub edge: EventsIn<'a>,
    pub angle: (EventsOut<'a>, PositionIn<'a>, PlanOut<'a>, TeethIn<'a>),
    pub control: (PositionOut<'a>, PlanIn<'a>, (GaugesIn<'a>, InputsIn<'a>)),
    pub service: LogOut<'a>,
}

impl Default for Wires {
    fn default() -> Self {
        Wires { events: Queue::new(), position: Newest::new(Position::default()), plan: Handover::new(EnginePlan::default()) }
    }
}

impl Wires {
    pub fn split<'a>(&'a mut self, log: &'a mut Log) -> Ends<'a> {
        let log = log.split();
        let ((edge, events), (position_in, position), (plan, plan_out)) = (self.events.split(), self.position.split(), self.plan.split());
        Ends { edge, angle: (events, position_in, plan_out, log.angle), control: (position, plan, log.control), service: log.service }
    }
}

#[cfg(test)]
mod tests;
