//! Angle priority: teeth become a position, the position and Control's plan become the next edges.
use crate::{decoder::{self, Decoder, DecoderConfig}, scheduler::{Cylinder, MAX_CYLINDERS, Scheduler, SchedulerConfig}, turn::{Averager, TurnConfig},
    wires::{Event, EventsOut, PlanOut, Position, PositionIn}};
use lughesen_hal::{Adc, OutputScheduler, Telemetry, Timebase};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlannerConfig {
    pub decoder: DecoderConfig,
    pub scheduler: SchedulerConfig,
    pub turn: TurnConfig,
}

pub struct Planner<'a> {
    cfg: PlannerConfig,
    events: EventsOut<'a>,
    position: PositionIn<'a>,
    plan: PlanOut<'a>,
    decoder: Decoder,
    scheduler: Scheduler,
    averager: Averager,
    /// Lost events already dealt with.
    lost: u32,
    runs: u32,
    injections: [u8; MAX_CYLINDERS],
}

impl<'a> Planner<'a> {
    /// None for a wheel or a schedule that cannot be.
    pub fn new(cfg: PlannerConfig, cylinders: &[Cylinder], (events, position, plan): (EventsOut<'a>, PositionIn<'a>, PlanOut<'a>)) -> Option<Self> {
        Some(Planner { events, position, plan, decoder: Decoder::new(cfg.decoder).ok()?, scheduler: Scheduler::new(cfg.scheduler, cylinders)?,
            averager: Averager::new(cfg.turn), cfg, lost: 0, runs: 0, injections: [0; MAX_CYLINDERS] })
    }

    pub fn decoder(&self) -> &Decoder { &self.decoder }
    pub fn scheduler(&self) -> &Scheduler { &self.scheduler }

    /// Woken by every edge, and by Control every millisecond: a stopped engine sends no teeth to say so.
    pub fn run<H: Timebase + OutputScheduler + Telemetry + Adc>(&mut self, hal: &mut H) {
        let plan = self.plan.read();
        for (i, p) in plan.into_iter().enumerate() { self.scheduler.set_plan(i, p); }

        if self.events.lost() != self.lost { self.start_again(hal); }
        while let Some(e) = self.events.pop() {
            match e {
                Event::Crank(at) => {
                    let found = self.decoder.on_crank_edge(at);
                    self.follow(hal, found);
                    self.averager.on_tooth(hal, &self.decoder);
                    self.scheduler.on_tooth(hal, &self.decoder);
                }
                Event::Cam(at) => self.decoder.on_cam_edge(at),
                Event::Fired(slot) => { self.scheduler.on_compare(hal, slot); }
            }
        }
        let found = self.decoder.on_tick(hal.now());
        self.follow(hal, found);

        let given = self.scheduler.take_injected();
        for (i, n) in self.injections.iter_mut().enumerate() { *n = n.wrapping_add(given >> i & 1); }
        self.runs = self.runs.wrapping_add(1);
        self.position.write(Position { rpm: self.decoder.rpm(hal.tick_hz()), phased: self.decoder.phased(), runs: self.runs, injections: self.injections, turn: self.averager.turn() });
    }

    fn follow<H: Timebase + OutputScheduler>(&mut self, hal: &mut H, found: decoder::Event) {
        if let decoder::Event::Lost(_) = found {
            self.scheduler.on_position_lost(hal);
            self.averager.on_position_lost();
        }
    }

    /// Edges were lost, so neither the position nor the state of an output can be trusted. All off, and begin anew.
    fn start_again<H: Timebase + OutputScheduler>(&mut self, hal: &mut H) {
        self.lost = self.events.lost();
        // in this order: once nothing more can fire, what has fired is in the queue
        self.scheduler.start_again(hal);
        self.averager.on_position_lost();
        while self.events.pop().is_some() {}
        if let Ok(decoder) = Decoder::new(self.cfg.decoder) { self.decoder = decoder; }
    }
}

#[cfg(test)]
mod tests;
