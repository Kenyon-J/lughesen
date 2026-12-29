//! Angle priority: teeth become a position, the position and Control's plan become the next edges.
use crate::{decoder::{self, Decoder, DecoderConfig}, scheduler::{Cylinder, Plan, Scheduler, SchedulerConfig},
    wires::{Event, EventsOut, PlanOut, Position, PositionIn}};
use lughesen_hal::{OutputScheduler, Slot, Telemetry, Timebase};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlannerConfig {
    pub decoder: DecoderConfig,
    pub scheduler: SchedulerConfig,
    pub cylinder: Cylinder,
}

pub struct Planner<'a> {
    cfg: PlannerConfig,
    events: EventsOut<'a>,
    position: PositionIn<'a>,
    plan: PlanOut<'a>,
    decoder: Decoder,
    scheduler: Scheduler,
    /// Lost events already dealt with.
    lost: u32,
    runs: u32,
}

impl<'a> Planner<'a> {
    /// None for a wheel or a schedule that cannot be.
    pub fn new(cfg: PlannerConfig, (events, position, plan): (EventsOut<'a>, PositionIn<'a>, PlanOut<'a>)) -> Option<Self> {
        let (decoder, scheduler) = Self::fresh(&cfg)?;
        Some(Planner { cfg, events, position, plan, decoder, scheduler, lost: 0, runs: 0 })
    }

    fn fresh(cfg: &PlannerConfig) -> Option<(Decoder, Scheduler)> {
        Some((Decoder::new(cfg.decoder).ok()?, Scheduler::new(cfg.scheduler, &[cfg.cylinder])?))
    }

    /// Woken by every edge, and by Control every millisecond: a stopped engine sends no teeth to say so.
    pub fn run<H: Timebase + OutputScheduler + Telemetry>(&mut self, hal: &mut H) {
        let plan = self.plan.read();
        self.scheduler.set_plan(0, Plan { advance_deg: plan.btdc, dwell_ticks: plan.dwell_ticks, ..Plan::default() });

        if self.events.lost() != self.lost { self.start_again(hal); }
        while let Some(e) = self.events.pop() {
            match e {
                Event::Crank(at) => {
                    let found = self.decoder.on_crank_edge(at);
                    self.follow(hal, found);
                    self.scheduler.on_tooth(hal, &self.decoder);
                }
                Event::Cam(at) => self.decoder.on_cam_edge(at),
                Event::Fired(slot) => { self.scheduler.on_compare(hal, slot); }
            }
        }
        let found = self.decoder.on_tick(hal.now());
        self.follow(hal, found);

        self.runs = self.runs.wrapping_add(1);
        self.position.write(Position { rpm: self.decoder.rpm(hal.tick_hz()), phased: self.decoder.phased(), runs: self.runs });
    }

    fn follow<H: Timebase + OutputScheduler>(&mut self, hal: &mut H, found: decoder::Event) {
        if let decoder::Event::Lost(_) = found { self.scheduler.on_position_lost(hal); }
    }

    /// Edges were lost, so neither the position nor the state of the coil can be trusted. Coil off, and begin anew.
    fn start_again<H: Timebase + OutputScheduler>(&mut self, hal: &mut H) {
        self.lost = self.events.lost();
        // in this order: once nothing more can fire, what has fired is in the queue
        for i in 0..self.cfg.scheduler.slots { let _ = hal.cancel(Slot(i)); }
        while self.events.pop().is_some() {}
        let coil = self.cfg.cylinder.ign;
        hal.set_now(coil, coil.output().idle);
        if let Some((decoder, scheduler)) = Self::fresh(&self.cfg) { (self.decoder, self.scheduler) = (decoder, scheduler); }
    }
}
