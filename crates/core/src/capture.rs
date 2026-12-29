//! Edge priority: note what happened and when, nothing more. Whoever calls this then wakes Angle.
use crate::wires::{Event, EventsIn};
use lughesen_hal::{Slot, Ticks};

pub struct Capture<'a> { events: EventsIn<'a> }

impl<'a> Capture<'a> {
    pub fn new(events: EventsIn<'a>) -> Self { Capture { events } }
    pub fn crank(&mut self, at: Ticks) { self.events.push(Event::Crank(at)); }
    pub fn cam(&mut self, at: Ticks) { self.events.push(Event::Cam(at)); }
    /// The edge in `slot` is due and its pin has been written.
    pub fn fired(&mut self, slot: Slot) { self.events.push(Event::Fired(slot)); }
}
