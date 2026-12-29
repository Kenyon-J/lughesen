//! Transport delay with separate on/off delays. A change of the input is applied to the output after the delay
//! for its new value. Pulses shorter than the difference between the two delays come out inverted or swallowed,
//! which is the behaviour of a real driver with asymmetric delays.
use crate::time::Time;
use std::collections::VecDeque;

pub struct DelayLine {
    target: f64,
    queue: VecDeque<(Time, f64)>,
}

impl DelayLine {
    pub fn new(initial: f64) -> Self { DelayLine { target: initial, queue: VecDeque::new() } }

    /// Feed the input value at `t`; a change is scheduled `delay` later.
    pub fn feed(&mut self, t: Time, v: f64, delay: Time) {
        if v != self.target {
            self.target = v;
            let at = t + delay;
            let pos = self.queue.iter().position(|&(qt, _)| qt > at).unwrap_or(self.queue.len());
            self.queue.insert(pos, (at, v));
        }
    }

    pub fn next_event(&self) -> Option<Time> { self.queue.front().map(|e| e.0) }

    /// Remove every change due at or before `t`; returns the last one.
    pub fn due(&mut self, t: Time) -> Option<f64> {
        let mut out = None;
        while let Some(&(qt, v)) = self.queue.front() {
            if qt > t {
                break;
            }
            out = Some(v);
            self.queue.pop_front();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delays_and_orders_changes() {
        let mut d = DelayLine::new(0.0);
        d.feed(Time(0), 0.0, Time(100));
        assert_eq!(d.next_event(), None);
        d.feed(Time(0), 1.0, Time(100));
        d.feed(Time(10), 0.0, Time(20));
        assert_eq!(d.next_event(), Some(Time(30)));
        assert_eq!(d.due(Time(29)), None);
        assert_eq!(d.due(Time(30)), Some(0.0));
        assert_eq!(d.due(Time(100)), Some(1.0));
        assert_eq!(d.next_event(), None);
    }

    #[test]
    fn zero_delay_is_due_immediately() {
        let mut d = DelayLine::new(0.0);
        d.feed(Time(7), 1.0, Time(0));
        assert_eq!(d.due(Time(7)), Some(1.0));
    }
}
