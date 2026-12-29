//! Named signals shared between models. Every change is logged with its time for the recorder and the checks.
use crate::time::Time;
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SignalId(pub u32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Change {
    pub t: Time,
    pub id: SignalId,
    pub value: f64,
}

#[derive(Default)]
pub struct Bus {
    names: Vec<String>,
    index: HashMap<String, SignalId>,
    values: Vec<f64>,
    log: Vec<Change>,
    dirty: bool,
    version: u64,
}

impl Bus {
    pub fn new() -> Self { Self::default() }

    /// Intern a signal (starts at 0.0).
    pub fn signal(&mut self, name: &str) -> SignalId {
        if let Some(&id) = self.index.get(name) {
            return id;
        }
        let id = SignalId(self.values.len() as u32);
        self.names.push(name.to_string());
        self.index.insert(name.to_string(), id);
        self.values.push(0.0);
        id
    }

    pub fn lookup(&self, name: &str) -> Option<SignalId> { self.index.get(name).copied() }
    pub fn name(&self, id: SignalId) -> &str { &self.names[id.0 as usize] }
    pub fn get(&self, id: SignalId) -> f64 { self.values[id.0 as usize] }

    /// Set the initial value (not logged).
    pub fn init(&mut self, id: SignalId, v: f64) { self.values[id.0 as usize] = v; }

    /// Change a value; logs and marks dirty only when it differs.
    pub fn set(&mut self, t: Time, id: SignalId, v: f64) {
        let cur = &mut self.values[id.0 as usize];
        if *cur != v {
            *cur = v;
            self.log.push(Change { t, id, value: v });
            self.dirty = true;
            self.version += 1;
        }
    }

    /// Count of value changes so far: a model can skip work when it has not moved.
    pub fn version(&self) -> u64 { self.version }

    /// True if anything changed since the last call.
    pub fn take_dirty(&mut self) -> bool { std::mem::replace(&mut self.dirty, false) }

    /// Changes not yet drained.
    pub fn pending(&self) -> &[Change] { &self.log }

    pub fn drain(&mut self) -> Vec<Change> { std::mem::take(&mut self.log) }

    /// All signals with their current values, in creation order.
    pub fn iter(&self) -> impl Iterator<Item = (&str, f64)> {
        self.names.iter().map(|n| n.as_str()).zip(self.values.iter().copied())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interns_and_logs_changes_only() {
        let mut b = Bus::new();
        let a = b.signal("a");
        assert_eq!(b.signal("a"), a);
        assert_eq!(b.lookup("a"), Some(a));
        b.init(a, 1.0);
        assert!(!b.take_dirty());
        b.set(Time(5), a, 1.0);
        assert!(!b.take_dirty());
        b.set(Time(6), a, 0.0);
        assert!(b.take_dirty());
        assert!(!b.take_dirty());
        assert_eq!(b.pending().len(), 1);
        assert_eq!(b.drain(), vec![Change { t: Time(6), id: a, value: 0.0 }]);
        assert!(b.pending().is_empty());
        assert_eq!(b.iter().collect::<Vec<_>>(), vec![("a", 0.0)]);
    }
}
