//! The settings of one car, and how each came to be what it is.
use crate::{Group, Problem, find};

/// Many settings of a base tune are estimates. A tuner must be able to see which still are.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Origin {
    /// As the base tune had it.
    #[default]
    Base,
    /// Somebody changed it.
    Edited,
    /// Somebody says that it was measured on this car.
    Measured,
}

/// `N`: how many settings `G` has.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuned<G, const N: usize> { settings: G, origins: [Origin; N] }

impl<G: Group, const N: usize> Tuned<G, N> {
    pub fn new(base: G) -> Self { Tuned { settings: base, origins: [Origin::Base; N] } }

    /// Not checked: an edit of several cells may be wrong until its last.
    pub fn settings(&self) -> &G { &self.settings }

    pub fn origin(&self, name: &str) -> Option<Origin> { find(&self.settings, name).and_then(|(i, _)| self.origins.get(i)).copied() }

    /// Changes one cell. What was measured is then no longer so.
    pub fn edit(&mut self, name: &str, cell: usize, v: f32) -> Result<(), Problem> {
        let (i, meta) = find(&self.settings, name).ok_or(UNKNOWN)?;
        let mut before = None;
        let mut done = false;
        self.settings.each_mut(&mut |m, c| if m.name == name { before = c.get(cell); done = c.set(cell, v); });
        if !done { return Err(Problem { setting: meta.name, why: "cannot be that" }); }
        if before != Some(v) && let Some(o) = self.origins.get_mut(i) { *o = Origin::Edited; }
        Ok(())
    }

    /// The tuner vouches for it.
    pub fn measured(&mut self, name: &str) -> Result<(), Problem> {
        let (i, _) = find(&self.settings, name).ok_or(UNKNOWN)?;
        if let Some(o) = self.origins.get_mut(i) { *o = Origin::Measured; }
        Ok(())
    }
}

const UNKNOWN: Problem = Problem { setting: "this firmware", why: "has no such setting" };
