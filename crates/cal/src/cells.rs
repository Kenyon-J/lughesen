//! Any setting as a row of numbers, for whoever stores, sends or edits it without knowing what it is.
use crate::{Meta, table::{Curve, Table}};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    Number,
    /// One of these, by its place in this firmware. The words are permanent, like names: tunes are stored by them, because the
    /// places move when a word is added.
    Choice(&'static [&'static str]),
    List(usize),
    /// The axis, then the values.
    Curve(usize),
    /// Both axes, x first, then the values row by row.
    Table(usize, usize),
}

impl Shape {
    pub const fn cells(self) -> usize {
        match self {
            Shape::Number | Shape::Choice(_) => 1,
            Shape::List(n) => n,
            Shape::Curve(n) => 2 * n,
            Shape::Table(x, y) => x + y + x * y,
        }
    }
}

pub trait Cells {
    fn shape(&self) -> Shape;
    fn get(&self, cell: usize) -> Option<f32>;
    /// False, and nothing changed, when there is no such cell or it cannot hold that.
    fn set(&mut self, cell: usize, v: f32) -> bool;

    /// What is wrong with it, if anything.
    fn problem(&self, meta: &Meta) -> Option<&'static str> {
        let all = (0..self.shape().cells()).all(|i| self.get(i).is_some_and(|v| meta.allows(v)));
        (!all).then_some(OUT_OF_RANGE)
    }
}

const OUT_OF_RANGE: &str = "is out of range";
const NOT_RISING: &str = "has an axis that does not rise";

fn put(cell: Option<&mut f32>, v: f32) -> bool {
    match cell {
        Some(c) if v.is_finite() => { *c = v; true }
        _ => false,
    }
}

impl Cells for f32 {
    fn shape(&self) -> Shape { Shape::Number }
    fn get(&self, cell: usize) -> Option<f32> { (cell == 0).then_some(*self) }
    fn set(&mut self, cell: usize, v: f32) -> bool { put((cell == 0).then_some(self), v) }
}

/// 0 is none.
impl Cells for Option<f32> {
    fn shape(&self) -> Shape { Shape::Number }
    fn get(&self, cell: usize) -> Option<f32> { (cell == 0).then_some(self.unwrap_or(0.0)) }
    fn set(&mut self, cell: usize, v: f32) -> bool {
        let ok = cell == 0 && v.is_finite();
        if ok { *self = (v != 0.0).then_some(v); }
        ok
    }
    fn problem(&self, meta: &Meta) -> Option<&'static str> { self.is_some_and(|v| v == 0.0 || !meta.allows(v)).then_some(OUT_OF_RANGE) }
}

/// The whole number `v` is, if a `u8` can hold it.
fn whole(v: f32) -> Option<u8> { Some(v as u8).filter(|n| *n as f32 == v) }

impl Cells for u8 {
    fn shape(&self) -> Shape { Shape::Number }
    fn get(&self, cell: usize) -> Option<f32> { (cell == 0).then_some(*self as f32) }
    fn set(&mut self, cell: usize, v: f32) -> bool { whole(v).filter(|_| cell == 0).map(|n| *self = n).is_some() }
}

impl Cells for bool {
    fn shape(&self) -> Shape { Shape::Choice(&["off", "on"]) }
    fn get(&self, cell: usize) -> Option<f32> { (cell == 0).then_some(*self as u8 as f32) }
    fn set(&mut self, cell: usize, v: f32) -> bool { whole(v).filter(|n| cell == 0 && *n < 2).map(|n| *self = n == 1).is_some() }
}

impl<const N: usize> Cells for [u8; N] {
    fn shape(&self) -> Shape { Shape::List(N) }
    fn get(&self, cell: usize) -> Option<f32> { self.as_slice().get(cell).map(|n| *n as f32) }
    fn set(&mut self, cell: usize, v: f32) -> bool { self.get_mut(cell).zip(whole(v)).map(|(c, n)| *c = n).is_some() }
}

impl<const N: usize> Cells for [f32; N] {
    fn shape(&self) -> Shape { Shape::List(N) }
    fn get(&self, cell: usize) -> Option<f32> { self.as_slice().get(cell).copied() }
    fn set(&mut self, cell: usize, v: f32) -> bool { put(self.get_mut(cell), v) }
}

impl Cells for (f32, f32) {
    fn shape(&self) -> Shape { Shape::List(2) }
    fn get(&self, cell: usize) -> Option<f32> { [self.0, self.1].as_slice().get(cell).copied() }
    fn set(&mut self, cell: usize, v: f32) -> bool { put([&mut self.0, &mut self.1].into_iter().nth(cell), v) }
}

impl<const N: usize> Cells for Curve<N> {
    fn shape(&self) -> Shape { Shape::Curve(N) }
    fn get(&self, cell: usize) -> Option<f32> { self.x.iter().chain(&self.y).nth(cell).copied() }
    fn set(&mut self, cell: usize, v: f32) -> bool { put(self.x.iter_mut().chain(&mut self.y).nth(cell), v) }
    fn problem(&self, meta: &Meta) -> Option<&'static str> {
        if !self.rises() { Some(NOT_RISING) } else { (!self.y.iter().all(|v| meta.allows(*v))).then_some(OUT_OF_RANGE) }
    }
}

impl<const X: usize, const Y: usize> Cells for Table<X, Y> {
    fn shape(&self) -> Shape { Shape::Table(X, Y) }
    fn get(&self, cell: usize) -> Option<f32> { self.x.iter().chain(&self.y).chain(self.z.as_flattened()).nth(cell).copied() }
    fn set(&mut self, cell: usize, v: f32) -> bool { put(self.x.iter_mut().chain(&mut self.y).chain(self.z.as_flattened_mut()).nth(cell), v) }
    fn problem(&self, meta: &Meta) -> Option<&'static str> {
        if !self.rises() { Some(NOT_RISING) } else { (!self.z.as_flattened().iter().all(|v| meta.allows(*v))).then_some(OUT_OF_RANGE) }
    }
}

/// Settings that can be out of use. They keep their values, so that what was switched off to try something comes back as it was.
/// They are checked only while in use.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Switch<T> { pub on: bool, pub with: T }

impl<T> Switch<T> {
    pub const fn on(with: T) -> Self { Switch { on: true, with } }
    pub fn off() -> Self where T: Default { Switch { on: false, with: T::default() } }
    pub fn get(&self) -> Option<&T> { self.on.then_some(&self.with) }
}

/// A setting that is one of a few words. A word that changes its meaning gets a new one.
#[macro_export]
macro_rules! choice {
    ($type:ident { $($variant:ident = $label:literal),* $(,)? }) => {
        impl $crate::Cells for $type {
            fn shape(&self) -> $crate::Shape { $crate::Shape::Choice(&[$($label),*]) }
            fn get(&self, cell: usize) -> Option<f32> { [$($type::$variant),*].iter().position(|v| v == self).filter(|_| cell == 0).map(|i| i as f32) }
            fn set(&mut self, cell: usize, v: f32) -> bool {
                let found = [$($type::$variant),*].into_iter().enumerate().find(|(i, _)| cell == 0 && *i as f32 == v);
                found.map(|(_, variant)| *self = variant).is_some()
            }
        }
    };
}
