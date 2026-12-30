//! The features in this firmware. Adding one is a file and a line in the list below; removing one is the reverse.
use crate::{facts::Facts, request::{Decision, Id, Request}};
use lughesen_cal::{Cells, Group, Meta, Problem, Switch, Switched};

/// Facts in, request out. A feature may see the last decision, never another feature.
pub trait Feature: Sized {
    type Settings: Copy + Switched;
    /// The settings have been checked.
    fn new(settings: Self::Settings) -> Self;
    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request;
}

macro_rules! features {
    ($($name:ident: $feature:ident),* $(,)?) => {
        $(pub mod $name;)*

        /// By feature. One that is not in use on this car asks for nothing.
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct Settings { $(pub $name: Switch<<$name::$feature as Feature>::Settings>),* }

        impl Group for Settings {
            fn each(&self, f: &mut dyn FnMut(&'static Meta, &dyn Cells)) { $(self.$name.each(f);)* }
            fn each_mut(&mut self, f: &mut dyn FnMut(&'static Meta, &mut dyn Cells)) { $(self.$name.each_mut(f);)* }
            fn check(&self) -> Result<(), Problem> { $(self.$name.check()?;)* Ok(()) }
        }

        pub struct Features { $($name: Option<$name::$feature>),* }

        impl Features {
            /// By [`Id`].
            pub const NAMES: &[&str] = &[$(stringify!($name)),*];

            pub fn new(settings: &Settings) -> Self {
                Features { $($name: settings.$name.get().map(|s| $name::$feature::new(*s))),* }
            }

            pub fn ask(&mut self, facts: &Facts, last: &Decision) -> [(Id, Request); Self::NAMES.len()] {
                let requests = [$(self.$name.as_mut().map_or(Request::NOTHING, |f| f.ask(facts, last))),*];
                core::array::from_fn(|i| (Id(i as u8), requests[i]))
            }
        }
    };
}

features! {
    cranking_spark: CrankingSpark,
    driver: Driver,
    idle: Idle,
    least_air: LeastAir,
    overrun: Overrun,
}
