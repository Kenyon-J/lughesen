//! The features in this firmware. Adding one is a folder and a line in the list below; removing one is the reverse.
use crate::{pipeline::Facts, request::{Decision, Id, Request}};

/// Facts in, request out. A feature may see the last decision, never another feature.
pub trait Feature: Default {
    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request;
}

macro_rules! features {
    ($($name:ident: $feature:ident),* $(,)?) => {
        $(pub mod $name;)*

        #[derive(Default)]
        pub struct Features { $($name: $name::$feature),* }

        impl Features {
            /// By [`Id`].
            pub const NAMES: &[&str] = &[$(stringify!($name)),*];

            pub fn ask(&mut self, facts: &Facts, last: &Decision) -> [(Id, Request); Self::NAMES.len()] {
                let requests = [$(self.$name.ask(facts, last)),*];
                core::array::from_fn(|i| (Id(i as u8), requests[i]))
            }
        }
    };
}

features! {
    cranking_spark: CrankingSpark,
}
