//! The features in this firmware. Adding one is a folder and a line in the list below; removing one is the reverse.
use crate::{facts::Facts, request::{Decision, Id, Request}};

/// Facts in, request out. A feature may see the last decision, never another feature.
pub trait Feature: Sized {
    type Settings: Copy;
    /// An error says what is wrong with the settings.
    fn new(settings: Self::Settings) -> Result<Self, &'static str>;
    fn ask(&mut self, facts: &Facts, last: &Decision) -> Request;
}

macro_rules! features {
    ($($name:ident: $feature:ident),* $(,)?) => {
        $(pub mod $name;)*

        /// By feature; none for one that is not set up on this car, which then asks for nothing.
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct Settings { $(pub $name: Option<<$name::$feature as Feature>::Settings>),* }

        pub struct Features { $($name: Option<$name::$feature>),* }

        impl Features {
            /// By [`Id`].
            pub const NAMES: &[&str] = &[$(stringify!($name)),*];

            pub fn new(settings: &Settings) -> Result<Self, &'static str> {
                Ok(Features { $($name: settings.$name.map($name::$feature::new).transpose()?),* })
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
