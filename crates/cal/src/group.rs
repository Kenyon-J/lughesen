//! Settings that belong together, and the macro that declares them.
use crate::{Cells, Meta, Problem, Switch};

pub trait Group {
    /// Every setting, always in the same order, those out of use too.
    fn each(&self, f: &mut dyn FnMut(&'static Meta, &dyn Cells));
    fn each_mut(&mut self, f: &mut dyn FnMut(&'static Meta, &mut dyn Cells));
    /// The first thing wrong with those in use.
    fn check(&self) -> Result<(), Problem>;
}

/// A group that can be put behind a [`Switch`].
pub trait Switched: Group {
    fn switch() -> &'static Meta;
}

impl<T: Switched> Group for Switch<T> {
    fn each(&self, f: &mut dyn FnMut(&'static Meta, &dyn Cells)) {
        f(T::switch(), &self.on);
        self.with.each(f);
    }
    fn each_mut(&mut self, f: &mut dyn FnMut(&'static Meta, &mut dyn Cells)) {
        f(T::switch(), &mut self.on);
        self.with.each_mut(f);
    }
    fn check(&self) -> Result<(), Problem> { self.get().map_or(Ok(()), T::check) }
}

/// Where a setting is in the order of `each`, and what is known of it.
pub fn find(group: &impl Group, name: &str) -> Option<(usize, &'static Meta)> {
    let (mut at, mut found) = (0, None);
    group.each(&mut |m, _| { if m.name == name { found = Some((at, m)); } at += 1; });
    found
}

/// Declares a group of settings: a plain struct, and everything there is to know about its fields.
///
/// ```
/// use lughesen_cal::{settings, table::Curve};
/// settings! {
///     /// What a cold engine needs.
///     pub struct WarmUp in "warm_up." on Start {
///         /// More fuel, by coolant temperature.
///         pub fuel: Curve<8> ["x", 1.0..=5.0, by "°C"; tables],
///         /// For at most this long.
///         pub most_s: f32 ["s", 0.0..=600.0],
///     }
///     rules(s) {
///         s.fuel.y[0] >= s.fuel.y[7] => fuel is "less for a cold engine than for a warm one",
///     }
/// }
/// ```
/// In brackets: unit, range, the units of the axes, and after the semicolon who it is for ([`crate::Level`]). A field without
/// brackets is itself a group, or one behind a switch. `rules`: what no single range can say, and which field is to blame (or, in
/// quotes, the full name of a setting in a group further down).
#[macro_export]
macro_rules! settings {
    (
        $(#[doc = $about:literal])*
        $vis:vis struct $group:ident in $prefix:literal on $page:ident {
            $($(#[doc = $help:literal])* $fvis:vis $field:ident: $type:ty $([$($meta:tt)*])?),* $(,)?
        }
        $(rules($s:ident) { $($ok:expr => $culprit:tt is $why:literal),* $(,)? })?
    ) => {
        $(#[doc = $about])*
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        $vis struct $group { $($(#[doc = $help])* $fvis $field: $type),* }

        /// What is known of each setting.
        impl $group { $($crate::settings! { @meta $prefix $page $field [$($help)*] $([$($meta)*])? })* }

        impl $crate::Group for $group {
            fn each(&self, f: &mut dyn FnMut(&'static $crate::Meta, &dyn $crate::Cells)) {
                $($crate::settings!(@each f self $field $([$($meta)*])?);)*
            }
            fn each_mut(&mut self, f: &mut dyn FnMut(&'static $crate::Meta, &mut dyn $crate::Cells)) {
                $($crate::settings!(@each_mut f self $field $([$($meta)*])?);)*
            }
            fn check(&self) -> Result<(), $crate::Problem> {
                $($crate::settings!(@check self $field $([$($meta)*])?);)*
                $(let $s = self; $(let fine: bool = $ok; if !fine { return Err($crate::Problem { setting: $crate::settings!(@name $culprit), why: $why }); })*)?
                Ok(())
            }
        }

        impl $crate::Switched for $group {
            fn switch() -> &'static $crate::Meta {
                static META: $crate::Meta = $crate::Meta::new(concat!($prefix, "on"), concat!($($about),*), "", 0.0..=1.0, $crate::Page::$page);
                &META
            }
        }
    };

    (@meta $prefix:literal $page:ident $field:ident [$($help:literal)*] [$unit:literal, $range:expr $(, by $x:literal $(, $y:literal)?)? $(; $($who:ident),*)?]) => {
        pub fn $field() -> &'static $crate::Meta {
            static META: $crate::Meta = $crate::Meta::new(concat!($prefix, stringify!($field)), concat!($($help),*), $unit, $range, $crate::Page::$page)
                $(.by([$x, concat!($($y)?)]))? $($(.$who())*)?;
            &META
        }
    };
    (@meta $prefix:literal $page:ident $field:ident [$($help:literal)*]) => {};

    (@name $name:literal) => { $name };
    (@name $field:ident) => { Self::$field().name };

    (@each $f:ident $self:ident $field:ident [$($meta:tt)*]) => { $f(Self::$field(), &$self.$field) };
    (@each $f:ident $self:ident $field:ident) => { $crate::Group::each(&$self.$field, $f) };
    (@each_mut $f:ident $self:ident $field:ident [$($meta:tt)*]) => { $f(Self::$field(), &mut $self.$field) };
    (@each_mut $f:ident $self:ident $field:ident) => { $crate::Group::each_mut(&mut $self.$field, $f) };
    (@check $self:ident $field:ident [$($meta:tt)*]) => {
        if let Some(why) = $crate::Cells::problem(&$self.$field, Self::$field()) { return Err($crate::Problem { setting: Self::$field().name, why }); }
    };
    (@check $self:ident $field:ident) => { $crate::Group::check(&$self.$field)? };
}
