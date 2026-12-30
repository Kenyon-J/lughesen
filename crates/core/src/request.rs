//! Requests and the one place that decides between them. Design section 5.
//!
//! Torque is a share of the engine's best at sea level, in percent, before friction: 0 is no combustion at all.
use crate::table::Curve;

/// What one feature would like. Asking for nothing is the same as not being there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    /// Torque the driver, or something driving for them, wants.
    pub wanted_pct: f32,
    /// Torque below which the engine would not keep itself going.
    pub at_least_pct: f32,
    /// Air for this much more torque than is wanted, kept back by a late spark: the spark can then add torque at once.
    pub reserve_pct: f32,
    /// Air for at least this much torque, for the charge to burn at all. It asks for no torque: the late spark takes that away.
    pub air_at_least_pct: f32,
    /// Fire no earlier than this, degrees before TDC.
    pub latest_spark_btdc: f32,
    /// No fuel at all. It beats every torque, so ask only when no torque is wanted.
    pub no_fuel: bool,
}

impl Request {
    pub const NOTHING: Request = Request { wanted_pct: 0.0, at_least_pct: 0.0, reserve_pct: 0.0, air_at_least_pct: 0.0, latest_spark_btdc: f32::INFINITY, no_fuel: false };
}

/// A feature, by its place in the list of features.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Id(pub u8);

/// What the engine can do with the air it has now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offer<'a> {
    /// The table's spark: best torque, or as near to it as knock allows.
    pub spark_btdc: f32,
    /// Torque with that spark.
    pub torque_pct: f32,
    /// Share of that torque left, by degrees later than the table's spark. Falls from 1.
    pub late_spark: &'a Curve<6>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Decision {
    pub torque_pct: f32,
    /// The part of it that keeps the engine going.
    pub at_least_pct: f32,
    /// The least torque there can be with the air that was asked for: the latest spark leaves a share of it.
    pub lowest_pct: f32,
    /// What the throttle is to let in air for: the torque and the reserve, or the least air that was asked for.
    pub air_pct: f32,
    /// Whose request set the air; none when the torque and its reserve did.
    pub air_by: Option<Id>,
    pub spark_btdc: f32,
    /// Whose request set the torque.
    pub torque_by: Option<Id>,
    /// Whose latest spark was used; none when the spark is the table's, or serves the torque.
    pub spark_by: Option<Id>,
    /// Who shut the fuel off; none when there is fuel.
    pub no_fuel_by: Option<Id>,
}

/// The highest torque and the most retarded spark win. The requests may come in any order: a tie goes to the feature
/// listed first, and a request that is not a number asks for nothing.
pub fn decide(offer: &Offer, requests: impl IntoIterator<Item = (Id, Request)>) -> Decision {
    let (mut wanted, mut at_least, mut air, mut latest, mut reserve) = (Bid::none(0.0), Bid::none(0.0), Bid::none(0.0), Bid::none(f32::INFINITY), 0.0f32);
    let mut no_fuel_by = None;
    for (id, r) in requests {
        wanted.take(id, r.wanted_pct, r.wanted_pct > wanted.value);
        at_least.take(id, r.at_least_pct, r.at_least_pct > at_least.value);
        air.take(id, r.air_at_least_pct, r.air_at_least_pct > air.value);
        latest.take(id, r.latest_spark_btdc, r.latest_spark_btdc < latest.value);
        reserve = reserve.max(r.reserve_pct);
        if r.no_fuel && no_fuel_by.is_none_or(|by| id < by) { no_fuel_by = Some(id); }
    }
    let torque = if wanted.value > at_least.value { wanted } else { at_least };
    let latest_share = offer.late_spark.y[offer.late_spark.y.len() - 1];
    let lowest_pct = at_least.value.max(air.value * latest_share);
    let enough = torque.value + reserve;
    if air.value <= enough { air = Bid::none(enough); }
    let spark = spark_for(offer, torque.value, air.value - torque.value);
    let limited = latest.value < spark;
    Decision { torque_pct: torque.value, at_least_pct: at_least.value, air_pct: air.value, air_by: air.by, lowest_pct,
        spark_btdc: if limited { latest.value } else { spark }, torque_by: torque.by, spark_by: latest.by.filter(|_| limited), no_fuel_by }
}

/// The spark that gives the torque from the air there is. Only with air to spare by intent: otherwise the air alone sets the
/// torque, and an air charge still on its way out must not drag the spark along.
fn spark_for(offer: &Offer, torque_pct: f32, spare_pct: f32) -> f32 {
    if spare_pct <= 0.0 || torque_pct >= offer.torque_pct { return offer.spark_btdc; }
    let late = offer.late_spark;
    let share = torque_pct / offer.torque_pct;
    offer.spark_btdc - crate::table::solve(|deg| -late.at(deg), -share, late.x[0], late.x[late.x.len() - 1])
}

/// The best offer so far in one row of the table, and whose it is.
#[derive(Clone, Copy)]
struct Bid { value: f32, by: Option<Id> }

impl Bid {
    fn none(value: f32) -> Bid { Bid { value, by: None } }
    fn take(&mut self, id: Id, value: f32, better: bool) {
        let first_of_equals = value == self.value && self.by.is_some_and(|by| id < by);
        if better || first_of_equals { *self = Bid { value, by: Some(id) }; }
    }
}

#[cfg(test)]
mod tests;
