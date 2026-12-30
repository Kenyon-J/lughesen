//! Requests and the one place that decides between them. Design section 5.
//!
//! Torque is a share of the engine's best at sea level, in percent, before friction: 0 is no combustion at all.
use crate::{scheduler::MAX_CYLINDERS, table::Curve};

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
    /// Share of the cylinders to go without fuel, 0 to 1. How much, never which: two features that each want a quarter off get a
    /// quarter. It takes away torque that others asked for.
    pub cut: f32,
}

impl Offer<'_> {
    /// Share of the best torque that the table's spark gives.
    fn table_share(&self) -> f32 { self.late_spark.at(self.best_btdc - self.spark_btdc) }
}

impl Request {
    pub const NOTHING: Request = Request { wanted_pct: 0.0, at_least_pct: 0.0, reserve_pct: 0.0, air_at_least_pct: 0.0, latest_spark_btdc: f32::INFINITY, cut: 0.0 };
}

/// A feature, by its place in the list of features.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Id(pub u8);

/// What the engine can do with the air it has now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offer<'a> {
    /// The table's spark: best torque, or as near to it as knock allows.
    pub spark_btdc: f32,
    /// The spark of best torque: that one, or earlier.
    pub best_btdc: f32,
    /// Torque with the table's spark.
    pub torque_pct: f32,
    /// Share of the best torque left, by degrees later than the spark that gives it. Falls from 1.
    pub late_spark: &'a Curve<6>,
    /// The firing positions, in the order in which a cut takes them: [`cut_order`].
    pub cut_order: &'a [u8],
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
    /// The cylinders without fuel, a bit for each firing position.
    pub cut: u8,
    /// Whose request that was; none when every cylinder has fuel.
    pub cut_by: Option<Id>,
}

/// The highest torque, the most retarded spark and the deepest cut win. The requests may come in any order: a tie goes to the feature
/// listed first, and a request that is not a number asks for nothing.
pub fn decide(offer: &Offer, requests: impl IntoIterator<Item = (Id, Request)>) -> Decision {
    let (mut wanted, mut at_least, mut air, mut cut) = (Bid::none(0.0), Bid::none(0.0), Bid::none(0.0), Bid::none(0.0));
    let (mut latest, mut reserve) = (Bid::none(f32::INFINITY), 0.0f32);
    for (id, r) in requests {
        wanted.take(id, r.wanted_pct, r.wanted_pct > wanted.value);
        at_least.take(id, r.at_least_pct, r.at_least_pct > at_least.value);
        air.take(id, r.air_at_least_pct, r.air_at_least_pct > air.value);
        latest.take(id, r.latest_spark_btdc, r.latest_spark_btdc < latest.value);
        cut.take(id, r.cut, r.cut > cut.value);
        reserve = reserve.max(r.reserve_pct);
    }
    let torque = if wanted.value > at_least.value { wanted } else { at_least };
    let latest_share = offer.late_spark.y[offer.late_spark.y.len() - 1] / offer.table_share();
    let lowest_pct = at_least.value.max(air.value * latest_share);
    let enough = torque.value + reserve;
    if air.value <= enough { air = Bid::none(enough); }
    let spark = spark_for(offer, torque.value, air.value - torque.value);
    let limited = latest.value < spark;
    let without_fuel = first(cut.value, offer.cut_order);
    Decision { torque_pct: torque.value, at_least_pct: at_least.value, air_pct: air.value, air_by: air.by, lowest_pct,
        spark_btdc: if limited { latest.value } else { spark }, torque_by: torque.by, spark_by: latest.by.filter(|_| limited),
        cut: without_fuel, cut_by: cut.by.filter(|_| without_fuel != 0) }
}

/// The cylinders that make up this share of them, a bit for each firing position. A deeper cut adds to a shallower one, so a
/// cylinder whose port has been wetted again keeps its fuel.
fn first(share: f32, order: &[u8]) -> u8 {
    let count = (share * order.len() as f32 + 0.5) as usize;
    order.iter().take(count).fold(0, |set, i| set | 1 << i)
}

/// In which order the firing positions lose their fuel. Each is taken from the bank that has lost fewer, or from both if they are
/// even, so that no exhaust gets all the unburned air; then as far as can be from those gone already, so that the engine pulls evenly; then as far as can be from the last.
pub fn cut_order(banks: &[u8; MAX_CYLINDERS], cylinders: u8) -> [u8; MAX_CYLINDERS] {
    let n = cylinders.min(MAX_CYLINDERS as u8);
    let mut order = [0; MAX_CYLINDERS];
    for k in 0..n as usize {
        let gone = &order[..k];
        let apart = |a: u8, b: u8| { let d = a.abs_diff(b); d.min(n - d) };
        let gone_from = |bank: u8| gone.iter().filter(|i| banks[**i as usize] == bank).count();
        let merit = |i: &u8| {
            let near = gone.iter().map(|g| apart(*i, *g)).min().unwrap_or(0);
            (core::cmp::Reverse(gone_from(banks[*i as usize])), near, gone.last().map_or(0, |g| apart(*i, *g)), core::cmp::Reverse(*i))
        };
        if let Some(next) = (0..n).filter(|i| !gone.contains(i)).max_by_key(merit) { order[k] = next; }
    }
    order
}

/// The spark that gives the torque from the air there is. Only with air to spare by intent: otherwise the air alone sets the
/// torque, and an air charge still on its way out must not drag the spark along.
fn spark_for(offer: &Offer, torque_pct: f32, spare_pct: f32) -> f32 {
    if spare_pct <= 0.0 || torque_pct >= offer.torque_pct { return offer.spark_btdc; }
    let late = offer.late_spark;
    let share = torque_pct / offer.torque_pct * offer.table_share();
    offer.best_btdc - crate::table::solve(|deg| -late.at(deg), -share, late.x[0], late.x[late.x.len() - 1])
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
