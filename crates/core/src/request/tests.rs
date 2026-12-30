use super::*;

const LATE: Curve<6> = Curve { x: [0.0, 6.0, 12.0, 18.0, 24.0, 30.0], y: [1.0, 0.99, 0.95, 0.9, 0.8, 0.7] };

fn offer(cylinders: u8) -> Offer<'static> {
    const ORDERS: [[u8; MAX_CYLINDERS]; 9] = [[0, 1, 2, 3, 4, 5, 6, 7]; 9];
    Offer { spark_btdc: 20.0, best_btdc: 20.0, torque_pct: 40.0, late_spark: &LATE, cut_order: &ORDERS[cylinders as usize][..cylinders as usize] }
}

/// The table's spark is 20 deg, and there is air for 40 %, in eight cylinders.
fn decided(requests: impl IntoIterator<Item = (Id, Request)>) -> Decision {
    decide(&offer(8), requests)
}

fn at_most(id: u8, btdc: f32) -> (Id, Request) { (Id(id), Request { latest_spark_btdc: btdc, ..Request::NOTHING }) }
fn wants(id: u8, pct: f32) -> (Id, Request) { (Id(id), Request { wanted_pct: pct, ..Request::NOTHING }) }
fn needs(id: u8, pct: f32, reserve: f32) -> (Id, Request) { (Id(id), Request { at_least_pct: pct, reserve_pct: reserve, ..Request::NOTHING }) }

#[test]
fn without_features_the_table_decides() {
    assert_eq!(decided([]), Decision { spark_btdc: 20.0, ..Decision::default() });
}

#[test]
fn asking_for_nothing_is_the_same_as_being_absent() {
    assert_eq!(decided([(Id(0), Request::NOTHING)]), decided([]));
}

#[test]
fn the_order_of_features_cannot_matter() {
    let [a, b, c, d] = [at_most(0, 12.0), at_most(1, 8.0), at_most(2, 8.0), at_most(3, 30.0)];
    let expected = Decision { spark_btdc: 8.0, spark_by: Some(Id(1)), ..Decision::default() };
    for order in [[a, b, c, d], [d, c, b, a], [c, a, d, b], [b, d, a, c]] { assert_eq!(decided(order), expected); }
    let [a, b, c, d] = [wants(0, 10.0), needs(1, 30.0, 2.0), needs(2, 30.0, 1.0), wants(3, 25.0)];
    let d0 = decided([a, b, c, d]);
    assert_eq!((d0.torque_pct, d0.torque_by, d0.at_least_pct, d0.air_pct), (30.0, Some(Id(1)), 30.0, 32.0));
    for order in [[d, c, b, a], [c, a, d, b], [b, d, a, c]] { assert_eq!(decided(order), d0); }
}

#[test]
fn a_request_that_is_not_a_number_asks_for_nothing() {
    assert_eq!(decided([at_most(0, f32::NAN), at_most(1, 15.0)]).spark_btdc, 15.0);
    assert_eq!(decided([at_most(1, 15.0), at_most(0, f32::NAN)]).spark_btdc, 15.0);
    let d = decided([needs(0, f32::NAN, f32::NAN), wants(1, f32::NAN), needs(2, 12.0, 0.0)]);
    assert_eq!((d.torque_pct, d.air_pct, d.torque_by), (12.0, 12.0, Some(Id(2))));
}

#[test]
fn the_engine_is_kept_going_whatever_the_driver_wants() {
    let d = decided([wants(0, 5.0), needs(1, 15.0, 0.0)]);
    assert_eq!((d.torque_pct, d.torque_by), (15.0, Some(Id(1))));
    let d = decided([wants(0, 60.0), needs(1, 15.0, 0.0)]);
    assert_eq!((d.torque_pct, d.torque_by, d.at_least_pct), (60.0, Some(Id(0)), 15.0));
}

#[test]
fn a_reserve_is_air_held_back_by_a_late_spark() {
    // 36 of the 40 % there is air for: a share of 0.9, 18 deg late
    let d = decided([needs(0, 36.0, 4.0)]);
    assert_eq!(d.air_pct, 40.0);
    assert!((d.spark_btdc - 2.0).abs() < 0.01 && d.spark_by.is_none(), "{d:?}");
    // more torque at once, from the same air
    assert!((decided([needs(0, 39.6, 4.0)]).spark_btdc - 14.0).abs() < 0.01);
    assert_eq!(decided([needs(0, 45.0, 4.0)]).spark_btdc, 20.0, "all there is");
    assert!((decided([needs(0, 5.0, 4.0)]).spark_btdc - -10.0).abs() < 0.01, "as late as the curve goes");
    assert_eq!(decided([needs(0, 5.0, 0.0)]).spark_btdc, 20.0, "no reserve: the air sets the torque");
}

#[test]
fn the_least_torque_there_can_be_is_known() {
    // the latest spark leaves 0.7 of it
    let floor = (Id(1), Request { air_at_least_pct: 40.0, ..Request::NOTHING });
    assert_eq!(decided([needs(0, 5.0, 2.0), floor]).lowest_pct, 28.0);
    assert_eq!(decided([needs(0, 30.0, 2.0), floor]).lowest_pct, 30.0, "more is needed");
    assert_eq!(decided([needs(0, 5.0, 2.0), wants(2, 60.0)]).lowest_pct, 5.0, "what the driver adds is not part of it");
}

/// Air to burn in, not torque: the spark holds the torque at what was decided.
#[test]
fn the_highest_air_floor_opens_the_throttle_and_the_spark_keeps_the_torque() {
    let floor = |id, pct| (Id(id), Request { air_at_least_pct: pct, ..Request::NOTHING });
    let without = decided([needs(0, 30.0, 2.0)]);
    let [a, b, c, bad] = [needs(0, 30.0, 2.0), floor(3, 40.0), floor(1, 35.0), floor(2, f32::NAN)];
    for order in [[a, b, c, bad], [bad, c, b, a], [b, a, bad, c]] {
        let d = decided(order);
        assert_eq!((d.air_pct, d.air_by), (40.0, Some(Id(3))));
        assert_eq!((d.torque_pct, d.at_least_pct, d.torque_by), (without.torque_pct, without.at_least_pct, without.torque_by));
    }
    assert_eq!(decided([a, floor(1, 31.0)]), without, "there is more air than that already");
    // 36 of 40 % without any reserve asked for: 18 deg late, as in the test of the reserve
    let d = decided([wants(0, 36.0), floor(1, 40.0)]);
    assert!((d.spark_btdc - 2.0).abs() < 0.01, "{d:?}");
}

fn cuts(id: u8, share: f32) -> (Id, Request) { (Id(id), Request { cut: share, ..Request::NOTHING }) }

#[test]
fn the_deepest_cut_wins_and_leaves_air_and_spark_alone() {
    let without = decided([needs(0, 30.0, 2.0)]);
    let [a, b, c, d, bad] = [needs(0, 30.0, 2.0), cuts(1, 0.25), cuts(3, 0.5), cuts(2, 0.5), cuts(4, f32::NAN)];
    for order in [[a, b, c, d, bad], [bad, d, c, b, a], [c, a, bad, d, b]] {
        let x = decided(order);
        assert_eq!((x.cut.count_ones(), x.cut_by), (4, Some(Id(2))), "not the sum of them");
        assert_eq!(Decision { cut: 0, cut_by: None, ..x }, without, "air and spark stay ready for its return");
    }
    assert_eq!((decided([cuts(0, 7.0)]).cut, decided([cuts(0, -1.0)]).cut), (0xff, 0));
    let slight = decided([cuts(0, 0.05)]);
    assert_eq!((slight.cut, slight.cut_by), (0, None), "too little for even one cylinder");
}

/// By firing position, as evenly as can be: opposite first, then between those.
#[test]
fn a_cut_is_spread_over_the_firing_order() {
    let inline = |n: u8| cut_order(&[0; MAX_CYLINDERS], n)[..n as usize].to_vec();
    assert_eq!((inline(4), inline(6), inline(8)), (vec![0, 2, 1, 3], vec![0, 3, 1, 4, 2, 5], vec![0, 4, 2, 6, 1, 5, 3, 7]));
    for n in 1..=8 {
        let mut all = inline(n);
        all.sort();
        assert_eq!(all, (0..n).collect::<Vec<_>>());
    }
}

/// Whatever the firing order, neither bank ever loses more than one cylinder more than the other. Ford V6 1-4-2-5-3-6, LS1
/// 1-8-7-2-6-5-4-3, and an older V8, 1-5-4-2-6-3-7-8, that fires one bank twice in a row. In these, cylinders that fire
/// opposite each other are on different banks. In the last, a V8 with a flat crank, whose banks fire in turn, they are not.
#[test]
fn a_cut_takes_from_both_banks_alike() {
    for (n, banks) in [(6, [0, 1, 0, 1, 0, 1, 0, 0]), (8, [0, 1, 0, 1, 1, 0, 1, 0]), (8, [0, 1, 0, 0, 1, 0, 1, 1]), (8, [0, 1, 0, 1, 0, 1, 0, 1])] {
        let order = cut_order(&banks, n);
        for k in 1..=n as usize {
            let second = order[..k].iter().filter(|i| banks[**i as usize] == 1).count();
            assert!(second.abs_diff(k - second) <= 1, "{k} of {order:?}");
        }
    }
    assert_eq!(cut_order(&[0, 1, 0, 1, 0, 1, 0, 0], 6)[..2], [0, 3], "opposite, and one of each bank");
}

#[test]
fn a_deeper_cut_adds_to_a_shallower() {
    let off = |k: u8| decide(&offer(8), [cuts(0, k as f32 / 8.0)]).cut;
    assert_eq!(decided([cuts(0, 0.45)]).cut.count_ones(), 4, "3.6 cylinders");
    for k in 0..8 {
        let (fewer, more) = (off(k), off(k + 1));
        assert!(fewer & more == fewer && more.count_ones() == k as u32 + 1, "{fewer:b}, {more:b}");
    }
}

/// Knock holds the spark at 20 degrees where 32 would be best: 12 late already, with 0.95 of the torque.
#[test]
fn a_late_spark_costs_more_where_knock_has_made_it_late_already() {
    let o = Offer { best_btdc: 32.0, ..offer(8) };
    let ask = |reserve_pct| decide(&o, [(Id(0), Request { wanted_pct: 30.0, reserve_pct, ..Request::NOTHING })]);
    assert_eq!(ask(0.0).spark_btdc, 20.0);
    // 30 of the 40 % there are: 0.7125 of the best, 29.25 degrees after the best spark
    assert!((ask(10.0).spark_btdc - (32.0 - 29.25)).abs() < 0.01, "{}", ask(10.0).spark_btdc);
    let floor = decide(&o, [(Id(0), Request { air_at_least_pct: 40.0, ..Request::NOTHING })]);
    assert!((floor.lowest_pct - 40.0 * 0.7 / 0.95).abs() < 1e-3, "no later than the curve goes: {}", floor.lowest_pct);
}
