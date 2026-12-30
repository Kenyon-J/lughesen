use super::*;

const LATE: Curve<6> = Curve { x: [0.0, 6.0, 12.0, 18.0, 24.0, 30.0], y: [1.0, 0.99, 0.95, 0.9, 0.8, 0.7] };

/// The table's spark is 20 deg, and there is air for 40 %.
fn decided(requests: impl IntoIterator<Item = (Id, Request)>) -> Decision {
    decide(&Offer { spark_btdc: 20.0, torque_pct: 40.0, late_spark: &LATE }, requests)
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

#[test]
fn one_feature_is_enough_to_shut_the_fuel_off() {
    let no_fuel = |id| (Id(id), Request { no_fuel: true, ..Request::NOTHING });
    let [a, b, c] = [needs(0, 30.0, 2.0), no_fuel(2), no_fuel(1)];
    for order in [[a, b, c], [c, b, a], [b, a, c]] {
        let d = decided(order);
        assert_eq!(d.no_fuel_by, Some(Id(1)));
        assert_eq!((d.torque_pct, d.air_pct), (30.0, 32.0), "air and spark stay ready for its return");
    }
    assert_eq!(decided([a]).no_fuel_by, None);
}
