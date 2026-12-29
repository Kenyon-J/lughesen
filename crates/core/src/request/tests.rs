use super::*;

fn at_most(id: u8, btdc: f32) -> (Id, Request) { (Id(id), Request { latest_spark_btdc: btdc }) }

#[test]
fn without_features_the_table_decides() {
    assert_eq!(decide(20.0, []), Decision { spark_btdc: 20.0, spark_by: None });
}

#[test]
fn asking_for_nothing_is_the_same_as_being_absent() {
    assert_eq!(decide(20.0, [(Id(0), Request::NOTHING)]), decide(20.0, []));
}

#[test]
fn the_order_of_features_cannot_matter() {
    let [a, b, c, d] = [at_most(0, 12.0), at_most(1, 8.0), at_most(2, 8.0), at_most(3, 30.0)];
    let expected = Decision { spark_btdc: 8.0, spark_by: Some(Id(1)) };
    for order in [[a, b, c, d], [d, c, b, a], [c, a, d, b], [b, d, a, c]] {
        assert_eq!(decide(20.0, order), expected);
    }
}

#[test]
fn a_request_that_is_not_a_number_asks_for_nothing() {
    assert_eq!(decide(20.0, [at_most(0, f32::NAN), at_most(1, 15.0)]).spark_btdc, 15.0);
    assert_eq!(decide(20.0, [at_most(1, 15.0), at_most(0, f32::NAN)]).spark_btdc, 15.0);
}
