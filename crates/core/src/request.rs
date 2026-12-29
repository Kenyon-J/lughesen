//! Requests and the one place that decides between them. Design section 5.

/// What one feature would like. Asking for nothing is the same as not being there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    /// Fire no earlier than this, degrees before TDC.
    pub latest_spark_btdc: f32,
}

impl Request {
    pub const NOTHING: Request = Request { latest_spark_btdc: f32::INFINITY };
}

/// A feature, by its place in the list of features.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Id(pub u8);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    pub spark_btdc: f32,
    /// Whose request set the spark; none when it is the table's.
    pub spark_by: Option<Id>,
}

/// The most retarded spark wins. The requests may come in any order: a tie goes to the feature listed first, and a
/// request that is not a number asks for nothing.
pub fn decide(table_btdc: f32, requests: impl IntoIterator<Item = (Id, Request)>) -> Decision {
    let mut d = Decision { spark_btdc: table_btdc, spark_by: None };
    for (id, r) in requests {
        let first_of_equals = r.latest_spark_btdc == d.spark_btdc && d.spark_by.is_some_and(|by| id < by);
        if r.latest_spark_btdc < d.spark_btdc || first_of_equals {
            d = Decision { spark_btdc: r.latest_spark_btdc, spark_by: Some(id) };
        }
    }
    d
}

#[cfg(test)]
mod tests;
