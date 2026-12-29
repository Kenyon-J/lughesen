//! Virtual time: picoseconds since the start of the run.
use std::ops::{Add, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Time(pub i64);

impl Time {
    pub const ZERO: Time = Time(0);
    pub const fn ns(v: i64) -> Time { Time(v * 1_000) }
    pub const fn us(v: i64) -> Time { Time(v * 1_000_000) }
    pub const fn ms(v: i64) -> Time { Time(v * 1_000_000_000) }
    pub const fn s(v: i64) -> Time { Time(v * 1_000_000_000_000) }
    pub fn as_secs_f64(self) -> f64 { self.0 as f64 * 1e-12 }
    pub fn from_secs(s: f64) -> Time { Time((s * 1e12).round() as i64) }
}

impl Add for Time {
    type Output = Time;
    fn add(self, o: Time) -> Time { Time(self.0 + o.0) }
}

impl Sub for Time {
    type Output = Time;
    fn sub(self, o: Time) -> Time { Time(self.0 - o.0) }
}

/// Parse "2s", "0.5ms", "11us", "200ns", "10ps" (plain decimals, no exponent).
pub fn parse_time(s: &str) -> Result<Time, String> {
    let s = s.trim();
    let split = s
        .find(|c: char| c.is_ascii_alphabetic())
        .ok_or_else(|| format!("'{s}': missing unit (s, ms, us, ns, ps)"))?;
    let (num, unit) = s.split_at(split);
    let v: f64 = num.trim().parse().map_err(|_| format!("'{s}': bad number"))?;
    let scale = match unit {
        "s" => 1e12,
        "ms" => 1e9,
        "us" => 1e6,
        "ns" => 1e3,
        "ps" => 1.0,
        _ => return Err(format!("'{s}': unknown unit '{unit}'")),
    };
    Ok(Time((v * scale).round() as i64))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_units() {
        assert_eq!(parse_time("2s").unwrap(), Time::s(2));
        assert_eq!(parse_time("0.5ms").unwrap(), Time::us(500));
        assert_eq!(parse_time("11us").unwrap(), Time::us(11));
        assert_eq!(parse_time(" 200ns ").unwrap(), Time::ns(200));
        assert_eq!(parse_time("10ps").unwrap(), Time(10));
    }

    #[test]
    fn rejects_bad_input() {
        assert!(parse_time("12").unwrap_err().contains("missing unit"));
        assert!(parse_time("1min").unwrap_err().contains("unknown unit"));
        assert!(parse_time("x1s").is_err());
    }

    #[test]
    fn arithmetic() {
        assert_eq!(Time::ms(1) + Time::us(5) - Time::us(5), Time::ms(1));
        assert!((Time::ms(250).as_secs_f64() - 0.25).abs() < 1e-12);
    }
}
