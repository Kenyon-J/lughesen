//! Drive profile: time segments; throttle and speed-hold rpm interpolate linearly to the next segment, everything
//! else steps. Unset fields carry over from the previous segment.
use crate::config::dur;
use anyhow::ensure;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum LoadSpec {
    Free,
    SpeedHold { rpm: f64 },
    Brake { nm: f64 },
    Vehicle { gear: f64 },
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Segment {
    pub at: String,
    #[serde(default)]
    pub throttle_deg: Option<f64>,
    #[serde(default)]
    pub load: Option<LoadSpec>,
    #[serde(default)]
    pub starter: Option<bool>,
    #[serde(default)]
    pub key: Option<bool>,
    #[serde(default)]
    pub expect_running: Option<bool>,
    /// Force the supply voltage (starting profiles); unset = the supply model.
    #[serde(default)]
    pub vbat: Option<f64>,
    /// Coolant temperature, °C (default 85).
    #[serde(default)]
    pub clt_c: Option<f64>,
    /// Intake air temperature, °C; unset = the engine file's calibration conditions (25 °C ambient).
    #[serde(default)]
    pub iat_c: Option<f64>,
    /// Accelerator pedal, % (default 0).
    #[serde(default)]
    pub pedal: Option<f64>,
    /// λ the ideal ECU fuels for from here on (unset: `[engine] ideal_lambda`); steps, as a fuelling step does.
    #[serde(default)]
    pub lambda: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub throttle_deg: f64,
    pub load: LoadSpec,
    pub starter: bool,
    pub key: bool,
    pub expect_running: bool,
    pub vbat: Option<f64>,
    pub clt_c: f64,
    pub iat_c: Option<f64>,
    pub pedal: f64,
    pub lambda: Option<f64>,
}

pub struct Profile {
    pts: Vec<(f64, State)>,
}

impl Profile {
    pub fn new(segs: &[Segment]) -> anyhow::Result<Profile> {
        let mut cur = State { throttle_deg: 0.0, load: LoadSpec::Free, starter: false, key: true, expect_running: false, vbat: None,
            clt_c: 85.0, iat_c: None, pedal: 0.0, lambda: None };
        let mut pts = Vec::new();
        let mut last = -1.0;
        for (k, s) in segs.iter().enumerate() {
            let t = dur(&s.at, &format!("profile[{k}].at"))?.as_secs_f64();
            ensure!(t > last, "profile[{k}].at: segments must be in increasing time order");
            last = t;
            if let Some(v) = s.throttle_deg { cur.throttle_deg = v; }
            if let Some(v) = s.load { cur.load = v; }
            if let Some(v) = s.starter { cur.starter = v; }
            if let Some(v) = s.key { cur.key = v; }
            if let Some(v) = s.expect_running { cur.expect_running = v; }
            if let Some(v) = s.vbat { cur.vbat = Some(v); }
            if let Some(v) = s.clt_c { cur.clt_c = v; }
            if let Some(v) = s.iat_c { cur.iat_c = Some(v); }
            if let Some(v) = s.pedal { cur.pedal = v; }
            if let Some(v) = s.lambda { cur.lambda = Some(v); }
            pts.push((t, cur));
        }
        if pts.is_empty() {
            pts.push((0.0, cur));
        }
        Ok(Profile { pts })
    }

    pub fn at(&self, t: f64) -> State {
        let i = self.pts.partition_point(|p| p.0 <= t);
        if i == 0 {
            return self.pts[0].1;
        }
        let (t0, s0) = self.pts[i - 1];
        let Some(&(t1, s1)) = self.pts.get(i) else { return s0 };
        let f = (t - t0) / (t1 - t0);
        let mut s = s0;
        s.throttle_deg = s0.throttle_deg + f * (s1.throttle_deg - s0.throttle_deg);
        s.clt_c = s0.clt_c + f * (s1.clt_c - s0.clt_c);
        s.pedal = s0.pedal + f * (s1.pedal - s0.pedal);
        if let (Some(a), Some(b)) = (s0.iat_c, s1.iat_c) {
            s.iat_c = Some(a + f * (b - a));
        }
        if let (Some(a), Some(b)) = (s0.vbat, s1.vbat) {
            s.vbat = Some(a + f * (b - a));
        }
        if let (LoadSpec::SpeedHold { rpm: a }, LoadSpec::SpeedHold { rpm: b }) = (s0.load, s1.load) {
            s.load = LoadSpec::SpeedHold { rpm: a + f * (b - a) };
        }
        s
    }

    /// Set every speed-hold rpm (used by sweeps).
    pub fn set_speed(segs: &mut [Segment], rpm: f64) {
        for s in segs {
            if let Some(LoadSpec::SpeedHold { rpm: r }) = &mut s.load {
                *r = rpm;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seg(at: &str, thr: Option<f64>, load: Option<LoadSpec>) -> Segment {
        Segment { at: at.into(), throttle_deg: thr, load, starter: None, key: None, expect_running: None, vbat: None,
            clt_c: None, iat_c: None, pedal: None, lambda: None }
    }

    #[test]
    fn interpolates_and_carries_over() {
        let p = Profile::new(&[
            seg("0s", Some(0.0), Some(LoadSpec::SpeedHold { rpm: 1000.0 })),
            seg("1s", Some(80.0), Some(LoadSpec::SpeedHold { rpm: 5000.0 })),
            seg("2s", None, Some(LoadSpec::Free)),
        ])
        .unwrap();
        let s = p.at(0.5);
        assert!((s.throttle_deg - 40.0).abs() < 1e-9);
        assert_eq!(s.load, LoadSpec::SpeedHold { rpm: 3000.0 });
        assert_eq!(p.at(3.0).throttle_deg, 80.0);
        assert_eq!(p.at(3.0).load, LoadSpec::Free);
        assert!(Profile::new(&[seg("1s", None, None), seg("1s", None, None)]).is_err());
    }

    #[test]
    fn lambda_steps_and_carries_over() {
        let p = Profile::new(&[seg("0s", None, None), Segment { lambda: Some(0.9), ..seg("1s", None, None) }, seg("2s", Some(10.0), None)])
            .unwrap();
        assert_eq!(p.at(0.9).lambda, None);
        assert_eq!(p.at(1.0).lambda, Some(0.9));
        assert_eq!(p.at(2.5).lambda, Some(0.9));
    }
}
