//! Trigger wheels as edge lists in engine-cycle degrees (0 = cylinder 1 compression TDC). Crank patterns are
//! defined over 360° and repeat; cam patterns over 720°. Published patterns are facts read from rusEFI's trigger
//! definitions and the Speeduino wiki (no code).
use crate::{bus::{Bus, SignalId}, time::Time};
use anyhow::{bail, ensure};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PatternSpec {
    MissingTooth { teeth: u32, missing: u32, first_tooth_deg: f64 },
    Gm24x,
    MazdaNbCrank,
    Single { angle_deg: f64, width_deg: f64 },
    GmLs1x,
    MazdaNbCam,
    Explicit { cycle_deg: f64, offset_deg: f64, rise: Vec<f64>, fall: Vec<f64> },
}

/// GM 24x rising edges (5° short-tooth variant) in rusEFI's frame; falls every 15°; TDC #1 at +50° in that frame.
const GM24X_RISE: [f64; 24] = [10.0, 20.0, 35.0, 50.0, 65.0, 80.0, 100.0, 110.0, 125.0, 140.0, 160.0, 175.0, 185.0,
    200.0, 220.0, 235.0, 250.0, 260.0, 280.0, 290.0, 310.0, 325.0, 340.0, 355.0];

impl PatternSpec {
    pub fn is_crank(&self) -> bool {
        matches!(self, PatternSpec::MissingTooth { .. } | PatternSpec::Gm24x | PatternSpec::MazdaNbCrank)
            || matches!(self, PatternSpec::Explicit { cycle_deg, .. } if *cycle_deg == 360.0)
    }

    fn raw(&self) -> anyhow::Result<(f64, f64, Vec<f64>, Vec<f64>)> {
        Ok(match self {
            PatternSpec::MissingTooth { teeth, missing, first_tooth_deg } => {
                ensure!(*teeth >= 2 && missing < teeth, "missing_tooth: need teeth >= 2 and missing < teeth");
                let p = 360.0 / *teeth as f64;
                let rise: Vec<f64> = (0..teeth - missing).map(|k| k as f64 * p).collect();
                let fall = rise.iter().map(|r| r + p / 2.0).collect();
                (360.0, *first_tooth_deg, rise, fall)
            }
            PatternSpec::Gm24x => (360.0, -50.0, GM24X_RISE.to_vec(), (1..=24).map(|i| i as f64 * 15.0).collect()),
            PatternSpec::MazdaNbCrank => (360.0, -715.0, vec![110.0, 180.0, 290.0, 360.0], vec![106.0, 176.0, 286.0, 356.0]),
            PatternSpec::Single { angle_deg, width_deg } => (720.0, *angle_deg, vec![0.0], vec![*width_deg]),
            PatternSpec::GmLs1x => (720.0, 0.0, vec![0.0], vec![360.0]),
            PatternSpec::MazdaNbCam => (720.0, -715.0, vec![360.0, 679.0, 720.0], vec![325.0, 641.0, 700.0]),
            PatternSpec::Explicit { cycle_deg, offset_deg, rise, fall } => {
                ensure!(*cycle_deg == 360.0 || *cycle_deg == 720.0, "explicit: cycle_deg must be 360 or 720");
                (*cycle_deg, *offset_deg, rise.clone(), fall.clone())
            }
        })
    }

    /// Edges over one 720° cycle: (angle in [0, 720), level), sorted.
    pub fn edges(&self) -> anyhow::Result<Vec<(f64, f64)>> {
        let (cycle, off, rise, fall) = self.raw()?;
        ensure!(rise.len() == fall.len() && !rise.is_empty(), "pattern needs as many rising as falling edges");
        let reps = if cycle == 360.0 { 2 } else { 1 };
        let mut e = Vec::new();
        for r in 0..reps {
            for (&a, lv) in rise.iter().map(|a| (a, 1.0)).chain(fall.iter().map(|a| (a, 0.0))) {
                e.push(((a + off + r as f64 * 360.0).rem_euclid(720.0), lv));
            }
        }
        e.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        for w in e.windows(2) {
            if (w[1].0 - w[0].0).abs() < 1e-9 {
                bail!("pattern has two edges at {:.3}°", w[0].0);
            }
        }
        Ok(e)
    }
}

/// VR crank sensor and its MAX9926-class conditioner, resolved for a run.
#[derive(Clone, Copy, Debug)]
pub struct VrParams {
    /// Peak volts per rpm (ordinary tooth).
    pub k_v_per_rpm: f64,
    /// Amplitude gain on the tooth after the gap.
    pub gap_gain: f64,
    /// Time constant of sensor inductance and input filter (s): phase lag atan(2π f τ).
    pub tau_s: f64,
    /// Minimum arming threshold (V).
    pub min_thresh_v: f64,
    /// Arming threshold as a fraction of the previous peak.
    pub peak_frac: f64,
    /// No tooth for this long drops the threshold to the minimum (s).
    pub watchdog_s: f64,
    /// Sensor wired with reversed polarity.
    pub reversed: bool,
}

/// VR sensor component file: sensor output and conditioner, each a range.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct VrSpec {
    pub name: String,
    pub k_mv_per_rpm: crate::range::Range,
    pub gap_gain: crate::range::Range,
    pub tau_us: crate::range::Range,
    pub min_thresh_mv: crate::range::Range,
    pub peak_frac: f64,
    pub watchdog_ms: crate::range::Range,
    pub source: String,
}

impl VrSpec {
    pub fn resolve(&self, mode: crate::boardfile::CornerMode, rng: &mut rand_chacha::ChaCha8Rng, reversed: bool) -> VrParams {
        VrParams {
            k_v_per_rpm: self.k_mv_per_rpm.pick(mode, rng) * 1e-3,
            gap_gain: self.gap_gain.pick(mode, rng),
            tau_s: self.tau_us.pick(mode, rng) * 1e-6,
            min_thresh_v: self.min_thresh_mv.pick(mode, rng) * 1e-3,
            peak_frac: self.peak_frac,
            watchdog_s: self.watchdog_ms.pick(mode, rng) * 1e-3,
            reversed,
        }
    }
}

/// One sensor's edges at fixed angles.
struct Fixed {
    sig: SignalId,
    edges: Vec<(f64, f64)>,
    idx: usize,
    cycle: i64,
}

impl Fixed {
    fn new(sig: SignalId, edges: Vec<(f64, f64)>, start_deg: f64, bus: &mut Bus) -> Fixed {
        let a0 = start_deg.rem_euclid(720.0);
        if let Some(&(_, lv)) = edges.iter().rfind(|e| e.0 <= a0).or(edges.last()) {
            bus.init(sig, lv);
        }
        let mut cycle = start_deg.div_euclid(720.0) as i64;
        let idx = match edges.iter().position(|e| e.0 > a0) {
            Some(i) => i,
            None => {
                cycle += 1;
                0
            }
        };
        Fixed { sig, edges, idx, cycle }
    }

    fn next(&self) -> f64 { self.cycle as f64 * 720.0 + self.edges[self.idx].0 }

    fn fire(&mut self, t: Time, bus: &mut Bus) {
        bus.set(t, self.sig, self.edges[self.idx].1);
        self.idx += 1;
        if self.idx == self.edges.len() {
            self.idx = 0;
            self.cycle += 1;
        }
    }
}

/// VR crank: per tooth, the conditioner's output edges from the speed when the previous tooth passed. A tooth below
/// the arming threshold gives no edges; a marker (no level) at its middle re-evaluates the next tooth.
struct Vr {
    sig: SignalId,
    /// Tooth start angles over 720° and whether the tooth follows the gap.
    teeth: Vec<(f64, bool)>,
    pitch: f64,
    teeth_per_rev: f64,
    p: VrParams,
    tooth: usize,
    cycle: i64,
    pending: std::collections::VecDeque<(f64, Option<f64>)>,
    prev_peak: f64,
    last_detect_s: f64,
}

impl Vr {
    fn generate(&mut self, rpm: f64, t_s: f64) {
        let (base, gap) = self.teeth[self.tooth];
        let base = self.cycle as f64 * 720.0 + base;
        self.tooth += 1;
        if self.tooth == self.teeth.len() {
            self.tooth = 0;
            self.cycle += 1;
        }
        if t_s - self.last_detect_s > self.p.watchdog_s {
            self.prev_peak = 0.0;
        }
        let amp = self.p.k_v_per_rpm * rpm.abs() * if gap { self.p.gap_gain } else { 1.0 };
        let thr = self.p.min_thresh_v.max(self.p.peak_frac * self.prev_peak);
        self.prev_peak = amp;
        if amp <= thr {
            self.pending.push_back((base + self.pitch / 2.0, None));
            return;
        }
        let f = rpm.abs() / 60.0 * self.teeth_per_rev;
        let lag = (2.0 * std::f64::consts::PI * f * self.p.tau_s).atan() / (2.0 * std::f64::consts::PI) * self.pitch;
        let (half, zero) = if self.p.reversed { (self.pitch / 2.0, self.pitch) } else { (0.0, self.pitch / 2.0) };
        let arm = (thr / amp).asin() / (2.0 * std::f64::consts::PI) * self.pitch;
        self.pending.push_back((base + half + arm + lag, Some(1.0)));
        self.pending.push_back((base + zero + lag, Some(0.0)));
        self.last_detect_s = t_s;
    }
}

enum Stream {
    Fixed(Fixed),
    Vr(Vr),
}

impl Stream {
    fn next(&self) -> f64 {
        match self {
            Stream::Fixed(f) => f.next(),
            Stream::Vr(v) => v.pending.front().map(|e| e.0).unwrap_or(f64::INFINITY),
        }
    }
}

/// Runtime wheel: crank and cam edges, fired as the solved crank angle passes them.
pub struct Wheel {
    streams: Vec<Stream>,
}

impl Wheel {
    pub fn new(crank: &PatternSpec, cam: &PatternSpec, bus: &mut Bus, crank_net: &str, cam_net: &str, start_deg: f64) -> anyhow::Result<Wheel> {
        Self::with_vr(crank, cam, bus, crank_net, cam_net, start_deg, None)
    }

    pub fn with_vr(crank: &PatternSpec, cam: &PatternSpec, bus: &mut Bus, crank_net: &str, cam_net: &str, start_deg: f64,
        vr: Option<VrParams>) -> anyhow::Result<Wheel> {
        ensure!(crank.is_crank(), "trigger.crank must be a crank (360°) pattern");
        let (cs, ms) = (bus.signal(&format!("sensor.{crank_net}")), bus.signal(&format!("sensor.{cam_net}")));
        let crank_stream = match vr {
            None => Stream::Fixed(Fixed::new(cs, crank.edges()?, start_deg, bus)),
            Some(p) => {
                let PatternSpec::MissingTooth { teeth, .. } = crank else {
                    bail!("a VR crank sensor needs a missing-tooth crank wheel");
                };
                let pitch = 360.0 / *teeth as f64;
                let rises: Vec<f64> = crank.edges()?.into_iter().filter(|e| e.1 == 1.0).map(|e| e.0).collect();
                let n = rises.len();
                let teeth_list: Vec<(f64, bool)> = (0..n)
                    .map(|i| {
                        let prev = rises[(i + n - 1) % n];
                        (rises[i], (rises[i] - prev).rem_euclid(720.0) > 1.5 * pitch)
                    })
                    .collect();
                bus.init(cs, 0.0);
                let a0 = start_deg.rem_euclid(720.0);
                let mut cycle = start_deg.div_euclid(720.0) as i64;
                let tooth = match teeth_list.iter().position(|e| e.0 > a0) {
                    Some(i) => i,
                    None => {
                        cycle += 1;
                        0
                    }
                };
                let mut v = Vr { sig: cs, teeth: teeth_list, pitch, teeth_per_rev: *teeth as f64, p, tooth, cycle,
                    pending: Default::default(), prev_peak: 0.0, last_detect_s: 0.0 };
                v.generate(0.0, 0.0);
                Stream::Vr(v)
            }
        };
        let cam_stream = Stream::Fixed(Fixed::new(ms, cam.edges()?, start_deg, bus));
        Ok(Wheel { streams: vec![crank_stream, cam_stream] })
    }

    /// Unwrapped angle of the next edge (or VR re-evaluation).
    pub fn next_angle(&self) -> f64 {
        self.streams.iter().map(Stream::next).fold(f64::INFINITY, f64::min)
    }

    /// Fire the next edge; `rpm` is the instantaneous engine speed (VR amplitude and lag).
    pub fn fire(&mut self, t: Time, bus: &mut Bus, rpm: f64) {
        let k = (0..self.streams.len())
            .min_by(|&a, &b| self.streams[a].next().partial_cmp(&self.streams[b].next()).unwrap())
            .unwrap();
        match &mut self.streams[k] {
            Stream::Fixed(f) => f.fire(t, bus),
            Stream::Vr(v) => {
                if let Some((_, Some(lv))) = v.pending.pop_front() {
                    bus.set(t, v.sig, lv);
                }
                if v.pending.is_empty() {
                    v.generate(rpm, t.as_secs_f64());
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rises(p: &PatternSpec) -> Vec<f64> {
        p.edges().unwrap().into_iter().filter(|e| e.1 == 1.0).map(|e| e.0).collect()
    }

    #[test]
    fn missing_tooth_counts_and_gap() {
        let p = PatternSpec::MissingTooth { teeth: 36, missing: 1, first_tooth_deg: 270.0 };
        let r = rises(&p);
        assert_eq!(r.len(), 70);
        assert!(r.contains(&270.0) && r.contains(&630.0));
        let gaps: Vec<f64> = r.windows(2).map(|w| w[1] - w[0]).collect();
        assert_eq!(gaps.iter().filter(|g| (**g - 20.0).abs() < 1e-9).count(), 2);
    }

    #[test]
    fn gm24x_has_24_rises_and_48_edges_per_rev() {
        let e = PatternSpec::Gm24x.edges().unwrap();
        assert_eq!(e.len(), 96);
        assert_eq!(rises(&PatternSpec::Gm24x).len(), 48);
        let falls: Vec<f64> = e.iter().filter(|x| x.1 == 0.0).map(|x| x.0).collect();
        assert!(falls.windows(2).all(|w| (w[1] - w[0] - 15.0).abs() < 1e-9));
    }

    #[test]
    fn mazda_nb_gaps_and_cam_windows() {
        let r = rises(&PatternSpec::MazdaNbCrank);
        assert_eq!(r.len(), 8);
        let gaps: Vec<f64> = r.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(gaps.iter().all(|g| (g - 70.0).abs() < 1e-9 || (g - 110.0).abs() < 1e-9), "{gaps:?}");
        assert_eq!(rises(&PatternSpec::MazdaNbCam).len(), 3);
    }

    #[test]
    fn wheel_starts_after_start_angle_and_wraps() {
        let mut bus = Bus::new();
        let mut w = Wheel::new(&PatternSpec::MissingTooth { teeth: 36, missing: 1, first_tooth_deg: 0.0 },
            &PatternSpec::Single { angle_deg: 600.0, width_deg: 5.0 }, &mut bus, "TRIG_CRANK", "TRIG_CAM1", 715.0).unwrap();
        assert_eq!(w.next_angle(), 720.0);
        w.fire(Time::ZERO, &mut bus, 1000.0);
        assert_eq!(w.next_angle(), 725.0);
    }

    fn vr() -> VrParams {
        VrParams { k_v_per_rpm: 2.5e-3, gap_gain: 2.0, tau_s: 30e-6, min_thresh_v: 0.015, peak_frac: 0.33,
            watchdog_s: 0.085, reversed: false }
    }

    /// Fire a VR wheel at constant speed for 720°; return (angle, level) of crank edges.
    fn vr_edges(p: VrParams, rpm: f64) -> Vec<(f64, f64)> {
        let mut bus = Bus::new();
        let mut w = Wheel::with_vr(&PatternSpec::MissingTooth { teeth: 36, missing: 1, first_tooth_deg: 0.0 },
            &PatternSpec::Single { angle_deg: 600.0, width_deg: 5.0 }, &mut bus, "TRIG_CRANK", "TRIG_CAM1", 1.0, Some(p)).unwrap();
        let sig = bus.lookup("sensor.TRIG_CRANK").unwrap();
        let mut out = Vec::new();
        let ps_per_deg = 1e12 / (rpm * 6.0);
        // settle the threshold over one cycle, then record one
        while w.next_angle() < 2.0 * 720.0 + 1.0 {
            let a = w.next_angle();
            let before = bus.get(sig);
            w.fire(Time((a * ps_per_deg) as i64), &mut bus, rpm);
            if a >= 721.0 && bus.get(sig) != before {
                out.push((a - 720.0, bus.get(sig)));
            }
        }
        out
    }

    #[test]
    fn vr_lag_grows_with_speed_and_falls_sit_at_the_zero_crossing() {
        let pitch = 10.0;
        for rpm in [600.0, 6000.0] {
            let e = vr_edges(vr(), rpm);
            assert_eq!(e.iter().filter(|x| x.1 == 0.0).count(), 70, "{rpm}");
            let f = rpm / 60.0 * 36.0;
            let lag = (2.0 * std::f64::consts::PI * f * 30e-6).atan() / (2.0 * std::f64::consts::PI) * pitch;
            let fall = e.iter().find(|x| x.1 == 0.0 && x.0 > 10.0 && x.0 < 20.0).unwrap().0;
            assert!((fall - (15.0 + lag)).abs() < 1e-9, "{rpm}: {fall} vs {}", 15.0 + lag);
        }
        let fall = |e: Vec<(f64, f64)>| e.iter().find(|x| x.1 == 0.0 && x.0 > 10.0).unwrap().0;
        let (lo, hi) = (fall(vr_edges(vr(), 600.0)), fall(vr_edges(vr(), 6000.0)));
        assert!(hi > lo + 0.5, "{lo} {hi}");
    }

    #[test]
    fn vr_loses_teeth_below_the_minimum_threshold_and_reversal_moves_half_a_tooth() {
        // 2.5 mV/rpm: 15 mV minimum threshold at 6 rpm; with a weak sensor (0.2 mV/rpm) at 60 rpm (12 mV) all teeth go
        let weak = VrParams { k_v_per_rpm: 0.2e-3, gap_gain: 1.0, ..vr() };
        assert!(vr_edges(weak, 60.0).is_empty());
        // ... but the tooth after the gap (gain 2, 24 mV) still arms at 60 rpm
        let gap_only = vr_edges(VrParams { gap_gain: 2.0, ..weak }, 60.0);
        assert_eq!(gap_only.len(), 4, "{gap_only:?}");
        let n = vr_edges(vr(), 3000.0);
        let r = vr_edges(VrParams { reversed: true, ..vr() }, 3000.0);
        let fall = |e: &[(f64, f64)]| e.iter().find(|x| x.1 == 0.0 && x.0 > 12.0).unwrap().0;
        assert!((fall(&r) - fall(&n) - 5.0).abs() < 1e-9);
    }
}
