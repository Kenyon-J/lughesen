//! The board's knock inputs as the firmware's buffered ADC capture sees them. A capture is armed by the firmware and
//! synthesised when it completes, only for the windows asked for: block acceleration (background vibration, valve
//! closings, cylinder ringing from the plant) → piezo sensor → AC coupling → inverting op-amp stage (gain, low-pass,
//! closed-loop bandwidth, slew, output swing) → RC → ADC (offset, noise, 12 bits). The chain runs at four times the
//! capture rate on an absolute time grid with a 0.3 ms pre-roll (5.6 τ of the sensor's 3 kHz high-pass); every noise value is a hash of (seed, channel, grid
//! index), so a capture is a pure function of its window.
use crate::{analog::splitmix, boardfile::{CornerMode, KnockFe}, engine::knock::{VibKind, Vibration, MODES}, model::Plant, range::Range, time::Time};
use lughesen_hal::{AnalogId, KnockError, KnockWindow, KNOCK_MAX_SAMPLES, KNOCK_RATE_HZ};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

const OVERSAMPLE: usize = 4;
const PRE_ROLL_S: f64 = 0.3e-3;
/// Background vibration band (one-pole high- and low-pass), Hz.
const BG_BAND: (f64, f64) = (1000.0, 20_000.0);

/// Sensor component file (`components/sensors/knock_*.toml`).
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct KnockSensorSpec {
    pub name: String,
    pub mv_per_g: Range,
    /// Lower limit of the flat band, modelled as a first-order high-pass.
    pub f_low_hz: Range,
    pub source: String,
}

impl KnockSensorSpec {
    pub fn load(path: &std::path::Path) -> anyhow::Result<Self> {
        use anyhow::Context;
        let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
        toml::from_str(&text).with_context(|| format!("{}: invalid knock sensor file", path.display()))
    }
    pub fn resolve(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> KnockSensor {
        KnockSensor { v_per_g: self.mv_per_g.pick(mode, rng) * 1e-3, f_low_hz: self.f_low_hz.pick(mode, rng) }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct KnockSensor {
    pub v_per_g: f64,
    pub f_low_hz: f64,
}

/// One knock channel to build.
pub struct KnockChannelSpec {
    pub fe: KnockFe,
    pub sensor: KnockSensor,
    /// Cylinder numbers the sensor sits next to (coupling 1.0; the others couple at the plant's `coupling_other`).
    pub cylinders: Vec<u8>,
}

#[derive(Clone, Copy, Debug)]
struct Capture {
    start: Time,
    samples: u16,
    rate_hz: u32,
    end: Time,
}

struct Chan {
    id: AnalogId,
    spec: Option<KnockChannelSpec>,
    pending: Option<Capture>,
    buf: Vec<u16>,
}

/// One-pole low-pass with exact discretisation: y += (1 − e^(−h/τ)) (x − y).
#[derive(Clone, Copy, Default)]
struct Lp {
    k: f64,
    y: f64,
}

impl Lp {
    fn new(tau: f64, h: f64) -> Lp { Lp { k: if tau <= 0.0 { 1.0 } else { 1.0 - (-h / tau).exp() }, y: 0.0 } }
    fn hz(f: f64, h: f64) -> Lp { Lp::new(1.0 / (2.0 * PI * f), h) }
    #[inline]
    fn step(&mut self, x: f64) -> f64 {
        self.y += self.k * (x - self.y);
        self.y
    }
}

/// The analog chain from sensor output volts to the ADC pin.
struct Chain {
    sensor_hp: Lp,
    couple_hp: Lp,
    stage_lp: Lp,
    gbw: Lp,
    out_rc: Lp,
    gain: f64,
    bias: f64,
    lo: f64,
    hi: f64,
    slew_step: f64,
    v: f64,
}

impl Chain {
    fn new(fe: &KnockFe, f_low_hz: f64, vref: f64, h: f64) -> Chain {
        let gain = fe.r_f / fe.r_in;
        let bias = vref / 2.0;
        let mut c = Chain {
            sensor_hp: Lp::hz(f_low_hz, h),
            couple_hp: Lp::new(fe.r_bias * fe.c_couple, h),
            stage_lp: Lp::new(fe.r_f * fe.c_f, h),
            gbw: Lp::new((1.0 + gain) / (2.0 * PI * fe.gbw_hz), h),
            out_rc: Lp::new(fe.r_out * fe.c_out, h),
            gain,
            bias,
            lo: fe.swing_v,
            hi: vref - fe.swing_v,
            slew_step: fe.slew_v_per_s * h,
            v: bias,
        };
        c.gbw.y = bias;
        c.out_rc.y = bias;
        c
    }

    /// Sensor output volts in, pin volts out.
    #[inline]
    fn step(&mut self, x: f64) -> f64 {
        let x = x - self.sensor_hp.step(x);
        let x = x - self.couple_hp.step(x);
        let target = self.bias - self.gain * self.stage_lp.step(x);
        let want = self.gbw.step(target);
        self.v += (want - self.v).clamp(-self.slew_step, self.slew_step);
        self.v = self.v.clamp(self.lo, self.hi);
        self.out_rc.step(self.v)
    }
}

/// Approximately Gaussian (Irwin–Hall of four 16-bit uniforms), unit variance, from one hash.
#[inline]
fn gauss_hash(z: u64) -> f64 {
    let h = splitmix(z);
    let s = (h & 0xffff) + ((h >> 16) & 0xffff) + ((h >> 32) & 0xffff) + (h >> 48);
    (s as f64 / 65_535.0 - 2.0) * 3f64.sqrt()
}

/// rms of the background generator per unit white-noise variance at step `h` (the filters' noise gain).
fn bg_norm(h: f64) -> f64 {
    let (mut hp, mut lp) = (Lp::hz(BG_BAND.0, h), Lp::hz(BG_BAND.1, h));
    let n = 40_000;
    let mut s2 = 0.0;
    for i in 0..n + 2000 {
        let x = gauss_hash(0x5eed ^ (i as u64).wrapping_mul(0x9e37_79b9));
        let y = lp.step(x - hp.step(x));
        if i >= 2000 {
            s2 += y * y;
        }
    }
    (s2 / n as f64).sqrt()
}

#[derive(Default)]
pub struct KnockBank {
    chans: Vec<Chan>,
    by_id: Vec<Option<usize>>,
    vref: f64,
    seed: u64,
    norm: Vec<(i64, f64)>,
    log: Option<KnockLog>,
}

struct KnockLog {
    w: std::io::BufWriter<std::fs::File>,
    left: usize,
    err: Option<std::io::Error>,
}

impl KnockBank {
    /// Channels without a synthesis spec complete with mid-scale samples (used by the HAL tests).
    pub fn new(ids: &[AnalogId]) -> KnockBank {
        Self::build(ids.iter().map(|&id| (id, None)).collect(), 3.3, 0)
    }

    pub fn with_channels(specs: Vec<KnockChannelSpec>, vref: f64, seed: u64) -> KnockBank {
        Self::build(specs.into_iter().map(|s| (AnalogId(s.fe.id as u8), Some(s))).collect(), vref, seed)
    }

    fn build(chans: Vec<(AnalogId, Option<KnockChannelSpec>)>, vref: f64, seed: u64) -> KnockBank {
        let mut by_id = vec![None; lughesen_board::analog::ALL.len()];
        let chans = chans
            .into_iter()
            .enumerate()
            .map(|(k, (id, spec))| {
                by_id[id.0 as usize] = Some(k);
                Chan { id, spec, pending: None, buf: Vec::new() }
            })
            .collect();
        KnockBank { chans, by_id, vref, seed, norm: Vec::new(), log: None }
    }

    pub fn is_empty(&self) -> bool { self.chans.is_empty() }

    /// Write the first `n` captures to `knock.csv` at `path`.
    pub fn record(&mut self, path: &std::path::Path, n: usize) -> anyhow::Result<()> {
        use std::io::Write;
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        writeln!(w, "channel,start_s,rate_hz,samples,events,counts")?;
        self.log = Some(KnockLog { w, left: n, err: None });
        Ok(())
    }

    pub fn finish(&mut self) -> anyhow::Result<()> {
        use std::io::Write;
        if let Some(l) = &mut self.log {
            if let Some(e) = l.err.take() {
                return Err(e.into());
            }
            l.w.flush()?;
        }
        Ok(())
    }

    fn chan(&self, ch: AnalogId) -> Option<usize> { self.by_id.get(ch.0 as usize).copied().flatten() }

    /// Check a request apart from its start time; returns the channel index.
    pub fn check(&self, w: &KnockWindow) -> Result<usize, KnockError> {
        let k = self.chan(w.ch).ok_or(KnockError::NotKnockChannel)?;
        if self.chans[k].pending.is_some() {
            return Err(KnockError::Busy);
        }
        if w.samples == 0 || w.samples > KNOCK_MAX_SAMPLES {
            return Err(KnockError::TooLong);
        }
        if !(KNOCK_RATE_HZ.0..=KNOCK_RATE_HZ.1).contains(&w.rate_hz) {
            return Err(KnockError::BadRate);
        }
        Ok(k)
    }

    /// Arm a capture whose first conversion is at `start` (already checked to be not in the past).
    pub fn start(&mut self, w: &KnockWindow, start: Time) -> Result<(), KnockError> {
        let k = self.check(w)?;
        let c = &mut self.chans[k];
        // the DMA transfer completes after the last conversion: one sample period after it starts
        let end = start + Time(w.samples as i64 * 1_000_000_000_000 / w.rate_hz as i64);
        c.pending = Some(Capture { start, samples: w.samples, rate_hz: w.rate_hz, end });
        Ok(())
    }

    /// Earliest end of a running capture.
    pub fn next_done(&self) -> Option<Time> { self.chans.iter().filter_map(|c| c.pending.map(|p| p.end)).min() }

    /// Complete every capture ending at or before `t`; returns their channels.
    pub fn complete(&mut self, t: Time, plant: &dyn Plant) -> Vec<AnalogId> {
        let mut done = Vec::new();
        for k in 0..self.chans.len() {
            let Some(p) = self.chans[k].pending.filter(|p| p.end <= t) else { continue };
            self.chans[k].pending = None;
            let mut buf = std::mem::take(&mut self.chans[k].buf);
            buf.clear();
            if self.chans[k].spec.is_some() {
                self.synth(k, &p, plant.vibration(), &mut buf);
            } else {
                buf.resize(p.samples as usize, 2048);
            }
            self.log_capture(k, &p, plant.vibration(), &buf);
            self.chans[k].buf = buf;
            done.push(self.chans[k].id);
        }
        done
    }

    fn norm_for(&mut self, h_ps: i64) -> f64 {
        if let Some(&(_, n)) = self.norm.iter().find(|(h, _)| *h == h_ps) {
            return n;
        }
        let n = bg_norm(h_ps as f64 * 1e-12);
        self.norm.push((h_ps, n));
        n
    }

    fn synth(&mut self, k: usize, p: &Capture, vib: Option<Vibration>, out: &mut Vec<u16>) {
        let h_ps = 1_000_000_000_000 / (p.rate_hz as i64 * OVERSAMPLE as i64);
        let h = h_ps as f64 * 1e-12;
        let norm = self.norm_for(h_ps);
        let spec = self.chans[k].spec.as_ref().unwrap();
        let (fe, sensor) = (&spec.fe, spec.sensor);
        let pre = (PRE_ROLL_S / h).ceil() as usize;
        let n = pre + p.samples as usize * OVERSAMPLE;
        let t0_ps = p.start.0 - pre as i64 * h_ps;
        let t0 = t0_ps as f64 * 1e-12;
        let mut acc = vec![0.0f64; n];
        let ch_key = self.seed ^ ((fe.id as u64) << 56);
        if let Some(v) = &vib {
            let bg = v.background_g_rms / norm;
            if bg > 0.0 {
                let (mut hp, mut lp) = (Lp::hz(BG_BAND.0, h), Lp::hz(BG_BAND.1, h));
                let base = t0_ps.div_euclid(h_ps);
                // the band filters start at their zero-mean state; the pre-roll covers their transient
                for (j, a) in acc.iter_mut().enumerate() {
                    let x = gauss_hash(ch_key ^ ((base + j as i64) as u64).wrapping_mul(0x9e37_79b9));
                    *a = bg * lp.step(x - hp.step(x));
                }
            }
            let t_end = t0 + n as f64 * h;
            for e in v.events.iter().filter(|e| e.t < t_end) {
                let coupling = if spec.cylinders.contains(&e.cyl) { 1.0 } else { v.coupling_other };
                match e.kind {
                    VibKind::Knock { mapo_bar, f_hz, tau_s } => {
                        for (rho, w) in MODES {
                            let amp = mapo_bar * v.g_per_bar * w * coupling;
                            let ratio = rho / MODES[0].0;
                            ring(&mut acc, t0, h, e.t, amp, tau_s, |dt| {
                                let x = (dt / crate::engine::knock::F_STEP_S).clamp(0.0, 3.999);
                                let i = x as usize;
                                ratio * (f_hz[i] + (x - i as f64) * (f_hz[i + 1] - f_hz[i]))
                            });
                        }
                    }
                    VibKind::Valve { g, f_hz, tau_s } => ring(&mut acc, t0, h, e.t, g * coupling, tau_s, |_| f_hz),
                }
            }
        }
        let mut chain = Chain::new(fe, sensor.f_low_hz, self.vref, h);
        let base = p.start.0.div_euclid(h_ps) as u64;
        out.reserve(p.samples as usize);
        for (j, a) in acc.iter().enumerate() {
            let pin = chain.step(a * sensor.v_per_g);
            if j >= pre && (j - pre).is_multiple_of(OVERSAMPLE) {
                let s = (j - pre) as u64;
                let v = pin + fe.offset_v + fe.noise_v * gauss_hash(ch_key ^ 0xadc0_0000_0000 ^ (base + s));
                out.push((v / self.vref * 4095.0).round().clamp(0.0, 4095.0) as u16);
            }
        }
    }

    fn log_capture(&mut self, k: usize, p: &Capture, vib: Option<Vibration>, buf: &[u16]) {
        use std::io::Write;
        let Some(l) = &mut self.log else { return };
        if l.left == 0 || l.err.is_some() {
            return;
        }
        l.left -= 1;
        let (t0, t1) = (p.start.as_secs_f64(), p.end.as_secs_f64());
        let events: Vec<String> = vib
            .iter()
            .flat_map(|v| v.events.iter())
            .filter(|e| e.t >= t0 - 2e-3 && e.t < t1)
            .map(|e| match e.kind {
                VibKind::Knock { mapo_bar, f_hz, .. } => format!("{:.6}:cyl{}:knock:{mapo_bar:.3}bar:{:.0}Hz", e.t, e.cyl, f_hz[0]),
                VibKind::Valve { g, f_hz, .. } => format!("{:.6}:cyl{}:valve:{g:.2}g:{f_hz:.0}Hz", e.t, e.cyl),
            })
            .collect();
        let counts: Vec<String> = buf.iter().map(|c| c.to_string()).collect();
        let r = writeln!(l.w, "{},{:.7},{},{},{},{}", lughesen_board::analog::ALL[self.chans[k].id.0 as usize].name, t0, p.rate_hz,
            p.samples, events.join(" "), counts.join(" "));
        if let Err(e) = r {
            l.err = Some(e);
        }
    }

    pub fn samples(&self, ch: AnalogId) -> &[u16] {
        match self.chan(ch) {
            Some(k) => &self.chans[k].buf,
            None => &[],
        }
    }
}

/// Add a decaying sine `amp · e^(−dt/τ) · sin(2π ∫f)` starting at `te` to `acc` (grid from `t0`, step `h`), by a
/// phasor recurrence; the frequency is re-read every 32 samples.
fn ring(acc: &mut [f64], t0: f64, h: f64, te: f64, amp: f64, tau: f64, f_at: impl Fn(f64) -> f64) {
    if amp == 0.0 || tau <= 0.0 {
        return;
    }
    // rung out (e^-6, 0.25 %) before the window: nothing to add
    let end = te + 6.0 * tau;
    if end <= t0 {
        return;
    }
    let j0 = ((te - t0) / h).ceil().max(0.0) as usize;
    let j_end = (((end - t0) / h).ceil().max(0.0) as usize).min(acc.len());
    if j0 >= j_end {
        return;
    }
    let decay = (-h / tau).exp();
    // phase and amplitude at the first grid point (an event before the window has already rung for dt0)
    let dt0 = t0 + j0 as f64 * h - te;
    let mut phase = 2.0 * PI * f_at(0.0) * dt0;
    let mut mag = amp * (-dt0 / tau).exp();
    let mut j = j0;
    while j < j_end {
        let dt = t0 + j as f64 * h - te;
        let w = 2.0 * PI * f_at(dt) * h;
        let (s, c) = w.sin_cos();
        let (mut zr, mut zi) = (mag * phase.cos(), mag * phase.sin());
        let (rr, ri) = (decay * c, decay * s);
        let stop = (j + 32).min(j_end);
        for a in &mut acc[j..stop] {
            *a += zi;
            (zr, zi) = (zr * rr - zi * ri, zr * ri + zi * rr);
        }
        let n = (stop - j) as f64;
        phase += w * n;
        mag *= decay.powf(n);
        j = stop;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, GENERIC};
    use crate::engine::knock::VibEvent;
    use rand_chacha::rand_core::SeedableRng;

    fn fe() -> KnockFe {
        let b = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        b.knock[0].clone()
    }

    /// Settled pin amplitude, minimum and maximum for a sensor-output sine of `f` Hz, `a` V peak.
    fn pin_amp(fe: &KnockFe, f_low: f64, f: f64, a: f64) -> (f64, f64, f64) {
        let h = 1.0 / 800_000.0;
        let mut c = Chain::new(fe, f_low, 3.3, h);
        let n = (0.02 / h) as usize;
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for j in 0..n {
            let y = c.step(a * (2.0 * PI * f * j as f64 * h).sin());
            if j > n / 2 {
                lo = lo.min(y);
                hi = hi.max(y);
            }
        }
        ((hi - lo) / 2.0, lo, hi)
    }

    #[test]
    fn low_pass_corner_reads_minus_3_db() {
        let fe = fe();
        let fc = 1.0 / (2.0 * PI * fe.r_f * fe.c_f);
        // sensor high-pass off (1 Hz) so the stage alone is measured; reference at 1 kHz
        let (a_ref, ..) = pin_amp(&fe, 1.0, 1000.0, 0.1);
        let (a_c, ..) = pin_amp(&fe, 1.0, fc, 0.1);
        let db = 20.0 * (a_c / a_ref).log10();
        assert!((db + 3.0).abs() < 0.5, "{db:.2} dB at {fc:.0} Hz");
    }

    #[test]
    fn large_signal_clips_at_the_swing() {
        let fe = fe();
        let (_, lo, hi) = pin_amp(&fe, 1.0, 2000.0, 3.0);
        assert!((lo - fe.swing_v).abs() < 0.01 && (hi - (3.3 - fe.swing_v)).abs() < 0.01, "{lo} {hi}");
    }

    #[test]
    fn background_generator_hits_its_rms() {
        let h = 1.0 / 400_000.0;
        let n = bg_norm(h);
        let (mut hp, mut lp) = (Lp::hz(BG_BAND.0, h), Lp::hz(BG_BAND.1, h));
        let mut s2 = 0.0;
        let m = 100_000;
        for i in 0..m {
            let x = gauss_hash(77 ^ (i as u64).wrapping_mul(0x9e37_79b9));
            let y = lp.step(x - hp.step(x)) / n;
            s2 += y * y;
        }
        let rms = (s2 / m as f64).sqrt();
        assert!((rms - 1.0).abs() < 0.1, "{rms}");
    }

    struct Quiet(Vec<VibEvent>);
    impl crate::model::Model for Quiet {
        fn next_event(&self) -> Option<Time> { None }
        fn advance(&mut self, _t: Time, _b: &mut crate::bus::Bus) {}
    }
    impl crate::model::EngineClock for Quiet {
        fn angle_deg(&self, _t: Time) -> f64 { 0.0 }
        fn rpm(&self) -> f64 { 3000.0 }
    }
    impl Plant for Quiet {
        fn vibration(&self) -> Option<Vibration<'_>> {
            Some(Vibration { events: &self.0, rpm: 3000.0, background_g_rms: 0.9, g_per_bar: 5.0, coupling_other: 0.3 })
        }
    }

    fn capture(bank: &mut KnockBank, plant: &Quiet, start_us: i64) -> Vec<u16> {
        let ch = AnalogId::find("KNOCK1").unwrap();
        bank.start(&KnockWindow { ch, start: lughesen_hal::Ticks(0), samples: 200, rate_hz: 100_000 }, Time::us(start_us)).unwrap();
        bank.complete(Time::us(start_us + 2000), plant);
        bank.samples(ch).to_vec()
    }

    fn bank() -> KnockBank {
        let sensor = KnockSensor { v_per_g: 0.026, f_low_hz: 3000.0 };
        KnockBank::with_channels(vec![KnockChannelSpec { fe: fe(), sensor, cylinders: vec![1] }], 3.3, 9)
    }

    fn rms(c: &[u16]) -> f64 {
        let m = c.iter().map(|&x| x as f64).sum::<f64>() / c.len() as f64;
        (c.iter().map(|&x| (x as f64 - m).powi(2)).sum::<f64>() / c.len() as f64).sqrt()
    }

    #[test]
    fn captures_are_pure_and_knock_stands_out() {
        let mut b = bank();
        let quiet = Quiet(vec![]);
        let a = capture(&mut b, &quiet, 10_000);
        assert_eq!(a, capture(&mut b, &quiet, 10_000));
        assert_eq!(a.len(), 200);
        let mid = a.iter().map(|&x| x as f64).sum::<f64>() / a.len() as f64;
        assert!((mid - 2048.0).abs() < 5.0, "{mid}");
        let ring = VibKind::Knock { mapo_bar: 1.0, f_hz: [6000.0; 5], tau_s: 1e-3 };
        let knock = Quiet(vec![VibEvent { t: 10_200e-6, cyl: 1, kind: ring }]);
        let other = Quiet(vec![VibEvent { t: 10_200e-6, cyl: 2, kind: ring }]);
        let (q, k, o) = (rms(&a), rms(&capture(&mut b, &knock, 10_000)), rms(&capture(&mut b, &other, 10_000)));
        assert!(k > 2.0 * q && o < k && o > q, "quiet {q:.1}, knock {k:.1}, far cylinder {o:.1} counts rms");
    }
}
