//! Knock: end-gas autoignition (Livengood–Wu integral of the Douaud–Eyzat ignition delay), ringing intensity and
//! frequency (Draper's acoustic modes), and the block vibration events a knock sensor picks up.
use super::cylinder::P_ATM;
use crate::{boardfile::CornerMode, range::Range};
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};

/// Gas constant of air and burned gas, J/(kg·K).
pub const R_GAS: f64 = 287.0;
/// Draper's mode factors (1st circumferential, 2nd circumferential, 1st radial) and their weights (estimate).
pub const MODES: [(f64, f64); 3] = [(1.841, 1.0), (3.054, 0.4), (3.832, 0.2)];
/// The ringing frequency table holds mode 1 at these times after onset (s).
pub const F_STEP_S: f64 = 1e-3;

/// `(ON/100)^3.402` of the Douaud–Eyzat correlation.
pub fn octane_factor(ron: f64) -> f64 { (ron / 100.0).powf(3.402) }

/// Douaud–Eyzat ignition delay, seconds: `17.68 ms · (ON/100)^3.402 · p(atm)^−1.7 · exp(3800 / T)`, times `scale`.
pub fn ignition_delay_s(octane: f64, scale: f64, p_pa: f64, t_k: f64) -> f64 {
    scale * 17.68e-3 * octane * (p_pa / P_ATM).powf(-1.7) * (3800.0 / t_k).exp()
}

/// Acoustic mode frequency of a cylinder of bore `bore_m` filled with gas at `t_k` (Draper: f = ρ c / (π B)).
pub fn ring_hz(rho: f64, bore_m: f64, t_k: f64, gamma: f64) -> f64 {
    rho * (gamma * R_GAS * t_k).sqrt() / (std::f64::consts::PI * bore_m)
}

fn r(min: f64, typ: f64, max: f64) -> Range { Range { min, typ, max } }

/// Engine file `[knock]`: every value a range, all estimates unless the file cites a source.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct KnockSpec {
    /// σ of the per-cycle lognormal scatter on the Livengood–Wu integral (hot spots).
    pub scatter_sigma: Range,
    /// MAPO = k_int · unburned fraction · pressure at onset.
    pub k_int: Range,
    /// Ringing decay time constant, ms.
    pub ring_tau_ms: Range,
    /// Block acceleration at a sensor next to the cylinder per bar of ringing, g.
    pub g_per_bar: Range,
    /// Coupling of cylinders a sensor is not listed for (1.0 for its own).
    pub coupling_other: Range,
    /// Background vibration rms at 1000 rpm (rises with rpm²), g.
    pub background_g: Range,
    /// Valve-closing impact peak per 1000 rpm, g.
    pub valve_g: Range,
    /// Valve-closing burst frequency, kHz (a structural resonance: each cylinder and valve gets one in min..max).
    pub valve_khz: Range,
    pub valve_tau_ms: Range,
}

impl Default for KnockSpec {
    fn default() -> Self {
        KnockSpec {
            scatter_sigma: r(0.2, 0.35, 0.5),
            k_int: r(0.2, 0.3, 0.4),
            ring_tau_ms: r(0.5, 1.0, 2.0),
            g_per_bar: r(3.0, 5.0, 8.0),
            coupling_other: r(0.2, 0.3, 0.4),
            background_g: r(0.08, 0.1, 0.15),
            valve_g: r(1.5, 2.0, 3.0),
            valve_khz: r(8.0, 11.5, 15.0),
            valve_tau_ms: r(0.2, 0.3, 0.4),
        }
    }
}

/// `KnockSpec` resolved for one run (SI units).
#[derive(Clone, Copy, Debug)]
pub struct KnockParams {
    pub scatter_sigma: f64,
    pub k_int: f64,
    pub ring_tau_s: f64,
    pub g_per_bar: f64,
    pub coupling_other: f64,
    pub background_g: f64,
    pub valve_g: f64,
    pub valve_hz: (f64, f64),
    pub valve_tau_s: f64,
}

impl KnockSpec {
    pub fn resolve(&self, mode: CornerMode, rng: &mut ChaCha8Rng) -> KnockParams {
        KnockParams {
            scatter_sigma: self.scatter_sigma.pick(mode, rng),
            k_int: self.k_int.pick(mode, rng),
            ring_tau_s: self.ring_tau_ms.pick(mode, rng) * 1e-3,
            g_per_bar: self.g_per_bar.pick(mode, rng),
            coupling_other: self.coupling_other.pick(mode, rng),
            background_g: self.background_g.pick(mode, rng),
            valve_g: self.valve_g.pick(mode, rng),
            valve_hz: (self.valve_khz.min * 1e3, self.valve_khz.max * 1e3),
            valve_tau_s: self.valve_tau_ms.pick(mode, rng) * 1e-3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VibKind {
    /// Cylinder ringing: MAPO (bar), mode-1 frequency at 0, 1, .. 4 ms after onset, decay time constant.
    Knock { mapo_bar: f64, f_hz: [f64; 5], tau_s: f64 },
    /// Valve-closing impact at the block: peak (g, before sensor coupling), frequency, decay.
    Valve { g: f64, f_hz: f64, tau_s: f64 },
}

/// A vibration source at absolute time `t` (s) on cylinder number `cyl`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VibEvent {
    pub t: f64,
    pub cyl: u8,
    pub kind: VibKind,
}

/// What a knock sensor channel needs from the plant.
pub struct Vibration<'a> {
    /// Recent events (at least the last 20 ms), in time order.
    pub events: &'a [VibEvent],
    pub rpm: f64,
    pub background_g_rms: f64,
    pub g_per_bar: f64,
    pub coupling_other: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn douaud_eyzat_by_hand() {
        // 95 RON, 60 atm, 900 K: 17.68 · 0.8399 · 60^-1.7 · e^(4.2222) ms
        let tau = ignition_delay_s(octane_factor(95.0), 1.0, 60.0 * P_ATM, 900.0);
        let hand = 17.68 * 0.95f64.powf(3.402) * 60f64.powf(-1.7) * (3800.0f64 / 900.0).exp() * 1e-3;
        assert!((tau / hand - 1.0).abs() < 1e-12);
        assert!((tau * 1e3 - 0.961).abs() < 0.005, "{}", tau * 1e3);
    }

    #[test]
    fn first_mode_in_the_published_band() {
        let f = |bore_mm: f64| ring_hz(MODES[0].0, bore_mm * 1e-3, 2500.0, 1.3);
        for b in [83.0, 93.0, 99.0] {
            assert!((5000.0..7500.0).contains(&f(b)), "{b} mm: {:.0} Hz", f(b));
        }
        assert!(f(99.0) < f(83.0));
    }
}
