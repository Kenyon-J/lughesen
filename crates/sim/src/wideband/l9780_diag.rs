//! L9780 diagnostics (DocID026356 Rev 3 §5.1–5.4): conditions from the pin voltages against the table 13
//! thresholds, validated after the table 17 filter times, latched until CLEARFLT. A filter counts oscillator
//! periods while its condition holds; here it is a start time plus `count · TOSC`, so it only needs evaluating at
//! the times `next_expiry` names and whenever the inputs change.
use super::l9780::{after, WbAnalog};
use crate::time::Time;

// Table 13 thresholds, typical values (the midpoint of min..max).
/// STBS1, SR pin: 175–225 mV.
const STBS1_V: f64 = 0.200;
/// STBS2, INRC pin: 0.62–0.66 · VCCA (§4.5: "typical 3.2 V").
const STBS2_VCCA: f64 = 0.64;
/// STBS3, SNS pin: 2.6–2.8 V.
const STBS3_V: f64 = 2.7;
/// STBS3, OUT/TG pins: above VCCA + 30 mV (§5.1).
const OUT_TG_ABOVE_VCCA: f64 = 0.030;
/// INRC short to ground: 175–225 mV.
const STGRC_V: f64 = 0.200;
/// SNS short to ground window: SNS_NTH −250..−150 mV, SNS_PTH 175..225 mV.
const SNS_NTH: f64 = -0.200;
const SNS_PTH: f64 = 0.200;
/// Heater short to battery: 225–275 mV (STBHTH = 0), 400–450 mV (STBHTH = 1).
const STBH_V: [f64; 2] = [0.250, 0.425];
/// Heater short to ground HSG: 0.715–0.76 · VCCA.
const HSG_VCCA: f64 = 0.7375;
/// Heater open circuit: HSG − 0.45 .. HSG − 0.01 V.
const OPEN_BELOW_HSG: f64 = 0.23;

// Table 17 filter times in TOSC, the maximum of each range (the count at which the fault is surely validated).
const SENSOR_STB_TOSC: u64 = 21;
const SENSOR_STG_TOSC: u64 = 24;
/// By STBHFT[1..0] = 00, 01, 10, 11.
const STBH_TOSC: [u64; 4] = [81, 61, 41, 21];
const STGH_TOSC: u64 = 1024;

/// The checks with a filter, as indices into `Diag`'s arrays.
pub(super) const STBS1: usize = 0;
pub(super) const STBS2: usize = 1;
pub(super) const STBS3: usize = 2;
pub(super) const STGRC: usize = 3;
pub(super) const STGSNS: usize = 4;
pub(super) const STBH: usize = 5;
pub(super) const STGH: usize = 6;
const N: usize = 7;

/// The device state the conditions depend on.
pub(super) struct DiagInputs {
    /// Heater gate output on (after the measurement freeze and the latches).
    pub hg_on: bool,
    /// PG1 or PG2 driver on.
    pub pg_on: bool,
    /// RCT1 (impedance test) switch closed.
    pub rct1_closed: bool,
    pub stginrc: bool,
    pub stbhth: bool,
    pub stbhft: u64,
    pub vcca: f64,
    pub tosc_ps: f64,
}

#[derive(Debug, Default)]
pub(super) struct Diag {
    /// Each condition as last evaluated (a fault "present" for CLEARFLT).
    cond: [bool; N],
    /// When each condition started holding.
    since: [Option<Time>; N],
    /// Validated faults (the status bits).
    pub latched: [bool; N],
    pub och: bool,
    /// Heater open-load test running: HD sink current off, source current on (§5.4.3).
    pub ol_test: bool,
    /// A possible sensor short to battery has disabled the VCCS pull-down at once, without filter (§5.1).
    pub pd_blocked: bool,
    /// VCCS clamp active, as the analog side reports it.
    pub clamp: bool,
}

fn filter_tosc(i: usize, stbhft: u64) -> u64 {
    match i {
        STBS1 | STBS2 | STBS3 => SENSOR_STB_TOSC,
        STGRC | STGSNS => SENSOR_STG_TOSC,
        STBH => STBH_TOSC[stbhft as usize & 3],
        _ => STGH_TOSC,
    }
}

impl Diag {
    /// A validated sensor short to battery: PG drivers, VCCS, impedance test and charge balance off (§5.1).
    pub fn sensor_off(&self) -> bool { self.latched[STBS1] || self.latched[STBS2] || self.latched[STBS3] }

    /// The heater gate is latched off (§5.4).
    pub fn hg_off(&self) -> bool { self.latched[STBH] || self.latched[STGH] || self.och }

    /// Evaluate every condition at `t`, validate the filters that have run out, and run the open-load test.
    pub fn eval(&mut self, t: Time, a: &dyn WbAnalog, d: &DiagInputs) {
        let hd = a.hd(d.hg_on, self.ol_test);
        let (inrc, sns) = (a.inrc(), a.sns());
        let cond = [
            d.pg_on && a.sr() > STBS1_V,
            inrc > STBS2_VCCA * d.vcca,
            sns > STBS3_V || a.out_tg_max() > d.vcca + OUT_TG_ABOVE_VCCA,
            d.stginrc && !d.rct1_closed && inrc < STGRC_V,
            sns > SNS_NTH && sns < SNS_PTH,
            d.hg_on && hd > STBH_V[d.stbhth as usize],
            !d.hg_on && hd < HSG_VCCA * d.vcca,
        ];
        if cond[STBS1] || cond[STBS2] || cond[STBS3] {
            self.pd_blocked = true;
        }
        self.clamp = a.clamp_active();
        for (i, &c) in cond.iter().enumerate() {
            self.cond[i] = c;
            if !c {
                self.since[i] = None;
                continue;
            }
            let start = *self.since[i].get_or_insert(t);
            if !self.latched[i] && t >= after(start, filter_tosc(i, d.stbhft), d.tosc_ps) {
                self.latched[i] = true;
                if i == STGH {
                    self.ol_test = true; // §5.4.2 action 3
                }
            }
        }
        if self.ol_test && !self.och {
            // The gate is latched off while the test runs.
            if a.hd(false, true) > HSG_VCCA * d.vcca - OPEN_BELOW_HSG {
                self.och = true; // validated at once; STGH cleared (§5.4.3)
                self.latched[STGH] = false;
            }
        }
    }

    /// When the next running filter validates its fault, if its condition still holds then.
    pub fn next_expiry(&self, stbhft: u64, tosc_ps: f64) -> Option<Time> {
        (0..N)
            .filter(|&i| self.cond[i] && !self.latched[i])
            .filter_map(|i| self.since[i].map(|s| after(s, filter_tosc(i, stbhft), tosc_ps)))
            .min()
    }

    /// CLEARFLT (§5.5): clear the latched faults whose condition is no longer present, restore the HD currents
    /// and the VCCS pull-down once nothing keeps them. OCH always clears: under the source current an open heater
    /// and a repaired one both read high, so presence is only known again after STGH (drain low with the sink
    /// current) re-runs the open-load test.
    pub fn clear(&mut self) {
        for i in 0..N {
            if !self.cond[i] {
                self.latched[i] = false;
            }
        }
        self.och = false;
        // A short to ground still present keeps STGH and its test state; otherwise the HD sink is restored.
        self.ol_test = self.latched[STGH];
        if !(self.cond[STBS1] || self.cond[STBS2] || self.cond[STBS3]) {
            self.pd_blocked = false;
        }
    }
}
