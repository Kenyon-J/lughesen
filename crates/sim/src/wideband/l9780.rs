//! ST L9780 wideband lambda interface at register level (data sheet DocID026356 Rev 3; spec §3).
//!
//! The firmware drives it frame by frame: the output register is latched when chip select falls (`cs_fall`) and
//! the input acts when it rises (`cs_rise`). Internally everything runs in oscillator periods (TOSC = 1/fosc): the
//! free-running measurement cycle with its conversions (§4.11, §4.12, table 16), the heater gate (§4.13) and the
//! diagnostic filters (§5, table 17; in `l9780_diag`). The pins come from a `WbAnalog`; `advance` runs the model to
//! a time and `next_event` says when it next needs to run.
use super::l9780_diag::{Diag, DiagInputs, STBH, STBS1, STBS2, STBS3, STGH, STGRC, STGSNS};
use crate::{analog::splitmix, time::Time};

/// A bit field of a 64-bit register: `width` bits from bit `lsb`.
#[derive(Clone, Copy, Debug)]
pub struct Field {
    pub lsb: u32,
    pub width: u32,
}

impl Field {
    const fn new(lsb: u32, width: u32) -> Field { Field { lsb, width } }
    pub const fn mask(self) -> u64 { ((1u64 << self.width) - 1) << self.lsb }
    pub fn get(self, w: u64) -> u64 { (w & self.mask()) >> self.lsb }
    pub fn put(self, w: u64, v: u64) -> u64 { (w & !self.mask()) | ((v << self.lsb) & self.mask()) }
}

/// SPI input register (§6.3.1); the REG = 1 echo has the same layout (§6.4.2). Bits 63–60, 13 and 5–0 unused.
pub mod inreg {
    use super::Field;
    pub const REG: Field = Field::new(59, 1);
    pub const INRCPD: Field = Field::new(58, 1);
    pub const STGINRC: Field = Field::new(57, 1);
    pub const INRCGAIN: Field = Field::new(56, 1);
    pub const TGEN: Field = Field::new(55, 1);
    pub const VCCSEN: Field = Field::new(54, 1);
    pub const VCCSOUT: Field = Field::new(53, 1);
    pub const VCCSPD: Field = Field::new(52, 1);
    pub const COMPSEL: Field = Field::new(51, 1);
    pub const CLAMPEN: Field = Field::new(50, 1);
    pub const CLAMPCL: Field = Field::new(49, 1);
    pub const CLAMPSIM: Field = Field::new(48, 1);
    pub const CLEARFLT: Field = Field::new(47, 1);
    pub const CCS: Field = Field::new(43, 4);
    pub const SAMP: Field = Field::new(40, 3);
    pub const VCCSCAP: Field = Field::new(34, 6);
    pub const MCP: Field = Field::new(32, 2);
    pub const STBHTH: Field = Field::new(31, 1);
    pub const ITPT: Field = Field::new(24, 7);
    pub const SNC: Field = Field::new(23, 1);
    pub const CBT: Field = Field::new(16, 7);
    pub const CB: Field = Field::new(14, 2);
    pub const STBHFT: Field = Field::new(11, 2);
    pub const ISPT: Field = Field::new(8, 3);
    pub const PG2EN: Field = Field::new(7, 1);
    pub const PG1EN: Field = Field::new(6, 1);
}

/// SPI output register with REG = 0, the status (§6.4.1). Bits 63, 58 and 27–26 unused.
pub mod status {
    use super::Field;
    pub const VER: Field = Field::new(60, 3);
    pub const REG: Field = Field::new(59, 1);
    pub const RCAMP: Field = Field::new(48, 10);
    pub const COUNT: Field = Field::new(45, 3);
    pub const STBS3: Field = Field::new(44, 1);
    pub const STBS2: Field = Field::new(43, 1);
    pub const STBS1: Field = Field::new(42, 1);
    pub const FV: Field = Field::new(32, 10);
    pub const CB: Field = Field::new(30, 2);
    pub const SPIF1: Field = Field::new(29, 1);
    pub const SPIF2: Field = Field::new(28, 1);
    pub const RCIMP1: Field = Field::new(16, 10);
    pub const STGSNS: Field = Field::new(15, 1);
    pub const CLAMP: Field = Field::new(14, 1);
    pub const OCH: Field = Field::new(13, 1);
    pub const STBH: Field = Field::new(12, 1);
    pub const STGH: Field = Field::new(11, 1);
    pub const STGRC: Field = Field::new(10, 1);
    pub const RCIMP2: Field = Field::new(0, 10);
}

const fn masks(fs: &[Field]) -> u64 {
    let mut m = 0;
    let mut i = 0;
    while i < fs.len() {
        m |= fs[i].mask();
        i += 1;
    }
    m
}

use inreg::*;

/// Bits §6.3.1 applies "at the beginning of the new measurement cycle".
const DEFERRED: u64 =
    masks(&[INRCPD, INRCGAIN, TGEN, VCCSEN, VCCSPD, CLAMPEN, CCS, SAMP, MCP, STBHTH, ITPT, CBT, ISPT]);
/// Deferred too, but applied only at a cycle start with the VCCS off.
const DEFERRED_VCCS_OFF: u64 = masks(&[VCCSOUT, COMPSEL, CLAMPCL, CLAMPSIM]);
/// Bits that act at CS rise. CLEARFLT is an action, not stored (§5.5: cleared internally once done).
const IMMEDIATE: u64 = masks(&[REG, STGINRC, VCCSCAP, SNC, STBHFT, PG2EN, PG1EN]);
const CONFIG: u64 = DEFERRED | DEFERRED_VCCS_OFF | IMMEDIATE;
/// Changed together, these switch in sequence: what turns off first, what turns on 4 TOSC later (§6.3.1, table 15).
const SEQUENCED: u64 = masks(&[VCCSEN, INRCPD, VCCSPD]);
/// Changes refused while the VCCS is on (§5.5.3 rule 3) and while the VCCS and the clamp are on (rule 4).
const VCCS_LOCKED: u64 = masks(&[VCCSOUT, COMPSEL, VCCSCAP]);
const CLAMP_LOCKED: u64 = masks(&[CLAMPCL, CLAMPSIM]);
/// Power-on defaults: VCCSPD = 1, VCCSCAP = 111111, the rest 0 (§6.3.1).
const POR: u64 = VCCSPD.mask() | VCCSCAP.mask();

// Table 16, in TOSC.
const TSMC: [u64; 4] = [40_000, 80_000, 200_000, 400_000];
const TD1: u64 = 14;
const TD2: u64 = 16;
const TD3: u64 = 18;
const TSPL: u64 = 20;
const TAD: u64 = 40;
/// ITPT 1..=24 acts as 25 (tR at least 50 TOSC).
const ITPT_MIN: u64 = 25;
/// tINRC = 960..1024 · ISPT: the maximum.
const TINRC_PER_ISPT: u64 = 1024;
/// VCCS enable/disable sequence delay (table 15).
const SEQ_DELAY: u64 = 4;

/// INRC amplifier gain by INRCGAIN (§6.3.1); RCT2 amplifier gain (§4.6).
const G_INRC: [f64; 2] = [4.2, 2.1];
const G_RCT2: f64 = 4.2;
/// Scaling and FVOUT amplifier gain by SAMP[2..0] (§4.11, table 11).
const GSA: [f64; 8] = [1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0];

/// Conversion channels, for the error index.
const CH_RCIMP1: u64 = 0;
const CH_RCIMP2: u64 = 1;
const CH_RCAMP: u64 = 2;
const CH_FV: u64 = 3;

/// The pins the L9780 sees, at the time it is evaluated. Implemented by the sensor model.
pub trait WbAnalog {
    /// INRC pin (reference cell) voltage, V.
    fn inrc(&self) -> f64;
    /// RCT2 pin voltage, V, with the RCT1 (impedance test) switch open or closed.
    fn rct2(&self, rct1_closed: bool) -> f64;
    /// FV pin voltage (C3 low-passed by RFV·CFV), V.
    fn fv(&self) -> f64;
    /// SR pin voltage, V.
    fn sr(&self) -> f64;
    /// SNS pin voltage, V.
    fn sns(&self) -> f64;
    /// Highest of the OUT1/2 and TG1/2 pin voltages, V.
    fn out_tg_max(&self) -> f64;
    /// Heater drain (HD pin) voltage, V, with the gate on or off, and with the HD source current (190 µA, open-load
    /// test) on instead of the 80 µA sink.
    fn hd(&self, hg_on: bool, hd_source: bool) -> f64;
    /// VCCS output clamp active (status bit CLAMP).
    fn clamp_active(&self) -> bool { false }
}

/// Board values the register model needs.
#[derive(Clone, Copy, Debug)]
pub struct L9780Config {
    /// Oscillator frequency, Hz (3.8–4.2 MHz).
    pub fosc_hz: f64,
    /// Analog supply, V.
    pub vcca: f64,
    /// REF2 (≈ VCCA/2), V.
    pub ref2: f64,
    /// Silicon version, status bits VER (table 7: 1, 2 or 3).
    pub ver: u8,
    /// Seed of the conversion error.
    pub seed: u64,
}

/// The ±2 count conversion error (§4.11) of conversion `index` (`cycle · 4 + channel`): a hash of the seed and
/// the index, so runs repeat.
pub fn conv_error(seed: u64, index: u64) -> i64 {
    (splitmix(seed ^ 0x1978_0adc_0000_0000 ^ splitmix(index)) % 5) as i64 - 2
}

/// `n` oscillator periods after `base`.
pub(super) fn after(base: Time, n: u64, tosc_ps: f64) -> Time { base + Time((n as f64 * tosc_ps).round() as i64) }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Act {
    SampleRct2Open,
    Rct1Close,
    SampleRct2Closed,
    Rct1Open,
    SampleInrc,
    SampleFv,
    MeasureEnd,
}

/// One measurement cycle: its steps (TOSC from the start) and the conversions not yet published.
#[derive(Debug)]
struct Cycle {
    index: u64,
    start: Time,
    end: Time,
    acts: Vec<(u64, Act)>,
    next: usize,
    rcimp1: u16,
    rcimp2: Option<u16>,
    rcamp: u16,
    fv: u16,
}

#[derive(Debug)]
pub struct L9780 {
    cfg: L9780Config,
    tosc_ps: f64,
    now: Time,
    /// Configuration as last accepted (what the device was told).
    sent: u64,
    /// Configuration in use.
    inuse: u64,
    /// REG of the last valid frame: the next frame clocks out the echo.
    reg_sel: bool,
    out_latch: u64,
    /// SPIF2 of the latched SPI fault (SPIF1 = 1), until CLEARFLT.
    spif: Option<bool>,
    count: u64,
    rcamp: u16,
    fv: u16,
    rcimp1: u16,
    rcimp2: u16,
    /// None: synchronous mode, idle (SY is not wired).
    cycle: Option<Cycle>,
    cycles: u64,
    /// Turn-ons held back by the enable sequence: (until, bits).
    seq: Option<(Time, u64)>,
    rct1_closed: bool,
    pw_high: bool,
    /// The gate state held while the cycle measures.
    hg_frozen: Option<bool>,
    /// A frame changed the outputs: the diagnostics need evaluating at this time.
    eval_at: Option<Time>,
    diag: Diag,
}

impl L9780 {
    /// Power on at `t0`: registers at their defaults, the free-running cycle starts. PW starts high (heater off)
    /// until `set_pw` says otherwise.
    pub fn new(cfg: L9780Config, t0: Time) -> Self {
        let mut l = L9780 {
            cfg,
            tosc_ps: 1e12 / cfg.fosc_hz,
            now: t0,
            sent: POR,
            inuse: POR,
            reg_sel: false,
            out_latch: 0,
            spif: None,
            count: 0,
            rcamp: 0,
            fv: 0,
            rcimp1: 0,
            rcimp2: 0,
            cycle: None,
            cycles: 0,
            seq: None,
            rct1_closed: false,
            pw_high: true,
            hg_frozen: None,
            eval_at: None,
            diag: Diag::default(),
        };
        l.start_cycle(t0);
        l
    }

    fn after(&self, base: Time, n: u64) -> Time { after(base, n, self.tosc_ps) }

    fn bit(&self, f: Field) -> bool { f.get(self.inuse) == 1 }

    // ---- SPI ----

    /// Chip select falls: latch the status, or the echo if the last valid frame asked for it.
    pub fn cs_fall(&mut self, _t: Time) { self.out_latch = if self.reg_sel { self.echo() } else { self.status() }; }

    /// Chip select rises after `nbits` clocks of `data` (MSB first): returns what was clocked out (the latched
    /// register, then the input shifted through) and acts on the frame.
    pub fn cs_rise(&mut self, data: &[u8], nbits: usize, t: Time) -> Vec<u8> {
        assert!(data.len() * 8 >= nbits, "frame shorter than its bit count");
        let bit_in = |i: usize| ((data[i / 8] >> (7 - i % 8)) & 1) as u64;
        let mut out = vec![0u8; nbits.div_ceil(8)];
        for i in 0..nbits {
            let b = if i < 64 { (self.out_latch >> (63 - i)) & 1 } else { bit_in(i - 64) };
            out[i / 8] |= (b as u8) << (7 - i % 8);
        }
        match self.check(nbits, bit_in) {
            Ok(w) => self.accept(w, t),
            Err(illegal) => {
                // §5.5.1–5.5.3: frame ignored, SPIF latched (the first fault's kind), REG forced to 0.
                self.spif.get_or_insert(illegal);
                self.reg_sel = false;
            }
        }
        out
    }

    /// Both edges at once.
    pub fn frame_bits(&mut self, data: &[u8], nbits: usize, t: Time) -> Vec<u8> {
        self.cs_fall(t);
        self.cs_rise(data, nbits, t)
    }

    pub fn frame(&mut self, data: &[u8], t: Time) -> Vec<u8> { self.frame_bits(data, data.len() * 8, t) }

    /// The command word (the last 64 bits clocked in), or the fault: Err(false) length or CB, Err(true) illegal.
    fn check(&self, nbits: usize, bit_in: impl Fn(usize) -> u64) -> Result<u64, bool> {
        if nbits < 64 || !(nbits - 64).is_multiple_of(8) {
            return Err(false);
        }
        let w = (nbits - 64..nbits).fold(0u64, |w, i| (w << 1) | bit_in(i));
        if CB.get(w) != 0b10 {
            return Err(false);
        }
        let vccsen = VCCSEN.get(w) == 1;
        if vccsen && (INRCPD.get(w) == 1 || VCCSPD.get(w) == 1) {
            return Err(true);
        }
        let changed = w ^ self.sent;
        let vccs_on = self.bit(VCCSEN);
        if vccs_on && changed & VCCS_LOCKED != 0 || vccs_on && self.bit(CLAMPEN) && changed & CLAMP_LOCKED != 0 {
            return Err(true);
        }
        Ok(w)
    }

    fn accept(&mut self, w: u64, t: Time) {
        self.eval_at = Some(t);
        self.sent = w & CONFIG;
        self.inuse = (self.inuse & !IMMEDIATE) | (self.sent & IMMEDIATE);
        self.reg_sel = REG.get(w) == 1;
        if CLEARFLT.get(w) == 1 {
            self.diag.clear();
            self.spif = None;
        }
        match (SNC.get(w) == 1, self.cycle.is_some()) {
            // Synchronous mode: abort, discard the conversions, wait for SY (never, on this board).
            (true, true) => {
                self.cycle = None;
                self.hg_frozen = None;
                self.rct1_closed = false;
            }
            (false, false) => self.start_cycle(t),
            _ => {}
        }
    }

    fn status(&self) -> u64 {
        use status as s;
        let d = &self.diag;
        let fields = [
            (s::VER, self.cfg.ver as u64),
            (s::RCAMP, self.rcamp as u64),
            (s::COUNT, self.count),
            (s::STBS3, d.latched[STBS3] as u64),
            (s::STBS2, d.latched[STBS2] as u64),
            (s::STBS1, d.latched[STBS1] as u64),
            (s::FV, self.fv as u64),
            (s::CB, 0b10),
            (s::SPIF1, self.spif.is_some() as u64),
            (s::SPIF2, self.spif.unwrap_or(false) as u64),
            (s::RCIMP1, self.rcimp1 as u64),
            (s::STGSNS, d.latched[STGSNS] as u64),
            (s::CLAMP, d.clamp as u64),
            (s::OCH, d.och as u64),
            (s::STBH, d.latched[STBH] as u64),
            (s::STGH, d.latched[STGH] as u64),
            (s::STGRC, d.latched[STGRC] as u64),
            (s::RCIMP2, self.rcimp2 as u64),
        ];
        fields.iter().fold(0, |w, &(f, v)| f.put(w, v))
    }

    /// The input layout with the configuration in use: deferred bits as applied, ITPT as sent, MCP 00 in
    /// synchronous mode (§6.3.1), CLEARFLT 0.
    fn echo(&self) -> u64 {
        let w = CB.put(self.inuse, 0b10);
        if self.bit(SNC) { MCP.put(w, 0) } else { w }
    }

    // ---- Measurement cycle ----

    fn start_cycle(&mut self, t: Time) {
        let old = self.inuse;
        let take = if VCCSEN.get(old) == 0 { DEFERRED | DEFERRED_VCCS_OFF } else { DEFERRED };
        self.inuse = (old & !take) | (self.sent & take);
        let on = self.inuse & !old & SEQUENCED;
        let off = old & !self.inuse & SEQUENCED;
        // Only INRCPD/VCCSPD changed together with VCCSEN are sequenced (§6.3.1).
        let vccsen_changed = (on | off) & VCCSEN.mask() != 0;
        self.seq = (vccsen_changed && on != 0 && off != 0).then(|| (self.after(t, SEQ_DELAY), on));

        // Figure 8 / table 16: RCT2 converted with RCT1 open, then during the RCT1 pulse, the band-gap
        // (charge balance) pulse, td3 and the INRC switch extension, then INRC and FV converted.
        let w = self.inuse;
        let mut acts = vec![(TD1 + TSPL, Act::SampleRct2Open)];
        let mut o = TD1 + TSPL + TAD;
        let itpt = ITPT.get(w);
        if itpt != 0 && !self.diag.sensor_off() {
            let tr = 2 * itpt.max(ITPT_MIN);
            acts.extend([(o, Act::Rct1Close), (o + TD2 + TSPL, Act::SampleRct2Closed), (o + tr, Act::Rct1Open)]);
            o += tr.max(TD2 + TSPL + TAD);
        }
        o += 2 * CBT.get(w) + TD3 + TINRC_PER_ISPT * ISPT.get(w);
        acts.push((o + TSPL, Act::SampleInrc));
        o += TSPL + TAD;
        acts.push((o + TSPL, Act::SampleFv));
        o += TSPL + TAD;
        acts.push((o, Act::MeasureEnd));
        let tsmc = TSMC[MCP.get(w) as usize];
        debug_assert!(o < tsmc && acts.is_sorted_by_key(|a| a.0));

        self.cycle = Some(Cycle {
            index: self.cycles,
            start: t,
            end: self.after(t, tsmc),
            acts,
            next: 0,
            rcimp1: 0,
            rcimp2: None,
            rcamp: 0,
            fv: 0,
        });
        self.cycles += 1;
        self.hg_frozen = Some(!self.pw_high);
    }

    /// A 10-bit conversion of the A/D input `v` (§4.11): floor(v / VCCA · 1024) plus the ±2 count error.
    fn convert(&self, v: f64, cycle: u64, ch: u64) -> u16 {
        let nominal = (v / self.cfg.vcca * 1024.0).floor().clamp(0.0, 1023.0) as i64;
        (nominal + conv_error(self.cfg.seed, cycle * 4 + ch)).clamp(0, 1023) as u16
    }

    fn run(&mut self, act: Act, a: &dyn WbAnalog) {
        let Some(c) = &self.cycle else { return };
        let i = c.index;
        match act {
            Act::SampleRct2Open => {
                let v = self.convert(G_RCT2 * a.rct2(false), i, CH_RCIMP1);
                self.cycle.as_mut().unwrap().rcimp1 = v;
            }
            Act::Rct1Close => self.rct1_closed = !self.diag.sensor_off(),
            Act::SampleRct2Closed => {
                let v = self.convert(G_RCT2 * a.rct2(self.rct1_closed), i, CH_RCIMP2);
                self.cycle.as_mut().unwrap().rcimp2 = Some(v);
            }
            Act::Rct1Open => self.rct1_closed = false,
            Act::SampleInrc => {
                let v = self.convert(G_INRC[INRCGAIN.get(self.inuse) as usize] * a.inrc(), i, CH_RCAMP);
                self.cycle.as_mut().unwrap().rcamp = v;
            }
            Act::SampleFv => {
                let v = self.convert(self.scaled(a.fv()), i, CH_FV);
                self.cycle.as_mut().unwrap().fv = v;
            }
            Act::MeasureEnd => {
                // No pulse (ITPT = 0 or a sensor short to battery): RCIMP2 = RCIMP1.
                (self.rcimp1, self.rcimp2, self.rcamp, self.fv) = (c.rcimp1, c.rcimp2.unwrap_or(c.rcimp1), c.rcamp, c.fv);
                self.hg_frozen = None;
            }
        }
    }

    /// Scaling (and FVOUT) amplifier: REF2 + G · (v − REF2), G from SAMP in use.
    fn scaled(&self, v: f64) -> f64 { self.cfg.ref2 + GSA[SAMP.get(self.inuse) as usize] * (v - self.cfg.ref2) }

    /// The next step of the cycle, or its end.
    fn next_step(&self) -> Option<Time> {
        let c = self.cycle.as_ref()?;
        Some(c.acts.get(c.next).map_or(c.end, |&(o, _)| self.after(c.start, o)))
    }

    /// When the model next needs `advance`: a cycle step, the enable sequence, a diagnostic filter running out, or
    /// the diagnostics after a frame changed the outputs.
    pub fn next_event(&self) -> Option<Time> {
        let diag = self.diag.next_expiry(STBHFT.get(self.inuse), self.tosc_ps);
        [self.next_step(), self.seq.map(|s| s.0), diag, self.eval_at].into_iter().flatten().min()
    }

    /// Run to `t` with the pins as `a` gives them. Steps due before `t` see `a` too: call at each `next_event` for
    /// exact sampling.
    pub fn advance(&mut self, t: Time, a: &dyn WbAnalog) {
        while let Some(e) = self.next_event().filter(|&e| e <= t) {
            let e = e.max(self.now);
            self.now = e;
            if self.seq.is_some_and(|s| s.0 <= e) {
                self.seq = None;
            }
            if self.eval_at.is_some_and(|x| x <= e) {
                self.eval_at = None;
            }
            while let Some(s) = self.next_step().filter(|&s| s <= e) {
                let c = self.cycle.as_mut().unwrap();
                if let Some(&(_, act)) = c.acts.get(c.next) {
                    c.next += 1;
                    self.run(act, a);
                } else {
                    // Falling edge of the measurement clock: COUNT steps, the next cycle starts.
                    self.count = (self.count + 1) & 7;
                    self.start_cycle(s);
                }
            }
            self.eval_diag(e, a);
        }
        self.now = self.now.max(t);
        self.eval_diag(self.now, a);
    }

    /// The PW pin (the MCU's heater output) changed at `t`.
    pub fn set_pw(&mut self, t: Time, high: bool, a: &dyn WbAnalog) {
        self.advance(t, a);
        self.pw_high = high;
        self.eval_diag(self.now, a);
    }

    fn eval_diag(&mut self, t: Time, a: &dyn WbAnalog) {
        let d = DiagInputs {
            hg_on: self.hg_on(),
            pg_on: self.pg1_on() || self.pg2_on(),
            rct1_closed: self.rct1_closed,
            stginrc: self.bit(STGINRC),
            stbhth: self.bit(STBHTH),
            stbhft: STBHFT.get(self.inuse),
            vcca: self.cfg.vcca,
            tosc_ps: self.tosc_ps,
        };
        self.diag.eval(t, a, &d);
        if self.diag.sensor_off() {
            self.rct1_closed = false;
        }
    }

    // ---- Outputs to the sensor and heater ----

    fn held(&self, f: Field) -> bool { self.seq.is_some_and(|s| s.1 & f.mask() != 0) }

    /// HG: PW inverted, held while the cycle measures, off while latched by a heater fault.
    pub fn hg_on(&self) -> bool { !self.diag.hg_off() && self.hg_frozen.unwrap_or(!self.pw_high) }

    /// HD source current on (open-load test) instead of the sink.
    pub fn hd_source_on(&self) -> bool { self.diag.ol_test }

    pub fn pg1_on(&self) -> bool { self.bit(PG1EN) && !self.diag.sensor_off() }

    pub fn pg2_on(&self) -> bool { self.bit(PG2EN) && !self.diag.sensor_off() }

    /// The pump current source (VCCS) drives; off means parking (C3 ≈ REF2).
    pub fn vccs_on(&self) -> bool { self.bit(VCCSEN) && !self.held(VCCSEN) && !self.diag.sensor_off() }

    /// VCCS pull-down resistor on OUT1.
    pub fn vccs_pd_on(&self) -> bool { self.bit(VCCSPD) && !self.held(VCCSPD) && !self.diag.pd_blocked }

    /// INRC pull-down current.
    pub fn inrc_pd_on(&self) -> bool { self.bit(INRCPD) && !self.held(INRCPD) }

    /// RCT1 (impedance test) switch closed.
    pub fn rct1_closed(&self) -> bool { self.rct1_closed }

    /// Clean current source code CCS[3..0] in use (table 10).
    pub fn ccs(&self) -> u64 { CCS.get(self.inuse) }

    /// TG switches on (TGEN): the trim resistor joins Rtot (§4.9).
    pub fn tgen(&self) -> bool { self.bit(TGEN) }

    /// VCCS clamp enabled.
    pub fn clamp_en(&self) -> bool { self.bit(CLAMPEN) }

    /// Scaling (FV and FVOUT) amplifier gain Gsa in use (SAMP, table 11).
    pub fn gain(&self) -> f64 { GSA[SAMP.get(self.inuse) as usize] }

    /// FVOUT for an FV pin voltage: REF2 + G · (FV − REF2) within the rails (§4.8).
    pub fn fvout(&self, fv: f64) -> f64 { self.scaled(fv).clamp(0.0, self.cfg.vcca) }

    /// The measurement counter (status COUNT).
    pub fn count(&self) -> u64 { self.count }
}

#[cfg(test)]
mod tests {
    use super::{inreg::*, status, *};

    const TOSC_NS: i64 = 250; // 4 MHz
    const CYCLE: Time = Time::ms(10); // MCP = 00: 40 000 TOSC

    fn tosc(n: i64) -> Time { Time::ns(n * TOSC_NS) }

    fn cyc(k: i64) -> Time { Time(CYCLE.0 * k) }

    fn cfg() -> L9780Config { L9780Config { fosc_hz: 4e6, vcca: 5.0, ref2: 2.5, ver: 3, seed: 7 } }

    /// Fixed pin voltages; the defaults are a healthy sensor and heater.
    struct Pins {
        inrc: f64,
        rct2_open: f64,
        rct2_closed: f64,
        fv: f64,
        sr: f64,
        sns: f64,
        out_tg: f64,
        hd_on: f64,
        hd_off: f64,
        hd_off_source: f64,
        clamp: bool,
    }

    impl WbAnalog for Pins {
        fn inrc(&self) -> f64 { self.inrc }
        fn rct2(&self, closed: bool) -> f64 { if closed { self.rct2_closed } else { self.rct2_open } }
        fn fv(&self) -> f64 { self.fv }
        fn sr(&self) -> f64 { self.sr }
        fn sns(&self) -> f64 { self.sns }
        fn out_tg_max(&self) -> f64 { self.out_tg }
        fn hd(&self, hg_on: bool, source: bool) -> f64 {
            if hg_on { self.hd_on } else if source { self.hd_off_source } else { self.hd_off }
        }
        fn clamp_active(&self) -> bool { self.clamp }
    }

    fn healthy() -> Pins {
        Pins { inrc: 0.45, rct2_open: 0.3, rct2_closed: 0.2, fv: 2.5, sr: 0.0, sns: 0.5, out_tg: 3.0, hd_on: 0.1,
            hd_off: 12.0, hd_off_source: 12.0, clamp: false }
    }

    /// An input word: power-on defaults and CB = 10, with the fields given.
    fn word(fields: &[(Field, u64)]) -> u64 {
        let mut w = VCCSPD.put(VCCSCAP.put(CB.put(0, 0b10), 0b11_1111), 1);
        for &(f, v) in fields {
            w = f.put(w, v);
        }
        w
    }

    fn xfer(l: &mut L9780, w: u64, t: Time) -> u64 {
        u64::from_be_bytes(l.frame(&w.to_be_bytes(), t).try_into().unwrap())
    }

    fn status_at(l: &mut L9780, t: Time, keep: &[(Field, u64)]) -> u64 { xfer(l, word(keep), t) }

    fn echo_at(l: &mut L9780, t: Time, keep: &[(Field, u64)]) -> u64 {
        let mut f = keep.to_vec();
        f.push((REG, 1));
        xfer(l, word(&f), t);
        xfer(l, word(keep), t + Time::us(10))
    }

    #[test]
    fn power_on_defaults_read_back_by_echo() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let s = xfer(&mut l, word(&[(REG, 1)]), Time::us(1));
        assert_eq!(status::VER.get(s), 3);
        assert_eq!(status::REG.get(s), 0);
        assert_eq!(status::CB.get(s), 0b10);
        assert_eq!(status::SPIF1.get(s), 0);
        assert_eq!(status::COUNT.get(s), 0);
        let e = xfer(&mut l, word(&[]), Time::us(10));
        assert_eq!(e, word(&[(REG, 1)]), "echo {e:#018x}");
        assert_eq!(VCCSPD.get(e), 1);
        assert_eq!(VCCSCAP.get(e), 0b11_1111);
        assert!(l.vccs_pd_on() && !l.vccs_on() && !l.inrc_pd_on() && !l.pg1_on() && !l.pg2_on());
    }

    #[test]
    fn pending_setting_shows_in_echo_only_after_next_cycle() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        let keep = [(SAMP, 5), (PG1EN, 1), (CCS, 0b0010)];
        l.advance(Time::us(100), &p);
        let e = echo_at(&mut l, Time::us(100), &keep);
        assert_eq!(SAMP.get(e), 0, "SAMP is applied at the next cycle start");
        assert_eq!(CCS.get(e), 0);
        assert_eq!(PG1EN.get(e), 1, "PG1EN applies at CS rise");
        assert!(l.pg1_on());
        l.advance(CYCLE - Time::us(50), &p);
        assert_eq!(SAMP.get(echo_at(&mut l, CYCLE - Time::us(50), &keep)), 0);
        l.advance(CYCLE + Time::us(1), &p);
        let e = echo_at(&mut l, CYCLE + Time::us(1), &keep);
        assert_eq!(SAMP.get(e), 5);
        assert_eq!(CCS.get(e), 0b0010);
        assert!((l.fvout(2.6) - (2.5 + 6.0 * 0.1)).abs() < 1e-12);
    }

    #[test]
    fn spi_faults_set_spif_ignore_the_frame_and_force_reg_0() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        // CB error: CB = 00. REG = 1 was in force, so this frame still clocks out an echo.
        xfer(&mut l, word(&[(REG, 1)]), Time::us(1));
        let bad = CB.put(word(&[(REG, 1), (PG1EN, 1)]), 0b00);
        let e = xfer(&mut l, bad, Time::us(10));
        assert_eq!(e, word(&[(REG, 1)]), "echo of the last valid frame");
        assert!(!l.pg1_on(), "the corrupted frame is ignored");
        let s = status_at(&mut l, Time::us(20), &[]);
        assert_eq!(status::REG.get(s), 0, "REG forced to 0");
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 0));
        // Latched until CLEARFLT.
        let s = status_at(&mut l, Time::us(30), &[(CLEARFLT, 1)]);
        assert_eq!(status::SPIF1.get(s), 1);
        assert_eq!(status::SPIF1.get(status_at(&mut l, Time::us(40), &[])), 0);

        // 63-bit frame: a length fault.
        xfer(&mut l, word(&[(REG, 1)]), Time::us(50));
        let out = l.frame_bits(&word(&[(REG, 1), (PG1EN, 1)]).to_be_bytes(), 63, Time::us(60));
        assert_eq!(out.len(), 8);
        assert!(!l.pg1_on());
        let s = status_at(&mut l, Time::us(70), &[(CLEARFLT, 1)]);
        assert_eq!(status::REG.get(s), 0);
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 0));
        assert_eq!(status::SPIF1.get(status_at(&mut l, Time::us(80), &[])), 0);

        // VCCSEN with INRCPD: an illegal command.
        xfer(&mut l, word(&[(REG, 1)]), Time::us(90));
        xfer(&mut l, word(&[(REG, 1), (VCCSEN, 1), (VCCSPD, 0), (INRCPD, 1)]), Time::us(100));
        let s = status_at(&mut l, Time::us(110), &[]);
        assert_eq!(status::REG.get(s), 0);
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 1));
        // VCCSEN with VCCSPD (the default) too.
        status_at(&mut l, Time::us(120), &[(CLEARFLT, 1)]);
        xfer(&mut l, word(&[(VCCSEN, 1)]), Time::us(130));
        let s = status_at(&mut l, Time::us(140), &[]);
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 1));
        l.advance(CYCLE + Time::us(1), &healthy());
        assert_eq!(VCCSEN.get(echo_at(&mut l, CYCLE + Time::us(1), &[])), 0, "ignored, not pending");
        assert!(!l.vccs_on());
    }

    #[test]
    fn changing_vccs_routing_while_it_is_on_is_illegal() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        let on = [(VCCSEN, 1), (VCCSPD, 0)];
        status_at(&mut l, Time::us(100), &on);
        // VCCS not on yet (pending): a routing change is still legal.
        status_at(&mut l, Time::us(110), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1)]);
        let s = status_at(&mut l, Time::us(120), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1)]);
        assert_eq!(status::SPIF1.get(s), 0);
        l.advance(CYCLE + Time::us(5), &p);
        assert!(l.vccs_on());
        let e = echo_at(&mut l, CYCLE + Time::us(5), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1)]);
        assert_eq!(VCCSOUT.get(e), 1);
        let t = CYCLE + Time::us(100);
        status_at(&mut l, t, &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 0)]);
        let s = status_at(&mut l, t + Time::us(10), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1)]);
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 1));
        // VCCSCAP likewise; CLAMPCL only matters while the clamp is on.
        status_at(&mut l, t + Time::us(20), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1), (CLEARFLT, 1)]);
        status_at(&mut l, t + Time::us(30), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1), (CLAMPCL, 1)]);
        let s = status_at(&mut l, t + Time::us(40), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1), (CLAMPCL, 1)]);
        assert_eq!(status::SPIF1.get(s), 0);
        status_at(&mut l, t + Time::us(50), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1), (VCCSCAP, 3), (CLAMPCL, 1)]);
        let s = status_at(&mut l, t + Time::us(60), &[(VCCSEN, 1), (VCCSPD, 0), (VCCSOUT, 1), (CLAMPCL, 1)]);
        assert_eq!((status::SPIF1.get(s), status::SPIF2.get(s)), (1, 1));
    }

    #[test]
    fn clearflt_clears_a_removed_fault_and_not_a_present_one() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        let keep = [(STGINRC, 1)];
        status_at(&mut l, Time::us(100), &keep);
        l.advance(Time::us(100), &p);
        p.inrc = 0.1; // below the 200 mV short-to-ground threshold
        l.advance(Time::us(110), &p);
        l.advance(Time::us(110) + tosc(23), &p);
        assert_eq!(status::STGRC.get(status_at(&mut l, Time::us(120), &keep)), 0, "24 TOSC filter");
        l.advance(Time::us(130), &p);
        assert_eq!(status::STGRC.get(status_at(&mut l, Time::us(130), &keep)), 1);
        // Still present: CLEARFLT keeps it.
        status_at(&mut l, Time::us(140), &[(STGINRC, 1), (CLEARFLT, 1)]);
        assert_eq!(status::STGRC.get(status_at(&mut l, Time::us(150), &keep)), 1);
        // Removed: latched until CLEARFLT, then cleared.
        p.inrc = 0.45;
        l.advance(Time::us(160), &p);
        assert_eq!(status::STGRC.get(status_at(&mut l, Time::us(160), &keep)), 1);
        status_at(&mut l, Time::us(170), &[(STGINRC, 1), (CLEARFLT, 1)]);
        assert_eq!(status::STGRC.get(status_at(&mut l, Time::us(180), &keep)), 0);
    }

    #[test]
    fn count_steps_every_tsmc_and_wraps() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        for k in 1..=9i64 {
            l.advance(cyc(k) - Time::us(30), &p);
            let s = status_at(&mut l, cyc(k) - Time::us(30), &[]);
            assert_eq!(status::COUNT.get(s), ((k - 1) % 8) as u64, "before edge {k}");
            l.advance(cyc(k) + Time::us(1), &p);
            let s = status_at(&mut l, cyc(k) + Time::us(1), &[]);
            assert_eq!(status::COUNT.get(s), (k % 8) as u64, "after edge {k}");
        }
        // MCP = 01: 80 000 TOSC = 20 ms, from the cycle after the frame.
        let t9 = cyc(9);
        status_at(&mut l, t9 + Time::us(100), &[(MCP, 1)]);
        l.advance(t9 + CYCLE + Time::us(1), &p); // cycle 10 starts with MCP = 01
        let c = status::COUNT.get(status_at(&mut l, t9 + CYCLE + Time::us(1), &[(MCP, 1)]));
        l.advance(t9 + cyc(3) - Time::us(30), &p);
        assert_eq!(status::COUNT.get(status_at(&mut l, t9 + cyc(3) - Time::us(30), &[(MCP, 1)])), c);
        l.advance(t9 + cyc(3) + Time::us(1), &p);
        assert_eq!(status::COUNT.get(status_at(&mut l, t9 + cyc(3) + Time::us(1), &[(MCP, 1)])), (c + 1) % 8);
    }

    fn expected(v_adc: f64, cycle: u64, ch: u64) -> u64 {
        ((v_adc / 5.0 * 1024.0).floor() as i64 + conv_error(7, cycle * 4 + ch)).clamp(0, 1023) as u64
    }

    #[test]
    fn fv_count_follows_the_data_sheet_transfer_function() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        let rtot = 61.9 * 113.0 / (61.9 + 113.0); // sensor B, TGEN = 1 (§4.9)
        let keep = [(SAMP, 0b010)]; // Gsa = 2
        status_at(&mut l, Time::us(100), &keep);
        for (k, ip) in [(1u64, 1.0e-3), (2, -2.0e-3), (3, 0.3e-3)] {
            p.fv = 2.5 - ip * rtot; // REF2 + (−I)·Rtot
            let t = cyc(k as i64) + Time::ms(5);
            l.advance(t, &p);
            let s = status_at(&mut l, t, &keep);
            let nominal = (512.0 + 2.0 * -ip * rtot / 5.0 * 1024.0).floor() as i64;
            let want = (nominal + conv_error(7, k * 4 + 3)).clamp(0, 1023) as u64;
            assert_eq!(status::FV.get(s), want, "I = {ip}");
        }
    }

    #[test]
    fn inrc_and_rct2_counts_follow_the_data_sheet() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        l.advance(Time::ms(5), &p);
        let s = status_at(&mut l, Time::ms(5), &[(ITPT, 30), (INRCGAIN, 1)]);
        assert_eq!(status::RCAMP.get(s), expected(4.2 * 0.45, 0, 2));
        assert_eq!(status::RCIMP1.get(s), expected(4.2 * 0.3, 0, 0));
        assert_eq!(status::RCIMP2.get(s), status::RCIMP1.get(s), "ITPT = 0: no pulse");
        l.advance(CYCLE + Time::ms(5), &p);
        let s = status_at(&mut l, CYCLE + Time::ms(5), &[]);
        assert_eq!(status::RCAMP.get(s), expected(2.1 * 0.45, 1, 2), "INRCGAIN = 1");
        assert_eq!(status::RCIMP1.get(s), expected(4.2 * 0.3, 1, 0));
        assert_eq!(status::RCIMP2.get(s), expected(4.2 * 0.2, 1, 1));
    }

    #[test]
    fn conversion_error_is_deterministic_within_two_counts() {
        let mut seen = [false; 5];
        for i in 0..1000 {
            let e = conv_error(42, i);
            assert_eq!(e, conv_error(42, i));
            assert!((-2..=2).contains(&e));
            seen[(e + 2) as usize] = true;
        }
        assert_eq!(seen, [true; 5]);
        assert!((0..100).any(|i| conv_error(1, i) != conv_error(2, i)));
    }

    /// Times at which the RCT1 switch closes and opens during the cycle starting at `start`.
    fn rct1_pulse(l: &mut L9780, start: Time, p: &Pins) -> (Time, Time) {
        l.advance(start, p);
        let mut edges = Vec::new();
        let mut closed = l.rct1_closed();
        while let Some(t) = l.next_event().filter(|&t| t < start + Time::ms(5)) {
            l.advance(t, p);
            if l.rct1_closed() != closed {
                closed = l.rct1_closed();
                edges.push(t);
            }
        }
        assert_eq!(edges.len(), 2, "{edges:?}");
        (edges[0], edges[1])
    }

    #[test]
    fn itpt_below_25_acts_as_25_and_echoes_as_sent() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        status_at(&mut l, Time::us(100), &[(ITPT, 10)]);
        let (close, open) = rct1_pulse(&mut l, CYCLE, &p);
        assert_eq!(open - close, tosc(50));
        assert_eq!(close, CYCLE + tosc(74), "after td1 + tspl + tAD");
        assert_eq!(ITPT.get(echo_at(&mut l, CYCLE + Time::ms(6), &[(ITPT, 40)])), 10);
        let (close, open) = rct1_pulse(&mut l, cyc(2), &p);
        assert_eq!(open - close, tosc(80));
        assert_eq!(ITPT.get(echo_at(&mut l, cyc(2) + Time::ms(6), &[(ITPT, 40)])), 40);
    }

    #[test]
    fn heater_gate_follows_pw_inverted_and_holds_while_measuring() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        assert!(!l.hg_on(), "PW starts high: heater off");
        l.set_pw(Time::us(100), false, &p);
        assert!(l.hg_on());
        // Defaults: the measurement runs 212 TOSC = 53 µs from the cycle start.
        l.set_pw(CYCLE + Time::us(10), true, &p);
        assert!(l.hg_on(), "frozen during the measurement");
        l.advance(CYCLE + Time::us(52), &p);
        assert!(l.hg_on());
        l.advance(CYCLE + Time::us(54), &p);
        assert!(!l.hg_on());
    }

    #[test]
    fn heater_short_to_battery_latches_the_gate_off_after_stbhft() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        let keep = [(STBHFT, 0b11)]; // 20–21 TOSC
        status_at(&mut l, Time::us(100), &keep);
        p.hd_on = 5.0; // drain high while the gate is on
        let t1 = Time::us(200);
        l.set_pw(t1, false, &p);
        l.advance(t1 + tosc(20), &p);
        assert!(l.hg_on());
        l.advance(t1 + tosc(21), &p);
        assert!(!l.hg_on());
        let s = status_at(&mut l, Time::us(300), &keep);
        assert_eq!((status::STBH.get(s), status::STGH.get(s), status::OCH.get(s)), (1, 0, 0));
        // The gate stays off until CLEARFLT; a present short re-latches after the filter.
        status_at(&mut l, Time::us(400), &[(STBHFT, 0b11), (CLEARFLT, 1)]);
        assert!(l.hg_on());
        l.advance(Time::us(400) + tosc(21), &p);
        assert!(!l.hg_on());
        // Default STBHFT = 00: 80–81 TOSC.
        status_at(&mut l, Time::us(500), &[(CLEARFLT, 1)]);
        l.advance(Time::us(500) + tosc(80), &p);
        assert!(l.hg_on());
        l.advance(Time::us(500) + tosc(81), &p);
        assert!(!l.hg_on());
    }

    #[test]
    fn heater_short_to_ground_runs_the_open_load_test() {
        for (src_v, och, stgh) in [(4.5, 1, 0), (0.0, 0, 1)] {
            let mut l = L9780::new(cfg(), Time::ZERO);
            let mut p = healthy();
            p.hd_off = 1.0; // drain low while the gate is off
            p.hd_off_source = src_v; // 4.5 V: open heater (source current lifts HD); 0 V: short to ground
            l.advance(Time::us(100), &healthy());
            l.advance(Time::us(100), &p);
            l.advance(Time::us(100) + tosc(1023), &p);
            assert!(!l.hd_source_on());
            l.advance(Time::us(100) + tosc(1024), &p);
            assert!(l.hd_source_on(), "open-load test: HD source current on");
            let s = status_at(&mut l, Time::us(500), &[]);
            assert_eq!((status::OCH.get(s), status::STGH.get(s), status::STBH.get(s)), (och, stgh, 0));
            l.set_pw(Time::us(600), false, &p);
            assert!(!l.hg_on(), "gate latched off");
        }
        // Open heater: OCH; repaired + CLEARFLT: cleared, HD sink back, HG follows PW again.
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut open = healthy();
        (open.hd_off, open.hd_off_source) = (1.0, 4.5);
        l.advance(Time::us(100), &healthy());
        l.advance(Time::us(100), &open);
        l.advance(Time::us(500), &open);
        assert_eq!(status::OCH.get(status_at(&mut l, Time::us(500), &[])), 1);
        let ok = healthy(); // drain at Vbat with the gate off, sink or source alike
        l.advance(Time::us(600), &ok);
        status_at(&mut l, Time::us(600), &[(CLEARFLT, 1)]);
        l.advance(Time::us(700), &ok);
        let s = status_at(&mut l, Time::us(700), &[]);
        assert_eq!((status::OCH.get(s), status::STGH.get(s)), (0, 0));
        assert!(!l.hd_source_on());
        l.set_pw(Time::us(800), false, &ok);
        assert!(l.hg_on(), "HG follows PW again");
        // Still open + CLEARFLT: cleared, then re-detected through STGH (1024 TOSC) and the open-load test.
        l.set_pw(Time::us(900), true, &open);
        l.advance(Time::ms(2), &open);
        assert_eq!(status::OCH.get(status_at(&mut l, Time::ms(2), &[])), 1);
        let t = Time::ms(3);
        l.advance(t, &open);
        status_at(&mut l, t, &[(CLEARFLT, 1)]);
        l.advance(t, &open);
        assert!(!l.hd_source_on());
        assert_eq!(status::OCH.get(status_at(&mut l, t + Time::us(10), &[])), 0);
        l.advance(t + tosc(1023), &open);
        assert!(!l.hd_source_on());
        l.advance(t + tosc(1024), &open);
        assert!(l.hd_source_on());
        assert_eq!(status::OCH.get(status_at(&mut l, t + Time::us(300), &[])), 1);
    }

    #[test]
    fn sequencing_needs_vccsen_among_the_changes() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        // VCCSPD off and INRCPD on together, VCCS untouched: both at the cycle start, no 4 TOSC delay.
        status_at(&mut l, Time::us(100), &[(VCCSPD, 0), (INRCPD, 1)]);
        l.advance(CYCLE, &p);
        assert!(!l.vccs_pd_on() && l.inrc_pd_on());
    }

    #[test]
    fn sensor_short_to_battery_latches_pg_and_vccs_off() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        let keep = [(VCCSEN, 1), (VCCSPD, 0), (PG1EN, 1), (ITPT, 30)];
        status_at(&mut l, Time::us(100), &keep);
        l.advance(CYCLE + Time::ms(1), &p);
        assert!(l.vccs_on() && l.pg1_on());
        p.inrc = 3.5; // above 0.64·VCCA
        let t = CYCLE + Time::ms(2);
        l.advance(t, &p);
        assert!(!l.vccs_pd_on());
        l.advance(t + tosc(20), &p);
        assert!(l.vccs_on());
        l.advance(t + tosc(21), &p);
        assert!(!l.vccs_on() && !l.pg1_on());
        let s = status_at(&mut l, t + Time::us(100), &keep);
        assert_eq!((status::STBS1.get(s), status::STBS2.get(s), status::STBS3.get(s)), (0, 1, 0));
        // No impedance pulse while latched.
        l.advance(cyc(2) + Time::ms(1), &p);
        let s = status_at(&mut l, cyc(2) + Time::ms(1), &keep);
        assert_eq!(status::RCIMP2.get(s), status::RCIMP1.get(s));
        // SR only counts while a PG is on.
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        p.sr = 1.0;
        l.advance(Time::us(100), &p);
        l.advance(Time::us(200), &p);
        let s = status_at(&mut l, Time::us(200), &[]);
        assert_eq!((status::STBS1.get(s), status::STBS2.get(s), status::STBS3.get(s)), (0, 0, 0));
        status_at(&mut l, Time::us(300), &[(PG2EN, 1)]);
        l.advance(Time::us(310), &p);
        l.advance(Time::us(400), &p);
        let s = status_at(&mut l, Time::us(400), &[(PG2EN, 1)]);
        assert_eq!(status::STBS1.get(s), 1);
        assert!(!l.pg2_on());
        // SNS above 2.7 V, or OUT/TG above VCCA + 30 mV, gives STBS3.
        for (sns, out_tg) in [(3.0, 3.0), (0.5, 5.1)] {
            let mut l = L9780::new(cfg(), Time::ZERO);
            let mut p = healthy();
            p.sns = sns;
            p.out_tg = out_tg;
            l.advance(Time::us(100), &p);
            l.advance(Time::us(200), &p);
            let s = status_at(&mut l, Time::us(200), &[]);
            assert_eq!((status::STBS1.get(s), status::STBS2.get(s), status::STBS3.get(s)), (0, 0, 1));
        }
    }

    #[test]
    fn stgsns_sets_near_lambda_1_without_other_faults() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut p = healthy();
        p.sns = 0.01; // pump current near zero
        p.clamp = true;
        l.advance(Time::us(100), &p);
        l.advance(Time::us(200), &p);
        let s = status_at(&mut l, Time::us(200), &[]);
        assert_eq!(status::STGSNS.get(s), 1);
        assert_eq!(status::CLAMP.get(s), 1);
        let others = [status::STBS1, status::STBS2, status::STBS3, status::OCH, status::STBH, status::STGH,
            status::STGRC, status::SPIF1];
        assert!(others.iter().all(|f| f.get(s) == 0), "{s:#018x}");
    }

    #[test]
    fn snc_mid_cycle_aborts_and_idles() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        l.advance(Time::us(10), &p);
        status_at(&mut l, Time::us(10), &[(SNC, 1)]);
        l.advance(Time::us(10), &p);
        assert_eq!(l.next_event(), None, "idle: SY not wired");
        l.advance(cyc(3), &p);
        let s = status_at(&mut l, cyc(3), &[(SNC, 1), (MCP, 2)]);
        assert_eq!((status::COUNT.get(s), status::RCAMP.get(s)), (0, 0), "conversions discarded");
        let e = echo_at(&mut l, cyc(3) + Time::us(20), &[(SNC, 1), (MCP, 2)]);
        assert_eq!((SNC.get(e), MCP.get(e)), (1, 0), "MCP reads 00 in synchronous mode");
        // Back to free running: a cycle starts at once.
        let t = cyc(3) + Time::us(100);
        status_at(&mut l, t, &[]);
        l.advance(t + CYCLE + Time::us(1), &p);
        let s = status_at(&mut l, t + CYCLE + Time::us(1), &[]);
        assert_eq!(status::COUNT.get(s), 1);
        assert_ne!(status::RCAMP.get(s), 0);
    }

    #[test]
    fn vccsen_with_pull_downs_is_sequenced_by_4_tosc() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let p = healthy();
        status_at(&mut l, Time::us(100), &[(VCCSEN, 1), (VCCSPD, 0)]);
        l.advance(CYCLE, &p);
        assert!(!l.vccs_pd_on() && !l.vccs_on(), "pull-down off first");
        l.advance(CYCLE + tosc(3), &p);
        assert!(!l.vccs_on());
        l.advance(CYCLE + tosc(4), &p);
        assert!(l.vccs_on());
        status_at(&mut l, CYCLE + Time::us(100), &[(INRCPD, 1)]);
        l.advance(cyc(2), &p);
        assert!(!l.vccs_on() && !l.inrc_pd_on() && !l.vccs_pd_on(), "VCCS off first");
        l.advance(cyc(2) + tosc(4), &p);
        assert!(l.inrc_pd_on() && l.vccs_pd_on());
    }

    #[test]
    fn daisy_chain_shifts_input_out_after_the_output_register() {
        let mut l = L9780::new(cfg(), Time::ZERO);
        let mut tx = vec![0xA5];
        tx.extend(word(&[(REG, 1)]).to_be_bytes());
        let rx = l.frame(&tx, Time::us(1));
        assert_eq!(rx.len(), 9);
        let s = u64::from_be_bytes(rx[..8].try_into().unwrap());
        assert_eq!(status::CB.get(s), 0b10);
        assert_eq!(rx[8], 0xA5);
        assert_eq!(xfer(&mut l, word(&[]), Time::us(10)), word(&[(REG, 1)]), "the last 64 bits are the command");
    }
}
