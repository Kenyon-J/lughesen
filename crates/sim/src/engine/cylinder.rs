//! Single-zone cylinder. Local angle φ in [−360, 360), 0 = compression TDC. Intake stroke at manifold pressure; the
//! closed cycle from IVC to EVO integrated with the first law (Heun RK2, 0.25° sub-steps): Wiebe heat release less
//! the Woschni wall heat flux; exhaust stroke at back-pressure.
use super::geometry::Geometry;
use super::knock::R_GAS;

pub const P_ATM: f64 = 101_325.0;
/// Spark window around compression TDC (local degrees).
pub const WINDOW: (f64, f64) = (-90.0, 30.0);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Misfire {
    #[default]
    None,
    NoSpark,
    /// Spark into a cylinder that received no fuel (fuel cut or before the first fuelled cycle): nothing burns
    /// and nothing unburnt is exhausted, so it is logged but is not a misfire.
    NoFuel,
    WeakSpark,
    Lean,
    Rich,
}

impl Misfire {
    /// A real misfire: fuel went in and did not burn.
    pub fn counts(self) -> bool {
        !matches!(self, Misfire::None | Misfire::NoFuel)
    }
    pub fn code(self) -> f64 {
        match self {
            Misfire::None => 0.0,
            Misfire::NoSpark => 1.0,
            Misfire::NoFuel => 0.0,
            Misfire::WeakSpark => 6.0,
            Misfire::Lean => 4.0,
            Misfire::Rich => 5.0,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Misfire::None => "",
            Misfire::NoSpark => "no_spark",
            Misfire::NoFuel => "no_fuel",
            Misfire::WeakSpark => "weak_spark",
            Misfire::Lean => "lean",
            Misfire::Rich => "rich",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Burn {
    pub soc: f64,
    pub dur: f64,
    pub q: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Charge {
    pub m_air: f64,
    pub m_fuel: f64,
    /// Residual gas mass fraction of the trapped charge.
    pub residual: f64,
}

impl Charge {
    /// Trapped mass: fresh air and fuel plus the residual gas, kg.
    pub fn trapped(&self) -> f64 { (self.m_air + self.m_fuel) / (1.0 - self.residual) }
}

#[derive(Clone, Copy, Debug)]
pub struct Wiebe {
    pub a: f64,
    pub m: f64,
}

impl Wiebe {
    /// Mass fraction burned at normalised angle x = (φ − soc) / duration.
    pub fn xb(&self, x: f64) -> f64 {
        if x <= 0.0 { 0.0 } else { 1.0 - (-self.a * x.powf(self.m + 1.0)).exp() }
    }
    /// d xb / dx.
    pub fn dxb(&self, x: f64) -> f64 {
        if x <= 0.0 {
            return 0.0;
        }
        // x^m; integer m (the usual m = 2) avoids powf in the hot loop
        let xm = if self.m.fract() == 0.0 && self.m >= 0.0 && self.m <= 8.0 { x.powi(self.m as i32) } else { x.powf(self.m) };
        self.a * (self.m + 1.0) * xm * (-self.a * xm * x).exp()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CylCtx {
    pub p_man: f64,
    pub p_exh: f64,
    pub ivc: f64,
    pub evo: f64,
    pub gamma: f64,
    pub wiebe: Wiebe,
    /// Exhaust valve closing (local degrees, near −360 + EVC ATDC).
    pub evc: f64,
    /// Seconds per crank degree in the current step.
    pub s_per_deg: f64,
    /// Douaud–Eyzat `(ON/100)^3.402` times the engine's calibration factor.
    pub knock_tau: f64,
    /// Fresh charge temperature at IVC (manifold plus charge heating), K: the trapped temperature until the engine
    /// sets the cycle's charge (`Cylinder::trap`).
    pub t_ivc: f64,
    /// Multiplier on the Woschni coefficient (0 = adiabatic) and the wall temperature, K (`engine.heat.*`).
    pub woschni_scale: f64,
    pub t_wall: f64,
}

/// Woschni (1967) heat transfer coefficient, W/(m²·K), as given in Heywood, *Internal Combustion Engine
/// Fundamentals* §12.4: `h = 3.26 B^−0.2 p^0.8 T^−0.55 w^0.8` (B m, p kPa, T K, w m/s).
pub fn woschni_h(bore: f64, p: f64, t: f64, w: f64) -> f64 {
    3.26 * bore.powf(-0.2) * (p * 1e-3).powf(0.8) * t.powf(-0.55) * w.powf(0.8)
}

/// Woschni gas velocity constants (Heywood §12.4): C1 for compression and expansion, C2 (m/(s·K)) for combustion and
/// expansion (zero during compression).
const WOSCHNI_C1: f64 = 2.28;
/// Woschni C1 for the gas exchange (Heywood §12.4).
const WOSCHNI_C1_GAS_EXCHANGE: f64 = 6.18;
const WOSCHNI_C2: f64 = 3.24e-3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CylEvent {
    Ivc,
    WindowClosed,
    Evo,
    Evc,
}

/// End-gas autoignition found during a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Onset {
    /// Local angle.
    pub phi: f64,
    pub p: f64,
    /// Burned mass fraction at onset.
    pub xb: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Record {
    pub spark: Option<f64>,
    pub soc: Option<f64>,
    pub pmax: f64,
    pub pmax_deg: f64,
    pub work: f64,
    pub misfire: Misfire,
    pub spark_mj: f64,
    pub coil_a: f64,
    pub inj_dp_bar: f64,
    pub inj_vbat: f64,
    /// Knock onset (local degrees) and ringing (MAPO bar, mode-1 kHz at onset).
    pub knock_deg: Option<f64>,
    pub mapo_bar: f64,
    pub knock_khz: f64,
    /// Livengood–Wu integral times the cycle's scatter at the end of the burn (or EVO): the knock margin, ≥ 1 knocks.
    pub knock_index: f64,
    /// Heat to the walls over the closed cycle so far (IVC to EVO), J.
    pub q_wall: f64,
    /// Heat to the walls over the exhaust stroke (EVO to EVC), and from the walls into the charge over the intake
    /// stroke (TDC to IVC), J.
    pub q_wall_exh: f64,
    pub q_wall_in: f64,
}

#[derive(Clone, Debug)]
pub struct Cylinder {
    pub p: f64,
    /// Cylinder pressure at the last exhaust valve opening (closed-cycle value, before blowdown), Pa.
    pub p_evo: f64,
    pub burn: Option<Burn>,
    pub charge: Option<Charge>,
    pub rec: Record,
    /// Livengood–Wu integral since IVC, its last integrand (1/s), and whether it is still running.
    lw: f64,
    lw_f: f64,
    lw_on: bool,
    /// Trapped state at IVC: pressure (Pa), temperature (K), mass (kg).
    p_ivc: f64,
    t_ivc: f64,
    m_trap: f64,
    /// Per-cycle scatter: knock when the integral reaches `1 / lw_mult` (set by the engine at IVC).
    pub lw_mult: f64,
    pub onset: Option<Onset>,
    knock_seen: bool,
}

impl Default for Cylinder {
    fn default() -> Self { Self::new() }
}

impl Cylinder {
    pub fn new() -> Self {
        Cylinder { p: P_ATM, p_evo: P_ATM, burn: None, charge: None, rec: Record::default(),
            lw: 0.0, lw_f: 0.0, lw_on: false, p_ivc: P_ATM, t_ivc: 300.0, m_trap: 0.0, lw_mult: 1.0, onset: None, knock_seen: false }
    }

    /// Livengood–Wu integrand 1/τ (1/s) at pressure p, unburned gas compressed isentropically from IVC.
    fn lw_rate(&self, p: f64, c: &CylCtx) -> f64 {
        // below 15 bar the delay is ~0.4 s at least (~1e-4 of the threshold per degree): skipped, < 1 % of the integral
        if c.knock_tau <= 0.0 || p < 15e5 {
            return 0.0;
        }
        // the Douaud–Eyzat delay of `knock::ignition_delay_s` with one ln and two exp (hot loop)
        let lp = p.ln();
        let t_u = self.t_ivc * ((c.gamma - 1.0) / c.gamma * (lp - self.p_ivc.ln())).exp();
        (1.7 * (lp - P_ATM.ln()) - 3800.0 / t_u).exp() / (c.knock_tau * 17.68e-3)
    }

    /// Advance the integral over the closed part [a, b] ending at pressure `p_b`.
    fn knock_step(&mut self, a: f64, b: f64, p_a: f64, p_b: f64, c: &CylCtx) {
        if !self.lw_on || b <= a {
            return;
        }
        let f_b = self.lw_rate(p_b, c);
        let inc = 0.5 * (self.lw_f + f_b) * (b - a) * c.s_per_deg;
        let thr = 1.0 / self.lw_mult;
        if let Some(burn) = self.burn
            && self.onset.is_none()
            && !self.knock_seen
            && self.lw + inc >= thr
        {
            let x = if inc > 0.0 { ((thr - self.lw) / inc).clamp(0.0, 1.0) } else { 1.0 };
            // autoignition ahead of the flame is pre-ignition, not modelled: knock starts with the burn at the earliest
            let phi = (a + x * (b - a)).max(burn.soc).min(b);
            let y = (phi - a) / (b - a);
            let xb = c.wiebe.xb((phi - burn.soc) / burn.dur);
            if xb < 0.995 {
                self.onset = Some(Onset { phi, p: p_a + y * (p_b - p_a), xb });
            }
            // keep integrating to the end of the burn: the final value is the cycle's knock margin
            self.knock_seen = true;
        }
        self.lw += inc;
        self.lw_f = f_b;
        if self.burn.is_some_and(|br| b >= br.soc + br.dur) || b >= c.evo {
            self.lw_on = false;
        }
        self.rec.knock_index = self.lw * self.lw_mult;
    }

    /// Trapped mass of the closed cycle, kg.
    pub fn trapped_mass(&self) -> f64 { self.m_trap }

    /// Trapped temperature at IVC, K.
    pub fn t_ivc(&self) -> f64 { self.t_ivc }

    /// Set the cycle's charge at IVC, trapped at temperature `t_ivc` (the fresh charge mixed with the residual gas):
    /// the IVC pressure follows from the trapped mass, `p = m·R·T / V_IVC` (VE is fresh air over manifold density
    /// times displacement, so the cylinder may trap above manifold pressure where VE is high: inertial ram). The
    /// closed cycle is then re-run from IVC to `b`, the end of the step that crossed IVC. Start-up charges drawn
    /// only in part (ITB) are floored at half the manifold-pressure mass.
    pub fn trap(&mut self, g: &Geometry, c: &CylCtx, charge: Charge, t_ivc: f64, b: f64) {
        let v_ivc = g.volume(c.ivc);
        self.charge = Some(charge);
        self.t_ivc = t_ivc;
        self.m_trap = charge.trapped().max(0.5 * c.p_man * v_ivc / (R_GAS * t_ivc));
        self.p_ivc = self.m_trap * R_GAS * t_ivc / v_ivc;
        self.p = self.p_ivc;
        self.rec.q_wall = 0.0;
        self.lw = 0.0;
        self.lw_f = self.lw_rate(self.p_ivc, c);
        if b > c.ivc && b < c.evo {
            self.p = self.closed_pressure(g, c.ivc, b, c);
            self.lw_f = self.lw_rate(self.p, c);
            self.rec.work = 0.5 * (self.p_ivc + self.p) * (g.volume(b) - v_ivc);
        }
        self.rec.pmax = self.p;
    }

    /// Closed-cycle pressure at b, integrated from the pressure at a (`self.p`) with the first law:
    /// `dp/dφ = (γ−1)/V · (dQ_burn/dφ − dQ_wall/dφ) − γ p/V · dV/dφ`. Adds the wall heat to the record.
    fn closed_pressure(&mut self, g: &Geometry, a: f64, b: f64, c: &CylCtx) -> f64 {
        let mut p = self.p;
        if b <= a {
            return p;
        }
        let v_ivc = g.volume(c.ivc);
        let m = self.m_trap;
        // Woschni: mean piston speed from the step's speed; reference state at IVC; no heat transfer at standstill
        let heat = c.woschni_scale > 0.0 && c.s_per_deg > 0.0 && m > 0.0;
        let sp = if c.s_per_deg > 0.0 { g.stroke / (180.0 * c.s_per_deg) } else { 0.0 };
        let ln_mr = (m * R_GAS).ln();
        let t_r = self.p_ivc * v_ivc / (m * R_GAS);
        let c2_ref = WOSCHNI_C2 * g.vd * t_r / (self.p_ivc * v_ivc);
        let (ln_v_ivc, ln_p_ivc) = (v_ivc.ln(), self.p_ivc.ln());
        let h_pre = c.woschni_scale * 3.26 * g.bore.powf(-0.2) * c.s_per_deg;
        let burn = self.burn;
        // (dp/dφ, dQ_wall/dφ)
        let f = |phi: f64, p: f64| {
            let v = g.volume(phi);
            let dv = g.dv_ddeg(phi);
            let (dq, fired) = match burn {
                Some(br) if phi > br.soc => (br.q * c.wiebe.dxb((phi - br.soc) / br.dur) / br.dur, true),
                _ => (0.0, false),
            };
            let mut dqw = 0.0;
            if heat {
                let lv = v.ln();
                let lp = p.max(1.0).ln();
                let ln_t = lp + lv - ln_mr;
                let t = ln_t.exp();
                let mut w = WOSCHNI_C1 * sp;
                if fired {
                    // motored pressure: adiabatic polytropic from IVC (an approximation; a motored trace with the
                    // same wall heat would sit a little lower and raise the combustion term slightly)
                    let p_mot = (ln_p_ivc + c.gamma * (ln_v_ivc - lv)).exp();
                    w += c2_ref * (p - p_mot).max(0.0);
                }
                // h·dt per degree: 3.26 B^−0.2 (p kPa)^0.8 T^−0.55 w^0.8 · s/deg
                let h = h_pre * (0.8 * (p.max(1.0) * 1e-3 * w).ln() - 0.55 * ln_t).exp();
                let area = 2.0 * g.area + 4.0 * v / g.bore;
                dqw = h * area * (t - c.t_wall);
            }
            ((c.gamma - 1.0) / v * (dq - dqw) - c.gamma * p / v * dv, dqw)
        };
        let n = ((b - a) / 0.25).ceil().max(1.0) as usize;
        let h = (b - a) / n as f64;
        let mut phi = a;
        let mut qw = 0.0;
        for _ in 0..n {
            let (k1, w1) = f(phi, p);
            let (k2, w2) = f(phi + h, p + h * k1);
            p += h / 2.0 * (k1 + k2);
            qw += h / 2.0 * (w1 + w2);
            phi += h;
        }
        self.rec.q_wall += qw;
        p
    }

    /// The crank stands still at local angle `a`: this share of the trapped pressure leaks away past the rings. Returns the
    /// gas torque that is left (N·m).
    pub fn leak(&mut self, g: &Geometry, a: f64, share: f64) -> f64 {
        self.p += (P_ATM - self.p) * share;
        (self.p - P_ATM) * g.area * g.ds_dphi(a)
    }

    /// Advance from local angle a to b (a < b, no wrap). Returns the gas torque at b (N·m).
    pub fn step(&mut self, g: &Geometry, a: f64, b: f64, c: &CylCtx, ev: &mut Vec<CylEvent>) -> f64 {
        if a < c.ivc && c.ivc <= b {
            self.p = c.p_man;
            self.burn = None;
            self.charge = None;
            self.rec = Record::default();
            // until the engine traps the charge: manifold pressure at the fresh charge temperature
            self.p_ivc = c.p_man;
            self.t_ivc = c.t_ivc;
            self.m_trap = c.p_man * g.volume(c.ivc) / (R_GAS * c.t_ivc);
            self.lw = 0.0;
            self.lw_on = true;
            self.onset = None;
            self.knock_seen = false;
            self.lw_f = self.lw_rate(c.p_man, c);
            ev.push(CylEvent::Ivc);
        }
        let closed = b >= c.ivc && b < c.evo;
        let p_a = self.p;
        if a < c.evo && c.evo <= b {
            // the step ends past EVO at exhaust pressure: the gas leaves at the closed-cycle pressure at EVO, integrated
            // to EVO from the pressure at a (before `p` becomes the exhaust pressure)
            self.p_evo = self.closed_pressure(g, a.max(c.ivc), c.evo, c);
        }
        let p_b = if !closed {
            if b >= c.evo { c.p_exh } else { c.p_man }
        } else {
            self.closed_pressure(g, a.max(c.ivc), b, c)
        };
        if closed {
            let a0 = a.max(c.ivc);
            self.knock_step(a0, b, if a < c.ivc { c.p_man } else { p_a }, p_b, c);
            self.rec.work += 0.5 * (p_a + p_b) * (g.volume(b) - g.volume(a0));
            if p_b > self.rec.pmax {
                self.rec.pmax = p_b;
                self.rec.pmax_deg = b;
            }
        }
        self.p = p_b;
        if closed && a < WINDOW.1 && WINDOW.1 <= b {
            ev.push(CylEvent::WindowClosed);
        }
        if a < c.evo && c.evo <= b {
            ev.push(CylEvent::Evo);
        }
        if a < c.evc && c.evc <= b {
            ev.push(CylEvent::Evc);
        }
        (p_b - P_ATM) * g.area * g.ds_dphi(b)
    }
}

/// Woschni coefficient times area for gas at `p`, `t` in volume `v`, with gas velocity `w`; `scale` the multiplier.
fn woschni_ha(g: &Geometry, scale: f64, p: f64, t: f64, w: f64, v: f64) -> f64 {
    scale * woschni_h(g.bore, p, t, w) * (2.0 * g.area + 4.0 * v / g.bore)
}

/// Volume at local angle φ, any cycle (the exhaust stroke runs past +360°).
fn volume_any(g: &Geometry, phi: f64) -> f64 { g.volume((phi + 360.0).rem_euclid(720.0) - 360.0) }

/// The exhaust process of one cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExhaustStroke {
    /// Mass-averaged temperature of the gas leaving the cylinder over EVO→EVC, K.
    pub t_out: f64,
    /// Gas temperature left in the cylinder at EVC (the residual), K.
    pub t_evc: f64,
    /// Heat to the walls over the stroke, J.
    pub q_wall: f64,
}

/// Exhaust process from EVO (`p_evo`, trapped mass `m`) to EVC at exhaust pressure: isentropic blowdown at EVO
/// (the mass leaving meanwhile at `T_evo·(p/p_evo)^((γ−1)/γ)`, mass-averaged in closed form), then displacement at
/// constant pressure with Woschni wall heat (C1 = 6.18, C2 = 0; Heywood §12.4) cooling the gas in the cylinder,
/// `m·cp·dT = −dQ`; the gas leaves at the cylinder temperature. One-degree explicit steps at the current speed.
pub fn exhaust_stroke(g: &Geometry, c: &CylCtx, p_evo: f64, m: f64) -> ExhaustStroke {
    let gm = c.gamma;
    let k = (gm - 1.0) / gm;
    let v_evo = g.volume(c.evo);
    let t_evo = p_evo * v_evo / (m * R_GAS);
    let u = (c.p_exh / p_evo).min(1.0);
    // blowdown: m(p) = m_evo·u^(1/γ) and T·dm = T_evo·m_evo/γ·du, so the leaving mass and its Σ T·dm
    let (mut m_out, mut tm_out) = (m * (1.0 - u.powf(1.0 / gm)), t_evo * m / gm * (1.0 - u));
    let mut t = t_evo * u.powf(k);
    let mut m_cyl = m - m_out;
    let cp = gm * R_GAS / (gm - 1.0);
    let sp = if c.s_per_deg > 0.0 { g.stroke / (180.0 * c.s_per_deg) } else { 0.0 };
    let heat = c.woschni_scale > 0.0 && c.s_per_deg > 0.0;
    let (a, b) = (c.evo, c.evc + 720.0);
    let n = (b - a).ceil().max(1.0) as usize;
    let h = (b - a) / n as f64;
    let mut q = 0.0;
    let mut v = v_evo;
    for i in 0..n {
        let v1 = volume_any(g, a + (i + 1) as f64 * h);
        let dq = if heat { woschni_ha(g, c.woschni_scale, c.p_exh, t, WOSCHNI_C1_GAS_EXCHANGE * sp, v) * (t - c.t_wall) * h * c.s_per_deg } else { 0.0 };
        // the gas leaving is displaced by the piston: the mass in the cylinder scales with V (the wall-cooling change of
        // density over the step is neglected, second order)
        t = (t - dq / (m_cyl * cp)).max(c.t_wall.min(t));
        q += dq;
        let m1 = (m_cyl * v1 / v).min(m_cyl);
        let dm = m_cyl - m1;
        m_out += dm;
        tm_out += dm * t;
        m_cyl = m1;
        v = v1;
    }
    ExhaustStroke { t_out: if m_out > 0.0 { tm_out / m_out } else { t }, t_evc: t, q_wall: q }
}

/// Intake stroke from TDC to IVC at manifold pressure: the residual (`x_r`·`m` at `t_res`) and the fresh charge
/// (`t_fresh`, flowing in with the piston's displacement) mix by enthalpy, `cp·d(m·T) = cp·T_fresh·dm + dQ`, while
/// the walls heat the charge (Woschni, C1 = 6.18). Returns the temperature at IVC and the heat taken in, J.
pub fn intake_stroke(g: &Geometry, c: &CylCtx, m: f64, x_r: f64, t_res: f64, t_fresh: f64) -> (f64, f64) {
    let cp = c.gamma * R_GAS / (c.gamma - 1.0);
    let sp = if c.s_per_deg > 0.0 { g.stroke / (180.0 * c.s_per_deg) } else { 0.0 };
    let heat = c.woschni_scale > 0.0 && c.s_per_deg > 0.0;
    let (a, b) = (-360.0, c.ivc);
    let n = (b - a).ceil().max(1.0) as usize;
    let h = (b - a) / n as f64;
    let rise = (g.volume(-180.0) - g.vc).max(1e-12);
    let m_fresh = m * (1.0 - x_r);
    let (mut mc, mut tm) = (m * x_r, m * x_r * t_res);
    let mut q = 0.0;
    for i in 0..n {
        let (p0, p1) = (a + i as f64 * h, a + (i + 1) as f64 * h);
        let (v0, v1) = (g.volume(p0), g.volume(p1));
        let dm = m_fresh * ((v1 - v0).max(0.0) / rise);
        let t = if mc > 0.0 { tm / mc } else { t_fresh };
        let dq = if heat && mc > 0.0 { woschni_ha(g, c.woschni_scale, c.p_man, t, WOSCHNI_C1_GAS_EXCHANGE * sp, v0) * (c.t_wall - t) * h * c.s_per_deg } else { 0.0 };
        q += dq;
        mc += dm;
        tm += t_fresh * dm + dq / cp;
    }
    let t_end = if mc > 0.0 { tm / mc } else { t_fresh };
    (t_end, q)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx() -> CylCtx {
        CylCtx { p_man: 95_000.0, p_exh: 1.05 * P_ATM, ivc: -118.0, evo: 124.0, gamma: 1.3, wiebe: Wiebe { a: 5.0, m: 2.0 },
            evc: -340.0, s_per_deg: 1.0 / 18_000.0, knock_tau: 0.84, t_ivc: 330.0, woschni_scale: 1.0, t_wall: 450.0 }
    }

    fn run(cyl: &mut Cylinder, g: &Geometry, c: &CylCtx, burn: Option<Burn>) -> (f64, Vec<CylEvent>) {
        let mut ev = Vec::new();
        let mut work = 0.0;
        let mut phi = -360.0;
        while phi < 359.5 {
            if phi == -118.0 {
                cyl.burn = burn;
            }
            let t = cyl.step(g, phi, phi + 1.0, c, &mut ev);
            work += t * 1f64.to_radians();
            phi += 1.0;
        }
        (work, ev)
    }

    #[test]
    fn motoring_peak_is_polytropic() {
        let g = Geometry::new(93.0, 72.0, 130.55, 9.7, 6);
        let mut c = ctx();
        c.woschni_scale = 0.0; // adiabatic: exactly the polytropic compression
        let mut cyl = Cylinder::new();
        let (_, ev) = run(&mut cyl, &g, &c, None);
        assert_eq!(ev, vec![CylEvent::Evc, CylEvent::Ivc, CylEvent::WindowClosed, CylEvent::Evo]);
        assert!(cyl.onset.is_none(), "no knock without a burn");
        let expect = c.p_man * (g.volume(c.ivc) / g.volume(0.0)).powf(1.3);
        assert!((cyl.rec.pmax / expect - 1.0).abs() < 0.01, "{} vs {expect}", cyl.rec.pmax);
        assert!(cyl.rec.pmax_deg.abs() <= 1.0);
    }

    #[test]
    fn wiebe_integrates_to_its_burned_fraction() {
        let w = Wiebe { a: 5.0, m: 2.0 };
        let n = 4000;
        let s: f64 = (0..n).map(|i| w.dxb((i as f64 + 0.5) / n as f64) / n as f64).sum();
        assert!((s - w.xb(1.0)).abs() < 1e-4);
    }

    #[test]
    fn combustion_does_positive_work_and_raises_peak() {
        let g = Geometry::new(93.0, 72.0, 130.55, 9.7, 6);
        let c = ctx();
        let (w_motor, _) = run(&mut Cylinder::new(), &g, &c, None);
        let mut cyl = Cylinder::new();
        let (w_fired, _) = run(&mut cyl, &g, &c, Some(Burn { soc: -20.0, dur: 50.0, q: 1200.0 }));
        assert!(w_fired > w_motor + 200.0, "{w_fired} vs {w_motor}");
        assert!(cyl.rec.pmax > 3.0e6 && cyl.rec.pmax_deg > 0.0 && cyl.rec.pmax_deg < 30.0, "{:?}", cyl.rec);
    }

    #[test]
    fn pressure_at_evo_is_the_closed_cycle_value_even_mid_burn() {
        let g = Geometry::new(99.0, 92.0, 154.0, 10.25, 8);
        let c = ctx();
        let p_evo = |burn: Burn| {
            let mut cyl = Cylinder::new();
            run(&mut cyl, &g, &c, Some(burn));
            cyl.p_evo
        };
        let on_time = p_evo(Burn { soc: -20.0, dur: 50.0, q: 1700.0 });
        // heavy retard: still burning at EVO (124°), and in the step that crosses it
        let late = p_evo(Burn { soc: 80.0, dur: 60.0, q: 1700.0 });
        // the same late burn with EVO landing exactly on a step end (no partial step)
        let mut c2 = c;
        c2.evo = 123.0;
        let mut cyl = Cylinder::new();
        run(&mut cyl, &g, &c2, Some(Burn { soc: 80.0, dur: 60.0, q: 1700.0 }));
        assert!(on_time > c.p_exh && late > on_time, "on time {on_time}, late {late}");
        // the pressure at 123° from the aligned run, expanded polytropically by one degree, is close to the value at 124°
        let back = cyl.p_evo * (g.volume(123.0) / g.volume(124.0)).powf(c.gamma);
        assert!((late / back - 1.0).abs() < 0.05, "late {late} vs {back}");
    }

    #[test]
    fn woschni_coefficient_by_hand() {
        // Heywood §12.4: h = 3.26 B^-0.2 p^0.8 T^-0.55 w^0.8 (B m, p kPa, T K, w m/s)
        let h = woschni_h(0.099, 4.0e6, 2000.0, 15.0);
        let hand = 3.26 * 0.099f64.powf(-0.2) * 4000f64.powf(0.8) * 2000f64.powf(-0.55) * 15f64.powf(0.8);
        assert!((h / hand - 1.0).abs() < 1e-12, "{h} vs {hand}");
        assert!((500.0..3000.0).contains(&h), "{h}");
    }

    #[test]
    fn wall_heat_lowers_the_motoring_peak() {
        let g = Geometry::new(93.0, 72.0, 130.55, 9.7, 6);
        let c = ctx();
        let mut cyl = Cylinder::new();
        run(&mut cyl, &g, &c, None);
        let poly = c.p_man * (g.volume(c.ivc) / g.volume(0.0)).powf(1.3);
        let drop = 1.0 - cyl.rec.pmax / poly;
        println!("motoring peak {:.2} bar vs polytropic {:.2} bar; wall heat {:.2} J", cyl.rec.pmax / 1e5, poly / 1e5, cyl.rec.q_wall);
        // the charge gains heat from the walls early in compression and loses it near TDC: a small net loss
        assert!((0.0005..0.06).contains(&drop), "{drop}");
        assert!(cyl.rec.q_wall > 0.0);
    }

    #[test]
    fn wall_heat_is_a_plausible_share_and_larger_at_low_speed() {
        let g = Geometry::new(99.0, 92.0, 154.0, 10.25, 8);
        let share = |rpm: f64| {
            let mut c = ctx();
            c.p_man = P_ATM;
            c.s_per_deg = 1.0 / (6.0 * rpm);
            let mut cyl = Cylinder::new();
            let (w, _) = run(&mut cyl, &g, &c, Some(Burn { soc: -20.0, dur: 50.0, q: 2000.0 }));
            (cyl.rec.q_wall / 2000.0, w)
        };
        let (lo, w_lo) = share(1000.0);
        let (hi, w_hi) = share(6000.0);
        println!("wall heat over the closed cycle: {:.1} % at 1000 rpm, {:.1} % at 6000 rpm of the heat released", lo * 100.0, hi * 100.0);
        // Heywood ch. 12: heat transfer to the walls in the closed cycle is of order 10-30 % of the fuel energy
        assert!((0.05..0.35).contains(&hi) && (0.05..0.40).contains(&lo), "{lo} {hi}");
        assert!(lo > hi && w_lo < w_hi, "more time per cycle at low speed: {lo} vs {hi}");
    }

    #[test]
    fn exhaust_stroke_blowdown_average_and_wall_cooling() {
        let g = Geometry::new(99.0, 92.0, 154.0, 10.25, 8);
        let mut c = ctx();
        c.evc = -345.0;
        let m = 0.8e-3;
        let p_evo = 4.0e5;
        let t_evo = p_evo * g.volume(c.evo) / (m * R_GAS);
        let k = (c.gamma - 1.0) / c.gamma;
        let t_bd = t_evo * (c.p_exh / p_evo).powf(k);
        c.woschni_scale = 0.0;
        let ad = exhaust_stroke(&g, &c, p_evo, m);
        // adiabatic: the residual is the blowdown end state; the leaving gas averages between T_evo and T_bd
        assert!((ad.t_evc / t_bd - 1.0).abs() < 1e-9 && ad.q_wall == 0.0, "{ad:?}");
        assert!(ad.t_out > t_bd && ad.t_out < t_evo, "{ad:?}");
        c.woschni_scale = 1.0;
        let hot = exhaust_stroke(&g, &c, p_evo, m);
        println!("exhaust stroke: T_evo {t_evo:.0} K, blowdown {t_bd:.0} K; leaving {:.0} K, residual {:.0} K, wall {:.1} J", hot.t_out, hot.t_evc, hot.q_wall);
        assert!(hot.q_wall > 0.0 && hot.t_evc < ad.t_evc && hot.t_out < ad.t_out);
        assert!(hot.t_evc > c.t_wall);
    }

    #[test]
    fn intake_stroke_mixes_and_the_walls_heat_the_charge() {
        let g = Geometry::new(99.0, 92.0, 154.0, 10.25, 8);
        let mut c = ctx();
        c.woschni_scale = 0.0;
        let (t_mix, q0) = intake_stroke(&g, &c, 0.7e-3, 0.1, 900.0, 310.0);
        // adiabatic: plain enthalpy mixing
        assert!((t_mix - (0.9 * 310.0 + 0.1 * 900.0)).abs() < 1e-6 && q0 == 0.0, "{t_mix}");
        c.woschni_scale = 1.0;
        let (t, q) = intake_stroke(&g, &c, 0.7e-3, 0.0, 310.0, 310.0);
        println!("intake stroke wall heating of a fresh charge: +{:.1} K, {q:.2} J", t - 310.0);
        assert!(q > 0.0 && t > 310.0 && t < 450.0);
    }

    #[test]
    fn advance_and_octane_bring_knock_on() {
        let g = Geometry::new(99.0, 92.0, 154.0, 10.25, 8);
        let mut c = ctx();
        c.p_man = P_ATM;
        let onset = |c: &CylCtx, spark: f64| {
            let mut cyl = Cylinder::new();
            run(&mut cyl, &g, c, Some(Burn { soc: -spark, dur: 55.0, q: 1700.0 }));
            cyl.onset
        };
        let mild = onset(&c, 5.0);
        let hot = onset(&c, 40.0).expect("40 deg advance at WOT knocks");
        assert!(mild.is_none(), "{mild:?}");
        assert!(hot.xb < 0.98 && hot.phi > -40.0, "{hot:?}");
        c.knock_tau *= 4.0; // much higher octane
        assert!(onset(&c, 40.0).is_none_or(|o| o.phi > hot.phi));
    }
}
