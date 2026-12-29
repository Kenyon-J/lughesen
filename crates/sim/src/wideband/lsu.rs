//! The Bosch LSU 4.9 wideband sensor as the L9780 sees it: pump current from the gas at the tip (Bosch table,
//! temperature and pressure factors), the Nernst (reference) cell with its internal resistance, the pump loop that
//! holds the cavity at λ = 1, the FV filter, and the heater with one lumped ceramic temperature. Spec §4 / §6.
use super::l9780::{WbAnalog, L9780};
use crate::boardfile::WidebandBoard;
use crate::range::{Picker, Range};
use serde::Deserialize;

/// Ceramic temperature of the Bosch table and the Ri operating point, °C (TPI §3.4).
pub const T_OPERATING_C: f64 = 780.0;
/// Pressure of the Bosch table, bar (TPI §3: 1013 hPa).
pub const P_TABLE_BAR: f64 = 1.013;

/// Component file `components/sensors/lsu*.toml`. Sources per value are in the file.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LsuSpec {
    pub name: String,
    /// [λ, Ip mA] at 780 °C and 1013 hPa, ascending λ; the last row may be λ = inf (air).
    pub ip_table: Vec<[f64; 2]>,
    pub lambda_ip0: Range,
    pub lambda_ip0_span: Range,
    pub ip_temp_pct_per_100c: Range,
    /// [bar, %] ΔIp/Ip(1013 hPa) for λ > 1 and λ ≤ 1.
    pub p_factor_lean: Vec<[f64; 2]>,
    pub p_factor_rich: Vec<[f64; 2]>,
    /// [°C, Ω], ascending temperature.
    pub ri_table: Vec<[f64; 2]>,
    pub ri_tol_pct: Range,
    pub t_cells_open_c: Range,
    pub nernst_rich_v: Range,
    pub nernst_rich_dlambda: Range,
    pub r_heater_20c: Range,
    /// Heater resistance at 780 °C.
    pub r_heater_hot: Range,
    pub c_th_j_per_k: Range,
    pub g_gas_w_per_k: Range,
    pub g_hex_w_per_k: Range,
    /// Forced convection: W/K per sqrt(g/s) of exhaust mass flow.
    pub g_flow_w_per_k: Range,
    pub gas_t63_ms: Range,
    pub r_pump_ohm: Range,
    pub ip_limit_rich_ma: Range,
    pub ip_limit_lean_ma: Range,
    pub rtag_ohm: Range,
    pub source: String,
}

/// A sensor resolved for one run (SI units except where named).
#[derive(Clone, Debug)]
pub struct LsuParams {
    /// Table points by ascending u = 1/λ (air first): u, Ip mA.
    ip_u: Vec<f64>,
    ip_ma: Vec<f64>,
    /// The same points by ascending Ip, for the inverse.
    inv_ip: Vec<f64>,
    inv_u: Vec<f64>,
    /// λ at Ip = 0 after the shift.
    pub lambda_ip0: f64,
    /// Fractional Ip change per °C.
    ip_temp_per_c: f64,
    p_lean: Vec<[f64; 2]>,
    p_rich: Vec<[f64; 2]>,
    ri_t: Vec<f64>,
    ri_ln: Vec<f64>,
    ri_scale: f64,
    pub t_cells_open_c: f64,
    nernst_rich_v: f64,
    nernst_rich_dl: f64,
    r_heater_20c: f64,
    /// Heater temperature coefficient, 1/K.
    alpha_heater: f64,
    pub c_th_j_per_k: f64,
    pub g_gas_w_per_k: f64,
    pub g_hex_w_per_k: f64,
    pub g_flow_w_per_k: f64,
    pub gas_tau_s: f64,
    pub r_pump_ohm: f64,
    pub ip_limit_rich_a: f64,
    pub ip_limit_lean_a: f64,
    pub rtag_ohm: f64,
}

impl LsuSpec {
    pub fn load(path: &std::path::Path) -> anyhow::Result<Self> {
        use anyhow::Context;
        let text = std::fs::read_to_string(path).with_context(|| format!("{}: cannot read", path.display()))?;
        toml::from_str(&text).with_context(|| format!("{}: invalid LSU sensor file", path.display()))
    }

    /// Resolve every value through the picker as `<prefix>.<key>`.
    pub fn resolve(&self, prefix: &str, p: &mut Picker) -> anyhow::Result<LsuParams> {
        use anyhow::ensure;
        let name = &self.name;
        let t = &self.ip_table;
        ensure!(t.len() >= 2, "{name}: ip_table needs at least two rows");
        ensure!(t.windows(2).all(|w| w[1][0] > w[0][0] && w[1][1] > w[0][1]) && t[0][0] > 0.0,
            "{name}: ip_table must rise in λ (> 0) and in Ip");
        // λ where the table's Ip crosses zero: the point lambda_ip0 moves.
        let z = t.iter().position(|r| r[1] >= 0.0).filter(|&k| k > 0 && t[k][0].is_finite())
            .ok_or_else(|| anyhow::anyhow!("{name}: ip_table must cross Ip = 0 between finite rows"))?;
        let table_l0 = t[z - 1][0] + (0.0 - t[z - 1][1]) / (t[z][1] - t[z - 1][1]) * (t[z][0] - t[z - 1][0]);
        for (key, tab) in [("p_factor_lean", &self.p_factor_lean), ("p_factor_rich", &self.p_factor_rich), ("ri_table", &self.ri_table)] {
            ensure!(!tab.is_empty() && tab.windows(2).all(|w| w[1][0] > w[0][0]), "{name}: {key} must be ascending in its first column");
        }
        ensure!(self.ri_table.iter().all(|r| r[1] > 0.0) && self.ri_table.windows(2).all(|w| w[1][1] < w[0][1]),
            "{name}: ri_table must fall in resistance");

        let n = |key: &str| format!("{prefix}.{key}");
        let l0 = p.pick(&n("lambda_ip0"), &self.lambda_ip0);
        let span = p.pick_pos(&n("lambda_ip0_span"), &self.lambda_ip0_span);
        // Tent-weighted shift of the table's λ coordinates: the zero moves to l0, rows beyond ±span stay.
        let shifted: Vec<(f64, f64)> = t
            .iter()
            .map(|&[l, ip]| {
                let w = if l.is_finite() { (1.0 - (l - table_l0).abs() / span).max(0.0) } else { 0.0 };
                (phi(l + (l0 - table_l0) * w), ip)
            })
            .rev()
            .collect();
        ensure!(shifted.windows(2).all(|w| w[1].0 > w[0].0), "{name}: lambda_ip0 shift breaks the table's order");
        let ip_u: Vec<f64> = shifted.iter().map(|q| q.0).collect();
        let ip_ma: Vec<f64> = shifted.iter().map(|q| q.1).collect();

        let ip_temp_per_c = p.pick(&n("ip_temp_pct_per_100c"), &self.ip_temp_pct_per_100c) / 100.0 / 100.0;
        let ri_scale = 1.0 + p.pick(&n("ri_tol_pct"), &self.ri_tol_pct) / 100.0;
        let t_cells_open_c = p.pick(&n("t_cells_open_c"), &self.t_cells_open_c);
        let nernst_rich_v = p.pick_pos(&n("nernst_rich_v"), &self.nernst_rich_v);
        let nernst_rich_dl = p.pick_pos(&n("nernst_rich_dlambda"), &self.nernst_rich_dlambda);
        let r_heater_20c = p.pick_pos(&n("r_heater_20c"), &self.r_heater_20c);
        let r_heater_hot = p.pick_pos(&n("r_heater_hot"), &self.r_heater_hot);
        let mut pos = |key: &str, r: &Range| p.pick_pos(&n(key), r);
        let (c_th_j_per_k, g_gas_w_per_k) = (pos("c_th_j_per_k", &self.c_th_j_per_k), pos("g_gas_w_per_k", &self.g_gas_w_per_k));
        let (g_hex_w_per_k, g_flow_w_per_k) = (pos("g_hex_w_per_k", &self.g_hex_w_per_k), pos("g_flow_w_per_k", &self.g_flow_w_per_k));
        let (gas_tau_s, r_pump_ohm) = (pos("gas_t63_ms", &self.gas_t63_ms) * 1e-3, pos("r_pump_ohm", &self.r_pump_ohm));
        let ip_limit_rich_a = p.pick(&n("ip_limit_rich_ma"), &self.ip_limit_rich_ma) * 1e-3;
        let ip_limit_lean_a = p.pick(&n("ip_limit_lean_ma"), &self.ip_limit_lean_ma) * 1e-3;
        let rtag_ohm = p.pick_pos(&n("rtag_ohm"), &self.rtag_ohm);
        Ok(LsuParams {
            inv_ip: ip_ma.iter().rev().copied().collect(),
            inv_u: ip_u.iter().rev().copied().collect(),
            ip_u,
            ip_ma,
            lambda_ip0: l0,
            ip_temp_per_c,
            p_lean: self.p_factor_lean.clone(),
            p_rich: self.p_factor_rich.clone(),
            ri_t: self.ri_table.iter().map(|r| r[0]).collect(),
            ri_ln: self.ri_table.iter().map(|r| r[1].ln()).collect(),
            ri_scale,
            t_cells_open_c,
            nernst_rich_v,
            nernst_rich_dl,
            r_heater_20c,
            alpha_heater: (r_heater_hot / r_heater_20c - 1.0) / (T_OPERATING_C - T_COLD_C),
            c_th_j_per_k,
            g_gas_w_per_k,
            g_hex_w_per_k,
            g_flow_w_per_k,
            gas_tau_s,
            r_pump_ohm,
            ip_limit_rich_a,
            ip_limit_lean_a,
            rtag_ohm,
        })
    }
}

/// Room temperature of the heater's cold resistance, °C (TPI §1.5).
const T_COLD_C: f64 = 20.0;
/// Nernst voltage at λ = 1, V (L9780 §4.5 / §4.7: the loop's target, 450 mV on INRC).
const V_STOICH: f64 = 0.45;
/// Oxygen fraction of air on the TPI §3.1 λ formula's scale (λ → ∞ at x = 1/4.77; TPI quotes 20.95 %).
const X_AIR: f64 = 1.0 / 4.77;
/// Gas constant, J/(mol·K), and Faraday constant, C/mol (CODATA).
const R_GAS: f64 = 8.314_462_618;
const FARADAY: f64 = 96_485.332_12;
/// VCCS limits (L9780 §4.9, Figure 7): drop on Rtot at most 1.8 V, SNS within −2 .. 2.4 V.
const VCCS_DROP_MAX_V: f64 = 1.8;
const SNS_MIN_V: f64 = -2.0;
const SNS_MAX_V: f64 = 2.4;
/// INRC clean current per CCS bit (bit 0 first), A: table 10 mid-range (−12.6..−15.4, −18..−22, −36..−44,
/// −72..−88 µA, sourced into the pin). Codes with several bits set are taken as the sum (table 10 lists single bits).
const CCS_A: [f64; 4] = [14e-6, 20e-6, 40e-6, 80e-6];
/// INRC pull-down with INRCPD = 1, A (table 10: 400-600 µA).
const INRC_PD_A: f64 = 500e-6;
/// HD diagnostic currents, A (table 12 / §5.4: sink 68-92 µA, source 160-220 µA).
const HD_SINK_A: f64 = 80e-6;
const HD_SOURCE_A: f64 = 190e-6;

/// 1/λ (0 for air).
fn phi(lambda: f64) -> f64 { if lambda.is_infinite() { 0.0 } else { 1.0 / lambda } }

/// Piecewise-linear y(x) through ascending `xs`, the end segments extended.
fn interp(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    let n = xs.len();
    if n == 1 {
        return ys[0];
    }
    let k = xs.partition_point(|&v| v < x).clamp(1, n - 1);
    ys[k - 1] + (x - xs[k - 1]) / (xs[k] - xs[k - 1]) * (ys[k] - ys[k - 1])
}

/// Piecewise-linear through ascending [x, y] rows, held at the ends.
fn interp_held(t: &[[f64; 2]], x: f64) -> f64 {
    let (first, last) = (t[0], t[t.len() - 1]);
    if x <= first[0] {
        return first[1];
    }
    if x >= last[0] {
        return last[1];
    }
    let k = t.partition_point(|r| r[0] < x);
    let (a, b) = (t[k - 1], t[k]);
    a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
}

impl LsuParams {
    /// Pump current at 780 °C and 1013 hPa, mA, for gas λ (`f64::INFINITY` = air).
    pub fn ip_static_ma(&self, lambda: f64) -> f64 { interp(&self.ip_u, &self.ip_ma, phi(lambda)) }

    /// The λ whose static pump current is `ip_ma` (inverse of `ip_static_ma`; air above the table's end).
    pub fn lambda_of_ip(&self, ip_ma: f64) -> f64 {
        let u = interp(&self.inv_ip, &self.inv_u, ip_ma);
        if u <= 0.0 { f64::INFINITY } else { 1.0 / u }
    }

    /// Ip temperature factor at ceramic temperature `t_c` (TPI §3.4).
    pub fn temp_factor(&self, t_c: f64) -> f64 { 1.0 + self.ip_temp_per_c * (t_c - T_OPERATING_C) }

    /// Ip pressure factor at absolute pressure `p_bar` (TPI §3.3), lean (Ip > 0) or rich curve.
    pub fn pressure_factor(&self, p_bar: f64, lean: bool) -> f64 {
        1.0 + interp_held(if lean { &self.p_lean } else { &self.p_rich }, p_bar) / 100.0
    }

    /// Pump current the sensor needs to hold its cavity at λ = 1, mA (unclipped).
    pub fn ip_ma(&self, lambda: f64, t_c: f64, p_bar: f64) -> f64 {
        let ip = self.ip_static_ma(lambda);
        ip * self.temp_factor(t_c) * self.pressure_factor(p_bar, ip > 0.0)
    }

    /// Nernst cell internal resistance, Ω; None while the cells are open circuit (cold).
    pub fn ri_ohm(&self, t_c: f64) -> Option<f64> {
        (t_c >= self.t_cells_open_c).then(|| interp(&self.ri_t, &self.ri_ln, t_c).exp() * self.ri_scale)
    }

    /// Nernst cell open-circuit voltage for cavity λ at ceramic temperature `t_c`, V. Lean: the Nernst equation
    /// RT/4F·ln(x_air/x) on the excess oxygen x(λ) of the TPI §3.1 formula, with a residual x0 that puts λ = 1 at
    /// 450 mV. Rich: rises from 450 mV to the plateau over `nernst_rich_dlambda` (estimate).
    pub fn nernst_v(&self, lambda: f64, t_c: f64) -> f64 {
        if lambda >= 1.0 {
            let k = R_GAS * (t_c + 273.15) / (4.0 * FARADAY);
            let x = if lambda.is_infinite() { X_AIR } else { (lambda - 1.0) / (4.77 * lambda + 1.0 / 3.0) };
            let x0 = X_AIR * (-V_STOICH / k).exp();
            k * (X_AIR / (x + x0)).ln()
        } else {
            V_STOICH + (self.nernst_rich_v - V_STOICH) * (1.0 - (-(1.0 - lambda) / self.nernst_rich_dl).exp())
        }
    }

    /// Heater resistance at ceramic temperature `t_c`, Ω.
    pub fn r_heater(&self, t_c: f64) -> f64 { (self.r_heater_20c * (1.0 + self.alpha_heater * (t_c - T_COLD_C))).max(1e-3) }
}

/// Exhaust gas at the sensor tip. Task 5 supplies it from the exhaust path; tests set it directly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exhaust {
    /// Gas λ (`f64::INFINITY` = air).
    pub lambda: f64,
    pub t_gas_c: f64,
    /// Absolute pressure, bar.
    pub p_bar: f64,
    /// Exhaust mass flow past the sensor, g/s.
    pub mdot_g_s: f64,
    /// Hexagon (housing) temperature, °C.
    pub t_hex_c: f64,
}

impl Exhaust {
    /// Static air at 20 °C and 1013 hPa: the Bosch bench condition of TPI §1.5.
    pub fn static_air() -> Exhaust {
        Exhaust { lambda: f64::INFINITY, t_gas_c: 20.0, p_bar: P_TABLE_BAR, mdot_g_s: 0.0, t_hex_c: 20.0 }
    }
}

/// The L9780 switches and sources the sensor's pins depend on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ChipState {
    pub vccs_on: bool,
    /// A protection FET (PG1 or PG2) closes the pump current path (§4.10).
    pub pg_on: bool,
    /// TG switch: Rtot = Rout ∥ (Rtg + R_TAG) instead of Rout (§4.9).
    pub tgen: bool,
    /// Clean current code CCS[3..0].
    pub ccs: u64,
    pub inrc_pd_on: bool,
}

impl ChipState {
    pub fn of(l: &L9780) -> ChipState {
        ChipState { vccs_on: l.vccs_on(), pg_on: l.pg1_on() || l.pg2_on(), tgen: l.tgen(), ccs: l.ccs(), inrc_pd_on: l.inrc_pd_on() }
    }
}

/// One LSU on the board: its state and the pins it drives.
#[derive(Clone, Debug)]
pub struct Lsu {
    pub p: LsuParams,
    pub b: WidebandBoard,
    ex: Exhaust,
    chip: ChipState,
    duty: f64,
    vbat: f64,
    /// Ceramic temperature, °C.
    t_c: f64,
    /// 1/λ of the gas at the diffusion barrier.
    phi_tip: f64,
    /// Pump current, A, and the current that would hold the cavity at λ = 1 (unclipped).
    ip_a: f64,
    demand_a: f64,
    /// FV pin, V.
    fv: f64,
}

impl Lsu {
    /// A sensor at ceramic temperature `t_c` in static air, heater off, the L9780 in its power-on state (VCCS off,
    /// C3 parked at REF2, FV settled there).
    pub fn new(p: LsuParams, b: WidebandBoard, t_c: f64) -> Lsu {
        let ex = Exhaust::static_air();
        let fv = b.ref2;
        Lsu { p, b, ex, chip: ChipState::default(), duty: 0.0, vbat: 0.0, t_c, phi_tip: phi(ex.lambda), ip_a: 0.0, demand_a: 0.0, fv }
    }

    pub fn set_exhaust(&mut self, ex: Exhaust) { self.ex = ex; }
    pub fn set_chip(&mut self, chip: ChipState) { self.chip = chip; }
    /// Heater drive over the coming thermal step: fraction of the time the gate is on, and the battery voltage.
    pub fn set_heater(&mut self, duty: f64, vbat: f64) { (self.duty, self.vbat) = (duty.clamp(0.0, 1.0), vbat); }

    fn cells_active(&self) -> bool { self.p.ri_ohm(self.t_c).is_some() }

    /// Advance the gas response, the pump loop and the FV filter by `dt_s` (exact exponentials).
    pub fn step(&mut self, dt_s: f64) {
        let keep = |tau: f64| if tau > 0.0 { (-dt_s / tau).exp() } else { 0.0 };
        let target_phi = phi(self.ex.lambda);
        self.phi_tip = target_phi + (self.phi_tip - target_phi) * keep(self.p.gas_tau_s);
        let active = self.cells_active();
        self.demand_a = if active { self.p.ip_ma(self.lambda_tip(), self.t_c, self.ex.p_bar) * 1e-3 } else { 0.0 };
        if active && self.chip.vccs_on && self.chip.pg_on {
            let (rtot, rp) = (self.rtot(), self.p.r_pump_ohm);
            let lo = self.p.ip_limit_rich_a.max(-VCCS_DROP_MAX_V / rtot).max(SNS_MIN_V / rp);
            let hi = self.p.ip_limit_lean_a.min(VCCS_DROP_MAX_V / rtot).min(SNS_MAX_V / rp);
            let target = self.demand_a.clamp(lo, hi);
            self.ip_a = target + (self.ip_a - target) * keep(self.b.loop_tau_s);
        } else {
            // VCCS off (or latched off by a short to battery), no FET path, or cold cells: no current.
            self.ip_a = 0.0;
        }
        let c3 = self.c3();
        self.fv = c3 + (self.fv - c3) * keep(self.b.rfv_ohm * self.b.cfv_f);
    }

    /// Advance the ceramic temperature by `dt_s` with the heater drive held (exact for constant power).
    pub fn step_thermal(&mut self, dt_s: f64) {
        let p = &self.p;
        let g_gas = p.g_gas_w_per_k + p.g_flow_w_per_k * self.ex.mdot_g_s.max(0.0).sqrt();
        let g = g_gas + p.g_hex_w_per_k;
        let t_surround = (g_gas * self.ex.t_gas_c + p.g_hex_w_per_k * self.ex.t_hex_c) / g;
        let t_inf = t_surround + self.heater_power_w() / g;
        self.t_c = t_inf + (self.t_c - t_inf) * (-g * dt_s / p.c_th_j_per_k).exp();
    }

    pub fn temp_c(&self) -> f64 { self.t_c }
    /// Pump current, A (positive lean: C3 = REF2 − Ip·Rtot).
    pub fn ip_a(&self) -> f64 { self.ip_a }
    /// λ of the gas that has reached the cavity's diffusion barrier.
    pub fn lambda_tip(&self) -> f64 { if self.phi_tip <= 0.0 { f64::INFINITY } else { 1.0 / self.phi_tip } }
    /// λ in the cavity as the Nernst cell sees it: what the pump has not yet removed, on a scale where 1 is the
    /// point the loop holds (unpumped, the gas at λ_ip0 reads 1; Bosch's Ip = 0 at λ 1.003-1.016).
    pub fn lambda_cavity(&self) -> f64 {
        let f = self.p.temp_factor(self.t_c) * self.p.pressure_factor(self.ex.p_bar, self.p.ip_static_ma(self.lambda_tip()) > 0.0);
        let residual_ma = if self.cells_active() && f > 0.0 { (self.demand_a - self.ip_a) * 1e3 / f } else { self.p.ip_static_ma(self.lambda_tip()) };
        self.p.lambda_of_ip(residual_ma) / self.p.lambda_ip0
    }
    /// C3: REF2 − Ip·Rtot with the VCCS on, the parking voltage REF2 with it off.
    pub fn c3(&self) -> f64 { if self.chip.vccs_on { self.b.ref2 - self.ip_a * self.rtot() } else { self.b.ref2 } }
    /// Rtot for the TG switch state (§4.9).
    pub fn rtot(&self) -> f64 {
        let (rout, rtg) = (self.b.rout_ohm, self.b.rtg_ohm + self.p.rtag_ohm);
        if self.chip.tgen { rout * rtg / (rout + rtg) } else { rout }
    }
    /// Heater supply with the gate on: battery less the FET drop, V.
    pub fn heater_v_supply(&self) -> f64 {
        let rh = self.p.r_heater(self.t_c);
        self.vbat * rh / (rh + self.b.rds_on_ohm)
    }
    /// RMS heater voltage V_eff = V_supply·√duty (TPI §1.5 note), V.
    pub fn heater_v_eff(&self) -> f64 { self.heater_v_supply() * self.duty.sqrt() }
    /// Mean heater power, W.
    pub fn heater_power_w(&self) -> f64 { self.duty * self.heater_v_supply().powi(2) / self.p.r_heater(self.t_c) }

    /// Reference cell terminal voltage: the Nernst source behind Ri, the clean current and pull-down into the
    /// pin, and the RCT1 test load when closed (Norton sum). Open cells: the currents alone.
    fn cell_v(&self, loaded: bool) -> f64 {
        let ccs: f64 = (0..4).filter(|b| self.chip.ccs >> b & 1 == 1).map(|b| CCS_A[b]).sum();
        let i = ccs - if self.chip.inrc_pd_on { INRC_PD_A } else { 0.0 };
        let g_load = if loaded { 1.0 / self.b.ri_test_ohm } else { 0.0 };
        let v = match self.p.ri_ohm(self.t_c) {
            Some(ri) => (self.p.nernst_v(self.lambda_cavity(), self.t_c) / ri + i) / (1.0 / ri + g_load),
            None if loaded => i / g_load,
            None => if i > 0.0 { self.b.vcca } else { 0.0 },
        };
        v.clamp(0.0, self.b.vcca)
    }
}

impl WbAnalog for Lsu {
    fn inrc(&self) -> f64 { self.cell_v(false) }
    fn rct2(&self, rct1_closed: bool) -> f64 { self.b.rct2_div * self.cell_v(rct1_closed) }
    fn fv(&self) -> f64 { self.fv }
    /// Healthy wiring: the protection FET holds the pump cell return at ground (§4.10).
    fn sr(&self) -> f64 { 0.0 }
    fn sns(&self) -> f64 { self.ip_a * self.p.r_pump_ohm }
    /// OUT − SNS = Iout·Rtot (Figure 7); the TG switch ties TG to OUT.
    fn out_tg_max(&self) -> f64 { self.sns() + self.ip_a * self.rtot() }
    /// HD sees the drain through RHD with the 80 µA sink normally on (§5.4): I·Rds(on) less the sink's drop on RHD
    /// with the gate on (floored at 0 V: the sink cannot pull the pin below ground), else the battery through the
    /// heater, less (sink) or plus (open-load test source) the diagnostic current through heater and RHD.
    fn hd(&self, hg_on: bool, hd_source: bool) -> f64 {
        if hg_on {
            return (self.vbat - self.heater_v_supply() - HD_SINK_A * self.b.rhd_ohm).max(0.0);
        }
        let r = self.p.r_heater(self.t_c) + self.b.rhd_ohm;
        if hd_source { self.vbat + HD_SOURCE_A * r } else { self.vbat - HD_SINK_A * r }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};
    use std::collections::HashMap;

    fn spec() -> LsuSpec {
        LsuSpec::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("components/sensors/lsu49.toml")).unwrap()
    }

    fn params_with(margins: &[(&str, f64)]) -> LsuParams {
        let m: HashMap<String, f64> = margins.iter().map(|(n, k)| (n.to_string(), *k)).collect();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        spec().resolve("lsu49", &mut Picker::new(CornerMode::Typ, &mut g, &m)).unwrap()
    }

    fn params() -> LsuParams { params_with(&[]) }

    fn board_with(margins: &[(&str, f64)]) -> WidebandBoard {
        let b = BoardFile::parse(GENERIC, "generic").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let m: HashMap<String, f64> = margins.iter().map(|(n, k)| (n.to_string(), *k)).collect();
        let mut g = ChaCha8Rng::seed_from_u64(1);
        b.wideband.unwrap().resolve(&mut Picker::new(CornerMode::Typ, &mut g, &m))
    }

    fn board() -> WidebandBoard { board_with(&[]) }

    /// Pump loop and pins running, at a held ceramic temperature.
    fn running(t_c: f64, lambda: f64) -> Lsu {
        let mut s = Lsu::new(params(), board(), t_c);
        s.set_exhaust(Exhaust { lambda, t_gas_c: 600.0, p_bar: P_TABLE_BAR, mdot_g_s: 20.0, t_hex_c: 300.0 });
        s.set_chip(ChipState { vccs_on: true, pg_on: true, tgen: true, ccs: 0b0010, inrc_pd_on: false });
        s
    }

    fn run(s: &mut Lsu, secs: f64) {
        for _ in 0..(secs / 1e-4).round() as usize {
            s.step(1e-4);
        }
    }

    fn rows() -> Vec<[f64; 2]> { spec().ip_table }

    #[test]
    fn ip_matches_every_table_row_at_780c_1013hpa() {
        let p = params();
        for [l, ip] in rows() {
            let got = p.ip_ma(l, T_OPERATING_C, P_TABLE_BAR);
            assert!((got - ip).abs() <= 0.01 * ip.abs() + 1e-12, "λ {l}: {got} vs {ip}");
        }
        assert!((p.ip_ma(f64::INFINITY, T_OPERATING_C, P_TABLE_BAR) - 2.54).abs() < 1e-9);
        // monotonic in λ, and the inverse recovers λ
        let mut last = f64::NEG_INFINITY;
        for i in 0..2000 {
            let l = 0.6 + i as f64 * 0.006;
            let ip = p.ip_static_ma(l);
            assert!(ip > last, "λ {l}");
            last = ip;
            assert!((p.lambda_of_ip(ip) / l - 1.0).abs() < 1e-9, "λ {l}");
        }
        assert_eq!(p.lambda_of_ip(3.0), f64::INFINITY);
    }

    #[test]
    fn lambda_ip0_moves_the_zero_between_the_two_documents() {
        let p = params_with(&[("lsu49.lambda_ip0", 1.0)]);
        assert!(p.ip_static_ma(1.016).abs() < 1e-9);
        assert!(p.ip_static_ma(1.003) < 0.0);
        // rows outside the span stay as the table gives them
        for [l, ip] in rows().into_iter().filter(|r| (r[0] - 1.003).abs() >= 0.1) {
            assert!((p.ip_static_ma(l) - ip).abs() < 1e-12, "λ {l}");
        }
        let mut last = f64::NEG_INFINITY;
        for i in 0..1000 {
            let ip = p.ip_static_ma(0.8 + i as f64 * 0.0005);
            assert!(ip > last);
            last = ip;
        }
    }

    #[test]
    fn pressure_factor_reproduces_the_digitised_curves() {
        let p = params();
        let bar = [0.5, 0.7, 0.9, 1.013, 1.1, 1.3, 1.5, 1.7, 1.9, 2.1, 2.3, 2.5];
        let lean_pct = [-22.0, -10.5, -3.0, 0.0, 3.0, 7.5, 11.0, 13.0, 15.5, 17.5, 20.0, 22.0];
        let rich_pct = [-21.0, -10.0, -2.0, 0.0, 2.5, 6.5, 9.0, 9.5, 10.0, 11.0, 12.0, 12.5];
        let lean = bar.iter().zip(lean_pct);
        let rich = bar.iter().zip(rich_pct);
        for (&bar, pct) in lean {
            let r = p.ip_ma(1.701, T_OPERATING_C, bar) / p.ip_ma(1.701, T_OPERATING_C, P_TABLE_BAR) - 1.0;
            assert!((r * 100.0 - pct).abs() < 1e-9, "lean {bar} bar: {r}");
        }
        for (&bar, pct) in rich {
            let r = p.ip_ma(0.8, T_OPERATING_C, bar) / p.ip_ma(0.8, T_OPERATING_C, P_TABLE_BAR) - 1.0;
            assert!((r * 100.0 - pct).abs() < 1e-9, "rich {bar} bar: {r}");
        }
        // between points: linear; outside: held
        assert!((p.pressure_factor(2.2, true) - 1.1875).abs() < 1e-9);
        assert!((p.pressure_factor(1.6, false) - 1.0925).abs() < 1e-9);
        assert!((p.pressure_factor(3.0, true) - 1.22).abs() < 1e-9);
        assert!((p.pressure_factor(0.3, false) - 0.79).abs() < 1e-9);
        // the curve follows the sign of Ip, not λ > 1: between λ 1 and λ_ip0 (1.003) Ip < 0 takes the rich curve
        let ratio = p.ip_ma(1.001, T_OPERATING_C, 1.3) / p.ip_ma(1.001, T_OPERATING_C, P_TABLE_BAR);
        assert!((ratio - 1.065).abs() < 1e-9, "{ratio}");
    }

    #[test]
    fn temperature_factor_is_4_pct_per_100c() {
        let p = params();
        for (t, f) in [(680.0, 0.96), (780.0, 1.0), (880.0, 1.04), (980.0, 1.08)] {
            assert!((p.ip_ma(2.434, t, P_TABLE_BAR) / 1.385 - f).abs() < 1e-9, "{t} °C");
            assert!((p.ip_ma(0.7, t, P_TABLE_BAR) / -1.602 - f).abs() < 1e-9, "{t} °C");
        }
    }

    #[test]
    fn ri_follows_the_bosch_curve_from_650_to_1200c() {
        let p = params();
        let table = spec().ri_table;
        for [t, r] in &table {
            assert!((p.ri_ohm(*t).unwrap() / r - 1.0).abs() < 1e-9, "{t} °C");
        }
        // every 10 °C from 650 to 1200: within 5 % of the curve through the digitised points (log scale) and
        // between its neighbours
        for t in (650..=1200).step_by(10) {
            let t = t as f64;
            let k = table.iter().position(|q| q[0] >= t).unwrap().max(1);
            let ([t0, r0], [t1, r1]) = (table[k - 1], table[k]);
            let curve = (r0.ln() + (t - t0) / (t1 - t0) * (r1.ln() - r0.ln())).exp();
            let ri = p.ri_ohm(t).unwrap();
            assert!((ri / curve - 1.0).abs() < 0.05 && ri <= r0 * (1.0 + 1e-9) && ri >= r1 * (1.0 - 1e-9), "{t} °C: {ri} vs {curve}");
        }
        assert_eq!(p.ri_ohm(599.0), None);
        assert!(p.ri_ohm(601.0).unwrap() > 1000.0);
        let hi = params_with(&[("lsu49.ri_tol_pct", 1.0)]);
        assert!((hi.ri_ohm(780.0).unwrap() - 330.0).abs() < 1e-9);
    }

    #[test]
    fn nernst_is_450mv_at_lambda_1_and_switches() {
        let p = params();
        for t in [700.0, 780.0, 900.0] {
            assert!((p.nernst_v(1.0, t) - 0.45).abs() < 1e-9);
        }
        assert!(p.nernst_v(1.05, 780.0) < 0.1);
        assert!(p.nernst_v(f64::INFINITY, 780.0).abs() < 1e-3);
        assert!((p.nernst_v(0.8, 780.0) - 0.9).abs() < 1e-3);
        let mut last = f64::INFINITY;
        for i in 0..1000 {
            let v = p.nernst_v(0.7 + i as f64 * 0.001, 780.0);
            assert!(v <= last); // the rich plateau is flat to double precision

            last = v;
        }
        // lean side is the Nernst equation: hotter gives more voltage for the same excess oxygen
        assert!(p.nernst_v(1.02, 900.0) > p.nernst_v(1.02, 700.0));
    }

    #[test]
    fn cold_cells_give_no_pump_current() {
        let mut s = running(500.0, 1.7);
        run(&mut s, 0.2);
        assert_eq!(s.ip_a(), 0.0);
        assert_eq!(s.sns(), 0.0);
        assert!((s.fv() - s.b.ref2).abs() < 1e-9);
    }

    #[test]
    fn pump_loop_settles_on_the_table_current() {
        let mut s = running(T_OPERATING_C, 1.701);
        run(&mut s, 1.5);
        let ip_ma = s.ip_a() * 1e3;
        assert!((ip_ma / 0.938 - 1.0).abs() < 1e-3, "{ip_ma}");
        assert!((s.lambda_cavity() - 1.0).abs() < 1e-6, "{}", s.lambda_cavity());
        let rtot = 61.9 * 113.0 / (61.9 + 113.0);
        assert!((s.rtot() - rtot).abs() < 1e-9);
        assert!((s.c3() - (s.b.ref2 - s.ip_a() * rtot)).abs() < 1e-12);
        assert!((s.fv() - s.c3()).abs() < 1e-4);
        assert!((s.sns() - s.ip_a() * 25.0).abs() < 1e-12);
        assert!((s.out_tg_max() - s.sns() - s.ip_a() * rtot).abs() < 1e-12);
        // reference cell at 450 mV plus the 20 µA clean current through Ri = 300 Ω
        assert!((s.inrc() - (0.45 + 20e-6 * 300.0)).abs() < 2e-3, "{}", s.inrc());
        // TG switch off: Rtot = Rout
        s.set_chip(ChipState { tgen: false, ..ChipState { vccs_on: true, pg_on: true, tgen: true, ccs: 2, inrc_pd_on: false } });
        assert!((s.rtot() - 61.9).abs() < 1e-12);
    }

    #[test]
    fn pump_loop_is_first_order_with_the_board_time_constant() {
        let mut s = running(T_OPERATING_C, 0.8);
        s.set_chip(ChipState::default());
        run(&mut s, 2.0); // gas settled, no pumping
        assert_eq!(s.ip_a(), 0.0);
        assert!((s.lambda_cavity() - 0.8 / 1.003).abs() < 1e-6); // unpumped: the gas on the Ip = 0 scale
        assert!((s.inrc() - 0.9).abs() < 2e-3);
        s.set_chip(ChipState { vccs_on: true, pg_on: true, tgen: true, ccs: 0, inrc_pd_on: false });
        let tau = s.b.loop_tau_s;
        run(&mut s, tau);
        let target = -0.927e-3;
        assert!((s.ip_a() / target - (1.0 - (-1.0f64).exp())).abs() < 1e-3, "{}", s.ip_a());
        // the PG FET open: no current path
        s.set_chip(ChipState { vccs_on: true, pg_on: false, tgen: true, ccs: 0, inrc_pd_on: false });
        s.step(1e-4);
        assert_eq!(s.ip_a(), 0.0);
        assert!((s.c3() - s.b.ref2).abs() < 1e-12);
    }

    #[test]
    fn gas_reaches_the_cavity_with_its_t63() {
        let mut s = running(T_OPERATING_C, f64::INFINITY);
        s.set_chip(ChipState::default());
        run(&mut s, 0.01);
        assert_eq!(s.lambda_tip(), f64::INFINITY);
        s.set_exhaust(Exhaust { lambda: 0.8, ..Exhaust::static_air() });
        let tau = s.p.gas_tau_s;
        run(&mut s, tau);
        let phi = 1.0 / s.lambda_tip();
        assert!((phi / 1.25 - (1.0 - (-1.0f64).exp())).abs() < 1e-6, "{phi}");
    }

    #[test]
    fn current_is_clipped_by_the_bosch_limit() {
        let mut s = running(T_OPERATING_C, 0.25); // far richer than the table: demand beyond −9 mA
        run(&mut s, 1.5);
        assert!((s.ip_a() + 9e-3).abs() < 1e-9, "{}", s.ip_a());
        assert!(s.lambda_cavity() < 1.0);
    }

    #[test]
    fn ri_divides_the_reference_cell_on_rct2() {
        let mut s = running(T_OPERATING_C, 1.0);
        s.set_chip(ChipState { vccs_on: true, pg_on: true, tgen: true, ccs: 0, inrc_pd_on: false });
        run(&mut s, 1.0);
        let (open, closed) = (s.rct2(false), s.rct2(true));
        assert!((s.b.rct2_div / (11.0 / (45.3 + 11.0)) - 1.0).abs() < 1e-5);
        assert!((open - s.b.rct2_div * s.inrc()).abs() < 1e-12);
        let ri = 442.0 * (open / closed - 1.0);
        assert!((ri / 300.0 - 1.0).abs() < 1e-6, "{ri}");
    }

    #[test]
    fn heater_gives_7_5w_at_7_5v_and_780c() {
        let mut s = Lsu::new(params(), board(), T_OPERATING_C);
        assert!((s.p.r_heater(20.0) - 3.2).abs() < 1e-9);
        let vbat = 13.5;
        s.set_heater(1.0, vbat);
        let duty = (7.5 / s.heater_v_supply()).powi(2);
        s.set_heater(duty, vbat);
        assert!((s.heater_v_eff() - 7.5).abs() < 1e-9);
        let w = s.heater_power_w();
        assert!((w / 7.5 - 1.0).abs() < 0.1, "{w}");
    }

    /// Time from heater start to Ri 300 Ω (780 °C) of a sensor at 20 °C in still air under the Bosch heat-up
    /// (TPI §1.6: 8.5 V rising 0.4 V/s, at most 13 V; a driver keeping 2 % under the limits) on 14 V.
    fn light_off_s(s: &mut Lsu) -> f64 {
        let vbat = 14.0;
        for ms in 0..60_000 {
            let v = ((8.5 + 0.4 * ms as f64 * 1e-3) * 0.98).min(13.0 * 0.98);
            s.set_heater(1.0, vbat);
            let duty = (v / s.heater_v_supply()).powi(2);
            s.set_heater(duty, vbat);
            s.step_thermal(1e-3);
            if s.p.ri_ohm(s.temp_c()).is_some_and(|r| r <= 300.0) {
                return (ms + 1) as f64 * 1e-3;
            }
        }
        f64::INFINITY
    }

    /// The fit of `c_th_j_per_k` (Task 6): the Bosch strategy reaches activity in at most 10 s (TPI §3.2, guide value)
    /// at typ; the range edges give 8.3 s and 11.4 s.
    #[test]
    fn bosch_heat_up_lights_off_in_10s_in_still_air() {
        let t = |k: f64| light_off_s(&mut Lsu::new(params_with(&[("lsu49.c_th_j_per_k", k)]), board(), 20.0));
        let (lo, typ, hi) = (t(-1.0), t(0.0), t(1.0));
        println!("light-off in still air: {lo:.2} / {typ:.2} / {hi:.2} s");
        assert!((9.0..=10.0).contains(&typ), "{typ}");
        assert!(lo < typ && hi > typ && hi < 12.0, "{lo} {hi}");
    }

    #[test]
    fn static_air_at_7_5v_holds_780c() {
        let mut s = Lsu::new(params(), board(), 20.0);
        let vbat = 13.5;
        for _ in 0..200_000 {
            s.set_heater(1.0, vbat);
            let duty = (7.5 / s.heater_v_supply()).powi(2);
            s.set_heater(duty, vbat);
            s.step_thermal(1e-3);
        }
        assert!((s.temp_c() - T_OPERATING_C).abs() < 5.0, "{}", s.temp_c());
        assert!((s.heater_power_w() / 7.5 - 1.0).abs() < 0.1, "{}", s.heater_power_w());
    }

    #[test]
    fn heater_drain_follows_the_gate() {
        let mut s = Lsu::new(params(), board(), T_OPERATING_C);
        s.set_heater(0.5, 14.0);
        let on = s.hd(true, false);
        let fet = 14.0 - s.heater_v_supply();
        assert!((on - (fet - 80e-6 * 2000.0).max(0.0)).abs() < 1e-12, "{on}");
        let off = s.hd(false, false);
        assert!(off > 13.0 && off < 14.0, "{off}");
        assert!(s.hd(false, true) > 14.0);
    }

    #[test]
    fn heater_on_at_cold_start_corner_stays_below_stbh() {
        // Lowest cold heater resistance, highest FET resistance, 16 V: 5.5 A · 50 mΩ = 0.27 V on the drain, but the
        // 80 µA sink drops 0.16 V on RHD, so HD stays below the STBH threshold (225-275 mV, table 13).
        let p = params_with(&[("lsu49.r_heater_20c", -1.0)]);
        let b = board_with(&[("board.wideband.rds_on_mohm", 1.0)]);
        let mut s = Lsu::new(p, b, 20.0);
        s.set_heater(1.0, 16.0);
        assert!(16.0 - s.heater_v_supply() > 0.25);
        let hd = s.hd(true, false);
        assert!(hd < 0.225, "{hd}");
        // RHD at its 7.5 kΩ maximum: the sink would pull below ground, the pin floors at 0 V
        let b = board_with(&[("board.wideband.rds_on_mohm", 1.0), ("board.wideband.rhd_ohm", 1.0)]);
        assert_eq!(b.rhd_ohm, 7500.0);
        let mut s = Lsu::new(params_with(&[("lsu49.r_heater_20c", -1.0)]), b, 20.0);
        s.set_heater(1.0, 16.0);
        assert_eq!(s.hd(true, false), 0.0);
    }
}
