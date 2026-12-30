//! Crank-angle-resolved engine (S2a). Design: docs/bench/2026-11-28-engine-trigger-design.md.
pub mod air;
pub mod checks;
pub mod coil;
pub mod cylinder;
pub mod data;
pub mod film;
pub mod flame;
pub mod geometry;
pub mod injector;
pub mod knock;
pub mod load;
pub mod log;
pub mod profile;
pub mod residual;
pub mod soak;
pub mod supply;
pub mod throttle;
pub mod trigger;

use crate::{bus::{Bus, SignalId}, model::{EngineClock, Model, Plant}, time::Time};
use air::{Manifold, Throttle, R_AIR, T_AMB};
use cylinder::{Burn, Charge, CylCtx, CylEvent, Cylinder, Misfire, Wiebe, P_ATM, WINDOW};
use data::EngineData;
use geometry::Geometry;
use log::EngineLog;
use profile::{LoadSpec, Profile, State};
use rand_chacha::{rand_core::{RngCore, SeedableRng}, ChaCha8Rng};
use serde::{Deserialize, Serialize};
use std::io::Write;
use std::path::PathBuf;
use trigger::Wheel;

pub const AFR_ST: f64 = 14.7;
/// Exhaust back-pressure behind the valves, Pa (the cylinder model's exhaust stroke pressure).
pub const P_EXH: f64 = 1.05 * P_ATM;
/// Exhaust pulses kept for consumers (pruned to the last 0.1 s once there are more).
const EXHAUST_KEEP: usize = 64;
/// Where the full-load charge is taken, rpm. It hardly depends on it: the residual gas differs by 0.2 % from 1500 to 6000.
pub const FULL_LOAD_RPM: f64 = 4000.0;
pub const LHV: f64 = 44.0e6;
const POLL_S: f64 = 1e-3;
/// The longest step: a crank creeping over a compression must not hold up the throttle motor. A degree takes this long at
/// about 80 rpm.
const STEP_S: f64 = 2e-3;
/// Compression left in a standing engine leaks past the rings with about this time constant, s (estimate).
const LEAK_S: f64 = 0.1;
const START_DEG: f64 = 30.0;

/// One cylinder's exhaust at EVO, for the exhaust path to a wideband sensor (spec §5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExhaustPulse {
    /// Increasing per pulse, so a consumer takes each one once.
    pub seq: u64,
    /// EVO time, s.
    pub t: f64,
    /// Cylinder number (as in the firing order).
    pub cyl: u8,
    /// Fresh air and fuel of the cycle, kg.
    pub m_air: f64,
    pub m_fuel: f64,
    /// The charge burned; false for a misfire, no spark or fuel cut (the unburned mixture leaves as it came in).
    pub burned: bool,
    /// Exhaust gas temperature leaving the cylinder, K: mass-averaged over EVO→EVC (isentropic blowdown from the
    /// EVO state, then displacement with the stroke's wall heat; `cylinder::exhaust_stroke`).
    pub t_gas_k: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum EcuMode {
    Firmware,
    Ideal,
    None,
}

/// Who drives the throttle plant.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DbwControl {
    /// Sim-side controller with perfect sensing (the profile angle is the target).
    Ideal,
    /// The board's H-bridge, driven by the firmware.
    Firmware,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Intake {
    Plenum,
    /// Individual throttles: one runner per cylinder fed by its bank's throttle bore.
    Itb,
}

/// Fuel pressure reference: returnless = fixed rail pressure above atmosphere (ΔP rises with vacuum); return =
/// manifold-referenced regulator (constant ΔP).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FuelSystem {
    Returnless,
    Return,
}

#[derive(Clone, Debug)]
pub struct EngineOptions {
    pub step_deg: f64,
    pub ecu: EcuMode,
    pub ideal_lambda: f64,
    pub ideal_advance_deg: f64,
    pub injector: injector::InjectorSpec,
    pub coil: coil::CoilSpec,
    pub supply: supply::SupplySpec,
    pub fuel: FuelSystem,
    pub rail_bar: f64,
    pub min_spark_mj: f64,
    pub overdwell: Time,
    pub corner: crate::boardfile::CornerMode,
    pub log_dir: Option<PathBuf>,
    pub log_period: Time,
    pub pressure_cycles: Vec<u64>,
    pub seed: u64,
    pub crank_net: String,
    pub cam_net: String,
    /// Throttle plant; None = the profile sets the throttle angle directly.
    pub dbw: Option<throttle::ThrottleSpec>,
    /// Run the throttle plant (else the profile angle goes straight to the air path; `dbw` then only gives the bores).
    pub use_plant: bool,
    pub dbw_control: DbwControl,
    pub dbw_offset_deg: Option<f64>,
    pub intake: Intake,
    pub itb_runner_l: f64,
    /// VR crank sensor; None = clean (Hall-like) crank edges.
    pub vr: Option<trigger::VrParams>,
    /// Fuel research octane number.
    pub fuel_ron: f64,
    /// Wall heat transfer, resolved from the engine file's `[heat]` (`engine.heat.*`).
    pub heat: data::HeatParams,
    /// Fuel on the port walls (`engine.film.*`); applies to the fuel the firmware injects.
    pub film: film::FilmParams,
    /// The engine has stood, hot, before the run begins.
    pub soak: Option<(soak::Stood, soak::SoakParams)>,
}

#[derive(Clone, Copy, Debug)]
struct Step {
    dt: f64,
    alpha: f64,
    theta1: f64,
    omega1: f64,
}

pub struct Engine {
    d: EngineData,
    g: Geometry,
    o: EngineOptions,
    prof: Profile,
    cyl: Vec<Cylinder>,
    tdc: Vec<f64>,
    ctx: CylCtx,
    man: Manifold,
    thr: Throttle,
    wheel: Wheel,
    theta: f64,
    omega: f64,
    t0: f64,
    step: Option<Step>,
    stopped: bool,
    tq_gas: f64,
    tq_fric: f64,
    tq_load: f64,
    accel: f64,
    ign: Vec<SignalId>,
    inj: Vec<SignalId>,
    ign_last: Vec<f64>,
    inj_last: Vec<f64>,
    dwell_from: Vec<Time>,
    inj_from: Vec<Time>,
    ports: Vec<film::Port>,
    soak: Option<soak::Soak>,
    /// Air through the throttle, g/s.
    air_g_s: f64,
    /// Port wall temperature above the coolant, K; when a charge last burned, s.
    wall_rise: f64,
    burned_at: f64,
    cycles: Vec<u64>,
    rng: ChaCha8Rng,
    sig_misfire: SignalId,
    /// By firing position, beside the one for all.
    sig_misfire_of: Vec<SignalId>,
    sig_phase: SignalId,
    sig_rpm: SignalId,
    sig_run: SignalId,
    pulses: Vec<(usize, f64)>,
    /// Profile state of the current step.
    st: State,
    seq: u64,
    log: Option<EngineLog>,
    next_log: Time,
    events: Vec<CylEvent>,
    seen: u64,
    supply: supply::Supply,
    injector: injector::Injector,
    coil: coil::Coil,
    vbat_dwell: Vec<f64>,
    /// ΔP and supply voltage of the latest injection per cylinder, moved into its record at IVC.
    inj_info: Vec<(f64, f64)>,
    sig_overdwell: SignalId,
    sig_small: SignalId,
    sig_fuel: Vec<SignalId>,
    sig_current: Vec<SignalId>,
    plant: Option<throttle::Throttle>,
    pid: throttle::DbwPid,
    ctl_v: f64,
    ctl_next: f64,
    bridge_v: f64,
    bridge_off: bool,
    angle: (f64, f64),
    target_deg: f64,
    runners: Vec<Manifold>,
    rthr: Vec<Throttle>,
    bank: Vec<usize>,
    acc_air: Vec<f64>,
    bank_sum: [(f64, u32); 2],
    sig_hv: SignalId,
    sig_hoff: SignalId,
    sig_dbw: [SignalId; 6],
    sig_bank: SignalId,
    sig_vbat: SignalId,
    pending: Vec<(SignalId, f64)>,
    knock: knock::KnockParams,
    residual: residual::ResidualModel,
    full_load: flame::Charge,
    knock_rng: ChaCha8Rng,
    /// Recent block vibration sources (knock ringing, valve closings).
    vib: Vec<knock::VibEvent>,
    /// Per firing position: `engine.knock.cyl<n>`, pulsed with 1 + MAPO at EVO of every fired cycle.
    sig_knock: Vec<SignalId>,
    /// Start time and length of the planned step (s).
    step_t: (f64, f64),
    /// Speed the knock calibration factor was last computed for.
    knock_tau_rpm: f64,
    /// Recent exhaust pulses (EVO), and the count pushed so far.
    exh: Vec<ExhaustPulse>,
    exh_seq: u64,
    /// Per firing position: the gas temperature left in the cylinder at the last EVC (the next cycle's residual), K.
    t_evc: Vec<f64>,
}

fn local(theta: f64, tdc: f64) -> f64 {
    (theta - tdc + 360.0).rem_euclid(720.0) - 360.0
}

impl Engine {
    pub fn new(d: EngineData, o: EngineOptions, prof: Profile, bus: &mut Bus) -> anyhow::Result<Engine> {
        let g = d.geometry();
        let n = d.geometry.cylinders;
        let wheel = Wheel::with_vr(&d.trigger.crank, &d.trigger.cam, bus, &o.crank_net, &o.cam_net, START_DEG, o.vr)?;
        let ctx = CylCtx {
            p_man: P_ATM,
            p_exh: P_EXH,
            ivc: d.ivc_local(),
            evo: d.evo_local(),
            gamma: d.combustion.gamma,
            wiebe: Wiebe { a: d.combustion.wiebe_a, m: d.combustion.wiebe_m },
            evc: d.evc_local(),
            s_per_deg: 0.0,
            knock_tau: d.combustion.knock_tau_scale * knock::octane_factor(o.fuel_ron),
            t_ivc: d.air.temperature_k,
            woschni_scale: o.heat.woschni_scale,
            t_wall: o.heat.t_wall_k,
        };
        let residual = residual::ResidualModel::new(&g, d.geometry.compression, d.combustion.gamma, &d.valves.gear());
        let mut knock_rng = ChaCha8Rng::seed_from_u64(o.seed ^ 0x6b6e_6f63);
        let knock = d.knock.resolve(o.corner, &mut knock_rng);
        let tdc = d.tdc_deg();
        let mut cyl = vec![Cylinder::new(); n];
        let mut ev = Vec::new();
        let mut tq = 0.0;
        for (k, c) in cyl.iter_mut().enumerate() {
            let target = local(START_DEG, tdc[k]);
            let mut phi = -360.0;
            let mut t = 0.0;
            while phi + 1.0 <= target {
                t = c.step(&g, phi, phi + 1.0, &ctx, &mut ev);
                phi += 1.0;
            }
            if target > phi {
                t = c.step(&g, phi, target, &ctx, &mut ev);
            }
            c.charge = None;
            tq += t;
        }
        let log = match &o.log_dir {
            Some(dir) => Some(EngineLog::new(dir, !o.pressure_cycles.is_empty(), if o.intake == Intake::Itb { n } else { 0 })?),
            None => None,
        };
        let man = Manifold { p: P_ATM, volume: d.air.manifold_l * 1e-3, temp: d.air.temperature_k };
        let thr = Throttle { bore: d.air.throttle_bore_mm * 1e-3, closed_deg: d.air.throttle_closed_deg,
            cd: d.air.throttle_cd, leak: d.air.leak_mm2 * 1e-6 };
        let thr = match (&o.dbw, o.intake) {
            (Some(s), Intake::Plenum) => Throttle { bore: s.bore_mm * 1e-3, ..thr },
            _ => thr,
        };
        let start = prof.at(0.0);
        let soak = o.soak.map(|(stood, p)| soak::Soak::after(p, stood, start.clt_c, start.iat_c.unwrap_or(T_AMB - 273.15), o.fuel == FuelSystem::Return));
        let omega = match prof.at(0.0).load { LoadSpec::SpeedHold { rpm } => rpm * 6.0, _ => 0.0 };
        let sig = |bus: &mut Bus, pre: &str, k: usize| bus.signal(&format!("drv.{pre}{}_CMD", k + 1));
        let ign: Vec<SignalId> = (0..n).map(|k| sig(bus, "IGN", k)).collect();
        let mut comp_rng = ChaCha8Rng::seed_from_u64(o.seed ^ 0x5eed_c0de);
        let mut dbw_rng = ChaCha8Rng::seed_from_u64(o.seed ^ 0x7417_7713);
        let plant = o.dbw.as_ref().filter(|_| o.use_plant).map(|s| throttle::Throttle::new(s, o.corner, &mut dbw_rng, o.dbw_offset_deg));
        let half = n.div_ceil(2) as u32;
        let bank: Vec<usize> = (0..n).map(|k| if d.geometry.firing_order[k] <= half { 0 } else { 1 }).collect();
        let (runners, rthr) = match (o.intake, &o.dbw) {
            (Intake::Itb, Some(s)) => (
                (0..n).map(|_| Manifold { p: P_ATM, volume: o.itb_runner_l * 1e-3, temp: d.air.temperature_k }).collect(),
                (0..n).map(|_| Throttle { bore: s.bore_mm * 1e-3, closed_deg: d.air.throttle_closed_deg, cd: d.air.throttle_cd,
                    leak: s.bypass_mm2.pick(o.corner, &mut dbw_rng) * 1e-6 }).collect(),
            ),
            (Intake::Itb, None) => anyhow::bail!("intake = \"itb\" needs a throttle component ([engine] dbw = ...)"),
            _ => (Vec::new(), Vec::new()),
        };
        let limp = plant.as_ref().map(|p| p.limp_deg()).unwrap_or(0.0);
        let sig_dbw = ["dbw.angle", "dbw.angle2", "dbw.target", "dbw.i", "dbw.off", "dbw.limp"].map(|s| bus.signal(s));
        bus.init(sig_dbw[5], limp);
        let imax = bus.signal("dbw.imax");
        bus.init(imax, o.dbw.as_ref().map(|s| s.max_current_a).unwrap_or(f64::INFINITY));
        let sig_hoff = bus.signal("hbridge.off");
        bus.init(sig_hoff, 1.0);
        let inj: Vec<SignalId> = (0..n).map(|k| sig(bus, "INJ", k)).collect();
        let mut e = Engine {
            ign_last: vec![0.0; n],
            inj_last: vec![0.0; n],
            dwell_from: vec![Time::ZERO; n],
            inj_from: vec![Time::ZERO; n],
            ports: vec![film::Port::default(); n],
            wall_rise: 0.0,
            burned_at: f64::NEG_INFINITY,
            cycles: vec![0; n],
            ign,
            inj,
            rng: ChaCha8Rng::seed_from_u64(o.seed),
            supply: supply::Supply::new(&o.supply, o.corner, &mut comp_rng),
            injector: injector::Injector::new(&o.injector, o.corner, &mut comp_rng),
            coil: coil::Coil::new(&o.coil, o.corner, &mut comp_rng),
            vbat_dwell: vec![12.6; n],
            inj_info: vec![(0.0, 0.0); n],
            sig_overdwell: bus.signal("engine.coil_overdwell"),
            sig_small: bus.signal("engine.inj_small"),
            sig_fuel: (0..n).map(|k| bus.signal(&format!("engine.fuel.INJ{}_CMD", k + 1))).collect(),
            sig_current: (0..n).map(|k| bus.signal(&format!("engine.inj_current.INJ{}_CMD", k + 1))).collect(),
            angle: (limp, limp),
            target_deg: 0.0,
            plant,
            pid: throttle::DbwPid::default(),
            ctl_v: 0.0,
            ctl_next: 0.0,
            bridge_v: 0.0,
            bridge_off: true,
            acc_air: vec![0.0; n],
            runners,
            rthr,
            bank,
            bank_sum: [(0.0, 0); 2],
            sig_hv: bus.signal("hbridge.v"),
            sig_hoff,
            sig_dbw,
            sig_bank: bus.signal("engine.bank_air"),
            sig_vbat: bus.signal("supply.vbat"),
            pending: Vec::new(),
            knock,
            full_load: d.steady_charge(&residual, FULL_LOAD_RPM, P_ATM),
            residual,
            knock_rng,
            vib: Vec::new(),
            sig_knock: (0..n).map(|k| bus.signal(&format!("engine.knock.cyl{}", d.geometry.firing_order[k]))).collect(),
            step_t: (0.0, 0.0),
            knock_tau_rpm: f64::NAN,
            exh: Vec::new(),
            exh_seq: 0,
            t_evc: vec![d.air.temperature_k; n],
            sig_misfire: bus.signal("engine.misfire"),
            sig_misfire_of: (0..n).map(|k| bus.signal(&format!("engine.misfire.cyl{}", d.geometry.firing_order[k]))).collect(),
            sig_phase: bus.signal("engine.spark_phase"),
            sig_rpm: bus.signal("engine.rpm"),
            sig_run: bus.signal("profile.run"),
            pulses: Vec::new(),
            st: prof.at(0.0),
            seq: 0,
            log,
            next_log: Time::ZERO,
            events: Vec::new(),
            seen: u64::MAX,
            soak,
            air_g_s: 0.0,
            theta: START_DEG,
            omega,
            t0: 0.0,
            step: None,
            stopped: false,
            tq_gas: tq,
            tq_fric: 0.0,
            tq_load: 0.0,
            accel: 0.0,
            cyl,
            tdc,
            ctx,
            man,
            thr,
            wheel,
            g,
            o,
            prof,
            d,
        };
        e.plan_step();
        Ok(e)
    }

    fn rpm(&self) -> f64 { self.omega / 6.0 }

    fn gauss(&mut self) -> f64 {
        let u1 = ((self.rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let u2 = ((self.rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }

    fn plan_step(&mut self) {
        let mut st = self.prof.at(self.t0);
        if let Some(s) = &self.soak { st.clt_c = s.coolant_c; }
        self.st = st;
        self.seq += 1;
        let w0 = self.omega;
        let rpm0 = w0 / 6.0;
        let veh = match (st.load, &self.d.vehicle) { (LoadSpec::Vehicle { gear }, Some(v)) => Some((gear, v.clone())), _ => None };
        let j = self.d.inertia.kg_m2 + veh.as_ref().map(|(g, v)| v.inertia(*g)).unwrap_or(0.0);
        self.tq_fric = load::friction_nm(self.d.fmep(), self.g.mean_piston_speed(rpm0), self.g.displacement());
        let ts12 = if st.starter && rpm0 < self.d.starter.cutout_rpm {
            load::starter_nm(self.d.starter.torque_nm, self.d.starter.no_load_rpm, rpm0)
        } else {
            0.0
        };
        let ts = ts12 * self.supply.starter_scale() * self.supply.vbat / 12.0;
        self.tq_load = match st.load {
            LoadSpec::Brake { nm } => nm,
            LoadSpec::Vehicle { gear } => veh.as_ref().map(|(_, v)| v.load_nm(gear, rpm0)).unwrap_or(0.0),
            _ => 0.0,
        };
        let step = self.o.step_deg;
        let (step, dt, alpha, w1) = if let LoadSpec::SpeedHold { rpm } = st.load {
            let w = (rpm * 6.0).max(1.0);
            self.tq_load = self.tq_gas + ts - self.tq_fric;
            (step, step / w, 0.0, w)
        } else {
            let drive = self.tq_gas + ts - self.tq_load;
            if w0 <= 1e-6 && drive <= self.tq_fric {
                self.stop();
                return;
            }
            let alpha = (drive - self.tq_fric) / j * 180.0 / std::f64::consts::PI;
            let disc = w0 * w0 + 2.0 * alpha * step;
            if disc <= 0.0 {
                self.stop();
                return;
            }
            let dt = if alpha.abs() < 1e-9 { step / w0 } else { (-w0 + disc.sqrt()) / alpha };
            let creeps = dt > STEP_S;
            let (step, dt) = if creeps { (w0 * STEP_S + 0.5 * alpha * STEP_S * STEP_S, STEP_S) } else { (step, dt) };
            if creeps { self.leak(dt); }
            (step, dt, alpha, w0 + alpha * dt)
        };
        self.stopped = false;
        self.supply.update(dt, rpm0, ts12 / self.d.starter.torque_nm, st.vbat);
        self.accel = alpha / 6.0;
        let th1 = self.theta + step;
        self.ctx.s_per_deg = dt / step;
        self.step_t = (self.t0, dt);
        if self.vib.len() > 256 {
            let cut = self.t0 - 0.02;
            self.vib.retain(|e| e.t >= cut);
        }
        if self.exh.len() > EXHAUST_KEEP {
            let cut = self.t0 - 0.1;
            self.exh.retain(|e| e.t >= cut);
        }
        let hot = if self.t0 - self.burned_at < 0.5 { self.o.film.rise_k } else { 0.0 };
        self.wall_rise += (hot - self.wall_rise) * (dt / self.o.film.rise_s).min(1.0);
        self.throttle_step(dt, &st);
        self.air_step(dt, rpm0, &st);
        if let Some(s) = &mut self.soak {
            let usual = self.prof.at(self.t0);
            s.run(dt, self.air_g_s, usual.clt_c, usual.iat_c.unwrap_or(T_AMB - 273.15));
        }
        self.advance_cylinders(self.theta, th1, rpm0, &st);
        self.step = Some(Step { dt, alpha, theta1: th1, omega1: w1 });
    }

    /// What goes on while the crank stands: the throttle motor, the battery, air filling the manifold, compression leaking away.
    fn rest(&mut self, dt: f64) {
        let st = self.st;
        self.supply.update(dt, 0.0, if st.starter { 1.0 } else { 0.0 }, st.vbat);
        self.throttle_step(dt, &st);
        self.air_step(dt, 0.0, &st);
        self.leak(dt);
    }

    fn leak(&mut self, dt: f64) {
        let share = 1.0 - (-dt / LEAK_S).exp();
        self.tq_gas = (0..self.cyl.len()).map(|k| self.cyl[k].leak(&self.g, local(self.theta, self.tdc[k]), share)).sum();
    }

    fn stop(&mut self) {
        self.stopped = true;
        self.omega = 0.0;
        self.step = None;
        self.accel = 0.0;
    }

    fn throttle_step(&mut self, dt: f64, st: &State) {
        self.target_deg = st.throttle_deg;
        let vbat = self.supply.vbat;
        let Some(p) = self.plant.as_mut() else {
            self.angle = (st.throttle_deg, st.throttle_deg);
            return;
        };
        let n = (dt / 20e-6).ceil().max(1.0) as usize;
        let h = dt / n as f64;
        self.ctl_next = self.ctl_next.max(self.t0);
        for i in 0..n {
            match self.o.dbw_control {
                DbwControl::Ideal => {
                    if self.t0 + i as f64 * h >= self.ctl_next {
                        self.ctl_v = self.pid.update(st.throttle_deg, p, vbat);
                        self.ctl_next += throttle::DbwPid::PERIOD_S;
                    }
                    p.step(h, self.ctl_v, false, vbat);
                }
                DbwControl::Firmware => p.step(h, self.bridge_v, self.bridge_off, vbat),
            }
        }
        self.angle = (p.angle_deg(), p.angle2_deg());
    }

    /// Pressure the cylinder in firing position k breathes from.
    fn p_of(&self, k: usize) -> f64 {
        if self.runners.is_empty() { self.man.p } else { self.runners[k].p }
    }

    fn map_p(&self) -> f64 {
        if self.runners.is_empty() {
            self.man.p
        } else {
            self.runners.iter().map(|r| r.p).sum::<f64>() / self.runners.len() as f64
        }
    }

    fn air_step(&mut self, dt: f64, rpm: f64, st: &State) {
        // intake air temperature: the profile's, with the engine file's manifold heating kept
        let t_in = st.iat_c.map(|c| c + 273.15).unwrap_or(T_AMB);
        let t_man = self.d.air.temperature_k + (t_in - T_AMB) + self.soak.as_ref().map_or(0.0, |s| s.warms_air(self.air_g_s));
        self.man.temp = t_man;
        // fresh charge temperature; the wall heating over the intake stroke is modelled at IVC (`intake_stroke`)
        self.ctx.t_ivc = t_man;
        // the speed-dependent calibration, refreshed when the speed has moved by 0.5 % (powf off the per-step path)
        let r = rpm.max(500.0);
        if self.knock_tau_rpm.is_nan() || (r / self.knock_tau_rpm - 1.0).abs() > 0.005 {
            self.knock_tau_rpm = r;
            let c = &self.d.combustion;
            self.ctx.knock_tau = c.knock_tau_scale * (r / 3200.0).powf(-c.knock_tau_rpm_exp) * knock::octane_factor(self.o.fuel_ron);
        }
        for r in &mut self.runners {
            r.temp = t_man;
        }
        if !self.runners.is_empty() {
            // ITB: each runner fed by its own bore, drawn by its cylinder only during the intake stroke
            let ivo = 360.0 - self.d.valves.ivo_btdc;
            let ivc = self.ctx.ivc;
            let n = (dt / 20e-6).ceil().max(1.0) as usize;
            let h = dt / n as f64;
            for k in 0..self.runners.len() {
                let phi = local(self.theta, self.tdc[k]);
                let dv = self.g.dv_ddeg(phi);
                let drawing = (phi >= ivo || phi < ivc) && dv > 0.0;
                let ang = if self.bank[k] == 0 { self.angle.0 } else { self.angle.1 };
                for _ in 0..n {
                    let p = self.runners[k].p;
                    let m_in = self.rthr[k].mass_flow(ang, P_ATM, t_in, p);
                    let m_out = if drawing { self.d.ve(rpm, p) * p / (R_AIR * self.runners[k].temp) * dv * self.omega } else { 0.0 };
                    self.acc_air[k] += m_out * h;
                    self.runners[k].step(h, m_in, m_out);
                }
            }
            if let Some(w) = self.log.as_mut().and_then(|l| l.runner.as_mut())
                && self.o.pressure_cycles.contains(&self.cycles[0]) {
                    let row: Vec<String> = self.runners.iter().map(|r| format!("{:.2}", r.p / 1e3)).collect();
                    let _ = writeln!(w, "{},{:.1},{}", self.cycles[0], local(self.theta, self.tdc[0]), row.join(","));
                }
            return;
        }
        let n = (dt / 1e-4).ceil().max(1.0) as usize;
        let h = dt / n as f64;
        for _ in 0..n {
            let p = self.man.p;
            let m_in = self.thr.mass_flow(self.angle.0, P_ATM, t_in, p);
            let m_out = self.d.ve(rpm, p) * p / (R_AIR * self.man.temp) * self.g.displacement() * rpm / 120.0;
            self.man.step(h, m_in, m_out);
            self.air_g_s += (m_in * 1e3 - self.air_g_s) * (h / 0.1);
        }
        self.ctx.p_man = self.man.p;
    }

    fn advance_cylinders(&mut self, th0: f64, th1: f64, rpm: f64, st: &State) {
        let mut tq = 0.0;
        for k in 0..self.cyl.len() {
            self.ctx.p_man = self.p_of(k);
            let a = local(th0, self.tdc[k]);
            let b = a + (th1 - th0);
            let mut ev = std::mem::take(&mut self.events);
            ev.clear();
            let t = if b >= 360.0 {
                self.cyl[k].step(&self.g, a, 360.0, &self.ctx, &mut ev);
                self.cyl[k].step(&self.g, -360.0, b - 720.0, &self.ctx, &mut ev)
            } else {
                self.cyl[k].step(&self.g, a, b, &self.ctx, &mut ev)
            };
            if self.o.pressure_cycles.contains(&self.cycles[k]) && k == 0
                && let Some(p) = &mut self.log.as_mut().and_then(|l| l.pressure.as_mut()) {
                    let _ = writeln!(p, "{},{},{:.2},{:.4}", self.cycles[k], self.d.geometry.firing_order[k], local(th1, self.tdc[k]), self.cyl[k].p / 1e5);
                }
            if let Some(on) = self.cyl[k].onset.take() {
                self.on_knock(k, on, a, th1 - th0);
            }
            for e in &ev {
                match e {
                    CylEvent::Ivc => {
                        self.on_ivc(k, rpm, st, if b >= 360.0 { b - 720.0 } else { b });
                        self.valve_event(k, self.ctx.ivc, a, th1 - th0, rpm, 0);
                    }
                    CylEvent::Evc => self.valve_event(k, self.ctx.evc, a, th1 - th0, rpm, 1),
                    CylEvent::WindowClosed => {
                        let c = &mut self.cyl[k];
                        if c.burn.is_none() && c.rec.misfire == Misfire::None && c.charge.is_some_and(|ch| ch.m_fuel > 0.0) {
                            c.rec.misfire = Misfire::NoSpark;
                        }
                    }
                    CylEvent::Evo => {
                        self.exhaust_pulse(k, a, th1 - th0);
                        self.on_evo(k);
                    }
                }
            }
            self.events = ev;
            tq += t;
        }
        self.tq_gas = tq;
    }

    /// IVC in firing position k, in the step ending at local angle `b`.
    fn on_ivc(&mut self, k: usize, rpm: f64, st: &State, b: f64) {
        let m_air = if self.runners.is_empty() {
            let p = self.man.p;
            self.d.ve(rpm, p) * p / (R_AIR * self.man.temp) * self.g.vd
        } else {
            std::mem::take(&mut self.acc_air[k])
        };
        if !self.runners.is_empty() {
            let b = &mut self.bank_sum[self.bank[k]];
            b.0 += m_air;
            b.1 += 1;
            if k == 0 {
                let [(s0, n0), (s1, n1)] = self.bank_sum;
                // skip the start-up cycles, whose first charges were only partly drawn
                if n0 > 0 && n1 > 0 && self.cycles[0] >= 2 {
                    self.pending.push((self.sig_bank, (s0 / n0 as f64) / (s1 / n1 as f64)));
                }
                self.bank_sum = [(0.0, 0); 2];
            }
        }
        let m_fuel = if !st.key {
            0.0
        } else {
            match self.o.ecu {
                EcuMode::Ideal => m_air / (AFR_ST * st.lambda.unwrap_or(self.o.ideal_lambda)),
                EcuMode::Firmware => self.ports[k].draw(&self.o.film, st.clt_c + self.wall_rise, self.t0),
                EcuMode::None => 0.0,
            }
        };
        let (residual, ..) = self.residual.fraction(&residual::GasExchange { p_int: self.p_of(k), p_exh: P_EXH, t_int: self.man.temp, rpm,
            m_air, m_fuel_burned: m_fuel.min(m_air / AFR_ST), q_fuel: LHV * self.d.combustion.combustion_efficiency });
        // trapped temperature: the residual, the gas left at EVC expanded to manifold pressure over the overlap
        // (T_evc·(p_man/p_exh)^((γ−1)/γ); estimate, after Heywood §6.4's residual-temperature treatment), mixed with the
        // fresh charge over the intake stroke while the walls heat it (Woschni, C1 = 6.18)
        let charge = Charge { m_air, m_fuel, residual };
        let gamma = self.ctx.gamma;
        let p = self.p_of(k);
        let t_res = self.t_evc[k] * (p / P_EXH).min(1.0).powf((gamma - 1.0) / gamma);
        let (t_ivc, q_in) = cylinder::intake_stroke(&self.g, &self.ctx, charge.trapped(), residual, t_res, self.man.temp);
        self.cyl[k].trap(&self.g, &self.ctx, charge, t_ivc, b);
        self.cyl[k].rec.q_wall_in = q_in;
        let n = self.knock_gauss();
        self.cyl[k].lw_mult = (self.knock.scatter_sigma * n).exp();
        (self.cyl[k].rec.inj_dp_bar, self.cyl[k].rec.inj_vbat) = self.inj_info[k];
        if self.o.ecu == EcuMode::Ideal && st.key {
            self.ignite(k, -self.o.ideal_advance_deg, rpm);
        }
    }

    fn ignite(&mut self, k: usize, spark: f64, rpm: f64) {
        let Some(ch) = self.cyl[k].charge else { return };
        if self.cyl[k].burn.is_some() {
            return;
        }
        self.cyl[k].rec.spark = Some(spark);
        if ch.m_fuel <= 0.0 {
            self.cyl[k].rec.misfire = Misfire::NoFuel;
            return;
        }
        let lambda = ch.m_air / (AFR_ST * ch.m_fuel);
        if lambda > 1.6 {
            self.cyl[k].rec.misfire = Misfire::Lean;
            return;
        }
        if lambda < 0.6 {
            self.cyl[k].rec.misfire = Misfire::Rich;
            return;
        }
        let c = &self.d.combustion;
        let cov = if rpm < 1.5 * self.d.geometry.idle_rpm { c.cov_idle } else { c.cov_load };
        let slow = flame::slowness(flame::Charge { p: self.p_of(k), residual: ch.residual }, self.full_load);
        let delay = slow * c.ignition_delay_ms * 1e-3 * rpm * 6.0;
        let (n1, n2) = (self.gauss(), self.gauss());
        let c = &self.d.combustion;
        // burn angle grows with the chamber height (∝ volume) at spark (Hires et al., SAE 780232): earlier sparks
        // start the flame in a taller, cooler chamber. Applied to sparks earlier than 20° BTDC only, so the MBT and
        // retard calibration of S2a stands; without it knock would peak a few degrees past MBT and then fall. A slower
        // burn is sparked earlier in proportion, so its reference lies earlier too.
        let calibrated = (-20.0 * slow).max(-90.0);
        let vf = (self.g.volume(spark.min(calibrated)) / self.g.volume(calibrated)).powf(c.burn_height_exp);
        let dur = slow * vf * (c.burn_deg_base + c.burn_deg_per_krpm * rpm / 1000.0) * (1.0 + 2.0 * (lambda - 0.9).powi(2)) * (1.0 + n1 * cov / 2.0);
        let q = LHV * ch.m_fuel.min(ch.m_air / AFR_ST) * c.combustion_efficiency * (1.0 + n2 * cov);
        self.cyl[k].burn = Some(Burn { soc: spark + delay, dur: dur.max(10.0), q: q.max(0.0) });
        self.cyl[k].rec.soc = Some(spark + delay);
        self.burned_at = self.t0;
    }

    fn knock_gauss(&mut self) -> f64 {
        let u1 = ((self.knock_rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let u2 = ((self.knock_rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }

    /// Time (s) of local angle `x` inside the planned step that starts at local angle `a` and spans `span` degrees.
    fn time_in_step(&self, x: f64, a: f64, span: f64) -> f64 {
        let d = (x - a).rem_euclid(720.0);
        self.step_t.0 + (d / span).clamp(0.0, 1.0) * self.step_t.1
    }

    /// End-gas autoignition in firing position k: intensity, ringing frequency, a vibration event.
    fn on_knock(&mut self, k: usize, on: cylinder::Onset, a: f64, span: f64) {
        if self.cyl[k].charge.is_none() {
            return;
        }
        let m = self.cyl[k].trapped_mass();
        if m <= 0.0 {
            return;
        }
        let gamma = self.ctx.gamma;
        let v_on = self.g.volume(on.phi);
        let t_gas = on.p * v_on / (m * knock::R_GAS);
        let bore = self.d.geometry.bore_mm * 1e-3;
        let mut f_hz = [0.0; 5];
        for (i, f) in f_hz.iter_mut().enumerate() {
            let phi = (on.phi + i as f64 * knock::F_STEP_S * self.omega).min(self.ctx.evo);
            let t = t_gas * (v_on / self.g.volume(phi)).powf(gamma - 1.0);
            *f = knock::ring_hz(knock::MODES[0].0, bore, t, gamma);
        }
        debug_assert!(f_hz.windows(2).all(|w| w[1] <= w[0] + 1e-9), "ringing frequency falls during expansion");
        let mapo_bar = self.knock.k_int * (1.0 - on.xb) * on.p / 1e5;
        let r = &mut self.cyl[k].rec;
        r.knock_deg = Some(on.phi);
        r.mapo_bar = mapo_bar;
        r.knock_khz = f_hz[0] / 1e3;
        let t = self.time_in_step(on.phi, a, span);
        let cyl = self.d.geometry.firing_order[k] as u8;
        self.vib.push(knock::VibEvent { t, cyl, kind: knock::VibKind::Knock { mapo_bar, f_hz, tau_s: self.knock.ring_tau_s } });
    }

    /// Intake (`which` 0) or exhaust (1) valve closing in firing position k at local angle x.
    fn valve_event(&mut self, k: usize, x: f64, a: f64, span: f64, rpm: f64, which: u64) {
        // a structural resonance: frequency fixed per cylinder and valve; amplitude varies ±15 % from cycle to cycle
        let h = crate::analog::splitmix(self.o.seed ^ (self.cycles[k] << 8) ^ ((k as u64) << 2) ^ which ^ 0x7a1e);
        let hf = crate::analog::splitmix(self.o.seed ^ ((k as u64) << 2) ^ which ^ 0xf7e9);
        let (u1, u2) = ((h & 0xffff_ffff) as f64 / 4_294_967_296.0, (hf >> 32) as f64 / 4_294_967_296.0);
        let (lo, hi) = self.knock.valve_hz;
        let g = self.knock.valve_g * rpm / 1000.0 * (1.0 + 0.15 * (2.0 * u1 - 1.0));
        let t = self.time_in_step(x, a, span);
        let cyl = self.d.geometry.firing_order[k] as u8;
        self.vib.push(knock::VibEvent { t, cyl, kind: knock::VibKind::Valve { g, f_hz: lo + u2 * (hi - lo), tau_s: self.knock.valve_tau_s } });
    }

    /// The cycle's gas leaves at EVO: burned gas, or (misfire, no spark, fuel cut) the unburned mixture.
    fn exhaust_pulse(&mut self, k: usize, a: f64, span: f64) {
        let c = &self.cyl[k];
        let Some(ch) = c.charge else { return };
        let m = self.cyl[k].trapped_mass();
        if m <= 0.0 {
            return;
        }
        // the gas leaving over EVO→EVC (blowdown, then displacement with wall heat), mass-averaged
        let es = cylinder::exhaust_stroke(&self.g, &self.ctx, c.p_evo, m);
        let pulse = ExhaustPulse { seq: self.exh_seq, t: self.time_in_step(self.ctx.evo, a, span), cyl: self.d.geometry.firing_order[k] as u8,
            m_air: ch.m_air, m_fuel: ch.m_fuel, burned: c.burn.is_some(), t_gas_k: es.t_out };
        self.exh_seq += 1;
        self.t_evc[k] = es.t_evc;
        self.cyl[k].rec.q_wall_exh = es.q_wall;
        self.exh.push(pulse);
    }

    fn on_evo(&mut self, k: usize) {
        let c = &self.cyl[k];
        let r = c.rec;
        if c.burn.is_some() {
            self.pending.push((self.sig_knock[k], 1.0 + r.mapo_bar));
            self.pending.push((self.sig_knock[k], 0.0));
        }
        if r.misfire.counts() {
            self.pulses.push((k, r.misfire.code()));
        }
        if let (Some(log), Some(ch)) = (&mut self.log, c.charge) {
            let lambda = if ch.m_fuel > 0.0 { ch.m_air / (AFR_ST * ch.m_fuel) } else { f64::INFINITY };
            let f = |x: Option<f64>| x.map(|v| format!("{:.2}", -v)).unwrap_or_default();
            let (kd, km, kf) = match r.knock_deg {
                Some(d) => (format!("{d:.2}"), format!("{:.3}", r.mapo_bar), format!("{:.3}", r.knock_khz)),
                None => Default::default(),
            };
            let row = format!("{:.6},{},{},{},{},{:.3},{:.2},{:.3},{:.3},{:.2},{:.1},{},{:.1},{:.2},{:.3},{:.2},{kd},{km},{kf},{:.4},{:.4},{:.4},{:.4},{:.1}", self.t0, self.cycles[k],
                self.d.geometry.firing_order[k], f(r.spark), f(r.soc), lambda, ch.m_air * 1e6, ch.m_fuel * 1e6,
                r.work / self.g.vd / 1e5, r.pmax / 1e5, r.pmax_deg, r.misfire.name(), r.spark_mj, r.coil_a, r.inj_dp_bar, r.inj_vbat, r.knock_index,
                ch.residual, if ch.m_fuel > 0.0 { r.q_wall / (LHV * ch.m_fuel) } else { 0.0 },
                if ch.m_fuel > 0.0 { (r.q_wall + r.q_wall_exh - r.q_wall_in) / (LHV * ch.m_fuel) } else { 0.0 }, self.cyl[k].t_ivc());
            let res = writeln!(log.combustion, "{row}");
            log.keep(res);
        }
        self.cycles[k] += 1;
    }

    fn angle_at(&self, ts: f64) -> f64 {
        match self.step {
            Some(s) if !self.stopped => {
                let tau = (ts - self.t0).clamp(0.0, s.dt);
                self.theta + self.omega * tau + 0.5 * s.alpha * tau * tau
            }
            _ => self.theta,
        }
    }

    fn time_of(&self, angle: f64) -> Option<Time> {
        let s = self.step?;
        if self.stopped || angle > s.theta1 + 1e-9 {
            return None;
        }
        let d = (angle - self.theta).max(0.0);
        let tau = if s.alpha.abs() < 1e-9 {
            d / self.omega
        } else {
            (-self.omega + (self.omega * self.omega + 2.0 * s.alpha * d).max(0.0).sqrt()) / s.alpha
        };
        Some(Time(((self.t0 + tau) * 1e12).ceil() as i64))
    }

    fn read_outputs(&mut self, t: Time, bus: &mut Bus) {
        if self.o.ecu != EcuMode::Firmware || bus.version() == self.seen {
            return;
        }
        let key = self.prof.at(t.as_secs_f64()).key;
        let vbat = self.supply.vbat;
        for k in 0..self.cyl.len() {
            let v = bus.get(self.inj[k]);
            if v != self.inj_last[k] {
                self.inj_last[k] = v;
                if v > 0.5 {
                    self.inj_from[k] = t;
                } else if key {
                    let pulse = (t - self.inj_from[k]).as_secs_f64();
                    let dp = match self.o.fuel {
                        FuelSystem::Returnless => self.o.rail_bar + (P_ATM - self.p_of(k)) / 1e5,
                        FuelSystem::Return => self.o.rail_bar,
                    };
                    let noise = self.gauss();
                    let (m, small) = self.injector.mass_kg(pulse, vbat, dp, noise);
                    let m = m * self.soak.as_ref().map_or(1.0, |s| s.flow(dp, self.p_of(k)));
                    let wall = self.st.clt_c + self.wall_rise;
                    self.ports[k].inject(&self.o.film, wall, t.as_secs_f64(), m);
                    self.inj_info[k] = (dp, vbat);
                    if small {
                        bus.set(t, self.sig_small, 1.0);
                        bus.set(t, self.sig_small, 0.0);
                    }
                    bus.set(t, self.sig_fuel[k], m * 1e6);
                    bus.set(t, self.sig_fuel[k], 0.0);
                    bus.set(t, self.sig_current[k], self.injector.peak_current(pulse, vbat));
                    bus.set(t, self.sig_current[k], 0.0);
                }
            }
            let v = bus.get(self.ign[k]);
            if v != self.ign_last[k] {
                self.ign_last[k] = v;
                if v > 0.5 {
                    self.dwell_from[k] = t;
                    self.vbat_dwell[k] = vbat;
                } else if key {
                    let dwell = (t - self.dwell_from[k]).as_secs_f64();
                    let (i, t_lim) = self.coil.charge(dwell, 0.5 * (self.vbat_dwell[k] + vbat));
                    let e = self.coil.energy_mj(i);
                    if t_lim > self.o.overdwell.as_secs_f64() {
                        bus.set(t, self.sig_overdwell, 1.0);
                        bus.set(t, self.sig_overdwell, 0.0);
                    }
                    let phi = local(self.angle_at(t.as_secs_f64()), self.tdc[k]);
                    if (WINDOW.0..=WINDOW.1).contains(&phi) {
                        let c = &mut self.cyl[k];
                        if c.burn.is_none() {
                            c.rec.spark_mj = e;
                            c.rec.coil_a = i;
                        }
                        if e < self.o.min_spark_mj {
                            if c.charge.is_some_and(|ch| ch.m_fuel > 0.0) && c.burn.is_none() {
                                c.rec.misfire = Misfire::WeakSpark;
                            }
                        } else if c.rec.misfire == Misfire::None {
                            let rpm = self.rpm();
                            let spark = phi + self.coil.delay_s * self.omega;
                            self.ignite(k, spark, rpm);
                        }
                    } else if (-330.0..270.0).contains(&phi) {
                        bus.set(t, self.sig_phase, 1.0);
                        bus.set(t, self.sig_phase, 0.0);
                    }
                }
            }
        }
        self.seen = bus.version();
    }

    fn sample(&mut self, t: Time, bus: &mut Bus) {
        if t < self.next_log {
            return;
        }
        while self.next_log <= t {
            self.next_log = self.next_log + self.o.log_period;
        }
        let ts = t.as_secs_f64();
        let st = self.prof.at(ts);
        bus.set(t, self.sig_rpm, (self.rpm() * 10.0).round() / 10.0);
        bus.set(t, self.sig_run, if st.expect_running { 1.0 } else { 0.0 });
        bus.set(t, self.sig_vbat, self.supply.vbat);
        let (i, off) = match &self.plant {
            Some(p) => (p.i, self.o.dbw_control == DbwControl::Firmware && self.bridge_off),
            None => (0.0, false),
        };
        for (sig, v) in self.sig_dbw.iter().zip([self.angle.0, self.angle.1, self.target_deg, i, if off { 1.0 } else { 0.0 }]) {
            bus.set(t, *sig, (v * 1e3).round() / 1e3);
        }
        let map = self.map_p();
        let bridge = match self.o.dbw_control { DbwControl::Ideal => self.ctl_v, DbwControl::Firmware => self.bridge_v };
        if let Some(log) = &mut self.log {
            let r = writeln!(log.engine, "{:.6},{:.1},{:.0},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.1},{:.1},{:.2},{:.2},{:.3},{:.2}", ts, self.omega / 6.0, self.accel,
                map / 1e3, self.angle.0, self.tq_gas, self.tq_fric, self.tq_load, self.supply.vbat, self.supply.i_alt,
                self.supply.i_starter, self.angle.1, self.target_deg, i, bridge);
            log.keep(r);
        }
    }
}

impl Model for Engine {
    fn next_event(&self) -> Option<Time> {
        let log = self.next_log;
        if self.stopped {
            return Some(Time(((self.t0 + POLL_S) * 1e12).ceil() as i64).min(log));
        }
        let s = self.step?;
        let end = Time(((self.t0 + s.dt) * 1e12).ceil() as i64);
        let edge = self.time_of(self.wheel.next_angle()).unwrap_or(end);
        Some(end.min(edge).min(log))
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        let ts = t.as_secs_f64();
        self.bridge_v = bus.get(self.sig_hv);
        self.bridge_off = bus.get(self.sig_hoff) > 0.5;
        loop {
            while let Some(te) = self.time_of(self.wheel.next_angle()) {
                if te > t {
                    break;
                }
                let rpm = self.omega / 6.0;
                self.wheel.fire(t, bus, rpm);
            }
            if self.stopped {
                if ts >= self.t0 + POLL_S - 1e-12 {
                    self.rest(ts - self.t0);
                    self.t0 = ts;
                    self.plan_step();
                    if !self.stopped {
                        continue;
                    }
                }
                break;
            }
            let Some(s) = self.step else { break };
            if self.t0 + s.dt <= ts + 1e-13 {
                self.theta = s.theta1;
                self.omega = s.omega1;
                self.t0 += s.dt;
                for (k, code) in std::mem::take(&mut self.pulses) {
                    for sig in [self.sig_misfire, self.sig_misfire_of[k]] {
                        bus.set(t, sig, code);
                        bus.set(t, sig, 0.0);
                    }
                }
                for (sig, v) in std::mem::take(&mut self.pending) {
                    bus.set(t, sig, v);
                }
                self.plan_step();
            } else {
                break;
            }
        }
        self.read_outputs(t, bus);
        self.sample(t, bus);
    }
}

impl EngineClock for Engine {
    fn angle_deg(&self, t: Time) -> f64 {
        self.angle_at(t.as_secs_f64()).rem_euclid(720.0)
    }
    fn rpm(&self) -> f64 {
        self.omega / 6.0
    }
}

impl Plant for Engine {
    fn sense(&self, q: crate::model::Quantity) -> Option<f64> {
        use crate::model::Quantity as Q;
        Some(match q {
            Q::MapKpa => self.map_p() / 1e3,
            Q::RunnerKpa(k) => self.runners.get(k as usize)?.p / 1e3,
            Q::ThrottleDeg => self.angle.0,
            Q::PedalPct => self.st.pedal,
            Q::CltC => self.st.clt_c,
            Q::IatC if let Some(s) = &self.soak => s.sensor_c,
            Q::IatC => self.st.iat_c.unwrap_or(T_AMB - 273.15),
            Q::Vbat => self.supply.vbat,
        })
    }

    fn step_seq(&self) -> u64 {
        self.seq
    }

    fn vibration(&self) -> Option<knock::Vibration<'_>> {
        Some(knock::Vibration { events: &self.vib, rpm: self.rpm(), background_g_rms: self.knock.background_g * (self.rpm() / 1000.0).powi(2),
            g_per_bar: self.knock.g_per_bar, coupling_other: self.knock.coupling_other })
    }

    fn exhaust(&self) -> Option<&[ExhaustPulse]> {
        Some(&self.exh)
    }

    fn finish(&mut self) -> anyhow::Result<()> {
        if let Some(l) = &mut self.log {
            l.finish()?;
        }
        Ok(())
    }
}
