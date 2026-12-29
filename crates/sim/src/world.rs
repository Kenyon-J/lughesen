//! The kernel: advances virtual time to the next event of any model or hardware block, settles each instant with
//! delta passes (like VHDL delta cycles), delivers interrupt-style handlers with a modelled latency, and feeds every
//! change to the recorder and the checks.
use crate::{
    boardfile::Board,
    bus::{Bus, SignalId},
    fault::{Fault, FaultModel},
    gate::{Gate, GateParams},
    hal_sim::SimHal,
    model::{Model, Plant},
    observer::{Check, CheckResult, Ctx, Observer},
    paths::{level_value, InputPaths, OutputPaths},
    time::Time,
};
use anyhow::ensure;
use lughesen_board::{self as lb, Level};
use lughesen_hal::{Firmware, InputId, Slot, Ticks, Timebase};
use rand_chacha::{rand_core::RngCore, ChaCha8Rng};

#[derive(Clone, Copy, Debug)]
pub struct Latency {
    pub fixed: Time,
    pub jitter: Time,
}

#[derive(Clone, Copy, Debug)]
pub struct WorldConfig {
    pub end: Time,
    pub tick_hz: u32,
    pub compare_slots: usize,
    pub tick_period: Time,
    pub latency: Latency,
}

#[derive(Clone, Copy, Debug)]
enum Isr {
    Edge { input: InputId, capture: Option<Ticks>, level: Level },
    Compare(Slot),
    Tick,
    Readback(u32),
    KnockDone(lughesen_hal::AnalogId),
    SpiDone(lughesen_hal::SpiDev),
}

struct Watch {
    sig: SignalId,
    input: InputId,
    capture: bool,
    last: f64,
}

struct RbChan {
    drv: SignalId,
    fault: SignalId,
    cur: f64,
    prev: f64,
    last_change: Time,
}

impl RbChan {
    fn observe(&mut self, t: Time, v: f64) {
        if v != self.cur {
            self.prev = self.cur;
            self.cur = v;
            self.last_change = t;
        }
    }
}

pub struct World<F> {
    pub bus: Bus,
    pub board: Board,
    pub fw: F,
    pub plant: Box<dyn Plant>,
    pub hal: SimHal,
    pub recorder: Option<crate::recorder::Recorder>,
    models: Vec<Box<dyn Model>>,
    cfg: WorldConfig,
    rng: ChaCha8Rng,
    isr: Vec<(Time, u64, Isr)>,
    seq: u64,
    next_tick: Time,
    readback_due: Option<Time>,
    watches: Vec<Watch>,
    rb: Vec<RbChan>,
    pins: Vec<SignalId>,
    observers: Vec<Box<dyn Observer>>,
    checks: Vec<Box<dyn Check>>,
    plant_seq: u64,
    /// The wideband heater pin (PW), when a sensor is fitted.
    wb_pin: Option<SignalId>,
}

impl<F: Firmware<SimHal>> World<F> {
    pub fn new(
        cfg: WorldConfig,
        board: Board,
        plant: impl FnOnce(&mut Bus) -> anyhow::Result<Box<dyn Plant>>,
        faults: Vec<Fault>,
        fw: F,
        rng: ChaCha8Rng,
    ) -> anyhow::Result<Self> {
        let mut bus = Bus::new();
        let outs = OutputPaths::new(&board, &mut bus);
        let gate = Gate::new(GateParams::from_board(&board), &mut bus);
        let ins = InputPaths::new(&board, &mut bus);
        let fm = FaultModel::new(faults, &board, &mut bus)?;
        let hb = board.hbridge.as_ref().map(|h| crate::hbridge::HBridge::new(h, &mut bus));
        let plant = plant(&mut bus)?;
        let pins = lb::out::ALL.iter().map(|o| bus.signal(&format!("pin.{}", o.name))).collect();
        let watches = board
            .inputs
            .iter()
            .map(|p| {
                let input = InputId(p.id as u8);
                Watch {
                    sig: bus.signal(&format!("mcu.{}", p.net)),
                    input,
                    capture: matches!(input.input().mode, lb::Mode::Alt { .. }),
                    last: 0.0,
                }
            })
            .collect();
        let rb = board
            .readback_order
            .iter()
            .map(|&i| {
                let net = &board.outputs[i].net;
                RbChan {
                    drv: bus.signal(&format!("drv.{net}")),
                    fault: bus.signal(&format!("fault.{net}")),
                    cur: 0.0,
                    prev: 0.0,
                    last_change: Time(i64::MIN / 2),
                }
            })
            .collect();
        let hal = SimHal::new(cfg.tick_hz, cfg.compare_slots, &board.outputs[board.watchdog_kick].net)?;
        Ok(World {
            bus,
            fw,
            plant,
            hal,
            recorder: None,
            models: {
                let mut m: Vec<Box<dyn Model>> = vec![Box::new(ins), Box::new(gate), Box::new(outs), Box::new(fm)];
                if let Some(h) = hb {
                    m.push(Box::new(h));
                }
                m
            },
            next_tick: cfg.tick_period,
            cfg,
            rng,
            isr: Vec::new(),
            seq: 0,
            readback_due: None,
            watches,
            rb,
            pins,
            observers: Vec::new(),
            checks: Vec::new(),
            plant_seq: 0,
            wb_pin: None,
            board,
        })
    }

    /// Fit a wideband sensor: the L9780 on its chip select (SPI at the data-sheet timing) and the sensor; the
    /// heater pin (active low) idles high, heater off, until the firmware drives it.
    pub fn attach_wideband(&mut self, l: crate::wideband::l9780::L9780, s: crate::wideband::WbSetup, heater: lughesen_hal::OutputId) {
        use crate::wideband::*;
        let dev = s.dev;
        self.hal.wb = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        self.hal.wb.attach_l9780(dev, l);
        self.hal.wb.attach_sensor(WbSensor::new(s));
        let out = heater.output();
        let pin = self.pins[heater.0 as usize];
        self.bus.init(pin, level_value(out.idle));
        self.wb_pin = Some(pin);
    }

    /// The wideband sensor, its gas and the L9780 to `t`; FVOUT to its ADC channel.
    fn step_wideband(&mut self, t: Time) {
        let Some(pin) = self.wb_pin else { return };
        let vbat = self.plant.sense(crate::model::Quantity::Vbat).unwrap_or(14.0);
        self.hal.wb.advance(t, self.plant.exhaust(), vbat);
        self.hal.wb.set_heater_pin(t, self.bus.get(pin));
        if let Some((ch, v)) = self.hal.wb.fvout() {
            self.hal.analog.set_external(ch, t, v);
        }
    }

    pub fn add_observer(&mut self, o: Box<dyn Observer>) { self.observers.push(o); }
    pub fn add_check(&mut self, c: Box<dyn Check>) { self.checks.push(c); }
    pub fn results(&self) -> Vec<CheckResult> { self.checks.iter().map(|c| c.result()).collect() }

    pub fn run(&mut self) -> anyhow::Result<()> {
        self.hal.now = Time::ZERO;
        if let Some((ch, v)) = self.hal.wb.fvout() {
            self.hal.analog.set_external(ch, Time::ZERO, v);
        }
        self.hal.analog.refresh(Time::ZERO, &*self.plant);
        self.fw.init(&mut self.hal);
        self.settle(Time::ZERO)?;
        let mut last = Time::ZERO;
        let mut same = 0u32;
        loop {
            let t = self.next_time();
            if t > self.cfg.end {
                break;
            }
            ensure!(t >= last, "time went backwards ({} -> {} ps)", last.0, t.0);
            same = if t == last { same + 1 } else { 0 };
            ensure!(same < 1000, "no progress at t = {} ps", t.0);
            last = t;
            self.settle(t)?;
        }
        self.plant.finish()?;
        let end = self.cfg.end;
        let ctx = Ctx { clock: &*self.plant, bus: &self.bus, board: &self.board };
        for o in &mut self.observers {
            o.finish(end, &ctx);
        }
        for c in &mut self.checks {
            c.finish(end, &ctx);
        }
        if let Some(r) = &mut self.recorder {
            r.finish(end, &ctx);
        }
        Ok(())
    }

    fn next_time(&self) -> Time {
        [
            self.plant.next_event(),
            self.hal.next_compare(),
            self.isr.first().map(|e| e.0),
            self.readback_due,
            self.hal.knock.next_done(),
            self.hal.wb.next_done(),
            self.hal.wb.next_event(),
        ]
        .into_iter()
        .chain(self.models.iter().map(|m| m.next_event()))
        .flatten()
        .fold(self.next_tick, Time::min)
    }

    fn push_isr(&mut self, t: Time, isr: Isr) {
        let j = self.cfg.latency.jitter.0 as u64;
        let extra = if j == 0 { 0 } else { (self.rng.next_u64() % (j + 1)) as i64 };
        let at = t + self.cfg.latency.fixed + Time(extra);
        self.seq += 1;
        let key = (at, self.seq);
        let pos = self.isr.partition_point(|e| (e.0, e.1) <= key);
        self.isr.insert(pos, (at, self.seq, isr));
    }

    fn apply_pin_writes(&mut self, t: Time) {
        for (out, v) in std::mem::take(&mut self.hal.pin_writes) {
            self.bus.set(t, self.pins[out.0 as usize], v);
        }
    }

    fn settle(&mut self, t: Time) -> anyhow::Result<()> {
        self.hal.now = t;
        self.apply_pin_writes(t);
        let mut pass = 0;
        loop {
            pass += 1;
            ensure!(pass < 1000, "no settled state at t = {} ps (combinational loop)", t.0);
            self.plant.advance(t, &mut self.bus);
            let seq = self.plant.step_seq();
            if seq != self.plant_seq {
                self.plant_seq = seq;
                self.hal.analog.refresh_fast(t, &*self.plant);
            }
            for m in &mut self.models {
                m.advance(t, &mut self.bus);
            }
            self.step_wideband(t);
            if self.next_tick <= t {
                self.next_tick = self.next_tick + self.cfg.tick_period;
                self.push_isr(t, Isr::Tick);
            }
            let due: Vec<usize> = (0..self.hal.slots.len())
                .filter(|&i| self.hal.slots[i].is_some_and(|c| !c.fired && c.at <= t))
                .collect();
            for i in due {
                if let Some(c) = &mut self.hal.slots[i] {
                    c.fired = true;
                }
                self.push_isr(t, Isr::Compare(Slot(i as u8)));
            }
            if self.readback_due.is_some_and(|d| d <= t) {
                self.readback_due = None;
                let bits = self.sample_readback(t);
                self.push_isr(t, Isr::Readback(bits));
            }
            if self.hal.knock.next_done().is_some_and(|d| d <= t) {
                for ch in self.hal.knock.complete(t, &*self.plant) {
                    self.push_isr(t, Isr::KnockDone(ch));
                }
            }
            while self.hal.wb.next_done().is_some_and(|d| d <= t) {
                if let Some(dev) = self.hal.wb.complete(t) {
                    self.push_isr(t, Isr::SpiDone(dev));
                }
            }
            let mut edges = Vec::new();
            for w in &mut self.watches {
                let v = self.bus.get(w.sig);
                if v != w.last {
                    w.last = v;
                    let level = if v > 0.5 { Level::High } else { Level::Low };
                    edges.push(Isr::Edge { input: w.input, capture: w.capture.then(|| self.hal.ticks_at(t)), level });
                }
            }
            for e in edges {
                self.push_isr(t, e);
            }
            let ran = self.run_isrs(t);
            if !self.bus.take_dirty() && !ran {
                break;
            }
        }
        self.publish();
        Ok(())
    }

    fn run_isrs(&mut self, t: Time) -> bool {
        let mut ran = false;
        while self.isr.first().is_some_and(|e| e.0 <= t) {
            let (_, _, isr) = self.isr.remove(0);
            ran = true;
            self.hal.now = t;
            self.hal.analog.refresh(t, &*self.plant);
            for w in &self.watches {
                self.hal.input_levels[w.input.0 as usize] = if self.bus.get(w.sig) > 0.5 { Level::High } else { Level::Low };
            }
            match isr {
                Isr::Edge { input, capture, level } => {
                    let at = capture.unwrap_or_else(|| self.hal.now());
                    self.fw.on_input_edge(&mut self.hal, input, at, level);
                }
                Isr::Compare(slot) => {
                    // not an edge put in the slot since this interrupt became pending
                    if let Some(c) = self.hal.slots[slot.0 as usize].take_if(|c| c.fired) {
                        self.bus.set(t, self.pins[c.out.0 as usize], level_value(c.level));
                        self.fw.on_compare(&mut self.hal, slot);
                    }
                }
                Isr::Tick => self.fw.on_tick(&mut self.hal),
                Isr::Readback(bits) => self.fw.on_readback(&mut self.hal, bits),
                Isr::KnockDone(ch) => self.fw.on_knock_done(&mut self.hal, ch),
                Isr::SpiDone(dev) => self.fw.on_spi_done(&mut self.hal, dev),
            }
            self.apply_pin_writes(t);
            if std::mem::take(&mut self.hal.readback_req) && self.readback_due.is_none() {
                self.readback_due = Some(t + self.board.readback_duration);
            }
        }
        ran
    }

    fn sample_readback(&mut self, t: Time) -> u32 {
        let settle = self.board.readback_settle;
        let mut bits = 0u32;
        for (b, ch) in self.rb.iter_mut().enumerate() {
            let drv = ch.drv;
            for c in self.bus.pending().iter().filter(|c| c.id == drv) {
                ch.observe(c.t, c.value);
            }
            let fault = self.bus.get(ch.fault);
            let v = if fault > 0.5 {
                1.0
            } else if fault < -0.5 {
                0.0
            } else if t - ch.last_change < settle {
                ch.prev
            } else {
                ch.cur
            };
            if v > 0.5 {
                bits |= 1 << b;
            }
        }
        bits
    }

    fn publish(&mut self) {
        let samples = self.hal.wb.take_samples();
        if self.bus.pending().is_empty() && self.hal.notes.is_empty() && self.hal.errors.is_empty()
            && self.hal.wb.errors.is_empty() && samples.is_empty() {
            return;
        }
        let changes = self.bus.drain();
        for ch in &mut self.rb {
            let drv = ch.drv;
            for c in changes.iter().filter(|c| c.id == drv) {
                ch.observe(c.t, c.value);
            }
        }
        let notes = std::mem::take(&mut self.hal.notes);
        let errors = std::mem::take(&mut self.hal.errors);
        let spi_errors = std::mem::take(&mut self.hal.wb.errors);
        let ctx = Ctx { clock: &*self.plant, bus: &self.bus, board: &self.board };
        let rec = self.recorder.iter_mut().map(|r| r as &mut dyn Observer);
        let all: Vec<&mut dyn Observer> = self
            .observers
            .iter_mut()
            .map(|o| o.as_mut())
            .chain(self.checks.iter_mut().map(|c| c.as_mut() as &mut dyn Observer))
            .chain(rec)
            .collect();
        for o in all {
            for c in &changes {
                o.on_change(c, &ctx);
            }
            for smp in &samples {
                o.on_wb_sample(smp, &ctx);
            }
            for (t, n) in &notes {
                o.on_note(*t, n, &ctx);
            }
            for (t, e, out) in &errors {
                o.on_schedule_error(*t, *e, *out, &ctx);
            }
            for (t, e, dev) in &spi_errors {
                o.on_spi_error(*t, *e, *dev, &ctx);
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use crate::bus::Change;
    use crate::fault::FaultKind;
    use crate::model::Plant;
    use crate::wheel::{WheelConfig, WheelStub};
    use lughesen_hal::*;
    use rand_chacha::rand_core::SeedableRng;
    use std::{cell::RefCell, rc::Rc};

    #[derive(Default)]
    struct Probe {
        ticks: u32,
        crank: Vec<Ticks>,
        bits: Vec<u32>,
        schedule_at_init: Option<u32>,
        readback_at_tick: Option<u32>,
        past_at_init: bool,
        /// At the first tick, move the edge in slot 0 this far ahead.
        move_at_tick: Option<u32>,
    }

    impl<H: Hal> Firmware<H> for Probe {
        fn init(&mut self, hal: &mut H) {
            let inj = OutputId::find("INJ1_CMD").unwrap();
            if let Some(d) = self.schedule_at_init {
                let at = hal.now().add(d);
                hal.schedule(Slot(0), inj, Level::High, at).unwrap();
            }
            if self.past_at_init {
                let _ = hal.schedule(Slot(1), inj, Level::High, Ticks(u32::MAX));
            }
        }
        fn on_input_edge(&mut self, _h: &mut H, input: InputId, at: Ticks, level: Level) {
            if input.input().name == "TRIG_CRANK" && level == Level::High {
                self.crank.push(at);
            }
        }
        fn on_compare(&mut self, _h: &mut H, _s: Slot) {}
        fn on_tick(&mut self, hal: &mut H) {
            self.ticks += 1;
            if Some(self.ticks) == self.readback_at_tick {
                hal.start_readback();
            }
            if let Some(d) = self.move_at_tick.take() {
                assert!(hal.cancel(Slot(0)));
                hal.schedule(Slot(0), OutputId::find("INJ1_CMD").unwrap(), Level::High, hal.now().add(d)).unwrap();
            }
        }
        fn on_readback(&mut self, _h: &mut H, bits: u32) { self.bits.push(bits); }
    }

    struct Collect(Rc<RefCell<Vec<(String, Change)>>>, Rc<RefCell<u32>>);
    impl Observer for Collect {
        fn on_change(&mut self, c: &Change, ctx: &Ctx) { self.0.borrow_mut().push((ctx.bus.name(c.id).to_string(), *c)); }
        fn on_schedule_error(&mut self, _t: Time, _e: ScheduleError, _o: OutputId, _c: &Ctx) { *self.1.borrow_mut() += 1; }
    }

    type Log = Rc<RefCell<Vec<(String, Change)>>>;

    fn world(p: Probe, end: Time, faults: Vec<Fault>) -> (World<Probe>, Log, Rc<RefCell<u32>>) {
        let mut rng = ChaCha8Rng::seed_from_u64(3);
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut rng).unwrap();
        let cfg = WorldConfig { end, tick_hz: 100_000_000, compare_slots: 6, tick_period: Time::ms(1),
            latency: Latency { fixed: Time::ns(200), jitter: Time::ZERO } };
        let wheel = WheelConfig { rpm: 6000.0, teeth: 36, missing: 1, cam_angle_deg: 650.0,
            crank_net: "TRIG_CRANK".into(), cam_net: "TRIG_CAM1".into() };
        let mut w = World::new(cfg, board, |bus| Ok(Box::new(WheelStub::new(&wheel, bus)?) as Box<dyn Plant>), faults, p, rng).unwrap();
        let (log, errs) = (Rc::new(RefCell::new(Vec::new())), Rc::new(RefCell::new(0)));
        w.add_observer(Box::new(Collect(log.clone(), errs.clone())));
        (w, log, errs)
    }

    #[test]
    fn compare_edge_lands_at_compare_time_plus_latency() {
        let (mut w, log, _) = world(Probe { schedule_at_init: Some(1000), ..Default::default() }, Time::ms(1), vec![]);
        w.run().unwrap();
        let log = log.borrow();
        let e = log.iter().find(|(n, c)| n == "pin.INJ1_CMD" && c.value == 1.0).unwrap();
        assert_eq!(e.1.t, Time::us(10) + Time::ns(200));
    }

    /// The tick and the edge fall due together and the tick runs first, with the compare interrupt already pending.
    #[test]
    fn a_pending_compare_does_not_take_the_next_edge_in_its_slot() {
        let p = Probe { schedule_at_init: Some(100_000), move_at_tick: Some(5000), ..Default::default() };
        let (mut w, log, _) = world(p, Time::ms(2), vec![]);
        w.run().unwrap();
        let edges: Vec<Time> = log.borrow().iter().filter(|(n, c)| n == "pin.INJ1_CMD" && c.value == 1.0).map(|e| e.1.t).collect();
        assert_eq!(edges, [Time::us(1050) + Time::ns(400)]);
    }

    #[test]
    fn ticks_run_at_1khz() {
        let (mut w, _, _) = world(Probe::default(), Time::us(10_500), vec![]);
        w.run().unwrap();
        assert_eq!(w.fw.ticks, 10);
    }

    #[test]
    fn crank_edges_carry_capture_ticks() {
        let (mut w, _, _) = world(Probe::default(), Time::ms(1), vec![]);
        w.run().unwrap();
        assert_eq!(w.fw.crank[0], Ticks(0));
        let d = w.fw.crank[1].since(w.fw.crank[0]);
        assert!((27_777..=27_778).contains(&d), "{d}");
    }

    #[test]
    fn readback_reports_faults() {
        let f = Fault { at: Time::ms(1), net: "INJ3_CMD".into(), kind: FaultKind::ReadsOn };
        let (mut w, _, _) = world(Probe { readback_at_tick: Some(2), ..Default::default() }, Time::ms(3), vec![f]);
        w.run().unwrap();
        assert_eq!(w.fw.bits, vec![1 << 2]);
    }

    #[derive(Default)]
    struct SpiProbe { ticks: u32, restart: bool, done: Vec<(Ticks, SpiDev, usize)>, errs: Vec<SpiError> }
    impl<H: Hal> Firmware<H> for SpiProbe {
        fn init(&mut self, _h: &mut H) {}
        fn on_input_edge(&mut self, _h: &mut H, _i: InputId, _a: Ticks, _l: Level) {}
        fn on_compare(&mut self, _h: &mut H, _s: Slot) {}
        fn on_tick(&mut self, hal: &mut H) {
            self.ticks += 1;
            if self.ticks == 1 {
                let dev = SpiDev::find("WB_CS").unwrap();
                for _ in 0..2 {
                    if let Err(e) = hal.start_spi(dev, &[1; 8]) { self.errs.push(e); }
                }
            }
        }
        fn on_readback(&mut self, _h: &mut H, _b: u32) {}
        fn on_spi_done(&mut self, hal: &mut H, dev: SpiDev) {
            self.done.push((hal.now(), dev, hal.spi_rx(dev).len()));
            if self.restart && self.done.len() == 1 {
                hal.start_spi(dev, &[2; 4]).unwrap();
            }
        }
    }

    fn spi_world(p: SpiProbe) -> World<SpiProbe> {
        use crate::wideband::*;
        let mut rng = ChaCha8Rng::seed_from_u64(3);
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut rng).unwrap();
        let cfg = WorldConfig { end: Time::ms(3), tick_hz: 100_000_000, compare_slots: 6, tick_period: Time::ms(1),
            latency: Latency { fixed: Time::ns(200), jitter: Time::ZERO } };
        let wheel = WheelConfig { rpm: 6000.0, teeth: 36, missing: 1, cam_angle_deg: 650.0,
            crank_net: "TRIG_CRANK".into(), cam_net: "TRIG_CAM1".into() };
        let mut w = World::new(cfg, board, |bus| Ok(Box::new(WheelStub::new(&wheel, bus)?) as Box<dyn Plant>), vec![], p, rng).unwrap();
        let dev = SpiDev::find("WB_CS").unwrap();
        w.hal.wb = WidebandBank::with_device(dev, SPI_CLOCK_HZ, T_LEAD, T_LAG);
        w
    }

    #[test]
    fn spi_transfer_completes_after_its_time_plus_latency() {
        let mut w = spi_world(SpiProbe::default());
        w.run().unwrap();
        assert_eq!(w.fw.errs, vec![SpiError::Busy]);
        // started in the 1 ms tick handler (+200 ns latency); 375 ns + 16 us + 50 ns later, plus the latency again
        let at = Time::ms(1) + Time::ns(200) + Time::ns(375) + Time::us(16) + Time::ns(50) + Time::ns(200);
        let dev = SpiDev::find("WB_CS").unwrap();
        assert_eq!(w.fw.done, vec![(w.hal.ticks_at(at), dev, 8)]);
    }

    #[test]
    fn spi_tcsn_violation_reaches_observers() {
        use crate::wideband::*;
        struct Spy(Rc<RefCell<u32>>);
        impl Observer for Spy {
            fn on_spi_error(&mut self, _t: Time, _e: SpiViolation, _d: SpiDev, _c: &Ctx) { *self.0.borrow_mut() += 1; }
        }
        let mut w = spi_world(SpiProbe { restart: true, ..Default::default() });
        let n = Rc::new(RefCell::new(0));
        w.add_observer(Box::new(Spy(n.clone())));
        w.run().unwrap();
        // the restart in on_spi_done begins 200 ns after the end, well inside tCSN
        assert_eq!(w.fw.done.len(), 2);
        assert_eq!(*n.borrow(), 1);
    }

    #[test]
    fn scheduling_in_the_past_is_reported() {
        let (mut w, _, errs) = world(Probe { past_at_init: true, ..Default::default() }, Time::ms(1), vec![]);
        w.run().unwrap();
        assert_eq!(*errs.borrow(), 1);
    }

    #[derive(Default)]
    struct KProbe { errs: Vec<KnockError>, done: Vec<(Ticks, AnalogId, usize)> }

    impl<H: Hal> Firmware<H> for KProbe {
        fn init(&mut self, hal: &mut H) {
            let (k1, k2) = (AnalogId::find("KNOCK1").unwrap(), AnalogId::find("KNOCK2").unwrap());
            let at = hal.now().add(1000);
            let w = KnockWindow { ch: k1, start: at, samples: 100, rate_hz: 100_000 };
            let mut try_ = |w: KnockWindow| if let Err(e) = hal.start_knock(w) { self.errs.push(e) };
            try_(KnockWindow { ch: AnalogId::find("AN1").unwrap(), ..w });
            try_(KnockWindow { samples: 0, ..w });
            try_(KnockWindow { samples: 1025, ..w });
            try_(KnockWindow { rate_hz: 5_000, ..w });
            try_(KnockWindow { start: Ticks(u32::MAX), ..w });
            try_(w);
            try_(w);
            try_(KnockWindow { ch: k2, samples: 10, ..w });
        }
        fn on_input_edge(&mut self, _h: &mut H, _i: InputId, _a: Ticks, _l: Level) {}
        fn on_compare(&mut self, _h: &mut H, _s: Slot) {}
        fn on_tick(&mut self, _h: &mut H) {}
        fn on_readback(&mut self, _h: &mut H, _b: u32) {}
        fn on_knock_done(&mut self, hal: &mut H, ch: AnalogId) { self.done.push((hal.now(), ch, hal.knock_samples(ch).len())); }
    }

    #[test]
    fn knock_captures_complete_after_their_samples() {
        let mut rng = ChaCha8Rng::seed_from_u64(3);
        let board = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut rng).unwrap();
        let cfg = WorldConfig { end: Time::ms(2), tick_hz: 100_000_000, compare_slots: 6, tick_period: Time::ms(1),
            latency: Latency { fixed: Time::ns(200), jitter: Time::ZERO } };
        let wheel = WheelConfig { rpm: 6000.0, teeth: 36, missing: 1, cam_angle_deg: 650.0,
            crank_net: "TRIG_CRANK".into(), cam_net: "TRIG_CAM1".into() };
        let mut w = World::new(cfg, board, |bus| Ok(Box::new(WheelStub::new(&wheel, bus)?) as Box<dyn Plant>), vec![], KProbe::default(), rng).unwrap();
        let ids = [AnalogId::find("KNOCK1").unwrap(), AnalogId::find("KNOCK2").unwrap()];
        w.hal.knock = crate::knock::KnockBank::new(&ids);
        w.run().unwrap();
        use KnockError::*;
        assert_eq!(w.fw.errs, vec![NotKnockChannel, TooLong, TooLong, BadRate, InPast, Busy]);
        // 10 samples at 100 kHz from 10 µs: done at 110 µs; 100 samples: 1010 µs; plus 200 ns latency
        assert_eq!(w.fw.done, vec![(Ticks(11_020), ids[1], 10), (Ticks(101_020), ids[0], 100)]);
    }
}
