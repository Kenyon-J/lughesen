//! Run data: every signal change (events.csv) and one row per spark / injection (cycles.csv).
use crate::{
    boardfile::{Board, OutputKind},
    bus::{Bus, Change, SignalId},
    observer::{Ctx, Observer},
    time::Time,
};
use lughesen_hal::Note;
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

pub struct Recorder {
    events: Option<BufWriter<File>>,
    cycles: BufWriter<File>,
    kinds: HashMap<SignalId, (String, OutputKind)>,
    by_out: HashMap<u8, SignalId>,
    rise: HashMap<SignalId, Time>,
    planned: HashMap<SignalId, f64>,
    err: Option<std::io::Error>,
    pub event_count: u64,
}

impl Recorder {
    pub fn new(dir: &Path, bus: &Bus, board: &Board, record_events: bool) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let events = if record_events {
            let mut w = BufWriter::new(File::create(dir.join("events.csv"))?);
            writeln!(w, "time_ps,signal,value")?;
            for (n, v) in bus.iter() {
                writeln!(w, "0,{n},{v}")?;
            }
            Some(w)
        } else {
            None
        };
        let mut cycles = BufWriter::new(File::create(dir.join("cycles.csv"))?);
        writeln!(cycles, "time_s,output,kind,commanded_deg,delivered_deg,width_us,rpm")?;
        let mut kinds = HashMap::new();
        let mut by_out = HashMap::new();
        for o in &board.outputs {
            if matches!(o.kind, OutputKind::Ignition | OutputKind::Injector)
                && let Some(s) = bus.lookup(&format!("drv.{}", o.net)) {
                    kinds.insert(s, (o.net.clone(), o.kind));
                    by_out.insert(o.id as u8, s);
                }
        }
        Ok(Recorder { events, cycles, kinds, by_out, rise: HashMap::new(), planned: HashMap::new(), err: None, event_count: 0 })
    }

    pub fn take_error(&mut self) -> Option<std::io::Error> { self.err.take() }

    fn keep(&mut self, r: std::io::Result<()>) {
        if let Err(e) = r {
            self.err.get_or_insert(e);
        }
    }
}

impl Observer for Recorder {
    fn on_change(&mut self, c: &Change, ctx: &Ctx) {
        self.event_count += 1;
        if let Some(w) = &mut self.events {
            let r = writeln!(w, "{},{},{}", c.t.0, ctx.bus.name(c.id), c.value);
            self.keep(r);
        }
        let Some((net, kind)) = self.kinds.get(&c.id).cloned() else { return };
        if c.value > 0.5 {
            self.rise.insert(c.id, c.t);
            return;
        }
        let Some(r) = self.rise.remove(&c.id) else { return };
        let width_us = (c.t - r).as_secs_f64() * 1e6;
        let row = match kind {
            OutputKind::Ignition => {
                let cmd = self.planned.remove(&c.id).map(|a| format!("{a:.3}")).unwrap_or_default();
                format!("{:.9},{net},spark,{cmd},{:.3},{width_us:.2},{:.1}", c.t.as_secs_f64(), ctx.clock.angle_deg(c.t), ctx.clock.rpm())
            }
            _ => format!("{:.9},{net},injection,,,{width_us:.2},{:.1}", c.t.as_secs_f64(), ctx.clock.rpm()),
        };
        let r = writeln!(self.cycles, "{row}");
        self.keep(r);
    }

    fn on_note(&mut self, _t: Time, n: &Note, _ctx: &Ctx) {
        if let Note::SparkPlanned { out, angle_deg } = n
            && let Some(s) = self.by_out.get(&out.0) {
                self.planned.insert(*s, *angle_deg as f64);
            }
    }

    fn finish(&mut self, _end: Time, _ctx: &Ctx) {
        if let Some(w) = &mut self.events {
            let r = w.flush();
            self.keep(r);
        }
        let r = self.cycles.flush();
        self.keep(r);
    }
}
