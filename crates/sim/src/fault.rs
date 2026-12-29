//! Readback fault injection: from time `at`, readback channel `net` reads on (open load, short to ground on a
//! low-side output) or off (short to battery, driver in protection) whatever the command is.
use crate::{boardfile::Board, bus::{Bus, SignalId}, model::Model, time::Time};
use anyhow::ensure;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    ReadsOn,
    ReadsOff,
}

#[derive(Clone, Debug)]
pub struct Fault {
    pub at: Time,
    pub net: String,
    pub kind: FaultKind,
}

pub struct FaultModel {
    pending: Vec<(Time, SignalId, f64)>,
    next: usize,
}

impl FaultModel {
    pub fn new(mut faults: Vec<Fault>, board: &Board, bus: &mut Bus) -> anyhow::Result<Self> {
        faults.sort_by_key(|f| f.at);
        let mut pending = Vec::new();
        for f in faults {
            ensure!(
                board.readback_order.iter().any(|&i| board.outputs[i].net == f.net),
                "fault '{}': not a readback channel of board '{}'", f.net, board.name
            );
            let v = match f.kind {
                FaultKind::ReadsOn => 1.0,
                FaultKind::ReadsOff => -1.0,
            };
            pending.push((f.at, bus.signal(&format!("fault.{}", f.net)), v));
        }
        Ok(FaultModel { pending, next: 0 })
    }
}

impl Model for FaultModel {
    fn next_event(&self) -> Option<Time> {
        self.pending.get(self.next).map(|f| f.0)
    }

    fn advance(&mut self, t: Time, bus: &mut Bus) {
        while let Some(&(at, id, v)) = self.pending.get(self.next) {
            if at > t {
                break;
            }
            bus.set(t, id, v);
            self.next += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boardfile::{BoardFile, CornerMode, GENERIC};
    use rand_chacha::{rand_core::SeedableRng, ChaCha8Rng};

    #[test]
    fn applies_in_time_order_and_rejects_non_readback_nets() {
        let b = BoardFile::parse(GENERIC, "g").unwrap().resolve(CornerMode::Typ, &mut ChaCha8Rng::seed_from_u64(1)).unwrap();
        let mut bus = Bus::new();
        let f = |at, net: &str, kind| Fault { at, net: net.into(), kind };
        let mut m = FaultModel::new(vec![f(Time::ms(2), "INJ3_CMD", FaultKind::ReadsOff), f(Time::ms(1), "INJ1_CMD", FaultKind::ReadsOn)], &b, &mut bus).unwrap();
        assert_eq!(m.next_event(), Some(Time::ms(1)));
        m.advance(Time::ms(2), &mut bus);
        assert_eq!(bus.get(bus.lookup("fault.INJ1_CMD").unwrap()), 1.0);
        assert_eq!(bus.get(bus.lookup("fault.INJ3_CMD").unwrap()), -1.0);
        assert!(FaultModel::new(vec![f(Time::ZERO, "OUT_ENABLE", FaultKind::ReadsOn)], &b, &mut bus).is_err());
    }
}
