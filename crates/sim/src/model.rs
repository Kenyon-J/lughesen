//! The two traits every simulated part implements.
use crate::{bus::Bus, time::Time};
use serde::{Deserialize, Serialize};

pub trait Model {
    /// Earliest time this model needs to act again (a scheduled change, a threshold crossing, a sub-step).
    fn next_event(&self) -> Option<Time>;
    /// Bring the model to time `t` and publish changed outputs. May be called several times at the same `t`
    /// (delta passes) and must then be idempotent.
    fn advance(&mut self, t: Time, bus: &mut Bus);
}

/// Engine position for the checks and the recorder.
pub trait EngineClock {
    /// Engine-cycle angle (0..720) at `t`, in the trigger-wheel frame.
    fn angle_deg(&self, t: Time) -> f64;
    fn rpm(&self) -> f64;
}

/// What the world drives: the engine (or the S1 wheel stub).
pub trait Plant: Model + EngineClock {
    /// Flush logs at the end of a run.
    fn finish(&mut self) -> anyhow::Result<()> {
        Ok(())
    }
    /// A physical quantity for the sensors; None when this plant does not model it.
    fn sense(&self, _q: Quantity) -> Option<f64> {
        None
    }
    /// Counts plant integration steps (fast analog channels refresh when it changes).
    fn step_seq(&self) -> u64 {
        0
    }
    /// Block vibration sources for knock sensors; None when this plant does not model them.
    fn vibration(&self) -> Option<crate::engine::knock::Vibration<'_>> {
        None
    }
    /// Recent exhaust pulses (EVO events, increasing `seq`) for the exhaust path; None when this plant has no
    /// exhaust.
    fn exhaust(&self) -> Option<&[crate::engine::ExhaustPulse]> {
        None
    }
}

/// Physical quantities the plant offers to sensors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Quantity {
    /// Manifold pressure (plenum, or the mean of the runners on individual throttles), kPa.
    MapKpa,
    /// Pressure in one runner (individual throttles), kPa.
    RunnerKpa(u8),
    /// Throttle plate angle (motorised rack), degrees.
    ThrottleDeg,
    /// Accelerator pedal, %.
    PedalPct,
    CltC,
    IatC,
    Vbat,
}

/// What a fixed-schedule firmware needs to know about the plant.
#[derive(Clone, Debug)]
pub struct PlantInfo {
    pub cylinders: usize,
    /// Compression TDC of each firing position, engine-cycle degrees.
    pub tdc_deg: Vec<f64>,
    /// Cylinder number of each firing position.
    pub firing_order: Vec<u32>,
    pub teeth: u32,
    pub missing: u32,
    /// Cycle angle of the first tooth after the gap that follows the cam tooth.
    pub rev0_tooth_deg: f64,
    /// Cycle angle of the cam tooth.
    pub cam_deg: f64,
    pub max_rpm: f64,
    /// Calibration for the firmware's tables, when the run asks for them (`[stub] tables = true`).
    pub tune: Option<std::sync::Arc<crate::tune::Tune>>,
}
