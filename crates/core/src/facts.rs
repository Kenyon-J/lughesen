//! What is believed true, this millisecond. Made in JUDGE, read by everything after it.
use crate::sensors::Readings;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EngineState {
    /// Not turning, or its position is not known.
    #[default]
    Stopped,
    Cranking,
    Running,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Facts {
    pub state: EngineState,
    pub readings: Readings,
    /// Manifold pressure the next fuel will meet, from the sensor or what stands in for it.
    pub map_kpa: f32,
    pub charge_c: f32,
    /// Air one cylinder draws.
    pub air_mg: f32,
    /// Torque that the fuel evaporating from the port walls is good for, injected or not. With less air than that torque
    /// needs, the charge is too rich to burn.
    pub wet_pct: f32,
    /// The driver's foot is off the pedal, or there is no pedal to tell.
    pub foot_off: bool,
    /// Since the engine last started; 0 until it runs.
    pub running_s: f32,
}
