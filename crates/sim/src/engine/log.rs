//! Engine run data: engine.csv (fixed period), combustion.csv (one row per cylinder event), pressure.csv (chosen cycles).
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

pub struct EngineLog {
    pub engine: BufWriter<File>,
    pub combustion: BufWriter<File>,
    pub pressure: Option<BufWriter<File>>,
    pub runner: Option<BufWriter<File>>,
    err: Option<std::io::Error>,
}

impl EngineLog {
    pub fn new(dir: &Path, pressure: bool, runners: usize) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let mut engine = BufWriter::new(File::create(dir.join("engine.csv"))?);
        writeln!(engine, "time_s,rpm,accel_rpm_s,map_kpa,throttle_deg,torque_gas_nm,torque_friction_nm,torque_load_nm,vbat,i_alt_a,i_starter_a,throttle2_deg,throttle_target_deg,motor_a,bridge_v")?;
        let mut combustion = BufWriter::new(File::create(dir.join("combustion.csv"))?);
        writeln!(combustion, "time_s,cycle,cylinder,spark_btdc,soc_btdc,lambda,air_mg,fuel_mg,imep_bar,pmax_bar,pmax_atdc,misfire,spark_mj,coil_a,inj_dp_bar,inj_vbat,knock_onset_atdc,mapo_bar,knock_khz,knock_index,residual,wall_heat_frac,wall_heat_cycle_frac,t_ivc_k")?;
        let pressure = if pressure {
            let mut p = BufWriter::new(File::create(dir.join("pressure.csv"))?);
            writeln!(p, "cycle,cylinder,angle_deg,pressure_bar")?;
            Some(p)
        } else {
            None
        };
        let runner = if pressure.is_some() && runners > 0 {
            let mut r = BufWriter::new(File::create(dir.join("runner.csv"))?);
            let cols: Vec<String> = (1..=runners).map(|k| format!("runner{k}_kpa")).collect();
            writeln!(r, "cycle,angle_deg,{}", cols.join(","))?;
            Some(r)
        } else {
            None
        };
        Ok(EngineLog { engine, combustion, pressure, runner, err: None })
    }

    pub fn keep(&mut self, r: std::io::Result<()>) {
        if let Err(e) = r {
            self.err.get_or_insert(e);
        }
    }

    pub fn finish(&mut self) -> std::io::Result<()> {
        if let Some(e) = self.err.take() {
            return Err(e);
        }
        self.engine.flush()?;
        self.combustion.flush()?;
        if let Some(p) = &mut self.pressure {
            p.flush()?;
        }
        if let Some(r) = &mut self.runner {
            r.flush()?;
        }
        Ok(())
    }
}
