//! lughesen-sim <run.toml> [--out DIR]: one run, or a sweep when the config has a [sweep] table.
//! lughesen-sim margin <run.toml> [--param NAME]... [--kmax 5] [--out DIR]: a margin (shmoo) sweep of named ranges
//! (spec §12 of the wideband design). Each side is bisected, which assumes failure is monotonic in |k|.
use anyhow::{bail, Context};
use lughesen_sim::{
    boardfile::Board,
    model::PlantInfo,
    config::RunConfig,
    runner::{run_margin, run_one, run_sweep},
    stub_fw::{StubConfig, StubFirmware},
};
use std::path::{Path, PathBuf};

const USAGE: &str = "usage: lughesen-sim <run.toml> [--out DIR]\n       lughesen-sim margin <run.toml> [--param NAME]... [--kmax K] [--out DIR]\n\
    margin: per named range and side, k = 1, kmax, then bisection to 0.1 (assumes failure is monotonic in |k|)";

fn main() -> anyhow::Result<()> {
    let mut args = std::env::args().skip(1).peekable();
    let margin = args.peek().is_some_and(|a| a == "margin");
    if margin {
        args.next();
    }
    let cfg_path = PathBuf::from(args.next().context(USAGE)?);
    let mut out = PathBuf::from(if margin { "margin-out" } else { "sim-out" });
    let (mut params, mut kmax) = (Vec::new(), 5.0);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--out" => out = PathBuf::from(args.next().context("--out needs a directory")?),
            "--param" if margin => params.push(args.next().context("--param needs a name")?),
            "--kmax" if margin => kmax = args.next().context("--kmax needs a number")?.parse().context("--kmax")?,
            _ => bail!("unknown argument '{a}'\n{USAGE}"),
        }
    }
    let cfg = RunConfig::load(&cfg_path)?;
    let base = cfg_path.parent().unwrap_or(Path::new("."));
    let fw = |b: &Board, p: &PlantInfo| {
        let mut c = StubConfig::for_plant(p);
        cfg.stub.apply(&mut c);
        StubFirmware::new(c, b)
    };
    if margin {
        let rows = run_margin(&cfg, base, &out, &fw, &params, kmax)?;
        println!("{:<34} {:>4} {:>7}  first failing check", "parameter", "side", "k_pass");
        for r in &rows {
            let inside = r.first_fail.is_some() && r.k_pass.abs() < 1.0;
            let clamp = r.clamped_from.map_or(String::new(), |k| format!("   (clamped from k = {k:.2})"));
            println!("{:<34} {:>4} {:>7.2}  {}{}{clamp}", r.param, if r.side > 0 { "+" } else { "-" }, r.k_pass,
                r.first_fail.as_deref().unwrap_or("none"), if inside { "   <- fails inside the stated range" } else { "" });
        }
        println!("{} parameter sides; data in {}", rows.len(), out.display());
        return Ok(());
    }
    let summaries = if cfg.sweep.is_some() {
        run_sweep(&cfg, base, &out, &fw)?
    } else {
        vec![run_one(&cfg, base, &out, &fw)?]
    };
    let failed = summaries.iter().filter(|s| !s.passed).count();
    for s in &summaries {
        println!("{:<32} {} {:>6} violations  {:.0}x real time", if s.name.is_empty() { "run" } else { &s.name },
            if s.passed { "PASS" } else { "FAIL" }, s.violations, s.sim_seconds / s.wall_seconds.max(1e-9));
    }
    println!("{} of {} runs passed; data in {}", summaries.len() - failed, summaries.len(), out.display());
    if failed > 0 {
        std::process::exit(1);
    }
    Ok(())
}
