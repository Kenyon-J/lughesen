"""Draws bench_run_light.svg and bench_run_dark.svg from a bench run. From the repository root:

    cargo run --release -p lughesen-sim -- crates/sim/examples/bob_tables.toml --out sim-out
    python3 docs/images/bench_run.py sim-out
"""
import csv, math, pathlib, sys
import matplotlib
matplotlib.use("svg")
import matplotlib.pyplot as plt

THEMES = {
    "light": dict(surface="#ffffff", ink="#191919", muted="#666666", grid="#e7e7e7", line="#257de0"),
    "dark": dict(surface="#191919", ink="#efefef", muted="#9c9c9c", grid="#303030", line="#338ced"),
}
WINDOWS = [("Started from rest", 0.0, 4.0), ("Throttle snapped open", 20.8, 22.0)]


def column(path, name, start, end):
    with open(path) as f:
        rows = [(float(r["time_s"]), float(r[name])) for r in csv.DictReader(f)]
    return zip(*[(t, v) for t, v in rows if start <= t <= end and math.isfinite(v)])


def draw(run, theme, c):
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 10, "svg.hashsalt": "lughesen"})
    rows = [("Engine speed, rpm", "engine.csv", "rpm", (0, 3600), [0, 1000, 2000, 3000]),
            ("Manifold pressure, kPa", "engine.csv", "map_kpa", (0, 110), [0, 50, 100]),
            ("λ of each firing", "combustion.csv", "lambda", (0.6, 1.45), [0.8, 1.0, 1.2, 1.4])]
    fig, axes = plt.subplots(3, 2, figsize=(9, 5.6), sharex="col", sharey="row", facecolor=c["surface"])
    for i, (label, file, name, limits, ticks) in enumerate(rows):
        for j, (title, start, end) in enumerate(WINDOWS):
            ax = axes[i][j]
            ax.set_facecolor(c["surface"])
            t, v = column(run / file, name, start, end)
            ax.plot(t, v, color=c["line"], linewidth=2, solid_capstyle="round", solid_joinstyle="round")
            ax.set(xlim=(start, end), ylim=limits, yticks=ticks)
            ax.grid(axis="y", color=c["grid"], linewidth=0.8)
            ax.set_axisbelow(True)
            ax.tick_params(colors=c["muted"], length=0)
            for side in ax.spines.values(): side.set_visible(False)
            if j == 0: ax.set_title(label, loc="left", color=c["ink"], fontsize=10, pad=6)
            if i == 0: ax.annotate(title, (1, 1), (0, 8), xycoords="axes fraction", textcoords="offset points", ha="right",
                                   color=c["ink"], fontsize=11, fontweight="bold")
            if i == 2: ax.set_xlabel("Seconds into the run", color=c["muted"])
    fig.tight_layout(h_pad=1.4, w_pad=2.0)
    fig.savefig(pathlib.Path(__file__).with_name(f"bench_run_{theme}.svg"), facecolor=c["surface"], metadata={"Date": None})


for theme, colours in THEMES.items():
    draw(pathlib.Path(sys.argv[1]), theme, colours)
