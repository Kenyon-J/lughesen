"""Draws the README's picture, bench_run_light.svg and bench_run_dark.svg, from a bench run. From the repository root:

    cargo run --release -p lughesen-sim -- crates/sim/examples/bob_idle.toml --out sim-out
    python3 docs/images/bench_run.py sim-out
"""
import csv, pathlib, sys
import matplotlib
matplotlib.use("svg")
import matplotlib.pyplot as plt

THEMES = {
    "light": dict(surface="#ffffff", ink="#191919", muted="#666666", grid="#e7e7e7", band="#f2f2f2", line="#257de0"),
    "dark": dict(surface="#191919", ink="#efefef", muted="#9c9c9c", grid="#303030", band="#262626", line="#338ced"),
}
# as in bob_idle.toml, whose starter turns from 0.5 s
KEY, END, TARGET_RPM = 0.5, 20.0, 730
EVENTS = [(8.0, 11.0, "a load switches in,\nunannounced"), (14.0, 14.5, "a stab at\nthe pedal")]


def draw(t, rpm, theme, c):
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 10, "svg.hashsalt": "lughesen"})
    fig, ax = plt.subplots(figsize=(9, 3.4), facecolor=c["surface"])
    ax.set_facecolor(c["surface"])
    for start, end, words in EVENTS:
        ax.axvspan(start - KEY, end - KEY, color=c["band"], linewidth=0, zorder=0)
        ax.text(start - KEY - 0.15, 2920, words, ha="right", va="top", color=c["ink"])
    ax.text(1.35, 2000, "starts", color=c["ink"])
    ax.axhline(TARGET_RPM, color=c["muted"], linewidth=1, linestyle=(0, (4, 3)), zorder=2)
    ax.text(END - KEY, TARGET_RPM - 90, "idle target", ha="right", va="top", color=c["muted"], fontsize=9)
    ax.plot(t, rpm, color=c["line"], linewidth=2, solid_capstyle="round", solid_joinstyle="round", zorder=3)
    ax.set(xlim=(0, END - KEY), ylim=(0, 3000), yticks=[0, 1000, 2000, 3000], xticks=range(0, 20, 5))
    ax.grid(axis="y", color=c["grid"], linewidth=0.8)
    ax.tick_params(colors=c["muted"], length=0)
    for side in ax.spines.values(): side.set_visible(False)
    ax.set_title("Engine speed, rpm", loc="left", color=c["ink"], fontsize=10, pad=8)
    ax.set_xlabel("Seconds since the starter engaged", color=c["muted"])
    fig.tight_layout()
    fig.savefig(pathlib.Path(__file__).with_name(f"bench_run_{theme}.svg"), facecolor=c["surface"], metadata={"Date": None})


with open(pathlib.Path(sys.argv[1]) / "engine.csv") as f:
    rows = [(float(r["time_s"]) - KEY, float(r["rpm"])) for r in csv.DictReader(f)]
t, rpm = zip(*[r for r in rows if r[0] >= 0])
for theme, colours in THEMES.items():
    draw(t, rpm, theme, colours)
print(f"dips to {min(v for s, v in rows if 7.5 <= s < 10.5):.0f} rpm under the load")
