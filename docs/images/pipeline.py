"""Draws the README's pipeline, pipeline_light.svg and pipeline_dark.svg: python3 docs/images/pipeline.py"""
import pathlib

THEMES = {
    "light": dict(ink="#191919", muted="#666666", box="#f2f2f2", edge="#c4c4c4", line="#257de0"),
    "dark": dict(ink="#efefef", muted="#a6a6a6", box="#262626", edge="#4a4a4a", line="#338ced"),
}
W, H, BOX_W, BOX_H, STEP, TOP = 840, 420, 300, 64, 112, 10
LEFT, RIGHT = 10, W - 10 - BOX_W
# top to bottom; the ends of the chain are outside the firmware
UP = [("Ask", "what would each feature like?"), ("Judge", "what is true about the engine?"), ("Sense", "read and check the signals"),
      ("Teeth and sensors", None)]
DOWN = [("Decide", "weigh the requests, once"), ("Limit", "keep it within safe bounds"), ("Act", "plan every spark and injection"),
        ("Coils, injectors, throttle", None)]


def box(x, row, name, what, c):
    y, mid = TOP + row * STEP, x + BOX_W / 2
    if what is None:
        return (f'<rect x="{x}" y="{y}" width="{BOX_W}" height="{BOX_H}" rx="32" fill="none" stroke="{c["edge"]}" stroke-width="1.5"/>'
                f'<text x="{mid}" y="{y + 38}" font-size="17" fill="{c["ink"]}">{name}</text>')
    return (f'<rect x="{x}" y="{y}" width="{BOX_W}" height="{BOX_H}" rx="8" fill="{c["box"]}" stroke="{c["edge"]}" stroke-width="1.5"/>'
            f'<text x="{mid}" y="{y + 27}" font-size="18" font-weight="600" fill="{c["ink"]}">{name}</text>'
            f'<text x="{mid}" y="{y + 49}" font-size="15" fill="{c["muted"]}">{what}</text>')


def arrow(x1, y1, x2, y2, c):
    return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c["line"]}" stroke-width="2.5" marker-end="url(#tip)"/>'


def label(x, y, words, c, anchor="start"):
    return f'<text x="{x}" y="{y}" font-size="16" font-weight="600" text-anchor="{anchor}" fill="{c["line"]}">{words}</text>'


for theme, c in THEMES.items():
    up, down = LEFT + BOX_W / 2, RIGHT + BOX_W / 2
    parts = [box(LEFT, i, *b, c) for i, b in enumerate(UP)] + [box(RIGHT, i, *b, c) for i, b in enumerate(DOWN)]
    for row in range(3):
        above, below = TOP + row * STEP + BOX_H, TOP + (row + 1) * STEP
        parts += [arrow(up, below - 3, up, above + 6, c), arrow(down, above + 3, down, below - 6, c)]
    y = TOP + BOX_H / 2
    parts += [arrow(LEFT + BOX_W + 3, y, RIGHT - 6, y, c), label(W / 2, y - 12, "requests", c, "middle"),
              label(up + 14, TOP + BOX_H + 30, "facts", c), label(down + 14, TOP + BOX_H + 30, "one decision", c)]
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" text-anchor="middle" '
           f'font-family="-apple-system, \'Segoe UI\', \'Noto Sans\', Helvetica, Arial, sans-serif">\n'
           f'<defs><marker id="tip" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto">'
           f'<path d="M0 0 L10 5 L0 10 z" fill="{c["line"]}"/></marker></defs>\n' + "\n".join(parts) + "\n</svg>\n")
    pathlib.Path(__file__).with_name(f"pipeline_{theme}.svg").write_text(svg)
