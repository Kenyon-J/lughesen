# Fuel on the port walls, and VE in vacuum — design

Date: 2026-12-29. `crates/sim/src/engine/film.rs`, `EngineData::ve`. For fuel injected by the firmware; the ideal ECU still
fuels the charge directly. `[engine] fuel_film = false` switches it off, for runs with a fixed injection plan.

## Film

Each port holds liquid fuel and vapour. An injection leaves a share on the wall; the rest is vapour. The wall evaporates with
a time constant. When the intake valve closes, the vapour goes into the charge, less a share that never burns (liquid drawn in,
lost to the oil or the exhaust). The wall starts at coolant temperature and climbs 25 K above it, time constant 20 s, while the
engine fires.

| Wall, °C | Sticks | Drying time, s | Never burns |
|---|---|---|---|
| -30 | 0.95 | 12 | 0.60 |
| 0 | 0.88 | 5 | 0.40 |
| 20 | 0.80 | 2.5 | 0.27 |
| 45 | 0.68 | 1.2 | 0.14 |
| 80 | 0.52 | 0.5 | 0.04 |
| 110 | 0.45 | 0.3 | 0 |

**The table is an estimate.** What the literature found gives is the form and a few points:

* The form, a stuck share and an evaporation time constant, is Aquino's (SAE 810494; described in the thesis below).
* Both fall as coolant temperature rises, tested from -15 to 82 °C (cold-start study below).
* About 20 % of the fuel evaporates before it hits the wall at start-up and about 50 % when warm (Meyer and Heywood).
* Under 10 % of the first injection reaches the mixture in the cold (MIT). The table gives about 10 % at 0 °C.

Because it is an estimate, each column carries a wide spread for the corners (sticks -30/+15 %, drying time half to double, lost
±30 %, wall rise ±10 K), and `[[margin]]` can move each one alone (`engine.film.stick_scale`, `dry_scale`, `lost_scale`,
`rise_k`). An engine file can carry its own `[film]`.

## VE in vacuum

VE used to fall 15 % from atmospheric pressure to full vacuum. It now follows the ideal cycle: the gas left in the clearance
volume expands to manifold pressure before fresh charge enters (Heywood ch. 6, from memory). Nothing changes at full load, so the
power calibration stands. At 30 kPa VE falls 21 %, at 20 kPa 36 %. The engines idle at 23–25 kPa instead of 18–21. That is still
deeper than a real 30–40: exhaust gas flowing back during valve overlap is not taken off the fresh charge.

## Not modelled

Fuel properties, evaporation by manifold pressure or air speed, thicker friction in a cold engine, spray targeting, and the λ
sensor's view of the fuel that does not burn.

## Sources

* [Dynamic modeling and control of port fuel injection engines (thesis)](https://citeseerx.ist.psu.edu/document?doi=5c5ce4c8c9135743265626ec773d3e0cedb04c1b&repid=rep1&type=pdf): the film equations, read
* [Fuel transport parameters during cold start](https://ouci.dntb.gov.ua/en/works/4NvoAQe4/): search excerpt
* Meyer and Heywood, [SAE 1999-01-0567](https://saemobilus.sae.org/content/1999-01-0567): search excerpt
* [MIT, first cycle fuel delivery](https://dspace.mit.edu/entities/publication/75726784-8d67-49e7-b27a-364c7be50f42): search excerpt
