# The virtual engine bench

`crates/sim` runs the firmware against a simulated engine and board in virtual time, judges the run with a set of checks
and records it. The designs beside this file give the models, their sources and their known weak spots.

## Run it

    cargo run --release -p lughesen-sim -- crates/sim/examples/bob_idle.toml --out sim-out

| Example | What it does |
|---|---|
| `bob_idle.toml` | Ford 2.9 on its own: start, idle, an unannounced load, a stab at the pedal, and back to idle, with the firmware moving the throttle |
| `bob_tables.toml` | Ford 2.9 started from rest, idled, then the throttle snapped open, on the firmware's own sensors and tables (`[stub] tables = true`) |
| `bob_3000.toml` | The same engine held at 3000 rpm, fixed plan |
| `v8_6000.toml` | A trigger wheel at 6000 rpm and eight cylinders' outputs, fixed plan |
| `sweep_v8.toml` | A `[sweep]` table: every combination, in parallel |
| `wideband_validation.toml` | The wideband controller from cold (`[stub] wideband = { mode = "bosch" }`) |

`bob_idle.toml` and `bob_tables.toml` report two failures. `injector_small_pulse`: when the speed falls from a flare some pulses are
shorter than the injector repeats well, so their fuel varies by 5 to 9 %. That is better than the surplus of longer ones (see the [injector design](../firmware/2026-12-30-injector-design.md)).
`fuel_accuracy`: one pulse is caught by the alternator coming in between planning and firing.

| File written | When |
|---|---|
| `summary.txt`, `checks.json`, `events.csv`, `cycles.csv` | every run (`record_events = false` leaves out the events) |
| `engine.csv`, `combustion.csv`, `pressure.csv` | engine runs |
| `analog.csv`, `knock.csv`, `wideband.csv` | with `record_analog = true`, `record_knock = N`, `record_wideband = true` |

## What it models

* **Engines** (`crates/sim/engines/`): TOML files with a `[sources]` entry for every value. The Ford 2.9 BOB, GM LS1 and
  Mazda BP-4W are calibrated to their published torque and power.
* **Injectors, coils, vehicle supply** (`crates/sim/components/`): min / typ / max ranges, chosen by the run's `corner`.
* **Without a barometer**: `[engine] barometer = false` is a board that has no sensor for the air pressure.
* **Hot restarts**: `[engine] soak = { minutes = 30.0 }` starts with an engine that has stood hot: fuel boiling in the injectors, a
  heat-soaked air sensor ([design](2026-12-30-heat-soak-design.md)).
* **Throttles** (`components/throttles/`): a Bosch-type single body and twin linked motorbike racks. `[engine] throttle = "dbw"`
  runs the plant, with a simulated controller or the firmware through the board's H-bridge; `intake = "itb"` gives every
  cylinder its own runner and throttle.
* **Sensors** (`components/sensors/`): manifold pressure, thermistors, throttle and pedal tracks, VR crank. `[sensors]` wires
  them to the board's analog inputs and the firmware reads raw counts. `[[sensor_fault]]` injects open, short and supply
  faults.
* **Knock**: end-gas autoignition (Livengood–Wu on the Douaud–Eyzat delay, `[engine] fuel_ron`), cylinder ringing and
  valve-closing vibration, through a piezo sensor (`[sensors] knock1`, `knock2`) and the board's front end
  (`[[input.knock]]`). Judged by `knock_detect`, `knock_false` and `knock_sustained`.
* **Wideband**: a Bosch LSU 4.9 (`[sensors] wideband`) behind the board's L9780 (`[wideband]` in the board file). The firmware
  drives the controller over SPI and the heater by PWM; the `wb_*` checks judge heater use, exhaust temperature, λ accuracy
  and fault reporting against the Bosch figures.

## How much margin is there?

A margin sweep pushes each component range past its spread, one at a time and in parallel, and reports how far it goes
before a check fails, and which one:

    cargo run --release -p lughesen-sim -- margin crates/sim/examples/wideband_validation.toml --kmax 5 --out margin-out

A single run can do the same with `[[margin]] param = "...", k = 2.0`.

## Trying another board

Boards are TOML files. Copy `crates/sim/boards/generic.toml`, the idealised one, and fill in your board's delays, front ends
and tolerances from SPICE runs, data sheets or measurements. Then run the examples at `corner = "min"`, `"typ"` and `"max"`.

This tells you whether this firmware copes with those timings and inputs. It does **not** show that a schematic or layout is
right, that parts survive faults, or that the processor keeps up, and it is only as good as the numbers in the file. For now
a board must use the pin and net names in `crates/board`; other pinouts need their own board description.

## Speed

    cargo test --release -p lughesen-sim --test perf -- --ignored
