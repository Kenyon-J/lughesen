# Lughesen firmware

Firmware for Lughesen, a standalone 8-cylinder engine ECU on the STM32H743. Rust, `no_std`, Embassy. Plan and
status: [ROADMAP.md](ROADMAP.md).

Status: early. The board description, hardware abstraction and test bench are here; the firmware core decodes the crank, schedules spark
and injection, and runs the simulated engines on fuel, spark and dwell tables. It has not run on hardware.

## Layout

| Path | What |
|---|---|
| `crates/board` | Board description: pins, alternate functions, ADC channels, output polarity, timer roles. Plain data, no HAL. |
| `crates/hal` | The hardware abstraction the firmware core is written against (`no_std`). |
| `crates/core` | The firmware core, hardware-independent (`no_std`). So far: the crank and cam decoder, spark and injection scheduling, sensors, and fuel, spark and dwell tables with fuel film compensation. |
| `crates/sim` | Virtual engine bench: runs firmware against behavioural board and engine models, checks invariants, records runs. |
| `docs/bench` | Bench designs, sources, validation results and known weak spots. |

`crates/board/src/generated.rs` is generated from the hardware pin allocation. Do not edit it by hand: change the
allocation and regenerate, so firmware and board cannot drift.

## Test

    cargo test

## Simulate

    cargo run --release -p lughesen-sim -- crates/sim/examples/v8_6000.toml --out sim-out

    cargo run --release -p lughesen-sim -- crates/sim/examples/bob_3000.toml --out sim-out

    cargo run --release -p lughesen-sim -- crates/sim/examples/bob_tables.toml --out sim-out

The last one starts and drives an engine on the firmware's own sensors and tables (`[stub] tables = true`); the others use
a fixed plan.

Writes `events.csv`, `cycles.csv`, `checks.json` and `summary.txt`; engine runs add `engine.csv`, `combustion.csv`
and `pressure.csv`. Engines are TOML files in `crates/sim/engines/` with a `[sources]` entry for every value; the Ford
2.9 BOB, GM LS1 and Mazda BP-4W are calibrated to their published torque and power. Injectors, coils and the vehicle
supply are component files in `crates/sim/components/` with min/typ/max ranges, swept by the run's `corner`.
Throttle plants (Bosch-type single ETB, twin linked motorbike ITB racks) are in `crates/sim/components/throttles/`;
`[engine] throttle = "dbw"` runs the plant (sim-side controller or the firmware through the board's H-bridge) and
`intake = "itb"` gives every cylinder its own runner and throttle bore. Sensors (MAP, thermistors, throttle and
pedal tracks, VR crank) are in `crates/sim/components/sensors/`; `[sensors]` wires them to the board's analog inputs,
the firmware reads raw counts through the HAL's `Adc`, `[[sensor_fault]]` injects open/short/supply faults and
`record_analog = true` writes `analog.csv`. Knock: the engine models end-gas autoignition (Livengood–Wu on the
Douaud–Eyzat delay, `[engine] fuel_ron`), cylinder ringing and valve-closing vibration; `[sensors] knock1`/`knock2`
fit a piezo sensor to the board's `[[input.knock]]` op-amp front end, the firmware arms buffered captures through the
HAL's `KnockCapture`, the `knock_detect`/`knock_false`/`knock_sustained` checks judge it, and `record_knock = N`
writes `knock.csv`. Wideband: `[sensors] wideband` fits a Bosch LSU 4.9 (`components/sensors/lsu49.toml`) in the
exhaust behind the board's L9780 (`[wideband]` in the board file); the firmware drives the controller over the HAL's
`Spi` and the heater by PWM, reads λ from the conversions and reports `Note::Lambda`; the `wb_*` checks judge heater
use, exhaust temperature, λ accuracy and fault reporting against the Bosch figures, and `record_wideband = true`
writes `wideband.csv`. `[stub] wideband = { mode = "bosch" }` runs the stub firmware's test driver
(`crates/sim/examples/wideband_validation.toml`). Every named component range can be pushed past its spread:
`[[margin]] param = "...", k = 2.0` in a run, or a margin (shmoo) sweep, one parameter at a time, in parallel:

    cargo run --release -p lughesen-sim -- margin crates/sim/examples/wideband_validation.toml --kmax 5 --out margin-out

which writes `margin.csv` and a table of the largest k on each side with every check passing, and the check that
fails first. A config with a `[sweep]` table runs every
combination in parallel. Boards are TOML files (`crates/sim/boards/generic.toml` is the idealised one); fill one from
your own SPICE results to test against your board. Speed check:
`cargo test --release -p lughesen-sim --test perf -- --ignored`.

### Trying another board

Copy `crates/sim/boards/generic.toml` and fill in your board's delays, front ends and tolerances from SPICE runs, data
sheets or measurements, then run the examples at `corner = "min"`, `"typ"` and `"max"`. It is a firmware compatibility
check: whether this firmware copes with those timings and inputs. It does not show that a schematic or layout is right,
that parts survive faults, or that the processor keeps up, and it is only as good as the numbers in the file. For now a
board must use the pin and net names in `crates/board`; other pinouts need their own board description.

## Licence

GPL-3.0, see [LICENSE](LICENSE).
