# Virtual engine bench: simulation framework (S1) — design

Date: 2026-11-28. Status: draft for review.

## 1. Goal

Run the real firmware logic, compiled for the host, against a simplified virtual engine and a behavioural model of
the ECU board, through thousands of engine cycles, and record enough data to find board and firmware faults before
they reach a car. "Simplified SPICE": each circuit path is a first-order behavioural model whose parameters come from
real SPICE results, fast enough to sweep many components, corners and faults where a full SPICE run would take
hours.

Non-goals for the bench: interrupt/DMA/bus contention and cycle counts on the real MCU (covered later by Renode and
hardware-in-the-loop), combustion physics beyond what timing and fuelling checks need, and real-time execution.

## 2. Programme (four sub-projects)

| # | Sub-project | Where | Delivers |
|---|---|---|---|
| S1 | Simulation framework (this spec) | public firmware repo | kernel, virtual time, HAL boundary, board-model format and loader, generic board, recorder, invariant checker, run configs and sweeps |
| S2 | Engine and component library | public | wheel patterns, engine model, aftermarket component library (injectors, coils, sensors, throttle bodies), engine data for Ford Cologne 2.9 24V (BOB), GM LS, Mazda MX-5 NB 1.8 |
| S3 | Board data for a real board | with the board (private for Lughesen) | the board's data file in the S1 format, and an extraction tool from its SPICE results |
| S4 | Firmware core under test | public | safety gating, trigger decoding, scheduling (roadmap Tier 1), developed test-first against S1-S3 |

S1 is built first; S4 grows alongside S2 and S3.

## 3. Architecture

Standard software-in-the-loop layout: the shipped `no_std` logic sits behind a hardware abstraction trait, and the
host simulator implements that trait (the same pattern as Rust's `embedded-hal`).

| Crate | `no_std` | Role |
|---|---|---|
| `lughesen-board` | yes | Generated pin/polarity/timer description (exists). |
| `lughesen-hal` | yes | The traits the firmware core uses (section 5). |
| `lughesen-core` | yes | Firmware logic, generic over `lughesen-hal` (S4). The same code ships on the MCU. |
| `lughesen-sim` | no | Kernel, board-model loader, recorder, checker, runner (this spec). |
| `lughesen-sim-engine` | no | Engines and components (S2). In S1 only a constant-speed wheel stub. |

A board's private data and a runner that combines it with the public crates live with the board (S3). Without
private data the bench runs `boards/generic.toml`, an idealised board, so anyone can test firmware logic.

Data flow in a run:

```
engine ──angle, pressures, temps──▶ sensor components ──volts/edges──▶ board input paths
  ▲                                                                        │ capture ticks, ADC codes
  │ torque                                                                 ▼
combustion ◀── spark time, fuel mass ── actuator components ◀── board output paths ◀── firmware core
                                         (coil, injector, DBW)  (gate, delay, limit,     (via the HAL)
                                                                 readback)
```

## 4. Kernel and time

* **Virtual time** is an `i64` count of picoseconds from the start of the run (range ±106 days). MCU timer ticks
  are derived from it with the configured timer clock, including the 32-bit (or 16-bit) wrap the firmware sees.
* **Event-driven, hybrid stepping.** A priority queue orders events by `(time, sequence number)`, so ties resolve the
  same way every run. Each model implements:

  ```rust
  trait Model {
      /// Earliest time this model needs to act again (a threshold crossing, a timer, a sub-step).
      fn next_event(&self) -> Option<Time>;
      /// Advance internal state to `t` and publish changed outputs.
      fn advance(&mut self, t: Time, bus: &mut Bus);
  }
  ```

  Linear first-order models (RC filters, dividers, L/R injector and coil current below saturation) solve in closed
  form between events and compute threshold crossings exactly. Non-linear models (coil saturation, the DBW motor with
  spring and friction) take their own adaptive sub-steps (RK45 with error control) and report the next sub-step as
  their next event. Firmware edge times are never quantised to a step.
* **Signals** pass between models on a typed `Bus` (named nets carrying volts, levels, currents or angles). A change
  wakes the models subscribed to it.
* **Determinism.** All randomness (noise, jitter, fault timing, component spread) comes from one seeded ChaCha
  generator per run; the same config and seed give bit-identical output. Each run records its seed and the git
  revisions of the crates.

## 5. HAL boundary (`lughesen-hal`)

The firmware core talks to hardware only through these traits; the MCU implementation (later) uses the real timers
and the sim implementation turns calls into kernel events.

* `Timebase`: `now() -> Ticks` on the master timer.
* `OutputScheduler`: `schedule(slot, output, level, at: Ticks)`, `cancel(slot) -> bool` (withdrawn, or too late),
  `set_now(output, level)`. The compare interrupt writes the pin, so the edge lands at `at`
  plus the modelled handler latency (zero latency gives the exact time). A time already in the past, or a slot still in use, is an error the firmware must handle; the sim also
  records it.
* Interrupt-style entry points that the HAL calls into the core: `on_capture(channel, ticks, edge)`,
  `on_exti(input, ticks, edge)`, `on_adc(batch)`, `on_compare(slot)`, `on_readback(bits)`. The sim calls them at
  their event times. Handlers run atomically in zero virtual time plus a configurable latency (fixed + jitter),
  replaced by Renode/HIL measurements later.
* `Gpio` (read/write the plain pins), `Watchdog::kick()`, `Readback::start()` (an SPI transaction whose result
  arrives after its modelled duration), `Adc` sequence configuration.

All IDs come from `lughesen-board`, so the firmware cannot name a pin the board does not have.

## 6. Board model and data format

The board is data, not code: a `Board` built from a TOML file, validated against `lughesen-board` at load (every net
must exist; every gated output must be covered). Anyone can fill the file from their own SPICE runs or measurements.

Every numeric parameter is a corner triple with provenance:

```toml
delay_on = { min = "10.4us", typ = "11us", max = "12.0us", source = "sims/ign_edges.cir, 2026-11-22" }
```

A run picks `min`, `typ`, `max` or a seeded value inside the range per parameter. Tables (for example delay against
load) are inline arrays or a CSV next to the file. Schema v1 sections:

| Section | Holds |
|---|---|
| `[meta]` | board name, revision, schema version |
| `[supply]` | battery input range, regulator dropout, brownout and reset thresholds |
| `[gate]` | watchdog window, which kick edges count (`watchdog_edge` = any, falling or rising) and reset delay, output-enable chain (which outputs it gates, enable/disable delays, the level each output takes while gated) |
| `[[output]]` | per output or output class: kind (low-side injector, low-side ignition logic, aux low-side, high-side, H-bridge), on/off delays, output level into a load, current limit and thermal-cycling behaviour, clamp voltage |
| `[[input.analog]]` | divider ratio, RC time constant, clamp levels, ADC resolution and reference, noise |
| `[[input.trigger]]` | VR (arming threshold vs amplitude, hysteresis, zero-cross delay) or Hall (threshold, filter delay) |
| `[[input.digital]]` | threshold, filter delay |
| `[readback]` | chain order (bit to net), divider thresholds, valid-below-battery voltage, SPI timing |

S1 implements `[meta]`, `[gate]`, `[[output]]`, `[[input.trigger]]` and `[readback]`; `[supply]`,
`[[input.analog]]` and `[[input.digital]]` arrive with the sensor models in S2.

`boards/generic.toml` (public) uses ideal values: zero delays, exact dividers, no limits, no readback faults. A
board's own file lives with that board.

## 7. Recording ("data heavy")

Each run writes a directory:

* `run.toml`: the resolved config (engine, components, board file hash, corners, seed, crate revisions).
* `events.csv`: every bus change and HAL call, long format (`time_ps, signal, value`), for plotting and diffing.
* `cycles.csv`: one row per cylinder event — commanded and delivered spark angle, dwell, coil peak current,
  commanded and delivered injector pulse, fuel mass, decoder sync state, rpm, battery voltage.
* `checks.json`: every invariant with pass/fail, violation count, first violation time and context.
* `summary.txt`: a human-readable one-page result.

CSV is the format for now: universal and diffable. If runs grow too large, Parquet is the planned next step (same
columns).

A sweep runs a matrix (components × corners × fault cases × seeds) in parallel across CPU cores and writes one
`sweep.csv` row per run plus each run's directory.

## 8. Invariant checks

Each check is a small state machine fed by the event stream, running during the run. A violation is recorded, not
raised as an error. Board-independent checks in S1:

1. No driver output active while its output-enable gate is closed.
2. Every gated output at its idle level when the gate opens (ignition commands high).
3. Watchdog kicked inside its window, every window.
4. Every spark preceded by a dwell within the configured minimum and maximum.
5. Injector pulse at or above the minimum, duty at or below the maximum, no overlapping pulses on one channel.
6. Delivered spark angle within tolerance of commanded (default 0.5°), measured at the actuator, after board
   delays.
7. No compare scheduled in the past, no slot exhaustion.
8. Readback matches the command after its settle time, except where a fault was injected — and every injected fault
   is detected within its deadline.

S2-S4 add their own checks (sync loss and recovery time, fuelling error, DBW tracking and limp-home).

## 9. Run configuration

A run is a TOML file: engine, components, board file, rpm/load profile (piecewise segments: crank, idle, ramps,
steady holds, overrun, key-off), fault injections (open load, short to battery or ground, sensor dropout, missing or
extra trigger teeth, noise bursts, battery dips), duration and seed. A sweep file lists the axes to expand.

## 10. Errors

Config and board-data errors stop the run at load with the file, key and reason. A model failing at run time (a
sub-step that cannot converge, a value out of physical range) aborts the run and writes the partial data plus the
error. Invariant violations are results, not errors.

## 11. Testing the bench itself

* Kernel: tie ordering, determinism (same seed, identical output bytes), wrap behaviour of the virtual timers.
* Closed-form models: compared with their analytic solutions.
* Hybrid models: compared with a fine fixed-step reference.
* Board models: each S3 data file includes the SPICE results it came from, and a test re-runs the behavioural model
  at those operating points and checks it agrees within the stated tolerance.
* Invariant checks: each one has a test that triggers it.

## 12. S1 done when

* The kernel, HAL traits, generic board, recorder, checker and runner work end to end with a stub firmware (fixed
  spark and injection schedule) on a constant-speed 36-1 wheel stub.
* 10 000 engine cycles of an 8-cylinder schedule at 6000 rpm run at least 50 times faster than real time on one
  core with the generic board.
* Every check in section 8 has a test that triggers it, and the determinism test passes.
