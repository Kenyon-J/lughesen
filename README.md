# Lughesen

*Cornish: a lightning bolt.*

Open firmware for a standalone 8-cylinder engine controller, in Rust, on the STM32H743. It is being built the slow way:
each part gets a written design with its sources, tests that try to break it, and a simulated engine to run before it goes
near a real one.

> **Status: early. It has only ever run simulated engines.** It has not run on a circuit board, let alone in a car.
> Do not connect it to an engine.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/bench_run_dark.svg">
  <img alt="Two stretches of a simulated run. Left: the engine is cranked, fires at 0.65 s, flares to 1,700 rpm and settles near 800 rpm with lambda close to 1. Right: the throttle opens at a held 3,000 rpm, manifold pressure rises from 64 to 101 kPa, and lambda peaks at 1.38 for a few firings before settling at 0.87." src="docs/images/bench_run_light.svg">
</picture>

*A simulated Ford 2.9 V6 on this firmware's own sensors and tables. Left: started from rest. Right: throttle snapped open
at a held 3,000 rpm. The lean spike is real behaviour the firmware does not yet correct; extra injections during a fast
opening are on the [roadmap](ROADMAP.md).*

## The idea

An engine controller answers one question a thousand times a second: *given what is true, what should the engine do?* The
firmware is shaped like that question.

**Facts flow up. Requests flow down. One place decides.**

```mermaid
flowchart LR
    teeth([teeth, sensors]) --> Sense --> Judge -- facts --> Ask -- requests --> Decide -- one decision --> Limit -- plan --> Act --> out([coils, injectors, throttle])
```

* A **fact** is something believed about the engine. Only Judge makes facts.
* A **request** is what one feature would like: idle, launch, knock. A feature never touches an output and never talks to
  another feature.
* The **decision** is made in one place, by plain arithmetic, so the order features are asked in cannot change it. It
  records whose request won.

So a feature is one file and one line in a list, and taking it out is the reverse. This is a whole one, tests aside:

```rust
//! Holds the spark late while the starter turns the engine, so that it cannot kick back.
impl Feature for CrankingSpark {
    fn ask(&mut self, facts: &Facts, _last: &Decision) -> Request {
        match facts.state {
            EngineState::Cranking => Request { latest_spark_btdc: self.latest_btdc },
            _ => Request::NOTHING,
        }
    }
}
```

### Sparks wait for nothing

Work is split over four interrupt priorities, so that logging, tuning or flash can never delay a spark.

| Priority | Does | Runs |
|---|---|---|
| **Edge** | writes the pin that is due, timestamps a tooth | on a timer event |
| **Angle** | turns teeth into a position, plans the next edges | on every tooth |
| **Control** | runs the pipeline above | every millisecond |
| **Service** | everything that can wait: tuning link, logging, storage | when there is time |

They share memory only through a few small lock-free crossings. Sending data the wrong way through one does not compile,
and the tests interrupt them at every single memory access. The watchdog is served only when every stage has run, in order.

The reasoning, sources and limits are in the [architecture design](docs/firmware/2026-12-29-architecture-design.md).

## What works

On the virtual bench, with a Ford 2.9 V6, a GM LS1 and a Mazda BP-4W:

| | Result |
|---|---|
| Finding the crank position from rest | within 2.2 turns of the crank on 36-1, 60-2, 36-2 and 24-1 wheels with an ideal sensor |
| Spark against the engine's true angle, through cranking and running | 99 % within 0.22° on the worst engine; 5 of 5,800 more than 0.5° out, none more than 0.7° |
| Idle speed, −20 to 90 °C, every part at the edge of its tolerance | within 5 rpm of the target on average, 45 cases ([cold ones without the fuel film](docs/firmware/2026-12-29-idle-design.md#6-limits)) |
| A 10 Nm load it was not told about | dips to no less than 75 % of idle speed, and recovers |
| Mixture at warm idle, target λ 1 | 1.000–1.004; 0.947–1.063 with every part at the edge of its tolerance |
| Starting from −20 to 100 °C, typical parts | all run; no misfires at 50 °C and above, at most 12 at −20 °C |

Also there: sensors with range checks and fallbacks, fuel, spark and dwell tables, and compensation for fuel left on the
port walls.

All of it runs in the structure described above, with three features so far: [idle control](docs/firmware/2026-12-29-idle-design.md),
the driver's pedal, and a late spark while cranking. Idle moves an electronic throttle and holds some torque back in the spark, so
that a load meets an engine that can answer within one firing. Overrun fuel cut comes next.

**Not there yet:** closed-loop fuel control, knock response, a tuning link, saved tunes, the hardware layer for the
microcontroller, and the electronic throttle's safety monitor: no real engine may run on that throttle without it. The
[roadmap](ROADMAP.md) has the full list, the order and what each item depends on.

## Try it

You need a recent stable [Rust](https://rustup.rs) and no hardware.

```sh
git clone https://github.com/Kenyon-J/lughesen.git
cd lughesen
cargo test --release
```

Start an engine:

```sh
cargo run --release -p lughesen-sim -- crates/sim/examples/bob_idle.toml --out sim-out
```

It starts, idles, takes a load, gets a stab at the pedal and settles again: 20 seconds of engine in about one. The bench
prints a verdict and writes every firing, pulse and pressure to `sim-out` as CSV. This run currently **fails one check of
23**: while the speed falls after the start and after the pedal, some injections are too short for the injector to meter
well. That is a true finding, so the check stays. `v8_6000.toml` and `bob_3000.toml` run a fixed plan and pass.

[The bench guide](docs/bench/README.md) covers its engines, sensors, faults, tolerance sweeps and output files.

### Will it work with your board?

Describe your board's delays, front ends and tolerances in one file and run this firmware against it, before you order
anything. [How to, and what it can't tell you](docs/bench/README.md#trying-another-board).

## Finding your way

| Path | What |
|---|---|
| [`crates/core`](crates/core) | The firmware itself. No hardware access, so the same code runs on the bench and the microcontroller |
| [`crates/hal`](crates/hal) | The few things it asks of the hardware |
| [`crates/board`](crates/board) | Pins, timers and output polarity, generated from the hardware's pin allocation. Do not edit `generated.rs` by hand |
| [`crates/sim`](crates/sim) | The virtual engine bench: engines, sensors, coils, injectors, throttles, and the checks that judge a run |
| [`docs/firmware`](docs/firmware) | A design for each part of the firmware, with sources, results and known weak spots |
| [`docs/bench`](docs/bench) | The same for the bench |

To read the code, start with [`pipeline.rs`](crates/core/src/pipeline.rs), then
[`cranking_spark.rs`](crates/core/src/features/cranking_spark.rs). If you have read one feature, you know how the next one
works.

## How it is built

* **The engine comes first.** Spark and fuel edges wait for nothing.
* **Wrong code should not compile.** Where a rule can be a type, it is one; where it cannot, a test holds it.
* **A test must fail before it counts.** New ones are first run against code that is missing or wrong.
* **Say where a number came from.** Values cite a source or are marked as estimates, and each design lists what the bench cannot show.
* **Absence is a valid state.** Without a feature, a sensor or a tune, the firmware is still complete, just smaller.

rusEFI and Speeduino taught us a great deal. No code from either is used here.

## Licence

[GPL-3.0](LICENSE). It comes with no warranty. An engine controller can destroy an engine and hurt people; what you connect
it to is your responsibility.
