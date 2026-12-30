# Lughesen

*Cornish: a lightning bolt.*

**Open firmware for engine control units, written in Rust and tested on simulated engines first.**

An engine control unit (ECU) is the computer that runs an engine. It works out where the crankshaft is from the teeth of a
spinning wheel, then decides how much fuel each cylinder gets and when its spark fires, thousands of times a minute. Lughesen
is the firmware for a standalone one: up to eight cylinders, for engine swaps, race cars and older cars, on an STM32H743
microcontroller.

It comes with a **virtual engine bench**: simulated engines, sensors, injectors and coils that the real firmware code runs
against, on an ordinary computer.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/bench_run_dark.svg">
  <img alt="Engine speed over 20 seconds. The engine starts, flares to 1,800 rpm and settles at its 730 rpm idle target. A load switches in and it dips by about 100 rpm, then recovers. A stab at the pedal takes it to 2,800 rpm, and it comes back to idle without stalling." src="docs/images/bench_run_light.svg">
</picture>

*A simulated Ford 2.9 V6, run by this firmware. It starts, settles at idle, takes a load that nobody told it about, and comes
back from a stab at the pedal.*

> **Status: early, and simulation only.** The firmware has not run on a circuit board yet, let alone in a car. Do not connect
> it to an engine.

## Why another one?

* **Try it before you own any hardware.** Clone it, and a minute later an engine is running on your computer. You can also
  describe [your own board](#will-it-work-with-your-board) and see whether the firmware copes with it before you order parts.
* **Made to be read.** Every part has a written design that says why it is the way it is, where its numbers came from and what
  it cannot do yet.
* **Take only what you need.** A feature such as idle control is one file and one line in a list. Leave it out and the
  rest is still complete.

## Try it

You need a recent stable [Rust](https://rustup.rs) and no hardware.

```sh
git clone https://github.com/Kenyon-J/lughesen.git
cd lughesen
cargo run --release -p lughesen-sim -- crates/sim/examples/bob_idle.toml --out sim-out
```

That is the run in the picture. The bench prints a verdict from 23 checks and writes every firing, injection and engine speed
to `sim-out` as CSV. Two checks report failures, and both are known: some injections just
after the start are too short to be repeated exactly, and one is caught by the alternator coming in.
[Why](docs/firmware/2026-12-30-injector-design.md#5-limits).

`cargo test --release` runs all the tests. [The bench guide](docs/bench/README.md) covers the other examples, engines, sensor
faults and tolerance sweeps.

### Will it work with your board?

Describe your board's delays, input circuits and tolerances in one file and run this firmware against it, before you order
anything. [How to, and what it can't tell you](docs/bench/README.md#trying-another-board).

## What works today

All on the virtual bench, with a Ford 2.9 V6, a GM LS1 V8 and a Mazda BP-4W four-cylinder:

| | Result |
|---|---|
| Finding the crank position from rest | within 2.2 turns of the crank on 36-1, 60-2, 36-2 and 24-1 wheels with an ideal sensor |
| Spark against the engine's true angle, through cranking and running | 99 % within 0.22° on the worst engine; 5 of 5,800 more than 0.5° out, none more than 0.7° |
| Idle speed, −20 to 90 °C, every part at the edge of its tolerance | within 5 rpm of the target on average, 45 cases ([cold ones without the fuel film](docs/firmware/2026-12-29-idle-design.md#6-limits)) |
| A 10 Nm load it was not told about | dips to no less than 75 % of idle speed, and recovers |
| Mixture at warm idle, target λ 1 | 1.000–1.004; 0.946–1.055 with every part at the edge of its tolerance |
| Restarting hot after 3 to 60 minutes, every part at the edge of its tolerance | all run; λ 0.92–1.08 from the fifth second, no lean misfires. A fuel vapour estimate, not yet a measurement |
| Starting from −20 to 100 °C, typical parts | all run; no misfires at 50 °C and above, at most 12 at −20 °C |

**Working:** crank and cam decoding, spark and injection timing, sensors with fallbacks when one fails, fuel, spark and dwell
tables, compensation for fuel that sticks to the port walls, [idle control](docs/firmware/2026-12-29-idle-design.md),
[fuel shut off when coasting](docs/firmware/2026-12-29-overrun-design.md) and brought back a cylinder at a time, injectors whose short pulses flow more than their share, [enough air to burn what comes off wet walls](docs/firmware/2026-12-30-injector-design.md), [restarts of a heat-soaked engine](docs/firmware/2026-12-30-hot-restart-design.md),
and an electronic throttle.

**Next:** saved settings and a tuning link, the electronic throttle's safety monitor, and running on the microcontroller itself.

**Later:** closed-loop fuel control, knock response, launch and traction control, and more. The [roadmap](ROADMAP.md) has the
full list and what each item depends on.

## How it works

An engine controller answers one question a thousand times a second: *given what is true, what should the engine do?* The
firmware is shaped like that question.

**Facts flow up. Requests flow down. One place decides.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/pipeline_dark.svg">
  <img alt="Two columns joined at the top. Going up on the left: teeth and sensors, Sense, Judge, then facts to Ask. Requests cross from Ask to Decide. Going down on the right: one decision from Decide to Limit, then Act, then coils, injectors and throttle." src="docs/images/pipeline_light.svg">
</picture>

* A **fact** is something believed about the engine, such as its speed or that the driver's foot is off the pedal.
* A **request** is what one feature would like. Idle control asks for enough torque to keep the engine turning. A feature never
  touches an output and never talks to another feature.
* The **decision** is made in one place, so the order in which features are asked cannot change it. It records whose request
  won.

This is a whole feature, tests aside:

```rust
//! Holds the spark late while the starter turns the engine, so that it cannot kick back.
use super::Feature;
use crate::{facts::{EngineState, Facts}, request::{Decision, Request}};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings { pub latest_btdc: f32 }

impl Default for Settings {
    fn default() -> Self { Settings { latest_btdc: 8.0 } }
}

pub struct CrankingSpark(Settings);

impl Feature for CrankingSpark {
    type Settings = Settings;

    fn new(s: Settings) -> Result<Self, &'static str> {
        if (-10.0..=20.0).contains(&s.latest_btdc) { Ok(CrankingSpark(s)) } else { Err("cranking spark") }
    }

    fn ask(&mut self, facts: &Facts, _last: &Decision) -> Request {
        match facts.state {
            EngineState::Cranking => Request { latest_spark_btdc: self.0.latest_btdc, ..Request::NOTHING },
            _ => Request::NOTHING,
        }
    }
}
```

### Sparks wait for nothing

A spark that is late by a thousandth of a second is far too late. So the work is split over four priorities, and logging or
tuning can never delay a spark:

| Priority | Does | Runs |
|---|---|---|
| **Edge** | writes the pin that is due, timestamps a tooth | on a timer event |
| **Angle** | turns teeth into a position, plans the next edges | on every tooth |
| **Control** | runs the pipeline above | every millisecond |
| **Service** | everything that can wait: tuning link, logging, storage | when there is time |

The [architecture design](docs/firmware/2026-12-29-architecture-design.md) has the reasoning, the sources and the limits.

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

* **The engine comes first.** Spark and fuel wait for nothing.
* **Wrong code should not compile.** Where the compiler can enforce a rule, it does; where it cannot, a test does.
* **A test must fail before it counts.** New ones are first run against code that is missing or wrong.
* **Say where a number came from.** Values cite a source or are marked as estimates.
* **Absence is a valid state.** Without a feature, a sensor or a tune, the firmware is still complete, just smaller.

rusEFI and Speeduino taught us a great deal. No code from either is used here.

## Licence

[GPL-3.0](LICENSE). It comes with no warranty. An engine controller can destroy an engine and hurt people; what you connect
it to is your responsibility.
