# Lughesen firmware architecture

Date: 2026-12-29. Status: **accepted**, reviewed against the sources at the end. Built so far: steps 1 and 3 of section 11 and idle
from step 4, on the bench. Step 2 waits for a dev board, so the timing targets of section 10 are unproven.

## 1. The idea

An engine controller answers one question a thousand times a second: *given what is true, what should the engine do?*
The whole firmware is shaped like that question.

> **Facts flow up. Requests flow down. One place decides.**

```
   sensors, teeth                                          coils, injectors, throttle
        |                                                            ^
        v                                                            |
     SENSE ----> JUDGE ----> ASK ----> DECIDE ----> LIMIT ----> ACT -+
     raw         facts       requests  one decision  safe        plan
                              ^ ^ ^
                         driver idle boost cruise ...
                         (each one removable)
```

* A **fact** is something believed about the world, with its health: "coolant 84 degC, good". Only JUDGE makes facts.
* A **request** is what one feature would like. A feature never touches an output and never talks to another feature.
* The **decision** is made in one place, by rules that fit on one page (section 5).

If you have read one feature, you know how the next one works.

## 2. Five rules

1. **The engine comes first.** Spark and fuel edges wait for nothing: not logging, not the tuning link, not flash.
2. **Data crosses a boundary; control does not.** Layers and priorities exchange plain values, never call into each other.
3. **Wrong code should not compile.** Where a rule can be a type, it is one. Where it cannot, a test or CI check holds it.
4. **Everything has one home.** One place reads a sensor, one place decides torque, one schema describes a setting.
5. **Absence is a valid state.** Without a feature, a sensor or a tune, the firmware is still complete, just smaller.

## 3. Time: four priorities

| Level | Job | Runs | Form |
|---|---|---|---|
| **Edge** (highest) | Write the pin that is due; timestamp a tooth | on a timer compare or capture | interrupt, a few instructions |
| **Angle** | Turn a tooth into a position; plan the next edges | once per tooth | interrupt |
| **Control** | The pipeline of section 1 | every 1 ms | interrupt, runs to completion |
| **Service** | SPI, CAN, then USB, SD and flash | when there is work | Embassy async, two executors |

```
  Edge      | |  |   | |   |  |     |  |
  Angle      ##    ##    ##    ##    ##
  Control   ======              ======
  Service         ~~~~~~~~~~~~~~      ~~~~~~~~~~~
```

Edge and Angle are separate because crank capture and two of the compare slots share one interrupt vector (TIM5). That
interrupt therefore does almost nothing itself: it writes the pin, stores the tooth time and wakes Angle.

**Control is not async.** A fixed sequence has a worst case that can be measured. Async suits Service, which mostly waits.

### The line

Embassy lives below Control. The usual Cortex-M critical section masks *every* interrupt, and Embassy uses it throughout, so
it would delay sparks. Ours masks Service only. In return, **nothing above the line may use an Embassy primitive**. To reach
Service, the upper levels leave data and pend an interrupt.

### Crossing between priorities

| From -> to | Tool | Why it is safe |
|---|---|---|
| higher -> lower | seqlock, with its data held in atomic words | the reader is the one interrupted, so the reader retries |
| lower -> higher | two buffers and an index | the reader cannot be interrupted by the writer |
| a stream of events | single-producer, single-consumer queue | nothing is shared but the two ends; overflow is counted |

A higher priority must never read a seqlock: if it interrupted the writer it would wait forever. The crossing types will
carry their levels, so the wrong direction is not available.

Two buffers are enough only because of that one-way interruption. Simpson's mechanism needs four slots [7] because there
either side may interrupt the other. Three details matter on this MCU:

* **A seqlock with ordinary data is a data race**, and undefined in Rust even when it appears to work [8, 9]. Holding the
  data in relaxed atomic words makes it defined, and each one is still a plain load. Retries are counted in the reader's
  worst case.
* **Between interrupts on one core, ordering is the compiler's business**: release and acquire atomics settle it. Real
  barriers are for the other bus masters and the interrupt controller: before starting DMA, and after changing masks or
  priorities [10].
* **A timer flag is cleared first in its interrupt, with a barrier before returning.** Otherwise the write may still be on
  its way and the interrupt runs twice.

### Edges that beat their withdrawal

Angle loads an edge into a compare slot and may later change its mind, while Edge may make it happen at any moment. If the
two disagree on what happened, a coil can stay on unnoticed. Linux timers have the same race, and there too the cancelling
call reports whether it came too late [14]. Three rules settle it:

* **The edge is one atomic word per slot, and whoever swaps it out has it.** So it either happens or is withdrawn, and
  `cancel` says which (`crates/core/src/slots.rs`).
* **A slot stays taken until its edge is withdrawn for certain or Angle has read that it fired.** The scheduler therefore
  picks the slot, not the hardware layer. A late "slot 3 fired" can then only mean the edge Angle has in mind, and needs no
  number.
* **A flag without an edge means nothing.** The interrupt acts on what it swaps out, not on the timer flag alone.

On the MCU a slot is loaded in this order: compare value, clear the old flag, the edge word, enable the interrupt, then read
the counter. If the time has gone by and the word is still there, the interrupt is forced by software; otherwise the edge
would wait for the 32-bit counter to come round. This order is reasoned, not yet tried: reports of forcing a compare on this
family are mixed, and ST's errata sheet lists a "consecutive compare event missed" whose text is still to be read.

Control copies its inputs once at the start and publishes once at the end. AUTOSAR calls this implicit communication. Logical
Execution Time goes further and publishes at a fixed instant [6]. We do that only for the throttle drive, and only if the
measured jitter turns out to matter.

## 4. Space: the crates

```
            board        what is wired where (generated)
              |
     cal     hal         settings            |  the few things hardware can do
       \    /   \
        core    drivers  the engine          |  chip protocols, as pure logic
           \    /
      +-----+--+------+
   fw-h743           sim
   the real MCU      the virtual engine
```

`proto` (tuning protocol and storage records) sits beside `core` and depends only on `cal`.

* **Two worlds, one firmware.** `fw-h743` and `sim` are the only crates that know which world they are in. Everything above
  them is the same code in both.
* **Drivers are logic, not I/O.** A driver takes received bytes and gives back bytes to send and a deadline. So the bench
  tests the real driver. (The wideband driver currently lives inside `sim`; it moves.)
* **Static dispatch.** Generics where hardware meets logic, plain data everywhere else. No `dyn` above the line.
* **Small ports.** Each part of the core asks for the abilities it needs. The spark planner cannot reach SPI, because nobody
  gave it SPI.

## 5. The pipeline

Every millisecond, in this order, always:

| Stage | Takes | Gives |
|---|---|---|
| **Sense** | latest conversions, tooth data | one snapshot; nothing later reads hardware |
| **Judge** | the snapshot | facts with health; the engine state: `Stopped`, `Cranking`, `Running` or `Shutdown` |
| **Ask** | facts, the last decision, settings | requests, one set per feature |
| **Decide** | all requests | one decision, and who won each part of it |
| **Limit** | the decision, faults | the same decision or less |
| **Act** | the limited decision | throttle drive, and a complete plan per cylinder |

Afterwards an independent **monitor** checks the result, and only then is the watchdog served (section 7).

### Deciding is arithmetic

| Part of a request | Combined by | Asking for nothing |
|---|---|---|
| Torque **wanted**: driver, cruise | highest | 0 % |
| Torque **allowed**: traction, launch, road speed limit | lowest | 100 % |
| Torque **at least**: idle, anti-stall | highest | 0 % |
| Torque **ceiling**: rev limit, limp, engine protection | lowest | 100 % |
| Torque **reserve**: idle, a load about to switch on, catalyst heating | highest | 0 % |
| **Air** at least: enough for the charge to burn | highest | 0 % |
| Mixture for protection: hot exhaust, knock | richest | no demand |
| Latest-allowed spark, **per cylinder**: knock | most retarded | the spark table |
| No fuel at all: overrun | one is enough | fuel |
| Depth of cut: rev limit, traction, launch (not built yet) | deepest | none |
| Cylinders shut off by a fault | union | none |
| Outputs inhibited | union | none |

Within a row, the order of features cannot matter. The four torque rows are then applied in one fixed order: wanted,
allowed, at least, ceiling. **That order does matter**, and it is written once, in DECIDE. It lets traction control take
torque away without stalling the engine, while protection still beats everything.

* **A missing feature is the same as one that asks for nothing.** Removing it cannot disturb the others. A test shuffles the
  features and expects the same decision.
* **Depth, not cylinders.** If two features each asked to cut two cylinders, a union could cut four. They ask how much, the
  deepest wins, and DECIDE alone picks and rotates the cylinders.

### Air is slow, spark is quick

Production torque structures split one torque target into two paths [1, 2], and so do we:

* **The air path** gets the torque target plus the reserve, corrected for how efficient the present spark and mixture are.
* **The spark path** gets the torque target alone. With a reserve, the throttle is a little too open and the spark a little
  late, so torque can go *up* as quickly as down. Idle needs this: from best spark there is nothing left to add.
* **Air at least** is a floor under the air path and asks for no torque. Where it is above torque plus reserve it sets the throttle, and
  the late spark holds the torque back as far as it can. The pedal then starts from the least torque there can be
  ([design](2026-12-30-injector-design.md#2-least-air-that-burns)).
* A limit says whether it is **quick** or **lasting**. Quick limits act on spark and cuts and leave the air alone, so torque
  returns at once. Lasting limits close the throttle too.

**Knock is not a torque request.** It lowers the latest-allowed spark of one cylinder. That cylinder fires at whichever is
later: the spark the torque path wants, or its own limit. The two are not added together. The average loss lowers the
efficiency the air path uses, and late spark raises the exhaust temperature estimate, which may ask for a richer mixture on
the next tick.

**A cylinder that has been given fuel is given its spark.** Cuts begin with the injection. Fuel sent unburned into a hot
catalyst damages it. Cutting spark alone is a separate, deliberate choice for competition use.

Torque is relative, 0-100 %, converted to throttle and spark by simple tables at first. A real torque model can replace those
tables later without any feature noticing. The pedal map starts at the least torque there is without a foot on it, so the pedal has no dead travel.

There is no `limp` flag to check all over the code. Limp is a lower torque ceiling. Conditions that several features need,
such as "driver's foot is off", are facts, worked out once.

## 6. Features: add one, remove one

A feature is one folder that owns everything about itself:

| It owns | Example: idle |
|---|---|
| One step: facts in, request out | target speed -> torque at least, reserve |
| Its state | the learned trim |
| Its settings, with units, ranges and defaults | target speed by coolant temperature |
| Its log channels | target, trim |
| Its bench test | holds idle on every engine, cold and hot |

It joins the firmware by **one line in one list**. The settings layout, the tuning software's pages, the log channels and the
pipeline are all generated from that list. Delete the line and all of it goes, with no `if` left behind.

A feature may read facts and the *last decision*, so idle can tell that the driver was in charge and hold its integrator. It
may not read another feature. If two features seem to need each other, a fact is missing.

### The checklist

There are three separate questions, with three separate answers:

| Question | Answered by | Changed by |
|---|---|---|
| Is it in this firmware? | build profile | rebuilding |
| Is it set up on this car? | settings | tuning, engine stopped |
| Is it acting now? | its own request | the engine, every millisecond |

A build profile is a short checklist file:

```toml
# profiles/track.toml
name = "track"
features = ["idle", "overrun-cut", "knock", "launch", "traction"]
```

* **Needs are checked.** Cruise needs the electronic throttle and a road speed. A profile missing them does not build, and
  says why.
* **Some things are not on the list:** position, scheduling, sensor health, limits, the watchdog. Electronic throttle is
  optional, but its monitor is not: choosing one brings the other.
* **A removed feature's outputs stay at their idle level**, as the board description defines it.
* **Tunes survive.** Settings have permanent names. A build without boost reports boost settings it cannot use and leaves the
  stored tune as it was. A build that gains boost starts it switched off.
* **Testing stays affordable.** Checking every combination is impossible. CI builds and tests none, all, each feature alone
  and each published profile. The arithmetic of section 5 is why that is reasonable evidence for the rest.

What this buys, honestly: today's core is about 25 KB of code and the MCU has 2 MB of flash, so space is not the reason on
our own board. The gains are a shorter worst case each millisecond, less code to review when a car's safety depends on it,
fewer settings to confuse a tuner, and a route to smaller MCUs. Most people should use the full build and switch features off
in the settings. A graphical checklist can come later; it only has to write that file.

### What else the shape gives us

* **Replay.** The pipeline depends only on its snapshot, settings and state. Log those from a real drive and the bench can run
  that drive again, exactly, and show what a code change would have done.
* **Shadow mode.** A new feature can run in the car with its requests logged but ignored, until it has earned trust.
* **"Why did it do that?"** The decision records who won, so the log can answer "torque limited by: knock".
* **Other boards.** A different ECU is a different `board`, and perhaps a different MCU crate. The engine does not change.

## 7. Safety

The mechanical and electrical layers come first: an external window watchdog, an output-enable gate, and throttle springs that
return the plate to a safe angle. Firmware supports them and never replaces them.

* **The monitor is separate code.** It works out from the raw pedal and throttle tracks how far open the throttle may be, and
  compares that with reality. It shares no calculation with the pipeline, keeps its own checked memory, and its limits are not
  tunable. If it objects, it cuts fuel until the key is turned off.
* **The watchdog must be earned.** It is served only when Angle, the pipeline, the throttle loop and the monitor have all
  reported in on time and in the right order. A timer that kicks by itself proves only that the timer works.
* **Service cannot take the engine down.** If it stalls, that is a logged fault, not a reset.
* **Each fault states its own rules:** how long it is suspected, what it limits, how it heals. (Today every sensor heals
  after 500 ms: to be changed.) For the electronic throttle, after E-Gas [11]:

  | Fault | Reaction |
  |---|---|
  | One pedal track out of range | drive on the other, with torque and its rise limited |
  | Pedal tracks disagree | the lower one, limited the same way |
  | Both pedal tracks lost | idle |
  | Throttle position lost, or plate not following | motor off, springs take the plate; if it does not get there, fuel off |
  | Monitor objects | fuel off, motor off |

  These last until the key is turned off, and they **survive a reset**.
* **A panic turns the outputs off first**, before anything else, so a coil is not left charging.
* **A reset at speed is a normal event, but not a free one.** The firmware reads why it was reset, restores the faults that
  were standing, checks the shut-off path, finds position and carries on. The number of resets per drive is limited; after
  that the outputs stay off until the key is turned off.
* **The shut-off path is tested** on every start, before the first spark.
* **Redundant tracks use different ADCs**, so that one bad converter cannot fool both.
* **Interrupt storms have a budget.** Too many edges in a millisecond: stop listening, declare position lost, try again.

### Where we stand against E-Gas

| E-Gas 6.0 asks for [11] | Here |
|---|---|
| Level 1 functions with their own diagnosis | yes |
| Level 2 function monitoring, separately calculated | yes, but it compares throttle opening, not torque |
| Level 2 memory protected and checked cyclically | planned: a protected region, critical values stored twice |
| Program flow check: right parts, right order, on time | yes |
| Level 3: a physically separate module with its own clock | partly: the external window watchdog |
| ... that asks at least 10 different questions and checks the answers | **no**. It sees timing only, not a processor that calculates wrongly |
| Shut-off paths tested every drive; faults kept over a reset | yes |

Comparing torque would be closer to the standard, but our torque figure depends on the tune, and a monitor must not. One
core is not itself the obstacle: E-Gas offers lockstep as an alternative, not a requirement. The missing question-and-answer
module is, and only different hardware can add it. **We follow the concept and do not claim compliance with it or with ISO
26262.**

## 8. Settings and flash

One schema describes each setting: name, unit, range, default, and whether it may change while running. The tuning
software's `.ini`, the range checks and the stored layout are generated from it.

```
  tuning software -> working copy -> check everything -> spare buffer -> swap between two ticks
                          |
                          +-> burn: a new slot in flash, valid only once its last word is written
```

* Only Control reads settings. Angle and Edge see finished plans, so an edit can never reach them half done.
* **Burning while running writes only to the flash bank the code is not running from.** Reads from a bank stall while that
  bank is being written. So the tune store is two rings, one per bank, not one ring over both (this changes the roadmap).
* **The newest valid slot wins, whichever ring it is in**, by a sequence number shared by both. After an update swaps the
  banks the rings change places and nothing needs to move.
* **An update erases only the firmware sectors of the other bank**, never a whole bank. The swap itself is safe: if power
  fails while the option is written, the MCU keeps the old value [12].
* **New firmware is on trial until it has proved itself.** Until then it changes no stored tune: it converts to its own
  format in RAM. The last tune the previous firmware can read is kept for as long as that firmware is the fallback.
* Erasing a sector takes 1.1 s typically, 2.2 s at most. It is done ahead of time with the engine stopped, so that a burn
  normally needs no erase.
* We need our own flash routine. Embassy's holds its critical section for the whole erase, which even with ours would stop
  Service.
* No burning while cranking or on a weak battery.
* **ECC does not prove a slot is good.** ST says it is not meant to detect interrupted writes reliably [13]. A slot counts
  only if its CRC matches and its closing word, written last, is there. Words are never written twice.
* **Boot must survive reading a torn slot**, because a double error raises a bus error. The flash unit's own CRC engine does
  not raise it [12], so slots are checked with that first. Any direct read before then is guarded by the fault handler. A
  sector whose erase was not recorded as finished is erased again.

## 9. Memory

| Where | What | Cached |
|---|---|---|
| ITCM | Edge and Angle code, fault handling, the flash routine | not needed |
| DTCM | vectors, stack, everything above the line, live settings | not needed |
| AXI SRAM | general data, working copy, logs | yes |
| AXI SRAM, a fixed block | SD card buffers | no |
| SRAM1-3 | ADC and SPI buffers | no |
| SRAM4 | basic DMA buffers, crash record | no |
| Backup SRAM | learned values, reset history | no |

* **DMA memory is never cached**, so there is no cache maintenance to forget. A DMA buffer is a type that can only be placed
  there.
* **Edge and Angle never fetch from flash.** Two checks: CI walks everything they can call, and a test build makes flash
  unreadable while they run. Pin lookups are resolved to ready-made register values at start-up.
* The stack sits at the bottom of its memory, so an overflow is a fault and not silent corruption.

## 10. How we will know it works

| Claim | Evidence |
|---|---|
| Edges are on time | jitter measured on a dev board during a sector erase, an SD stall and an interrupt storm. Target: 2 us, or 0.07 degrees at 6000 rpm and 0.11 at 9000 |
| Control always finishes | longest response measured, interruptions included, with every feature on. Target: 300 us of its own work, 500 us start to finish |
| Angle keeps up | longest run measured. Target: 20 us, against a tooth every 111 us (60 teeth, 9000 rpm) |
| No race between levels | the bench interrupts Control and Angle at every crossing; the crossing types are model-checked |
| Features are independent | shuffled order and each-feature-alone runs give the expected decision |
| Settings cannot drift | CI regenerates the `.ini` and compares |
| Behaviour is unchanged by the move | today's bench tests, unedited, after every step |

The "no race" row is a real gap today: the bench runs each handler to completion in no time, so it cannot show a race.

**Is there room?** At 9000 rpm on a 60-tooth wheel, 300 us of Control stretches to about 380 us once Angle (20 us a tooth)
interrupts it. Angle takes 18 % of the processor and Control 30 %. Knock processing is not in the 300 us: it runs just below
Control, with the next firing of the same cylinder as its deadline. Published Bosch figures give worst cases up to 29 times
the average for a single 1 ms function [5], so **an average proves nothing**. The firmware records its own longest times,
always.

2 us is not the largest spark error. On the bench our prediction from the last tooth is good to 0.07 degrees (99 % of the
time) while cranking, before any wheel or sensor error. The target keeps the processor from adding to that noticeably.

The targets are first proposals. If the dev board misses the first one, scheduling by interrupt is what gets reconsidered,
before anything else is built on it.

## 11. Getting there

1. **Thread the needle.** One tooth in, one spark out, one trivial request, through every layer, on the bench.
2. **The same on a dev board**, with the measurements of section 10. This decides whether the design stands.
3. **Move the decoder, scheduler, sensors, tables and fuel film** into the structure, one at a time.
4. **Idle becomes the first feature**, then overrun cut. They prove section 6. Idle is
   [done](2026-12-29-idle-design.md).
5. **Settings schema, tuning link and storage.**
6. **The throttle monitor**, before any electronic throttle runs on an engine.

Steps 1 and 2 are deliberately tiny. The skeleton should be right while it is still small enough to change in an afternoon.

## 12. Open points

* **Knock and the analog inputs share two ADCs.** Proposal: sample knock continuously in a fixed interleaved scan and cut
  out the windows by timestamp; read manifold pressure on the third ADC. The bench assumes no conflict today and must model
  it.
* **Reverse rotation.** A single crank sensor cannot see the engine rock back as it stops or kicks back. Which speed and
  tooth-acceleration limits guard the spark needs bench work.
* **The bench runs handlers in no time.** Races between priorities are therefore covered by unit tests that let an interrupt
  in at every memory access or hardware call, not by the simulated engine.
* **How much idle reserve** is worth its fuel, and whether several reserves should add up. The patents describe one reserve;
  taking the highest is our choice.
* **A question-and-answer watchdog** on a later board would close the largest gap in section 7.

## Sources

1. Bosch, US 6,000,376: separate torque targets for charge and quick path, reserve torque, spark efficiency.
2. Bosch, US 6,131,546: torque reserve and its use from standstill.
3. Gerhardt, Hoenninger, Bischof (Bosch), SAE 980801, ME7 structure. Abstract only.
4. Heintz et al., SAE 2001-01-0269, torque-based engine management. Abstract only.
5. von der Brueggen et al., RTNS 2017, table 1, from Kramer, Ziegenbein, Hamann (Bosch), WATERS 2015.
6. Hamann et al. (Bosch), ECRTS 2017: explicit, implicit and LET communication.
7. Rushby, SRI 2002: model checking Simpson's four-slot mechanism. Abstract only.
8. Boehm, HPL-2012-68: seqlocks and language memory models.
9. Rust RFC 3301 (proposal), atomic per-byte copy.
10. ARM application note 321. Written before the Cortex-M7.
11. EGAS Workgroup, Standardized E-Gas Monitoring Concept, version 6.0, 2015.
12. ST RM0433 chapter 4, read through a mirror.
13. ST AN4894, EEPROM emulation. Search excerpt only.
14. Linux kernel, `hrtimer_try_to_cancel`: -1 when the callback is running and cannot be stopped. Search excerpt only.

Also: STM32H743 datasheet DS12110 Rev 11 (erase times, memories); source of `cortex-m` 0.7.7 and `embassy-stm32` 0.6.0
(critical section, flash erase); measurements of today's core and scheduler from this repository. Interrupt flags and
barriers: from general practice.
