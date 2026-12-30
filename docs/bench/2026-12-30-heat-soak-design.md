# Bench: an engine that has stood hot: design

Date: 2026-12-30. `crates/sim/src/engine/soak.rs`, used with `[engine] soak = { minutes = 30.0 }`.
Step 4 of the [fuelling review](../firmware/2026-12-30-fuelling-architecture.md#5-hot-restarts); the firmware's side is
[here](../firmware/2026-12-30-hot-restart-design.md).

Switch a hot engine off and the cooling stops, but the heat does not go away. It creeps into the injectors, the intake manifold and the
air sensor. At the next start the fuel boils on its way through the injectors, so less gets through, and the air sensor reports air that is not there.
Both make the engine lean.

## The model

The run begins with an engine that was shut off, at the coolant and air temperature of the profile's start, and has stood for `minutes`. The stand is
computed, not simulated. It works in three stages.

| | While it stands | Once it runs |
|---|---|---|
| Coolant | falls towards the air, 120 min | back to the profile's, 2 min |
| Injectors | from 0.36 coolant + 0.64 air [1] towards the coolant, 20 min [1] | cooled by the fuel that passes, back to that mixture |
| Air sensor and manifold | from the air's temperature towards the coolant, 9 min [2] | the sensor follows the air, 60 s at 5 g/s; the manifold gives its heat to the air |

* **Boiling.** Vapour pressure from the EPA's equation for petrol [3]. A liquid that boils in an orifice flows as if the pressure beyond it were no lower than its
  vapour pressure, *given time to reach equilibrium*. An injector does not give it that time, so only a share `boils` of the loss counts.
* **Thinner fuel.** 0.115 % per K of density, whose square root sets the flow.
* **Only the difference counts.** The flow is taken against that of the same engine not having stood, so runs without `soak` are exactly what they were.

| `[soak]` in the engine file | min / typ / max corner |
|---|---|
| `injector_min`, `sensor_min`, `coolant_min` (minutes) | 30/20/12, 14/9/6, 90/120/180 |
| `injector_j_k` (heat an injector holds) | 200/300/400 |
| `rvp_kpa` (Reid vapour pressure, summer to winter petrol) | 45/60/90 |
| `boils` | 0.3/0.5/0.8 |
| `sensor_share` (the sensor's surroundings, from the air's temperature to the coolant's) | 0.5/1/1 |
| `return_s` (with `fuel_system = "return"`: the pump's flow cools the injectors, s) | 15/30/60 |

`soak = { minutes = 30.0, remembered = false }` is a firmware that has forgotten the shut-off; `clock = false` one whose clock has stopped.

## Is it plausible?

* The sensor reads about 45 K above the air after ten minutes. Published: 40 to 50 [2].
* With no correction and the worst parts, the restart runs at λ 1.4 to 1.5 at first and stays lean for minutes. Bosch's patent: beyond 1.5, for several minutes [4].
* Typical parts: λ 1.12, five seconds after the start.

## What is a guess

Everything about *how much* boils in an injector: no measurement turned up. So are the cooling by a return line, the heat an injector and a manifold hold, and the sensor's lag. The two ends that are
published, the temperatures and the λ, are met; what lies between is drawn by hand. **Not modelled:** vapour in the rail that must be compressed before the pressure builds, a
fuel pump that cavitates, port films that dry during the stand (they start empty), and fuel leaking from the injectors.

## Found on the way

* **The manifold never filled while the engine stood.** The bench stopped its air with the crank, so the vacuum of the last stroke stayed for ever. The firmware took it for the
  air pressure, a second after the stop, and opened the electronic throttle to 88°. Real manifolds fill in a moment; now this one does too, and a test watches the throttle of a standing engine.
* **`dbw_tracking` looked only when the plate moved,** so a plate that hung would have passed. It now looks at every target the firmware states. Beyond wide open, where no more air gets in, any angle is right.

## Sources

1. GM, US 6,877,486: injector temperature by an exponential towards the coolant's over the time off (0.05 per minute) and, running, by 0.36 coolant and 0.64 intake air. Read through a summary; its printed formula is garbled.
   <https://patents.google.com/patent/US6877486B2/en>
2. Billy's Speed Shop: intake air reading 40 to 50 °C above ambient after about ten minutes. A workshop's figure.
   <https://billysspeedshop.com/blogs/useful-articles/coolant-temperature-sensor-placement-for-engine-swaps-getting-it-right>
3. EPA, AP-42, section 7.1: true vapour pressure of refined petroleum stocks, and a distillation slope of 3 for motor gasoline.
   <https://gaftp.epa.gov/ap42/ch07/s01/final/c07s01_1997.pdf>
4. Bosch, US 5,476,085. <https://patents.google.com/patent/US5476085A/en>
