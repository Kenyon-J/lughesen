# Lughesen firmware

Firmware for Lughesen, a standalone 8-cylinder engine ECU on the STM32H743. Rust, `no_std`, Embassy. Plan and
status: [ROADMAP.md](ROADMAP.md).

Status: early. The board description and hardware abstraction are here; the engine core is next.

## Layout

| Path | What |
|---|---|
| `crates/board` | Board description: pins, alternate functions, ADC channels, output polarity, timer roles. Plain data, no HAL. |
| `crates/hal` | The hardware abstraction the firmware core is written against (`no_std`). |

`crates/board/src/generated.rs` is generated from the hardware pin allocation. Do not edit it by hand: change the
allocation and regenerate, so firmware and board cannot drift.

## Test

    cargo test

## Licence

GPL-3.0, see [LICENSE](LICENSE).
