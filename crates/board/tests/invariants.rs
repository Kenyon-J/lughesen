//! Whole-board invariants on the generated description. The generator checks the workbook against ST's pin data;
//! these tests pin down the properties the firmware relies on, so a regenerated file that breaks one fails here.

use lughesen_board::*;

#[test]
fn no_pin_is_allocated_twice() {
    for (i, (a, pa)) in ALL_PINS.iter().enumerate() {
        for (b, pb) in &ALL_PINS[i + 1..] {
            assert_ne!(pa, pb, "{a} and {b} share a pin");
        }
    }
}

#[test]
fn ignition_is_active_low_and_idles_high() {
    // Rev E: a low command dwells the coil; every command must sit high before the output enable is asserted.
    for o in IGN {
        assert_eq!(o.active, Level::Low, "{}", o.name);
        assert_eq!(o.idle, Level::High, "{}", o.name);
    }
}

#[test]
fn injectors_and_aux_outputs_are_active_high() {
    for o in INJ.iter().chain(LS.iter()).chain(HS.iter()) {
        assert_eq!(o.active, Level::High, "{}", o.name);
        assert_eq!(o.idle, Level::Low, "{}", o.name);
    }
}

#[test]
fn every_output_has_distinct_active_and_idle_levels() {
    for o in INJ.iter().chain(IGN.iter()).chain(LS.iter()).chain(HS.iter()) {
        assert_ne!(o.active, o.idle, "{}", o.name);
        assert_eq!(o.level(false), o.idle);
        assert_eq!(o.level(true), o.active);
    }
}

#[test]
fn output_enable_and_watchdog_are_present() {
    assert_eq!(out::OUT_ENABLE.active, Level::High);
    assert_eq!(out::OUT_ENABLE.idle, Level::Low);
    assert_eq!(out::WDT_KICK.mode, Mode::Gpio);
}

#[test]
fn exti_lines_are_unique() {
    let exti: Vec<_> = [
        input::DIN1, input::DIN2, input::DIN3, input::DIN4, input::DIN5, input::DIN6,
        input::TRIG_CAM4, input::KEY_ON_DET, input::SD_DETECT,
    ]
    .into_iter()
    .filter(|i| i.exti)
    .collect();
    assert_eq!(exti.len(), 9);
    for (k, a) in exti.iter().enumerate() {
        for b in &exti[k + 1..] {
            assert_ne!(a.pin.exti_line(), b.pin.exti_line(), "{} and {} share an EXTI line", a.name, b.name);
        }
    }
}

#[test]
fn no_timer_channel_is_allocated_twice() {
    for (i, a) in TIMERS.iter().enumerate() {
        for b in &TIMERS[i + 1..] {
            if a.channel != TimerChannel::None || b.channel != TimerChannel::None {
                assert!(!(a.timer == b.timer && a.channel == b.channel), "TIM{} {:?} twice", a.timer, a.channel);
            } else {
                assert_ne!(a.timer, b.timer, "TIM{} listed twice", a.timer);
            }
        }
    }
}

#[test]
fn scheduler_runs_on_32_bit_timers() {
    let slots: Vec<_> = TIMERS.iter().filter(|t| t.role == TimerRole::CompareSlot).collect();
    assert!(slots.len() >= 6);
    assert!(slots.iter().all(|t| t.bits == 32));
    // The master timebase captures crank and cam 1.
    let crank = TIMERS.iter().find(|t| t.net == Some("TRIG_CRANK")).unwrap();
    assert_eq!((crank.timer, crank.bits, crank.role), (5, 32, TimerRole::Capture));
}

#[test]
fn pin_bound_timer_channels_match_pin_functions() {
    let pins: Vec<(&str, Mode)> = out::ALL
        .iter()
        .map(|o| (o.name, o.mode))
        .chain(input::ALL.iter().map(|i| (i.name, i.mode)))
        .collect();
    for t in TIMERS.iter().filter(|t| t.net.is_some()) {
        let net = t.net.unwrap();
        let (_, mode) = pins.iter().find(|(n, _)| *n == net).unwrap_or_else(|| panic!("{net} has no pin"));
        match mode {
            Mode::Alt { signal, .. } => assert!(signal.starts_with(&format!("TIM{}_", t.timer)), "{net}: {signal}"),
            Mode::Gpio => panic!("{net} is allocated TIM{} but configured as GPIO", t.timer),
        }
    }
}

#[test]
fn sixteen_analog_inputs_each_reach_an_adc() {
    assert_eq!(AN.len(), 16);
    for a in AN {
        assert!(!a.channels.is_empty(), "{}", a.name);
    }
}
