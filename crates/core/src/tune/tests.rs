use super::*;
use lughesen_cal::{Group, Meta, Shape, table::Curve};

pub fn tune() -> Tune { Tune { trigger: crate::decoder::tests::trigger(), sensors: crate::sensors::tests::cal(), engine: crate::control::tests::cal(), ..Tune::default() } }

fn all() -> Vec<(&'static Meta, Shape)> {
    let mut v = vec![];
    tune().each(&mut |m, c| v.push((m, c.shape())));
    v
}

/// Tunes are stored by name: two settings with one name would each get the other's value.
#[test]
fn every_setting_has_a_name_of_its_own_and_an_explanation() {
    let all = all();
    let mut names: Vec<_> = all.iter().map(|(m, _)| m.name).collect();
    names.sort();
    let before = names.len();
    names.dedup();
    assert_eq!((names.len(), SETTINGS), (before, before));
    for (m, shape) in all {
        assert!(!m.help().is_empty(), "{} is not explained", m.name);
        assert!(m.least < m.most, "{}", m.name);
        let axes = match shape { Shape::Curve(_) => 1, Shape::Table(..) => 2, _ => 0 };
        assert_eq!(m.axes.iter().filter(|a| !a.is_empty()).count(), axes, "{}: what its axes are", m.name);
        assert!(m.name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b"_.".contains(&b)), "{}", m.name);
    }
}

#[test]
fn an_edit_reaches_the_engine_and_is_remembered_as_one() {
    use lughesen_cal::Origin;
    let mut t = CarTune::new(tune());
    t.edit("idle.start_s", 0, 2.5).unwrap();
    assert_eq!((t.settings().features.idle.with.start_s, t.origin("idle.start_s"), t.origin("ve")), (2.5, Some(Origin::Edited), Some(Origin::Base)));
    assert_eq!(t.settings().check(), Ok(()), "idle is off");
    t.edit("idle.on", 0, 1.0).unwrap();
    assert_eq!(t.settings().check().unwrap_err().to_string(), "idle.target_rpm has an axis that does not rise", "never set up on this car");
}

/// Tunes are stored by the words of a choice.
#[test]
fn the_words_of_a_choice_differ() {
    let mut choices = 0;
    for (m, shape) in all() {
        let Shape::Choice(words) = shape else { continue };
        choices += 1;
        assert!(words.iter().enumerate().all(|(i, w)| !w.is_empty() && !words[..i].contains(w)), "{}", m.name);
        assert_eq!((m.least, m.most), (0.0, words.len() as f32 - 1.0), "{}: its range is its words", m.name);
    }
    assert!(choices > 10, "{choices}");
}

#[test]
fn what_needs_a_sensor_says_so() {
    let refused = |f: fn(&mut Tune)| { let mut t = tune(); f(&mut t); t.check().err().map(|p| p.setting) };
    assert_eq!(refused(|_| {}), None);
    assert_eq!(refused(|t| (t.sensors.tps.on, t.engine.load) = (false, LoadSource::Throttle)), Some("load"));
    assert_eq!(refused(|t| t.engine.load = LoadSource::Throttle), None);
    assert_eq!(refused(|t| t.sensors.tps.on = false), None, "manifold pressure is enough");

    // everything that needs an electronic throttle, on an engine that has one
    let x = core::array::from_fn(|i| i as f32 * 10.0);
    let mut by_wire = tune();
    by_wire.throttle = Switch::on(crate::throttle::tests::cal());
    by_wire.features.driver = Switch::on(features::driver::Settings { pedal: Curve { x, y: [0.5; 8] }, release_s: 0.5 });
    by_wire.features.overrun = Switch::on(features::overrun::Settings { back_rpm: Curve { x, y: [1500.0; 8] }, margin_rpm: 300.0, within_rpm: 250.0, delay_s: 0.3, after_start_s: 5.0, coasting_s: 0.8, pressed_s: 0.2 });
    let without = |f: fn(&mut Tune)| { let mut t = by_wire; f(&mut t); t.check().err().map(|p| p.setting) };
    assert_eq!(without(|_| {}), None);
    assert_eq!(without(|t| t.sensors.tps.on = false), Some("throttle.on"));
    assert_eq!(without(|t| t.sensors.pedal.on = false), Some("driver.on"));
    assert_eq!(without(|t| (t.sensors.pedal.on, t.features.driver.on) = (false, false)), Some("overrun.on"));
    assert_eq!(without(|t| t.throttle.on = false), Some("overrun.on"));
}
