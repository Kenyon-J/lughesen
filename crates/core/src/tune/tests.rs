use super::*;
use lughesen_cal::{Group, Meta, Shape};

pub fn tune() -> Tune { Tune { engine: crate::control::tests::cal(), ..Tune::default() } }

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
