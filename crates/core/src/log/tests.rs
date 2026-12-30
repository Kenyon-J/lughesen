use super::*;
use crate::{status::Counts, turn::{Share, Turn}};

#[test]
fn inputs_survive_the_crossing() {
    let raw = Raw { sensor_supply: 4095, battery: 1, map: 2, tps: 3, pedal: 4, clt: 5, iat: 6 };
    let position = Position { runs: 7, injections: [8; 8], sync: Sync::Cycle, counts: Counts { sync_losses: 9, cam_misplaced: 10 },
        turn: Turn { teeth: 11, rpm: 12.5, map: Some(Share { mean: 0.5, low: 0.25, high: 0.75 }) } };
    let all = Inputs { step: 13, position, raw, clock_s: Some(0), baro_kpa: Some(99.5) };
    for i in [all, Inputs { clock_s: None, ..all }, Inputs { baro_kpa: None, ..all }, Inputs::default()] { assert_eq!(Inputs::from_words(i.to_words()), i); }
}

/// The tuning software keeps settings and gauges in one list, with "_" for ".".
#[test]
fn every_gauge_has_a_name_of_its_own_and_an_explanation() {
    use lughesen_cal::Group;
    let plain = |n: &str| n.replace('.', "_");
    let mut names: Vec<String> = channels().map(|c| plain(c.name)).collect();
    assert_eq!(names.len(), GAUGES);
    crate::tune::Tune::default().each(&mut |m, _| names.push(plain(m.name)));
    let all = names.len();
    names.sort();
    let twice: Vec<_> = names.windows(2).filter(|w| w[0] == w[1]).map(|w| w[0].clone()).collect();
    assert!(twice.is_empty() && all > GAUGES, "{twice:?}");
    for c in channels() {
        assert!(!c.help.trim().is_empty(), "{}", c.name);
        assert!(c.words.iter().enumerate().all(|(i, w)| !c.words[..i].contains(w)), "{}", c.name);
    }
}

#[test]
fn a_gauge_tells_its_word() {
    let c = channels().find(|c| c.name == "no_spark").unwrap();
    assert_eq!((c.word(why(Some(Why::NotTurning))), c.word(why(Some(Why::WetWalls)))), (Some(Why::NotTurning.word()), Some(Why::WetWalls.word())));
    assert_eq!((c.word(why(None)), c.word(-1.0), c.word(99.0)), (None, None, None));
}

/// The size is in the comment on `Log`, and whoever places it in the memory of the chip goes by that.
#[test]
fn the_logs_take_no_more_memory_than_they_say() { assert!((95_000..105_000).contains(&size_of::<Log>()), "{}", size_of::<Log>()); }
