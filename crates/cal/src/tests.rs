use super::*;
use table::{Curve, Table};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Fuel { #[default] Petrol, Ethanol }
choice!(Fuel { Petrol = "petrol", Ethanol = "ethanol" });

settings! {
    /// Fuel that sticks
    /// to the walls.
    struct Film in "film." on PortWalls {
        /// Share.
        pub stick: Curve<2> ["share", 0.0..=0.9, by "degC"; expert],
        pub gone_s: Option<f32> ["s", 1.0..=9.0],
    }
}

settings! {
    struct Engine in "" on Engine {
        /// How many
        /// there are.
        cylinders: u8 ["", 1.0..=8.0; setup],
        fuel: Fuel ["", 0.0..=1.0],
        ve: Table<2, 3> ["", 0.0..=2.0, by "rpm", "kPa"; tables],
        film: Switch<Film>,
        from_rpm: f32 ["rpm", 0.0..=900.0],
        to_rpm: f32 ["rpm", 0.0..=900.0],
        volts: (f32, f32) ["V", 0.0..=5.0],
        banks: [u8; 4] ["", 0.0..=1.0],
        angles: [f32; 2] ["°", 0.0..=720.0],
    }
    rules(s) { s.to_rpm > s.from_rpm => to_rpm is "is not above from_rpm" }
}

fn good() -> Engine {
    Engine { cylinders: 6, fuel: Fuel::Ethanol, ve: Table { x: [0.0, 1.0], y: [0.0, 1.0, 2.0], z: [[1.0, 1.1], [1.2, 1.3], [1.4, 1.5]] },
        film: Switch::on(Film { stick: Curve { x: [0.0, 90.0], y: [0.5, 0.1] }, gone_s: None }), from_rpm: 200.0, to_rpm: 400.0, volts: (1.0, 2.0), banks: [0, 1, 0, 1], angles: [0.0, 90.0] }
}

fn names(g: &impl Group) -> Vec<&'static str> {
    let mut v = vec![];
    g.each(&mut |m, _| v.push(m.name));
    v
}

#[test]
fn one_declaration_tells_everything() {
    assert_eq!(names(&good()), ["cylinders", "fuel", "ve", "film.on", "film.stick", "film.gone_s", "from_rpm", "to_rpm", "volts", "banks", "angles"]);
    let m = Engine::cylinders();
    assert_eq!((m.help(), m.level, m.standing, m.page), ("How many there are.", Level::Setup, true, Page::Engine));
    let m = Film::stick();
    assert_eq!((m.unit, m.axes, m.least, m.most, m.level, m.page), ("share", ["degC", ""], 0.0, 0.9, Level::Expert, Page::PortWalls));
    assert_eq!((Engine::ve().axes, Film::gone_s().level), (["rpm", "kPa"], Level::Drivability));
    assert_eq!(Film::switch().help(), "Fuel that sticks to the walls.");
}

#[test]
fn a_bad_setting_is_named() {
    let bad = |change: fn(&mut Engine)| { let mut e = good(); change(&mut e); e.check().err().map(|p| p.to_string()) };
    assert_eq!(bad(|_| {}), None);
    for (change, said) in [
        ((|e| e.cylinders = 9) as fn(&mut Engine), "cylinders is out of range"),
        (|e| e.ve.z[2][1] = f32::NAN, "ve is out of range"),
        (|e| e.ve.y[1] = 0.0, "ve has an axis that does not rise"),
        (|e| e.film.with.stick.y[1] = 0.95, "film.stick is out of range"),
        (|e| e.film.with.stick.x[1] = 0.0, "film.stick has an axis that does not rise"),
        (|e| e.film.with.gone_s = Some(0.5), "film.gone_s is out of range"),
        (|e| e.film.with.gone_s = Some(0.0), "film.gone_s is out of range"),
        (|e| e.volts.1 = 6.0, "volts is out of range"),
        (|e| e.banks[3] = 2, "banks is out of range"),
        (|e| e.angles[1] = f32::NAN, "angles is out of range"),
        (|e| e.from_rpm = 400.0, "to_rpm is not above from_rpm"),
    ] { assert_eq!(bad(change).as_deref(), Some(said)); }
}

/// Off, nothing of it is checked and nothing is forgotten.
#[test]
fn what_is_switched_off_keeps_its_values() {
    let mut e = good();
    e.film.with.stick.y[0] = 7.0;
    assert!(e.check().is_err());
    e.film.on = false;
    assert_eq!((e.check(), e.film.get()), (Ok(()), None));
    assert_eq!((e.film.with.stick.y[0], names(&e).len()), (7.0, 11));
}

/// Read cell by cell and written into another, it is the same: what storage and the tuning link rest on.
#[test]
fn cells_carry_all_there_is() {
    let mut cells = vec![];
    good().each(&mut |m, c| {
        let n = c.shape().cells();
        assert_eq!((c.get(n), c.get(n - 1).is_some()), (None, true), "{}", m.name);
        cells.extend((0..n).map(|i| c.get(i).unwrap()));
    });
    let (mut e, mut next) = (Engine::default(), cells.into_iter());
    e.each_mut(&mut |m, c| {
        for i in 0..c.shape().cells() { assert!(c.set(i, next.next().unwrap()), "{}", m.name); }
        assert!(!c.set(c.shape().cells(), 0.0));
    });
    assert_eq!((e, next.next()), (good(), None));
}

#[test]
fn a_cell_refuses_what_it_cannot_hold() {
    let mut t: Tuned<Engine, 11> = Tuned::new(good());
    for (name, v) in [("cylinders", 2.5), ("cylinders", -1.0), ("cylinders", 256.0), ("fuel", 2.0), ("fuel", 0.5), ("film.on", 2.0), ("ve", f32::NAN), ("from_rpm", f32::INFINITY),
        ("film.gone_s", f32::NAN), ("banks", 0.5), ("angles", f32::NAN), ("volts", f32::NAN)] {
        assert_eq!(t.edit(name, 0, v).err().map(|p| p.setting), Some(name), "{v}");
        assert_eq!(t.origin(name), Some(Origin::Base));
    }
    assert_eq!(t.settings(), &good());
    assert!(t.edit("boost", 0, 1.0).is_err() && t.measured("boost").is_err() && t.origin("boost").is_none());
}

#[test]
fn it_is_known_what_is_still_an_estimate() {
    let mut t: Tuned<Engine, 11> = Tuned::new(good());
    let origins = |t: &Tuned<Engine, 11>| ["ve", "film.stick", "from_rpm"].map(|n| t.origin(n).unwrap());
    t.edit("ve", 5, 0.9).unwrap();
    assert_eq!(t.settings().ve.z[0][0], 0.9);
    t.edit("from_rpm", 0, 200.0).unwrap(); // as it was
    assert_eq!(origins(&t), [Origin::Edited, Origin::Base, Origin::Base]);
    t.measured("ve").unwrap();
    t.measured("film.stick").unwrap();
    t.edit("film.stick", 2, 0.4).unwrap();
    assert_eq!(origins(&t), [Origin::Measured, Origin::Edited, Origin::Base]);
}
