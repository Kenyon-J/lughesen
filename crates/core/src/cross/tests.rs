use super::{interrupts::at_every_access, level::*, *};
use std::{cell::RefCell, rc::Rc};

/// Torn as soon as its words come from different writes.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Triple(u32);
impl Words<3> for Triple {
    fn to_words(self) -> [u32; 3] { [self.0; 3] }
    fn from_words([a, b, c]: [u32; 3]) -> Self {
        assert!(a == b && b == c, "torn: {a} {b} {c}");
        Triple(a)
    }
}

fn leak<T>(v: T) -> &'static mut T { Box::leak(Box::new(v)) }

#[test]
fn newest_is_never_torn_by_a_writer_that_interrupts_the_reader() {
    let moments = at_every_access(|| {
        let (mut w, mut r) = leak(Newest::<_, Angle, Control, 3>::new(Triple(1))).split();
        (Box::new(move || w.write(Triple(2))), Box::new(move || assert!([Triple(1), Triple(2)].contains(&r.read()))))
    });
    assert!(moments >= 3);
}

#[test]
fn newest_gives_the_last_value_written() {
    let mut n = Newest::<_, Angle, Control, 3>::new(Triple(1));
    let (mut w, mut r) = n.split();
    assert_eq!(r.read(), Triple(1));
    w.write(Triple(2));
    w.write(Triple(3));
    assert_eq!((r.read(), r.read()), (Triple(3), Triple(3)));
}

#[test]
fn handover_is_never_torn_by_a_reader_that_interrupts_the_writer() {
    let moments = at_every_access(|| {
        let (mut w, mut r) = leak(Handover::<_, Control, Angle, 3>::new(Triple(1))).split();
        w.write(Triple(2));
        (Box::new(move || assert!([Triple(2), Triple(3)].contains(&r.read()))), Box::new(move || w.write(Triple(3))))
    });
    assert!(moments >= 3);
}

#[test]
fn handover_gives_the_last_value_written() {
    let mut h = Handover::<_, Control, Angle, 3>::new(Triple(1));
    let (mut w, mut r) = h.split();
    assert_eq!(r.read(), Triple(1));
    for i in 2..6 {
        w.write(Triple(i));
        assert_eq!(r.read(), Triple(i));
    }
}

/// The numbers popped so far, which must count up from 1.
type Seen = Rc<RefCell<Vec<u32>>>;

/// A queue holding event 1; one end pushes 2 and 3, the other takes all there is.
fn queue_ends() -> (Seen, impl FnMut() + 'static, impl FnMut() + 'static) {
    let (mut w, mut r) = leak(Queue::<Triple, Edge, Angle, 3, 4>::new()).split();
    w.push(Triple(1));
    let seen = Seen::default();
    let all = seen.clone();
    (all, move || { w.push(Triple(2)); w.push(Triple(3)); }, move || while let Some(t) = r.pop() { seen.borrow_mut().push(t.0) })
}

#[test]
fn queue_keeps_order_when_the_producer_interrupts() {
    let moments = at_every_access(|| {
        let (seen, produce, mut consume) = queue_ends();
        (Box::new(produce), Box::new(move || {
            consume();
            // what came after the last look is there for the next one
            consume();
            assert!([&[1][..], &[1, 2, 3]].contains(&&seen.borrow()[..]), "{seen:?}");
        }))
    });
    assert!(moments >= 6);
}

#[test]
fn queue_keeps_order_when_the_consumer_interrupts() {
    let moments = at_every_access(|| {
        let (seen, mut produce, consume) = queue_ends();
        (Box::new(consume), Box::new(move || {
            produce();
            let n = seen.borrow().len() as u32;
            assert_eq!(*seen.borrow(), (1..=n).collect::<Vec<_>>());
        }))
    });
    assert!(moments >= 6);
}

#[test]
fn queue_counts_what_does_not_fit_and_keeps_the_rest() {
    let mut q = Queue::<u32, Edge, Angle, 1, 4>::new();
    let (mut w, mut r) = q.split();
    for i in 0..6 { w.push(i); }
    assert_eq!(r.lost(), 2);
    assert_eq!(std::iter::from_fn(|| r.pop()).collect::<Vec<_>>(), [0, 1, 2, 3]);
    w.push(9);
    assert_eq!(r.pop(), Some(9));
}
