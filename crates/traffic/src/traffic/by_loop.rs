//! For tests: the orders of a route placed the plain way, with one search for each
//! group and all groups again once one is turned round. Every placement in every
//! test is compared with it. Also counts of what the placements came to.

use std::cell::RefCell;

use super::horizon::{Fixed, Stop, closing};
use super::{Blocked, Traffic, allowed, cannot_happen, reroute, reversed};
use crate::graph::{Before, OrderGraph, Refused};
use crate::groups::Route;

/// How often each kind of thing came up in the placements of one thread.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Counts {
    /// Routes, or parts of routes, refused for a group that can go neither way.
    pub refused_at_once: usize,
    /// Placed with no group turned round, with one, and with two or more.
    pub placed: [usize; 3],
    /// Refused for a group that would close a cycle and may not be turned round:
    /// the first to be turned, or one after others.
    pub refused_turning_first: usize,
    pub refused_turning_later: usize,
    /// The orders that put the new robot first close a cycle.
    pub ahead_closes: usize,
    /// Parts shorter than the route that were tried.
    pub shorter_parts: usize,
    /// Groups with some conflicts ordered and some not.
    pub partly_ordered: usize,
    /// Of the placements that came to ordering: beside a robot whose route is only
    /// the node it stands on, of such a robot, with a robot waiting for the end of a
    /// route, and of a robot that others wait for already.
    pub beside_standing: usize,
    pub of_standing: usize,
    pub waiting_for_ever: usize,
    pub awaited: usize,
    /// Longer parts under a horizon: ordered with no group turned round and with
    /// some; refused for fixed orders that close a cycle, and for a group that
    /// would close one and may not be turned round.
    pub further: [usize; 2],
    pub further_fixed_closes: usize,
    pub further_refused_turning: usize,
    /// Comparisons of two routes that began after the first piece of the other one,
    /// and the pieces of it skipped by such comparisons.
    pub comparisons_shortened: usize,
    pub pieces_skipped: usize,
}

thread_local! {
    static COUNTS: RefCell<Counts> = RefCell::default();
}

pub(crate) fn count(note: impl FnOnce(&mut Counts)) {
    COUNTS.with_borrow_mut(note);
}

/// The counts of this thread since the last call.
pub(crate) fn take_counts() -> Counts {
    COUNTS.take()
}

/// What `run` places is compared as ever, but not counted.
pub(crate) fn uncounted<T>(run: impl FnOnce() -> T) -> T {
    let counts = take_counts();
    let result = run();
    COUNTS.set(counts);
    result
}

/// A group of the new route: only one without any order may have it wait. (What
/// lets one search judge all groups where it waits.)
pub(super) fn check_group(graph: &OrderGraph, they_first: &[Before], new_first: &[Before]) {
    let ordered = they_first
        .iter()
        .zip(new_first)
        .filter(|&(a, b)| graph.is_ordered(a) || graph.is_ordered(b))
        .count();
    if ordered > 0 && ordered < they_first.len() {
        count(|c| c.partly_ordered += 1);
        assert!(
            !allowed(graph, they_first),
            "a partly ordered group could have the new robot wait: {they_first:?}"
        );
    }
}

/// What the plain way makes of a placement.
pub(super) fn expected(
    traffic: &Traffic,
    graph: &OrderGraph,
    new: usize,
    route: &Route,
    ahead: &[Before],
    after: &[Vec<Before>],
) -> Result<OrderGraph, Blocked> {
    let (result, turned) = plain(graph, route, ahead.to_vec(), after.to_vec());
    let alone = |r: &Route| r.pieces().len() == 1;
    let routes = &traffic.watched.routes;
    let others = || routes.iter().enumerate();
    let beside = others().any(|(other, r)| other != new && alone(r));
    let of_standing = routes.get(new).is_some_and(alone);
    let for_ever = (0..=routes.len()).any(|r| !graph.waits_for_ever(r).is_empty());
    let awaited = graph.orders().iter().any(|o| o.first.robot == new);
    count(|c| {
        match &result {
            Ok(_) => c.placed[turned.min(2)] += 1,
            Err(blocked) if blocked.first.is_none() => c.ahead_closes += 1,
            Err(_) if turned == 0 => c.refused_turning_first += 1,
            Err(_) => c.refused_turning_later += 1,
        }
        c.beside_standing += usize::from(beside);
        c.of_standing += usize::from(of_standing);
        c.waiting_for_ever += usize::from(for_ever);
        c.awaited += usize::from(awaited);
    });
    result
}

/// The same graph, or the same refusal.
pub(super) fn compare(
    result: &Result<OrderGraph, Blocked>,
    expected: &Result<OrderGraph, Blocked>,
) {
    let seen = |r: &Result<OrderGraph, Blocked>| match r {
        Ok(graph) => Ok(format!("{graph:?}")),
        Err(b) => Err((b.why.clone(), b.first, b.by.clone())),
    };
    assert_eq!(seen(result), seen(expected));
}

/// What the plain way makes of a longer part under a horizon
/// ([`super::horizon`]): the fixed orders one group after the other, then a search
/// for each group where the new robot waits, and all of them again once one is
/// turned round.
pub(super) fn expected_further(
    graph: &OrderGraph,
    new: usize,
    old: usize,
    fixed: &[Fixed],
    after: &[Vec<Before>],
) -> Result<OrderGraph, Stop> {
    let mut start = graph.clone();
    for (orders, first_new) in fixed {
        if let Err(refused) = start.order(orders) {
            count(|c| c.further_fixed_closes += 1);
            return Err(closing(refused, new, old, *first_new));
        }
    }
    let mut ahead: Vec<Before> = Vec::new();
    let mut after = after.to_vec();
    let mut turned = 0;
    // the order that closed the cycle for which the last group was turned
    let mut last: Option<Before> = None;
    loop {
        let mut trial = start.clone();
        if trial.order(&ahead).is_err() {
            return Err(refusal(last));
        }
        let closing = after
            .iter()
            .enumerate()
            .find_map(|(i, group)| trial.order(group).err().map(|why| (i, why)));
        let Some((i, why)) = closing else {
            count(|c| c.further[turned.min(1)] += 1);
            return Ok(trial);
        };
        let Refused::Cycle(order) = why else {
            return Err(Stop::default());
        };
        let new_first = reversed(&after.remove(i));
        if !allowed(&start, &new_first) {
            return Err(refusal(Some(order)));
        }
        last = Some(order);
        ahead.extend(new_first);
        turned += 1;
    }
}

/// The refusal for a group that closes a cycle and cannot be turned round.
fn refusal(order: Option<Before>) -> Stop {
    count(|c| c.further_refused_turning += 1);
    Stop {
        first: order.map(|o| o.then.piece),
        by: order.map(|o| o.first.robot).into_iter().collect(),
    }
}

/// The same graph, or the same refusal.
pub(super) fn compare_further(
    result: &Result<OrderGraph, Stop>,
    expected: &Result<OrderGraph, Stop>,
) {
    let seen = |r: &Result<OrderGraph, Stop>| match r {
        Ok(graph) => Ok(format!("{graph:?}")),
        Err(s) => Err((s.first, s.by.clone())),
    };
    assert_eq!(seen(result), seen(expected));
}

/// The orders as [`super::ordered`] gives them, and how many groups were turned
/// round on the way.
fn plain(
    graph: &OrderGraph,
    route: &Route,
    mut ahead: Vec<Before>,
    mut after: Vec<Vec<Before>>,
) -> (Result<OrderGraph, Blocked>, usize) {
    let mut turned = 0;
    // Where waiting closes a cycle, the new robot has to go first, if it may.
    // That adds orders ahead of it, so all groups are tried again.
    loop {
        let mut trial = graph.clone();
        if trial.order(&ahead).is_err() {
            return (Err(cannot_happen(route)), turned);
        }
        let closing = after
            .iter()
            .enumerate()
            .find_map(|(i, group)| trial.order(group).err().map(|why| (i, why)));
        let Some((i, why)) = closing else {
            return (Ok(trial), turned);
        };
        let new_first = reversed(&after.remove(i));
        if !allowed(graph, &new_first) {
            let Refused::Cycle(order) = why else {
                return (Err(cannot_happen(route)), turned);
            };
            let blocked = Blocked {
                why: reroute(route, [order.then.piece]),
                first: Some(order.then.piece),
                by: [order.first.robot].into(),
            };
            return (Err(blocked), turned);
        }
        ahead.extend(new_first);
        turned += 1;
    }
}
