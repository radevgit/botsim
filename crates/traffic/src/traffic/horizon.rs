//! The claim horizon: how far ahead the part taken of a route reaches.
//!
//! Without a horizon a route is taken as far as it can be ordered, mostly whole.
//! With one ([`Claims::horizon`], H nodes) robots depend on those near them:
//!
//! - **A part ends at most H nodes beyond the last released node**, both where a
//!   route is placed (`add`, `change`, `new_order`) and where more of it is taken.
//! - **Taking more keeps the places the robot holds** in the passing order: the part
//!   taken and its orders stay, and only the conflicts without an order get one.
//!   (Without a horizon all that is not released is ordered anew.)
//!   - A group of conflicts without any order is placed as for a new route: the
//!     robot waits, unless it cannot or waiting would close a cycle.
//!   - A group in which some conflicts have an order is one run (D5): the others
//!     get the same direction, or the part is not taken that far. Nor is it where
//!     the new pieces join runs of opposite orders.
//!   - Where a part cannot be taken so far, shorter ones are tried as for a new
//!     route, but only longer ones than what is taken.
//! - **Whole stretches** ([`Claims::whole_stretches`], only with a horizon): no part
//!   is made to end inside a two-way single-lane stretch
//!   ([`Spots::inside_stretch`](crate::Spots::inside_stretch)) unless the route ends
//!   there. It goes on to the way out, beyond H, or ends before the way in. (A robot
//!   that is released to a node inside, or is cut short there, stays as it is.)
//!
//! A changed route is another matter than taking more: what is not released is
//! removed and ordered anew, as without a horizon.
//!
//! **What this changes in the guarantees.** No collision, as without a horizon: a
//! node is released only as the order allows, and a part has an order for each of
//! its conflicts with the other parts before any of it is released (robots that
//! stand in conflicting places already are the exception, as ever). The order stays
//! free of cycles, but covers only the parts: more robots wait at the ends of their
//! parts, and the module sees less far ahead what could make them wait for good.
//!
//! **Skipping failed attempts** ([`crate::retry`]). An attempt to take more under a
//! horizon reads its own route, part, orders and position, of the others the passes
//! it looks at, and what the searches for cycles go along. How far it tries to get
//! depends on its robot's last released node, which makes it be made again. While
//! the horizon reaches no further than the part there is no attempt at all.
//!
//! **One search for the groups in which the robot waits** ([`crate::graph`]): only
//! groups without any order are among them, and that argument asks nothing of the
//! graph. Unlike for a new route, orders that put the robot first can close a cycle
//! here, over the orders it keeps.

use std::collections::BTreeSet;
use std::num::NonZeroUsize;

use super::{Traffic, allowed, reversed};
use crate::graph::{Before, OrderGraph, Pass, Refused};
use crate::groups::{Against, Route};
use crate::retry::Failed;

/// How far ahead routes are taken (the module text of `horizon.rs`). The default is
/// no limit.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Claims {
    /// A part of a route ends at most this many nodes beyond the last node released
    /// to its robot; `None`: no limit.
    pub horizon: Option<NonZeroUsize>,
    /// With a horizon: no part ends inside a two-way single-lane stretch. Without
    /// one it does nothing.
    pub whole_stretches: bool,
}

/// Why a longer part is not taken.
#[derive(Debug, Default)]
pub(super) struct Stop {
    /// The first piece of the part that is to blame, if one can be named.
    pub(super) first: Option<usize>,
    /// The robots that keep it from being taken.
    pub(super) by: BTreeSet<usize>,
}

/// Orders that a longer part cannot have the other way round, with the first new
/// piece of their group.
pub(super) type Fixed = (Vec<Before>, Option<usize>);

impl Traffic {
    /// How far ahead routes are taken from now on; to be said before the first robot
    /// is added. Without this call there is no limit.
    pub fn set_claims(&mut self, claims: Claims) {
        if self.claims != claims {
            self.claims = claims;
            self.changed();
        }
    }

    /// May a part of this route be made to end on node `node`?
    fn may_end_on(&self, route: &Route, node: usize) -> bool {
        if self.claims.horizon.is_none() || !self.claims.whole_stretches {
            return true;
        }
        node >= route.pieces().len() / 2
            || !route
                .pieces()
                .get(2 * node)
                .is_some_and(|piece| self.spots.inside_stretch(piece))
    }

    /// Where the longest part of the route ends that is tried for a robot released
    /// up to node `released`: where the route does without a horizon.
    pub(super) fn part_end(&self, route: &Route, released: usize) -> usize {
        let whole = route.pieces().len() / 2;
        let Some(horizon) = self.claims.horizon else {
            return whole;
        };
        let mut end = whole.min(released.saturating_add(horizon.get()));
        // (a part may always end where the route does)
        while !self.may_end_on(route, end) {
            end += 1;
        }
        end
    }

    /// Where a shorter part to try instead ends: the last node up to `node`, beyond
    /// node `floor`, on which a part may end.
    pub(super) fn shorter_end(&self, route: &Route, node: usize, floor: usize) -> Option<usize> {
        (floor + 1..=node)
            .rev()
            .find(|&end| self.may_end_on(route, end))
    }

    /// Does the horizon reach further than the part taken of the route the robot
    /// wants?
    pub(super) fn may_extend(&self, robot: usize) -> bool {
        let (Some(whole), Some(end), Some(released)) = (
            self.watched.wanted.get(&robot),
            self.route_end(robot),
            self.watched.graph.released(robot),
        ) else {
            return false;
        };
        self.part_end(whole, released) > end
    }

    /// The attempt to take more under a horizon: the route the robot wants as far as
    /// the horizon says, else ever shorter, but further than what is taken. `true`
    /// if it got further; else nothing changes but what
    /// [`refused_by`](Traffic::refused_by) says. Notes in `failed` the passes of
    /// others it looks at.
    pub(super) fn try_extend(&mut self, robot: usize, failed: &mut Failed) -> bool {
        let Some(whole) = self.watched.wanted.get(&robot).cloned() else {
            return false;
        };
        let (Some(end), Some(released)) =
            (self.route_end(robot), self.watched.graph.released(robot))
        else {
            return false;
        };
        let mut target = self.part_end(&whole, released);
        // who keeps the shortest part that failed from being taken
        let mut by = BTreeSet::new();
        while target > end {
            let mut part = whole.clone();
            part.cut(target);
            let mut graph = self.watched.graph.clone();
            graph.lengthen(robot, target);
            let stop = match self.extension(graph, robot, end, &part, failed) {
                Ok(graph) => {
                    self.take(graph, robot, whole, part, by.into_iter().collect());
                    return true;
                }
                Err(stop) => stop,
            };
            by = stop.by;
            // the node before the first piece that is to blame; each time an
            // earlier one, as that piece is on the part tried
            let node = stop.first.map(|piece| piece.saturating_sub(1) / 2);
            match node.and_then(|node| self.shorter_end(&whole, node, end)) {
                Some(node) => target = node,
                None => break,
            }
        }
        self.watched
            .note_refused_by(robot, by.into_iter().collect());
        false
    }

    /// Order the conflicts of `route` that have no order: a longer part for robot
    /// `new`, whose part ended at node `end` and keeps its orders. `graph` knows the
    /// new length. The result is that graph with the orders. Notes in `failed` the
    /// passes of others it looks at.
    fn extension(
        &self,
        graph: OrderGraph,
        new: usize,
        end: usize,
        route: &Route,
        failed: &mut Failed,
    ) -> Result<OrderGraph, Stop> {
        // the names of a route that is wanted are known
        let Ok(mut against) = Against::new(&self.spots, route, graph.first_open_piece(new)) else {
            return Err(Stop::default());
        };
        // the last piece of the part taken so far: those after it are new
        let old = 2 * end;
        // by group: the orders that go on as its run is ordered already, those that
        // put the new robot first where it cannot wait, and those where it waits
        let mut kept: Vec<Fixed> = Vec::new();
        let mut ahead: Vec<Fixed> = Vec::new();
        let mut after: Vec<Vec<Before>> = Vec::new();
        // the pieces of the new route to blame, and who keeps it from being taken:
        // nobody while all is well
        let mut blocked = BTreeSet::new();
        let mut by = BTreeSet::new();
        let near = self
            .watched
            .routes
            .near(&self.spots, route, graph.first_open_piece(new));
        for other in near.unwrap_or_default() {
            let Some(theirs) = self.watched.routes.get(other) else {
                continue;
            };
            if other == new {
                continue;
            }
            let theirs_pass = |piece| Pass {
                robot: other,
                piece,
            };
            let new_pass = |piece| Pass { robot: new, piece };
            let Ok(found) = against.groups_where(theirs, graph.first_open_piece(other), |q, p| {
                !graph.has_left(theirs_pass(q)) && !graph.has_left(new_pass(p))
            }) else {
                return Err(Stop::default());
            };
            for &(q, _) in found.iter().flatten() {
                failed.looks_at(theirs_pass(q), &graph);
            }
            for group in found {
                let they_first: Vec<Before> = group
                    .iter()
                    .map(|&(q, p)| Before {
                        first: theirs_pass(q),
                        then: new_pass(p),
                    })
                    .collect();
                let new_first = reversed(&they_first);
                // which conflicts have no order, and which ways the others have
                let mut open = Vec::new();
                let (mut they_go, mut new_goes) = (false, false);
                for (i, (a, b)) in they_first.iter().zip(&new_first).enumerate() {
                    let (a, b) = (graph.is_ordered(a), graph.is_ordered(b));
                    they_go |= a;
                    new_goes |= b;
                    if !a && !b {
                        open.push(i);
                    }
                }
                if open.is_empty() {
                    continue;
                }
                let new_pieces = || group.iter().map(|&(_, p)| p).filter(|&p| p > old);
                let first_new = new_pieces().min();
                if they_go && new_goes {
                    // runs of opposite orders must not be joined: end before the
                    // last piece that joins them
                    blocked.extend(new_pieces().max());
                    by.insert(other);
                } else if they_go || new_goes {
                    let way = if they_go { &they_first } else { &new_first };
                    let rest: Vec<Before> =
                        open.iter().filter_map(|&i| way.get(i).copied()).collect();
                    if allowed(&graph, &rest) {
                        kept.push((rest, first_new));
                    } else {
                        let bad: Vec<usize> = rest
                            .iter()
                            .filter(|&&o| graph.allows(o).is_err())
                            .map(|o| if they_go { o.then } else { o.first }.piece)
                            .filter(|&p| p > old)
                            .collect();
                        if bad.is_empty() {
                            blocked.extend(first_new);
                        }
                        blocked.extend(bad);
                        by.insert(other);
                    }
                } else if allowed(&graph, &they_first) {
                    after.push(they_first);
                } else if allowed(&graph, &new_first) {
                    ahead.push((new_first, first_new));
                } else {
                    by.insert(other);
                    // as for a new route: the pieces the others end on, if there
                    // are any, else all that is new of the group
                    let ends: Vec<usize> = they_first
                        .iter()
                        .filter(|&&o| graph.allows(o).is_err() && o.then.piece > old)
                        .map(|o| o.then.piece)
                        .collect();
                    if ends.is_empty() {
                        blocked.extend(new_pieces());
                    } else {
                        blocked.extend(ends);
                    }
                }
            }
        }
        if !by.is_empty() {
            return Err(Stop {
                first: blocked.first().copied(),
                by,
            });
        }
        kept.append(&mut ahead);
        #[cfg(test)]
        let expected = super::by_loop::expected_further(&graph, new, old, &kept, &after);
        let result = ordered_further(graph, new, old, kept, after);
        #[cfg(test)]
        super::by_loop::compare_further(&result, &expected);
        result
    }
}

/// `graph` with a longer part of the route of robot `new` ordered, which was taken
/// up to piece `old`. The orders in `fixed` are taken as they are. In each group of
/// `after`, whose orders all make the robot wait and are allowed, it waits unless
/// that closes a cycle; then it goes first there, if it may.
fn ordered_further(
    mut graph: OrderGraph,
    new: usize,
    old: usize,
    fixed: Vec<Fixed>,
    mut after: Vec<Vec<Before>>,
) -> Result<OrderGraph, Stop> {
    for (orders, first_new) in fixed {
        if let Err(refused) = graph.order(&orders) {
            return Err(closing(refused, new, old, first_new));
        }
    }
    // Where waiting closes a cycle, the new robot has to go first. That adds
    // orders ahead of it, so all groups still waiting are judged again.
    while let Err((i, order)) = graph.order_unless_closing(&after) {
        let new_first = reversed(&after.remove(i));
        if !allowed(&graph, &new_first) || graph.order(&new_first).is_err() {
            return Err(Stop {
                first: Some(order.then.piece),
                by: BTreeSet::from([order.first.robot]),
            });
        }
    }
    Ok(graph)
}

/// The refusal where fixed orders close a cycle: blamed is the new robot's new piece
/// of the order that closes it, else the first new piece of its group.
pub(super) fn closing(refused: Refused, new: usize, old: usize, first_new: Option<usize>) -> Stop {
    // (they are all allowed, so nothing else can refuse them)
    let Refused::Cycle(order) = refused else {
        return Stop::default();
    };
    let (mine, theirs) = if order.first.robot == new {
        (order.first, order.then)
    } else {
        (order.then, order.first)
    };
    Stop {
        first: Some(mine.piece).filter(|&p| p > old).or(first_new),
        by: BTreeSet::from([theirs.robot]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spots::Spots;
    use crate::testing::{SMALL, empty_map, layout, node, route, route_of};
    use crate::traffic::{NotAdded, Reroute};

    /// The module over a layout that has what these routes use, with this horizon.
    fn traffic(routes: &[&[&str]], horizon: usize, whole_stretches: bool) -> Traffic {
        let spots = Spots::new(&layout(routes), &empty_map()).expect("setup");
        let mut traffic = Traffic::new(spots);
        traffic.set_claims(Claims {
            horizon: NonZeroUsize::new(horizon),
            whole_stretches,
        });
        traffic
    }

    /// Does robot `first` pass piece `p` before robot `then` passes piece `q`?
    fn before(t: &Traffic, first: usize, p: usize, then: usize, q: usize) -> bool {
        t.graph().is_ordered(&Before {
            first: Pass {
                robot: first,
                piece: p,
            },
            then: Pass {
                robot: then,
                piece: q,
            },
        })
    }

    /// Release the robot its next node, taking more first if the horizon says so.
    fn one_more(t: &mut Traffic, robot: usize) -> usize {
        let next = t.graph().released(robot).expect("a robot") + 1;
        t.release(robot, next).expect("a robot").through
    }

    const LINE: [&str; 7] = ["A", "B", "C", "D", "E", "F", "G"];

    #[test]
    fn a_part_ends_at_most_the_horizon_beyond_what_is_released() {
        let mut t = traffic(&[&LINE], 2, false);
        assert_eq!(t.add(route(&LINE[..5])), Ok(0));
        assert_eq!(t.route_end(0), Some(2));
        // nothing more to take while nothing more is released
        assert_eq!(one_more(&mut t, 0), 1);
        assert_eq!(t.route_end(0), Some(2));
        assert_eq!(one_more(&mut t, 0), 2);
        assert_eq!(t.route_end(0), Some(3));
        // a release stops at the end of the part, which was taken at its start
        assert_eq!(t.release(0, 9).expect("a robot").through, 4);
        assert_eq!(t.route_end(0), Some(4));
        // another way on: what is not released goes, the new rest is cut again
        assert_eq!(t.change(0, route(&LINE)), Ok(()));
        assert_eq!(t.route_end(0), Some(6));
        // the same where less is released, and for a new order
        let back = ["G", "F", "E", "D", "C"];
        let mut t = traffic(&[&LINE, &back], 2, false);
        assert_eq!(t.add(route(&LINE)), Ok(0));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.change(0, route(&LINE)), Ok(()));
        assert_eq!(t.route_end(0), Some(4));
        while one_more(&mut t, 0) < 6 {}
        assert_eq!(t.progress(0, 6, 6), Ok(()));
        assert_eq!(t.new_order(0, route(&back)), Ok(()));
        assert_eq!(t.route_end(0), Some(2));
    }

    #[test]
    fn without_a_horizon_a_route_is_taken_whole() {
        let mut t = traffic(&[&LINE], 0, true);
        assert_eq!(t.add(route(&LINE)), Ok(0));
        assert_eq!(t.route_end(0), Some(6));
    }

    #[test]
    fn taking_more_keeps_the_places_held() {
        // robot 1 waits for robot 0 at X, which both have in their parts
        let (a, b) = (["S", "T", "X", "W", "Y"], ["U", "X", "V"]);
        let mut t = traffic(&[&a, &b], 3, false);
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.route_end(0), Some(3));
        assert!(before(&t, 0, 4, 1, 2));
        assert_eq!(one_more(&mut t, 0), 1);
        // robot 0 takes Y while X is not released to it: it stays first there
        assert_eq!(t.release(0, 1).expect("a robot").through, 1);
        assert_eq!(t.route_end(0), Some(4));
        assert!(before(&t, 0, 4, 1, 2));
        assert!(!before(&t, 1, 2, 0, 4));
        assert_eq!(t.blockers(1), [0]);
    }

    #[test]
    fn the_rest_of_a_run_follows_the_order_there_is() {
        // both drive A - B - C, robot 1 behind robot 0
        let (a, b) = (["T", "A", "B", "C", "V"], ["P", "Q", "A", "B", "C"]);
        let mut t = traffic(&[&a, &b], 3, false);
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!((t.route_end(0), t.route_end(1)), (Some(3), Some(3)));
        assert!(before(&t, 0, 4, 1, 6));
        // robot 0 ends on C: robot 1, behind it, cannot take it yet; nor is it
        // given A, which robot 0 has not left
        assert_eq!(one_more(&mut t, 1), 1);
        assert_eq!(one_more(&mut t, 1), 1);
        assert_eq!(t.route_end(1), Some(3));
        assert_eq!(t.refused_by(1), [0]);
        // once robot 0 takes more, robot 1 takes C behind it
        assert_eq!(one_more(&mut t, 0), 1);
        assert_eq!(one_more(&mut t, 0), 2);
        assert_eq!(t.route_end(0), Some(4));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.release(1, 2).expect("a robot").through, 2);
        assert_eq!(t.route_end(1), Some(4));
        assert!(before(&t, 0, 6, 1, 8));
        assert!(t.refused_by(1).is_empty());
    }

    /// A two-way line S - A - B - E - F, and G beside E: A and B are inside a
    /// stretch, E is a crossing.
    const THERE: [&str; 5] = ["S", "A", "B", "E", "F"];
    const WAY_BACK: [&str; 5] = ["F", "E", "B", "A", "S"];
    const SIDE: [&str; 3] = ["G", "E", "G"];

    #[test]
    fn a_whole_stretch_is_taken_or_none_of_it() {
        let layout: [&[&str]; 3] = [&THERE, &WAY_BACK, &SIDE];
        for (whole, end) in [(false, 1), (true, 3)] {
            let mut t = traffic(&layout, 1, whole);
            assert_eq!(t.add(route(&THERE)), Ok(0));
            assert_eq!(t.route_end(0), Some(end), "whole stretches: {whole}");
        }
        // a route may end inside
        let mut t = traffic(&layout, 1, true);
        assert_eq!(t.add(route(&THERE[..3])), Ok(0));
        assert_eq!(t.route_end(0), Some(2));
    }

    #[test]
    fn a_stretch_whose_way_out_is_taken_is_not_entered() {
        let layout: [&[&str]; 3] = [&THERE, &WAY_BACK, &SIDE];
        for whole in [false, true] {
            let mut t = traffic(&layout, 1, whole);
            // (the names of the pieces get their numbers from the layout)
            let stands = route_of(SMALL, &["E"], &[]).expect("route");
            assert_eq!(t.add(stands), Ok(0));
            let added = t.add(route(&THERE));
            if whole {
                let why = Box::new(NotAdded::Reroute(Reroute {
                    avoid: vec![node("E")],
                }));
                let standing = NotAdded::Standing {
                    robot: 1,
                    why,
                    released_there: Vec::new(),
                };
                assert_eq!(added, Err(standing));
                assert_eq!(t.route_end(1), Some(0));
                // and not later either
                assert_eq!(one_more(&mut t, 1), 0);
                assert_eq!(t.route_end(1), Some(0));
            } else {
                assert_eq!(added, Ok(1));
                // it waits inside the stretch, on A
                assert_eq!(t.route_end(1), Some(1));
                assert!(t.spots.inside_stretch(&node("A")));
            }
        }
    }
}
