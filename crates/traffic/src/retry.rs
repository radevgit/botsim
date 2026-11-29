//! When a failed attempt is made again: one to take more of a robot's route, or to
//! give a robot its next node. **It is skipped while it must fail the same way.**
//!
//! What such an attempt reads:
//!
//! - of its own robot: its routes, how far it is and the orders about its pieces;
//! - of each other robot whose pieces it looks at (they conflict with the route the
//!   robot wants, or hold the robot back): that robot's route and how far it is;
//! - the orders that a search for cycles goes along, which may be anybody's.
//!
//! So it is made again once
//!
//! 1. a route or an order has changed anywhere, other than by the removal of orders
//!    that are met; or
//! 2. one of those robots, its own among them, has reached a node by which it
//!    leaves a piece the attempt looked at, or has been released such a piece.
//!
//! Until then it would read what it read before. A failed attempt leaves nothing
//! behind but which robots kept the route from being taken, which only an attempt
//! of this robot or a change of the first kind writes, and nothing counts how often
//! or how long a robot has been refused. So skipping it comes to the same as making
//! it.
//!
//! **Why other progress does not matter**, releases of other robots among it. It
//! adds no order; at most orders become met, to be removed later. A met order waits
//! for an arrival that has happened. A search for cycles starts at releases still to
//! come and follows what comes after them, and what comes after something still to
//! come is itself still to come, as a robot is released a piece only after those
//! ordered before it there have left. So no search comes to a met order.
//!
//! A report could say otherwise: that a node is released to a robot while an order
//! about it is not met. The module's own releases never do that. After such a
//! report every progress counts as a change.

use std::collections::BTreeMap;

use crate::graph::{OrderGraph, Pass, nodes_of};

/// The first node whose arrival, and the first whose release, would change what an
/// attempt has seen of a robot.
#[derive(Debug, Clone, Copy, Hash)]
struct Until {
    reached: usize,
    released: usize,
}

const NEVER: Until = Until {
    reached: usize::MAX,
    released: usize::MAX,
};

/// A failed attempt: what has to happen before it is made again.
#[derive(Debug, Clone, Default, Hash)]
pub(crate) struct Failed {
    /// The count of changes at the attempt.
    changes: u64,
    /// By robot the attempt has looked at.
    until: BTreeMap<usize, Until>,
}

impl Failed {
    /// An attempt of `robot`, made now: it is made again, at the latest, once the
    /// robot reaches a further node or is released one.
    pub(crate) fn new(robot: usize, changes: u64, graph: &OrderGraph) -> Failed {
        let own = graph.position(robot).map(|(reached, released)| {
            let next = Until {
                reached: reached + 1,
                released: released + 1,
            };
            (robot, next)
        });
        Failed {
            changes,
            until: own.into_iter().collect(),
        }
    }

    /// The attempt looks at this pass, which is not over; `graph` says how far its
    /// robot is.
    pub(crate) fn looks_at(&mut self, pass: Pass, graph: &OrderGraph) {
        let Some((_, released)) = graph.position(pass.robot) else {
            return;
        };
        let (left_at, given_with) = nodes_of(pass.piece);
        let until = self.until.entry(pass.robot).or_insert(NEVER);
        until.reached = until.reached.min(left_at);
        if given_with > released {
            until.released = until.released.min(given_with);
        }
    }

    /// Must the attempt still fail, with this count of changes and the robots as far
    /// as `graph` says?
    pub(crate) fn stands(&self, changes: u64, graph: &OrderGraph) -> bool {
        self.changes == changes
            && self.until.iter().all(|(&robot, until)| {
                graph.position(robot).is_some_and(|(reached, released)| {
                    reached < until.reached && released < until.released
                })
            })
    }
}
