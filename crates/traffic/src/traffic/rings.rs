//! The ring query: what it reads, how it finds its answer, and the answer kept.
//!
//! The query is asked far more often than what it reads changes, so its answer is
//! **kept until something it reads changes**. Two things make it hard to miss a
//! change:
//!
//! - **All it reads of the module's state is one struct, [`Read`]**, and the answer
//!   is found from that alone (and the spots, which are fixed when the module is
//!   made). It cannot come to read anything else without that being moved in.
//! - **[`Watched`] gives that struct out to be read, and to be written only by
//!   methods that drop the answer**: [`change`](Watched::change) always; the four
//!   others only if what they write differs after them. Code elsewhere cannot write
//!   to it in any other way.
//!
//! What is kept follows from [`Read`], so the module's checksum leaves it out.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Deref;
use std::sync::OnceLock;

use super::routes::Routes;
use crate::graph::{BadProgress, OrderGraph};
use crate::groups::Route;
use crate::spots::{Piece, Spots};

/// The answer of the ring query
/// ([`Traffic::waiting_on_rings`](super::Traffic::waiting_on_rings)).
pub(super) type Rings = BTreeMap<usize, BTreeSet<usize>>;

/// All the ring query reads of the module's state.
#[derive(Debug, Clone, Default)]
pub(super) struct Read {
    pub(super) graph: OrderGraph,
    /// By robot number.
    pub(super) routes: Routes,
    /// The robots that kept a robot's last route from being taken whole.
    pub(super) refused_by: BTreeMap<usize, Vec<usize>>,
    /// The whole route of each robot of which only a part, or nothing beyond what
    /// it holds, is taken.
    pub(super) wanted: BTreeMap<usize, Route>,
}

/// [`Read`] and the answer kept of it. To read it, use it as the [`Read`] it is.
#[derive(Debug, Clone, Default)]
pub(super) struct Watched {
    read: Read,
    /// Set by the first query after a change.
    rings: OnceLock<Rings>,
}

impl Deref for Watched {
    type Target = Read;

    fn deref(&self) -> &Read {
        &self.read
    }
}

impl Watched {
    /// To change what the query reads: the answer is found anew after it.
    pub(super) fn change(&mut self) -> &mut Read {
        self.rings.take();
        &mut self.read
    }

    /// See [`OrderGraph::progress`]. The answer is dropped only if the robot is
    /// elsewhere after it: most reports say what the one before said.
    pub(super) fn progress(
        &mut self,
        robot: usize,
        reached: usize,
        released: usize,
    ) -> Result<(), BadProgress> {
        let before = self.read.graph.position(robot);
        let taken = self.read.graph.progress(robot, reached, released);
        if self.read.graph.position(robot) != before {
            self.rings.take();
        }
        taken
    }

    /// See [`OrderGraph::release_next`]. The answer is dropped only if a node was
    /// given: a robot at the end of its part asks for one in vain again and again.
    pub(super) fn release_next(&mut self, robot: usize) -> bool {
        let given = self.read.graph.release_next(robot);
        if given {
            self.rings.take();
        }
        given
    }

    /// See [`OrderGraph::remove_passed`]. The answer is dropped only if an order
    /// was removed.
    pub(super) fn remove_passed(&mut self) -> bool {
        let removed = self.read.graph.remove_passed();
        if removed {
            self.rings.take();
        }
        removed
    }

    /// The robots in `by`, none or lowest number first, kept the robot's last route
    /// from being taken whole. The answer is dropped only if that was not so
    /// before: a failed attempt mostly names the same robots again.
    pub(super) fn note_refused_by(&mut self, robot: usize, by: Vec<usize>) {
        let by = (!by.is_empty()).then_some(by);
        if self.read.refused_by.get(&robot) == by.as_ref() {
            return;
        }
        let refused_by = &mut self.change().refused_by;
        match by {
            Some(by) => refused_by.insert(robot, by),
            None => refused_by.remove(&robot),
        };
    }

    /// The answer of the query: the one kept, else found now. `spots` are the
    /// module's.
    pub(super) fn rings(&self, spots: &Spots) -> &Rings {
        #[cfg(test)]
        let kept = self.rings.get().is_some();
        let rings = self.rings.get_or_init(|| self.read.rings(spots));
        // in tests every answer is checked against one found anew, another way
        #[cfg(test)]
        {
            assert_eq!(*rings, self.read.rings_by_names(), "kept: {kept}");
            SERVED_KEPT.set(SERVED_KEPT.get() + usize::from(kept));
        }
        rings
    }
}

#[cfg(test)]
thread_local! {
    static SERVED_KEPT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// How many queries of this thread got a kept answer since this was asked last.
#[cfg(test)]
pub(crate) fn take_served_kept() -> usize {
    SERVED_KEPT.replace(0)
}

impl Read {
    /// The last node of the part of the robot's route that is taken.
    pub(super) fn route_end(&self, robot: usize) -> Option<usize> {
        self.routes.get(robot).map(|r| r.pieces().len() / 2)
    }

    /// The robots that kept the robot's last route from being taken, or from being
    /// taken further, lowest number first; empty if it was taken whole.
    pub(super) fn refused_by(&self, robot: usize) -> Vec<usize> {
        self.refused_by.get(&robot).cloned().unwrap_or_default()
    }

    /// Does the robot stand at the end of the part taken of its route, and want to
    /// go on?
    pub(super) fn stands_waiting(&self, robot: usize) -> bool {
        self.wanted.contains_key(&robot) && self.graph.at_end(robot)
    }

    /// Where the next node of the route the robot wants is in it, while it stands
    /// so.
    fn next_index(&self, robot: usize) -> Option<usize> {
        if !self.stands_waiting(robot) {
            return None;
        }
        Some(2 * self.route_end(robot)? + 2)
    }

    /// The next node of the route the robot wants, while it stands so.
    pub(super) fn next_node(&self, robot: usize) -> Option<&Piece> {
        let at = self.next_index(robot)?;
        self.wanted.get(&robot)?.pieces().get(at)
    }

    /// The number the spots have for that node.
    fn next_number(&self, spots: &Spots, robot: usize) -> Option<usize> {
        let at = self.next_index(robot)?;
        let numbers = self.wanted.get(&robot)?.piece_numbers(spots)?;
        numbers.get(at).copied()
    }

    /// For a robot that stands waiting so, whom it waits for: the holder of its
    /// next node, given as `holder`, else those who keep the rest from being taken.
    fn waits_for(&self, robot: usize, holder: Option<usize>) -> Vec<usize> {
        match holder {
            Some(holder) => vec![holder],
            None => {
                let mut by = self.refused_by(robot);
                by.retain(|&other| other != robot);
                by
            }
        }
    }

    /// Whom a robot waits for that stands inside the part taken of its route, its
    /// next node held back by the order: those ordered before it there. `None` for
    /// any other robot.
    pub(super) fn waits_inside(&self, robot: usize) -> Option<Vec<usize>> {
        let (reached, released) = self.graph.position(robot)?;
        if reached != released || released >= self.route_end(robot)? {
            return None;
        }
        let mut by = self.blockers(robot);
        by.retain(|&other| other != robot);
        (!by.is_empty()).then_some(by)
    }

    /// See [`Traffic::blockers`](super::Traffic::blockers).
    pub(super) fn blockers(&self, robot: usize) -> Vec<usize> {
        let Some(released) = self.graph.released(robot) else {
            return Vec::new();
        };
        let holding = self.graph.holding_back(robot, released + 1);
        let firsts: BTreeSet<usize> = holding.into_iter().map(|o| o.first.robot).collect();
        firsts.into_iter().collect()
    }

    /// Where in its route the pieces are that are released to the robot and that it
    /// has not left: from the node it has reached, as all before it are left, to the
    /// last one released.
    fn held_range(&self, robot: usize) -> std::ops::RangeInclusive<usize> {
        let (reached, released) = self.graph.position(robot).unwrap_or((0, 0));
        2 * reached..=2 * released
    }

    /// Those pieces, in route order.
    pub(super) fn held(&self, robot: usize) -> impl Iterator<Item = &Piece> {
        let route = self.routes.get(robot);
        self.held_range(robot)
            .filter_map(move |piece| route?.pieces().get(piece))
    }

    /// See [`Traffic::holders`](super::Traffic::holders).
    pub(super) fn holders(&self) -> BTreeMap<&Piece, usize> {
        let mut holders = BTreeMap::new();
        for robot in 0..self.routes.len() {
            for piece in self.held(robot) {
                holders.entry(piece).or_insert(robot);
            }
        }
        holders
    }

    /// Of these nodes, given by their numbers: each once, in order, with the robot
    /// the holder query names for it. One walk over the nodes held, whose cost does
    /// not grow with the layout.
    fn holders_of(&self, spots: &Spots, mut nodes: Vec<usize>) -> Vec<(usize, Option<usize>)> {
        nodes.sort_unstable();
        nodes.dedup();
        let mut found: Vec<(usize, Option<usize>)> =
            nodes.into_iter().map(|node| (node, None)).collect();
        if found.is_empty() {
            return found;
        }
        for (robot, route) in self.routes.iter().enumerate() {
            // (the module's routes have only known names)
            let Some(numbers) = route.piece_numbers(spots) else {
                continue;
            };
            // the nodes are every second piece, and the range starts on one
            for piece in self.held_range(robot).step_by(2) {
                let Some(number) = numbers.get(piece) else {
                    continue;
                };
                if let Ok(at) = found.binary_search_by_key(number, |f| f.0)
                    && let Some((_, holder)) = found.get_mut(at)
                {
                    // the robots come lowest number first
                    holder.get_or_insert(robot);
                }
            }
        }
        found
    }

    /// The ring query, found anew.
    fn rings(&self, spots: &Spots) -> Rings {
        let mut waits: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        // those that stand at the end of their part, each with the number of the
        // node it wants next
        let mut at_end: Vec<(usize, Option<usize>)> = Vec::new();
        for robot in 0..self.routes.len() {
            if let Some(by) = self.waits_inside(robot) {
                waits.insert(robot, by);
            } else if self.stands_waiting(robot) {
                at_end.push((robot, self.next_number(spots, robot)));
            }
        }
        let wanted_next = at_end.iter().filter_map(|&(_, node)| node).collect();
        let holders = self.holders_of(spots, wanted_next);
        for (robot, node) in at_end {
            let holder = node
                .and_then(|node| holders.binary_search_by_key(&node, |h| h.0).ok())
                .and_then(|at| holders.get(at)?.1)
                .filter(|&holder| holder != robot);
            waits.insert(robot, self.waits_for(robot, holder));
        }
        behind_rings(&waits)
    }

    /// The plain reference for the tests: the same answer found with the holder of
    /// every held piece, by names.
    #[cfg(test)]
    pub(super) fn rings_by_names(&self) -> Rings {
        let holders = self.holders();
        let waits: BTreeMap<usize, Vec<usize>> = (0..self.routes.len())
            .filter_map(|robot| {
                if let Some(by) = self.waits_inside(robot) {
                    return Some((robot, by));
                }
                if !self.stands_waiting(robot) {
                    return None;
                }
                let holder = self
                    .next_node(robot)
                    .and_then(|node| holders.get(node).copied())
                    .filter(|&holder| holder != robot);
                Some((robot, self.waits_for(robot, holder)))
            })
            .collect();
        behind_rings(&waits)
    }
}

/// Of robots that wait, by robot those it waits for: the ones on a ring of waits or
/// waiting for one, directly or through others, each with the robots on the rings
/// it comes to.
fn behind_rings(waits: &BTreeMap<usize, Vec<usize>>) -> Rings {
    // all a robot waits for, directly or through others
    let behind = |robot: usize| {
        let mut found = BTreeSet::new();
        let mut open = vec![robot];
        while let Some(next) = open.pop() {
            for &other in waits.get(&next).into_iter().flatten() {
                if found.insert(other) {
                    open.push(other);
                }
            }
        }
        found
    };
    let all: Vec<(usize, BTreeSet<usize>)> =
        waits.keys().map(|&robot| (robot, behind(robot))).collect();
    let on_rings: BTreeSet<usize> = all
        .iter()
        .filter(|(robot, behind)| behind.contains(robot))
        .map(|&(robot, _)| robot)
        .collect();
    all.into_iter()
        .map(|(robot, behind)| (robot, &behind & &on_rings))
        .filter(|(_, rings)| !rings.is_empty())
        .collect()
}
