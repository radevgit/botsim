//! The robots' routes and the order between them.
//!
//! A new route's passes go **after** those already ordered (D4). A robot goes
//! **ahead** instead, for a whole group, only if it cannot wait there:
//!
//! - the other robot's route ends there, so it would never be over; or
//! - the new robot stands there; or
//! - waiting there, together with the groups already ahead, would make robots
//!   wait for each other.
//!
//! Going ahead needs the other robot not yet released into those pieces and the
//! new robot not ending on them. If a group can go neither way, the route is not
//! taken: the controller shall find another one (D9). The orders between the other
//! robots stay as they are. A new robot whose route is not taken stays all the
//! same, standing on its first node, and the others wait for it there.
//!
//! **Only the part taken is ordered** (D3). A route that cannot be placed whole
//! is taken as far as it can be; the robot's route ends there for now, and every
//! release query takes more when it can. The order then guarantees no collision,
//! but not that robots waiting at the ends of their parts will all get on.
//!
//! **A claim horizon** ([`Claims`], off unless asked for) limits how far beyond
//! what is released a part reaches, and taking more then keeps the places the
//! robot holds in the order. The rules and what they change: `horizon.rs`.
//!
//! **Rings** (D3, after IJRR). A standing robot waits for others: at the end of the
//! part taken, wanting to go on, for the holder of its next node, or for those who
//! keep the rest from being taken; inside the part, its next node held back by the
//! order, for those ordered before it there. A robot on a ring of such waits is
//! asked to keep clear of its next node, and what it has been asked so stays in
//! whatever it is asked until it stands on another node
//! ([`Traffic::waiting_on_rings`], [`Traffic::reroute_needed`]). The ring query's
//! answer is kept until something it reads changes (`rings.rs`).
//!
//! **A failed attempt is not made again** while it must fail the same way, to take
//! more of a route or to give a robot its next node: until a route or an order has
//! changed anywhere, or a robot it looked at, its own among them, has got to a
//! piece's end or been released one that it looked at. The rule and why it holds:
//! `retry.rs`.
//!
//! A **changed route** ([`Traffic::change`]) keeps what is released. The rest of
//! the old route is removed and the rest of the new one is added in the same way
//! (D4). If none of it can be taken, the robot's route ends at its last released
//! node until some can.
//!
//! A **new order** ([`Traffic::new_order`]), numbered from 0 again, is taken only
//! from a robot that holds nothing beyond the node it starts on: it stands at the
//! end of its route, which it has finished or whose cancelling is confirmed.
//!
//! While the robots drive, the **first to come** goes first where both orders are
//! safe ([`Traffic::give_next`]). A **release query** ([`Traffic::release`]) asks
//! node by node and says whether the robot must take another way. A **zone
//! request** ([`Traffic::zone_request`]) is granted by what is released, and
//! [`Traffic::holder`] names who has a piece, [`Traffic::blockers`] who holds a
//! robot back.

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::fmt;
use std::hash::{Hash, Hasher};

use crate::graph::{BadProgress, Before, OrderGraph, Pass, Refused};
use crate::groups::{Against, Route, UnknownName, group_where};
use crate::retry::Failed;
use crate::spots::{Piece, SetupError, Spots};

#[cfg(test)]
pub(crate) mod by_loop;
mod horizon;
mod rings;
mod routes;

pub use horizon::Claims;
#[cfg(test)]
pub(crate) use rings::take_served_kept;
use rings::{Rings, Watched};

/// "Cannot place this route": what another route should keep clear of.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Reroute {
    /// Pieces of the refused route, without what the robot already holds, in order
    /// and each once.
    pub avoid: Vec<Piece>,
}

/// R2: the stop a robot waits to enter: its next node, the edge into that node (`None`
/// at the start of the route), and whether the node is the route's last one, that is
/// the robot's destination.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NextStop {
    pub node: Piece,
    pub edge: Option<Piece>,
    pub destination: bool,
}

/// What a robot's state says about the cancelling of its order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cancel {
    /// The `cancelOrder` action is `FINISHED`.
    pub finished: bool,
    /// `nodeStates` and `edgeStates` are empty.
    pub nothing_left: bool,
    /// The index in the route of the node it stands on; `None` if it is not
    /// standing on a node.
    pub standing_on: Option<usize>,
}

/// How far one robot is, as node indices in its route.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// The number of the robot.
    pub robot: usize,
    /// The node it has reached last.
    pub reached: usize,
    /// The last node released to it.
    pub released: usize,
}

/// The answer to a release query.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Release {
    /// The index in the route of the last node now released to the robot.
    pub through: usize,
    /// The robot must take another way (see
    /// [`reroute_needed`](Traffic::reroute_needed)).
    pub reroute: Option<Reroute>,
}

/// The answer to a request to enter a RELEASE zone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZoneAnswer {
    /// The robot may enter.
    Granted,
    /// Not yet: it has to wait.
    Queued,
}

/// Why a route is not taken.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NotAdded {
    Unknown(UnknownName),
    Reroute(Reroute),
    /// A change or a new order for a robot there is none of.
    UnknownRobot(usize),
    /// A route of another robot type; or a changed route that does not begin with
    /// what the robot has been released; or a new order that does not start on the
    /// node the robot stands on.
    OtherRoute,
    /// A new order for a robot that does not stand at the end of its route.
    NotAtEnd,
    /// The route of a new robot is not taken, for the reason `why`. The robot is
    /// in the module all the same, with this number, standing on the first node:
    /// that is its route until a change or a new order is taken.
    Standing {
        robot: usize,
        why: Box<NotAdded>,
        /// The robots that are released into a piece conflicting with that node
        /// and have not left it, lowest number first. The module cannot hold
        /// them back: the controller shall cancel them.
        released_there: Vec<usize>,
    },
}

impl fmt::Display for NotAdded {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NotAdded::Unknown(name) => name.fmt(f),
            NotAdded::Reroute(r) => {
                write!(f, "the route cannot be placed, avoid")?;
                for (i, piece) in r.avoid.iter().enumerate() {
                    write!(f, "{} {piece}", if i == 0 { "" } else { "," })?;
                }
                Ok(())
            }
            NotAdded::UnknownRobot(robot) => write!(f, "there is no robot {robot}"),
            NotAdded::OtherRoute => {
                write!(f, "the route does not go on from where the robot is")
            }
            NotAdded::NotAtEnd => {
                write!(f, "the robot does not stand at the end of its route")
            }
            NotAdded::Standing {
                robot,
                why,
                released_there,
            } => {
                write!(f, "robot {robot} stays on its first node: {why}")?;
                for (i, other) in released_there.iter().enumerate() {
                    let lead = if i == 0 {
                        "; released there already: robot"
                    } else {
                        ", robot"
                    };
                    write!(f, "{lead} {other}")?;
                }
                Ok(())
            }
        }
    }
}

impl Error for NotAdded {}

impl From<UnknownName> for NotAdded {
    fn from(name: UnknownName) -> NotAdded {
        NotAdded::Unknown(name)
    }
}

/// The routes of all robots and the order graph over them.
#[derive(Debug, Clone)]
pub struct Traffic {
    spots: Spots,
    /// How far ahead routes are taken.
    claims: Claims,
    /// The order graph, the routes, the wanted ones and who kept routes from being
    /// taken: what the ring query reads, with its answer kept (`rings.rs`).
    watched: Watched,
    /// The robots whose first or last changed route could not be placed, with what
    /// another one should keep clear of.
    refused: BTreeMap<usize, Reroute>,
    /// Goes up whenever routes or orders change, other than by the removal of
    /// orders that are met, and with every call that may change what a robot wants
    /// or its `refused_by` other than by its own attempt. Every failed attempt is
    /// then made again ([`crate::retry`]); progress and releases it watches robot by
    /// robot.
    changes: u64,
    /// A report has released a node about which an order was not met, which the
    /// module's own releases never do: from then on every progress counts as a
    /// change.
    unmet_release: bool,
    /// By robot: its last attempt to take more of its route that failed.
    failed_take: BTreeMap<usize, Failed>,
    /// The same for its next node.
    failed_give: BTreeMap<usize, Failed>,
    /// By robot: what it has been asked to keep clear of for rings.
    asked: BTreeMap<usize, Asked>,
    /// By robot cut back by `cut_behind`: the robot ahead, the node it was cut to and
    /// what it had released then. Nothing changed since, so the same cut is not made
    /// again: it would only send the robot back to the same place.
    cut_at: BTreeMap<usize, (usize, usize, usize)>,
    /// What the tests do with the attempts that would be skipped.
    #[cfg(test)]
    retry: Retry,
    /// How many attempts would have been skipped.
    #[cfg(test)]
    skipped: usize,
}

/// What the tests do with an attempt that would be skipped.
#[cfg(test)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Retry {
    /// It is made all the same: it must fail again and change nothing.
    #[default]
    Checked,
    /// It is skipped, as in the program.
    AsBuilt,
    /// Nothing is skipped: the plain reference to compare with.
    Always,
}

/// How a robot got its next node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Given {
    /// Nothing held it back.
    AsOrdered,
    /// Orders were turned round for it.
    Turned,
}

/// What a robot has been asked to keep clear of for rings since it came to the node
/// it stands on.
#[derive(Debug, Clone, Hash)]
struct Asked {
    at: Piece,
    nodes: Vec<Piece>,
}

/// By what changes: the order graph, the routes and what is kept of attempts, not
/// the spots or the claims. Two runs of one build can be compared by it.
impl Hash for Traffic {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Traffic {
            // (fixed when the module is made)
            spots: _,
            claims: _,
            watched,
            refused,
            changes,
            unmet_release,
            failed_take,
            failed_give,
            asked,
            cut_at,
            // (of the tests)
            #[cfg(test)]
                retry: _,
            #[cfg(test)]
                skipped: _,
        } = self;
        // (all of what is read, not the answer kept, which follows from it)
        let rings::Read {
            graph,
            routes,
            refused_by,
            wanted,
        } = &**watched;
        graph.hash(h);
        routes.hash(h);
        refused.hash(h);
        refused_by.hash(h);
        wanted.hash(h);
        changes.hash(h);
        unmet_release.hash(h);
        failed_take.hash(h);
        failed_give.hash(h);
        asked.hash(h);
        cut_at.hash(h);
    }
}

/// Why a route cannot be placed.
struct Blocked {
    why: NotAdded,
    /// The first piece of the route that is to blame, if one can be named.
    first: Option<usize>,
    /// The robots that keep the route from being placed.
    by: BTreeSet<usize>,
}

impl From<UnknownName> for Blocked {
    fn from(name: UnknownName) -> Blocked {
        Blocked {
            why: name.into(),
            first: None,
            by: BTreeSet::new(),
        }
    }
}

impl Traffic {
    pub fn new(spots: Spots) -> Traffic {
        Traffic {
            spots,
            claims: Claims::default(),
            watched: Watched::default(),
            refused: BTreeMap::new(),
            changes: 0,
            unmet_release: false,
            failed_take: BTreeMap::new(),
            failed_give: BTreeMap::new(),
            asked: BTreeMap::new(),
            cut_at: BTreeMap::new(),
            #[cfg(test)]
            retry: Retry::default(),
            #[cfg(test)]
            skipped: 0,
        }
    }

    /// Note a change: every failed attempt is worth making again.
    fn changed(&mut self) {
        self.changes = self.changes.wrapping_add(1);
    }

    /// Is this failed attempt not to be made again yet?
    fn stands(&self, failed: Option<&Failed>) -> bool {
        #[cfg(test)]
        if self.retry == Retry::Always {
            return false;
        }
        failed.is_some_and(|failed| failed.stands(self.changes, &self.watched.graph))
    }

    /// In tests an attempt that is skipped is counted and, unless the test wants it
    /// skipped, made all the same: it must fail again and change nothing.
    #[cfg(test)]
    fn check_skipped(&mut self, attempt: impl FnOnce(&mut Traffic) -> bool) {
        self.skipped += 1;
        if self.retry != Retry::Checked {
            return;
        }
        let (before, changes) = (self.state(), self.changes);
        assert!(!attempt(self), "a skipped attempt succeeds");
        assert_eq!(self.state(), before, "a skipped attempt changes something");
        self.changes = changes;
    }

    /// All the module keeps, without what it keeps to skip attempts.
    #[cfg(test)]
    pub(crate) fn state(&self) -> String {
        let read = &*self.watched;
        let routes = (&read.routes, &read.wanted);
        let refused = (&self.refused, &read.refused_by, &self.asked);
        format!("{:?} {routes:?} {refused:?}", read.graph)
    }

    /// All the module keeps, also what it keeps to skip attempts: what a refused
    /// [`change_whole`](Traffic::change_whole) must leave as it was.
    #[cfg(test)]
    pub(crate) fn whole_state(&self) -> String {
        let attempts = (
            self.changes,
            self.unmet_release,
            &self.failed_take,
            &self.failed_give,
        );
        format!("{} {attempts:?}", self.state())
    }

    /// The ring query found anew the plain way, without what is kept.
    #[cfg(test)]
    pub(crate) fn rings_by_names(&self) -> Rings {
        self.watched.rings_by_names()
    }

    #[cfg(test)]
    pub(crate) fn set_retry(&mut self, retry: Retry) {
        self.retry = retry;
    }

    /// How many attempts the module has skipped, or would have.
    #[cfg(test)]
    pub(crate) fn skipped(&self) -> usize {
        self.skipped
    }

    /// The robot that holds the next node of the route the robot wants, while the
    /// robot stands at the end of the part taken; `None` if no other robot does, or
    /// the robot does not stand so.
    pub fn next_holder(&self, robot: usize) -> Option<usize> {
        let node = self.watched.next_node(robot)?;
        self.holder(node).filter(|&holder| holder != robot)
    }

    /// The ring query. Of the robots that stand at the end of the part taken of
    /// their route and want to go on, each waits for the holder of its next node,
    /// or else for those who keep the rest from being taken. A robot that stands
    /// inside the part, its next node held back by the order, waits for those
    /// ordered before it there. This lists the robots that are on a ring of such
    /// waits, or wait for one directly or through others: each with the robots on
    /// the rings it comes to. A robot is on a ring itself if it is among them.
    pub fn waiting_on_rings(&self) -> BTreeMap<usize, BTreeSet<usize>> {
        self.rings().clone()
    }

    /// The answer of that query, kept or found now.
    fn rings(&self) -> &Rings {
        self.watched.rings(&self.spots)
    }

    /// The node the robot shall keep clear of so that a ring opens (D3): its next
    /// one, while it is on a ring of waiting robots itself; `None` otherwise.
    fn ring_avoid(&self, robot: usize) -> Option<Piece> {
        // the query is only needed for a robot that stands waiting
        let inside = self.watched.waits_inside(robot).is_some();
        if !inside && !self.watched.stands_waiting(robot) {
            return None;
        }
        if !self.rings().get(&robot)?.contains(&robot) {
            return None;
        }
        if inside {
            let released = self.watched.graph.released(robot)?;
            self.watched
                .routes
                .get(robot)?
                .pieces()
                .get(2 * released + 2)
                .cloned()
        } else {
            self.watched.next_node(robot).cloned()
        }
    }

    /// The node the robot has reached last, on which it stands unless it drives.
    fn stands_on(&self, robot: usize) -> Option<&Piece> {
        let (reached, _) = self.watched.graph.position(robot)?;
        self.watched.routes.get(robot)?.pieces().get(2 * reached)
    }

    /// What the robot has been asked to keep clear of for rings since it came to
    /// the node it stands on.
    fn asked_here(&self, robot: usize) -> &[Piece] {
        match self.asked.get(&robot) {
            Some(asked) if self.stands_on(robot) == Some(&asked.at) => &asked.nodes,
            _ => &[],
        }
    }

    /// Note that the robot is asked to keep clear of `node` for a ring, if it is,
    /// and forget what it was asked where it stood before.
    fn remember(&mut self, robot: usize, node: Option<&Piece>) {
        let Some(at) = self.stands_on(robot).cloned() else {
            return;
        };
        if self.asked.get(&robot).is_some_and(|asked| asked.at != at) {
            self.asked.remove(&robot);
        }
        let Some(node) = node else { return };
        let asked = self.asked.entry(robot).or_insert(Asked {
            at,
            nodes: Vec::new(),
        });
        if !asked.nodes.contains(node) {
            asked.nodes.push(node.clone());
        }
    }

    pub fn graph(&self) -> &OrderGraph {
        &self.watched.graph
    }

    /// The last node of the part of the robot's route that is taken.
    pub fn route_end(&self, robot: usize) -> Option<usize> {
        self.watched.route_end(robot)
    }

    /// The robots that kept the robot's last route from being taken, or from being
    /// taken further, lowest number first; empty if it was taken whole.
    pub fn refused_by(&self, robot: usize) -> Vec<usize> {
        self.watched.refused_by(robot)
    }

    /// Take more of the route the robot wants, if that can be done now: as by
    /// [`change`](Traffic::change), if it gets further than what is taken; under a
    /// claim horizon by adding to the part taken (`horizon.rs`), if that reaches
    /// further. Otherwise nothing changes but what
    /// [`refused_by`](Traffic::refused_by) says. After a failure it tries again only
    /// once that may end otherwise ([`crate::retry`]).
    fn take_more(&mut self, robot: usize) {
        // under a horizon there is nothing to try while it ends where the part does
        if self.claims.horizon.is_some() && !self.may_extend(robot) {
            return;
        }
        if self.stands(self.failed_take.get(&robot)) {
            #[cfg(test)]
            self.check_skipped(|t| t.try_take_more(robot, &mut Failed::default()));
            return;
        }
        let before = self.changes;
        let mut failed = Failed::new(robot, before, &self.watched.graph);
        if self.try_take_more(robot, &mut failed) {
            self.changed();
        } else {
            // what the attempt did has been undone
            self.changes = before;
            self.failed_take.insert(robot, failed);
        }
    }

    /// The attempt of [`take_more`](Traffic::take_more); `true` if it got further.
    /// Notes in `failed` the passes of others it looks at.
    fn try_take_more(&mut self, robot: usize, failed: &mut Failed) -> bool {
        if self.claims.horizon.is_some() {
            return self.try_extend(robot, failed);
        }
        let Some(whole) = self.watched.wanted.get(&robot).cloned() else {
            return false;
        };
        let Some(old) = self.watched.routes.get(robot).cloned() else {
            return false;
        };
        let end = old.pieces().len() / 2;
        let graph = self.watched.graph.clone();
        let refused = self.refused.get(&robot).cloned();
        let further = self.change_noting(robot, whole.clone(), failed).is_ok()
            && self.route_end(robot) > Some(end);
        if !further {
            let read = self.watched.change();
            read.graph = graph;
            read.routes.set(robot, old);
            read.wanted.insert(robot, whole);
            match refused {
                Some(refused) => self.refused.insert(robot, refused),
                None => self.refused.remove(&robot),
            };
        }
        further
    }

    /// See [`OrderGraph::progress`].
    pub fn progress(
        &mut self,
        robot: usize,
        reached: usize,
        released: usize,
    ) -> Result<(), BadProgress> {
        let before = self.watched.graph.position(robot);
        let taken = self.watched.progress(robot, reached, released);
        let after = self.watched.graph.position(robot);
        if let (Some((_, from)), Some((_, to))) = (before, after)
            && (from + 1..=to).any(|node| !self.watched.graph.holding_back(robot, node).is_empty())
        {
            self.unmet_release = true;
        }
        // most reports say what the one before said
        if after != before && self.unmet_release {
            self.changed();
        }
        taken
    }

    /// The start of a cycle: take the progress of the robots, then remove what has
    /// been passed. Returns the reports that cannot be (see
    /// [`OrderGraph::progress`]); the others are taken all the same.
    pub fn cycle_start(&mut self, reports: &[Report]) -> Vec<BadProgress> {
        let bad = reports
            .iter()
            .filter_map(|r| self.progress(r.robot, r.reached, r.released).err())
            .collect();
        if self.watched.remove_passed() && self.unmet_release {
            self.changed();
        }
        bad
    }

    /// The robot's order is refused or cancelled: its route now ends at the last
    /// node released to it, nothing more of it is wanted, and the robot still holds
    /// everything up to there, until a confirmed cancel
    /// ([`cancelled`](Traffic::cancelled)) says where it stopped.
    /// Robots ordered to pass the end after it are told to re-route
    /// ([`reroute_needed`](Traffic::reroute_needed)). `false` for an unknown robot.
    pub fn cut_short(&mut self, robot: usize) -> bool {
        let Some(released) = self.watched.graph.released(robot) else {
            return false;
        };
        let read = self.watched.change();
        read.routes.cut(robot, released);
        read.wanted.remove(&robot);
        let cut = read.graph.cut(robot);
        self.changed();
        cut
    }

    /// The robot reports on the cancelling of its order. Once all three signs are
    /// there, its route ends at the node it stands on and what was released beyond
    /// is free; robots ordered to pass that node after it are told to re-route.
    /// `Ok(false)`: not confirmed, nothing changes. An error for an unknown robot,
    /// or a confirmed node it cannot be on.
    pub fn cancelled(&mut self, robot: usize, report: Cancel) -> Result<bool, BadProgress> {
        let confirmed = report.finished && report.nothing_left;
        let Some(node) = report.standing_on.filter(|_| confirmed) else {
            return match self.watched.graph.released(robot) {
                Some(_) => Ok(false),
                // nothing is known about it
                None => Err(BadProgress {
                    robot,
                    reached: 0,
                    released: 0,
                }),
            };
        };
        let read = self.watched.change();
        read.graph.stop(robot, node)?;
        read.routes.cut(robot, node);
        read.wanted.remove(&robot);
        self.changed();
        Ok(true)
    }

    /// Turn round the order of two robots for the whole group of the conflict
    /// between pass `a` and pass `b` (the validity rule, D4): every order of the
    /// group, so that who waited now goes first. All or nothing: each turned order
    /// must be allowed (the robot that would now wait is not released into its
    /// piece, the one that would go first does not end its route there) and together
    /// they must close no cycle.
    pub fn reverse(&mut self, a: Pass, b: Pass) -> Result<(), Refused> {
        let known = |p: Pass| {
            self.watched
                .routes
                .get(p.robot)
                .filter(|r| p.piece < r.pieces().len())
                .ok_or(Refused::UnknownPass(p))
        };
        let (route_a, route_b) = (known(a)?, known(b)?);
        if a.robot == b.robot {
            return Err(Refused::SameRobot(Before { first: a, then: b }));
        }
        let old = self.group_orders(route_a, route_b, a, b, &mut Failed::default());
        if old.is_empty() {
            return Err(Refused::NoOrder(a, b));
        }
        let graph = turned(&self.watched.graph, &old)?;
        self.watched.change().graph = graph;
        self.changed();
        Ok(())
    }

    /// The robot asks for its next node (D6, "safe first come, first served"). It
    /// gets it if nothing holds it back. Where others are ordered before it there
    /// and have not left, all the groups that hold it back are turned round
    /// together, under the rules of [`reverse`](Traffic::reverse), and stay turned
    /// only if the robot then gets the node. `true`: the node is released to it.
    /// `false`: it has to wait, its route has no further node, or there is no such
    /// robot; nothing has changed. After that it tries again only once that may end
    /// otherwise (the rule: `retry.rs`).
    pub fn give_next(&mut self, robot: usize) -> bool {
        if self.stands(self.failed_give.get(&robot)) {
            #[cfg(test)]
            self.check_skipped(|t| t.try_give_next(robot, &mut Failed::default()).is_some());
            return false;
        }
        let mut failed = Failed::new(robot, self.changes, &self.watched.graph);
        match self.try_give_next(robot, &mut failed) {
            Some(given) => {
                // a release alone is progress like any other
                if given == Given::Turned || self.unmet_release {
                    self.changed();
                }
                true
            }
            None => {
                self.failed_give.insert(robot, failed);
                false
            }
        }
    }

    /// The attempt of [`give_next`](Traffic::give_next); `None` if the node is not
    /// given. Notes in `failed` the passes of others it looks at.
    fn try_give_next(&mut self, robot: usize, failed: &mut Failed) -> Option<Given> {
        let released = self.watched.graph.released(robot)?;
        let node = released + 1;
        let holding = self.watched.graph.holding_back(robot, node);
        if holding.is_empty() {
            return self.watched.release_next(robot).then_some(Given::AsOrdered);
        }
        // each order of each group once, also if a group holds back with several
        let mut old = BTreeSet::new();
        for order in holding {
            failed.looks_at(order.first, &self.watched.graph);
            if old.contains(&order) {
                continue; // its group is there already
            }
            let (mine, theirs) = (order.then, order.first);
            let routes = &self.watched.routes;
            let (a, b) = (routes.get(mine.robot)?, routes.get(theirs.robot)?);
            old.extend(self.group_orders(a, b, mine, theirs, failed));
        }
        let old: Vec<Before> = old.into_iter().collect();
        let mut trial = turned(&self.watched.graph, &old).ok()?;
        if !trial.holding_back(robot, node).is_empty() || !trial.release_next(robot) {
            return None;
        }
        self.watched.change().graph = trial;
        Some(Given::Turned)
    }

    /// The orders of the group that holds the conflict between pass `a`, on
    /// `route_a`, and pass `b`, on `route_b`; none if that is not a conflict still
    /// to come. Notes in `failed` the passes of `b`'s robot in the group.
    fn group_orders(
        &self,
        route_a: &Route,
        route_b: &Route,
        a: Pass,
        b: Pass,
        failed: &mut Failed,
    ) -> Vec<Before> {
        let pass = |robot, piece| Pass { robot, piece };
        // a pass that is over takes no part in a group
        let group = group_where(&self.spots, route_a, route_b, (a.piece, b.piece), |p, q| {
            let graph = &self.watched.graph;
            !graph.has_left(pass(a.robot, p)) && !graph.has_left(pass(b.robot, q))
        });
        for &(_, q) in group.iter().flatten() {
            failed.looks_at(pass(b.robot, q), &self.watched.graph);
        }
        // the routes are in the module, so their names are known
        group
            .iter()
            .flatten()
            .flat_map(|&(p, q)| {
                let (first, then) = (pass(a.robot, p), pass(b.robot, q));
                let one_way = Before { first, then };
                let other_way = Before {
                    first: then,
                    then: first,
                };
                [one_way, other_way]
            })
            .filter(|o| self.watched.graph.is_ordered(o))
            .collect()
    }

    /// Must this robot take another way? Yes if its first route
    /// ([`add`](Traffic::add)) or its last changed one could not be placed, until a
    /// route of it is taken; and while a piece of its route waits for a robot whose
    /// route ends there. If it has no other way, it goes on waiting.
    ///
    /// Also while it is on a ring of waiting robots itself
    /// ([`waiting_on_rings`](Traffic::waiting_on_rings)), not only behind one; it is
    /// then told to keep clear of its next node, whatever else there is. What a
    /// [`release`](Traffic::release) has told it so for rings stays in every answer
    /// until it stands on another node, so that it is not sent from one way to the
    /// other for ever.
    pub fn reroute_needed(&self, robot: usize) -> Option<Reroute> {
        self.wish(robot, self.ring_avoid(robot))
    }

    /// The pieces of its route that the robot waits to enter at its next node, where
    /// the order that holds it back is given by a robot for which `standing` is true
    /// (R1: the caller says which robots have not moved for a while). The answer is
    /// what [`reroute_needed`](Traffic::reroute_needed) would keep clear of; `None` if
    /// no such piece. Only reads the module.
    pub fn waiting_behind(
        &self,
        robot: usize,
        standing: impl Fn(usize) -> bool,
    ) -> Option<Reroute> {
        let route = self.watched.routes.get(robot)?;
        let node = self.watched.graph.released(robot)? + 1;
        let pieces: Vec<usize> = self
            .watched
            .graph
            .holding_back(robot, node)
            .into_iter()
            .filter(|order| standing(order.first.robot))
            .map(|order| order.then.piece)
            .collect();
        let wish = avoiding(route, pieces);
        (!wish.avoid.is_empty()).then_some(wish)
    }

    /// R2: the stop the robot waits to enter at its next node, and whether that node is
    /// its destination. `None` if the route has no node beyond what is released. Reads
    /// the module only; who holds the node is for [`holder`](Traffic::holder).
    pub fn next_stop(&self, robot: usize) -> Option<NextStop> {
        let taken = self.watched.routes.get(robot)?;
        // a robot whose taken route stops short of its wanted one waits for a node
        // beyond it: the wanted route says which
        let route = match self.watched.wanted.get(&robot) {
            Some(whole) if whole.pieces().len() > taken.pieces().len() => whole,
            _ => taken,
        };
        let node = self.watched.graph.released(robot)? + 1;
        let pieces = route.pieces();
        // node k is piece 2k, the edge into it is piece 2k - 1
        let at = node.checked_mul(2)?;
        Some(NextStop {
            node: pieces.get(at)?.clone(),
            edge: at.checked_sub(1).and_then(|i| pieces.get(i)).cloned(),
            destination: at + 1 >= pieces.len(),
        })
    }

    /// [`reroute_needed`](Traffic::reroute_needed), with `ring` as what
    /// [`ring_avoid`](Traffic::ring_avoid) says. A ring wish keeps the way the robot
    /// was refused, if any: the ring node alone would let the robot come back to
    /// that way at once, and the refusal would be spent on a wish that changes
    /// nothing.
    fn wish(&self, robot: usize, ring: Option<Piece>) -> Option<Reroute> {
        let mut wish = match ring {
            Some(node) => {
                let mut avoid = vec![node];
                if let Some(refused) = self.refused.get(&robot) {
                    for piece in &refused.avoid {
                        if !avoid.contains(piece) {
                            avoid.push(piece.clone());
                        }
                    }
                }
                Reroute { avoid }
            }
            None => self.reroute_for_route(robot)?,
        };
        for node in self.asked_here(robot) {
            if !wish.avoid.contains(node) {
                wish.avoid.push(node.clone());
            }
        }
        Some(wish)
    }

    /// The other way the robot must take for what is wrong with its route itself,
    /// apart from rings.
    fn reroute_for_route(&self, robot: usize) -> Option<Reroute> {
        let route = self.watched.routes.get(robot)?;
        let waits = avoiding(route, self.watched.graph.waits_for_ever(robot));
        let Some(refused) = self.refused.get(&robot) else {
            return (!waits.avoid.is_empty()).then_some(waits);
        };
        let mut both = refused.clone();
        for piece in waits.avoid {
            if !both.avoid.contains(&piece) {
                both.avoid.push(piece);
            }
        }
        Some(both)
    }

    /// The release query: take more of the route the robot wants, if only a part of
    /// it is taken and more can be; then give the robot node by node, as
    /// [`give_next`](Traffic::give_next) does, up to node `limit` of the part taken
    /// or until it has to wait. `None` for an unknown robot.
    pub fn release(&mut self, robot: usize, limit: usize) -> Option<Release> {
        self.take_more(robot);
        let mut through = self.watched.graph.released(robot)?;
        while through < limit && self.give_next(robot) {
            through += 1;
        }
        let ring = self.ring_avoid(robot);
        self.remember(robot, ring.as_ref());
        Some(Release {
            through,
            reroute: self.wish(robot, ring),
        })
    }

    /// The robot asks to enter a RELEASE zone. [`ZoneAnswer::Granted`] while a
    /// piece of its route inside the zone, not yet left, is released to it; the
    /// zone's conflicts keep the others out until it has left. Else
    /// [`ZoneAnswer::Queued`]. Asking releases nothing: who is released there
    /// first goes first, not who asks first. `None` for an unknown robot or zone.
    pub fn zone_request(
        &self,
        robot: usize,
        zone_set_id: &str,
        zone_id: &str,
    ) -> Option<ZoneAnswer> {
        let route = self.watched.routes.get(robot)?;
        let inside = self.spots.zone(zone_set_id, zone_id)?;
        let granted = inside
            .get(&route.type_number())
            .is_some_and(|inside| self.watched.held(robot).any(|piece| inside.contains(piece)));
        Some(if granted {
            ZoneAnswer::Granted
        } else {
            ZoneAnswer::Queued
        })
    }

    /// Add a RELEASE zone (see [`Spots::add_zone`]), before any route is taken.
    pub fn add_zone(
        &mut self,
        zone_set_id: &str,
        zone_id: &str,
        inside: &BTreeMap<usize, Vec<Piece>>,
    ) -> Result<(), SetupError> {
        self.spots.add_zone(zone_set_id, zone_id, inside)?;
        self.changes += 1;
        Ok(())
    }

    /// The robots other than `robot` that hold a piece inside the zone, for any
    /// robot type: the robots that keep the zone from it. Lowest number first.
    /// `None` for an unknown zone.
    pub fn zone_holders(
        &self,
        robot: usize,
        zone_set_id: &str,
        zone_id: &str,
    ) -> Option<Vec<usize>> {
        let inside = self.spots.zone(zone_set_id, zone_id)?;
        let pieces: BTreeSet<&Piece> = inside.values().flatten().collect();
        let holds = |other: usize| self.watched.held(other).any(|p| pieces.contains(p));
        // only a robot whose route comes into the zone can hold a piece in it
        let near: BTreeSet<usize> = pieces
            .iter()
            .flat_map(|&piece| self.watched.routes.on(piece))
            .collect();
        let found: Vec<usize> = near
            .into_iter()
            .filter(|&other| other != robot && holds(other))
            .collect();
        #[cfg(test)]
        assert_eq!(
            found,
            (0..self.watched.routes.len())
                .filter(|&other| other != robot && holds(other))
                .collect::<Vec<_>>()
        );
        Some(found)
    }

    /// The holder query: the robot that holds this node or edge, which is released
    /// to it and which it has not left. A piece that only conflicts with a held one
    /// has no holder. `None` if no robot holds it.
    pub fn holder(&self, piece: &Piece) -> Option<usize> {
        // releases of this module give a piece to one robot; should reports say
        // otherwise, the lowest number is named
        let holds = |robot: usize| self.watched.held(robot).any(|held| held == piece);
        let holder = self.watched.routes.on(piece).find(|&robot| holds(robot));
        #[cfg(test)]
        assert_eq!(
            holder,
            (0..self.watched.routes.len()).find(|&robot| holds(robot))
        );
        holder
    }

    /// For every node and edge that has one, the robot [`holder`](Traffic::holder)
    /// names: all at once, for those who ask about many. The cost grows with the
    /// pieces held, not with the layout or the routes.
    pub fn holders(&self) -> BTreeMap<&Piece, usize> {
        self.watched.holders()
    }

    /// Who holds the robot back: the robots ordered to pass before it where its
    /// next node would take it, that have not left there; lowest number first.
    /// Empty if the node is free to be released, the route has no further node, or
    /// there is no such robot. Asking changes no order:
    /// [`give_next`](Traffic::give_next) may still turn them round.
    pub fn blockers(&self, robot: usize) -> Vec<usize> {
        self.watched.blockers(robot)
    }

    /// Add one more robot, standing on the first node of its route. Returns its
    /// number; of the route, as much is taken as can be placed. If nothing beyond
    /// the first node can, the robot still stands there: it is kept with that node
    /// as its route ([`NotAdded::Standing`] gives its number), and robots ordered
    /// to pass there are told to re-route
    /// ([`reroute_needed`](Traffic::reroute_needed)). Those released there
    /// already cannot be held back; the answer names them. Only a robot whose type
    /// or first node is unknown is not kept.
    pub fn add(&mut self, route: Route) -> Result<usize, NotAdded> {
        self.changed();
        let route = self.numbered(route);
        let mut graph = self.watched.graph.clone();
        let new = graph.add_robot(&route);
        match self.place_far(graph, new, route.clone(), &mut Failed::default()) {
            Ok((graph, taken, by)) => {
                let read = self.watched.change();
                read.graph = graph;
                if taken.pieces().len() < route.pieces().len() {
                    read.wanted.insert(new, route);
                }
                read.routes.push(taken);
                self.watched.note_refused_by(new, by);
                Ok(new)
            }
            Err(blocked) => {
                // a route with unknown names is not wanted later
                let wanted = matches!(blocked.why, NotAdded::Reroute(_)).then(|| route.clone());
                let answer = self.keep_standing(route, blocked.why);
                if let NotAdded::Standing { robot, .. } = answer {
                    self.watched
                        .note_refused_by(robot, blocked.by.into_iter().collect());
                    if let Some(wanted) = wanted {
                        self.watched.change().wanted.insert(robot, wanted);
                    }
                }
                Err(answer)
            }
        }
    }

    /// A route as the module takes it in: its names looked up once for all. One
    /// with an unknown name stays as it is, for the placement to tell.
    fn numbered(&self, mut route: Route) -> Route {
        let _ = route.number(&self.spots);
        route
    }

    /// A new robot's route is not taken, for the reason `why`: keep the robot on
    /// its first node and make the others wait for it, as far as they are not
    /// released there. Returns what to answer.
    fn keep_standing(&mut self, mut route: Route, why: NotAdded) -> NotAdded {
        route.cut(0);
        if route.number(&self.spots).is_err() {
            return why;
        }
        // the number it gets
        if let NotAdded::Reroute(reroute) = &why {
            self.refused
                .insert(self.watched.routes.len(), reroute.clone());
        }
        // the new robot has left no piece yet, so all of its route is looked at
        let Ok(mut against) = Against::new(&self.spots, &route, 0) else {
            return why;
        };
        let mut graph = self.watched.graph.clone();
        let robot = graph.add_robot(&route);
        let mut waiting = Vec::new();
        let mut released_there = Vec::new();
        let near = self.watched.routes.near(&self.spots, &route, 0);
        for other in near.unwrap_or_default() {
            let Some(theirs) = self.watched.routes.get(other) else {
                continue;
            };
            let theirs_pass = |piece| Pass {
                robot: other,
                piece,
            };
            let found = against.groups_where(theirs, graph.first_open_piece(other), |q, _| {
                !graph.has_left(theirs_pass(q))
            });
            // both routes have only known names
            for (q, piece) in found.into_iter().flatten().flatten() {
                if !graph.is_released(theirs_pass(q)) {
                    waiting.push(Before {
                        first: Pass { robot, piece },
                        then: theirs_pass(q),
                    });
                } else if released_there.last() != Some(&other) {
                    released_there.push(other);
                }
            }
        }
        graph.wait_for_standing(&waiting);
        let read = self.watched.change();
        read.graph = graph;
        read.routes.push(route);
        NotAdded::Standing {
            robot,
            why: Box::new(why),
            released_there,
        }
    }

    /// The robot's route is changed beyond what is released: `route` is the whole
    /// route of the same order, beginning with what is released. As much of it is
    /// taken as can be placed; [`release`](Traffic::release) takes more when it
    /// can. If nothing beyond what is released can be taken
    /// ([`NotAdded::Reroute`]), the robot keeps only that: its route ends there, as
    /// after [`cut_short`](Traffic::cut_short), until more of it or of another
    /// changed route is taken. A caller that can keep the old route instead asks
    /// [`change_whole`](Traffic::change_whole).
    pub fn change(&mut self, robot: usize, route: Route) -> Result<(), NotAdded> {
        let again = route.clone();
        let first = self.change_noting(robot, route, &mut Failed::default());
        // (ii): refused by robots behind it that have nothing released at or beyond
        // where they wait for it: they are cut back, and the change is tried once more
        if matches!(first, Err(NotAdded::Reroute(_))) && self.cut_behind(robot) {
            return self.change_noting(robot, again, &mut Failed::default());
        }
        first
    }

    /// (ii) The robots that refused the robot `front` (in its last attempt) and stand
    /// behind it are cut back to the first node where an order holds them back for
    /// it, if they have released nothing at or beyond that node: what they have not
    /// been released to goes, and their wanted route stays, so they take it again
    /// after `front`. A robot released past that node is left as it is. Only robots
    /// behind the one changing are cut, and [`change`](Traffic::change) retries once,
    /// so a cut cannot start another cut in the same call. With `whole_stretches` no
    /// robot is cut: a cut could end a part inside a stretch. `true` if one was cut.
    fn cut_behind(&mut self, front: usize) -> bool {
        if self.claims.whole_stretches {
            return false;
        }
        let mut cut = false;
        for behind in self.refused_by(front) {
            let Some(released) = self.watched.graph.released(behind) else {
                continue;
            };
            let Some(end) = self.route_end(behind) else {
                continue;
            };
            let shared = (0..end).find(|&n| {
                self.watched
                    .graph
                    .holding_back(behind, n)
                    .iter()
                    .any(|order| order.first.robot == front)
            });
            let Some(node) = shared else {
                continue;
            };
            if released > node {
                continue;
            }
            // the same cut as the last one, with nothing released since: not again
            let now = (front, node, released);
            if self.cut_at.get(&behind) == Some(&now) {
                continue;
            }
            self.cut_at.insert(behind, now);
            let read = self.watched.change();
            // the uncut route stays wanted, so that take_more can take the rest again
            if let Some(uncut) = read.routes.get(behind).cloned() {
                read.wanted.entry(behind).or_insert(uncut);
            }
            read.graph.end_at_node(behind, node);
            read.routes.cut(behind, node);
            cut = true;
        }
        if cut {
            self.changed();
        }
        cut
    }

    /// [`change`](Traffic::change), noting in `failed` what it looks at, for
    /// [`take_more`](Traffic::take_more).
    fn change_noting(
        &mut self,
        robot: usize,
        route: Route,
        failed: &mut Failed,
    ) -> Result<(), NotAdded> {
        // remove what is not released; this stays if the new rest is not taken
        if !self.cut_short(robot) {
            return Err(NotAdded::UnknownRobot(robot));
        }
        let Some(held) = self.watched.routes.get(robot) else {
            return Err(NotAdded::UnknownRobot(robot));
        };
        if held.type_number() != route.type_number() || !route.pieces().starts_with(held.pieces()) {
            return Err(NotAdded::OtherRoute);
        }
        let route = self.numbered(route);
        let mut graph = self.watched.graph.clone();
        graph.lengthen(robot, route.pieces().len() / 2);
        match self.place_far(graph, robot, route.clone(), failed) {
            Ok((graph, taken, by)) => {
                self.take(graph, robot, route, taken, by);
                Ok(())
            }
            Err(blocked) => {
                if let NotAdded::Reroute(reroute) = &blocked.why {
                    self.refused.insert(robot, reroute.clone());
                    self.watched.change().wanted.insert(robot, route);
                }
                self.watched
                    .note_refused_by(robot, blocked.by.into_iter().collect());
                Err(blocked.why)
            }
        }
    }

    /// [`change`](Traffic::change), but the new route is taken only if its first
    /// part can be: up to where the claim horizon says, or all of it without one.
    /// No shorter part is tried. If that part can be placed, the module is left as
    /// [`change`](Traffic::change) leaves it, and the rest is taken later in the
    /// same way.
    ///
    /// With any error nothing changes and nothing of the attempt is kept: the robot
    /// goes on as before. [`NotAdded::Reroute`] says that the first part cannot be
    /// placed, and what a route would have to keep clear of; unlike after
    /// [`change`](Traffic::change), neither
    /// [`reroute_needed`](Traffic::reroute_needed) nor
    /// [`release`](Traffic::release) says it later.
    pub fn change_whole(&mut self, robot: usize, route: Route) -> Result<(), NotAdded> {
        let (Some(released), Some(held)) = (
            self.watched.graph.released(robot),
            self.watched.routes.get(robot),
        ) else {
            return Err(NotAdded::UnknownRobot(robot));
        };
        let mut held = held.clone();
        held.cut(released);
        if held.type_number() != route.type_number() || !route.pieces().starts_with(held.pieces()) {
            return Err(NotAdded::OtherRoute);
        }
        let route = self.numbered(route);
        let end = self.part_end(&route, released);
        let mut part = route.clone();
        part.cut(end);
        // what is not released is removed on a copy, to be kept only if the part fits
        let mut graph = self.watched.graph.clone();
        graph.cut(robot);
        graph.lengthen(robot, end);
        match self.place(graph, robot, &part, &mut Failed::default()) {
            Ok(graph) => {
                self.take(graph, robot, route, part, Vec::new());
                self.changed();
                Ok(())
            }
            Err(blocked) => Err(blocked.why),
        }
    }

    /// A known robot gets `taken`, all or the first part of `route`, with the
    /// orders in `graph`.
    fn take(
        &mut self,
        graph: OrderGraph,
        robot: usize,
        route: Route,
        taken: Route,
        by: Vec<usize>,
    ) {
        let read = self.watched.change();
        read.graph = graph;
        if taken.pieces().len() < route.pieces().len() {
            read.wanted.insert(robot, route);
        } else {
            read.wanted.remove(&robot);
        }
        read.routes.set(robot, taken);
        self.refused.remove(&robot);
        self.watched.note_refused_by(robot, by);
    }

    /// A new order for a robot that stands at the end of its route: `route` starts
    /// on that node and is numbered from 0 again, and so is progress from now on.
    /// Robots that wait for it to leave that node go on waiting for it. As much of
    /// the route is taken as can be placed, and
    /// [`release`](Traffic::release) takes more when it can. If nothing beyond the
    /// node can be taken ([`NotAdded::Reroute`]), the robot is on the new order all
    /// the same, with only the node it stands on as its route for now. Any other
    /// answer changes nothing.
    pub fn new_order(&mut self, robot: usize, route: Route) -> Result<(), NotAdded> {
        let Some(old) = self.watched.routes.get(robot) else {
            return Err(NotAdded::UnknownRobot(robot));
        };
        let mut graph = self.watched.graph.clone();
        if !graph.restart(robot, route.pieces().len() / 2) {
            return Err(NotAdded::NotAtEnd);
        }
        if old.type_number() != route.type_number() || old.pieces().last() != route.pieces().first()
        {
            return Err(NotAdded::OtherRoute);
        }
        // a robot that is refused above can be offered its order again and again
        // without anything changing
        self.changed();
        let route = self.numbered(route);
        match self.place_far(graph, robot, route.clone(), &mut Failed::default()) {
            Ok((graph, taken, by)) => {
                self.take(graph, robot, route, taken, by);
                Ok(())
            }
            Err(blocked) => {
                if let NotAdded::Reroute(reroute) = &blocked.why {
                    // on the new order, with only the node it stands on for now
                    let mut stands = route.clone();
                    stands.cut(0);
                    let read = self.watched.change();
                    read.graph.restart(robot, 0);
                    read.routes.set(robot, stands);
                    self.refused.insert(robot, reroute.clone());
                    read.wanted.insert(robot, route);
                }
                self.watched
                    .note_refused_by(robot, blocked.by.into_iter().collect());
                Err(blocked.why)
            }
        }
    }

    /// [`place`](Traffic::place) the route, or, where the whole one cannot be, as
    /// far as it can: cut before the first piece that is to blame, again and again
    /// (not necessarily the longest part there is). Under a claim horizon the first
    /// part tried reaches only as far as that says. `graph` knows the whole length.
    /// Returns the graph, the route as taken, and the robots that keep the next
    /// piece from being taken; none if it is taken as far as tried first. An error
    /// if nothing beyond what the robot holds can be taken. `failed` is for
    /// [`place`](Traffic::place).
    fn place_far(
        &self,
        graph: OrderGraph,
        robot: usize,
        route: Route,
        failed: &mut Failed,
    ) -> Result<(OrderGraph, Route, Vec<usize>), Blocked> {
        let held = graph.released(robot).unwrap_or(0);
        let mut end = self.part_end(&route, held);
        // why the whole route is not taken
        let mut why = None;
        // who keeps the shortest part that failed from being taken
        let mut by = BTreeSet::new();
        loop {
            #[cfg(test)]
            if end < route.pieces().len() / 2 {
                by_loop::count(|c| c.shorter_parts += 1);
            }
            let mut part = route.clone();
            part.cut(end);
            let mut shorter = graph.clone();
            shorter.lengthen(robot, end);
            let blocked = match self.place(shorter, robot, &part, failed) {
                Ok(placed) => return Ok((placed, part, by.into_iter().collect())),
                Err(blocked) => blocked,
            };
            why.get_or_insert(blocked.why);
            by = blocked.by;
            // the node before the first piece that is to blame; each time an
            // earlier one, as that piece is on the part tried
            let node = blocked.first.map(|piece| piece.saturating_sub(1) / 2);
            match node.and_then(|node| self.shorter_end(&route, node, held)) {
                Some(node) => end = node,
                None => break,
            }
        }
        Err(Blocked {
            // there was a reason, or the loop would not have ended
            why: why.unwrap_or_else(|| reroute(&route, [])),
            first: None,
            by,
        })
    }

    /// Order the passes of robot `new`, with this route, that have no order yet
    /// against those of the other robots. `graph` knows the route's length and how
    /// far the robot is; the result is that graph with the orders. Notes in `failed`
    /// the passes of others it looks at.
    fn place(
        &self,
        graph: OrderGraph,
        new: usize,
        route: &Route,
        failed: &mut Failed,
    ) -> Result<OrderGraph, Blocked> {
        // one look-up table of the new route for all others; its names are checked
        // also when there is no other robot
        let mut against = Against::new(&self.spots, route, graph.first_open_piece(new))?;
        // the last piece the robot holds already
        let held = 2 * graph.released(new).unwrap_or(0);

        // the orders that put the new robot first, and the groups where it waits:
        // those have no order yet, as an order about a piece of the new robot is
        // about one it holds, where it cannot wait any more
        let mut ahead = Vec::new();
        let mut after: Vec<Vec<Before>> = Vec::new();
        // is there a group that can go neither way, and which pieces of the new
        // route are to blame
        let mut refused = false;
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
            let found = against.groups_where(theirs, graph.first_open_piece(other), |q, p| {
                !graph.has_left(theirs_pass(q)) && !graph.has_left(new_pass(p))
            })?;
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
                #[cfg(test)]
                by_loop::check_group(&graph, &they_first, &new_first);
                // all its conflicts may have their order from before
                if they_first
                    .iter()
                    .zip(&new_first)
                    .all(|(a, b)| graph.is_ordered(a) || graph.is_ordered(b))
                {
                    continue;
                }
                if allowed(&graph, &they_first) {
                    after.push(they_first);
                } else if allowed(&graph, &new_first) {
                    ahead.extend(new_first);
                } else {
                    refused = true;
                    by.insert(other);
                    // The pieces that rule out "after": those the others end on.
                    // If there is none, the new robot stands in the way: all of
                    // the group. What it already holds cannot be avoided.
                    let ends: Vec<usize> = they_first
                        .iter()
                        .filter(|&&o| graph.allows(o).is_err() && o.then.piece > held)
                        .map(|o| o.then.piece)
                        .collect();
                    if ends.is_empty() {
                        blocked.extend(group.iter().map(|&(_, p)| p).filter(|&p| p > held));
                    } else {
                        blocked.extend(ends);
                    }
                }
            }
        }
        if refused {
            #[cfg(test)]
            by_loop::count(|c| c.refused_at_once += 1);
            return Err(Blocked {
                first: blocked.first().copied(),
                why: reroute(route, blocked),
                by,
            });
        }
        #[cfg(test)]
        let expected = by_loop::expected(self, &graph, new, route, &ahead, &after);
        let result = ordered(graph, route, ahead, after);
        #[cfg(test)]
        by_loop::compare(&result, &expected);
        result
    }
}

/// `graph` with a route ordered, of which the new robot goes first by the orders in
/// `ahead`. In each group of `after`, whose orders all make it wait and are
/// allowed, it waits unless that closes a cycle; then it goes first there, if it
/// may.
fn ordered(
    mut graph: OrderGraph,
    route: &Route,
    ahead: Vec<Before>,
    mut after: Vec<Vec<Before>>,
) -> Result<OrderGraph, Blocked> {
    // cannot close a cycle: no order makes another robot's event still to come
    // lead to the new robot yet, unless a report has released past an unmet order
    if graph.order(&ahead).is_err() {
        return Err(cannot_happen(route)); // all were allowed
    }
    // Where waiting closes a cycle, the new robot has to go first. That adds
    // orders ahead of it, so all groups still waiting are judged again.
    while let Err((i, order)) = graph.order_unless_closing(&after) {
        let new_first = reversed(&after.remove(i));
        if !allowed(&graph, &new_first) {
            return Err(Blocked {
                why: reroute(route, [order.then.piece]),
                first: Some(order.then.piece),
                by: BTreeSet::from([order.first.robot]),
            });
        }
        if graph.order(&new_first).is_err() {
            return Err(cannot_happen(route)); // as above
        }
    }
    Ok(graph)
}

/// The refusal where orders that are all allowed close a cycle and no piece can be
/// named.
fn cannot_happen(route: &Route) -> Blocked {
    Blocked {
        why: reroute(route, []),
        first: None,
        by: BTreeSet::new(),
    }
}

/// The graph with these orders turned round, if each turned one is allowed and
/// together they close no cycle.
fn turned(graph: &OrderGraph, orders: &[Before]) -> Result<OrderGraph, Refused> {
    let mut trial = graph.clone();
    trial.remove(orders);
    trial.order(&reversed(orders))?;
    Ok(trial)
}

/// Each order the other way round.
fn reversed(orders: &[Before]) -> Vec<Before> {
    orders
        .iter()
        .map(|o| Before {
            first: o.then,
            then: o.first,
        })
        .collect()
}

/// May each of these orders be taken, as far as its two passes go?
fn allowed(graph: &OrderGraph, orders: &[Before]) -> bool {
    orders.iter().all(|&o| graph.allows(o).is_ok())
}

/// The answer "re-route" with these pieces of the route, each once.
fn avoiding(route: &Route, pieces: impl IntoIterator<Item = usize>) -> Reroute {
    let mut seen = BTreeSet::new();
    let avoid = pieces
        .into_iter()
        .filter_map(|p| route.pieces().get(p))
        .filter(|&piece| seen.insert(piece))
        .cloned()
        .collect();
    Reroute { avoid }
}

/// A new route is not taken: keep clear of these pieces of it.
fn reroute(route: &Route, pieces: impl IntoIterator<Item = usize>) -> NotAdded {
    NotAdded::Reroute(avoiding(route, pieces))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{
        LARGE, SMALL, SMALL_NAME, edge, empty_map, layout, node, route, route_of,
    };
    use botsim_space::{ConflictMap, NodeConflict, NodeTypePair};
    use std::num::NonZeroUsize;

    /// The module over a layout that has what these routes use.
    fn traffic(routes: &[&[&str]], map: &ConflictMap) -> Traffic {
        Traffic::new(Spots::new(&layout(routes), map).expect("setup"))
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

    /// The answer of [`Traffic::add`] to a route of what is then robot `robot`,
    /// where no other robot is released onto its first node.
    fn avoid(robot: usize, pieces: Vec<Piece>) -> Result<usize, NotAdded> {
        avoid_beside(robot, pieces, Vec::new())
    }

    /// [`avoid`] where these robots are.
    fn avoid_beside(
        robot: usize,
        pieces: Vec<Piece>,
        released_there: Vec<usize>,
    ) -> Result<usize, NotAdded> {
        let why = Box::new(NotAdded::Reroute(Reroute { avoid: pieces }));
        Err(NotAdded::Standing {
            robot,
            why,
            released_there,
        })
    }

    /// [`avoid`] for a change or a new order.
    fn avoid_new(pieces: Vec<Piece>) -> Result<(), NotAdded> {
        Err(NotAdded::Reroute(Reroute { avoid: pieces }))
    }

    #[test]
    fn a_new_route_goes_after() {
        let (a, b) = (["S", "X", "T"], ["U", "X", "V"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(before(&t, 0, 2, 1, 2));
    }

    #[test]
    fn a_route_through_another_robots_end_goes_first() {
        // the first robot's route ends at N, the second one drives through
        let (a, b) = (["S", "N"], ["T", "N", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(before(&t, 1, 2, 0, 2));
        assert!(!before(&t, 0, 2, 1, 2));
    }

    #[test]
    fn following_into_the_end_goes_first_in_the_whole_group() {
        let (a, b) = (["S", "M", "N"], ["T", "M", "N", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        // M, the edge M-N and N
        for p in [2, 3, 4] {
            assert!(before(&t, 1, p, 0, p), "piece {p}");
        }
    }

    #[test]
    fn reroute_when_the_ending_robot_is_released_there() {
        let (a, b, c) = (["S", "N"], ["T", "N", "U"], ["V", "W"]);
        let mut t = traffic(&[&a, &b, &c], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.add(route(&b)), avoid(1, vec![node("N")]));
        // b keeps its number
        assert_eq!(t.add(route(&c)), Ok(2));
    }

    #[test]
    fn taken_only_before_the_end_when_released_into_the_group() {
        // released up to M, not into N: no way for the other to go first, so it is
        // taken only up to M
        let (a, b) = (["S", "M", "N"], ["T", "M", "N", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.route_end(1), Some(1));
        assert_eq!(t.refused_by(1), [0]);
        assert!(before(&t, 0, 2, 1, 2));
    }

    // c waits for a at X. b has to go first at N, the end of a. If it also waited
    // for c at Y, then a would wait for b, b for c and c for a.
    const A: [&str; 3] = ["S", "X", "N"];
    const C: [&str; 4] = ["V", "Y", "X", "W"];
    const B: [&str; 4] = ["T", "Y", "N", "U"];

    #[test]
    fn goes_first_where_waiting_would_close_a_cycle() {
        let mut t = traffic(&[&A, &B, &C], &empty_map());
        assert_eq!(t.add(route(&A)), Ok(0));
        // without c, b only goes first at N
        let mut alone = t.clone();
        assert_eq!(alone.add(route(&B)), Ok(1));
        assert_eq!(t.add(route(&C)), Ok(1));
        assert!(before(&t, 0, 2, 1, 4)); // a before c at X
        assert_eq!(t.add(route(&B)), Ok(2));
        assert!(before(&t, 2, 4, 0, 4)); // b before a at N
        assert!(before(&t, 2, 2, 1, 2)); // b before c at Y
    }

    #[test]
    fn reroute_when_it_may_not_go_first_there() {
        let mut t = traffic(&[&A, &B, &C], &empty_map());
        assert_eq!(t.add(route(&A)), Ok(0));
        assert_eq!(t.add(route(&C)), Ok(1));
        // c has Y: b cannot go before it
        assert_eq!(t.progress(1, 0, 1), Ok(()));
        assert_eq!(t.add(route(&B)), avoid(2, vec![node("Y")]));
    }

    #[test]
    fn a_robot_waiting_behind_a_standing_one_keeps_clear_of_its_node() {
        // a stands on S and is released to N; b wants N and waits behind a there
        let a = ["S", "N", "Z", "Y"];
        let b = ["T", "N", "U"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert!(before(&t, 0, 2, 1, 2), "b waits for a at N");
        // only a robot that stands counts: a is the one b waits for
        assert_eq!(
            t.waiting_behind(1, |r| r == 0),
            Some(Reroute {
                avoid: vec![node("N")]
            })
        );
        assert_eq!(t.waiting_behind(1, |_| false), None);
        // a robot that waits for nothing has nothing to keep clear of
        assert_eq!(t.waiting_behind(0, |_| true), None);
    }

    #[test]
    fn next_stop_names_the_node_a_robot_waits_to_enter_and_whether_it_is_the_last() {
        // R2: b waits to enter N, which is not its last node; c's next node is Q, its last
        let a = ["S", "N", "Z", "Y"];
        let b = ["T", "N", "U"];
        let c = ["R", "Q"];
        let mut t = traffic(&[&a, &b, &c], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(&c)), Ok(2));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        let stop = t.next_stop(1).expect("b has a stop");
        assert_eq!(stop.node, node("N"));
        assert!(stop.edge.is_some(), "the edge from T into N");
        assert!(!stop.destination);
        let last = t.next_stop(2).expect("c has a stop");
        assert_eq!(last.node, node("Q"));
        assert!(last.destination);
        // a robot with no node beyond what is released has no stop
        assert_eq!(t.next_stop(7), None);
    }

    #[test]
    fn a_node_held_before_a_robot_is_added_is_still_its_next_stop() {
        // R2: a stands on N (a route of N alone) when b is added, so b's taken route
        // stops before N and only its wanted route goes on through N
        let a = ["N"];
        let b = ["T", "N", "U"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        // b is kept standing before N: its taken route is T alone
        assert!(matches!(
            t.add(route(&b)),
            Err(NotAdded::Standing { robot: 1, .. })
        ));
        let stop = t.next_stop(1).expect("b waits to enter N, which a holds");
        assert_eq!(stop.node, node("N"));
        assert!(stop.edge.is_some(), "the edge from T into N");
        assert!(!stop.destination);
    }

    #[test]
    fn the_destination_of_a_wanted_route_is_its_last_node() {
        // R2: b's last node is N, which a stands on when b is added: N is b's stop and its last
        let a = ["N"];
        let b = ["T", "N"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert!(matches!(
            t.add(route(&b)),
            Err(NotAdded::Standing { robot: 1, .. })
        ));
        let stop = t.next_stop(1).expect("b waits to enter N, its last node");
        assert_eq!(stop.node, node("N"));
        assert!(stop.destination);
    }

    #[test]
    fn a_route_cut_short_sends_the_waiting_robot_another_way() {
        // a drives S - N - Z - Y; b passes N after it, d passes Z after it
        let a = ["S", "N", "Z", "Y"];
        let b = ["T", "N", "U"];
        let d = ["V", "Z", "W"];
        let c = ["R", "N", "Q"];
        let mut t = traffic(&[&a, &b, &d, &c], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(&d)), Ok(2));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert!(before(&t, 0, 2, 1, 2));
        assert!(before(&t, 0, 4, 2, 2));
        // b only waits: a will leave N
        assert_eq!(t.reroute_needed(1), None);

        // a's order is refused or cancelled with N released
        assert!(t.cut_short(0));
        assert_eq!(
            t.reroute_needed(1),
            Some(Reroute {
                avoid: vec![node("N")]
            })
        );
        assert!(before(&t, 0, 2, 1, 2), "b still waits");
        // a no longer goes to Z: d is free of it
        assert!(!before(&t, 0, 4, 2, 2));
        assert_eq!(t.reroute_needed(2), None);
        assert_eq!(t.reroute_needed(0), None);
        assert!(t.graph().orders().iter().all(|o| {
            (o.first.robot != 0 || o.first.piece <= 2) && (o.then.robot != 0 || o.then.piece <= 2)
        }));
        // and a route that comes later cannot pass N either
        assert_eq!(t.add(route(&c)), avoid(3, vec![node("N")]));
    }

    #[test]
    fn a_confirmed_cancel_frees_what_lies_beyond_the_stop() {
        // a drives S - M - N with N released; b passes M after it, d passes N
        let a = ["S", "M", "N", "Z"];
        let b = ["T", "M", "U"];
        let d = ["V", "N", "W"];
        let through_n = ["R", "N", "Q"];
        let through_m = ["P", "M", "O"];
        let mut t = traffic(&[&a, &b, &d, &through_n, &through_m], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(&d)), Ok(2));
        assert_eq!(t.progress(0, 0, 2), Ok(()));
        assert!(t.cut_short(0));
        assert_eq!(t.progress(0, 1, 2), Ok(()));
        let told = |name| {
            Some(Reroute {
                avoid: vec![node(name)],
            })
        };

        // as long as one sign is missing, everything up to N stays held
        let confirmed = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(1),
        };
        for report in [
            Cancel {
                finished: false,
                ..confirmed
            },
            Cancel {
                nothing_left: false,
                ..confirmed
            },
            Cancel {
                standing_on: None,
                ..confirmed
            },
        ] {
            assert_eq!(t.cancelled(0, report), Ok(false), "{report:?}");
            assert_eq!(t.graph().released(0), Some(2));
            assert_eq!(t.reroute_needed(1), None);
            assert_eq!(t.reroute_needed(2), told("N"));
            assert_eq!(t.clone().add(route(&through_n)), avoid(3, vec![node("N")]));
        }

        // confirmed: a stands on M and will not go to N
        assert_eq!(t.cancelled(0, confirmed), Ok(true));
        assert_eq!(t.graph().released(0), Some(1));
        assert_eq!(t.reroute_needed(1), told("M"));
        assert_eq!(t.reroute_needed(2), None);
        assert!(!before(&t, 0, 4, 2, 2), "d no longer waits at N");
        assert_eq!(t.add(route(&through_n)), Ok(3));
        assert_eq!(t.add(route(&through_m)), avoid(4, vec![node("M")]));
    }

    #[test]
    fn a_cancel_cannot_stop_where_the_robot_is_not() {
        let a = ["S", "M", "N", "Z"];
        let mut t = traffic(&[&a], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 1, 2), Ok(()));
        let on = |node| Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(node),
        };
        // behind the node last reached, beyond the one last released
        for node in [0, 3] {
            assert_eq!(t.cancelled(0, on(node)).map_err(|e| e.reached), Err(node));
        }
        assert_eq!(t.graph().released(0), Some(2));
        assert!(t.cancelled(7, on(0)).is_err());
        let unconfirmed = Cancel {
            finished: false,
            ..on(0)
        };
        assert!(t.cancelled(7, unconfirmed).is_err());
        // without a cut_short before: the confirmation alone ends the route
        assert_eq!(t.cancelled(0, on(2)), Ok(true));
        assert_eq!(t.graph().released(0), Some(2));
    }

    #[test]
    fn a_change_that_cannot_be_placed_holds_only_what_is_released() {
        // a drives S - M - N - Z with M released; b passes M after it, d passes N.
        // a is then sent to X, where e stands and stays.
        let a = ["S", "M", "N", "Z"];
        let b = ["T", "M", "U"];
        let d = ["V", "N", "W"];
        let e = ["Q", "X"];
        let to_x = ["S", "M", "X"];
        let to_r = ["S", "M", "R"];
        let through_m = ["P", "M", "O"];
        let mut t = traffic(&[&a, &b, &d, &e, &to_x, &to_r, &through_m], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(&d)), Ok(2));
        assert_eq!(t.add(route(&e)), Ok(3));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.progress(3, 0, 1), Ok(()));
        assert!(before(&t, 0, 4, 2, 2));

        assert_eq!(
            t.change(0, route(&to_x)),
            Err(NotAdded::Reroute(Reroute {
                avoid: vec![node("X")]
            }))
        );
        let told_m = Some(Reroute {
            avoid: vec![node("M")],
        });
        assert_eq!(t.graph().released(0), Some(1));
        // b, ordered after a at M, is told to re-route; d is free of a
        assert_eq!(t.reroute_needed(1), told_m);
        assert!(!before(&t, 0, 4, 2, 2));
        assert_eq!(t.reroute_needed(2), None);
        // a still holds M, and no new route may pass it
        assert_eq!(t.clone().add(route(&through_m)), avoid(4, vec![node("M")]));

        // a route that does not go on from what is released is not taken either
        assert_eq!(t.change(0, route(&["S", "N"])), Err(NotAdded::OtherRoute));
        assert_eq!(t.reroute_needed(1), told_m);

        // one that can be placed: b waits for a as before, and no longer for ever
        assert_eq!(t.change(0, route(&to_r)), Ok(()));
        assert_eq!(t.reroute_needed(1), None);
        assert!(before(&t, 0, 2, 1, 2));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.add(route(&through_m)), Ok(4));
    }

    #[test]
    fn a_refused_whole_change_leaves_the_route_as_it_was() {
        // the set-up of a_change_that_cannot_be_placed_holds_only_what_is_released
        let a = ["S", "M", "N", "Z"];
        let b = ["T", "M", "U"];
        let d = ["V", "N", "W"];
        let e = ["Q", "X"];
        let to_x = ["S", "M", "X"];
        let to_r = ["S", "M", "R"];
        let through_m = ["P", "M", "O"];
        let mut t = traffic(&[&a, &b, &d, &e, &to_x, &to_r, &through_m], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(&d)), Ok(2));
        assert_eq!(t.add(route(&e)), Ok(3));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.progress(3, 0, 1), Ok(()));
        assert!(before(&t, 0, 4, 2, 2));

        let kept = t.whole_state();
        // refused, and asked again the same: the module is as it was, a keeps its
        // route on, as taken, and b goes on waiting for it as before
        for _ in 0..2 {
            assert_eq!(
                t.change_whole(0, route(&to_x)),
                Err(NotAdded::Reroute(Reroute {
                    avoid: vec![node("X")]
                }))
            );
            assert_eq!(t.whole_state(), kept);
            assert_eq!(t.route_end(0), Some(3));
            assert_eq!(t.graph().released(0), Some(1));
            assert!(before(&t, 0, 4, 2, 2));
            assert_eq!((t.reroute_needed(0), t.reroute_needed(1)), (None, None));
        }
        // a route that is not one of the robot changes nothing
        assert_eq!(
            t.change_whole(0, route(&["S", "N"])),
            Err(NotAdded::OtherRoute)
        );
        assert_eq!(t.change_whole(7, route(&a)), Err(NotAdded::UnknownRobot(7)));
        assert_eq!(t.whole_state(), kept);

        // one that can be placed is taken as by change
        let mut plain = t.clone();
        assert_eq!(plain.change(0, route(&to_r)), Ok(()));
        assert_eq!(t.change_whole(0, route(&to_r)), Ok(()));
        assert_eq!(t.state(), plain.state());
        assert_eq!(t.route_end(0), Some(2));
    }

    #[test]
    fn under_a_horizon_a_whole_change_asks_for_the_first_part() {
        // e stands on X: a route over X is refused only if its first part reaches X
        let a = ["S", "M", "N", "Z"];
        let e = ["Q", "X"];
        let to_x = ["S", "M", "R", "X"];
        for (horizon, taken) in [(1, true), (2, false)] {
            let mut t = traffic(&[&a, &e, &to_x], &empty_map());
            t.set_claims(Claims {
                horizon: NonZeroUsize::new(horizon),
                whole_stretches: false,
            });
            assert_eq!(t.add(route(&a)), Ok(0));
            assert_eq!(t.add(route(&e)), Ok(1));
            assert_eq!(t.progress(1, 0, 1), Ok(()));
            assert_eq!(t.progress(0, 0, 1), Ok(()));
            let before = t.route_end(0);
            let answer = t.change_whole(0, route(&to_x));
            assert_eq!(answer.is_ok(), taken, "horizon {horizon}: {answer:?}");
            let end = if taken { Some(2) } else { before };
            assert_eq!(t.route_end(0), end, "horizon {horizon}");
        }
    }

    #[test]
    fn a_change_that_is_not_a_route_of_the_robot() {
        let a = ["S", "M", "N"];
        let mut t = traffic(&[&a], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.change(7, route(&a)), Err(NotAdded::UnknownRobot(7)));
        // an unknown node after what is released: only the released part is left
        assert_eq!(
            t.change(0, route(&["S", "M", "Z"])),
            Err(NotAdded::Unknown(UnknownName::Piece(edge("M-Z"))))
        );
        assert_eq!(t.progress(0, 0, 2).map_err(|e| e.released), Err(2));
        assert_eq!(t.change(0, route(&a)), Ok(()));
        assert_eq!(t.progress(0, 0, 2), Ok(()));
    }

    #[test]
    fn a_new_order_after_a_finished_route() {
        let a = ["S", "N"];
        let next = ["N", "W"];
        let b = ["T", "N", "U"];
        let through_s = ["R", "S", "Q"];
        let mut t = traffic(&[&a, &next, &b, &through_s], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        // not before it stands on the end
        assert_eq!(t.new_order(0, route(&next)), Err(NotAdded::NotAtEnd));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.new_order(0, route(&next)), Err(NotAdded::NotAtEnd));
        assert_eq!(t.progress(0, 1, 1), Ok(()));

        assert_eq!(t.new_order(0, route(&next)), Ok(()));
        // numbered from 0 again: it holds N, nothing more
        assert_eq!(t.graph().released(0), Some(0));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        // a route through N waits for it; S, which it has left, is free
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(before(&t, 0, 0, 1, 2));
        assert_eq!(t.add(route(&through_s)), Ok(2));
        assert!(t.graph().orders().iter().all(|o| o.then.robot != 2));
    }

    #[test]
    fn a_new_order_after_a_cancel_waits_for_the_confirmation() {
        // a is cancelled on S with M released; b passes M after it
        let a = ["S", "M", "N"];
        let next = ["S", "W"];
        let b = ["T", "M", "U"];
        let mut t = traffic(&[&a, &next, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(t.cut_short(0));
        assert_eq!(t.new_order(0, route(&next)), Err(NotAdded::NotAtEnd));
        assert!(t.reroute_needed(1).is_some());

        let confirmed = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(0),
        };
        assert_eq!(t.cancelled(0, confirmed), Ok(true));
        assert_eq!(t.new_order(0, route(&next)), Ok(()));
        // M was given back with the cancel: b is free of a
        assert_eq!(t.reroute_needed(1), None);
        assert!(t.graph().orders().is_empty());
    }

    #[test]
    fn a_new_order_takes_over_the_robots_waiting_for_its_node() {
        // a is cut short on N; b waits to pass N and holds T
        let a = ["S", "N", "Z"];
        let b = ["T", "N", "U"];
        let to_t = ["N", "T"];
        let away = ["N", "W"];
        let mut t = traffic(&[&a, &b, &to_t, &away], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert!(t.cut_short(0));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        let told = Some(Reroute {
            avoid: vec![node("N")],
        });
        assert_eq!(t.reroute_needed(1), told);

        // towards b, which cannot pass first: nothing beyond N is taken
        assert_eq!(t.new_order(0, route(&to_t)), avoid_new(vec![node("T")]));
        assert_eq!(t.graph().released(0), Some(0));
        assert!(before(&t, 0, 0, 1, 2));
        assert_eq!(t.reroute_needed(1), told);

        assert_eq!(t.new_order(0, route(&away)), Ok(()));
        assert_eq!(t.reroute_needed(1), None);
        assert!(before(&t, 0, 0, 1, 2), "b waits for a to leave N");
    }

    #[test]
    fn a_new_order_that_is_not_one_for_the_robot() {
        let a = ["S", "N"];
        let mut t = traffic(&[&a, &["N", "W"]], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(t.new_order(7, route(&a)), Err(NotAdded::UnknownRobot(7)));
        // does not start where it stands
        assert_eq!(t.new_order(0, route(&a)), Err(NotAdded::OtherRoute));
        // another robot type
        let large = route_of(LARGE, &["N", "W"], &["N-W"]).expect("route");
        assert_eq!(t.new_order(0, large), Err(NotAdded::OtherRoute));
        assert_eq!(
            t.new_order(0, route(&["N", "Z"])),
            Err(NotAdded::Unknown(UnknownName::Piece(edge("N-Z"))))
        );
        assert_eq!(t.graph().released(0), Some(1));
        assert_eq!(t.new_order(0, route(&["N", "W"])), Ok(()));
    }

    fn report(robot: usize, reached: usize, released: usize) -> Report {
        Report {
            robot,
            reached,
            released,
        }
    }

    #[test]
    fn a_cycle_start_removes_what_has_been_passed() {
        // b passes X after a
        let (a, b) = (["S", "X", "T"], ["U", "X", "V"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        // on X: not left yet
        assert_eq!(t.cycle_start(&[report(0, 1, 1), report(1, 0, 0)]), []);
        assert!(before(&t, 0, 2, 1, 2));
        assert_eq!(t.cycle_start(&[report(0, 2, 2)]), []);
        assert!(t.graph().orders().is_empty());
        // what is passed takes no part in a later order either
        assert_eq!(t.change(1, route(&b)), Ok(()));
        assert!(t.graph().orders().is_empty());
    }

    #[test]
    fn a_bad_report_does_not_stop_the_others() {
        let (a, b) = (["S", "X", "T"], ["U", "X", "V"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        // b further than released, and a robot there is none of, around a's report
        let bad = |robot, reached, released| BadProgress {
            robot,
            reached,
            released,
        };
        assert_eq!(
            t.cycle_start(&[report(1, 2, 1), report(0, 2, 2), report(7, 0, 0)]),
            [bad(1, 2, 1), bad(7, 0, 0)]
        );
        assert_eq!(t.graph().released(0), Some(2));
        assert_eq!(t.graph().released(1), Some(0));
        assert!(t.graph().orders().is_empty());
    }

    #[test]
    fn a_cycle_start_keeps_what_waits_for_ever() {
        // a is cut short on N, b waits to pass N
        let (a, b) = (["S", "N", "Z"], ["T", "N", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        assert!(t.cut_short(0));
        assert_eq!(t.cycle_start(&[report(0, 1, 1)]), []);
        assert!(before(&t, 0, 2, 1, 2));
        assert!(t.reroute_needed(1).is_some());
    }

    fn pass(robot: usize, piece: usize) -> Pass {
        Pass { robot, piece }
    }

    /// Two robots head on through X - M - Y; the first one added goes first.
    fn head_on() -> Traffic {
        let a = ["W", "X", "M", "Y", "Z"];
        let b = ["U", "Y", "M", "X", "V"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        t
    }

    // the conflicts of `head_on`: X, M and Y, as (piece of a, piece of b)
    const AT_X: (usize, usize) = (2, 6);
    const AT_M: (usize, usize) = (4, 4);
    const AT_Y: (usize, usize) = (6, 2);

    #[test]
    fn reverse_turns_the_whole_group_round() {
        let mut t = head_on();
        let first = t.graph().orders();
        for (p, q) in [AT_X, AT_M, AT_Y] {
            assert!(before(&t, 0, p, 1, q));
        }
        // named by the conflict in the middle, in either order of the two passes
        assert_eq!(t.reverse(pass(0, 4), pass(1, 4)), Ok(()));
        for (p, q) in [AT_X, AT_M, AT_Y] {
            assert!(before(&t, 1, q, 0, p), "piece {p}");
            assert!(!before(&t, 0, p, 1, q), "piece {p}");
        }
        assert_eq!(t.reverse(pass(1, AT_Y.1), pass(0, AT_Y.0)), Ok(()));
        assert_eq!(t.graph().orders(), first);
    }

    #[test]
    fn reverse_is_refused_once_the_robot_that_would_wait_is_released() {
        let mut t = head_on();
        // a is given X, the first conflict of the group
        assert_eq!(t.progress(0, 0, 1), Ok(()));
        let orders = t.graph().orders();
        // refused for the whole group, also when named by a conflict further on
        for (p, q) in [AT_X, AT_Y] {
            assert_eq!(
                t.reverse(pass(0, p), pass(1, q)),
                Err(Refused::Released(pass(0, AT_X.0)))
            );
            assert_eq!(t.graph().orders(), orders);
        }
    }

    #[test]
    fn reverse_is_refused_where_the_robot_going_first_would_stay() {
        // b ends on N, so it passes after a
        let (a, b) = (["S", "N", "Z"], ["T", "N"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        let orders = t.graph().orders();
        assert_eq!(
            t.reverse(pass(0, 2), pass(1, 2)),
            Err(Refused::NeverLeft(pass(1, 2)))
        );
        assert_eq!(t.graph().orders(), orders);
    }

    #[test]
    fn reverse_is_refused_when_it_closes_a_cycle() {
        // three robots, each over two of the crossings P, Q, R of a ring
        let routes = [
            ["S0", "P", "Q", "T0"],
            ["S1", "Q", "R", "T1"],
            ["S2", "R", "P", "T2"],
        ];
        let mut t = traffic(&[&routes[0], &routes[1], &routes[2]], &empty_map());
        for (i, r) in routes.iter().enumerate() {
            assert_eq!(t.add(route(r)), Ok(i));
        }
        // at Q 0 before 1, at R 1 before 2, at P 0 before 2
        let orders = t.graph().orders();
        let turned = t.reverse(pass(0, 2), pass(2, 4));
        assert!(matches!(turned, Err(Refused::Cycle(_))), "{turned:?}");
        assert_eq!(t.graph().orders(), orders);
        // Q can be turned round
        assert_eq!(t.reverse(pass(0, 4), pass(1, 2)), Ok(()));
        assert!(before(&t, 1, 2, 0, 4));
    }

    #[test]
    fn reverse_leaves_other_groups_alone() {
        // a and b cross at P and again at Q
        let a = ["A0", "P", "A1", "Q", "A2"];
        let b = ["B0", "P", "B1", "Q", "B2"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.reverse(pass(0, 2), pass(1, 2)), Ok(()));
        assert!(before(&t, 1, 2, 0, 2));
        assert!(before(&t, 0, 6, 1, 6));
    }

    #[test]
    fn reverse_needs_an_order_between_the_two_passes() {
        let mut t = head_on();
        let no_order = |a, b| Err(Refused::NoOrder(a, b));
        // no conflict between these pieces
        let (a, b) = (pass(0, 0), pass(1, 0));
        assert_eq!(t.reverse(a, b), no_order(a, b));
        assert_eq!(
            t.reverse(pass(0, 99), b),
            Err(Refused::UnknownPass(pass(0, 99)))
        );
        assert_eq!(
            t.reverse(a, pass(7, 0)),
            Err(Refused::UnknownPass(pass(7, 0)))
        );
        let own = Before {
            first: a,
            then: pass(0, 2),
        };
        assert_eq!(t.reverse(own.first, own.then), Err(Refused::SameRobot(own)));
        // a conflict that is over: a has driven past all three
        assert_eq!(t.progress(0, 4, 4), Ok(()));
        let (a, b) = (pass(0, AT_M.0), pass(1, AT_M.1));
        assert_eq!(t.reverse(a, b), no_order(a, b));
    }

    #[test]
    fn the_first_to_come_goes_first() {
        let mut t = head_on();
        let b_node = |t: &Traffic| t.graph().released(1);
        // b asks for Y first, though a was added first
        assert!(t.give_next(1));
        assert_eq!(b_node(&t), Some(1));
        for (p, q) in [AT_X, AT_M, AT_Y] {
            assert!(before(&t, 1, q, 0, p), "piece {p}");
        }
        // a can no longer have it the other way round: it waits at W
        let orders = t.graph().orders();
        assert!(!t.give_next(0));
        assert_eq!(t.graph().released(0), Some(0));
        assert_eq!(t.graph().orders(), orders);
        // b drives through; a goes on once b is past X
        for node in 2..=4 {
            assert!(t.give_next(1));
            assert_eq!(t.progress(1, node - 1, node), Ok(()));
            assert!(!t.give_next(0), "b at node {}", node - 1);
        }
        assert_eq!(t.progress(1, 4, 4), Ok(()));
        assert!(t.give_next(0));
        assert_eq!(t.graph().released(0), Some(1));
    }

    #[test]
    fn a_robot_that_is_not_held_back_changes_no_order() {
        let mut t = head_on();
        let orders = t.graph().orders();
        assert!(t.give_next(0));
        assert_eq!(t.graph().orders(), orders);
        // and b, which asks later, waits
        assert!(!t.give_next(1));
        assert_eq!(t.graph().orders(), orders);
    }

    #[test]
    fn nothing_is_given_past_the_end_of_a_route() {
        let a = ["S", "N"];
        let mut t = traffic(&[&a], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert!(t.give_next(0));
        assert!(!t.give_next(0));
        assert_eq!(t.graph().released(0), Some(1));
        assert!(!t.give_next(7));
    }

    /// a, b and c cross at X and are ordered as added.
    fn three_at_one_node() -> Traffic {
        let routes = [["A0", "X", "A1"], ["B0", "X", "B1"], ["C0", "X", "C1"]];
        let mut t = traffic(&[&routes[0], &routes[1], &routes[2]], &empty_map());
        for (i, r) in routes.iter().enumerate() {
            assert_eq!(t.add(route(r)), Ok(i));
        }
        t
    }

    #[test]
    fn all_groups_that_hold_a_robot_back_are_turned_together() {
        let mut t = three_at_one_node();
        assert!(t.give_next(2));
        assert!(before(&t, 2, 2, 0, 2));
        assert!(before(&t, 2, 2, 1, 2));
        assert!(before(&t, 0, 2, 1, 2), "a and b keep their order");
    }

    #[test]
    fn no_group_is_turned_unless_the_robot_gets_the_node() {
        let mut t = three_at_one_node();
        // b gets X before a
        assert!(t.give_next(1));
        let orders = t.graph().orders();
        // c could pass before a, but not before b: nothing changes
        assert!(!t.give_next(2));
        assert_eq!(t.graph().orders(), orders);
        assert_eq!(t.graph().released(2), Some(0));
    }

    #[test]
    fn a_robot_waits_where_turning_would_close_a_cycle() {
        let routes = [
            ["S0", "P", "Q", "T0"],
            ["S1", "Q", "R", "T1"],
            ["S2", "R", "P", "T2"],
        ];
        let mut t = traffic(&[&routes[0], &routes[1], &routes[2]], &empty_map());
        for (i, r) in routes.iter().enumerate() {
            assert_eq!(t.add(route(r)), Ok(i));
        }
        // 1 before 0 at Q; still 1 before 2 at R and 0 before 2 at P
        assert_eq!(t.reverse(pass(0, 4), pass(1, 2)), Ok(()));
        let orders = t.graph().orders();
        // 2 before 1 at R would have each wait for the next
        assert!(!t.give_next(2));
        assert_eq!(t.graph().orders(), orders);
    }

    #[test]
    fn a_robot_cannot_come_first_where_it_ends_its_route() {
        // b ends on N, so it passes after a
        let (a, b) = (["S", "N", "Z"], ["T", "N"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(!t.give_next(1));
        // a drives over N
        assert!(t.give_next(0));
        assert!(t.give_next(0));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert!(t.give_next(1));
    }

    fn released(through: usize, avoid: Option<Vec<Piece>>) -> Option<Release> {
        Some(Release {
            through,
            reroute: avoid.map(|avoid| Reroute { avoid }),
        })
    }

    #[test]
    fn a_release_turns_orders_node_by_node_up_to_the_limit() {
        // a and b cross at P and again at Q; a goes first at both
        let a = ["A0", "P", "A1", "Q", "A2"];
        let b = ["B0", "P", "B1", "Q", "B2"];
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        // b asks as far as Q: it comes first at both crossings
        assert_eq!(t.release(1, 3), released(3, None));
        assert!(before(&t, 1, 2, 0, 2));
        assert!(before(&t, 1, 6, 0, 6));
        // a limit already met gives nothing
        assert_eq!(t.release(1, 1), released(3, None));
        // not past the end of the route
        assert_eq!(t.release(1, 99), released(4, None));
        assert_eq!(t.release(7, 1), None);
    }

    #[test]
    fn a_release_stops_where_the_robot_has_to_wait() {
        let b = ["B0", "P", "B1", "Q", "B2"];
        let c = ["C0", "Q", "C1"];
        let mut t = traffic(&[&b, &c], &empty_map());
        assert_eq!(t.add(route(&b)), Ok(0));
        assert_eq!(t.add(route(&c)), Ok(1));
        // c is given Q first
        assert_eq!(t.release(1, 1), released(1, None));
        assert_eq!(t.release(0, 4), released(2, None));
    }

    #[test]
    fn a_release_says_when_the_robot_waits_for_ever() {
        let (a, b) = (["S", "N", "Z"], ["T", "M", "N", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.release(0, 1), released(1, None));
        assert!(t.cut_short(0));
        // b gets the way up to N
        assert_eq!(t.release(1, 3), released(1, Some(vec![node("N")])));
    }

    #[test]
    fn a_release_repeats_a_refused_change_until_a_route_is_taken() {
        // a is sent to X, where e stands and stays
        let a = ["S", "M", "N"];
        let e = ["Q", "X"];
        let to_x = ["S", "M", "X"];
        let to_r = ["S", "M", "R"];
        let mut t = traffic(&[&a, &e, &to_x, &to_r], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&e)), Ok(1));
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.release(1, 1), released(1, None));
        assert!(t.change(0, route(&to_x)).is_err());
        let told = released(1, Some(vec![node("X")]));
        assert_eq!(t.release(0, 2), told);
        // a change that is no route of the robot leaves the answer as it was
        assert_eq!(t.change(0, route(&["S", "N"])), Err(NotAdded::OtherRoute));
        assert_eq!(t.release(0, 2), told);

        assert_eq!(t.change(0, route(&to_r)), Ok(()));
        assert_eq!(t.release(0, 2), released(2, None));
    }

    #[test]
    fn zone_holders_name_the_others_that_hold_a_piece_inside_the_zone() {
        let a = ["A0", "A1", "A2", "A3"];
        let b = ["B0", "B1", "B2", "B3"];
        // (the names of the pieces get their numbers from the layout)
        layout(&[&a, &b]);
        let inside = BTreeMap::from([(
            SMALL,
            vec![
                node("A1"),
                edge("A1-A2"),
                node("A2"),
                node("B1"),
                edge("B1-B2"),
                node("B2"),
            ],
        )]);
        // the zone is added to the traffic module itself, before any route
        let mut t = Traffic::new(Spots::new(&layout(&[&a, &b]), &empty_map()).expect("setup"));
        assert_eq!(t.add_zone("S", "Z", &inside), Ok(()));
        assert!(
            t.add_zone("S", "Z", &inside).is_err(),
            "a zone is added once"
        );
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(
            t.zone_holders(0, "S", "Z"),
            Some(vec![]),
            "nobody holds it yet"
        );
        // b is released into the zone: a waits for b, and b is what keeps a out
        assert_eq!(t.release(1, 3), released(3, None));
        assert_eq!(t.zone_holders(0, "S", "Z"), Some(vec![1]));
        assert_eq!(
            t.zone_holders(1, "S", "Z"),
            Some(vec![]),
            "not the robot itself"
        );
        assert_eq!(t.zone_holders(0, "S", "Unknown"), None, "an unknown zone");
    }

    #[test]
    fn a_zone_is_granted_to_the_robot_released_into_it() {
        // two lanes through one zone, from node 1 to node 2
        let a = ["A0", "A1", "A2", "A3"];
        let b = ["B0", "B1", "B2", "B3"];
        // (the names of the pieces get their numbers from the layout)
        layout(&[&a, &b]);
        let inside = [
            node("A1"),
            edge("A1-A2"),
            node("A2"),
            node("B1"),
            edge("B1-B2"),
            node("B2"),
        ];
        let mut spots = Spots::new(&layout(&[&a, &b]), &empty_map()).expect("setup");
        let inside = BTreeMap::from([(SMALL, inside.to_vec())]);
        assert_eq!(spots.add_zone("S", "Z", &inside), Ok(()));
        let mut t = Traffic::new(spots);
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        let ask = |t: &Traffic, robot| t.zone_request(robot, "S", "Z");
        let (granted, queued) = (Some(ZoneAnswer::Granted), Some(ZoneAnswer::Queued));

        // asking first gives nothing
        let orders = t.graph().orders();
        assert_eq!(ask(&t, 1), queued);
        assert_eq!(t.graph().orders(), orders);
        // b is released into the zone first, so a has to wait
        assert_eq!(t.release(1, 1), released(1, None));
        assert_eq!(t.release(0, 1), released(0, None));
        assert_eq!((ask(&t, 0), ask(&t, 1)), (queued, granted));
        // granted as long as b is inside
        assert_eq!(t.release(1, 3), released(3, None));
        assert_eq!(t.progress(1, 2, 3), Ok(()));
        assert_eq!((ask(&t, 0), ask(&t, 1)), (queued, granted));
        // b is out: nothing of the zone is ahead of it, and a gets in
        assert_eq!(t.progress(1, 3, 3), Ok(()));
        assert_eq!(ask(&t, 1), queued);
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(ask(&t, 0), granted);

        assert_eq!(ask(&t, 7), None);
        assert_eq!(t.zone_request(0, "S", "Y"), None);
        assert_eq!(t.zone_request(0, "R", "Z"), None);
    }

    #[test]
    fn a_piece_is_held_from_its_release_until_it_is_left() {
        let (a, b) = (["S", "M", "N"], ["T", "U"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        let holders = |t: &Traffic| {
            [
                node("S"),
                edge("S-M"),
                node("M"),
                edge("M-N"),
                node("N"),
                node("T"),
            ]
            .map(|piece| t.holder(&piece))
        };
        let (a, b) = (Some(0), Some(1));
        // each stands on its first node
        assert_eq!(holders(&t), [a, None, None, None, None, b]);
        assert_eq!(t.release(0, 2), released(2, None));
        assert_eq!(holders(&t), [a, a, a, a, a, b]);
        // on M: what is behind is free
        assert_eq!(t.progress(0, 1, 2), Ok(()));
        assert_eq!(holders(&t), [None, None, a, a, a, b]);
        // a confirmed cancel frees what lies beyond the stop
        let stopped = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(1),
        };
        assert_eq!(t.cancelled(0, stopped), Ok(true));
        assert_eq!(holders(&t), [None, None, a, None, None, b]);
        assert_eq!(t.holder(&node("Z")), None);
    }

    const NOBODY: [usize; 0] = [];

    #[test]
    fn the_robots_that_hold_one_back_are_named() {
        let mut t = three_at_one_node();
        // X is next for each: b waits for a, c for both
        assert_eq!(t.blockers(0), NOBODY);
        assert_eq!(t.blockers(1), [0]);
        assert_eq!(t.blockers(2), [0, 1]);
        let orders = t.graph().orders();
        assert_eq!(t.blockers(2), [0, 1]);
        assert_eq!(t.graph().orders(), orders);
        // a drives through and leaves X
        assert_eq!(t.release(0, 2), released(2, None));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.blockers(1), NOBODY);
        assert_eq!(t.blockers(2), [1]);
        // nothing further, and no such robot
        assert_eq!(t.blockers(0), NOBODY);
        assert_eq!(t.blockers(7), NOBODY);
    }

    #[test]
    fn a_robot_standing_for_good_is_named_as_a_blocker() {
        let (a, b) = (["S", "X", "T"], ["X"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), avoid(1, Vec::new()));
        assert_eq!(t.blockers(0), [1]);
        assert_eq!(t.blockers(1), NOBODY);
    }

    #[test]
    fn a_route_taken_partly_goes_further_once_it_can() {
        // both end on N
        let (a, b) = (["S", "N"], ["T", "M", "N"]);
        let mut t = traffic(&[&a, &b, &["N", "W"]], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        // b is taken up to M, and a is to blame for the rest
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.route_end(1), Some(1));
        assert_eq!(t.refused_by(1), [0]);
        assert_eq!(t.release(1, 2), released(1, None));
        // no further while a ends on N, and nothing changes
        let orders = t.graph().orders();
        assert_eq!(t.release(1, 2), released(1, None));
        assert_eq!(t.graph().orders(), orders);
        assert_eq!(t.route_end(1), Some(1));
        assert_eq!(t.refused_by(1), [0]);

        // a gets a route that leaves N: the next release takes the rest of b's
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(t.new_order(0, route(&["N", "W"])), Ok(()));
        assert_eq!(t.release(1, 2), released(1, None));
        assert_eq!(t.route_end(1), Some(2));
        assert_eq!(t.refused_by(1), NOBODY);
        assert!(before(&t, 0, 0, 1, 4));
        // it waits for a to leave N, then gets it
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(t.release(1, 2), released(2, None));
    }

    #[test]
    fn a_route_of_which_nothing_can_be_taken_is_still_wanted() {
        // b stands on N, which is a's second node
        let (a, b, away) = (["S", "N", "Z"], ["N"], ["N", "W"]);
        let mut t = traffic(&[&a, &b, &away], &empty_map());
        assert_eq!(t.add(route(&b)), Ok(0));
        assert_eq!(t.add(route(&a)), avoid(1, vec![node("N")]));
        assert_eq!(t.refused_by(1), [0]);
        let told = released(0, Some(vec![node("N")]));
        assert_eq!(t.release(1, 2), told);

        assert_eq!(t.new_order(0, route(&away)), Ok(()));
        assert_eq!(t.release(1, 2), released(0, None));
        assert_eq!(t.route_end(1), Some(2));
    }

    #[test]
    fn a_new_order_of_which_nothing_can_be_taken_starts_all_the_same() {
        // a finishes on S; its next order leads to N, where b stands for now
        let (first, next) = (["R", "S"], ["S", "N", "Z"]);
        let away = ["N", "W"];
        let mut t = traffic(&[&first, &next, &away], &empty_map());
        assert_eq!(t.add(route(&first)), Ok(0));
        assert_eq!(t.add(route(&["N"])), Ok(1));
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(t.new_order(0, route(&next)), avoid_new(vec![node("N")]));
        // on the new order, numbered from 0, holding S only
        assert_eq!((t.route_end(0), t.graph().released(0)), (Some(0), Some(0)));
        assert_eq!(t.holder(&node("S")), Some(0));
        assert_eq!(t.refused_by(0), [1]);

        assert_eq!(t.new_order(1, route(&away)), Ok(()));
        assert_eq!(t.release(0, 2), released(0, None));
        assert_eq!(t.route_end(0), Some(2));
    }

    #[test]
    fn nothing_more_is_wanted_of_a_route_cut_short() {
        let (a, b) = (["S", "N"], ["T", "M", "N"]);
        let mut t = traffic(&[&a, &b, &["N", "W"]], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(t.cut_short(1));
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(t.new_order(0, route(&["N", "W"])), Ok(()));
        assert_eq!(t.release(1, 2), released(0, None));
        assert_eq!(t.route_end(1), Some(0));
    }

    /// Robots standing on the first node of each of these routes, which then all
    /// ask for their route; none of them can take any of it.
    fn all_standing(routes: &[&[&str]], map: &ConflictMap) -> Traffic {
        let mut t = traffic(routes, map);
        for (robot, r) in routes.iter().enumerate() {
            assert_eq!(t.add(route(&r[..1])), Ok(robot));
        }
        for (robot, r) in routes.iter().enumerate() {
            assert!(t.new_order(robot, route(r)).is_err());
        }
        t
    }

    #[test]
    fn a_robot_on_a_ring_is_asked_to_keep_clear_of_its_next_node() {
        // a, b and c each want the node of the next one; d wants a's
        let routes: [&[&str]; 4] = [
            &["A", "B", "T"],
            &["B", "C", "U"],
            &["C", "A", "V"],
            &["D", "A", "W"],
        ];
        let t = all_standing(&routes, &empty_map());
        assert_eq!(t.next_holder(3), Some(0));
        let ring = BTreeSet::from([0, 1, 2]);
        let all: BTreeMap<_, _> = (0..4).map(|robot| (robot, ring.clone())).collect();
        assert_eq!(t.waiting_on_rings(), all);
        let avoid = |t: &Traffic, robot| t.reroute_needed(robot).map(|r| r.avoid);
        // on the ring: the next node, not the ring's others
        assert_eq!(avoid(&t, 0), Some(vec![node("B")]));
        // behind it: only what keeps its own route from being taken
        assert_eq!(avoid(&t, 3), Some(vec![node("A")]));
    }

    /// The module with a ring through a wait inside a part. Robot 0 stands on P,
    /// first on its way to K; robot 1 is ordered after it over P to T, and robot 2
    /// after robot 1 over R. Then 0 gets 1's way to T instead, of which nothing can
    /// be taken.
    fn ring_through_an_order() -> Traffic {
        ring_through_an_order_beside(&["U", "R", "V"], &[])
    }

    /// The same with `c` as robot 2's route, which starts U, R; the layout also has
    /// what `way` uses.
    fn ring_through_an_order_beside(c: &[&str], way: &[&str]) -> Traffic {
        let (park, b) = (["P", "K"], ["R", "P", "T"]);
        let routes: [&[&str]; 6] = [&park, &b, c, &["P", "T"], &["P", "R", "Z"], way];
        let mut t = traffic(&routes, &empty_map());
        assert_eq!(t.add(route(&park[..1])), Ok(0));
        assert_eq!(t.new_order(0, route(&park)), Ok(()));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert_eq!(t.add(route(c)), Ok(2));
        // with the cut, robot 1 behind 0 at P is cut back and 0 gets its way to T
        assert_eq!(t.change(0, route(&["P", "T"])), Ok(()));
        t
    }

    #[test]
    fn a_ring_through_a_wait_inside_a_part_is_found() {
        let mut t = ring_through_an_order();
        // with the cut, 1 is cut back to end before P, which 0 holds, so no ring is
        // left: 0 got its way to T and nothing waits on a ring
        assert_eq!(t.route_end(1), Some(1));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
        assert_eq!(t.release(1, 1), released(0, None));
        // 0 is ordered to T: its way is free now
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.release(2, 1), released(0, None));
    }

    #[test]
    fn what_a_ring_asked_for_stays_until_the_robot_moves() {
        let mut t = ring_through_an_order();
        // with the cut, 0 is released to T at once: there is no ring for it to ask about
        assert_eq!(t.release(0, 1), released(1, None));
        // another way, over R: still refused, but with the cut 0 is on no ring, so
        // nothing is asked of it
        assert!(t.change(0, route(&["P", "R", "Z"])).is_err());
        assert_eq!(t.release(0, 1), released(1, None));
        assert_eq!(t.asked_here(0), []);
        // it has been released to T, so it cannot change to K any more: its route
        // is what it was released for
        assert_eq!(t.change(0, route(&["P", "K"])), Err(NotAdded::OtherRoute));
        assert_eq!(t.release(0, 1), released(1, None));
        assert!(!t.asked.contains_key(&0));
    }

    /// Robots 0 and 1 on a ring over free nodes: each way of robot 0 passes close to
    /// where robot 1 stands. M and K are free. Robot 0 is refused its way over P-M.
    fn ring_over_a_free_node() -> Traffic {
        let near = |node: &str, edge: &str| NodeConflict {
            node: node.into(),
            edge: edge.into(),
            junction_nodes: None,
            depth: 0.2,
            distance: 0.0,
        };
        let mut map = empty_map();
        map.node_pairs.push(NodeTypePair {
            type_node: SMALL_NAME.into(),
            type_edge: SMALL_NAME.into(),
            conflicts: vec![near("P", "Q-K"), near("Q", "P-M")],
        });
        let t = all_standing(&[&["P", "M"], &["Q", "K"]], &map);
        assert_eq!(t.next_holder(0), None);
        let both = BTreeSet::from([0, 1]);
        assert_eq!(
            t.waiting_on_rings(),
            BTreeMap::from([(0, both.clone()), (1, both)])
        );
        t
    }

    /// Robot 0 stands on A and wants A-X; robot 1 waits behind it on A, its route
    /// A-B-C not yet released beyond A. Robot 0's new route A-B-C is refused by robot
    /// 1's order on B and C; robot 1 is cut back to A, and robot 0 gets its way.
    fn front_and_behind_on_a() -> Traffic {
        let routes: [&[&str]; 2] = [&["A", "X", "B", "C"], &["Y", "A", "B", "C"]];
        let mut t = traffic(&routes, &empty_map());
        assert_eq!(t.add(route(&["A"])), Ok(0));
        assert_eq!(t.add(route(&["Y"])), Ok(1));
        assert_eq!(t.new_order(0, route(&["A", "X"])), Ok(()));
        assert_eq!(t.new_order(1, route(&["Y", "A", "B", "C"])), Ok(()));
        assert_eq!(t.route_end(1), Some(3));
        t
    }

    #[test]
    fn a_front_robot_refused_by_one_behind_it_gets_its_way_after_the_cut() {
        let mut t = front_and_behind_on_a();
        assert_eq!(t.change(0, route(&["A", "B", "C"])), Ok(()));
        assert_eq!(t.route_end(0), Some(2));
        // robot 1 is cut back to the node it waits at, and keeps its wanted route
        assert_eq!(t.route_end(1), Some(1));
        assert!(!t.refused.contains_key(&0));
    }

    #[test]
    fn a_repeated_ask_after_the_cut_is_answered_without_another_cut() {
        let mut t = front_and_behind_on_a();
        assert_eq!(t.change(0, route(&["A", "B", "C"])), Ok(()));
        // robot 1 takes its way again, after robot 0, and asking again changes nothing
        let _ = t.release(1, 3);
        assert_eq!(t.change(0, route(&["A", "B", "C"])), Ok(()));
        assert_eq!(t.route_end(0), Some(2));
    }

    #[test]
    fn a_robot_behind_released_past_the_shared_node_is_not_cut() {
        let mut t = front_and_behind_on_a();
        // robot 0 gets past A (released to X), and robot 1 is released through C
        assert!(t.progress(0, 1, 1).is_ok());
        let _ = t.release(1, 3);
        assert_eq!(t.graph().released(1), Some(3));
        // as if robot 0's last attempt had been refused by robot 1: robot 1 has been
        // released past the node where it waits for robot 0, so it is not cut
        t.watched.note_refused_by(0, vec![1]);
        assert!(!t.cut_behind(0));
        assert_eq!(t.route_end(1), Some(3));
    }

    /// The same layout as [`front_and_behind_on_a`], with `whole_stretches` on: a cut
    /// could end robot 1's part inside a stretch, so none is made, and the refused
    /// change stays refused.
    #[test]
    fn with_whole_stretches_no_robot_is_cut_back() {
        let routes: [&[&str]; 2] = [&["A", "X", "B", "C"], &["Y", "A", "B", "C"]];
        let mut t = traffic(&routes, &empty_map());
        t.set_claims(Claims {
            horizon: None,
            whole_stretches: true,
        });
        assert_eq!(t.add(route(&["A"])), Ok(0));
        assert_eq!(t.add(route(&["Y"])), Ok(1));
        assert_eq!(t.new_order(0, route(&["A", "X"])), Ok(()));
        assert_eq!(t.new_order(1, route(&["Y", "A", "B", "C"])), Ok(()));
        assert_eq!(t.route_end(1), Some(3));
        assert!(matches!(
            t.change(0, route(&["A", "B", "C"])),
            Err(NotAdded::Reroute(_))
        ));
        // robot 1 keeps its whole route: it was not cut back
        assert_eq!(t.route_end(1), Some(3));
    }

    /// A robot cut back takes its part again on its next ask, once the robot ahead has
    /// moved on: robot 1 is cut back to Y, and its next release takes Y and A again.
    /// It goes no further: robot 0 also ends at C, so the rest of robot 1's route is
    /// refused ("avoid C"). Were the cut to leave the wanted route out, the robot would
    /// stay at Y and the last assert would fail.
    #[test]
    fn a_cut_robot_takes_its_part_again_on_its_next_ask() {
        let mut t = front_and_behind_on_a();
        assert_eq!(t.change(0, route(&["A", "B", "C"])), Ok(()));
        assert_eq!(t.route_end(1), Some(1));
        assert!(t.progress(0, 1, 2).is_ok());
        assert!(t.progress(0, 2, 2).is_ok());
        let _ = t.release(1, 3);
        assert_eq!(t.route_end(1), Some(2));
    }

    #[test]
    fn after_the_cut_the_two_robots_never_hold_the_same_node() {
        let mut t = front_and_behind_on_a();
        assert_eq!(t.change(0, route(&["A", "B", "C"])), Ok(()));
        // robot 0 stands on A, robot 1 on Y before it: robot 1 is not released onto A
        // while robot 0 holds it, and robot 0 holds A, B and C
        assert_eq!(t.release(0, 2).map(|r| r.through), Some(2));
        assert_eq!(t.release(1, 1).map(|r| r.through), Some(0));
        // robot 0 gets to B: A is free, and robot 1 is released onto it
        assert!(t.progress(0, 1, 2).is_ok());
        assert_eq!(t.release(1, 1).map(|r| r.through), Some(1));
    }

    #[test]
    fn a_ring_over_a_free_node_goes_by_who_refuses() {
        let mut t = ring_over_a_free_node();
        // the next node, and the way that was refused: a ring wish keeps both
        let asked = t.release(0, 2).and_then(|r| r.reroute);
        assert_eq!(asked.map(|r| r.avoid), Some(vec![node("M"), edge("P-M")]));
    }

    #[test]
    fn a_ring_wish_keeps_the_refused_way_after_the_next_node() {
        let mut t = ring_over_a_free_node();
        let asked = t.release(0, 2).and_then(|r| r.reroute).unwrap();
        // the ring node comes first, then what was refused, not dropped for it
        assert_eq!(asked.avoid.first(), Some(&node("M")));
        assert!(asked.avoid.contains(&edge("P-M")));
        assert_eq!(asked.avoid.len(), 2);
    }

    #[test]
    fn waiting_for_a_robot_that_waits_for_nobody_is_no_ring() {
        let (a, b) = (["P", "Q", "R"], ["Q"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&b)), Ok(0));
        assert_eq!(t.add(route(&a[..1])), Ok(1));
        assert!(t.new_order(1, route(&a)).is_err());
        assert_eq!(t.next_holder(1), Some(0));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
    }

    // The ring query's answer is kept: in each of the following tests a query
    // leaves an answer, then one write changes what the next must say.

    /// The ring answer in which these robots come to the ring of `ring`.
    fn behind(robots: &[usize], ring: &[usize]) -> BTreeMap<usize, BTreeSet<usize>> {
        let ring: BTreeSet<usize> = ring.iter().copied().collect();
        robots.iter().map(|&robot| (robot, ring.clone())).collect()
    }

    /// Robots 0 to 2 stand on a ring, each wanting the node of the next one. Robot
    /// 3 stands on D and wants M, which is free: its way there passes close to A,
    /// where robot 0 stands, and so does the way D - N. The layout also has what
    /// the routes in `more` use.
    fn behind_a_ring_for_a_free_node(more: &[&[&str]], claims: Claims) -> Traffic {
        let near = |edge: &str| NodeConflict {
            node: "A".into(),
            edge: edge.into(),
            junction_nodes: None,
            depth: 0.2,
            distance: 0.0,
        };
        let mut map = empty_map();
        map.node_pairs.push(NodeTypePair {
            type_node: SMALL_NAME.into(),
            type_edge: SMALL_NAME.into(),
            conflicts: vec![near("D-M"), near("D-N")],
        });
        let ways: [&[&str]; 3] = [&["A", "B", "T"], &["B", "C", "U"], &["C", "A", "V"]];
        let base: [&[&str]; 2] = [&["S", "D", "M", "W"], &["D", "N", "X"]];
        let mut t = traffic(&[&ways[..], &base[..], more].concat(), &map);
        t.set_claims(claims);
        for (robot, r) in ways.iter().enumerate() {
            assert_eq!(t.add(route(&r[..1])), Ok(robot));
        }
        for (robot, r) in ways.iter().enumerate() {
            assert!(t.new_order(robot, route(r)).is_err());
        }
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
        t
    }

    /// [`behind_a_ring_for_a_free_node`] with robot 3 there and refused.
    fn refused_for_a_free_node(more: &[&[&str]]) -> Traffic {
        let mut t = behind_a_ring_for_a_free_node(more, Claims::default());
        assert_eq!(t.add(route(&["D"])), Ok(3));
        assert!(t.new_order(3, route(&["D", "M"])).is_err());
        assert_eq!(t.refused_by(3), [0]);
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2, 3], &[0, 1, 2]));
        t
    }

    #[test]
    fn a_kept_ring_answer_goes_with_a_route_cut_short() {
        let mut t = refused_for_a_free_node(&[]);
        assert!(t.cut_short(0));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
    }

    #[test]
    fn a_kept_ring_answer_goes_with_a_confirmed_cancel() {
        let mut t = refused_for_a_free_node(&[]);
        let stopped = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(0),
        };
        assert_eq!(t.cancelled(0, stopped), Ok(true));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
    }

    #[test]
    fn a_kept_ring_answer_goes_with_a_new_robot_and_a_new_order() {
        let (c, way) = (["U", "R", "V", "X"], ["Q", "V", "Y"]);
        let mut t = ring_through_an_order_beside(&c, &way);
        // with the cut there is no ring left for anything to wait on
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
        let mut ordered = t.clone();
        // a new robot, which waits behind robot 2 at V: still no ring
        assert_eq!(t.add(route(&way)), Ok(3));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
        // the same by a new order of a robot that stood there before
        assert_eq!(ordered.add(route(&way[..1])), Ok(3));
        assert_eq!(ordered.waiting_on_rings(), BTreeMap::new());
        assert_eq!(ordered.new_order(3, route(&way)), Ok(()));
        assert_eq!(ordered.waiting_on_rings(), BTreeMap::new());
    }

    #[test]
    fn a_kept_ring_answer_goes_with_orders_turned_round() {
        let (c, way) = (["U", "R", "V", "X"], ["Q", "V", "Y"]);
        let mut t = ring_through_an_order_beside(&c, &way);
        // with the cut, robot 3 waits behind 2 at V, on no ring
        assert_eq!(t.add(route(&way)), Ok(3));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
        // turned round, robot 3 goes first at V: still on no ring
        let mut by_hand = t.clone();
        let at_v = |robot, piece| Pass { robot, piece };
        assert_eq!(by_hand.reverse(at_v(2, 4), at_v(3, 2)), Ok(()));
        assert_eq!(by_hand.waiting_on_rings(), BTreeMap::new());
        // the same when it asks for the node
        assert!(t.give_next(3));
        assert_eq!(t.waiting_on_rings(), BTreeMap::new());
    }

    #[test]
    fn a_kept_ring_answer_goes_with_a_robot_that_stays_for_an_unknown_name() {
        let mut t = refused_for_a_free_node(&[]);
        // a robot appears on M, with a way on that the layout does not have
        let added = t.add(route(&["M", "nowhere"]));
        assert!(matches!(added, Err(NotAdded::Standing { robot: 4, .. })));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
    }

    #[test]
    fn a_kept_ring_answer_goes_with_a_node_given_and_with_progress() {
        let way = ["E", "M", "F"];
        let mut t = refused_for_a_free_node(&[&way]);
        assert_eq!(t.add(route(&way)), Ok(4));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2, 3], &[0, 1, 2]));
        // robot 4 gets M: robot 3 now waits for it, who waits for nobody
        assert!(t.give_next(4));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
        assert!(t.give_next(4));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
        // it has left M
        assert_eq!(t.progress(4, 2, 2), Ok(()));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2, 3], &[0, 1, 2]));
    }

    #[test]
    fn a_kept_ring_answer_goes_with_who_refuses() {
        let one = Claims {
            horizon: NonZeroUsize::new(1),
            whole_stretches: false,
        };
        let mut t = behind_a_ring_for_a_free_node(&[], one);
        assert_eq!(t.add(route(&["S", "D", "M", "W"])), Ok(3));
        assert!(t.give_next(3));
        assert_eq!(t.progress(3, 1, 1), Ok(()));
        // at the end of its part, nothing has refused it yet
        assert_eq!(t.refused_by(3), NOBODY);
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
        // taking more fails for robot 0
        assert_eq!(t.release(3, 2), released(1, None));
        assert_eq!(t.refused_by(3), [0]);
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2, 3], &[0, 1, 2]));
    }

    #[test]
    fn a_kept_ring_answer_goes_with_another_refused_new_order() {
        let way = ["N", "Z"];
        let mut t = refused_for_a_free_node(&[&way]);
        assert_eq!(t.add(route(&way)), Ok(4));
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2, 3], &[0, 1, 2]));
        // refused by robot 0 as before, but the node it wants now is robot 4's
        assert!(t.new_order(3, route(&["D", "N", "X"])).is_err());
        assert_eq!(t.refused_by(3), [0]);
        assert_eq!(t.waiting_on_rings(), behind(&[0, 1, 2], &[0, 1, 2]));
    }

    #[test]
    fn cutting_short_where_nobody_waits() {
        let a = ["S", "N", "Z"];
        let mut t = traffic(&[&a], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        // nothing released: the route is the node the robot stands on
        assert!(t.cut_short(0));
        assert_eq!(t.progress(0, 0, 1).map_err(|e| e.released), Err(1));
        assert_eq!(t.reroute_needed(0), None);
        assert!(!t.cut_short(7));
        assert_eq!(t.reroute_needed(7), None);
    }

    #[test]
    fn two_routes_ending_on_the_same_node() {
        let (a, b) = (["S", "N"], ["T", "N"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), avoid(1, vec![node("N")]));
    }

    #[test]
    fn two_routes_ending_on_conflicting_nodes() {
        // N and P are too close: standing on one is in the way of driving to the other
        let (a, b) = (["V", "N"], ["W", "P"]);
        let near = |node: &str, edge: &str| NodeConflict {
            node: node.into(),
            edge: edge.into(),
            junction_nodes: None,
            depth: 0.2,
            distance: 0.0,
        };
        let mut map = empty_map();
        map.node_pairs.push(NodeTypePair {
            type_node: SMALL_NAME.into(),
            type_edge: SMALL_NAME.into(),
            conflicts: vec![near("N", "W-P"), near("P", "V-N")],
        });
        let mut t = traffic(&[&a, &b], &map);
        assert_eq!(t.add(route(&a)), Ok(0));
        // the way into P is what meets the robot standing on N
        assert_eq!(t.add(route(&b)), avoid(1, vec![edge("W-P")]));
    }

    #[test]
    fn a_robot_standing_on_the_way_goes_first_if_it_gets_away() {
        let (a, b) = (["S", "M", "Y"], ["M", "Y", "Q"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(before(&t, 1, 0, 0, 2));
    }

    #[test]
    fn a_robot_standing_on_the_way_cannot_come_towards_the_other() {
        let (a, b) = (["S", "M", "Y"], ["M", "S", "Q"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), avoid(1, vec![node("S")]));
    }

    #[test]
    fn two_robots_standing_on_one_node_are_refused() {
        let a = ["N"];
        let mut t = traffic(&[&a], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        // nothing a route could avoid
        assert_eq!(t.add(route(&a)), avoid_beside(1, Vec::new(), vec![0]));
        // the first one has the node
        assert_eq!(t.holder(&node("N")), Some(0));
    }

    #[test]
    fn a_refused_robot_stays_and_blocks_its_node() {
        // b appears on X, which a is to pass
        let (a, b, away) = (["S", "X", "T"], ["X"], ["X", "U"]);
        let mut t = traffic(&[&a, &b, &away], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), avoid(1, Vec::new()));
        assert_eq!(t.holder(&node("X")), Some(1));
        // a is not released into X, and is told to take another way
        assert_eq!(t.release(0, 2), released(0, Some(vec![node("X")])));
        assert_eq!(t.holder(&node("X")), Some(1));

        // b is told to re-route until a route of it is taken
        let told = released(0, Some(Vec::new()));
        assert_eq!(t.release(1, 1), told);
        assert_eq!(t.change(1, route(&["X", "Z"])).map_err(|_| ()), Err(()));
        assert_eq!(t.release(1, 1), told);

        // with a new route b gets away, and a follows once it has left X
        assert_eq!(t.change(1, route(&away)), Ok(()));
        assert_eq!(t.release(0, 2), released(0, None));
        assert_eq!(t.release(1, 1), released(1, None));
        assert_eq!(t.progress(1, 1, 1), Ok(()));
        assert_eq!(t.release(0, 2), released(2, None));
    }

    #[test]
    fn a_robot_released_there_is_named_and_cannot_be_held_back() {
        // a has X already when b appears on it; c has not
        let (a, b, c) = (["S", "X", "T"], ["X"], ["U", "X", "V"]);
        let mut t = traffic(&[&a, &c, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&c)), Ok(1));
        assert_eq!(t.release(0, 1), released(1, None));
        let named = avoid_beside(2, Vec::new(), vec![0]);
        assert_eq!(t.clone().add(route(&b)), named);
        assert_eq!(
            named.map_err(|e| e.to_string()),
            Err(
                "robot 2 stays on its first node: the route cannot be placed, avoid; \
                 released there already: robot 0"
                    .into()
            )
        );
        assert!(t.add(route(&b)).is_err());
        assert!(!before(&t, 2, 0, 0, 2));
        assert!(before(&t, 2, 0, 1, 2));
        assert_eq!(t.reroute_needed(1).map(|r| r.avoid), Some(vec![node("X")]));

        // the controller cancels a, which stops before X
        let stopped = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(0),
        };
        assert_eq!(t.cancelled(0, stopped), Ok(true));
        assert_eq!(t.holder(&node("X")), Some(2));
    }

    #[test]
    fn a_robot_that_has_left_the_node_is_not_named() {
        let (a, b) = (["S", "X", "T"], ["X"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.add(route(&b)), Ok(1));
    }

    /// Robot 1 is to follow robot 0 through X and is held back while robot 0 holds
    /// it; robot 2 is nowhere near. Its attempts are two: to take more of its route,
    /// of which nothing is left, and to get its next node.
    fn held_back_and_a_stranger() -> Traffic {
        let (a, b, c) = (["W", "X", "Y"], ["Z", "X", "V"], ["P", "Q", "R"]);
        let mut t = traffic(&[&a, &b, &c], &empty_map());
        for (robot, route_of) in [a, b, c].iter().enumerate() {
            assert_eq!(t.add(route(route_of)), Ok(robot));
        }
        assert_eq!(t.release(0, 1).map(|r| r.through), Some(1));
        assert_eq!(t.release(2, 1).map(|r| r.through), Some(1));
        assert_eq!(t.release(1, 9).map(|r| r.through), Some(0));
        t
    }

    /// How many of its attempts robot 1 skips when it asks for releases, and how far
    /// it is then released.
    fn asks_again(t: &mut Traffic) -> (usize, usize) {
        let before = t.skipped();
        let through = t.release(1, 9).expect("a robot").through;
        (t.skipped() - before, through)
    }

    #[test]
    fn a_failed_attempt_waits_for_what_concerns_it() {
        let mut t = held_back_and_a_stranger();
        assert_eq!(asks_again(&mut t), (2, 0));
        // a robot it has not looked at goes on
        assert_eq!(t.progress(2, 1, 1), Ok(()));
        assert_eq!(asks_again(&mut t), (2, 0));
        // the robot it waits for goes on, but not far enough to leave X
        assert_eq!(t.progress(0, 1, 1), Ok(()));
        assert_eq!(asks_again(&mut t), (2, 0));
        // now it leaves X: the next node is asked for again, and given
        assert_eq!(t.release(0, 2).map(|r| r.through), Some(2));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(asks_again(&mut t), (1, 2));
    }

    #[test]
    fn after_a_release_past_an_order_every_progress_counts() {
        let mut t = held_back_and_a_stranger();
        // a report the module itself cannot cause: X is released to both
        assert_eq!(t.progress(1, 0, 1), Ok(()));
        assert_eq!(asks_again(&mut t), (0, 2));
        assert_eq!(asks_again(&mut t), (1, 2));
        assert_eq!(asks_again(&mut t), (2, 2));
        assert_eq!(t.progress(2, 1, 1), Ok(()));
        assert_eq!(asks_again(&mut t), (0, 2));
    }

    #[test]
    fn after_a_release_past_an_order_going_ahead_can_close_a_cycle() {
        let (a, b) = (["S", "X", "W", "A"], ["T", "X", "W", "B"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(before(&t, 0, 2, 1, 2));
        // a report the module itself cannot cause: b is released X before a
        assert_eq!(t.progress(1, 0, 1), Ok(()));
        // b cannot wait behind a at X any more, so it would go first in the whole
        // group, against the order that is still there at X
        by_loop::take_counts();
        assert_eq!(t.change(1, route(&b)), avoid_new(Vec::new()));
        assert_eq!(by_loop::take_counts().ahead_closes, 1);
        assert_eq!(t.refused_by(1), [0; 0]);
        assert_eq!(t.route_end(1), Some(1));
        assert!(before(&t, 0, 2, 1, 2));
        assert!(!before(&t, 1, 4, 0, 4));
    }

    #[test]
    fn a_pass_that_is_over_takes_no_part() {
        let (a, b) = (["S", "M", "Y"], ["M", "Q"]);
        let mut t = traffic(&[&a, &b], &empty_map());
        assert_eq!(t.add(route(&a)), Ok(0));
        assert_eq!(t.progress(0, 2, 2), Ok(()));
        assert_eq!(t.add(route(&b)), Ok(1));
        assert!(!before(&t, 0, 2, 1, 0));
    }

    #[test]
    fn unknown_names_are_reported_without_other_robots() {
        let mut t = traffic(&[&["A"]], &empty_map());
        let unknown = NotAdded::Unknown(UnknownName::Piece(node("Z")));
        assert_eq!(t.add(route(&["Z"])), Err(unknown));
        assert_eq!(t.holder(&node("A")), None);
        // with a first node that is known, the robot is kept on it
        let unknown = NotAdded::Unknown(UnknownName::Piece(edge("A-Z")));
        let kept = NotAdded::Standing {
            robot: 0,
            why: Box::new(unknown),
            released_there: Vec::new(),
        };
        assert_eq!(t.add(route(&["A", "Z"])), Err(kept));
        assert_eq!(t.holder(&node("A")), Some(0));
    }
}
