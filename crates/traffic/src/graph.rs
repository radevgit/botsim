//! The order graph (D1, D4): who passes first where, kept free of cycles.
//!
//! Each robot has two events per node `k` of its route: node `k` is **released**
//! to it (with the edge before it), and it **reaches** node `k`. Its own events
//! come in order: released `k` before released `k + 1` and before reached `k`;
//! reached `k` before reached `k + 1`.
//!
//! "A passes piece `p` before B passes piece `q`" says: B gets `q` released only
//! after A has left `p`, that is after A has reached the node that follows `p`.
//! While these edges form no cycle, some robot can always go on, so there is no
//! deadlock; and every conflict that has an order is free of collisions. This holds
//! for the parts of the routes that are ordered only: robots can still wait for good
//! at the ends of the parts taken (see [`crate::traffic`]).
//!
//! What is released stays: no new order may make a robot wait for a piece it has
//! already been given (D4). At the end of its route a robot stays, so that pass is
//! never over and is always the last one at its spot.
//!
//! # How the orders are kept
//!
//! By pair of robots, the one that goes first and the one that waits. A graph is
//! copied for every attempt to change it, so the copies share these pairs until one
//! of them writes: a copy costs what the robots' progress and two pointers per robot
//! cost, however many orders there are, and later a copy of each pair that is
//! changed.
//!
//! # What the search for a cycle follows
//!
//! Between two robots an order says: B gets node `t` only after A has reached node
//! `f`. It is **implied** by one that waits for no earlier arrival of A, `f2 ≥ f`,
//! and holds back no later release of B, `t2 ≤ t`: A reaches `f` before it reaches
//! `f2`, and B is released `t2` before `t`. The orders that nothing implies form a
//! **staircase**: by rising `f` their `t` rises too (of several orders with one `f`
//! and `t`, one step stands for all). The graph keeps it for every pair, beside all
//! the orders, of which any may become a step again when others are removed. Left
//! out are the orders that wait for the node a route ends on: no progress on that
//! route meets them and no search follows them, so they must not stand for any
//! other.
//!
//! A search only asks whether some arrival comes after some release. It keeps for
//! each robot the first node from which on everything is known to come after. When
//! that node of A moves down to `n`, the arrivals newly covered, from `n` to some
//! `u`, may hold back releases of B; all that follows from them over their orders to
//! B is everything of B from the smallest `t` among them on. No order holds back a
//! node past the end of a route, so `u` lies on the route. The first step with
//! `f ≥ n` has the smallest `t` of all orders with an arrival from `n` on. If its
//! `f ≤ u`, it is one of the new orders, and following it covers what following all
//! of them would. If its `f > u`, it belongs to an arrival that was covered before
//! and was followed then, and no new order holds back an earlier release. So the
//! search covers what a search over every order covers, and answers the same.
//!
//! Like such a search it follows only orders whose arrival it has newly covered, and
//! those arrivals are all still to come, so it comes to no order that is met (what
//! `retry.rs` relies on).
//!
//! # One search for many orders that make one robot wait
//!
//! When a route is placed, the robot is to wait in many groups of orders, and each
//! group is taken only if none of its orders closes a cycle: if its arrival does not
//! come after the release it holds back. All those releases are one robot's. Write
//! R(t) for all that comes after its release of node `t`.
//!
//! **An order that closes no cycle, once taken, changes no R(t).** Say it holds back
//! `u` until `x` has arrived; that arrival is not in R(u). A way from release `t`
//! over taken orders comes to the first of them, say this one, over the orders there
//! were before: it reaches `x`'s arrival. If `u ≤ t`, release `u` comes before
//! release `t` and so before that arrival, which was ruled out. So `u > t`, and
//! release `u` was in R(t) already. The same holds for the next taken order on the
//! way. So every order can be judged by the graph as it was before the first group,
//! and the first group that closes a cycle there, with its first such order, is the
//! one that taking them in turn would stop at. This asks nothing of the graph or of
//! the reports.
//!
//! R(t) holds R(t + 1). So the search takes the releases from the latest to the
//! earliest and keeps what it has covered: each is added to a coverage that is
//! complete, so what is said above of the staircases holds, and once release `t` is
//! added, what is covered is R(t).

use std::cmp::Reverse;
use std::collections::BTreeSet;
use std::error::Error;
use std::fmt;
use std::hash::{Hash, Hasher};
use std::ops::RangeInclusive;
use std::sync::Arc;

use crate::groups::Route;

/// One piece of one robot's route.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Pass {
    /// The number [`OrderGraph::add_robot`] gave.
    pub robot: usize,
    /// Index of the piece in the route (the `sequenceId`).
    pub piece: usize,
}

/// `first` is over before `then` begins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Before {
    pub first: Pass,
    pub then: Pass,
}

/// Why an order is not taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    /// There is no such robot or its route has no such piece.
    UnknownPass(Pass),
    /// Both passes are of the same robot.
    SameRobot(Before),
    /// The pass is at the end of its robot's route: the robot never leaves it, so
    /// nothing can come after it.
    NeverLeft(Pass),
    /// The robot that would have to wait has already been given the piece.
    Released(Pass),
    /// With this order the robots would wait for each other.
    Cycle(Before),
    /// There is no order between these two passes that could be turned round: they
    /// do not conflict, one is over, or none was given.
    NoOrder(Pass, Pass),
}

/// Progress that cannot be: past the end of the route, further than released, or
/// less than before.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BadProgress {
    /// The number of the robot.
    pub robot: usize,
    /// The node index reported as reached.
    pub reached: usize,
    /// The node index reported as released.
    pub released: usize,
}

impl fmt::Display for BadProgress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "robot {} cannot be at node {} with node {} released",
            self.robot, self.reached, self.released
        )
    }
}

impl Error for BadProgress {}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let pass = |p: &Pass| format!("piece {} of robot {}", p.piece, p.robot);
        match self {
            Refused::UnknownPass(p) => write!(f, "there is no {}", pass(p)),
            Refused::SameRobot(b) => {
                write!(f, "robot {} cannot be ordered with itself", b.first.robot)
            }
            Refused::NeverLeft(p) => {
                write!(f, "{} is never left, nothing can follow it", pass(p))
            }
            Refused::Released(p) => write!(f, "{} is already released", pass(p)),
            Refused::Cycle(b) => write!(
                f,
                "{} before {} would be a deadlock",
                pass(&b.first),
                pass(&b.then)
            ),
            Refused::NoOrder(a, b) => {
                write!(f, "there is no order between {} and {}", pass(a), pass(b))
            }
        }
    }
}

impl Error for Refused {}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Moment {
    Released(usize),
    Reached(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct Event {
    robot: usize,
    moment: Moment,
}

/// How long a robot's route is and how far it is, as node indices.
#[derive(Debug, Clone, Copy, Hash)]
struct Progress {
    last: usize,
    reached: usize,
    released: usize,
}

impl Progress {
    /// The index of the piece, if the route has it.
    fn has(&self, piece: usize) -> bool {
        piece <= 2 * self.last
    }

    /// The node the robot must reach to have left the piece. Beyond `last` for the
    /// node the route ends on.
    fn leaves_at(piece: usize) -> usize {
        piece / 2 + 1
    }

    /// The node whose release gives the robot the piece: an edge is released with
    /// the node it leads to.
    fn given_with(piece: usize) -> usize {
        piece.div_ceil(2)
    }
}

/// Of a piece of a route: the node the robot must reach to have left it, and the
/// node whose release gives the robot the piece.
pub(crate) fn nodes_of(piece: usize) -> (usize, usize) {
    (Progress::leaves_at(piece), Progress::given_with(piece))
}

/// The event an order waits for, and the one that waits.
fn events(order: Before) -> (Event, Event) {
    let from = Event {
        robot: order.first.robot,
        moment: Moment::Reached(Progress::leaves_at(order.first.piece)),
    };
    let to = Event {
        robot: order.then.robot,
        moment: Moment::Released(Progress::given_with(order.then.piece)),
    };
    (from, to)
}

/// The order of piece `p` of robot `first` before piece `q` of robot `then`.
fn before(first: usize, p: usize, then: usize, q: usize) -> Before {
    Before {
        first: Pass {
            robot: first,
            piece: p,
        },
        then: Pass {
            robot: then,
            piece: q,
        },
    }
}

/// An order between two given robots, by nodes: the one that waits gets node
/// `released` only after the first has reached node `reached`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Step {
    reached: usize,
    released: usize,
}

impl Step {
    /// Of the order of piece `p` of the first before piece `q` of the other.
    fn of(p: usize, q: usize) -> Step {
        Step {
            reached: Progress::leaves_at(p),
            released: Progress::given_with(q),
        }
    }
}

/// The order of piece `p` of the first robot of a pair before piece `q` of the
/// other, spread over 64 bits: the finishing steps of SplitMix64, fixed and without
/// a seed. Each step can be undone, so two orders of pieces below 2³² never give
/// the same value (a route that long does not fit in memory).
fn spread(p: usize, q: usize) -> u64 {
    let mut x = (p as u64).rotate_left(32) ^ q as u64;
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// The orders in which one robot goes first and one other waits. Which robots these
/// are, the place of the pair in the graph tells. A pair in a graph has an order.
#[derive(Debug, Clone, Default)]
struct Pair {
    /// Each as (piece of the first robot, piece that waits), sorted. So the nodes by
    /// which the first robot leaves its pieces never fall along the list.
    by_first: Vec<(usize, usize)>,
    /// The same as (piece that waits, piece of the first), sorted. So the nodes
    /// whose release they hold back never fall along it.
    by_then: Vec<(usize, usize)>,
    /// The staircase (see the module text): both fields rise from step to step.
    stair: Vec<Step>,
    /// The sum of [`spread`] over the orders, wrapping round: what the checksum of
    /// the graph takes of them. It follows from the orders alone.
    digest: u64,
}

impl Pair {
    fn has(&self, p: usize, q: usize) -> bool {
        self.by_first.binary_search(&(p, q)).is_ok()
    }

    /// Put in an order, if it is not there. The route of the first robot ends at node
    /// `last`.
    fn insert(&mut self, p: usize, q: usize, last: usize) {
        if let Err(at) = self.by_first.binary_search(&(p, q)) {
            self.by_first.insert(at, (p, q));
            self.digest = self.digest.wrapping_add(spread(p, q));
        }
        if let Err(at) = self.by_then.binary_search(&(q, p)) {
            self.by_then.insert(at, (q, p));
        }
        let step = Step::of(p, q);
        if step.reached <= last {
            self.add_step(step);
        }
    }

    /// Take a new order into the staircase, unless a step there implies it.
    fn add_step(&mut self, new: Step) {
        // of the steps with no earlier arrival, the first has the earliest release
        let at = self.stair.partition_point(|s| s.reached < new.reached);
        let next = self.stair.get(at).copied();
        if next.is_some_and(|s| s.released <= new.released) {
            return;
        }
        // those the new one implies: the ones just before with no earlier release,
        // and one with the same arrival
        let earlier = self.stair.get(..at).unwrap_or_default();
        let from = earlier.partition_point(|s| s.released < new.released);
        let to = at + usize::from(next.is_some_and(|s| s.reached == new.reached));
        self.stair.splice(from..to, [new]);
    }

    /// Keep only the orders that `stays` names, by their two pieces, and make the
    /// staircase anew.
    fn retain(&mut self, stays: impl Fn(usize, usize) -> bool, last: usize) {
        let digest = &mut self.digest;
        self.by_first.retain(|&(p, q)| {
            let stays = stays(p, q);
            if !stays {
                *digest = digest.wrapping_sub(spread(p, q));
            }
            stays
        });
        self.by_then.retain(|&(q, p)| stays(p, q));
        self.rebuild(last);
    }

    /// The staircase from the orders. The route of the first robot ends at node
    /// `last`.
    fn rebuild(&mut self, last: usize) {
        self.stair.clear();
        // from the latest arrival to the earliest: a step needs an earlier release
        // than every one found so far
        for &(p, q) in self.by_first.iter().rev() {
            let step = Step::of(p, q);
            if step.reached > last {
                continue;
            }
            match self.stair.last_mut() {
                Some(found) if found.released <= step.released => {}
                Some(found) if found.reached == step.reached => *found = step,
                _ => self.stair.push(step),
            }
        }
        self.stair.reverse();
    }

    /// Remove the orders whose first pass is over once the first robot has reached
    /// node `reached`.
    fn drop_passed(&mut self, reached: usize) {
        let over = |p| Progress::leaves_at(p) <= reached;
        let count = self.by_first.partition_point(|&(p, _)| over(p));
        for (p, q) in self.by_first.drain(..count) {
            self.digest = self.digest.wrapping_sub(spread(p, q));
        }
        self.by_then.retain(|&(_, p)| !over(p));
        // only a later arrival implies an order, so the steps of those that stay
        // are as before
        let count = self.stair.partition_point(|s| s.reached <= reached);
        self.stair.drain(..count);
    }
}

/// The pairs of one robot that goes first, each with the robot that waits, by that
/// robot.
type Pairs = Vec<(usize, Arc<Pair>)>;

/// The robots' events and the orders between different robots.
#[derive(Debug, Clone, Default)]
pub struct OrderGraph {
    robots: Vec<Progress>,
    /// The orders, by the robot that goes first. Copies of the graph share each
    /// list, and each pair in it, until one of them writes there.
    pairs: Vec<Arc<Pairs>>,
    /// By the robot that waits: those that have a pair with it, sorted.
    firsts: Vec<Arc<Vec<usize>>>,
}

/// The robots' progress, then every pair that has an order, by the robot that goes
/// first and the one that waits: those two and the digest of the orders, so that the
/// cost grows with the pairs and not with the orders. The same orders give the same
/// writes, however the graph came to hold them. One order more, less or other is
/// always seen; where several differ, they are seen in all but chance cases.
impl Hash for OrderGraph {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let OrderGraph {
            robots,
            pairs,
            // (follows from `pairs`)
            firsts: _,
        } = self;
        robots.hash(h);
        let count: usize = pairs.iter().map(|of_first| of_first.len()).sum();
        h.write_usize(count);
        for (first, of_first) in pairs.iter().enumerate() {
            for (then, pair) in of_first.iter() {
                let Pair {
                    digest,
                    // (in the digest, or follow from the orders)
                    by_first: _,
                    by_then: _,
                    stair: _,
                } = &**pair;
                h.write_usize(first);
                h.write_usize(*then);
                h.write_u64(*digest);
            }
        }
    }
}

impl OrderGraph {
    pub fn new() -> OrderGraph {
        OrderGraph::default()
    }

    /// Add a robot with its route, without any order yet; it stands on the first
    /// node and nothing further is released. Returns its number.
    pub fn add_robot(&mut self, route: &Route) -> usize {
        self.push(Progress {
            // a route alternates nodes and edges and has a node at both ends
            last: route.pieces().len() / 2,
            reached: 0,
            released: 0,
        })
    }

    fn push(&mut self, robot: Progress) -> usize {
        self.robots.push(robot);
        self.pairs.push(Arc::default());
        self.firsts.push(Arc::default());
        self.robots.len() - 1
    }

    /// The robot's route now ends at node `last`, or at the last node released to it
    /// if that is further. For a robot that was cut short and gets a longer route
    /// again, whose new passes have no order yet, and to try a shorter part of that
    /// route. Orders about pieces past the new end go, as by
    /// [`cut`](OrderGraph::cut); the module never has any there when it calls this.
    pub(crate) fn lengthen(&mut self, robot: usize, last: usize) {
        if let Some(released) = self.released(robot) {
            self.end_at(robot, last.max(released));
        }
    }

    /// The robot's route ends at node `last` from now on: the orders about pieces
    /// past it go, and the staircases of the pairs in which the robot goes first
    /// follow the new end.
    fn end_at(&mut self, robot: usize, last: usize) {
        let Some(p) = self.robots.get_mut(robot) else {
            return;
        };
        let old = std::mem::replace(&mut p.last, last);
        let end = 2 * last;
        // only pairs that change are written to
        for then in self.thens(robot) {
            // the latest of its pieces tells: is one past the end, or does one
            // arrive where the end was or is, or past it?
            let latest = self.pair(robot, then).and_then(|pair| pair.by_first.last());
            if latest.is_some_and(|&(p, _)| {
                p > end || (old != last && Progress::leaves_at(p) > old.min(last))
            }) {
                self.change_pair(robot, then, |pair, last| {
                    pair.retain(|p, _| p <= end, last);
                });
            }
        }
        for first in self.firsts_of(robot) {
            let latest = self.pair(first, robot).and_then(|pair| pair.by_then.last());
            if latest.is_some_and(|&(q, _)| q > end) {
                self.change_pair(first, robot, |pair, last| {
                    pair.retain(|_, q| q <= end, last);
                });
            }
        }
    }

    /// A robot that stands at the end of its route starts a new one, which ends at
    /// node `last`: it stands on node 0 of it and nothing further is released. The
    /// orders about the node it stands on go over to piece 0; those about the pieces
    /// it has left are gone. `false`, and no change, for an unknown robot or one
    /// that is not at the end.
    pub(crate) fn restart(&mut self, robot: usize, last: usize) -> bool {
        let Some(p) = self.robots.get_mut(robot) else {
            return false;
        };
        // what is reached is released, so nothing is held beyond the end either
        if p.reached != p.last {
            return false;
        }
        let end = 2 * p.last;
        *p = Progress {
            last,
            reached: 0,
            released: 0,
        };
        // the pass as it is called from now on, if it stays
        let renamed = |pass: Pass| {
            if pass.robot != robot {
                Some(pass)
            } else {
                (pass.piece == end).then_some(Pass { robot, piece: 0 })
            }
        };
        // every pair the robot is in is taken out, and what stays of it filed anew
        let mut with: Vec<(usize, usize)> = Vec::new();
        with.extend(self.thens(robot).into_iter().map(|then| (robot, then)));
        with.extend(
            self.firsts_of(robot)
                .into_iter()
                .map(|first| (first, robot)),
        );
        let mut taken = Vec::new();
        for (first, then) in with {
            if let Some(pair) = self.take_pair(first, then) {
                let orders = pair.by_first.iter();
                taken.extend(orders.map(|&(p, q)| before(first, p, then, q)));
            }
        }
        for order in taken {
            if let (Some(first), Some(then)) = (renamed(order.first), renamed(order.then)) {
                self.file(Before { first, then });
            }
        }
        true
    }

    /// The robot has reached node `reached` and holds its route up to node
    /// `released`. Neither goes back.
    pub fn progress(
        &mut self,
        robot: usize,
        reached: usize,
        released: usize,
    ) -> Result<(), BadProgress> {
        let bad = BadProgress {
            robot,
            reached,
            released,
        };
        let p = self.robots.get_mut(robot).ok_or(bad)?;
        if reached < p.reached || released < p.released || reached > released || released > p.last {
            return Err(bad);
        }
        p.reached = reached;
        p.released = released;
        Ok(())
    }

    /// The last node released to the robot; `None` for an unknown robot.
    pub fn released(&self, robot: usize) -> Option<usize> {
        self.robots.get(robot).map(|p| p.released)
    }

    /// How far the robot is: the node it has reached and the last one released to
    /// it; `None` for an unknown robot.
    pub(crate) fn position(&self, robot: usize) -> Option<(usize, usize)> {
        self.robots.get(robot).map(|p| (p.reached, p.released))
    }

    /// The index of the robot's first piece it has not left: every piece before it
    /// is over (`has_left`). 0 for an unknown robot.
    pub(crate) fn first_open_piece(&self, robot: usize) -> usize {
        self.position(robot).map_or(0, |(reached, _)| 2 * reached)
    }

    /// Does the robot stand on the last node of its route? `false` for an unknown
    /// robot.
    pub(crate) fn at_end(&self, robot: usize) -> bool {
        self.robots.get(robot).is_some_and(|p| p.reached == p.last)
    }

    /// The orders that keep node `node`, with the edge before it, from the robot:
    /// those about these pieces whose first pass is not over.
    pub(crate) fn holding_back(&self, robot: usize, node: usize) -> Vec<Before> {
        self.of_waiter(robot, node..=node)
            .filter(|order| !self.has_left(order.first))
            .collect()
    }

    /// The orders that hold back the release to the robot of one of these nodes, by
    /// node, then order.
    fn of_waiter(
        &self,
        robot: usize,
        nodes: RangeInclusive<usize>,
    ) -> impl Iterator<Item = Before> {
        let node = |&(q, _): &(usize, usize)| Progress::given_with(q);
        let mut found: Vec<(usize, Before)> = Vec::new();
        for first in self.firsts.get(robot).into_iter().flat_map(|f| f.iter()) {
            let Some(pair) = self.pair(*first, robot) else {
                continue;
            };
            let from = pair.by_then.partition_point(|w| node(w) < *nodes.start());
            let some = pair.by_then.iter().skip(from);
            found.extend(
                some.take_while(|&w| node(w) <= *nodes.end())
                    .map(|w| (node(w), before(*first, w.1, robot, w.0))),
            );
        }
        found.sort_unstable();
        found.into_iter().map(|(_, order)| order)
    }

    fn pair(&self, first: usize, then: usize) -> Option<&Pair> {
        let of_first = self.pairs.get(first)?;
        let at = of_first.binary_search_by_key(&then, |p| p.0).ok()?;
        of_first.get(at).map(|(_, pair)| &**pair)
    }

    /// The robots that wait for this one in some order.
    fn thens(&self, first: usize) -> Vec<usize> {
        let of_first = self.pairs.get(first).into_iter().flat_map(|p| p.iter());
        of_first.map(|p| p.0).collect()
    }

    /// The robots this one waits for in some order.
    fn firsts_of(&self, then: usize) -> Vec<usize> {
        let firsts = self.firsts.get(then);
        firsts.map(|f| f.to_vec()).unwrap_or_default()
    }

    /// File an order; `true` if it was not there. Both its robots must be in the
    /// graph.
    fn file(&mut self, order: Before) -> bool {
        if self.is_ordered(&order) {
            return false;
        }
        let Before { first, then } = order;
        let Some(last) = self.robots.get(first.robot).map(|p| p.last) else {
            return false;
        };
        let (Some(of_first), Some(firsts)) = (
            self.pairs.get_mut(first.robot),
            self.firsts.get_mut(then.robot),
        ) else {
            return false;
        };
        let of_first = Arc::make_mut(of_first);
        let at = match of_first.binary_search_by_key(&then.robot, |p| p.0) {
            Ok(at) => at,
            Err(at) => {
                of_first.insert(at, (then.robot, Arc::default()));
                if let Err(place) = firsts.binary_search(&first.robot) {
                    Arc::make_mut(firsts).insert(place, first.robot);
                }
                at
            }
        };
        let Some((_, pair)) = of_first.get_mut(at) else {
            return false;
        };
        Arc::make_mut(pair).insert(first.piece, then.piece, last);
        true
    }

    /// Take the pair of these two robots out of the graph, if there is one.
    fn take_pair(&mut self, first: usize, then: usize) -> Option<Arc<Pair>> {
        let of_first = self.pairs.get_mut(first)?;
        let at = of_first.binary_search_by_key(&then, |p| p.0).ok()?;
        let (_, pair) = Arc::make_mut(of_first).remove(at);
        if let Some(firsts) = self.firsts.get_mut(then)
            && let Ok(at) = firsts.binary_search(&first)
        {
            Arc::make_mut(firsts).remove(at);
        }
        Some(pair)
    }

    /// Change the pair of these two robots with `change`, which gets where the route
    /// of the first ends, and take it out if no order is left in it. What another
    /// copy of the graph shares is copied first: call this only where something
    /// changes.
    fn change_pair(&mut self, first: usize, then: usize, change: impl FnOnce(&mut Pair, usize)) {
        let Some(last) = self.robots.get(first).map(|p| p.last) else {
            return;
        };
        let Some(of_first) = self.pairs.get_mut(first) else {
            return;
        };
        let Ok(at) = of_first.binary_search_by_key(&then, |p| p.0) else {
            return;
        };
        let Some((_, pair)) = Arc::make_mut(of_first).get_mut(at) else {
            return;
        };
        let pair = Arc::make_mut(pair);
        change(pair, last);
        if pair.by_first.is_empty() {
            self.take_pair(first, then);
        }
    }

    /// Release the next node to the robot. `false` if its route has no further one,
    /// or for an unknown robot.
    pub(crate) fn release_next(&mut self, robot: usize) -> bool {
        match self.robots.get_mut(robot) {
            Some(p) if p.released < p.last => {
                p.released += 1;
                true
            }
            _ => false,
        }
    }

    /// Has the robot been given this piece? `false` for an unknown pass.
    pub fn is_released(&self, pass: Pass) -> bool {
        self.robots
            .get(pass.robot)
            .is_some_and(|p| p.has(pass.piece) && Progress::given_with(pass.piece) <= p.released)
    }

    /// Is the robot done with this piece? `false` for an unknown pass.
    pub fn has_left(&self, pass: Pass) -> bool {
        self.robots
            .get(pass.robot)
            .is_some_and(|p| p.has(pass.piece) && Progress::leaves_at(pass.piece) <= p.reached)
    }

    /// Would this order be taken, as far as the two passes go? Whether it closes a
    /// cycle only [`order`](OrderGraph::order) tells.
    pub fn allows(&self, order: Before) -> Result<(), Refused> {
        let first = self.robot_with(order.first)?;
        self.robot_with(order.then)?;
        if order.first.robot == order.then.robot {
            return Err(Refused::SameRobot(order));
        }
        if Progress::leaves_at(order.first.piece) > first.last {
            return Err(Refused::NeverLeft(order.first));
        }
        // an order that is already met makes nobody wait
        if self.is_released(order.then) && !self.has_left(order.first) {
            return Err(Refused::Released(order.then));
        }
        Ok(())
    }

    /// The robot's order is given up: its route now ends at the last node released
    /// to it. The passes beyond that are gone, with every order about them. Orders
    /// that wait for the pass that is now the end stay, and are met by no progress
    /// on this route. `false` for an unknown robot.
    pub fn cut(&mut self, robot: usize) -> bool {
        let Some(released) = self.released(robot) else {
            return false;
        };
        self.end_at(robot, released);
        true
    }

    /// The robot's route ends at `node`, which lies at or beyond its last released
    /// node: the passes beyond it go, with every order about them, as after
    /// [`cut`](OrderGraph::cut). The caller keeps the robot's wanted route.
    pub(crate) fn end_at_node(&mut self, robot: usize, node: usize) {
        self.end_at(robot, node);
    }

    /// The robot has confirmed that it stands on node `node` and will drive no
    /// further on this route, so what was released beyond is given back: its route
    /// ends there, as after [`cut`](OrderGraph::cut). This removes passes that will
    /// never be driven; the orders of what stays are as before. The node must lie
    /// between the one last reached and the one last released.
    pub fn stop(&mut self, robot: usize, node: usize) -> Result<(), BadProgress> {
        let bad = BadProgress {
            robot,
            reached: node,
            released: node,
        };
        let p = self.robots.get_mut(robot).ok_or(bad)?;
        if node < p.reached || node > p.released {
            return Err(bad);
        }
        p.reached = node;
        p.released = node;
        self.cut(robot);
        Ok(())
    }

    /// Take these orders out of the graph.
    pub(crate) fn remove(&mut self, orders: &[Before]) {
        // pair by pair, so that each is gone through once
        let mut gone: Vec<(usize, usize, usize, usize)> = orders
            .iter()
            .filter(|o| self.is_ordered(o))
            .map(|o| (o.first.robot, o.then.robot, o.first.piece, o.then.piece))
            .collect();
        gone.sort_unstable();
        for of_pair in gone.chunk_by(|a, b| (a.0, a.1) == (b.0, b.1)) {
            let Some(&(first, then, ..)) = of_pair.first() else {
                continue;
            };
            let stays = |p, q| of_pair.binary_search(&(first, then, p, q)).is_err();
            self.change_pair(first, then, |pair, last| pair.retain(stays, last));
        }
    }

    /// Remove the orders whose first pass is over: the robot has left the piece, so
    /// they make nobody wait any more. `true` if there was one to remove.
    pub(crate) fn remove_passed(&mut self) -> bool {
        // the pairs that have such orders, each with how far the first robot is and
        // whether all its orders are over; the first and the last of a pair tell
        let mut passed = Vec::new();
        for (first, (of_first, p)) in self.pairs.iter().zip(&self.robots).enumerate() {
            let over = |&(piece, _): &(usize, usize)| Progress::leaves_at(piece) <= p.reached;
            for (then, pair) in of_first.iter() {
                if pair.by_first.first().is_some_and(over) {
                    let all = pair.by_first.last().is_some_and(over);
                    passed.push((first, *then, p.reached, all));
                }
            }
        }
        for &(first, then, reached, all) in &passed {
            if all {
                self.take_pair(first, then);
            } else {
                self.change_pair(first, then, |pair, _| pair.drop_passed(reached));
            }
        }
        !passed.is_empty()
    }

    /// The pieces of the robot that wait for a pass that is never over, because the
    /// other robot's route ends there; sorted. Only [`cut`](OrderGraph::cut) and
    /// [`stop`](OrderGraph::stop) leave such orders behind.
    pub fn waits_for_ever(&self, robot: usize) -> Vec<usize> {
        let mut pieces = BTreeSet::new();
        for &first in self.firsts.get(robot).into_iter().flat_map(|f| f.iter()) {
            let (Some(p), Some(pair)) = (self.robots.get(first), self.pair(first, robot)) else {
                continue;
            };
            // a pass is never over if its robot would have to go past the end of
            // its route to leave the piece; in the list of the pair those are the
            // last ones, so the others are not looked at
            let never = pair
                .by_first
                .iter()
                .rev()
                .take_while(|&&(piece, _)| Progress::leaves_at(piece) > p.last);
            pieces.extend(never.map(|&(_, waits)| waits));
        }
        pieces.into_iter().collect()
    }

    /// All orders in the graph, for tests that check it by other means. Each must
    /// be filed in its place, both ways, and every staircase must hold just the
    /// orders that its definition gives.
    #[cfg(test)]
    pub(crate) fn orders(&self) -> BTreeSet<Before> {
        assert_eq!(self.pairs.len(), self.robots.len());
        assert_eq!(self.firsts.len(), self.robots.len());
        let mut all = BTreeSet::new();
        let mut firsts = vec![Vec::new(); self.robots.len()];
        for (first, of_first) in self.pairs.iter().enumerate() {
            assert!(of_first.is_sorted_by(|a, b| a.0 < b.0));
            for (then, pair) in of_first.iter() {
                firsts[*then].push(first);
                assert!(!pair.by_first.is_empty());
                assert!(pair.by_first.is_sorted_by(|a, b| a < b));
                let mut again: Vec<(usize, usize)> =
                    pair.by_first.iter().map(|&(p, q)| (q, p)).collect();
                again.sort_unstable();
                assert_eq!(pair.by_then, again);
                let orders = pair.by_first.iter();
                let digest = orders.fold(0u64, |sum, &(p, q)| sum.wrapping_add(spread(p, q)));
                assert_eq!(pair.digest, digest, "digest of {first} before {then}");
                // the definition: of the orders the route can meet, those that
                // no other one implies
                let met: Vec<(usize, usize)> = pair
                    .by_first
                    .iter()
                    .map(|&(p, q)| Step::of(p, q))
                    .filter(|s| s.reached <= self.robots[first].last)
                    .map(|s| (s.reached, s.released))
                    .collect();
                let steps: BTreeSet<(usize, usize)> = met
                    .iter()
                    .filter(|&&(f, t)| {
                        !met.iter()
                            .any(|&(f2, t2)| (f2, t2) != (f, t) && f2 >= f && t2 <= t)
                    })
                    .copied()
                    .collect();
                let kept: Vec<(usize, usize)> =
                    pair.stair.iter().map(|s| (s.reached, s.released)).collect();
                let steps: Vec<(usize, usize)> = steps.into_iter().collect();
                assert_eq!(kept, steps, "staircase of {first} before {then}: {pair:?}");
                all.extend(
                    pair.by_first
                        .iter()
                        .map(|&(p, q)| before(first, p, *then, q)),
                );
            }
        }
        for (kept, again) in self.firsts.iter().zip(firsts) {
            assert_eq!(**kept, again);
        }
        all
    }

    /// Is this order in the graph?
    pub fn is_ordered(&self, order: &Before) -> bool {
        self.pair(order.first.robot, order.then.robot)
            .is_some_and(|pair| pair.has(order.first.piece, order.then.piece))
    }

    /// Take all these orders, or none of them if one is refused.
    pub fn order(&mut self, orders: &[Before]) -> Result<(), Refused> {
        // Mostly one search tells that none of them can close a cycle: if one did,
        // adding them in turn, there would be a way back to a first pass already
        // over the orders there are now, its own or that of one added before.
        if orders.iter().all(|&o| self.allows(o).is_ok()) && !self.way_back(orders) {
            for &order in orders {
                self.file(order);
            }
            return Ok(());
        }
        // one by one, to find the first that is refused, if any is
        let mut added = Vec::new();
        for order in orders {
            match self.insert(*order) {
                Ok(true) => added.push(*order),
                Ok(false) => {} // it was there already
                Err(refused) => {
                    self.remove(&added);
                    return Err(refused);
                }
            }
        }
        Ok(())
    }

    /// Take orders that make robots wait for a robot which stays where it stands:
    /// `first` of each is the node its route ends on, so they are never met by
    /// progress on that route. [`order`](OrderGraph::order) refuses those. The
    /// caller makes sure that no `then` is released and that nothing waits before
    /// the standing robot's events, so no cycle can come of it.
    pub(crate) fn wait_for_standing(&mut self, orders: &[Before]) {
        for &order in orders {
            self.file(order);
        }
    }

    /// Add one order; `true` if it was not there.
    fn insert(&mut self, order: Before) -> Result<bool, Refused> {
        self.allows(order)?;
        if self.way_back(&[order]) {
            return Err(Refused::Cycle(order));
        }
        Ok(self.file(order))
    }

    /// The robot of the pass, if the pass exists.
    fn robot_with(&self, pass: Pass) -> Result<Progress, Refused> {
        match self.robots.get(pass.robot) {
            Some(&p) if p.has(pass.piece) => Ok(p),
            _ => Err(Refused::UnknownPass(pass)),
        }
    }

    /// Take groups of orders that all make the same robot wait, unless one of them
    /// would close a cycle. Then none is taken, and the answer names the first such
    /// group, by its place in the list, and in it the first such order. Every order
    /// must be one that [`allows`](OrderGraph::allows) takes. The answer is that of
    /// [`order`](OrderGraph::order) called group by group (why one search is enough:
    /// the module text).
    pub(crate) fn order_unless_closing(
        &mut self,
        groups: &[Vec<Before>],
    ) -> Result<(), (usize, Before)> {
        // each order with the node whose release it holds back, its group and its
        // place there
        let mut waits: Vec<(usize, usize, usize, Before)> = Vec::new();
        for (g, group) in groups.iter().enumerate() {
            for (i, &order) in group.iter().enumerate() {
                let node = Progress::given_with(order.then.piece);
                waits.push((node, g, i, order));
            }
        }
        // from the latest release to the earliest: what comes after one comes after
        // all before it, so what is covered stays covered
        waits.sort_unstable_by_key(|&(node, ..)| Reverse(node));
        let mut after = vec![usize::MAX; self.robots.len()];
        let mut open = Vec::new();
        let mut closing: Option<(usize, usize, Before)> = None;
        for same in waits.chunk_by(|a, b| a.0 == b.0) {
            let Some(&(.., order)) = same.first() else {
                continue;
            };
            open.push(events(order).1);
            self.cover(&mut after, &mut open, |_, _, _| false);
            for &(_, g, i, order) in same {
                let Event { robot, moment } = events(order).0;
                let (Moment::Released(node) | Moment::Reached(node)) = moment;
                if after.get(robot).is_some_and(|&first| node >= first)
                    && closing.is_none_or(|(h, j, _)| (g, i) < (h, j))
                {
                    closing = Some((g, i, order));
                }
            }
        }
        if let Some((g, _, order)) = closing {
            return Err((g, order));
        }
        for &order in groups.iter().flatten() {
            self.file(order);
        }
        Ok(())
    }

    /// Is there a way, over the orders there are, from the pass that one of these
    /// orders would make wait back to a first pass of one of them: must any of
    /// their arrivals come after any of their releases? For one order: would it
    /// close a cycle?
    fn way_back(&self, orders: &[Before]) -> bool {
        let mut after = vec![usize::MAX; self.robots.len()];
        let mut arrivals = BTreeSet::new();
        let mut open = Vec::new();
        for &order in orders {
            let (from, to) = events(order);
            arrivals.insert(from);
            open.push(to);
        }
        self.cover(&mut after, &mut open, |robot, from, upto| {
            let arrival = |node| Event {
                robot,
                moment: Moment::Reached(node),
            };
            let mut newly = arrivals.range(arrival(from)..=arrival(upto));
            newly.next().is_some()
        })
    }

    /// Cover all that comes after the events in `open`, beyond what is covered:
    /// `after` is, by robot, the first node of which everything is. Each time a
    /// robot's node moves down, `found` is asked about the arrivals newly covered,
    /// by the robot and the first and last of their nodes; the search ends with
    /// `true` as soon as it says so, with what is covered unfinished.
    ///
    /// A robot's release of a node comes before its arrival there and before all it
    /// does further on. So what comes after some releases is, for each robot,
    /// everything from some node on, and it is enough to keep that node. Orders go
    /// out from arrivals only: of those newly covered, and for each robot that waits
    /// for them, the one step of the staircase that stands for all their orders to
    /// it is followed (why that gives the same answer: the module text).
    fn cover(
        &self,
        after: &mut [usize],
        open: &mut Vec<Event>,
        found: impl Fn(usize, usize, usize) -> bool,
    ) -> bool {
        while let Some(Event { robot, moment }) = open.pop() {
            let (Moment::Released(node) | Moment::Reached(node)) = moment;
            let (Some(first), Some(p)) = (after.get_mut(robot), self.robots.get(robot)) else {
                continue;
            };
            if node >= *first {
                continue;
            }
            // the arrivals that are new: from `node` to the one before the node
            // covered so far, or to the end of the route
            let upto = match std::mem::replace(first, node) {
                usize::MAX => p.last.max(node),
                covered => covered - 1,
            };
            if found(robot, node, upto) {
                return true;
            }
            for (then, pair) in self.pairs.get(robot).into_iter().flat_map(|p| p.iter()) {
                // the first step at `node` or later; past `upto` it was followed
                // before
                let at = pair.stair.partition_point(|s| s.reached < node);
                if let Some(step) = pair.stair.get(at)
                    && step.reached <= upto
                    // what is covered already adds nothing
                    && after.get(*then).is_some_and(|&first| step.released < first)
                {
                    open.push(Event {
                        robot: *then,
                        moment: Moment::Released(step.released),
                    });
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::groups::groups;
    use crate::spots::Spots;
    use crate::testing::{SMALL, edge_pair, empty_map, layout, route};
    use botsim_space::ConflictMap;
    use std::collections::BTreeMap;

    /// The graph kept the plainest way: every order in one set, each looked at by
    /// itself, and cycles found by walking over every event.
    #[derive(Clone, Default)]
    struct Plain {
        robots: Vec<Progress>,
        orders: BTreeSet<Before>,
    }

    impl Plain {
        fn has(&self, pass: Pass) -> bool {
            self.robots
                .get(pass.robot)
                .is_some_and(|p| pass.piece <= 2 * p.last)
        }

        fn left(&self, pass: Pass) -> bool {
            self.has(pass) && pass.piece / 2 < self.robots[pass.robot].reached
        }

        fn given(&self, pass: Pass) -> bool {
            self.has(pass) && pass.piece.div_ceil(2) <= self.robots[pass.robot].released
        }

        fn never_left(&self, pass: Pass) -> bool {
            pass.piece / 2 >= self.robots[pass.robot].last
        }

        fn allows(&self, order: Before) -> Result<(), Refused> {
            for pass in [order.first, order.then] {
                if !self.has(pass) {
                    return Err(Refused::UnknownPass(pass));
                }
            }
            if order.first.robot == order.then.robot {
                Err(Refused::SameRobot(order))
            } else if self.never_left(order.first) {
                Err(Refused::NeverLeft(order.first))
            } else if self.given(order.then) && !self.left(order.first) {
                Err(Refused::Released(order.then))
            } else {
                Ok(())
            }
        }

        fn way_back(&self, orders: &[Before]) -> bool {
            orders.iter().any(|&o| {
                let after = walk(&self.robots, &self.orders, events(o).1);
                orders.iter().any(|&b| after.contains(&events(b).0))
            })
        }

        fn order(&mut self, orders: &[Before]) -> Result<(), Refused> {
            let mut taken = self.clone();
            for &order in orders {
                taken.allows(order)?;
                if taken.way_back(&[order]) {
                    return Err(Refused::Cycle(order));
                }
                taken.orders.insert(order);
            }
            *self = taken;
            Ok(())
        }

        fn progress(&mut self, robot: usize, reached: usize, released: usize) -> bool {
            let Some(p) = self.robots.get_mut(robot) else {
                return false;
            };
            let can = reached >= p.reached
                && released >= p.released
                && reached <= released
                && released <= p.last;
            if can {
                (p.reached, p.released) = (reached, released);
            }
            can
        }

        fn end_at(&mut self, robot: usize, last: usize) {
            self.robots[robot].last = last;
            let past = |pass: Pass| pass.robot == robot && pass.piece > 2 * last;
            self.orders.retain(|o| !past(o.first) && !past(o.then));
        }

        fn cut(&mut self, robot: usize) -> bool {
            let released = self.robots.get(robot).map(|p| p.released);
            if let Some(released) = released {
                self.end_at(robot, released);
            }
            released.is_some()
        }

        fn lengthen(&mut self, robot: usize, last: usize) {
            let released = self.robots[robot].released;
            self.end_at(robot, last.max(released));
        }

        fn stop(&mut self, robot: usize, node: usize) -> bool {
            let p = &mut self.robots[robot];
            let can = node >= p.reached && node <= p.released;
            if can {
                (p.reached, p.released) = (node, node);
                self.cut(robot);
            }
            can
        }

        fn restart(&mut self, robot: usize, last: usize) -> bool {
            let p = self.robots[robot];
            if p.reached != p.last {
                return false;
            }
            self.robots[robot] = Progress {
                last,
                reached: 0,
                released: 0,
            };
            let renamed = |pass: Pass| match pass.robot == robot {
                false => Some(pass),
                true => (pass.piece == 2 * p.last).then_some(Pass { robot, piece: 0 }),
            };
            self.orders = std::mem::take(&mut self.orders)
                .into_iter()
                .filter_map(|o| {
                    let (first, then) = (renamed(o.first)?, renamed(o.then)?);
                    Some(Before { first, then })
                })
                .collect();
            true
        }

        fn remove_passed(&mut self) -> bool {
            let before = self.orders.len();
            let mut orders = std::mem::take(&mut self.orders);
            orders.retain(|o| !self.left(o.first));
            self.orders = orders;
            self.orders.len() != before
        }

        fn holding_back(&self, robot: usize, node: usize) -> Vec<Before> {
            let holds = |o: &&Before| {
                o.then.robot == robot && o.then.piece.div_ceil(2) == node && !self.left(o.first)
            };
            self.orders.iter().filter(holds).copied().collect()
        }

        fn waits_for_ever(&self, robot: usize) -> Vec<usize> {
            let pieces: BTreeSet<usize> = self
                .orders
                .iter()
                .filter(|o| o.then.robot == robot && self.never_left(o.first))
                .map(|o| o.then.piece)
                .collect();
            pieces.into_iter().collect()
        }

        /// What a graph with these orders writes to a checksum.
        fn hash_to(&self, h: &mut impl Hasher) {
            self.robots.hash(h);
            let mut pairs: BTreeMap<(usize, usize), u64> = BTreeMap::new();
            for o in &self.orders {
                let sum = pairs.entry((o.first.robot, o.then.robot)).or_default();
                *sum = sum.wrapping_add(spread(o.first.piece, o.then.piece));
            }
            h.write_usize(pairs.len());
            for ((first, then), digest) in pairs {
                h.write_usize(first);
                h.write_usize(then);
                h.write_u64(digest);
            }
        }
    }

    /// Notes all that is written to it, write by write.
    #[derive(Default, PartialEq, Eq, Debug)]
    struct Written(Vec<(bool, Vec<u8>)>);

    impl Hasher for Written {
        fn write(&mut self, bytes: &[u8]) {
            self.0.push((false, bytes.to_vec()));
        }

        fn write_usize(&mut self, n: usize) {
            self.0.push((true, n.to_le_bytes().to_vec()));
        }

        fn finish(&self) -> u64 {
            0
        }
    }

    /// xorshift64*: the same cases on every run.
    struct Random(u64);

    impl Random {
        fn below(&mut self, n: usize) -> usize {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) as usize % n
        }

        /// Any pass of the robot.
        fn pass(&mut self, plain: &Plain, robot: usize) -> Pass {
            let piece = self.below(2 * plain.robots[robot].last + 1);
            Pass { robot, piece }
        }

        /// Two different robots.
        fn two(&mut self, robots: usize) -> (usize, usize) {
            let a = self.below(robots);
            (a, (a + 1 + self.below(robots - 1)) % robots)
        }

        /// The two robots of one of the orders, first and waiting; of no order if
        /// there is none.
        fn some_pair(&mut self, plain: &Plain) -> (usize, usize) {
            let at = self.below(plain.orders.len().max(1));
            let found = plain.orders.iter().nth(at);
            found.map_or((0, 0), |o| (o.first.robot, o.then.robot))
        }

        /// Orders to try: single ones between any two, or a run of one robot's
        /// pieces before another's, the same way or head on, as a group has them.
        fn orders(&mut self, plain: &Plain) -> Vec<Before> {
            let robots = plain.robots.len();
            if self.below(2) == 0 {
                let mut some = Vec::new();
                for _ in 0..1 + self.below(4) {
                    let (a, b) = self.two(robots);
                    let (first, then) = (self.pass(plain, a), self.pass(plain, b));
                    some.push(Before { first, then });
                }
                return some;
            }
            let (a, b) = self.two(robots);
            let (p, q) = (self.pass(plain, a).piece, self.pass(plain, b).piece);
            let head_on = self.below(3) == 0;
            (0..1 + self.below(8))
                .filter_map(|i| {
                    // head on, the other robot's pieces run backwards
                    let q = if head_on { q.checked_sub(i)? } else { q + i };
                    let order = before(a, p + i, b, q);
                    (plain.has(order.first) && plain.has(order.then)).then_some(order)
                })
                .collect()
        }
    }

    /// What the random cases came to; each should happen often.
    #[derive(Default)]
    struct Seen {
        taken: usize,
        cycles: usize,
        ways: usize,
        no_ways: usize,
        turned: usize,
        standing: usize,
        cut: usize,
        stopped: usize,
        restarted: usize,
        longer: usize,
        shorter_with_orders: usize,
        passed: usize,
        /// Pairs with an order that is no step, with three steps or more, and with
        /// an order past the end of the first robot's route.
        implied: usize,
        long_stairs: usize,
        past_end: usize,
        /// A pair that stays got a step by losing orders.
        uncovered: usize,
        /// After a robot's route was cut or stopped, orders that are never met wait
        /// for it in several pairs.
        never_met_after_cut: usize,
        /// A robot waits for ever in several pairs, and in one whose first robot
        /// has orders that can be met before them.
        for_ever_in_several: usize,
        for_ever_behind_others: usize,
        /// A graph was written to while a copy shared pairs with it, and went on
        /// from an older copy.
        went_back: usize,
    }

    /// Has the route of the robot, which ended at node `last`, become shorter, and
    /// do several others wait for the node it ends on now?
    fn left_waiting(plain: &Plain, robot: usize, last: usize) -> bool {
        let waiting: BTreeSet<usize> = plain
            .orders
            .iter()
            .filter(|o| o.first.robot == robot && plain.never_left(o.first))
            .map(|o| o.then.robot)
            .collect();
        plain.robots[robot].last < last && waiting.len() >= 2
    }

    /// By pair: how many orders it has, and its steps.
    fn stairs(graph: &OrderGraph) -> BTreeMap<(usize, usize), (usize, Vec<Step>)> {
        let mut found = BTreeMap::new();
        for (first, of_first) in graph.pairs.iter().enumerate() {
            for (then, pair) in of_first.iter() {
                let kept = (pair.by_first.len(), pair.stair.clone());
                found.insert((first, *then), kept);
            }
        }
        found
    }

    /// The graph holds what the plain one holds, and answers as it does.
    fn same(graph: &OrderGraph, plain: &Plain, random: &mut Random, seen: &mut Seen, at: &str) {
        // (`orders` also checks how they are filed, and every staircase)
        assert_eq!(graph.orders(), plain.orders, "{at}");
        let (mut here, mut there) = (Written::default(), Written::default());
        graph.hash(&mut here);
        plain.hash_to(&mut there);
        assert_eq!(here, there, "{at}");
        for (robot, p) in plain.robots.iter().enumerate() {
            assert_eq!(graph.position(robot), Some((p.reached, p.released)), "{at}");
            assert_eq!(graph.at_end(robot), p.reached == p.last, "{at}");
            for node in 0..=p.last + 1 {
                let found = graph.holding_back(robot, node);
                assert_eq!(found, plain.holding_back(robot, node), "{at}");
            }
            let for_ever = graph.waits_for_ever(robot);
            assert_eq!(for_ever, plain.waits_for_ever(robot), "{at}");
            let waits = || plain.orders.iter().filter(|o| o.then.robot == robot);
            let never: BTreeSet<usize> = waits()
                .filter(|o| plain.never_left(o.first))
                .map(|o| o.first.robot)
                .collect();
            seen.for_ever_in_several += usize::from(never.len() >= 2);
            let behind =
                waits().any(|o| never.contains(&o.first.robot) && !plain.never_left(o.first));
            seen.for_ever_behind_others += usize::from(behind);
        }
        for _ in 0..6 {
            let batch = random.orders(plain);
            let way = plain.way_back(&batch);
            assert_eq!(graph.way_back(&batch), way, "{at}: {batch:?}");
            seen.ways += usize::from(way);
            seen.no_ways += usize::from(!way);
            for order in batch {
                assert_eq!(graph.allows(order), plain.allows(order), "{at}");
                let there = plain.orders.contains(&order);
                assert_eq!(graph.is_ordered(&order), there, "{at}");
            }
        }
        for of_first in &graph.pairs {
            for (_, pair) in of_first.iter() {
                seen.implied += usize::from(pair.by_first.len() > pair.stair.len());
                seen.long_stairs += usize::from(pair.stair.len() >= 3);
            }
        }
        seen.past_end += usize::from(plain.orders.iter().any(|o| plain.never_left(o.first)));
    }

    /// The graph, which shares what its copies do not write and searches over the
    /// staircases only, against the plain one, over many operations on random cases.
    #[test]
    fn the_graph_answers_as_a_plain_one() {
        let mut seen = Seen::default();
        for case in 0..3_000u64 {
            let mut random = Random(0x9E37_79B9_7F4A_7C15 ^ (case + 1));
            let mut graph = OrderGraph::new();
            let mut plain = Plain::default();
            let add = |graph: &mut OrderGraph, plain: &mut Plain, last: usize| {
                let names: Vec<String> = (0..=last).map(|i| format!("N{i}")).collect();
                let names: Vec<&str> = names.iter().map(String::as_str).collect();
                let robot = graph.add_robot(&route(&names));
                assert_eq!(robot, plain.robots.len());
                plain.robots.push(Progress {
                    last,
                    reached: 0,
                    released: 0,
                });
            };
            for _ in 0..2 + random.below(3) {
                let last = 1 + random.below(8);
                add(&mut graph, &mut plain, last);
            }
            // earlier copies, which must stay as they were
            let mut copies: Vec<(OrderGraph, Plain)> = Vec::new();
            for step in 0..60 {
                let at = format!("case {case}, step {step}");
                let robots = plain.robots.len();
                let r = random.below(robots);
                let p = plain.robots[r];
                let (steps, orders) = (stairs(&graph), plain.orders.len());
                let choice = random.below(24);
                match choice {
                    0..=5 => {
                        let batch = random.orders(&plain);
                        let answer = plain.order(&batch);
                        assert_eq!(graph.order(&batch), answer, "{at}");
                        seen.taken += usize::from(answer.is_ok());
                        seen.cycles += usize::from(matches!(answer, Err(Refused::Cycle(_))));
                    }
                    // others are made to wait for a robot that stays at its end
                    6 => {
                        let end = Pass {
                            robot: r,
                            piece: 2 * p.last,
                        };
                        let waiting: Vec<Before> = random
                            .orders(&plain)
                            .into_iter()
                            .filter(|o| o.then.robot != r && !plain.given(o.then))
                            .map(|o| Before {
                                first: end,
                                then: o.then,
                            })
                            .collect();
                        graph.wait_for_standing(&waiting);
                        seen.standing += usize::from(!waiting.is_empty());
                        plain.orders.extend(waiting);
                    }
                    // turn some orders round, on a copy, as the module does
                    7 | 8 => {
                        let pair = random.some_pair(&plain);
                        let old: Vec<Before> = plain
                            .orders
                            .iter()
                            .filter(|o| (o.first.robot, o.then.robot) == pair)
                            .filter(|_| random.below(4) > 0)
                            .copied()
                            .collect();
                        let new: Vec<Before> = old
                            .iter()
                            .map(|o| Before {
                                first: o.then,
                                then: o.first,
                            })
                            .collect();
                        let (mut trial, mut expected) = (graph.clone(), plain.clone());
                        trial.remove(&old);
                        expected.orders.retain(|o| !old.contains(o));
                        let answer = expected.order(&new);
                        assert_eq!(trial.order(&new), answer, "{at}");
                        if answer.is_ok() {
                            seen.turned += usize::from(!old.is_empty());
                            (graph, plain) = (trial, expected);
                        }
                    }
                    // remove some orders, and some that are not there
                    9 => {
                        let pair = random.some_pair(&plain);
                        let mut gone: Vec<Before> = plain
                            .orders
                            .iter()
                            .filter(|o| {
                                let of_pair = (o.first.robot, o.then.robot) == pair;
                                random.below(if of_pair { 2 } else { 8 }) == 0
                            })
                            .copied()
                            .collect();
                        gone.extend(random.orders(&plain));
                        graph.remove(&gone);
                        plain.orders.retain(|o| !gone.contains(o));
                    }
                    10 | 11 => {
                        // now and then one that cannot be
                        let reached = p.reached + random.below(p.released - p.reached + 2);
                        let released = p.released + random.below(p.last - p.released + 2);
                        let taken = graph.progress(r, reached, released);
                        let expected = plain.progress(r, reached, released);
                        assert_eq!(taken.is_ok(), expected, "{at}");
                    }
                    12 => {
                        let further = p.released < p.last;
                        assert_eq!(graph.release_next(r), further, "{at}");
                        plain.robots[r].released += usize::from(further);
                    }
                    // drive to the end, so that a new order can follow
                    13 => {
                        assert_eq!(graph.progress(r, p.last, p.last), Ok(()), "{at}");
                        assert!(plain.progress(r, p.last, p.last));
                    }
                    14 => {
                        // now and then the others are first made to wait for the
                        // node the route will end on
                        if random.below(2) == 0 {
                            for other in (0..robots).filter(|&other| other != r) {
                                let first = Pass {
                                    robot: r,
                                    piece: 2 * p.released,
                                };
                                let then = random.pass(&plain, other);
                                let order = Before { first, then };
                                let answer = plain.order(&[order]);
                                assert_eq!(graph.order(&[order]), answer, "{at}");
                            }
                        }
                        let orders = plain.orders.len();
                        assert_eq!(graph.cut(r), plain.cut(r), "{at}");
                        seen.cut += usize::from(plain.orders.len() < orders);
                        seen.never_met_after_cut += usize::from(left_waiting(&plain, r, p.last));
                    }
                    15 => {
                        let node = random.below(p.last + 2);
                        let expected = plain.stop(r, node);
                        assert_eq!(graph.stop(r, node).is_ok(), expected, "{at}");
                        seen.stopped += usize::from(expected);
                        seen.never_met_after_cut += usize::from(left_waiting(&plain, r, p.last));
                    }
                    16 => {
                        let last = random.below(9);
                        let expected = plain.restart(r, last);
                        assert_eq!(graph.restart(r, last), expected, "{at}");
                        seen.restarted += usize::from(expected && !plain.orders.is_empty());
                    }
                    17 | 18 => {
                        let last = random.below(11);
                        graph.lengthen(r, last);
                        plain.lengthen(r, last);
                        seen.longer += usize::from(plain.robots[r].last > p.last);
                        seen.shorter_with_orders += usize::from(plain.orders.len() < orders);
                    }
                    19..=21 => {
                        let expected = plain.remove_passed();
                        assert_eq!(graph.remove_passed(), expected, "{at}");
                        seen.passed += usize::from(expected);
                    }
                    22 if robots < 5 => {
                        let last = random.below(9);
                        add(&mut graph, &mut plain, last);
                    }
                    // go on from an older copy, which shares with the others
                    23 if !copies.is_empty() => {
                        let older = random.below(copies.len());
                        std::mem::swap(&mut copies[older].0, &mut graph);
                        std::mem::swap(&mut copies[older].1, &mut plain);
                        seen.went_back += 1;
                    }
                    _ => {}
                }
                // (not after a new order, which names the pieces anew)
                if choice != 16 {
                    let lost = stairs(&graph).into_iter().filter(|(pair, (count, now))| {
                        steps.get(pair).is_some_and(|(before, old)| {
                            count < before && now.iter().any(|s| !old.contains(s))
                        })
                    });
                    seen.uncovered += lost.count();
                }
                same(&graph, &plain, &mut random, &mut seen, &at);
                for (copy, expected) in &copies {
                    assert_eq!(copy.orders(), expected.orders, "{at}: a copy changed");
                }
                if random.below(6) == 0 {
                    if copies.len() == 3 {
                        copies.remove(0);
                    }
                    copies.push((graph.clone(), plain.clone()));
                }
            }
        }
        let often = [
            ("taken", seen.taken),
            ("cycles", seen.cycles),
            ("ways", seen.ways),
            ("no ways", seen.no_ways),
            ("turned", seen.turned),
            ("waiting for a standing robot", seen.standing),
            ("cut with orders gone", seen.cut),
            ("stopped", seen.stopped),
            ("restarted", seen.restarted),
            ("longer", seen.longer),
            ("shorter with orders gone", seen.shorter_with_orders),
            ("passed orders removed", seen.passed),
            ("implied orders", seen.implied),
            ("long staircases", seen.long_stairs),
            ("orders past the end", seen.past_end),
            (
                "several left waiting by a cut or stop",
                seen.never_met_after_cut,
            ),
            (
                "waiting for ever in several pairs",
                seen.for_ever_in_several,
            ),
            (
                "waiting for ever behind other orders",
                seen.for_ever_behind_others,
            ),
            ("steps uncovered", seen.uncovered),
            ("went back", seen.went_back),
        ];
        assert!(often.iter().all(|&(_, times)| times > 500), "{often:?}");
    }

    /// [`OrderGraph::order_unless_closing`] against [`OrderGraph::order`] called
    /// group by group, on random graphs. Some of them have cycles, which the module
    /// can only come to after reports past unmet orders.
    #[test]
    fn one_search_judges_many_groups_as_taking_them_in_turn_does() {
        // taken; a group closes a cycle: the first, a later one, with an order that
        // is not its first; groups taken although together they seem to close one;
        // the named order is not the one that holds back the latest release; a
        // graph with a cycle
        let mut seen = [0usize; 7];
        for case in 0..40_000u64 {
            let mut random = Random(0x9E37_79B9_7F4A_7C15 ^ (case + 1));
            let mut graph = OrderGraph::new();
            let robots = 2 + random.below(4);
            for _ in 0..robots {
                let last = 1 + random.below(8);
                graph.push(Progress {
                    last,
                    reached: 0,
                    released: 0,
                });
            }
            let pass = |graph: &OrderGraph, random: &mut Random, robot: usize| {
                let piece = random.below(2 * graph.robots[robot].last + 1);
                Pass { robot, piece }
            };
            // a run of one robot's pieces before another's, either way along
            let run = |graph: &OrderGraph, random: &mut Random, a: usize, b: usize| {
                let (p, q) = (pass(graph, random, a), pass(graph, random, b));
                let head_on = random.below(3) == 0;
                (0..1 + random.below(5))
                    .filter_map(|i| {
                        let q = if head_on {
                            q.piece.checked_sub(i)?
                        } else {
                            q.piece + i
                        };
                        let order = before(a, p.piece + i, b, q);
                        graph.allows(order).is_ok().then_some(order)
                    })
                    .collect::<Vec<Before>>()
            };
            let unchecked = case % 5 == 0;
            for _ in 0..random.below(24) {
                let (a, b) = random.two(robots);
                let p = graph.robots[a];
                match random.below(10) {
                    0..=4 => {
                        let batch = run(&graph, &mut random, a, b);
                        let _ = graph.order(&batch);
                    }
                    5 => {
                        let released = p.released + random.below(p.last - p.released + 1);
                        let reached = p.reached + random.below(released - p.reached + 1);
                        assert_eq!(graph.progress(a, reached, released), Ok(()));
                    }
                    6 => assert!(graph.cut(a)),
                    7 => graph.lengthen(a, random.below(9)),
                    // filed without a look for cycles
                    8 if unchecked => {
                        let batch = run(&graph, &mut random, a, b);
                        graph.wait_for_standing(&batch);
                    }
                    _ => {}
                }
            }
            let new = random.below(robots);
            let groups: Vec<Vec<Before>> = (0..1 + random.below(6))
                .map(|_| {
                    let other = (new + 1 + random.below(robots - 1)) % robots;
                    run(&graph, &mut random, other, new)
                })
                .filter(|group| !group.is_empty())
                .collect();
            let all: Vec<Before> = groups.concat();
            let (together, as_it_was) = (graph.way_back(&all), format!("{graph:?}"));
            let mut in_turn = graph.clone();
            let expected =
                groups
                    .iter()
                    .enumerate()
                    .try_for_each(|(i, group)| match in_turn.order(group) {
                        Ok(()) => Ok(()),
                        Err(Refused::Cycle(order)) => Err((i, order)),
                        Err(other) => panic!("case {case}: {other}"),
                    });
            let cyclic = graph.orders().iter().any(|&o| graph.way_back(&[o]));
            let answer = graph.order_unless_closing(&groups);
            assert_eq!(answer, expected, "case {case}: {groups:?}");
            match answer {
                Ok(()) => {
                    assert_eq!(format!("{graph:?}"), format!("{in_turn:?}"), "case {case}");
                    seen[0] += usize::from(!all.is_empty());
                    seen[4] += usize::from(together);
                }
                Err((i, order)) => {
                    assert_eq!(format!("{graph:?}"), as_it_was, "case {case}");
                    seen[1] += usize::from(i == 0);
                    seen[2] += usize::from(i > 0);
                    seen[3] += usize::from(groups[i][0] != order);
                    let given = |o: &Before| Progress::given_with(o.then.piece);
                    let latest = all.iter().map(given).max();
                    seen[5] += usize::from(latest > Some(given(&order)));
                }
            }
            seen[6] += usize::from(cyclic);
        }
        assert!(seen.iter().all(|&times| times > 300), "{seen:?}");
    }

    /// The module never shortens a route past orders; should a caller do it, they go.
    #[test]
    fn a_shorter_end_takes_the_orders_past_it() {
        let mut graph = OrderGraph::new();
        let a = graph.add_robot(&route(&["A0", "A1", "A2", "A3"]));
        let b = graph.add_robot(&route(&["B0", "B1", "B2", "B3"]));
        // a goes first with its node 1 and its edge from node 2
        let near = before(a, 2, b, 2);
        let far = before(a, 5, b, 5);
        assert_eq!(graph.order(&[near, far]), Ok(()));
        // b before a there would close a cycle
        let back = before(b, 2, a, 2);
        assert_eq!(graph.order(&[back]), Err(Refused::Cycle(back)));

        graph.lengthen(a, 1);
        assert_eq!(graph.orders(), BTreeSet::from([near]));
        // a's route ends on the piece now: the order is met by no progress, and no
        // search follows it
        assert_eq!(graph.waits_for_ever(b), [2]);
        assert!(!graph.way_back(&[back]));

        // longer again, it counts again
        graph.lengthen(a, 3);
        assert_eq!(graph.orders(), BTreeSet::from([near]));
        assert_eq!(graph.order(&[back]), Err(Refused::Cycle(back)));

        // never shorter than what is released
        assert_eq!(graph.progress(a, 0, 2), Ok(()));
        graph.lengthen(a, 0);
        assert_eq!(graph.released(a), Some(2));
        assert_eq!(graph.progress(a, 2, 2), Ok(()));
        assert!(graph.at_end(a));
    }

    /// What the graph writes to a checksum.
    fn written(graph: &OrderGraph) -> Written {
        let mut written = Written::default();
        graph.hash(&mut written);
        written
    }

    #[test]
    fn the_checksum_tells_orders_apart_and_which_robots_they_are() {
        let names = ["N0", "N1", "N2", "N3"];
        let mut empty = OrderGraph::new();
        for _ in 0..3 {
            empty.add_robot(&route(&names));
        }
        let with = |orders: &[Before]| {
            let mut graph = empty.clone();
            assert_eq!(graph.order(orders), Ok(()));
            written(&graph)
        };
        let one = before(0, 2, 1, 2);
        let all = [
            with(&[]),
            with(&[one]),
            // one more, and another one in its place
            with(&[one, before(0, 3, 1, 4)]),
            with(&[before(0, 3, 1, 2)]),
            with(&[before(0, 2, 1, 3)]),
            // the same pieces of other robots, and the other way round
            with(&[before(0, 2, 2, 2)]),
            with(&[before(2, 2, 1, 2)]),
            with(&[before(1, 2, 0, 2)]),
        ];
        for (i, a) in all.iter().enumerate() {
            for (j, b) in all.iter().enumerate() {
                assert_eq!(a == b, i == j, "{i} and {j}");
            }
        }
    }

    /// Orders and pairs that were there and are gone leave no trace.
    #[test]
    fn the_same_orders_give_the_same_checksum_whatever_came_before() {
        let names = ["N0", "N1", "N2", "N3"];
        let mut fresh = OrderGraph::new();
        for _ in 0..3 {
            fresh.add_robot(&route(&names));
        }
        let mut used = fresh.clone();
        let stays = [before(0, 4, 1, 4), before(2, 4, 1, 6)];
        assert_eq!(fresh.order(&[stays[0], stays[1]]), Ok(()));

        // one at a time, in another order, with others of the same pairs and of
        // more pairs, which then go: removed, cut away, and passed
        assert_eq!(used.order(&[stays[1]]), Ok(()));
        let removed = [before(0, 5, 1, 5), before(1, 0, 2, 4)];
        assert_eq!(used.order(&removed), Ok(()));
        // all of their pair, and one of a pair that stays
        let passed = [before(0, 0, 2, 2), before(0, 0, 1, 2)];
        let cut = before(2, 2, 0, 5);
        assert_eq!(used.order(&[passed[0], passed[1], stays[0], cut]), Ok(()));
        assert_ne!(written(&used), written(&fresh));
        used.remove(&removed);
        assert_eq!(used.progress(0, 0, 2), Ok(()));
        // robot 0 ends at node 2 now: its piece 5 is gone
        assert!(used.cut(0));
        used.lengthen(0, 3);
        // both drive on, and robot 0 leaves its piece 0
        assert_eq!(used.progress(0, 1, 2), Ok(()));
        assert!(used.remove_passed());
        assert_eq!(fresh.progress(0, 1, 2), Ok(()));
        assert_eq!(used.orders(), fresh.orders());
        assert_eq!(written(&used), written(&fresh));
    }

    /// A pair keeps its orders by pieces both ways; those that hold back a node come
    /// by the first robot and its piece all the same.
    #[test]
    fn orders_that_hold_back_a_node_come_sorted() {
        let mut graph = OrderGraph::new();
        let names = ["N0", "N1", "N2", "N3"];
        let a = graph.add_robot(&route(&names));
        let b = graph.add_robot(&route(&names));
        let c = graph.add_robot(&route(&names));
        // b's node 2 comes with its pieces 3 and 4
        let held = [before(a, 1, b, 4), before(a, 2, b, 3), before(c, 0, b, 3)];
        assert_eq!(graph.order(&[held[2], held[1], held[0]]), Ok(()));
        assert_eq!(graph.holding_back(b, 2), held);
    }

    /// The events that must come after `start`, found by walking over every one.
    fn walked(graph: &OrderGraph, start: Event) -> BTreeSet<Event> {
        walk(&graph.robots, &graph.orders(), start)
    }

    /// [`walked`] over these robots and every one of these orders.
    fn walk(robots: &[Progress], orders: &BTreeSet<Before>, start: Event) -> BTreeSet<Event> {
        let mut waiting: BTreeMap<Event, Vec<Event>> = BTreeMap::new();
        for &order in orders {
            let (from, to) = events(order);
            waiting.entry(from).or_default().push(to);
        }
        let mut seen = BTreeSet::new();
        let mut open = vec![start];
        while let Some(event) = open.pop() {
            if !seen.insert(event) {
                continue;
            }
            let Event { robot, moment } = event;
            let last = robots[robot].last;
            let own = |moment| Event { robot, moment };
            match moment {
                Moment::Released(k) => {
                    open.push(own(Moment::Reached(k)));
                    if k < last {
                        open.push(own(Moment::Released(k + 1)));
                    }
                }
                Moment::Reached(k) => {
                    if k < last {
                        open.push(own(Moment::Reached(k + 1)));
                    }
                }
            }
            open.extend(waiting.get(&event).into_iter().flatten());
        }
        seen
    }

    /// Orders one by one, each checked by [`walked`], all or none of them.
    fn one_by_one(graph: &mut OrderGraph, orders: &[Before]) -> Result<(), Refused> {
        let mut taken = graph.clone();
        for &order in orders {
            taken.allows(order)?;
            let (from, to) = events(order);
            if walked(&taken, to).contains(&from) {
                return Err(Refused::Cycle(order));
            }
            taken.file(order);
        }
        *graph = taken;
        Ok(())
    }

    /// [`OrderGraph::order`] takes a batch with one search where it can: on random
    /// graphs it answers and leaves behind what taking the orders one by one does,
    /// and the search finds a way back exactly where a walk over every event does.
    #[test]
    fn a_batch_is_taken_as_one_by_one() {
        // xorshift64*: the same cases on every run
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        let mut below = move |n: usize| {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            (state.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) as usize % n
        };
        let (mut taken, mut cycles, mut ways, mut none) = (0, 0, 0, 0);
        for case in 0..20_000 {
            let mut graph = OrderGraph::new();
            let robots = 2 + below(4);
            for _ in 0..robots {
                let released = below(3);
                let last = released + below(5);
                graph.push(Progress {
                    last,
                    reached: below(released + 1),
                    released,
                });
            }
            let pass = {
                let lasts: Vec<usize> = graph.robots.iter().map(|p| p.last).collect();
                move |below: &mut dyn FnMut(usize) -> usize, robot: usize| Pass {
                    robot,
                    piece: below(2 * lasts[robot] + 1),
                }
            };
            let order = |below: &mut dyn FnMut(usize) -> usize| {
                let first = below(robots);
                let then = (first + 1 + below(robots - 1)) % robots;
                Before {
                    first: pass(below, first),
                    then: pass(below, then),
                }
            };
            for _ in 0..below(16) {
                let next = order(&mut below);
                let _ = one_by_one(&mut graph, &[next]);
            }
            let batch: Vec<Before> = (0..1 + below(5)).map(|_| order(&mut below)).collect();
            let way = batch.iter().any(|&o| {
                walked(&graph, events(o).1)
                    .iter()
                    .any(|&event| batch.iter().any(|&b| events(b).0 == event))
            });
            assert_eq!(graph.way_back(&batch), way, "case {case}");
            ways += usize::from(way);
            none += usize::from(!way);
            let mut expected = graph.clone();
            let answer = one_by_one(&mut expected, &batch);
            assert_eq!(graph.order(&batch), answer, "case {case}");
            assert_eq!(graph.orders(), expected.orders(), "case {case}");
            taken += usize::from(answer.is_ok());
            cycles += usize::from(matches!(answer, Err(Refused::Cycle(_))));
        }
        let seen = [taken, cycles, ways, none];
        assert!(seen.iter().all(|&times| times > 500), "{seen:?}");
    }

    /// For the two robots' only group: how many ways to order its conflicts one by
    /// one are accepted, and whether "first robot first everywhere" and "second
    /// first everywhere" are among them.
    fn try_all_orders(a: &[&str], b: &[&str], map: &ConflictMap) -> (usize, bool, bool) {
        let spots = Spots::new(&layout(&[a, b]), map).expect("setup");
        let (a, b) = (route(a), route(b));
        let found = groups(&spots, &a, &b).expect("known names");
        assert_eq!(found.len(), 1, "{found:?}");
        let conflicts = &found[0];
        let all_b = (1usize << conflicts.len()) - 1;
        let (mut accepted, mut a_first, mut b_first) = (0, false, false);
        for choice in 0..=all_b {
            let mut graph = OrderGraph::new();
            let (ra, rb) = (graph.add_robot(&a), graph.add_robot(&b));
            let orders: Vec<Before> = conflicts
                .iter()
                .enumerate()
                .map(|(i, &(p, q))| {
                    let pa = Pass {
                        robot: ra,
                        piece: p,
                    };
                    let pb = Pass {
                        robot: rb,
                        piece: q,
                    };
                    if choice & (1 << i) == 0 {
                        Before {
                            first: pa,
                            then: pb,
                        }
                    } else {
                        Before {
                            first: pb,
                            then: pa,
                        }
                    }
                })
                .collect();
            if graph.order(&orders).is_ok() {
                accepted += 1;
                a_first |= choice == 0;
                b_first |= choice == all_b;
            }
        }
        (accepted, a_first, b_first)
    }

    #[test]
    fn head_on_group_takes_one_order_only() {
        // opposite ways along X - M - Y, with sidings at both ends
        let a = ["W", "X", "M", "Y", "Z"];
        let b = ["U", "Y", "M", "X", "V"];
        let mut map = empty_map();
        map.pairs.push(edge_pair(SMALL, "X-M", SMALL, "M-X"));
        map.pairs.push(edge_pair(SMALL, "M-Y", SMALL, "Y-M"));
        assert_eq!(try_all_orders(&a, &b, &map), (2, true, true));
        // the same with the node conflicts alone
        assert_eq!(try_all_orders(&a, &b, &empty_map()), (2, true, true));
    }

    #[test]
    fn following_group_takes_one_order_only() {
        let a = ["W", "X", "M", "Y", "Z"];
        let b = ["U", "X", "M", "Y", "V"];
        assert_eq!(try_all_orders(&a, &b, &empty_map()), (2, true, true));
    }

    #[test]
    fn separate_groups_may_be_ordered_differently() {
        // two places where only edges conflict, one after the other
        let a: &[&str] = &["A0", "A1", "A2"];
        let b: &[&str] = &["B0", "B1", "B2"];
        let mut map = empty_map();
        map.pairs.push(edge_pair(SMALL, "A0-A1", SMALL, "B0-B1"));
        map.pairs.push(edge_pair(SMALL, "A1-A2", SMALL, "B1-B2"));
        let spots = Spots::new(&layout(&[a, b]), &map).expect("setup");
        let mut graph = OrderGraph::new();
        let (ra, rb) = (graph.add_robot(&route(a)), graph.add_robot(&route(b)));
        assert_eq!(groups(&spots, &route(a), &route(b)).map(|g| g.len()), Ok(2));
        let pass = |robot, piece| Pass { robot, piece };
        let mixed = [
            Before {
                first: pass(ra, 1),
                then: pass(rb, 1),
            },
            Before {
                first: pass(rb, 3),
                then: pass(ra, 3),
            },
        ];
        assert_eq!(graph.order(&mixed), Ok(()));
    }

    #[test]
    fn circular_wait_of_three_is_refused() {
        // each robot drives over two of the crossings P, Q, R of a ring
        let routes = [
            route(&["S0", "P", "Q", "T0"]),
            route(&["S1", "Q", "R", "T1"]),
            route(&["S2", "R", "P", "T2"]),
        ];
        let mut graph = OrderGraph::new();
        for r in &routes {
            graph.add_robot(r);
        }
        // at each crossing, the robot that gets there first on its way goes first
        let at = |first: usize, then: usize| Before {
            first: Pass {
                robot: first,
                piece: 2,
            },
            then: Pass {
                robot: then,
                piece: 4,
            },
        };
        let (q, r, p) = (at(1, 0), at(2, 1), at(0, 2));
        assert_eq!(graph.order(&[q, r]), Ok(()));
        assert_eq!(graph.order(&[p]), Err(Refused::Cycle(p)));
        // the other way round at P is fine
        let p_other = Before {
            first: p.then,
            then: p.first,
        };
        assert_eq!(graph.order(&[p_other]), Ok(()));
    }

    #[test]
    fn what_is_released_does_not_wait() {
        let mut graph = OrderGraph::new();
        let a = graph.add_robot(&route(&["A", "X", "B"]));
        let b = graph.add_robot(&route(&["C", "X", "D"]));
        let pass = |robot, piece| Pass { robot, piece };
        let a_first = Before {
            first: pass(a, 2),
            then: pass(b, 2),
        };
        assert_eq!(graph.progress(b, 0, 1), Ok(()));
        assert!(graph.is_released(pass(b, 2)));
        assert_eq!(graph.order(&[a_first]), Err(Refused::Released(pass(b, 2))));
        // once a has left X the order is met and makes nobody wait
        assert_eq!(graph.progress(a, 2, 2), Ok(()));
        assert!(graph.has_left(pass(a, 2)));
        assert_eq!(graph.order(&[a_first]), Ok(()));
    }

    #[test]
    fn impossible_progress_is_reported() {
        let mut graph = OrderGraph::new();
        let a = graph.add_robot(&route(&["A", "X", "B"]));
        assert_eq!(graph.progress(a, 1, 2), Ok(()));
        // further than released, past the end, backwards, unknown robot
        for (robot, reached, released) in [(a, 2, 1), (a, 1, 3), (a, 0, 2), (7, 0, 0)] {
            let bad = BadProgress {
                robot,
                reached,
                released,
            };
            assert_eq!(graph.progress(robot, reached, released), Err(bad));
        }
    }

    #[test]
    fn refused_orders_leave_the_graph_as_it_was() {
        let mut graph = OrderGraph::new();
        let a = graph.add_robot(&route(&["A", "X", "B"]));
        let b = graph.add_robot(&route(&["C", "X"]));
        let pass = |robot, piece| Pass { robot, piece };
        let good = Before {
            first: pass(a, 2),
            then: pass(b, 2),
        };
        // b's route ends at X: b never leaves it
        let stays = Before {
            first: pass(b, 2),
            then: pass(a, 2),
        };
        assert_eq!(
            graph.order(&[good, stays]),
            Err(Refused::NeverLeft(pass(b, 2)))
        );
        assert!(!graph.is_ordered(&good));
        assert_eq!(graph.order(&[good]), Ok(()));
        // an order taken before stays when a later call is refused
        assert!(graph.order(&[good, stays]).is_err());
        assert!(graph.is_ordered(&good));

        let missing = Before {
            first: pass(a, 5),
            then: pass(b, 0),
        };
        assert_eq!(
            graph.order(&[missing]),
            Err(Refused::UnknownPass(pass(a, 5)))
        );
        let own = Before {
            first: pass(a, 0),
            then: pass(a, 2),
        };
        assert_eq!(graph.order(&[own]), Err(Refused::SameRobot(own)));
    }
}
