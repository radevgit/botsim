//! A check of how [`Traffic::add`], [`Traffic::change`],
//! [`Traffic::change_whole`] and [`Traffic::new_order`] place a route: on many small
//! random cases, against trying every "this robot before or after" for every group.
//! Only the conflicts without an order are tried; the orders of what the robot holds
//! stay.
//!
//! The brute force has its own rules for which order may be taken and its own cycle
//! check, so it shares only the groups with the code under test.

use std::collections::{BTreeMap, BTreeSet};
use std::num::NonZeroUsize;

use crate::graph::{Before, Pass};
use crate::groups::{Route, group_where, groups_where};
use crate::spots::{Piece, Spots};
use crate::testing::{SMALL, edge_pair, empty_map, lif, route};
use crate::traffic::{Cancel, Claims, NotAdded, Report, Retry, Traffic, by_loop, take_served_kept};

/// Cases of the test that always runs, and of the long one.
const CASES: u64 = 5_000;
const MANY_CASES: u64 = 1_000_000;
/// Cases with more groups for the new robot are left out (2^groups choices).
const MOST_GROUPS: usize = 12;

/// xorshift64*: the same cases on every run.
struct Random(u64);

impl Random {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) as usize % n
    }
}

/// Every node joined to every other. Opposite edges conflict, and some random
/// pairs of other edges.
fn random_spots(random: &mut Random, nodes: &[String]) -> Spots {
    let mut edges = Vec::new();
    for a in nodes {
        for b in nodes {
            if a != b {
                edges.push((format!("{a}-{b}"), a.as_str(), b.as_str()));
            }
        }
    }
    let ids: Vec<&str> = nodes.iter().map(String::as_str).collect();
    let listed: Vec<(&str, &str, &str)> = edges
        .iter()
        .map(|(id, a, b)| (id.as_str(), *a, *b))
        .collect();
    let mut map = empty_map();
    for (id, a, b) in &edges {
        map.pairs
            .push(edge_pair(SMALL, id, SMALL, &format!("{b}-{a}")));
    }
    for _ in 0..random.below(8) {
        let (p, q) = (random.below(edges.len()), random.below(edges.len()));
        map.pairs
            .push(edge_pair(SMALL, &edges[p].0, SMALL, &edges[q].0));
    }
    Spots::new(&lif(&ids, &listed), &map).expect("setup")
}

/// A random walk. It mostly keeps its first and last node off those where another
/// robot stands or ends: such routes are nearly always refused at once.
fn random_route(random: &mut Random, nodes: &[String], fleet: &Fleet) -> Route {
    let taken: BTreeSet<&Piece> = fleet
        .routes
        .iter()
        .zip(&fleet.reached)
        .flat_map(|(r, &at)| [r.pieces().get(2 * at), r.pieces().last()])
        .flatten()
        .collect();
    let mut tries = 0;
    loop {
        let first = random.below(nodes.len());
        let route = walk(random, nodes, vec![first], fleet.longer);
        let ends = [route.pieces().first(), route.pieces().last()];
        tries += 1;
        if tries > 5 || ends.into_iter().flatten().all(|p| !taken.contains(p)) {
            return route;
        }
    }
}

/// A changed route of the robot: what is released of it, then a random walk on.
fn random_change(random: &mut Random, nodes: &[String], fleet: &Fleet, robot: usize) -> Route {
    let released = fleet.routes[robot]
        .pieces()
        .iter()
        .step_by(2)
        .take(fleet.released[robot] + 1)
        .map(|piece| index_of(nodes, piece))
        .collect();
    walk_on(random, nodes, fleet, robot, released)
}

/// A new order of a robot that stands at the end of its route: a random walk from
/// there.
fn random_next(random: &mut Random, nodes: &[String], fleet: &Fleet, robot: usize) -> Route {
    let end = fleet.routes[robot].pieces().last().expect("a node");
    walk_on(random, nodes, fleet, robot, vec![index_of(nodes, end)])
}

fn index_of(nodes: &[String], piece: &Piece) -> usize {
    // (the number of a node is its place in the layout's node list)
    match *piece {
        Piece::Node(n) if n < nodes.len() => n,
        _ => panic!("not a node of the layout: {piece}"),
    }
}

/// A random walk on from `through` for a robot of the fleet. It mostly ends off the
/// nodes where another robot stands or ends.
fn walk_on(
    random: &mut Random,
    nodes: &[String],
    fleet: &Fleet,
    robot: usize,
    through: Vec<usize>,
) -> Route {
    let taken: BTreeSet<&Piece> = fleet
        .routes
        .iter()
        .zip(&fleet.reached)
        .enumerate()
        .filter(|&(other, _)| other != robot)
        .flat_map(|(_, (r, &at))| [r.pieces().get(2 * at), r.pieces().last()])
        .flatten()
        .collect();
    let mut tries = 0;
    loop {
        let route = walk(random, nodes, through.clone(), fleet.longer);
        tries += 1;
        if tries > 5 || route.pieces().last().is_some_and(|p| !taken.contains(p)) {
            return route;
        }
    }
}

/// The route through the nodes `through` and up to `5 + longer` more, each another
/// one than the one before.
fn walk(random: &mut Random, nodes: &[String], mut through: Vec<usize>, longer: usize) -> Route {
    for _ in 0..random.below(6 + longer) {
        let at = through[through.len() - 1];
        through.push((at + 1 + random.below(nodes.len() - 1)) % nodes.len());
    }
    let names: Vec<&str> = through.iter().map(|&i| nodes[i].as_str()).collect();
    route(&names)
}

/// What the test knows of the robots: route lengths and how far they are.
#[derive(Clone, Default)]
struct Fleet {
    routes: Vec<Route>,
    reached: Vec<usize>,
    released: Vec<usize>,
    /// New orders taken so far.
    new_orders: usize,
    /// How many nodes longer than usual its random routes may be.
    longer: usize,
    /// The robots the module cut back and that have not been asked to take more since:
    /// their next ask takes their part again.
    cut_back: BTreeSet<usize>,
}

impl Fleet {
    fn last(&self, robot: usize) -> usize {
        self.routes[robot].pieces().len() / 2
    }

    fn has_left(&self, pass: Pass) -> bool {
        pass.piece / 2 < self.reached[pass.robot]
    }

    /// May this order be taken, apart from cycles?
    fn may(&self, order: &Before) -> bool {
        let ends_there = order.first.piece / 2 == self.last(order.first.robot);
        let given = order.then.piece.div_ceil(2) <= self.released[order.then.robot];
        !ends_there && (!given || self.has_left(order.first))
    }

    /// Let one robot go one step, if the orders allow: release or arrive.
    fn step(&mut self, random: &mut Random, traffic: &mut Traffic) {
        if self.routes.is_empty() {
            return;
        }
        let r = random.below(self.routes.len());
        let next = self.released[r] + 1;
        if random.below(2) == 0 && next <= self.last(r) {
            let free = traffic.graph().orders().iter().all(|o| {
                o.then.robot != r || o.then.piece.div_ceil(2) > next || self.has_left(o.first)
            });
            if free {
                self.released[r] = next;
            }
        } else if self.reached[r] < self.released[r] {
            self.reached[r] += 1;
        }
        assert_eq!(
            traffic.progress(r, self.reached[r], self.released[r]),
            Ok(())
        );
    }

    /// The robots that stand at the end of their route.
    fn at_end(&self) -> Vec<usize> {
        (0..self.routes.len())
            .filter(|&r| self.reached[r] == self.last(r))
            .collect()
    }

    /// The robot stops on a node it holds and the cancelling is confirmed.
    fn cancel(&mut self, random: &mut Random, traffic: &mut Traffic, r: usize) {
        let node = self.reached[r] + random.below(self.released[r] - self.reached[r] + 1);
        let confirmed = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(node),
        };
        assert_eq!(traffic.cancelled(r, confirmed), Ok(true));
        (self.reached[r], self.released[r]) = (node, node);
        self.routes[r].cut(node);
    }

    /// The fleet's side of a new order.
    fn restart(&mut self, r: usize, route: Route) {
        self.routes[r] = route;
        (self.reached[r], self.released[r]) = (0, 0);
    }

    /// One thing happens to the robots: mostly one goes a step, else its route is
    /// changed, cut short, or cancelled and confirmed, or a robot at the end of its
    /// route gets a new order.
    fn happen(&mut self, random: &mut Random, nodes: &[String], traffic: &mut Traffic) {
        if self.routes.is_empty() {
            return;
        }
        let what = random.below(10);
        let at_end = self.at_end();
        if what > 3 || (what == 3 && at_end.is_empty()) {
            return self.step(random, traffic);
        }
        if what == 3 {
            let r = at_end[random.below(at_end.len())];
            let route = random_next(random, nodes, self, r);
            match traffic.new_order(r, route.clone()) {
                // where nothing is taken, it is on the new order all the same
                Ok(()) | Err(NotAdded::Reroute(_)) => {
                    self.restart(r, taken(traffic, r, route));
                    self.new_orders += 1;
                }
                Err(other) => panic!("{other}"),
            }
            assert_eq!(traffic.graph().released(r), Some(self.released[r]));
            return;
        }
        let r = random.below(self.routes.len());
        match what {
            0 => {
                let route = random_change(random, nodes, self, r);
                let before = held(traffic, self.routes.len());
                match traffic.change(r, route.clone()) {
                    Ok(()) | Err(NotAdded::Reroute(_)) => {
                        self.routes[r] = taken(traffic, r, route);
                    }
                    Err(other) => panic!("{other}"),
                }
                learn_cuts(traffic, &before, r, self, None);
            }
            1 => {
                assert!(traffic.cut_short(r));
                self.routes[r].cut(self.released[r]);
            }
            _ => self.cancel(random, traffic, r),
        }
        assert_eq!(traffic.graph().released(r), Some(self.released[r]));
    }
}

/// The part of `route` the module has taken for the robot.
fn taken(traffic: &Traffic, robot: usize, mut route: Route) -> Route {
    route.cut(traffic.route_end(robot).expect("a robot of the module"));
    route
}

/// What the module holds before a change: where each route ends, and the orders.
struct Held {
    ends: Vec<Option<usize>>,
    orders: BTreeSet<Before>,
}

fn held(traffic: &Traffic, robots: usize) -> Held {
    Held {
        ends: (0..robots).map(|r| traffic.route_end(r)).collect(),
        orders: traffic.graph().orders(),
    }
}

/// Rule (ii) of a change: when a robot's new route is refused, the robots behind it
/// that refused it are cut back to the first node where an order from it holds them,
/// if nothing is released to them beyond that node. The model learns the cut from the
/// module, and checks it against that rule before it takes it into the fleet (and into
/// `kept`, the orders that stay, if given). Nothing else may change a route end of
/// another robot. Returns the robots cut.
fn learn_cuts(
    traffic: &Traffic,
    before: &Held,
    robot: usize,
    fleet: &mut Fleet,
    mut kept: Option<&mut BTreeSet<Before>>,
) -> Vec<usize> {
    let mut cut = Vec::new();
    for (b, was) in before.ends.iter().enumerate() {
        let (Some(was), Some(now)) = (*was, traffic.route_end(b)) else {
            continue;
        };
        if b == robot || now == was {
            continue;
        }
        assert!(now < was, "robot {b} cut to {now} from {was}");
        // the first node where an order from `robot` holds `b` back, before the cut and
        // after `robot`'s own route is cut short to what is released to it (as the
        // change does first)
        let shared = before
            .orders
            .iter()
            .filter(|o| o.first.robot == robot && o.then.robot == b)
            .filter(|o| o.first.piece <= 2 * fleet.released[robot])
            .filter(|o| !fleet.has_left(o.first))
            .map(|o| o.then.piece.div_ceil(2))
            .filter(|&n| n < was)
            .min();
        assert_eq!(
            shared,
            Some(now),
            "robot {b} cut where {robot} does not hold it back"
        );
        assert!(
            fleet.released[b] <= now,
            "robot {b} cut past what is released to it"
        );
        fleet.routes[b].cut(now);
        fleet.cut_back.insert(b);
        if let Some(kept) = kept.as_deref_mut() {
            let beyond = |p: Pass| p.robot == b && p.piece > 2 * now;
            kept.retain(|o| !beyond(o.first) && !beyond(o.then));
        }
        cut.push(b);
    }
    cut
}

/// Can the events of all robots be put in a line that keeps their own sequence and
/// all orders? (Take away, again and again, an event nothing waits before.)
fn free_of_cycles(lasts: &[usize], orders: &[Before]) -> bool {
    // per robot the releases of nodes 0..=last, then the arrivals
    let mut start = vec![0];
    for last in lasts {
        start.push(start[start.len() - 1] + 2 * (last + 1));
    }
    let released = |r: usize, k: usize| start[r] + k;
    let reached = |r: usize, k: usize| start[r] + lasts[r] + 1 + k;
    let events = start[lasts.len()];
    let mut later = vec![Vec::new(); events];
    for (r, &last) in lasts.iter().enumerate() {
        for k in 0..=last {
            later[released(r, k)].push(reached(r, k));
            if k < last {
                later[released(r, k)].push(released(r, k + 1));
                later[reached(r, k)].push(reached(r, k + 1));
            }
        }
    }
    for o in orders {
        let leaves_at = o.first.piece / 2 + 1;
        // a pass at the end of a route is never over: nothing waits before it
        if leaves_at <= lasts[o.first.robot] {
            later[reached(o.first.robot, leaves_at)]
                .push(released(o.then.robot, o.then.piece.div_ceil(2)));
        }
    }
    let mut before = vec![0usize; events];
    for &to in later.iter().flatten() {
        before[to] += 1;
    }
    let mut open: Vec<usize> = (0..events).filter(|&e| before[e] == 0).collect();
    let mut taken = 0;
    while let Some(e) = open.pop() {
        taken += 1;
        for &to in &later[e] {
            before[to] -= 1;
            if before[to] == 0 {
                open.push(to);
            }
        }
    }
    taken == events
}

/// How often each kind of case came up.
#[derive(Debug, Default)]
struct Seen {
    /// Placed, and only where it cannot wait did the new robot go first.
    placed: usize,
    /// Placed, and it also had to go first somewhere to keep clear of a cycle.
    overtook: usize,
    /// As `overtook`, in two groups or more.
    overtook_twice: usize,
    /// Refused although each group on its own could go one way or the other.
    refused_for_cycles: usize,
    /// Refused because some group can go neither way.
    refused_at_once: usize,
    left_out: usize,
    /// The robot had orders already, from what is released to it.
    kept_orders: usize,
    /// Some group had conflicts with an order and conflicts without.
    partly_ordered: usize,
    /// Some robot was waiting for a route that was cut short.
    waiting_for_ever: usize,
    /// The robot's route was one cut short that another robot was waiting for.
    awaited_end: usize,
    /// Some robot had been given a new order before.
    after_a_new_order: usize,
    /// Only a first part of the route was taken.
    taken_partly: usize,
    /// A whole change taken whose route reaches beyond its first part.
    rest_later: usize,
}

/// Random robots that have been added, have moved on and may have had their routes
/// changed or cancelled and new orders.
struct State {
    random: Random,
    nodes: Vec<String>,
    spots: Spots,
    traffic: Traffic,
    fleet: Fleet,
}

fn random_state(seed: u64) -> State {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let nodes: Vec<String> = (0..6 + random.below(7)).map(|i| format!("N{i}")).collect();
    let spots = random_spots(&mut random, &nodes);
    let mut traffic = Traffic::new(spots.clone());
    let mut fleet = Fleet::default();
    for _ in 0..4 + random.below(20) {
        if fleet.routes.len() < 5 && random.below(3) == 0 {
            let route = random_route(&mut random, &nodes, &fleet);
            let new = fleet.routes.len();
            match traffic.add(route.clone()) {
                // where nothing is taken, it stands on its first node
                Ok(_) | Err(NotAdded::Standing { .. }) => {}
                Err(other) => panic!("{other}"),
            }
            fleet.routes.push(taken(&traffic, new, route));
            fleet.reached.push(0);
            fleet.released.push(0);
        } else {
            fleet.happen(&mut random, &nodes, &mut traffic);
        }
    }
    State {
        random,
        nodes,
        spots,
        traffic,
        fleet,
    }
}

/// [`group_where`] walks one group alone: on random routes, with random pairs
/// left out, it is the group of [`groups_where`] that holds the pair, or none.
#[test]
fn one_group_walked_alone_is_the_group_among_all() {
    let mut with_several = 0;
    for seed in 1..=CASES {
        let mut s = random_state(seed);
        let a = random_route(&mut s.random, &s.nodes, &s.fleet);
        let b = random_route(&mut s.random, &s.nodes, &s.fleet);
        let (k, n) = (s.random.below(1000), 2 + s.random.below(9));
        let live = |p: usize, q: usize| !(7 * p + 13 * q + k).is_multiple_of(n);
        let all = groups_where(&s.spots, &a, &b, live).expect("known names");
        with_several += usize::from(all.len() > 1);
        for p in 0..a.pieces().len() {
            for q in 0..b.pieces().len() {
                let alone = group_where(&s.spots, &a, &b, (p, q), live).expect("known names");
                let among = all.iter().find(|g| g.contains(&(p, q)));
                assert_eq!(alone, among.cloned().unwrap_or_default(), "seed {seed}");
            }
        }
    }
    assert!(with_several > 100, "{with_several}");
}

/// A new robot is added.
fn add_case(seed: u64, seen: &mut Seen) {
    let mut s = random_state(seed);
    let route = random_route(&mut s.random, &s.nodes, &s.fleet);
    let new = s.fleet.routes.len();
    s.fleet.routes.push(route.clone());
    s.fleet.reached.push(0);
    s.fleet.released.push(0);
    let place = |t: &mut Traffic| match t.add(route) {
        Ok(robot) => {
            assert_eq!(robot, new);
            Ok(())
        }
        Err(NotAdded::Standing { robot, why, .. }) => {
            assert_eq!(robot, new);
            Err(*why)
        }
        Err(other) => Err(other),
    };
    let kept = what_stays(&s, new);
    judge(seed, s, new, kept, place, seen, None);
}

/// A random state with at least one robot.
fn random_fleet(seed: u64) -> State {
    let mut s = random_state(seed);
    if s.fleet.routes.is_empty() {
        let route = random_route(&mut s.random, &s.nodes, &s.fleet);
        assert_eq!(s.traffic.add(route.clone()), Ok(0), "seed {seed}");
        assert_eq!(s.traffic.route_end(0), Some(route.pieces().len() / 2));
        s.fleet.routes.push(route);
        s.fleet.reached.push(0);
        s.fleet.released.push(0);
    }
    s
}

/// The orders that stay when the unreleased part of a robot's route is replaced:
/// all but those about what is not released to it.
fn what_stays(s: &State, robot: usize) -> BTreeSet<Before> {
    let released = s.fleet.released[robot];
    let open = |p: Pass| p.robot == robot && p.piece > 2 * released;
    let orders = s.traffic.graph().orders().into_iter();
    orders.filter(|o| !open(o.first) && !open(o.then)).collect()
}

/// Is the robot's route one cut short that another robot is waiting for? Only such
/// a route has orders that wait for its end.
fn is_awaited(s: &State, robot: usize) -> bool {
    let end = 2 * s.fleet.last(robot);
    let orders = s.traffic.graph().orders();
    orders
        .iter()
        .any(|o| o.first.robot == robot && o.first.piece == end)
}

/// A robot's route is changed beyond what is released.
fn change_case(seed: u64, seen: &mut Seen) {
    let mut s = random_fleet(seed);
    let robot = s.random.below(s.fleet.routes.len());
    seen.awaited_end += usize::from(is_awaited(&s, robot));
    let route = random_change(&mut s.random, &s.nodes, &s.fleet, robot);
    let kept = what_stays(&s, robot);
    s.fleet.routes[robot] = route.clone();
    let place = |t: &mut Traffic| t.change(robot, route);
    judge(seed, s, robot, kept, place, seen, None);
}

/// A robot that stands at the end of its route gets a new order. If none does, one
/// is made to by a confirmed cancel.
fn new_order_case(seed: u64, seen: &mut Seen) {
    let mut s = random_fleet(seed);
    let mut at_end = s.fleet.at_end();
    if at_end.is_empty() {
        let r = s.random.below(s.fleet.routes.len());
        s.fleet.cancel(&mut s.random, &mut s.traffic, r);
        at_end.push(r);
    }
    let robot = at_end[s.random.below(at_end.len())];
    seen.awaited_end += usize::from(is_awaited(&s, robot));
    let route = random_next(&mut s.random, &s.nodes, &s.fleet, robot);
    // the orders about the node it stands on go over to piece 0, those about the
    // pieces it has left go
    let end = 2 * s.fleet.last(robot);
    let renamed = |p: Pass| {
        if p.robot != robot {
            Some(p)
        } else {
            (p.piece == end).then_some(Pass { robot, piece: 0 })
        }
    };
    let kept = s
        .traffic
        .graph()
        .orders()
        .into_iter()
        .filter_map(|o| {
            Some(Before {
                first: renamed(o.first)?,
                then: renamed(o.then)?,
            })
        })
        .collect();
    s.fleet.restart(robot, route.clone());
    let place = |t: &mut Traffic| t.new_order(robot, route);
    judge(seed, s, robot, kept, place, seen, None);
}

/// The choices there are for the route of one robot.
struct Choices {
    /// Per group the orders still to be chosen: with the robot waiting, and first.
    groups: Vec<[Vec<Before>; 2]>,
    /// Some group has conflicts with an order and conflicts without.
    partly_ordered: bool,
}

fn choices(spots: &Spots, fleet: &Fleet, robot: usize, kept: &BTreeSet<Before>) -> Choices {
    let pass = |robot, piece| Pass { robot, piece };
    let mut groups = Vec::new();
    let mut partly_ordered = false;
    for (other, theirs) in fleet.routes.iter().enumerate() {
        if other == robot {
            continue;
        }
        let found = groups_where(spots, theirs, &fleet.routes[robot], |q, p| {
            !fleet.has_left(pass(other, q)) && !fleet.has_left(pass(robot, p))
        })
        .expect("known names");
        for group in found {
            let (waits, first): (Vec<Before>, Vec<Before>) = group
                .iter()
                .map(|&(q, p)| {
                    let (first, then) = (pass(other, q), pass(robot, p));
                    (
                        Before { first, then },
                        Before {
                            first: then,
                            then: first,
                        },
                    )
                })
                .filter(|(a, b)| !kept.contains(a) && !kept.contains(b))
                .unzip();
            if !waits.is_empty() {
                partly_ordered |= waits.len() < group.len();
                groups.push([waits, first]);
            }
        }
    }
    Choices {
        groups,
        partly_ordered,
    }
}

/// Brute force: every valid choice, bit i set = the robot goes first in group i.
fn valid(fleet: &Fleet, old: &[Before], groups: &[[Vec<Before>; 2]]) -> Vec<usize> {
    let lasts: Vec<usize> = (0..fleet.routes.len()).map(|r| fleet.last(r)).collect();
    (0..1usize << groups.len())
        .filter(|mask| {
            let mut orders = old.to_vec();
            for (i, choice) in groups.iter().enumerate() {
                let taken = &choice[(mask >> i) & 1];
                if !taken.iter().all(|o| fleet.may(o)) {
                    return false;
                }
                orders.extend(taken);
            }
            free_of_cycles(&lasts, &orders)
        })
        .collect()
}

/// `place` puts the route of `robot`, which the fleet has already, into the module:
/// compare what it does with every choice there is. The orders in `kept` stay.
///
/// Where the module takes only a first part, the whole route must have no valid
/// choice, and the part is checked like a whole route. That no longer part could
/// have been taken is **not** checked. A refused robot's route ends at
/// `refused_end`, without one at what is released to it.
fn judge(
    seed: u64,
    s: State,
    robot: usize,
    mut kept: BTreeSet<Before>,
    place: impl FnOnce(&mut Traffic) -> Result<(), NotAdded>,
    seen: &mut Seen,
    refused_end: Option<usize>,
) {
    let State {
        spots,
        mut traffic,
        mut fleet,
        ..
    } = s;
    let mut old: Vec<Before> = kept.iter().copied().collect();
    let mut whole = choices(&spots, &fleet, robot, &kept);
    if whole.groups.len() > MOST_GROUPS {
        seen.left_out += 1;
        return;
    }
    seen.kept_orders += usize::from(
        old.iter()
            .any(|o| o.first.robot == robot || o.then.robot == robot),
    );
    seen.partly_ordered += usize::from(whole.partly_ordered);
    seen.after_a_new_order += usize::from(fleet.new_orders > 0);
    // not `reroute_needed`: that is also said for a route that was refused
    seen.waiting_for_ever +=
        usize::from((0..fleet.routes.len()).any(|r| !traffic.graph().waits_for_ever(r).is_empty()));
    let lasts: Vec<usize> = (0..fleet.routes.len()).map(|r| fleet.last(r)).collect();
    assert!(free_of_cycles(&lasts, &old), "seed {seed}: cycle before");
    let mut valid_whole = valid(&fleet, &old, &whole.groups);

    let before = held(&traffic, fleet.routes.len());
    let answer = place(&mut traffic);
    // a refused route may have cut robots behind it back: the whole route is judged
    // again on the fleet as the module now has it
    if !learn_cuts(&traffic, &before, robot, &mut fleet, Some(&mut kept)).is_empty() {
        old = kept.iter().copied().collect();
        whole = choices(&spots, &fleet, robot, &kept);
        valid_whole = valid(&fleet, &old, &whole.groups);
    }

    match answer {
        Ok(()) => {
            let part = taken(&traffic, robot, fleet.routes[robot].clone());
            let cut = part.pieces().len() < fleet.routes[robot].pieces().len();
            let (choices, valid) = if cut {
                assert!(valid_whole.is_empty(), "seed {seed}: cut {valid_whole:?}");
                fleet.routes[robot] = part;
                // a part goes beyond what is held
                assert!(fleet.last(robot) > fleet.released[robot], "seed {seed}");
                let part = choices(&spots, &fleet, robot, &kept);
                if part.groups.len() > MOST_GROUPS {
                    seen.left_out += 1;
                    return;
                }
                seen.taken_partly += 1;
                let valid = valid(&fleet, &old, &part.groups);
                (part.groups, valid)
            } else {
                (whole.groups, valid_whole)
            };
            // the groups where it cannot wait
            let must = (0..choices.len())
                .filter(|&i| !choices[i][0].iter().all(|o| fleet.may(o)))
                .fold(0usize, |mask, i| mask | 1 << i);
            let orders: BTreeSet<Before> = traffic.graph().orders();
            let mut expected = kept.clone();
            let mut mask = 0;
            for (i, [waits, first]) in choices.iter().enumerate() {
                let has = |group: &[Before]| group.iter().all(|o| orders.contains(o));
                assert!(
                    has(waits) != has(first),
                    "seed {seed}: group {i} not ordered"
                );
                if has(first) {
                    mask |= 1 << i;
                    expected.extend(first);
                } else {
                    expected.extend(waits);
                }
            }
            assert_eq!(orders, expected, "seed {seed}: other orders than chosen");
            assert!(valid.contains(&mask), "seed {seed}: invalid placement");
            // it goes first nowhere it could have waited
            assert!(
                valid.iter().all(|v| v & mask == mask),
                "seed {seed}: went first without need, {mask:b} of {valid:?}"
            );
            match (mask & !must).count_ones() {
                0 => seen.placed += 1,
                n => {
                    seen.overtook += 1;
                    seen.overtook_twice += usize::from(n > 1);
                }
            }
        }
        Err(NotAdded::Reroute(_)) => {
            assert!(
                valid_whole.is_empty(),
                "seed {seed}: missed {valid_whole:?}"
            );
            // it holds no more than it did (a refused whole change: what it did)
            assert_eq!(
                traffic.route_end(robot),
                Some(refused_end.unwrap_or(fleet.released[robot]))
            );
            let neither = whole
                .groups
                .iter()
                .any(|c| c.iter().all(|way| !way.iter().all(|o| fleet.may(o))));
            if neither {
                seen.refused_at_once += 1;
            } else {
                seen.refused_for_cycles += 1;
            }
        }
        Err(other) => panic!("seed {seed}: {other}"),
    }
}

#[test]
fn placing_a_route_agrees_with_brute_force() {
    compare(CASES, add_case);
}

#[test]
fn changing_a_route_agrees_with_brute_force() {
    compare_known(CASES, change_case);
}

#[test]
fn a_new_order_agrees_with_brute_force() {
    compare_known(CASES, new_order_case);
}

/// The random spots, with every second node inside a stretch if the claims keep
/// stretches whole.
fn with_stretches(mut spots: Spots, nodes: &[String], claims: Claims) -> Spots {
    if claims.whole_stretches {
        let every = (0..nodes.len()).step_by(2).map(Piece::Node);
        spots.set_stretches(every.collect());
    }
    spots
}

/// Where the longest part may end that the claims allow a robot released up to node
/// `released` on `route`; worked out apart from the module.
fn furthest_end(spots: &Spots, claims: Claims, route: &Route, released: usize) -> usize {
    let whole = route.pieces().len() / 2;
    let Some(horizon) = claims.horizon else {
        return whole;
    };
    let mut end = whole.min(released + horizon.get());
    while claims.whole_stretches && end < whole && spots.inside_stretch(&route.pieces()[2 * end]) {
        end += 1;
    }
    end
}

/// What every state under a horizon must keep: no part ends beyond what the claims
/// allow, nor, beyond what is released, inside a stretch kept whole; and every
/// conflict between two parts, neither pass over, has an order, unless both are
/// released (robots that stand in conflicting places already). `offered` is the
/// route each robot was offered last, the fleet's routes are the parts taken.
fn check_claims(
    seed: u64,
    traffic: &Traffic,
    spots: &Spots,
    claims: Claims,
    fleet: &Fleet,
    offered: &[Route],
) {
    if claims.horizon.is_none() {
        return;
    }
    for (a, whole) in offered.iter().enumerate() {
        let (end, released) = (fleet.last(a), fleet.released[a]);
        let furthest = furthest_end(spots, claims, whole, released);
        assert!(
            end <= furthest.max(released),
            "seed {seed}: robot {a} too far"
        );
        let inside = claims.whole_stretches
            && end < whole.pieces().len() / 2
            && spots.inside_stretch(&whole.pieces()[2 * end]);
        assert!(
            end == released || !inside,
            "seed {seed}: robot {a} ends inside a stretch"
        );
        for b in 0..a {
            let live = |p, q| {
                let graph = traffic.graph();
                !graph.has_left(Pass { robot: a, piece: p })
                    && !graph.has_left(Pass { robot: b, piece: q })
            };
            let groups = groups_where(spots, &fleet.routes[a], &fleet.routes[b], live);
            for (p, q) in groups.expect("known names").into_iter().flatten() {
                let (x, y) = (Pass { robot: a, piece: p }, Pass { robot: b, piece: q });
                let graph = traffic.graph();
                assert!(
                    graph.is_ordered(&Before { first: x, then: y })
                        || graph.is_ordered(&Before { first: y, then: x })
                        || (graph.is_released(x) && graph.is_released(y)),
                    "seed {seed}: no order between {x:?} and {y:?}"
                );
            }
        }
    }
}

/// The pieces that robot `r`, released further just now from node `from`, has got
/// conflict with none another robot holds.
fn check_given(seed: u64, traffic: &Traffic, spots: &Spots, fleet: &Fleet, r: usize, from: usize) {
    let to = traffic.graph().released(r).expect("a robot");
    let mine = &fleet.routes[r];
    for p in 2 * from + 1..=2 * to {
        let piece = &mine.pieces()[p];
        for (other, theirs) in fleet.routes.iter().enumerate() {
            if other == r {
                continue;
            }
            for q in 0..=2 * fleet.released[other] {
                if fleet.has_left(Pass {
                    robot: other,
                    piece: q,
                }) {
                    continue;
                }
                let held = &theirs.pieces()[q];
                assert_eq!(
                    spots.conflict(mine.type_number(), piece, theirs.type_number(), held),
                    Some(false),
                    "seed {seed}: robot {r} gets {piece} while robot {other} holds {held}"
                );
            }
        }
    }
}

/// How often each kind of longer part under a horizon came up.
#[derive(Debug, Default)]
struct Further {
    /// Taken as far as the claims allow, less far, and not at all.
    whole: usize,
    part: usize,
    refused: usize,
    /// With a group ordered one way that the rest has to follow: the robot waiting,
    /// and going first; and with new pieces joining runs ordered both ways.
    follows_them: usize,
    follows_it: usize,
    joins: usize,
    left_out: usize,
}

/// As [`choices`], for a longer part under a horizon: in a group some of whose
/// conflicts have an order, the others get that direction, or there is no choice.
/// With each group, which of the two ways it may go.
fn further_choices(
    spots: &Spots,
    fleet: &Fleet,
    robot: usize,
    kept: &BTreeSet<Before>,
    seen: &mut Further,
) -> (Vec<[Vec<Before>; 2]>, Vec<[bool; 2]>) {
    let pass = |robot, piece| Pass { robot, piece };
    let (mut groups, mut ways) = (Vec::new(), Vec::new());
    for (other, theirs) in fleet.routes.iter().enumerate() {
        if other == robot {
            continue;
        }
        let found = groups_where(spots, theirs, &fleet.routes[robot], |q, p| {
            !fleet.has_left(pass(other, q)) && !fleet.has_left(pass(robot, p))
        })
        .expect("known names");
        for group in found {
            let (mut waits, mut first) = (Vec::new(), Vec::new());
            let (mut they_go, mut it_goes) = (false, false);
            for (q, p) in group {
                let (a, b) = (pass(other, q), pass(robot, p));
                let waiting = Before { first: a, then: b };
                let going = Before { first: b, then: a };
                they_go |= kept.contains(&waiting);
                it_goes |= kept.contains(&going);
                if !kept.contains(&waiting) && !kept.contains(&going) {
                    waits.push(waiting);
                    first.push(going);
                }
            }
            if !waits.is_empty() {
                seen.follows_them += usize::from(they_go && !it_goes);
                seen.follows_it += usize::from(it_goes && !they_go);
                seen.joins += usize::from(they_go && it_goes);
                groups.push([waits, first]);
                ways.push([!it_goes, !they_go]);
            }
        }
    }
    (groups, ways)
}

/// What one release without a further node, which only takes more of a route, does
/// under a horizon: against every choice there is. `longest` is the route of robot
/// `r` as far as the claims allow, further than what is taken. The orders there are
/// all stay. The part taken has an order for each conflict that had none, and the
/// robot goes first in none of the groups where it could wait. Where it takes less
/// than the claims allow, there must be no choice for as far as they allow; that no
/// longer part than the one taken could be is **not** checked.
fn further_case(
    seed: u64,
    traffic: &Traffic,
    spots: &Spots,
    fleet: &Fleet,
    longest: &Route,
    r: usize,
    seen: &mut Further,
) {
    let (end, released) = (fleet.last(r), fleet.released[r]);
    let target = longest.pieces().len() / 2;
    let kept = traffic.graph().orders();
    let old: Vec<Before> = kept.iter().copied().collect();
    let mut trial = traffic.clone();
    by_loop::uncounted(|| trial.release(r, released)).expect("a robot");
    let taken_to = trial.route_end(r).expect("a robot");
    let orders = trial.graph().orders();
    assert!(orders.is_superset(&kept), "seed {seed}: a place is lost");

    let up_to = |node: usize| {
        let mut longer = fleet.clone();
        longer.routes[r] = longest.clone();
        longer.routes[r].cut(node);
        longer
    };
    let judge = |fleet: &Fleet, seen: &mut Further| {
        let (groups, ways) = further_choices(spots, fleet, r, &kept, seen);
        (groups.len() <= MOST_GROUPS).then(|| {
            let valid: Vec<usize> = valid(fleet, &old, &groups)
                .into_iter()
                .filter(|mask| ways.iter().enumerate().all(|(i, way)| way[(mask >> i) & 1]))
                .collect();
            (groups, valid)
        })
    };
    let Some((mut groups, mut valid_there)) = judge(&up_to(target), seen) else {
        seen.left_out += 1;
        return;
    };
    assert!(taken_to >= end && taken_to <= target, "seed {seed}");
    if taken_to < target {
        // a robot the module cut back takes its part again on its next ask (rule (ii)):
        // until then it may take less than the model allows
        assert!(
            fleet.cut_back.contains(&r) || valid_there.is_empty(),
            "seed {seed}: missed {valid_there:?}"
        );
        if taken_to == end {
            assert_eq!(orders, kept, "seed {seed}: orders without a longer part");
            seen.refused += 1;
            return;
        }
        let Some(shorter) = judge(&up_to(taken_to), &mut Further::default()) else {
            seen.left_out += 1;
            return;
        };
        (groups, valid_there) = shorter;
        seen.part += 1;
    } else {
        seen.whole += 1;
    }
    let mut expected = kept.clone();
    let mut mask = 0;
    for (i, [waits, first]) in groups.iter().enumerate() {
        let has = |group: &[Before]| group.iter().all(|o| orders.contains(o));
        assert!(
            has(waits) != has(first),
            "seed {seed}: group {i} not ordered"
        );
        if has(first) {
            mask |= 1 << i;
            expected.extend(first);
        } else {
            expected.extend(waits);
        }
    }
    assert_eq!(orders, expected, "seed {seed}: other orders than chosen");
    assert!(
        valid_there.contains(&mask),
        "seed {seed}: invalid placement"
    );
    assert!(
        valid_there.iter().all(|v| v & mask == mask),
        "seed {seed}: went first without need, {mask:b} of {valid_there:?}"
    );
}

/// [`Traffic::change_whole`], checked: refused, everything the module keeps is as
/// it was; taken, the module is as [`Traffic::change`] leaves it.
fn change_whole_checked(traffic: &mut Traffic, robot: usize, route: Route) -> Result<(), NotAdded> {
    let kept = traffic.whole_state();
    let mut plain = traffic.clone();
    let answer = traffic.change_whole(robot, route.clone());
    if answer.is_ok() {
        assert_eq!(plain.change(robot, route), Ok(()));
        assert_eq!(traffic.state(), plain.state(), "not as change leaves it");
    } else {
        assert_eq!(
            traffic.whole_state(),
            kept,
            "a refused change changed the module"
        );
    }
    answer
}

/// A whole change of the route of `robot` in a state a walk has come to, against
/// every choice for its first part: taken up to where the claims allow, worked out
/// apart from the module, or refused because that part has no valid choice. The
/// state itself is not changed.
#[allow(clippy::too_many_arguments)]
fn whole_change_case(
    seed: u64,
    traffic: &Traffic,
    nodes: &[String],
    spots: &Spots,
    claims: Claims,
    fleet: &Fleet,
    robot: usize,
    route: Route,
    seen: &mut Seen,
) {
    let end = furthest_end(spots, claims, &route, fleet.released[robot]);
    let old_end = fleet.last(robot);
    let mut part = route.clone();
    part.cut(end);
    let rest = part.pieces().len() < route.pieces().len();
    let mut s = State {
        // (not used: the case is made already)
        random: Random(1),
        nodes: nodes.to_vec(),
        spots: spots.clone(),
        traffic: traffic.clone(),
        fleet: fleet.clone(),
    };
    seen.awaited_end += usize::from(is_awaited(&s, robot));
    let kept = what_stays(&s, robot);
    s.fleet.routes[robot] = part;
    let mut taken_rest = false;
    let place = |t: &mut Traffic| {
        let answer = change_whole_checked(t, robot, route);
        if answer.is_ok() {
            assert_eq!(t.route_end(robot), Some(end), "seed {seed}: not the part");
            taken_rest = rest;
        }
        answer
    };
    judge(seed, s, robot, kept, place, seen, Some(old_end));
    seen.rest_later += usize::from(taken_rest);
}

/// Robots that ask for releases again and again, between whatever else happens to
/// them; returns how many attempts the module would have skipped. In tests it makes
/// those all the same and panics if one succeeds or changes something. No release
/// gives a piece that conflicts with a held one. Under a horizon the claims are
/// checked after every step, and every longer part against every choice. With
/// `whole` the changes of routes are whole ones, each checked
/// ([`whole_change_case`]).
fn releases_between_changes(
    seed: u64,
    claims: Claims,
    seen: &mut Further,
    mut whole: Option<&mut Seen>,
) -> usize {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let nodes: Vec<String> = (0..6 + random.below(7)).map(|i| format!("N{i}")).collect();
    let spots = with_stretches(random_spots(&mut random, &nodes), &nodes, claims);
    let mut traffic = Traffic::new(spots.clone());
    traffic.set_claims(claims);
    let mut fleet = Fleet::default();
    // the route each robot was offered last; the module has a first part of it
    let mut offered: Vec<Route> = Vec::new();
    for _ in 0..200 {
        let robots = fleet.routes.len();
        if robots == 0 || (robots < 5 && random.below(20) == 0) {
            let route = random_route(&mut random, &nodes, &fleet);
            match traffic.add(route.clone()) {
                Ok(_) | Err(NotAdded::Standing { .. }) => {}
                Err(other) => panic!("seed {seed}: {other}"),
            }
            fleet.routes.push(taken(&traffic, robots, route.clone()));
            fleet.reached.push(0);
            fleet.released.push(0);
            offered.push(route);
        } else {
            let r = random.below(robots);
            match random.below(20) {
                0 => {
                    let route = random_change(&mut random, &nodes, &fleet, r);
                    if let Some(whole) = whole.as_deref_mut() {
                        let new = route.clone();
                        whole_change_case(
                            seed, &traffic, &nodes, &spots, claims, &fleet, r, new, whole,
                        );
                        // refused, the module keeps the route offered before
                        match change_whole_checked(&mut traffic, r, route.clone()) {
                            Ok(()) => offered[r] = route,
                            Err(NotAdded::Reroute(_)) => {}
                            Err(other) => panic!("seed {seed}: {other}"),
                        }
                    } else {
                        let before = held(&traffic, robots);
                        match traffic.change(r, route.clone()) {
                            Ok(()) | Err(NotAdded::Reroute(_)) => offered[r] = route,
                            Err(other) => panic!("seed {seed}: {other}"),
                        }
                        learn_cuts(&traffic, &before, r, &mut fleet, None);
                    }
                }
                1 => {
                    assert!(traffic.cut_short(r));
                    offered[r] = taken(&traffic, r, offered[r].clone());
                }
                2 => {
                    fleet.cancel(&mut random, &mut traffic, r);
                    offered[r] = fleet.routes[r].clone();
                }
                3 | 4 if fleet.reached[r] == fleet.last(r) => {
                    let route = random_next(&mut random, &nodes, &fleet, r);
                    match traffic.new_order(r, route.clone()) {
                        Ok(()) | Err(NotAdded::Reroute(_)) => {
                            offered[r] = route;
                            fleet.reached[r] = 0;
                        }
                        Err(other) => panic!("seed {seed}: {other}"),
                    }
                }
                // one that goes on, or only reports what it reported before
                5..=8 => {
                    if fleet.reached[r] < fleet.released[r] && random.below(2) == 0 {
                        fleet.reached[r] += 1;
                    }
                    let report = Report {
                        robot: r,
                        reached: fleet.reached[r],
                        released: fleet.released[r],
                    };
                    assert_eq!(traffic.cycle_start(&[report]), [], "seed {seed}");
                }
                9 => {
                    let from = fleet.released[r];
                    if traffic.give_next(r) {
                        fleet.routes[r] = taken(&traffic, r, offered[r].clone());
                        check_given(seed, &traffic, &spots, &fleet, r, from);
                    }
                }
                _ => {
                    let from = fleet.released[r];
                    let limit = from + random.below(3);
                    let target = furthest_end(&spots, claims, &offered[r], from);
                    if claims.horizon.is_some() && target > fleet.last(r) {
                        let mut longest = offered[r].clone();
                        longest.cut(target);
                        further_case(seed, &traffic, &spots, &fleet, &longest, r, seen);
                    }
                    let taken_before = traffic.route_end(r);
                    assert!(traffic.release(r, limit).is_some());
                    // the relaxation of further_case lasts until the robot has its full
                    // allowed part, or a release took nothing more
                    let now_end = traffic.route_end(r);
                    if now_end == Some(target) || now_end == taken_before {
                        fleet.cut_back.remove(&r);
                    }
                    fleet.routes[r] = taken(&traffic, r, offered[r].clone());
                    check_given(seed, &traffic, &spots, &fleet, r, from);
                }
            }
        }
        // as the module has it now
        for (r, route) in offered.iter().enumerate() {
            fleet.released[r] = traffic.graph().released(r).expect("a robot");
            fleet.routes[r] = taken(&traffic, r, route.clone());
        }
        check_claims(seed, &traffic, &spots, claims, &fleet, &offered);
        // kept or found now, the ring query's answer is the one found anew
        assert_eq!(
            traffic.waiting_on_rings(),
            traffic.rings_by_names(),
            "seed {seed}"
        );
    }
    traffic.skipped()
}

#[test]
fn a_skipped_attempt_would_fail_again() {
    let mut seen = Further::default();
    let skipped: usize = (0..CASES / 5)
        .map(|seed| releases_between_changes(seed, Claims::default(), &mut seen, None))
        .sum();
    assert!(skipped > 20_000, "only {skipped} to check");
}

/// The claims the random fleets are driven with.
fn claims_to_try() -> impl Iterator<Item = Claims> {
    [1, 2, 3, 5].into_iter().flat_map(|nodes| {
        [false, true].map(|whole_stretches| Claims {
            horizon: NonZeroUsize::new(nodes),
            whole_stretches,
        })
    })
}

/// Under a horizon no release gives a piece that conflicts with a held one, every
/// conflict between taken parts has an order, no part ends beyond what the claims
/// allow, places held are kept when a part grows, a longer part agrees with trying
/// every choice, and a skipped attempt would fail and change nothing.
#[test]
fn releases_under_a_horizon() {
    let mut seen = Further::default();
    let mut skipped = 0;
    for claims in claims_to_try() {
        for seed in 0..CASES / 20 {
            skipped += releases_between_changes(seed, claims, &mut seen, None);
        }
    }
    println!("{skipped} skipped; {seen:?}");
    // (new pieces that join runs of opposite orders, `joins`, come up in none of
    // these cases)
    let counts = [
        seen.whole,
        seen.part,
        seen.refused,
        seen.follows_them,
        seen.follows_it,
    ];
    assert!(counts.iter().all(|&times| times > 100), "{seen:?}");
    assert!(seen.left_out < seen.whole / 100, "{seen:?}");
    assert!(skipped > 20_000, "only {skipped} to check");
}

/// Whole changes ([`Traffic::change_whole`]) without a limit and under every claim
/// setting of [`claims_to_try`], in the states walks like those above come to, which
/// go on with what the whole changes leave: each agrees with trying every choice for
/// the first part of its route, is refused only where that has none and then changes
/// nothing, and the walks' checks hold afterwards.
#[test]
fn whole_changes_agree_with_brute_force() {
    let mut seen = Seen::default();
    for claims in std::iter::once(NO_LIMIT).chain(claims_to_try()) {
        let mut here = Seen::default();
        for seed in 0..CASES / 20 {
            releases_between_changes(seed, claims, &mut Further::default(), Some(&mut here));
        }
        println!("{claims:?}: {here:?}");
        let refused = here.refused_at_once + here.refused_for_cycles;
        assert!(here.placed > 100 && refused > 100, "{claims:?}: {here:?}");
        assert_eq!(here.taken_partly, 0, "a whole change taken in part");
        // (routes seldom reach beyond a horizon of 5, and none without one)
        match claims.horizon.map(NonZeroUsize::get) {
            None => assert_eq!(here.rest_later, 0, "{here:?}"),
            Some(horizon) if horizon <= 3 => {
                assert!(here.rest_later > 100, "{claims:?}: {here:?}");
            }
            Some(_) => {}
        }
        assert!(here.left_out < here.placed / 100, "{claims:?}: {here:?}");
        seen.overtook += here.overtook;
        seen.refused_for_cycles += here.refused_for_cycles;
        seen.kept_orders += here.kept_orders;
        seen.partly_ordered += here.partly_ordered;
        seen.awaited_end += here.awaited_end;
        seen.waiting_for_ever += here.waiting_for_ever;
    }
    // every kind of case has to come up, or the check says little
    let counts = [
        seen.overtook,
        seen.refused_for_cycles,
        seen.kept_orders,
        seen.partly_ordered,
        seen.awaited_end,
        seen.waiting_for_ever,
    ];
    assert!(counts.iter().all(|&times| times > 0), "{seen:?}");
}

/// Under a horizon, skipping attempts comes to the same as making them all; and
/// every longer part is ordered as the plain way orders it ([`by_loop`]).
#[test]
fn skipping_under_a_horizon_comes_to_the_same_as_trying_always() {
    take_served_kept();
    by_loop::take_counts();
    let mut seen = Compared::default();
    for claims in claims_to_try() {
        for setting in [&MIXED, &LONG, &TURNING] {
            let setting = Setting { claims, ..*setting };
            for seed in 0..setting.cases / 4 {
                skipping_against_always(&setting, seed, &mut seen);
            }
        }
    }
    let counts = by_loop::take_counts();
    let kept = take_served_kept();
    println!("{seen:?}\n{counts:?}\n{kept} kept ring answers");
    check_ring_answers(&seen, kept);
    assert!(seen.taken_more > 100 && seen.rings > 100, "{seen:?}");
    assert!(seen.skipped > 50_000, "{seen:?}");
    assert!(counts.comparisons_shortened > 10_000, "{counts:?}");
    assert!(counts.pieces_skipped > 100_000, "{counts:?}");
    let often = [
        counts.further[0],
        counts.further_fixed_closes,
        counts.further_refused_turning,
    ];
    assert!(often.iter().all(|&times| times > 10), "{counts:?}");
    // a longer part with a group turned round is rare
    assert!(counts.further[1] > 0, "{counts:?}");
}

/// How often each kind of thing came up in [`skipping_against_always`].
#[derive(Debug, Default)]
struct Compared {
    /// Attempts the first module skipped.
    skipped: usize,
    /// Releases that gave a further node.
    released: usize,
    /// Releases in which more of a route was taken.
    taken_more: usize,
    changed: usize,
    extended: usize,
    cut: usize,
    cancelled: usize,
    /// New orders of robots that have finished.
    new_orders: usize,
    turned: usize,
    /// Releases that asked for another way.
    another_way: usize,
    /// Steps after which some robot waited on a ring.
    rings: usize,
    /// Reports that released past an unmet order.
    unmet: usize,
    /// Calls after which the ring query says something else than before.
    ring_answers_changed: usize,
    /// Calls after which a robot is on a ring that was on none before.
    rings_formed: usize,
    /// Calls after which a robot that was on a ring is on none.
    rings_broken: usize,
    /// Releases that asked a robot on a ring for another way.
    asked_for_rings: usize,
}

/// The kept ring answer says something only if the answers change: they must have,
/// in each way, and some have been served as kept.
fn check_ring_answers(seen: &Compared, kept: usize) {
    let counts = [
        seen.ring_answers_changed,
        seen.rings_formed,
        seen.rings_broken,
        seen.asked_for_rings,
    ];
    assert!(counts.iter().all(|&times| times > 100), "{seen:?}");
    assert!(kept > 10_000, "only {kept} kept answers");
}

/// The robots that are on a ring themselves, by the ring query's answer.
fn on_rings(answer: &BTreeMap<usize, BTreeSet<usize>>) -> BTreeSet<usize> {
    let on = answer.iter().filter(|(robot, ring)| ring.contains(robot));
    on.map(|(&robot, _)| robot).collect()
}

/// Two modules that are told the same about one fleet.
struct Pair {
    /// Skips attempts, as the program does.
    skips: Traffic,
    /// Makes every attempt: the plain reference.
    always: Traffic,
    /// What the ring query said after the last call.
    rings: BTreeMap<usize, BTreeSet<usize>>,
}

impl Pair {
    /// Ask both the same; the answers must be the same. After it the ring query,
    /// kept or found now, must say what is found anew; that leaves an answer kept,
    /// which the next call must drop if it changes what the query reads.
    fn ask<T: PartialEq + std::fmt::Debug>(
        &mut self,
        seed: u64,
        seen: &mut Compared,
        mut ask: impl FnMut(&mut Traffic) -> T,
    ) -> T {
        let answer = ask(&mut self.skips);
        let again = by_loop::uncounted(|| ask(&mut self.always));
        assert_eq!(answer, again, "seed {seed}");
        let rings = self.skips.waiting_on_rings();
        assert_eq!(rings, self.skips.rings_by_names(), "seed {seed}");
        assert_eq!(rings, self.always.waiting_on_rings(), "seed {seed}");
        let (before, now) = (on_rings(&self.rings), on_rings(&rings));
        seen.ring_answers_changed += usize::from(rings != self.rings);
        seen.rings_formed += usize::from(!now.is_subset(&before));
        seen.rings_broken += usize::from(!before.is_subset(&now));
        self.rings = rings;
        answer
    }
}

/// What fleets are compared. Of nodes and robots: the fewest, and how many
/// numbers from there on.
#[derive(Clone, Copy)]
struct Setting {
    nodes: (usize, usize),
    robots: (usize, usize),
    /// As [`Fleet::longer`].
    longer: usize,
    steps: usize,
    cases: u64,
    claims: Claims,
}

/// No limit to how far routes are taken.
const NO_LIMIT: Claims = Claims {
    horizon: None,
    whole_stretches: false,
};

/// Fleets of many sizes.
const MIXED: Setting = Setting {
    nodes: (8, 25),
    robots: (3, 10),
    longer: 0,
    steps: 300,
    cases: CASES / 20,
    claims: NO_LIMIT,
};

/// Long routes over many nodes: long chains of orders, along which a search for
/// cycles comes to robots an attempt does not look at.
const LONG: Setting = Setting {
    nodes: (20, 10),
    robots: (4, 3),
    longer: 14,
    steps: 200,
    cases: CASES / 50,
    claims: NO_LIMIT,
};

/// Robots that drive on, ask for releases again and again, have their routes
/// changed, cut short and cancelled, finish and get new orders. After every step
/// both modules must have answered alike and keep the same.
fn skipping_against_always(setting: &Setting, seed: u64, seen: &mut Compared) {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let (fewest, more) = setting.nodes;
    let nodes: Vec<String> = (0..fewest + random.below(more))
        .map(|i| format!("N{i}"))
        .collect();
    let claims = setting.claims;
    let spots = with_stretches(random_spots(&mut random, &nodes), &nodes, claims);
    let mut pair = Pair {
        skips: Traffic::new(spots.clone()),
        always: Traffic::new(spots.clone()),
        rings: BTreeMap::new(),
    };
    pair.skips.set_claims(claims);
    pair.always.set_claims(claims);
    pair.skips.set_retry(Retry::AsBuilt);
    pair.always.set_retry(Retry::Always);
    let (fewest, more) = setting.robots;
    let most = fewest + random.below(more);
    // a few fleets also report releases the module has not given
    let unruly = seed.is_multiple_of(4);
    let mut fleet = Fleet {
        longer: setting.longer,
        ..Fleet::default()
    };
    // the route each robot was offered last; the module has a first part of it
    let mut offered: Vec<Route> = Vec::new();
    for _ in 0..setting.steps {
        let robots = fleet.routes.len();
        if robots == 0 || (robots < most && random.below(8) == 0) {
            let route = random_route(&mut random, &nodes, &fleet);
            match pair.ask(seed, seen, |t| t.add(route.clone())) {
                Ok(_) | Err(NotAdded::Standing { .. }) => {}
                Err(other) => panic!("seed {seed}: {other}"),
            }
            fleet.routes.push(taken(&pair.skips, robots, route.clone()));
            fleet.reached.push(0);
            fleet.released.push(0);
            offered.push(route);
        } else {
            let r = random.below(robots);
            match random.below(40) {
                0 => {
                    let route = random_change(&mut random, &nodes, &fleet, r);
                    let longer = route.pieces().len() > offered[r].pieces().len();
                    let before = held(&pair.skips, robots);
                    match pair.ask(seed, seen, |t| t.change(r, route.clone())) {
                        Ok(()) | Err(NotAdded::Reroute(_)) => offered[r] = route,
                        Err(other) => panic!("seed {seed}: {other}"),
                    }
                    learn_cuts(&pair.skips, &before, r, &mut fleet, None);
                    seen.changed += 1;
                    seen.extended += usize::from(longer);
                }
                1 => {
                    assert!(pair.ask(seed, seen, |t| t.cut_short(r)));
                    offered[r] = taken(&pair.skips, r, offered[r].clone());
                    seen.cut += 1;
                }
                2 => {
                    let held = fleet.released[r] - fleet.reached[r];
                    let node = fleet.reached[r] + random.below(held + 1);
                    let confirmed = Cancel {
                        finished: true,
                        nothing_left: true,
                        standing_on: Some(node),
                    };
                    assert_eq!(
                        pair.ask(seed, seen, |t| t.cancelled(r, confirmed)),
                        Ok(true)
                    );
                    fleet.reached[r] = node;
                    offered[r].cut(node);
                    seen.cancelled += 1;
                }
                3..=5 if fleet.reached[r] == fleet.last(r) => {
                    let route = random_next(&mut random, &nodes, &fleet, r);
                    match pair.ask(seed, seen, |t| t.new_order(r, route.clone())) {
                        Ok(()) | Err(NotAdded::Reroute(_)) => {
                            offered[r] = route;
                            fleet.reached[r] = 0;
                        }
                        Err(other) => panic!("seed {seed}: {other}"),
                    }
                    seen.new_orders += 1;
                }
                // turn round the group of one of the orders there are
                6 => {
                    let orders = pair.skips.graph().orders();
                    if !orders.is_empty() {
                        let chosen = orders.iter().nth(random.below(orders.len()));
                        let Before { first, then } = *chosen.expect("an order");
                        let turned = pair.ask(seed, seen, |t| t.reverse(first, then));
                        seen.turned += usize::from(turned.is_ok());
                    }
                }
                7 => {
                    pair.ask(seed, seen, |t| t.give_next(r));
                }
                8 if unruly && fleet.released[r] < fleet.last(r) => {
                    let report = Report {
                        robot: r,
                        reached: fleet.reached[r],
                        released: fleet.released[r] + 1,
                    };
                    let unmet = !pair
                        .skips
                        .graph()
                        .holding_back(r, report.released)
                        .is_empty();
                    assert_eq!(pair.ask(seed, seen, |t| t.cycle_start(&[report])), []);
                    seen.unmet += usize::from(unmet);
                }
                // some robots go on, and report
                9..=18 => {
                    let mut reports = Vec::new();
                    for robot in 0..robots {
                        if random.below(3) == 0 {
                            if fleet.reached[robot] < fleet.released[robot] {
                                fleet.reached[robot] += 1;
                            }
                            reports.push(Report {
                                robot,
                                reached: fleet.reached[robot],
                                released: fleet.released[robot],
                            });
                        }
                    }
                    assert_eq!(pair.ask(seed, seen, |t| t.cycle_start(&reports)), []);
                }
                // all ask for releases, as in a cycle of the server
                what => {
                    let asking = if what < 30 { 0..robots } else { r..r + 1 };
                    for robot in asking {
                        let limit =
                            pair.skips.graph().released(robot).expect("a robot") + random.below(3);
                        let end = pair.skips.route_end(robot);
                        let answer = pair.ask(seed, seen, |t| t.release(robot, limit));
                        let answer = answer.expect("a robot");
                        seen.released += usize::from(answer.through > fleet.released[robot]);
                        fleet.released[robot] = answer.through;
                        seen.taken_more += usize::from(pair.skips.route_end(robot) > end);
                        seen.another_way += usize::from(answer.reroute.is_some());
                        let on_ring = on_rings(&pair.rings).contains(&robot);
                        seen.asked_for_rings += usize::from(on_ring && answer.reroute.is_some());
                        // sometimes the robot gets another way at once
                        if answer.reroute.is_some() && random.below(4) == 0 {
                            fleet.routes[robot] = taken(&pair.skips, robot, offered[robot].clone());
                            let route = random_change(&mut random, &nodes, &fleet, robot);
                            let before = held(&pair.skips, fleet.routes.len());
                            match pair.ask(seed, seen, |t| t.change(robot, route.clone())) {
                                Ok(()) | Err(NotAdded::Reroute(_)) => offered[robot] = route,
                                Err(other) => panic!("seed {seed}: {other}"),
                            }
                            learn_cuts(&pair.skips, &before, robot, &mut fleet, None);
                            seen.changed += 1;
                        }
                    }
                }
            }
        }
        // as the modules have it now
        for (r, route) in offered.iter().enumerate() {
            fleet.released[r] = pair.skips.graph().released(r).expect("a robot");
            fleet.routes[r] = taken(&pair.skips, r, route.clone());
        }
        assert_eq!(pair.skips.state(), pair.always.state(), "seed {seed}");
        check_claims(seed, &pair.skips, &spots, claims, &fleet, &offered);
        let rings = pair.ask(seed, seen, |t| t.waiting_on_rings());
        seen.rings += usize::from(!rings.is_empty());
    }
    assert_eq!(pair.always.skipped(), 0);
    seen.skipped += pair.skips.skipped();
}

#[test]
fn skipping_comes_to_the_same_as_trying_always() {
    take_served_kept();
    by_loop::take_counts();
    let mut seen = Compared::default();
    for setting in [&MIXED, &LONG] {
        for seed in 0..setting.cases {
            skipping_against_always(setting, seed, &mut seen);
        }
    }
    let counts = by_loop::take_counts();
    let kept = take_served_kept();
    println!("{seen:?}\n{counts:?}\n{kept} kept ring answers");
    check_ring_answers(&seen, kept);
    // comparisons from a piece that is over were made, and skipped pieces counted
    assert!(counts.comparisons_shortened > 10_000, "{counts:?}");
    assert!(counts.pieces_skipped > 100_000, "{counts:?}");
    // every kind of thing has to come up, or the check says little
    let counts = [
        seen.released,
        seen.taken_more,
        seen.changed,
        seen.extended,
        seen.cut,
        seen.cancelled,
        seen.new_orders,
        seen.turned,
        seen.another_way,
        seen.rings,
        seen.unmet,
    ];
    assert!(counts.iter().all(|&times| times > 10), "{seen:?}");
    assert!(seen.skipped > 100_000, "{seen:?}");
}

/// More robots on long routes: placements in which several groups are turned round.
const TURNING: Setting = Setting {
    nodes: (20, 10),
    robots: (8, 5),
    longer: 14,
    steps: 200,
    cases: CASES / 50,
    claims: NO_LIMIT,
};

/// Every placement in every test is compared with the plain way of one search for
/// each group ([`by_loop`]). Here: fleets in which each kind of placement comes up,
/// counted. Only what the module that skips attempts does is counted. (Orders ahead
/// that close a cycle are rare in them: the module's tests have such a case.)
#[test]
fn placements_of_every_kind_agree_with_the_plain_way() {
    let mut often = [0; 12];
    for (name, setting) in [
        ("mixed", &MIXED),
        ("long routes", &LONG),
        ("turning", &TURNING),
    ] {
        by_loop::take_counts();
        let mut seen = Compared::default();
        // other cases than the comparison of skipping with trying always
        for seed in 10_000..10_000 + setting.cases {
            skipping_against_always(setting, seed, &mut seen);
        }
        let counts = by_loop::take_counts();
        println!("{name}, {} fleets: {counts:?}", setting.cases);
        let these = [
            counts.refused_at_once,
            counts.placed[0],
            counts.placed[1],
            counts.placed[2],
            counts.refused_turning_first,
            counts.refused_turning_later,
            counts.shorter_parts,
            counts.partly_ordered,
            counts.beside_standing,
            counts.of_standing,
            counts.waiting_for_ever,
            counts.awaited,
        ];
        for (sum, times) in often.iter_mut().zip(these) {
            *sum += times;
        }
    }
    assert!(often.iter().all(|&times| times > 100), "{often:?}");
}

/// [`Traffic::holders`] walks only what is held. Here against a walk over every
/// released piece of every route that sorts out those left.
#[test]
fn the_holders_are_those_of_a_walk_over_all_released_pieces() {
    let (mut left, mut held) = (0, 0);
    for seed in 1..=CASES {
        let s = random_state(seed);
        let mut all = BTreeMap::new();
        for (robot, route) in s.fleet.routes.iter().enumerate() {
            let released = 2 * s.fleet.released[robot];
            for (piece, at) in route.pieces().iter().enumerate().take(released + 1) {
                if s.traffic.graph().has_left(Pass { robot, piece }) {
                    left += 1;
                } else {
                    all.entry(at).or_insert(robot);
                }
            }
        }
        held += all.len();
        assert_eq!(s.traffic.holders(), all, "seed {seed}");
        for (&piece, &robot) in &all {
            assert_eq!(s.traffic.holder(piece), Some(robot), "seed {seed}");
        }
    }
    assert!(left > 100 && held > 100, "{left} {held}");
}

/// `cargo test -p botsim-traffic --release many_cases -- --ignored --nocapture`
#[test]
#[ignore = "takes minutes"]
fn placing_a_route_agrees_with_brute_force_on_many_cases() {
    compare(MANY_CASES, add_case);
}

#[test]
#[ignore = "takes minutes"]
fn changing_a_route_agrees_with_brute_force_on_many_cases() {
    compare_known(MANY_CASES, change_case);
}

#[test]
#[ignore = "takes minutes"]
fn a_new_order_agrees_with_brute_force_on_many_cases() {
    compare_known(MANY_CASES, new_order_case);
}

/// [`compare`] for a robot the module knows already.
fn compare_known(cases: u64, case: fn(u64, &mut Seen)) {
    let seen = compare(cases, case);
    for (kind, times) in [
        ("with kept orders", seen.kept_orders),
        ("with a group partly ordered", seen.partly_ordered),
        ("with an awaited end", seen.awaited_end),
    ] {
        assert!(times as u64 >= at_least(cases), "{kind}: only {times}");
    }
}

/// How often each kind of case has to come up: 0.01 % of the cases, and once.
fn at_least(cases: u64) -> u64 {
    (cases / 10_000).max(1)
}

fn compare(cases: u64, case: fn(u64, &mut Seen)) -> Seen {
    let mut seen = Seen::default();
    for seed in 0..cases {
        case(seed, &mut seen);
    }
    println!("{cases} cases: {seen:?}");
    // every kind of case has to come up, or the check says little
    for (kind, times) in [
        ("placed", seen.placed),
        ("overtook", seen.overtook),
        ("overtook twice", seen.overtook_twice),
        ("refused for cycles", seen.refused_for_cycles),
        ("refused at once", seen.refused_at_once),
        ("with a robot waiting for ever", seen.waiting_for_ever),
        ("after a new order", seen.after_a_new_order),
        ("taken partly", seen.taken_partly),
    ] {
        assert!(times as u64 >= at_least(cases), "{kind}: only {times}");
    }
    assert!(seen.left_out < cases as usize / 100, "{seen:?}");
    seen
}
