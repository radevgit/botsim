//! The controller's use of lifts (S47).
//!
//! A job whose route has a **ride** (a layout edge between two stops of one
//! lift, see `docs/rules.md` §7g) needs the lift. The controller handles it
//! with messages to the lift ([`LiftCommand::Call`], [`LiftCommand::Release`]);
//! the robot only drives and waits.
//!
//! **One robot uses a lift at a time** (it "owns" it), first come first served.
//! The lift and the road around it, on every floor, are one thing:
//! - **The area of a stop** is the stop and the two-way lane that leads to it, up
//!   to the first junction (a lay-by beside the lane belongs to it and makes no
//!   junction). A stop on a one-way lane has no area.
//! - **Where a robot waits** (design rule §7d: outside the area): on the node
//!   before the junction. With a **waiting node** (lay-by, `waiting` of the stop,
//!   S49) one robot at a time may wait there instead. A route leads straight to
//!   the lift; the first that finds it taken at its gate is led into the lay-by
//!   and back ([`LiftDesk::wants_lay_by`]), and gets the lift before the others.
//!   A lay-by the owner's route still passes is not given out. Where the layout
//!   has no junction before the entrance, a robot waits at the lay-by, else on
//!   the node before the entrance.
//!   It waits further back while a robot standing there would be in the way of
//!   the roads at the junction ([`LiftDesk::keep_clear`]).
//! - That node is the robot's **gate**. A robot is never released past its gate
//!   unless it owns the lift, and the traffic rules are told that it takes no road
//!   beyond it ([`LiftDesk::claim`]): nobody is ordered before the owner on road
//!   the owner needs. At the gate it asks for the lift: if the lift is free the
//!   robot owns it from then on and is released through the ride; else it waits
//!   and asks again every cycle.
//! - **Calling:** the controller calls the cabin to the entrance (floor and
//!   door of the stop) and keeps calling until the robot is in the cabin.
//! - **Riding:** when the robot is in the cabin (the lift reports its rider)
//!   the controller releases the door and sends the cabin to the floor and door
//!   of the stop at the end of the ride.
//! - **Exiting:** when the robot has got out (its last node is the end of the
//!   ride) the door stays open until the robot has driven away from the node, or
//!   its job is done; then the controller releases the door.
//! - **Clearing:** the lift stays the robot's until its last node is outside the
//!   area of the stop it got out at, or its job is done; then it is free for the
//!   next robot.
//! - **A silent robot** (no new report, see [`crate::cycle`]) keeps its lift,
//!   and nothing goes on: the lift is not sent on or let go; before the robot has
//!   been seen in the cabin it is only called to the entrance again. So a ride
//!   starts only in a cycle with a new report of the robot and a state of the
//!   lift that names it.
//!
//! Not yet: several robots in a cabin, choosing the lift (a ride is the one
//! layout edge), giving the lift back if a robot never comes, a lift going
//! somewhere else while idle (the cabin stays where the last ride ended).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use botsim_link::device::{DeviceHeader, FromLift, LiftCommand, LiftNo, ToLift};
use botsim_link::message::Millis;
use botsim_model::graph::{EdgeIdx, Graph, MapIdx, NodeIdx};

use crate::cycle::{Message, robot_no};
use crate::order_builder::Plan;

/// A lift, as the controller is told of it.
#[derive(Debug, Clone, PartialEq)]
pub struct Lift {
    pub id: String,
    /// The names of the cabin's doors.
    pub doors: Vec<String>,
    /// Where robots get in and out. A layout edge between two stops on different
    /// maps is a ride.
    pub stops: Vec<LiftStop>,
}

/// A place where robots get into or out of a lift.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LiftStop {
    /// The layout node at the cabin entrance.
    pub node: NodeIdx,
    /// Index into [`Lift::doors`]: the door that opens here.
    pub door: usize,
    /// A waiting node (lay-by) for robots that wait for the lift (S49).
    pub waiting: Option<NodeIdx>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Stage {
    Calling,
    Riding,
    Exiting,
    Clearing,
}

/// The robot that owns a lift, and where it is in the ride.
#[derive(Debug, Clone, Hash)]
struct Owner {
    robot: usize,
    /// Plan index of the ride edge.
    ride: usize,
    edge: EdgeIdx,
    stage: Stage,
    /// A lay-by its route still passes, and at which plan index: nobody else is
    /// given it until the owner is past.
    through: Option<(NodeIdx, usize)>,
}

#[derive(Debug)]
struct Stop {
    node: NodeIdx,
    /// The map of the floor the stop is on.
    map: MapIdx,
    /// The cabin door that opens here: its place in [`Lift::doors`].
    car_door: u32,
    /// The lay-by for robots that wait for the lift.
    waiting: Option<NodeIdx>,
    /// The nodes around the stop that are the owner's alone (see the module text);
    /// empty for a stop on a one-way lane.
    area: HashSet<NodeIdx>,
    /// The roads in and around the area: the edges that touch it or a junction it
    /// begins at.
    around: Vec<EdgeIdx>,
    /// The nodes outside the area where a waiting robot would be in the way of one
    /// of the roads `around` (see [`LiftDesk::keep_clear`]).
    crowded: HashSet<NodeIdx>,
}

#[derive(Debug)]
struct LiftInfo {
    stops: Vec<Stop>,
}

impl LiftInfo {
    /// The stop of the lift at `node` (a ride starts and ends at stops of its lift).
    fn stop(&self, node: NodeIdx) -> Option<&Stop> {
        self.stops.iter().find(|s| s.node == node)
    }
}

/// What the lift handling needs to know about a robot each cycle.
#[derive(Debug, Clone, Copy)]
pub struct LiftRobot {
    /// Plan index of the robot's last node; `None` if it has no job.
    pub at: Option<usize>,
    /// The layout node the robot stands on, if any.
    pub node: Option<NodeIdx>,
    /// Its report arrived in this cycle. Without a new one the desk takes no step
    /// for a lift the robot owns.
    pub new: bool,
    /// The last node of its plan that it has reached, at plan index `at`.
    pub last: Option<NodeIdx>,
}

/// The nodes around the stop `stop` with the lay-by `waiting`: the stop and the
/// two-way lane from it up to, not including, the first node with more than two
/// neighbours, the lay-by's own branch not counted. Empty if no two-way lane leads
/// to the stop.
fn area(
    neighbours: &[HashSet<NodeIdx>],
    two_way: &HashSet<(NodeIdx, NodeIdx)>,
    stop: NodeIdx,
    waiting: Option<NodeIdx>,
) -> HashSet<NodeIdx> {
    let empty = HashSet::new();
    let of = |n: NodeIdx| neighbours.get(n).unwrap_or(&empty);
    // the lay-by's branch: from it as far as the road does not fork
    let mut lay_by: HashSet<NodeIdx> = waiting.into_iter().collect();
    let mut todo: Vec<NodeIdx> = waiting.into_iter().filter(|&w| of(w).len() <= 2).collect();
    while let Some(n) = todo.pop() {
        for &m in of(n) {
            if m != stop && of(m).len() <= 2 && lay_by.insert(m) {
                todo.push(m);
            }
        }
    }
    let ways = |n: NodeIdx| of(n).iter().filter(|m| !lay_by.contains(m)).count();
    if ways(stop) > 2 || !of(stop).iter().any(|&m| two_way.contains(&(stop, m))) {
        return HashSet::new();
    }
    let mut area = HashSet::from([stop]);
    let mut todo = vec![stop];
    while let Some(n) = todo.pop() {
        for &m in of(n) {
            if two_way.contains(&(n, m)) && !lay_by.contains(&m) && ways(m) <= 2 && area.insert(m) {
                todo.push(m);
            }
        }
    }
    area.extend(lay_by);
    area
}

/// Where a robot waits for one ride of its plan, as plan indices.
#[derive(Debug, Clone, Copy)]
struct Gate {
    /// Where it asks for the lift and waits if it has no lay-by.
    ask: usize,
    /// The lay-by further on, if one robot at a time may wait there.
    lay_by: Option<(NodeIdx, usize)>,
}

#[derive(Debug)]
pub struct LiftDesk {
    lifts: Vec<LiftInfo>,
    /// Layout edge → (lift index, start node, end node) for every ride.
    rides: HashMap<EdgeIdx, (usize, NodeIdx, NodeIdx)>,
    /// Every ride, for the route search, with no node the route must pass: it
    /// leads straight to the lift (fixed; the controller shares it).
    straight: Arc<HashMap<EdgeIdx, Option<NodeIdx>>>,
    owners: Vec<Option<Owner>>,
    /// The robots that have a lay-by: (lift, lay-by) → (robot, its plan index).
    spots: BTreeMap<(usize, NodeIdx), (usize, usize)>,
    /// For each lift, the sequence number of the next command to it.
    seqs: Vec<u32>,
}

impl LiftDesk {
    /// The lifts of the site and the rides between their stops on the layout
    /// `graph`. A stop at a node the layout does not have, or with a door the lift
    /// does not have, is left out.
    pub fn new(graph: &Graph, lifts: &[Lift]) -> LiftDesk {
        let mut neighbours = vec![HashSet::new(); graph.nodes.len()];
        let mut driven = HashSet::new();
        for e in graph.edges.iter().filter(|e| !e.map_transition) {
            driven.insert((e.start, e.end));
            for (a, b) in [(e.start, e.end), (e.end, e.start)] {
                if let Some(of) = neighbours.get_mut(a) {
                    of.insert(b);
                }
            }
        }
        let two_way: HashSet<(NodeIdx, NodeIdx)> = driven
            .iter()
            .copied()
            .filter(|&(a, b)| driven.contains(&(b, a)))
            .collect();
        let stop = |lift: &Lift, st: &LiftStop| {
            let map = graph.nodes.get(st.node)?.map;
            graph.maps.get(map)?;
            lift.doors.get(st.door)?;
            let area = area(&neighbours, &two_way, st.node, st.waiting);
            let mut at = area.clone();
            at.extend(area.iter().filter_map(|&n| neighbours.get(n)).flatten());
            let around = graph
                .edges
                .iter()
                .enumerate()
                .filter(|(_, e)| !e.map_transition)
                .filter(|(_, e)| at.contains(&e.start) || at.contains(&e.end))
                .map(|(i, _)| i)
                .collect();
            Some(Stop {
                node: st.node,
                map,
                car_door: u32::try_from(st.door).ok()?,
                waiting: st.waiting,
                area,
                around,
                crowded: HashSet::new(),
            })
        };
        let lifts: Vec<LiftInfo> = lifts
            .iter()
            .map(|l| LiftInfo {
                stops: l.stops.iter().filter_map(|st| stop(l, st)).collect(),
            })
            .collect();
        let mut rides = HashMap::new();
        let mut straight = HashMap::new();
        for (i, e) in graph.edges.iter().enumerate() {
            if !e.map_transition {
                continue;
            }
            let on = |l: &LiftInfo, n| l.stops.iter().any(|s| s.node == n);
            if let Some(l) = lifts.iter().position(|l| on(l, e.start) && on(l, e.end)) {
                rides.insert(i, (l, e.start, e.end));
                straight.insert(i, None);
            }
        }
        LiftDesk {
            owners: vec![None; lifts.len()],
            spots: BTreeMap::new(),
            seqs: vec![0; lifts.len()],
            lifts,
            rides,
            straight: Arc::new(straight),
        }
    }

    /// Say where a robot standing on a node is in the way of one driving an edge, so
    /// that nobody waits for a lift there; to be said before the first cycle.
    /// Without it a robot waits on the node before the junction, however near that
    /// is to the road of the robot that has the lift.
    pub fn keep_clear(&mut self, graph: &Graph, in_the_way: impl Fn(NodeIdx, EdgeIdx) -> bool) {
        for stop in self.lifts.iter_mut().flat_map(|l| &mut l.stops) {
            stop.crowded = (0..graph.nodes.len())
                .filter(|n| !stop.area.contains(n))
                .filter(|&n| stop.around.iter().any(|&e| in_the_way(n, e)))
                .collect();
        }
    }

    /// What changes from cycle to cycle, for [`crate::checksum`].
    pub(crate) fn hash_state(&self, h: &mut impl Hasher) {
        let LiftDesk {
            // (fixed by the setup)
            lifts: _,
            rides: _,
            straight: _,
            owners,
            spots,
            seqs,
        } = self;
        owners.hash(h);
        seqs.hash(h);
        // (only when a lay-by is taken: a run without one keeps its checksum)
        if !spots.is_empty() {
            spots.hash(h);
        }
    }

    /// Every ride as the router takes it, with no waiting node to plan through: a
    /// route goes straight to its lift, and only a robot that has to wait is led
    /// into the lay-by ([`LiftDesk::wants_lay_by`]).
    pub fn route_rides(&self) -> &HashMap<EdgeIdx, Option<NodeIdx>> {
        &self.straight
    }

    /// [`LiftDesk::route_rides`], to keep beside the desk.
    pub(crate) fn shared_route_rides(&self) -> Arc<HashMap<EdgeIdx, Option<NodeIdx>>> {
        Arc::clone(&self.straight)
    }

    /// Is `lift` free for `robot`: nobody's, its own, or left by its owner but for
    /// the road around it?
    fn free_for(&self, robot: usize, lift: usize) -> bool {
        self.owners[lift]
            .as_ref()
            .is_none_or(|o| o.robot == robot && matches!(o.stage, Stage::Exiting | Stage::Clearing))
    }

    /// The plan index the road to the ride `k` of `plan` begins at on its floor:
    /// where the ride before it got out, else the start.
    fn road_start(&self, plan: &Plan, k: usize) -> usize {
        plan.edges
            .iter()
            .take(k)
            .rposition(|e| self.rides.contains_key(e))
            .map_or(0, |ride| ride + 1)
    }

    /// The lay-by `robot`, at plan node `at`, is to wait in, and the plan index of
    /// the entrance it waits for: it is at its gate, the lift is not free for it,
    /// the stop has a lay-by nobody has, and the plan does not lead there. The
    /// caller leads the plan there and back before it asks [`LiftDesk::window`],
    /// which then gives the lay-by out.
    pub fn wants_lay_by(&self, robot: usize, plan: &Plan, at: usize) -> Option<(NodeIdx, usize)> {
        let (k, l, a) = plan
            .edges
            .iter()
            .enumerate()
            .skip(at)
            .find_map(|(k, edge)| {
                let &(l, a, _) = self.rides.get(edge)?;
                (!self.owns_ride(robot, l, k)).then_some((k, l, a))
            })?;
        let w = self.lifts[l].stop(a)?.waiting?;
        let road = plan.nodes.get(self.road_start(plan, k)..k)?;
        if road.contains(&w) || at < self.gate(plan, k, l, a).ask {
            return None;
        }
        let waited_for = self.spots.keys().any(|&(lift, _)| lift == l);
        if self.free_for(robot, l) && !waited_for {
            return None;
        }
        let passed = self.owners[l]
            .as_ref()
            .is_some_and(|o| o.through.is_some_and(|(n, _)| n == w));
        (!passed && !self.spots.contains_key(&(l, w))).then_some((w, k))
    }

    /// Where a robot waits for the ride `k` of `plan` (see the module text).
    fn gate(&self, plan: &Plan, k: usize, lift: usize, entrance: NodeIdx) -> Gate {
        let before = k.saturating_sub(1);
        let at = |ask| Gate { ask, lay_by: None };
        let Some(stop) = self.lifts[lift].stop(entrance) else {
            return at(before);
        };
        // (only the road on this floor: from where the ride before got out)
        let first = self.road_start(plan, k);
        let road = plan.nodes.get(first..k).unwrap_or_default();
        let lay_by = stop
            .waiting
            .and_then(|w| Some((w, first + road.iter().rposition(|&n| n == w)?)));
        // the node before the junction the area begins at, or further back while a
        // robot there would be in the way
        let outer = (!stop.area.is_empty())
            .then(|| road.iter().rposition(|n| !stop.area.contains(n)))
            .flatten()
            .map(|junction| {
                let mut ask = (first + junction).saturating_sub(1).max(first);
                while ask > first
                    && plan
                        .nodes
                        .get(ask)
                        .is_some_and(|n| stop.crowded.contains(n))
                {
                    ask -= 1;
                }
                ask
            });
        match (outer, lay_by) {
            (Some(ask), Some((w, i))) if ask < i => Gate {
                ask,
                lay_by: Some((w, i)),
            },
            (_, Some((_, i))) => at(i),
            (outer, None) => at(outer.unwrap_or(before)),
        }
    }

    /// The last node `robot` may be given while it does not own `lift`: its lay-by
    /// if it has one there, else where it asks.
    fn limit(&self, robot: usize, lift: usize, gate: Gate) -> usize {
        match gate.lay_by {
            Some((w, i)) if self.spots.get(&(lift, w)).is_some_and(|s| s.0 == robot) => i,
            _ => gate.ask,
        }
    }

    /// Does the robot own `lift` for the ride at plan index `ride`?
    fn owns_ride(&self, robot: usize, lift: usize, ride: usize) -> bool {
        matches!(&self.owners[lift], Some(o) if o.robot == robot && o.ride == ride)
    }

    /// The last node of `plan` that `robot`, at plan node `at` and released up to
    /// `from`, may take road to, for the traffic rules: the gate of its next ride
    /// of a lift it does not own; `None` if there is no such ride. Ask after
    /// [`LiftDesk::window`].
    pub fn claim(&self, robot: usize, plan: &Plan, at: usize, from: usize) -> Option<usize> {
        plan.edges
            .iter()
            .enumerate()
            .skip(at)
            .find_map(|(k, edge)| {
                let &(l, a, _) = self.rides.get(edge)?;
                (!self.owns_ride(robot, l, k))
                    .then(|| self.limit(robot, l, self.gate(plan, k, l, a)).max(from))
            })
    }

    /// How far the order of `robot` may be released: `wanted` is the last node
    /// the release window reaches when the robot is at plan node `at`, `from` the
    /// last node already released. The release never passes the robot's gate (see
    /// the module text) unless the robot owns the lift; at the gate the robot
    /// gets the lift if it is free.
    pub fn window(
        &mut self,
        robot: usize,
        plan: &Plan,
        at: usize,
        from: usize,
        wanted: usize,
    ) -> usize {
        // a lay-by the robot's plan no longer leads to is given up
        self.spots.retain(|&(_, w), &mut (r, i)| {
            r != robot || (i >= at && plan.nodes.get(i) == Some(&w))
        });
        for (k, &edge) in plan.edges.iter().enumerate().skip(at) {
            let Some(&(l, a, _)) = self.rides.get(&edge) else {
                continue;
            };
            if self.owns_ride(robot, l, k) {
                continue;
            }
            let gate = self.gate(plan, k, l, a);
            if wanted <= gate.ask {
                return wanted; // the window does not reach the gate yet
            }
            let free = self.free_for(robot, l);
            // a robot with a lay-by goes before the others
            let mine = gate
                .lay_by
                .is_some_and(|(w, _)| self.spots.get(&(l, w)).is_some_and(|s| s.0 == robot));
            let first = mine || !self.spots.keys().any(|&(lift, _)| lift == l);
            if free && first && at >= gate.ask {
                self.owners[l] = Some(Owner {
                    robot,
                    ride: k,
                    edge,
                    stage: Stage::Calling,
                    through: gate.lay_by.filter(|&(_, i)| at <= i),
                });
                continue;
            }
            if let Some((w, i)) = gate.lay_by
                && at >= gate.ask
                && !self.owners[l]
                    .as_ref()
                    .is_some_and(|o| o.through.is_some_and(|(n, _)| n == w))
            {
                self.spots.entry((l, w)).or_insert((robot, i));
            }
            return wanted.min(self.limit(robot, l, gate)).max(from);
        }
        wanted
    }

    /// The other robot that owns the lift [`LiftDesk::window`] keeps `robot` waiting
    /// for at plan node `from`, the end of its released route; `None` if no lift does.
    pub fn held_by(&self, robot: usize, plan: &Plan, from: usize) -> Option<usize> {
        for (k, &edge) in plan.edges.iter().enumerate().skip(from) {
            let Some(&(l, a, _)) = self.rides.get(&edge) else {
                continue;
            };
            if self.limit(robot, l, self.gate(plan, k, l, a)) > from {
                return None; // the route may go on up to the gate
            }
            let owner = self.owners[l].as_ref().map(|o| o.robot);
            if let Some(other) = owner.filter(|&r| r != robot) {
                return Some(other);
            }
        }
        None
    }

    /// Is this layout edge a lift ride?
    pub fn is_ride(&self, edge: EdgeIdx) -> bool {
        self.rides.contains_key(&edge)
    }

    /// Does the robot own a lift now?
    pub fn owns(&self, robot: usize) -> bool {
        self.owners
            .iter()
            .any(|o| o.as_ref().is_some_and(|o| o.robot == robot))
    }

    /// The robot's order was refused: it gives back any lift it was given.
    pub fn forget(&mut self, robot: usize) {
        self.spots.retain(|_, s| s.0 != robot);
        for o in &mut self.owners {
            if o.as_ref().is_some_and(|o| o.robot == robot) {
                *o = None;
            }
        }
    }

    /// One control cycle at `time`: call, release and send the cabins of the lifts
    /// that have an owner. `states` are what the lifts report (see
    /// [`Inbox::lifts`](crate::cycle::Inbox::lifts); of several of one lift the
    /// newest counts), `robots[i]` is robot `i`; the commands to the lifts go to
    /// `out`. For an owner without a new report the lift is only called again to
    /// the entrance while the robot has not been seen in it.
    pub fn update(
        &mut self,
        states: &[FromLift],
        robots: &[LiftRobot],
        time: Millis,
        out: &mut Vec<Message>,
    ) {
        // a lay-by is free once its robot has passed it, or its job is over
        self.spots.retain(|_, &mut (r, i)| {
            robots
                .get(r)
                .is_some_and(|r| !r.new || r.at.is_some_and(|at| at <= i))
        });
        for l in 0..self.owners.len() {
            let Some(mut o) = self.owners[l].clone() else {
                continue;
            };
            let info = &self.lifts[l];
            // (a ride is between two stops of its lift, which the desk found in the
            // layout; if not, the owner lets go)
            let ride = self
                .rides
                .get(&o.edge)
                .and_then(|&(_, a, b)| Some((b, info.stop(a)?, info.stop(b)?)));
            let Some((b, stop_a, stop_b)) = ride else {
                self.owners[l] = None;
                continue;
            };
            let r = robots[o.robot];
            // (a site with more lifts than 32 bits can number does not fit in
            // memory)
            let device = LiftNo(u32::try_from(l).unwrap_or(u32::MAX));
            let seq = &mut self.seqs[l];
            let mut send = |command| {
                let header = DeviceHeader {
                    device,
                    seq: *seq,
                    time,
                };
                *seq = seq.wrapping_add(1);
                out.push(Message::Lift(ToLift { header, command }));
            };
            let call = |s: &Stop| LiftCommand::Call {
                map: s.map,
                car_door: s.car_door,
            };

            if !r.new {
                // when in doubt, stand still: the lift stays the robot's, and
                // nothing goes on
                if o.stage == Stage::Calling {
                    send(call(stop_a));
                }
                continue;
            }
            let Some(at) = r.at else {
                // the job is over: the door is let go and the lift is free
                if o.stage != Stage::Clearing {
                    send(LiftCommand::Release);
                }
                self.owners[l] = None;
                continue;
            };
            if o.stage == Stage::Calling {
                // (the newest: of equal headers the later one)
                let rider = states
                    .iter()
                    .filter(|s| s.header.device == device)
                    .max_by_key(|s| (s.header.time, s.header.seq))
                    .and_then(|s| s.occupant);
                if rider == Some(robot_no(o.robot)) {
                    send(LiftCommand::Release);
                    send(call(stop_b));
                    o.stage = Stage::Riding;
                } else {
                    send(call(stop_a));
                }
            }
            if o.through.is_some_and(|(_, i)| at > i) {
                o.through = None;
            }
            if o.stage == Stage::Riding && at > o.ride {
                o.stage = Stage::Exiting;
            }
            if o.stage == Stage::Exiting && r.node != Some(b) {
                send(LiftCommand::Release);
                o.stage = Stage::Clearing;
            }
            if o.stage == Stage::Clearing && r.last.is_none_or(|n| !stop_b.area.contains(&n)) {
                self.owners[l] = None;
                continue;
            }
            self.owners[l] = Some(o);
        }
    }
}
