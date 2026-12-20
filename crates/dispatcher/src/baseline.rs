//! The bundled dispatcher, kept as the reference that others are measured
//! against.
//!
//! Each [`dispatch`](Dispatcher::dispatch) goes in this order:
//! 1. **Chargers** (only with [`set_charging`](Dispatcher::set_charging)): the free
//!    robots below the low limit go to free chargers, the pair of a robot and a
//!    charger with the shortest route first. In the hours of a charging break the
//!    robots below its limit go to the chargers still free after that. A charger is free if no robot holds it
//!    and none is on its way there. A free robot below the low limit takes no job,
//!    whether or not it got a charger: with none free it waits where it stands. A
//!    robot on a job finishes it first. A robot at 0 % that does not stand on a
//!    charger cannot drive to one: it
//!    gets no trip, and a charger it had reserved is free again (its own trip stays
//!    as it is).
//! 2. **Jobs**, the oldest first, each to the nearest robot (by route length) that
//!    is free or on its way to a parking place (S144); ties go to the lower robot
//!    number. A job no such robot can do stays in the queue and does not block the
//!    jobs behind it.
//! 3. **Parking** (U13): the free robots that got nothing and are not on a parking
//!    place go to free places, the pair with the shortest route first. A place is
//!    free if no robot stands on it or holds it and none is on its way there. A
//!    robot that gets none stays where it is and is counted.
//!
//! A job whose pickup or drop is not a node of the graph stays in the queue for
//! ever, and a robot whose type or node numbers do not fit the [`Site`] is given
//! nothing.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::hash::{Hash, Hasher};

use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_model::job::Job;
use botsim_model::time::Millis;
use botsim_router::lift::{route_through_waiting, route_through_waiting_avoiding};
use botsim_router::route::{Arrival, Mover, distances_to, distances_to_any};

use crate::trip::{Trip, TripRules, plan_trip};
use crate::{
    Answer, Blocked, ChargeBreak, ChargePolicy, Control, Counts, Cycle, Dispatcher, KeepClear,
    Purpose, Robot, Site, Stop, Task, TypeEnergy, Work,
};

/// What the dispatcher remembers of a robot.
#[derive(Debug, Clone, Copy, Default, Hash)]
struct Memory {
    /// It stands on a charger and charging was started: it gets no jobs.
    charging: bool,
    /// It was counted as finding no free parking place; reset when it gets a task.
    unparked: bool,
    /// It refused an order to a parking place: not sent again until it has had a job.
    park_refused: bool,
}

/// A robot that a job can be given to.
#[derive(Debug, Clone, Copy)]
struct Candidate {
    robot: usize,
    /// Where its route to the pickup starts: the node it stands on, or the last
    /// released node of its trip to a parking place.
    from: NodeIdx,
    /// Metres it still drives to get there.
    ahead: f64,
    /// It is on its way to a parking place: a job extends that order (S144).
    parking: bool,
    /// On such a trip: the edge by which it arrives at `from`.
    arrival: Option<EdgeIdx>,
}

/// By robot type and target node: the route length from every node to that node.
type Distances = HashMap<(usize, NodeIdx), Vec<f64>>;

/// [`distances_to`] for type `t` and `target`, searched when first asked for (the
/// layout does not change).
fn distances<'a>(cache: &'a mut Distances, site: &Site, t: usize, target: NodeIdx) -> &'a [f64] {
    cache.entry((t, target)).or_insert_with(|| {
        let kind = &site.types[t];
        distances_to(site.graph, &kind.into, &kind.cost, target)
    })
}

/// Jobs first come first served to the nearest robot; see the module text.
#[derive(Debug, Default)]
pub struct BaselineDispatcher {
    pending: VecDeque<Job>,
    robots: Vec<Memory>,
    /// (job, robot type) pairs whose drop cannot be reached from their pickup
    /// by that type (the job waits for ever for such a robot).
    unserviceable: BTreeSet<(u64, usize)>,
    /// Sending robots to chargers; `None` (default) is off.
    charge_policy: Option<ChargePolicy>,
    /// The daily charging break; `None` (default): there is none.
    charge_break: Option<ChargeBreak>,
    /// The nodes of the stations of type `charger`.
    charger_nodes: Vec<NodeIdx>,
    /// Charger node → the robot that is on its way there.
    charger_targets: BTreeMap<NodeIdx, usize>,
    /// Trips to a charger started so far (also the id of the stand-in jobs).
    charge_trips: usize,
    /// Seconds that free robots below the low limit have waited for a charger (all
    /// robots together).
    charge_wait_seconds: f64,
    /// The parking places: the nodes of the stations of type `parking` (U13).
    parking_nodes: Vec<NodeIdx>,
    /// Parking place → the robot that is on its way there.
    parking_targets: BTreeMap<NodeIdx, usize>,
    /// The blocked nodes of this cycle (P1, R3): the stall nodes and the transit nodes
    /// where a robot with no task stands; no other route passes them. Set by `dispatch`.
    closed: Blocked,
    /// The blocked nodes that stay when the idle robots are not closed: the waiting places
    /// only. Set by `dispatch`; the fallback of `assign_jobs` (a job no robot can reach
    /// with `closed`) routes with this.
    open_idle: Blocked,
    /// The nodes of the robots with no task that stand in a keep-clear area, off the waiting
    /// places (R4). Set by `dispatch`. A waiting-place trip (W1) does not count them as
    /// blocked: such a robot is about to step out, so it does not hold its lane.
    lane_idle: Vec<NodeIdx>,
    /// Trips to a parking place started so far (also the id of the stand-in jobs).
    park_trips: usize,
    /// How often a robot without a job got no parking place.
    no_free_parking: usize,
    /// The chargers whose route a robot's wish was refused from, by robot; kept while
    /// the robot stands where it did, with the heading it had.
    refusals: BTreeMap<usize, Refusals>,
    /// Cycles so far (counted at the start of `charge`); a refusal is kept for
    /// `REFUSAL_CYCLES` of them (I1).
    cycle_no: u64,
    /// Robots that stand at a waiting place they were sent to (W1); they stay there until
    /// they get a task or a parking place (the parking step takes them, see [`park`]).
    waited: BTreeSet<usize>,
    /// Since when each robot has been idle off a parking place: set when the robot is
    /// free and not on a stall, cleared when it stands on a stall or gets a job (the stall
    /// queue, see [`BaselineDispatcher::send_to`]).
    idle_since: BTreeMap<usize, Millis>,
    /// Robots in a keep-clear area that were counted as finding no waiting place; reset
    /// when they get a task (W1).
    no_waiting: BTreeSet<usize>,
    /// Trips from a keep-clear area to a waiting place started so far (W1).
    keep_clear_trips: usize,
    /// How often a robot in a keep-clear area found no free waiting place (W1).
    no_free_waiting: usize,
    /// The energy rule (I1b): the battery of each robot type by type index (`None`: the
    /// old rules for that type), and the reserve in percent.
    energy: Vec<Option<TypeEnergy>>,
    energy_reserve: f64,
    /// Per robot type: the route length from every node to its nearest charger, one
    /// search made when first needed (the layout does not change).
    to_charger: Vec<Option<Vec<f64>>>,
    /// The searches made so far for chargers and parking places.
    distances: Distances,
    /// The searches for the pickups and drops of the jobs that wait.
    job_distances: Distances,
    /// (type, pickup, drop) for which a route was found.
    reachable: HashSet<(usize, NodeIdx, NodeIdx)>,
    /// Robots whose charge did not cover the job they could get, and since when: after
    /// `ENERGY_WAIT` such seconds such a robot may take the job anyway (the fallback).
    energy_since: BTreeMap<usize, Millis>,
    /// Trips to a charger started because the charge did not cover a job (I1b).
    energy_charge_trips: usize,
    /// Jobs given after the fallback, to a robot whose charge did not cover them (I1b).
    energy_fallback_jobs: usize,
    /// Several totes per trip: how many each robot type carries, by type index (none
    /// listed: one job per trip), and how many of the oldest waiting jobs a trip is made
    /// of at most (`None`: all).
    trays: Vec<usize>,
    trip_window: Option<usize>,
    /// The nodes of the stations of type `shelf`.
    shelf_nodes: HashSet<NodeIdx>,
}

///The chargers a robot's route was refused to, from one place and heading.
#[derive(Debug, Clone, PartialEq)]
struct Refusals {
    node: NodeIdx,
    heading: Option<f64>,
    chargers: BTreeSet<NodeIdx>,
    /// The cycle the first of these refusals came in.
    cycle: u64,
}

/// Most charge trips tried for one robot in one cycle (each try is one route search
/// and, if it is found, one request to the controller).
const CHARGER_TRIES: usize = 3;

/// What the energy rule says about a robot and a job (I1b).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Gate {
    /// The charge covers the job (or the rule does not apply to the robot).
    Open,
    /// The charge does not cover it: the robot may not take the job (it goes to charge).
    Short,
    /// The charge does not cover it, but the robot may take it anyway: it has waited for
    /// a charger for `ENERGY_WAIT_MS`, or no charger can be reached after the drop.
    Fallback,
}

/// Milliseconds of a day, for the hours of the charging break.
const DAY_MS: i64 = 24 * 60 * 60 * 1000;

/// A refusal is kept for this many cycles (I1); then the robot tries its chargers again.
const REFUSAL_CYCLES: u64 = 3;

/// How long a robot whose charge does not cover its job waits for a charger before it
/// takes the job anyway (I1b, the fallback): 20 minutes, in milliseconds.
const ENERGY_WAIT_MS: i64 = 20 * 60 * 1000;

impl BaselineDispatcher {
    pub fn new() -> BaselineDispatcher {
        BaselineDispatcher::default()
    }

    /// The memory of a robot; `None` for a number `start` did not cover.
    fn memory(&mut self, robot: usize) -> Option<&mut Memory> {
        self.robots.get_mut(robot)
    }

    /// Step 1: send low robots to chargers; those sent leave `free`, and so do all
    /// the others still below the low limit: they wait and take no job (I1, which drops
    /// option B).
    fn charge(
        &mut self,
        site: &Site,
        robots: &[Robot],
        cycle: Cycle,
        free: &mut Vec<(usize, NodeIdx)>,
        control: &mut dyn Control,
    ) {
        let Some(policy) = self.charge_policy else {
            return;
        };
        self.cycle_no += 1;
        // I1: a refusal is forgotten when its robot stands elsewhere or heads otherwise,
        // when the robot is not free, or after REFUSAL_CYCLES cycles
        let now_cycle = self.cycle_no;
        self.refusals.retain(|&i, r| {
            now_cycle.saturating_sub(r.cycle) < REFUSAL_CYCLES
                && free.iter().any(|&(j, node)| {
                    j == i
                        && node == r.node
                        && robots.get(j).is_some_and(|x| x.heading == r.heading)
                })
        });
        self.charger_trips(site, robots, cycle, free, control, None);
        // robots still free and below the low limit wait for a charger and take no job (I1)
        for &(i, _) in free.iter() {
            if robots[i].charge < policy.low && !self.empty_off_charger(&robots[i]) {
                self.charge_wait_seconds += robots[i].elapsed;
            }
        }
        free.retain(|&(i, _)| robots[i].charge >= policy.low);
        // the charging break: after the low robots, free chargers go to the robots
        // below its limit, waiting jobs or not; those that get none stay free
        if let Some(b) = self.charge_break
            && (b.from_ms..b.to_ms).contains(&cycle.now.0.rem_euclid(DAY_MS))
        {
            let list: Vec<usize> = free
                .iter()
                .map(|&(i, _)| i)
                .filter(|&i| robots[i].charge < b.below)
                .collect();
            if !list.is_empty() {
                self.charger_trips(site, robots, cycle, free, control, Some(&list));
            }
        }
    }

    /// Send robots of `free` to the nearest free charger that takes them: the robots
    /// below the low limit, or with `only`, the listed robots (the energy rule, I1b,
    /// and the charging break).
    /// Those sent leave `free`. Returns how many were sent.
    fn charger_trips(
        &mut self,
        site: &Site,
        robots: &[Robot],
        cycle: Cycle,
        free: &mut Vec<(usize, NodeIdx)>,
        control: &mut dyn Control,
        only: Option<&[usize]>,
    ) -> usize {
        let Some(policy) = self.charge_policy else {
            return 0;
        };
        // charge trips tried per robot in this cycle
        let mut tries: HashMap<usize, usize> = HashMap::new();
        let mut sent = 0;
        loop {
            let mut best: Option<(f64, usize, NodeIdx)> = None; // (length, index in free, charger)
            for (k, &(i, node)) in free.iter().enumerate() {
                let eligible = match only {
                    None => robots[i].charge < policy.low,
                    Some(list) => list.contains(&i),
                };
                if tries.get(&i).is_some_and(|&n| n >= CHARGER_TRIES)
                    || !eligible
                    || self.empty_off_charger(&robots[i])
                {
                    continue;
                }
                if self.charger_nodes.contains(&node) {
                    best = Some((-1.0, k, node)); // already on a charger
                    break;
                }
                let t = robots[i].type_idx;
                for &c in &self.charger_nodes {
                    // a charger is free if no robot holds it and none is on its way
                    if control.node_holder(c).is_some()
                        || self.charger_targets.contains_key(&c)
                        || self.is_refused(i, node, robots[i].heading, c)
                    {
                        continue;
                    }
                    let d = distances(&mut self.distances, site, t, c)[node];
                    if d.is_finite() && best.is_none_or(|(b, _, _)| d < b) {
                        best = Some((d, k, c));
                    }
                }
            }
            let Some((_, k, charger)) = best else {
                break;
            };
            let (i, node) = free[k];
            *tries.entry(i).or_insert(0) += 1;
            if self.start_charge(site, &robots[i], i, node, charger, cycle.now, control) {
                free.remove(k);
                self.refusals.remove(&i);
                sent += 1;
            } else {
                // its route to this charger is refused: the next nearest is tried, and
                // not this one again while the robot stands here
                self.refuse(i, node, robots[i].heading, charger);
            }
        }
        sent
    }

    /// Has the route of robot `i` from `node` with `heading` to charger `c` been refused?
    fn is_refused(&self, i: usize, node: NodeIdx, heading: Option<f64>, c: NodeIdx) -> bool {
        self.refusals
            .get(&i)
            .is_some_and(|r| r.node == node && r.heading == heading && r.chargers.contains(&c))
    }

    /// Note that the route of robot `i` from `node` with `heading` to charger `c` was
    /// refused; the note starts afresh if the robot is somewhere else now.
    fn refuse(&mut self, i: usize, node: NodeIdx, heading: Option<f64>, c: NodeIdx) {
        let cycle = self.cycle_no;
        let entry = self.refusals.entry(i).or_insert_with(|| Refusals {
            node,
            heading,
            chargers: BTreeSet::new(),
            cycle,
        });
        if entry.node != node || entry.heading != heading {
            *entry = Refusals {
                node,
                heading,
                chargers: BTreeSet::new(),
                cycle,
            };
        }
        entry.chargers.insert(c);
    }

    /// The energy rule (I1b) is in use: a battery model for some type, and chargers.
    fn energy_on(&self) -> bool {
        self.charge_policy.is_some()
            && !self.charger_nodes.is_empty()
            && self.energy.iter().any(Option::is_some)
    }

    /// The energy rule (I1b) for robot `i`, `d` metres from the first pickup of `trip`:
    /// its charge must cover the way there, the trip to its last drop (for a single job
    /// pickup to drop), from there to the nearest charger, the work of its jobs and the
    /// reserve. A type without a usable battery model keeps the old rules (`Open`); so
    /// does a job whose drop no charger reaches only when the trip alone is covered. See
    /// [`Gate`].
    fn energy_gate(
        &mut self,
        site: &Site,
        robot: &Robot,
        i: usize,
        d: f64,
        trip: &Trip,
        now: Millis,
    ) -> Gate {
        if !self.energy_on() {
            return Gate::Open;
        }
        let t = robot.type_idx;
        let Some(Some(e)) = self.energy.get(t).copied() else {
            return Gate::Open;
        };
        let usable = e.capacity_wh.is_finite()
            && e.capacity_wh > 0.0
            && e.drive_wh_per_m.is_finite()
            && e.drive_wh_per_m >= 0.0
            && e.work_w.is_finite()
            && e.work_w >= 0.0
            && e.work_seconds.is_finite()
            && e.work_seconds >= 0.0;
        if !usable || t >= site.types.len() {
            return Gate::Open;
        }
        let kind = &site.types[t];
        let to_drop = match trip.jobs.as_slice() {
            [job] => distances(&mut self.job_distances, site, t, job.drop)
                .get(job.pickup)
                .copied()
                .unwrap_or(f64::INFINITY),
            _ => trip.length,
        };
        if !to_drop.is_finite() {
            return Gate::Open; // (an unserviceable job is dealt with elsewhere)
        }
        if self.to_charger[t].is_none() {
            self.to_charger[t] = Some(distances_to_any(
                site.graph,
                &kind.into,
                &kind.cost,
                &self.charger_nodes,
            ));
        }
        let to_charger = self.to_charger[t]
            .as_ref()
            .and_then(|v| v.get(trip.end))
            .copied()
            .unwrap_or(f64::INFINITY);
        // percent of the battery for `metres` driven and the work of the jobs
        let work_wh = e.work_w * e.work_seconds * trip.jobs.len() as f64 / 3600.0;
        let percent = |metres: f64| 100.0 * (e.drive_wh_per_m * metres + work_wh) / e.capacity_wh;
        let reserve = self.energy_reserve;
        if to_charger.is_finite() {
            if robot.charge >= percent(d + to_drop + to_charger) + reserve {
                return Gate::Open;
            }
            let since = *self.energy_since.entry(i).or_insert(now);
            if now.0 - since.0 >= ENERGY_WAIT_MS {
                Gate::Fallback
            } else {
                Gate::Short
            }
        } else if robot.charge >= percent(d + to_drop) + reserve {
            Gate::Open
        } else {
            // no charger can be reached after the drop: the robot takes the job anyway
            Gate::Fallback
        }
    }

    /// The end of the job step with the energy rule (I1b): a robot whose charge did not
    /// cover the job it could get (and that did not get another) goes to a charger if
    /// one takes it; it takes no job and is not parked while it waits. The robots that
    /// got a job lose their wait, and so do the others that are no longer short.
    #[allow(clippy::too_many_arguments)]
    fn energy_step(
        &mut self,
        site: &Site,
        robots: &[Robot],
        candidates: &mut Vec<Candidate>,
        short: &BTreeSet<usize>,
        fallback: &BTreeSet<usize>,
        assigned: &BTreeSet<usize>,
        cycle: Cycle,
        control: &mut dyn Control,
    ) {
        if !self.energy_on() {
            return;
        }
        // the robots that wait for a charger: short, not allowed by the fallback, no job
        let wait: BTreeSet<usize> = short
            .iter()
            .copied()
            .filter(|i| !fallback.contains(i) && !assigned.contains(i))
            .collect();
        self.energy_since
            .retain(|i, _| (short.contains(i) || fallback.contains(i)) && !assigned.contains(i));
        if wait.is_empty() {
            return;
        }
        let mut free: Vec<(usize, NodeIdx)> = candidates
            .iter()
            .filter(|c| !c.parking && wait.contains(&c.robot))
            .map(|c| (c.robot, c.from))
            .collect();
        let list: Vec<usize> = wait.iter().copied().collect();
        let sent = self.charger_trips(site, robots, cycle, &mut free, control, Some(&list));
        self.energy_charge_trips += sent;
        // the robots that wait take no job this cycle, and are not parked
        candidates.retain(|c| c.parking || !wait.contains(&c.robot));
    }

    /// Send the free robot `i`, standing on `node`, to `charger` and start charging
    /// there; `false` if it cannot be reached (or the controller cannot do it).
    #[allow(clippy::too_many_arguments)]
    fn start_charge(
        &mut self,
        site: &Site,
        robot: &Robot,
        i: usize,
        node: NodeIdx,
        charger: NodeIdx,
        now: Millis,
        control: &mut dyn Control,
    ) -> bool {
        // already on the charger: just start
        if node == charger {
            if let Some(m) = self.memory(i) {
                m.charging = true;
            }
            let trip = self.charge_trips;
            self.charge_trips += 1;
            control.charge_here(i, trip);
            return true;
        }
        let Some(edges) = route(site, robot, i, node, charger, false, control, &self.closed) else {
            return false;
        };
        let job = Job {
            id: self.charge_trips as u64,
            pickup: node,
            drop: charger,
            created: now,
        };
        self.charge_trips += 1;
        self.charger_targets.insert(charger, i);
        let task = Task {
            job,
            purpose: Purpose::Charge,
            from: node,
            edges,
            pickup_at: 0,
            stops: Vec::new(),
        };
        let answer = control.give(i, task);
        self.settle(i, Purpose::Charge, answer);
        if answer == Answer::Taken {
            self.left_idle(Some(node));
        }
        answer != Answer::Invalid
    }

    /// The blocked nodes for a waiting-place trip (R4): the same stalls, but the transit
    /// nodes of the lane-idle robots are not blocked; the waiting places still are.
    fn step_out_closed(&self) -> Blocked {
        Blocked {
            stalls: self.closed.stalls.clone(),
            transit: self
                .closed
                .transit
                .iter()
                .copied()
                .filter(|n| !self.lane_idle.contains(n))
                .collect(),
        }
    }

    /// A robot that has been given a task (taken) no longer stands idle: its node stops
    /// being a transit block (R3) for the rest of this dispatch. A refused or invalid
    /// task leaves the robot as it was.
    fn left_idle(&mut self, node: Option<NodeIdx>) {
        if let Some(n) = node
            && let Some(p) = self.closed.transit.iter().position(|&t| t == n)
        {
            self.closed.transit.remove(p);
        }
    }

    /// Note what became of a task given to robot `i`.
    fn settle(&mut self, i: usize, purpose: Purpose, answer: Answer) {
        match answer {
            Answer::Taken => {
                if let Some(m) = self.memory(i) {
                    m.unparked = false;
                    if purpose == Purpose::Job {
                        m.park_refused = false;
                    }
                }
                self.no_waiting.remove(&i);
                // a robot that takes any trip leaves its waiting place (a W1 trip sets it
                // again, after this, in `send_to`)
                self.waited.remove(&i);
            }
            Answer::Refused => self.given_up(i, purpose),
            // nothing happened: only take back the place it was to go to
            Answer::Invalid => self.forget_target(i, purpose),
        }
    }

    /// A robot at 0 % that does not stand on a charger node. It cannot drive to a
    /// charger (the simulator holds it where it is), so it gets no trip and holds no
    /// charger place (see `dispatch`); a robot on a charger node still charges.
    fn empty_off_charger(&self, robot: &Robot) -> bool {
        robot.charge <= 0.0 && !robot.node.is_some_and(|n| self.charger_nodes.contains(&n))
    }

    /// Robot `i` is no longer on its way to the goal of a trip.
    fn forget_target(&mut self, i: usize, purpose: Purpose) {
        match purpose {
            Purpose::Job => {}
            Purpose::Charge => self.charger_targets.retain(|_, r| *r != i),
            Purpose::Park => self.parking_targets.retain(|_, r| *r != i),
        }
    }

    /// Robot `i` as a candidate for a job while it is on its way to a parking place
    /// (S144); `None` if it is not, or cannot take one now: it can take no update
    /// (see [`Work::Parking`]), it is not ready, or its battery is below the low
    /// limit (it goes to a charger once it is free).
    fn parking_candidate(&self, site: &Site, i: usize, robot: &Robot) -> Option<Candidate> {
        let Work::Parking {
            from,
            ref ahead,
            arrival,
        } = robot.work
        else {
            return None;
        };
        let low = self.charge_policy.map_or(0.0, |p| p.low);
        if !robot.ready || robot.charge < low {
            return None;
        }
        let cost = &site.types.get(robot.type_idx)?.cost;
        let edges = site.graph.edges.len();
        if from >= site.graph.nodes.len()
            || ahead.iter().any(|&e| e >= edges)
            || arrival.is_some_and(|e| e >= edges)
        {
            return None;
        }
        Some(Candidate {
            robot: i,
            from,
            ahead: ahead.iter().map(|&e| cost[e]).sum(),
            parking: true,
            arrival,
        })
    }

    /// Step 2: give waiting jobs to the candidates; those given one leave the list.
    fn assign_jobs(
        &mut self,
        site: &Site,
        robots: &[Robot],
        candidates: &mut Vec<Candidate>,
        cycle: Cycle,
        control: &mut dyn Control,
    ) {
        let nodes = site.graph.nodes.len();
        let mut waiting = VecDeque::new();
        // the energy rule (I1b) in this cycle: robots whose charge did not cover a job and
        // may not take it (short), robots allowed a job by the fallback (fallback), and
        // the robots that got a job
        let mut short: BTreeSet<usize> = BTreeSet::new();
        let mut fallback: BTreeSet<usize> = BTreeSet::new();
        let mut assigned: BTreeSet<usize> = BTreeSet::new();
        while let Some(job) = self.pending.pop_front() {
            // nobody to give it to (no search needed), or a job outside the layout
            if candidates.is_empty() || job.pickup >= nodes || job.drop >= nodes {
                waiting.push_back(job);
                continue;
            }
            // The nearest candidate that can do the job. One search backwards
            // from the pickup gives the route length from every node (S52), kept
            // while the job waits: one per pickup and robot type, not one per free
            // robot. A type may drive only some of the edges (S55), so its lengths
            // differ.
            // The jobs a robot of each type would take with this one:
            let mut trips: Vec<Option<Trip>> = vec![None; site.types.len()];
            let mut order: Vec<(i64, usize, usize)> = Vec::new();
            // the robots that may take this job by the fallback of the energy rule (I1b)
            let mut job_fallback: Vec<usize> = Vec::new();
            for (k, c) in candidates.iter().enumerate() {
                let i = c.robot;
                let t = robots[i].type_idx;
                // an order update does not run the actions of its first node
                if c.parking && c.from == job.pickup {
                    continue;
                }
                // A job whose drop cannot be reached from its pickup cannot be done
                // by any robot of the type; the layout does not change, so ask only
                // once (S52: it was retried against every free robot every cycle).
                if self.unserviceable.contains(&(job.id, t)) {
                    continue;
                }
                if !self.reachable.contains(&(t, job.pickup, job.drop)) {
                    // (however the robot arrives at the pickup: the most it can do)
                    if route_through_waiting(
                        site.graph,
                        &site.types[t].mover(),
                        site.rides,
                        Arrival::Free,
                        job.pickup,
                        job.drop,
                    )
                    .is_none()
                    {
                        self.unserviceable.insert((job.id, t));
                        continue;
                    }
                    self.reachable.insert((t, job.pickup, job.drop));
                }
                let to_pickup = distances(&mut self.job_distances, site, t, job.pickup);
                let d = to_pickup[c.from] + c.ahead;
                if d.is_finite() {
                    let trip = trips[t].get_or_insert_with(|| {
                        let rules = TripRules {
                            trays: self.trays.get(t).copied().unwrap_or(1),
                            window: self.trip_window,
                            shelves: &self.shelf_nodes,
                            unserviceable: &self.unserviceable,
                        };
                        plan_trip(site, t, job, &self.pending, &rules)
                    });
                    match self.energy_gate(site, &robots[i], i, d, trip, cycle.now) {
                        Gate::Open => {}
                        Gate::Short => {
                            short.insert(i);
                            continue;
                        }
                        Gate::Fallback => {
                            fallback.insert(i);
                            job_fallback.push(i);
                        }
                    }
                    // smallest distance (to a nanometre); equal → the lower robot number
                    order.push(((d * 1e9).round() as i64, i, k));
                }
            }
            order.sort_unstable();
            // the first robot in that order that has a route for the job
            let closed = self.closed.clone();
            let open_idle = self.open_idle.clone();
            let first_route = |blocked: &Blocked| {
                order.iter().find_map(|&(_, i, k)| {
                    let c = candidates[k];
                    let trip = trips[robots[i].type_idx].as_ref()?;
                    let route =
                        |trip: &Trip| job_task(site, &robots[i], &c, trip, control, blocked);
                    // (no route over all the stops: the oldest job alone)
                    let task = route(trip).or_else(|| {
                        (trip.jobs.len() > 1)
                            .then(|| route(&Trip::single(job)))
                            .flatten()
                    })?;
                    Some((k, task))
                })
            };
            // No robot has a route with the idle robots closed: a fleet whose idle robots
            // block each other's only routes would wait for ever. Then the route is tried
            // without them (the waiting places stay closed), and the traffic rules order
            // the robots. Routes that exist with the idle robots closed are not changed.
            let chosen = first_route(&closed).or_else(|| first_route(&open_idle));
            let Some((k, task)) = chosen else {
                waiting.push_back(job);
                continue;
            };
            let c = candidates.remove(k);
            let by_fallback = job_fallback.contains(&c.robot);
            // the other jobs of the trip: they leave the queue if the task is not invalid
            let with: BTreeSet<u64> = task
                .stops
                .iter()
                .map(|s| s.job.id)
                .filter(|&id| id != job.id)
                .collect();
            if c.parking {
                let answer = control.extend(c.robot, task);
                if answer == Answer::Invalid {
                    waiting.push_back(job);
                    continue;
                }
                self.pending.retain(|j| !with.contains(&j.id));
                // taken or refused: the job is gone from the queue, and the robot is
                // no longer on its way to the place
                self.forget_target(c.robot, Purpose::Park);
                if let Some(m) = self.memory(c.robot) {
                    m.park_refused = false;
                }
                assigned.insert(c.robot);
                if by_fallback {
                    self.energy_fallback_jobs += 1;
                }
            } else {
                let answer = control.give(c.robot, task);
                if answer == Answer::Invalid {
                    waiting.push_back(job);
                } else {
                    self.pending.retain(|j| !with.contains(&j.id));
                    assigned.insert(c.robot);
                    if by_fallback {
                        self.energy_fallback_jobs += 1;
                    }
                }
                self.settle(c.robot, Purpose::Job, answer);
                if answer == Answer::Taken {
                    self.left_idle(robots[c.robot].node);
                }
            }
        }
        self.pending = waiting;
        // the searches for pickups and drops are kept while a job waits there
        if !self.job_distances.is_empty() {
            let wanted: HashSet<NodeIdx> = self
                .pending
                .iter()
                .flat_map(|j| [j.pickup, j.drop])
                .collect();
            self.job_distances
                .retain(|(_, node), _| wanted.contains(node));
        }
        self.energy_step(
            site, robots, candidates, &short, &fallback, &assigned, cycle, control,
        );
    }

    /// Step 3: send the robots of `idle` (without a task, with the node they stand
    /// on) that are not on a parking place to free ones, the pair with the shortest
    /// route first.
    fn park(
        &mut self,
        site: &Site,
        robots: &[Robot],
        idle: &[(usize, NodeIdx)],
        now: Millis,
        control: &mut dyn Control,
    ) {
        if self.parking_nodes.is_empty() {
            return;
        }
        // the stall queue: a robot that is free and not on a stall has been idle since the
        // first step it was seen; a robot on a stall, or one that is neither free nor on
        // its way to a parking place, starts again
        let idle_ids: BTreeSet<usize> = idle.iter().map(|&(i, _)| i).collect();
        self.idle_since.retain(|i, _| {
            idle_ids.contains(i)
                || robots
                    .get(*i)
                    .is_some_and(|r| matches!(r.work, Work::Parking { .. }))
        });
        for &(i, node) in idle {
            if self.parking_nodes.contains(&node) {
                self.idle_since.remove(&i);
            } else {
                self.idle_since.entry(i).or_insert(now);
            }
        }
        // a robot at a waiting place (W1) may take a parking place too
        let waiting: Vec<(usize, NodeIdx)> = idle
            .iter()
            .filter(|&&(i, node)| {
                !self.parking_nodes.contains(&node)
                    && !self.robots.get(i).is_some_and(|m| m.park_refused)
            })
            .copied()
            .collect();
        let places = self.parking_nodes.clone();
        for i in self.send_to(site, robots, waiting, &places, now, control, false) {
            if let Some(m) = self.memory(i)
                && !m.unparked
            {
                m.unparked = true;
                self.no_free_parking += 1;
            }
        }
    }

    /// Step 3a (W1): the robots of a keep-clear area that have no job and are not charging
    /// go to a waiting place of their area; a robot below the low limit that waits there
    /// for a charger goes too, and keeps the place it gets for its charger trip. Robots
    /// that find no place stay where they are and are counted.
    #[allow(clippy::too_many_arguments)]
    fn clear_areas(
        &mut self,
        site: &Site,
        robots: &[Robot],
        in_area: &[(usize, NodeIdx, usize)],
        candidates: &[Candidate],
        keep: &KeepClear,
        now: Millis,
        control: &mut dyn Control,
    ) -> Vec<usize> {
        let low = self.charge_policy.map(|p| p.low);
        let mut by_area: Vec<Vec<(usize, NodeIdx)>> = vec![Vec::new(); keep.waiting.len()];
        for &(i, node, area) in in_area {
            let Some(list) = by_area.get_mut(area) else {
                continue;
            };
            // free and given no job (a robot below the low limit is not a candidate)
            let idle = candidates.iter().any(|c| c.robot == i && !c.parking);
            let waits_for_charger = low.is_some_and(|low| robots[i].charge < low)
                && !self.charger_targets.values().any(|&r| r == i)
                && !self.empty_off_charger(&robots[i]);
            if idle || waits_for_charger {
                list.push((i, node));
            }
        }
        // the robots sent to a waiting place this step
        let mut sent = Vec::new();
        for (area, list) in by_area.into_iter().enumerate() {
            if list.is_empty() {
                continue;
            }
            // a parking place or a charger is not a waiting place (nor a closed stall, which
            // is one of them)
            let places: Vec<NodeIdx> = keep.waiting[area]
                .iter()
                .copied()
                .filter(|p| !self.parking_nodes.contains(p) && !self.charger_nodes.contains(p))
                .collect();
            let asked: Vec<usize> = list.iter().map(|&(i, _)| i).collect();
            let nodes = list.clone();
            let left = self.send_to(site, robots, list, &places, now, control, true);
            // R4: a robot with no reachable waiting place takes a free parking stall (never a
            // charger); the waiting places come first
            let fallback: Vec<(usize, NodeIdx)> = nodes
                .into_iter()
                .filter(|(i, _)| left.contains(i))
                .collect();
            let stalls: Vec<NodeIdx> = self
                .parking_nodes
                .iter()
                .copied()
                .filter(|p| !self.charger_nodes.contains(p))
                .collect();
            let left = if fallback.is_empty() {
                left
            } else {
                self.send_to(site, robots, fallback, &stalls, now, control, false)
            };
            for i in asked {
                if !left.contains(&i) {
                    sent.push(i);
                }
            }
            for i in left {
                if self.no_waiting.insert(i) {
                    self.no_free_waiting += 1;
                }
            }
        }
        sent
    }

    /// Send the robots of `waiting` (each with the node it stands on) to the free `places`,
    /// the pair with the shortest route first, as a trip of purpose [`Purpose::Park`].
    /// `zone`: the trips are W1 trips from a keep-clear area, and their robots are kept at
    /// the place (see [`BaselineDispatcher::waited`]). Returns the robots that got no place.
    #[allow(clippy::too_many_arguments)]
    fn send_to(
        &mut self,
        site: &Site,
        robots: &[Robot],
        mut waiting: Vec<(usize, NodeIdx)>,
        places: &[NodeIdx],
        now: Millis,
        control: &mut dyn Control,
        zone: bool,
    ) -> Vec<usize> {
        if waiting.is_empty() || places.is_empty() {
            return waiting.into_iter().map(|(i, _)| i).collect();
        }
        let occupied: HashSet<NodeIdx> = robots.iter().filter_map(|r| r.node).collect();
        // (robot, place) pairs for which no route was found
        let mut no_route: Vec<(usize, NodeIdx)> = Vec::new();
        loop {
            // the key of a pair: the stall queue (A) for the parking trips (not W1) puts first
            // the robot that has been idle off a stall longest, then the shortest route; the
            // other trips take the shortest route alone
            let mut best: Option<((i64, f64), usize, NodeIdx)> = None; // (key, index, place)
            for (k, &(i, node)) in waiting.iter().enumerate() {
                let t = robots[i].type_idx;
                let since = if zone {
                    0
                } else {
                    self.idle_since.get(&i).map_or(i64::MAX, |m| m.0)
                };
                for &p in places {
                    if occupied.contains(&p)
                        || control.node_holder(p).is_some()
                        || self.parking_targets.contains_key(&p)
                        || no_route.contains(&(i, p))
                    {
                        continue;
                    }
                    let d = distances(&mut self.distances, site, t, p)[node];
                    if d.is_finite() && best.is_none_or(|(b, _, _)| (since, d) < b) {
                        best = Some(((since, d), k, p));
                    }
                }
            }
            let Some((_, k, place)) = best else {
                break;
            };
            let (i, node) = waiting[k];
            // a waiting-place trip (zone) does not treat the lane-idle robots as blocks (R4)
            let stepping = zone.then(|| self.step_out_closed());
            let Some(edges) = route(
                site,
                &robots[i],
                i,
                node,
                place,
                true,
                control,
                stepping.as_ref().unwrap_or(&self.closed),
            ) else {
                no_route.push((i, place));
                continue;
            };
            let job = Job {
                id: self.park_trips as u64,
                pickup: node,
                drop: place,
                created: now,
            };
            self.park_trips += 1;
            self.parking_targets.insert(place, i);
            waiting.remove(k);
            let task = Task {
                job,
                purpose: Purpose::Park,
                from: node,
                edges,
                pickup_at: 0,
                stops: Vec::new(),
            };
            let answer = control.give(i, task);
            self.settle(i, Purpose::Park, answer);
            if answer == Answer::Taken {
                self.left_idle(Some(node));
            }
            if zone && matches!(answer, Answer::Taken) {
                self.waited.insert(i);
                self.keep_clear_trips += 1;
            }
        }
        waiting.into_iter().map(|(i, _)| i).collect()
    }
}

impl Dispatcher for BaselineDispatcher {
    fn start(&mut self, graph: &Graph, robots: usize) {
        self.robots = vec![Memory::default(); robots];
        self.distances.clear();
        self.job_distances.clear();
        self.reachable.clear();
        self.charger_nodes = station_nodes(graph, "charger");
        self.parking_nodes = station_nodes(graph, "parking");
        self.shelf_nodes = station_nodes(graph, "shelf").into_iter().collect();
    }

    fn set_trays(&mut self, trays: Vec<usize>, window: Option<usize>) {
        self.trays = trays;
        self.trip_window = window;
    }

    fn set_energy(&mut self, reserve: f64, types: Vec<Option<TypeEnergy>>) {
        self.energy_reserve = if reserve.is_finite() {
            reserve.max(0.0)
        } else {
            0.0
        };
        self.to_charger = vec![None; types.len()];
        self.energy = types;
    }

    fn set_charging(&mut self, policy: ChargePolicy) -> usize {
        self.charge_policy = Some(policy);
        self.charger_nodes.len()
    }

    fn set_charge_break(&mut self, charge_break: ChargeBreak) {
        self.charge_break = Some(charge_break);
    }

    fn add_job(&mut self, job: Job) {
        self.pending.push_back(job);
    }

    fn pending(&self) -> Box<dyn Iterator<Item = &Job> + '_> {
        Box::new(self.pending.iter())
    }

    fn stop_charging(&mut self, robot: usize, charge: f64) -> bool {
        let Some(policy) = self.charge_policy else {
            return false;
        };
        match self.memory(robot) {
            Some(m) if m.charging && charge >= policy.high => {
                m.charging = false;
                true
            }
            _ => false,
        }
    }

    fn arrived(&mut self, robot: usize, purpose: Purpose) {
        self.forget_target(robot, purpose);
        if purpose == Purpose::Charge
            && let Some(m) = self.memory(robot)
        {
            m.charging = true;
        }
    }

    fn given_up(&mut self, robot: usize, purpose: Purpose) {
        self.forget_target(robot, purpose);
        if purpose == Purpose::Park
            && let Some(m) = self.memory(robot)
        {
            m.park_refused = true;
        }
    }

    /// The blocked nodes (P1, R3). A robot with no task (`Work::None`) stands still until
    /// it is given one, so the node it stands on is blocked for every other route: a
    /// stall (parking place or charger) as well as the transit nodes of the layout (lanes,
    /// bays). The waiting places are blocked as transit too. A route may end on a transit
    /// node, not on a stall.
    fn blocked_nodes(&self, robots: &[Robot], waiting: &[NodeIdx]) -> Blocked {
        let idle: Vec<NodeIdx> = robots
            .iter()
            .filter(|r| r.work == Work::None)
            .filter_map(|r| r.node)
            .collect();
        let stalls: Vec<NodeIdx> = idle
            .iter()
            .copied()
            .filter(|n| self.parking_nodes.contains(n) || self.charger_nodes.contains(n))
            .collect();
        let transit = idle
            .iter()
            .copied()
            .filter(|n| !stalls.contains(n))
            .chain(waiting.iter().copied())
            .collect();
        Blocked { stalls, transit }
    }

    fn dispatch(&mut self, site: &Site, robots: &[Robot], cycle: Cycle, control: &mut dyn Control) {
        let keep = control.keep_clear();
        let waiting: Vec<NodeIdx> = keep.as_ref().map_or_else(Vec::new, |k| k.waiting.concat());
        self.closed = self.blocked_nodes(robots, &waiting);
        self.open_idle = Blocked {
            stalls: Vec::new(),
            transit: waiting,
        };
        self.lane_idle = lane_idle_nodes(robots, keep.as_ref());
        // free robots with the node they stand on
        let mut free: Vec<(usize, NodeIdx)> = (0..robots.len().min(self.robots.len()))
            .filter(|&i| robots[i].work == Work::None)
            .filter(|&i| !self.robots[i].charging)
            .filter(|&i| robots[i].ready)
            .filter(|&i| robots[i].type_idx < site.types.len())
            .filter_map(|i| Some((i, robots[i].node?)))
            .filter(|&(_, node)| node < site.graph.nodes.len())
            .collect();

        // a robot at 0 % off a charger holds no charger place: its own entries go, and
        // its trip stays as it is (the robot cannot drive there)
        for (i, robot) in robots.iter().enumerate().take(self.robots.len()) {
            if self.empty_off_charger(robot) {
                self.charger_targets.retain(|_, r| *r != i);
            }
        }

        // the keep-clear areas (W1), and the free robots in them, before the charge step
        let in_area: Vec<(usize, NodeIdx, usize)> = match &keep {
            Some(keep) => free
                .iter()
                .filter_map(|&(i, node)| {
                    let area = keep.area_of.get(node).copied().flatten()?;
                    Some((i, node, area))
                })
                .collect(),
            None => Vec::new(),
        };

        // a free robot with a low battery goes to a charger instead of getting a job
        self.charge(site, robots, cycle, &mut free, control);

        // jobs go to the free robots and to those on their way to a parking place
        let mut candidates: Vec<Candidate> = free
            .iter()
            .map(|&(robot, from)| Candidate {
                robot,
                from,
                ahead: 0.0,
                parking: false,
                arrival: None,
            })
            .collect();
        candidates.extend(
            robots
                .iter()
                .take(self.robots.len())
                .enumerate()
                .filter_map(|(i, r)| self.parking_candidate(site, i, r)),
        );
        self.assign_jobs(site, robots, &mut candidates, cycle, control);

        // W1: the robots in a keep-clear area that got no job go to a waiting place
        let sent: Vec<usize> = match &keep {
            Some(keep) => self.clear_areas(
                site,
                robots,
                &in_area,
                &candidates,
                keep,
                cycle.now,
                control,
            ),
            None => Vec::new(),
        };

        // the free robots that got nothing go to a parking place (U13); a robot sent to a
        // waiting place this step has its trip already
        let idle: Vec<(usize, NodeIdx)> = candidates
            .iter()
            .filter(|c| !c.parking && !sent.contains(&c.robot))
            .map(|c| (c.robot, c.from))
            .collect();
        self.park(site, robots, &idle, cycle.now, control);
    }

    fn counts(&self) -> Counts {
        Counts {
            parking_places: self.parking_nodes.len(),
            park_trips: self.park_trips,
            no_free_parking: self.no_free_parking,
            charge_trips: self.charge_trips,
            charge_wait_seconds: self.charge_wait_seconds,
            keep_clear_trips: self.keep_clear_trips,
            no_free_waiting: self.no_free_waiting,
            energy_charge_trips: self.energy_charge_trips,
            energy_fallback_jobs: self.energy_fallback_jobs,
        }
    }

    fn checksum(&self, mut hasher: &mut dyn Hasher) {
        let BaselineDispatcher {
            // (the idle times are kept out of the checksum: they only order the trips)
            idle_since: _,
            pending,
            robots,
            unserviceable,
            charge_policy,
            // (set-up, as the trays)
            charge_break: _,
            // (the layout's stations)
            charger_nodes: _,
            charger_targets,
            charge_trips,
            charge_wait_seconds,
            parking_nodes: _,
            parking_targets,
            closed: _,
            open_idle: _,
            lane_idle: _,
            park_trips,
            no_free_parking,
            refusals,
            cycle_no: _,
            waited,
            no_waiting,
            keep_clear_trips,
            no_free_waiting,
            // (the battery of each type and the reserve are the set-up; the distances
            // to the chargers are a cache)
            energy: _,
            energy_reserve: _,
            to_charger: _,
            distances: _,
            job_distances: _,
            reachable: _,
            energy_since,
            energy_charge_trips,
            energy_fallback_jobs,
            // (the trays and the window are the set-up, the shelves the layout's)
            trays: _,
            trip_window: _,
            shelf_nodes: _,
        } = self;
        let h = &mut hasher;
        pending.hash(h);
        robots.hash(h);
        unserviceable.hash(h);
        charge_policy
            .map(
                |ChargePolicy {
                     low,
                     high,
                     critical,
                 }| { [low, high, critical].map(f64::to_bits) },
            )
            .hash(h);
        charger_targets.hash(h);
        charge_trips.hash(h);
        charge_wait_seconds.to_bits().hash(h);
        parking_targets.hash(h);
        park_trips.hash(h);
        no_free_parking.hash(h);
        refusals.len().hash(h);
        for (i, r) in refusals {
            (i, r.node, r.heading.map(f64::to_bits), r.cycle).hash(h);
            r.chargers.hash(h);
        }
        // (only once a keep-clear area has been used, so other runs keep their checksums)
        if !waited.is_empty()
            || !no_waiting.is_empty()
            || *keep_clear_trips > 0
            || *no_free_waiting > 0
        {
            waited.hash(h);
            no_waiting.hash(h);
            keep_clear_trips.hash(h);
            no_free_waiting.hash(h);
        }
        // (only once the energy rule has done something, so other runs keep their checksums)
        if !energy_since.is_empty() || *energy_charge_trips > 0 || *energy_fallback_jobs > 0 {
            energy_since.iter().for_each(|(i, t)| (i, t.0).hash(h));
            energy_charge_trips.hash(h);
            energy_fallback_jobs.hash(h);
        }
    }
}

/// The route of a trip of the free robot `i` from the node it stands on to `to`; `area`:
/// the trip does not need the route areas (A1) and pays their factors (a parking trip);
/// a charging trip does not.
#[allow(clippy::too_many_arguments)]
fn route(
    site: &Site,
    robot: &Robot,
    i: usize,
    from: NodeIdx,
    to: NodeIdx,
    area: bool,
    control: &dyn Control,
    closed: &Blocked,
) -> Option<Vec<EdgeIdx>> {
    let kind = &site.types[robot.type_idx];
    let loaded = if area {
        control.area_route_cost(i)
    } else {
        control.route_cost(i)
    };
    let mover = match (&loaded, area) {
        (Some(c), _) => kind.mover_with(c),
        (None, true) => kind.mover_area(),
        (None, false) => kind.mover(),
    };
    let (stalls, transit) = closed_for(robot, closed);
    route_through_waiting_avoiding(
        site.graph,
        &mover,
        site.rides,
        heading(robot),
        from,
        to,
        &stalls,
        &transit,
    )
}

/// The nodes of the robots with no task that stand in a keep-clear area, off its waiting
/// places (R4). A robot on a waiting place or a stall stays, so it is not in this list.
fn lane_idle_nodes(robots: &[Robot], keep: Option<&KeepClear>) -> Vec<NodeIdx> {
    let Some(keep) = keep else {
        return Vec::new();
    };
    robots
        .iter()
        .filter(|r| r.work == Work::None)
        .filter_map(|r| r.node)
        .filter(|&n| keep.area_of.get(n).copied().flatten().is_some())
        .filter(|&n| !keep.waiting.iter().any(|w| w.contains(&n)))
        .collect()
}

/// The blocked nodes a route of `robot` must not enter, as (stalls, transit): all of
/// them but the one it stands on (P1, R3).
fn closed_for(robot: &Robot, closed: &Blocked) -> (HashSet<NodeIdx>, HashSet<NodeIdx>) {
    let stalls = closed
        .stalls
        .iter()
        .copied()
        .filter(|&n| Some(n) != robot.node)
        .collect();
    let transit = closed
        .transit
        .iter()
        .copied()
        .filter(|&n| Some(n) != robot.node)
        .collect();
    (stalls, transit)
}

/// The task of `trip` for candidate `c`: from stop to stop, for a single job to the
/// pickup, then to the drop; `None` if one of the stops cannot be reached.
fn job_task(
    site: &Site,
    robot: &Robot,
    c: &Candidate,
    trip: &Trip,
    control: &dyn Control,
    closed: &Blocked,
) -> Option<Task> {
    let kind = &site.types[robot.type_idx];
    let loaded = control.route_cost(c.robot);
    let plain = match &loaded {
        Some(cost) => kind.mover_with(cost),
        None => kind.mover(),
    };
    let loaded_area = control.area_route_cost(c.robot);
    let with_areas = match &loaded_area {
        Some(cost) => kind.mover_with(cost),
        None => kind.mover_area(),
    };
    // the robot's heading matters if it cannot turn on the spot (S73): on a trip,
    // the way it will arrive at the last released node
    let arrival = match c.arrival {
        Some(e) => Arrival::Edge(e),
        None => heading(robot),
    };
    let (stalls, transit) = closed_for(robot, closed);
    let path = |from, arrival, to, mover: &Mover| {
        route_through_waiting_avoiding(
            site.graph, mover, site.rides, arrival, from, to, &stalls, &transit,
        )
    };
    let mut edges = Vec::new();
    let mut stops = Vec::new();
    let mut here = c.from;
    let mut before: Option<NodeIdx> = None;
    for (target, job, action) in trip.stops() {
        // the route areas (A1): a leg that starts or ends at a stop in an area pays
        // nothing for that leg (the leg to the first stop: if that stop is in one)
        let pays_nothing = before.is_some_and(|n| kind.in_area(n)) || kind.in_area(target);
        let mover = if pays_nothing { &plain } else { &with_areas };
        if before != Some(target) {
            let then = edges.last().map_or(arrival, |&e| Arrival::Edge(e));
            edges.extend(path(here, then, target, mover)?);
        }
        stops.push(Stop {
            at: edges.len(),
            job,
            action,
        });
        here = target;
        before = Some(target);
    }
    let pickup_at = stops.first()?.at;
    if trip.jobs.len() == 1 {
        stops.clear(); // one job: `pickup_at` says where it is picked
    }
    Some(Task {
        job: *trip.jobs.first()?,
        purpose: Purpose::Job,
        from: c.from,
        edges,
        pickup_at,
        stops,
    })
}

/// How a standing robot arrives at its node: with its reported heading.
fn heading(robot: &Robot) -> Arrival {
    robot.heading.map_or(Arrival::Free, Arrival::Heading)
}

/// The interaction nodes of the stations of the layout whose type is `kind` (any
/// case), sorted, each once; only nodes of the graph.
fn station_nodes(graph: &Graph, kind: &str) -> Vec<NodeIdx> {
    let mut nodes: Vec<NodeIdx> = graph
        .stations
        .iter()
        .filter(|s| {
            s.station_type
                .as_deref()
                .is_some_and(|t| t.eq_ignore_ascii_case(kind))
        })
        .flat_map(|s| s.interaction_nodes.iter().copied())
        .filter(|&n| n < graph.nodes.len())
        .collect();
    nodes.sort_unstable();
    nodes.dedup();
    nodes
}
