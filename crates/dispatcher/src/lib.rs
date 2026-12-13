//! The dispatcher of a fleet server: which robot gets which transport job, and
//! which robot drives to a charger or a parking place.
//!
//! It is a part of its own that another dispatcher can replace: the trait
//! [`Dispatcher`], with [`baseline::BaselineDispatcher`] as the bundled one. It
//! finds routes with `botsim-router` and knows nothing of messages, traffic rules
//! or a simulation: the **controller** that uses it hands it plain data
//! ([`Site`], [`Robot`]) and answers its questions and carries out what it decides
//! ([`Control`]).
//!
//! Robots are numbers, 0 up to the number given to [`Dispatcher::start`], the same
//! in every call; nodes and edges are the numbers of the layout graph.
//!
//! **Calls, in each control cycle:**
//! 1. [`add_job`](Dispatcher::add_job) for every new job;
//! 2. [`arrived`](Dispatcher::arrived) or [`given_up`](Dispatcher::given_up) for
//!    every robot whose task ends;
//! 3. [`stop_charging`](Dispatcher::stop_charging) for every robot;
//! 4. [`dispatch`](Dispatcher::dispatch), once.
//!
//! **Dispatching is serial.** The dispatcher decides one task at a time; the
//! controller has carried it out when [`Control`] returns, so the next decision
//! sees its effect.

use std::collections::HashMap;
use std::fmt::Debug;
use std::hash::Hasher;

use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_model::job::Job;
use botsim_model::time::Millis;
use botsim_router::types::TypeRouting;

pub mod baseline;
mod trip;

/// What stays the same during a run.
///
/// The parts must fit each other: every list of a [`TypeRouting`] belongs to
/// `graph` (an entry for each edge, `into` for each node), and the rides are edges
/// of it.
#[derive(Debug, Clone, Copy)]
pub struct Site<'a> {
    pub graph: &'a Graph,
    /// What each robot type may drive; [`Robot::type_idx`] is an index into it.
    pub types: &'a [TypeRouting],
    /// Every lift ride with the waiting node of its entrance, `None` if there is
    /// none (see [`botsim_router::lift`]).
    pub rides: &'a HashMap<EdgeIdx, Option<NodeIdx>>,
}

/// A robot as it stands when [`Dispatcher::dispatch`] is called.
#[derive(Debug, Clone, PartialEq)]
pub struct Robot {
    /// Index into [`Site::types`].
    pub type_idx: usize,
    /// The node it stands on, from its reported position; `None` if it is on none.
    pub node: Option<NodeIdx>,
    /// Its reported heading (radians); `None` if it reports no position.
    pub heading: Option<f64>,
    /// Its reported battery charge (percent).
    pub charge: f64,
    /// It may be given work as far as the controller's own rules go (the site's
    /// zone set is enabled, if the site has one).
    pub ready: bool,
    pub work: Work,
    /// Seconds of its own time that this cycle counts: since the cycle that took
    /// its report before (see `botsim-server`). It is what a time spent waiting
    /// adds up.
    pub elapsed: f64,
}

/// What a robot is doing, as far as the dispatcher is concerned.
#[derive(Debug, Clone, PartialEq)]
pub enum Work {
    /// It has no task. (It may be charging: the dispatcher knows that itself.)
    None,
    /// It is on its way to a parking place and can take an update of its order: the
    /// order is answered and shown by the robot, it is not being cancelled, the
    /// traffic rules have not refused a job on this trip, and the robot owns no lift
    /// or door.
    Parking {
        /// The last released node, where an extension starts.
        from: NodeIdx,
        /// The released edges it has still to drive to get there.
        ahead: Vec<EdgeIdx>,
        /// The edge by which it will arrive at `from`; `None` if `from` is the
        /// start of the trip.
        arrival: Option<EdgeIdx>,
    },
    /// Any other task: it cannot be given one now.
    Busy,
}

/// When a cycle takes place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cycle {
    /// The controller's clock, which does not go back (a new job of a trip gets
    /// it).
    pub now: Millis,
    /// Seconds since the cycle before.
    pub elapsed: f64,
}

/// What a task is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Purpose {
    /// A transport job.
    Job,
    /// To a charger; on arrival the charging starts.
    Charge,
    /// To a free parking place (U13).
    Park,
}

/// What a robot does at a [`Stop`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopAction {
    Pick,
    Drop,
}

/// One pick or drop of a trip that carries several totes (see [`Task::stops`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Stop {
    /// The robot is there after this many of the task's edges.
    pub at: usize,
    /// The job whose tote is picked or dropped.
    pub job: Job,
    pub action: StopAction,
}

/// A route a robot is to drive, and what it is for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Task {
    /// The transport job. For a trip to a charger or a parking place a stand-in:
    /// from the robot's node to the goal, numbered by the trips of that kind.
    pub job: Job,
    pub purpose: Purpose,
    /// The node the route starts at.
    pub from: NodeIdx,
    /// The edges to drive, one after the other.
    pub edges: Vec<EdgeIdx>,
    /// [`Purpose::Job`]: the first `pickup_at` edges lead to the pickup, the rest
    /// from there to the drop. The route must fit the [`job`](Task::job): its
    /// pickup node after those edges, its drop node at the end. Not used for a
    /// trip.
    pub pickup_at: usize,
    /// Empty: the one [`job`](Task::job), as [`pickup_at`](Task::pickup_at) says.
    /// Else a [`Purpose::Job`] trip with several totes, in route order: each job is
    /// picked once and, later, dropped once, at its own nodes; the first stop is a
    /// pick after `pickup_at` edges, the last one ends the route, and
    /// [`job`](Task::job) is one of them (the oldest).
    pub stops: Vec<Stop>,
}

/// What became of a task given to the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// The order is on its way to the robot. If the robot refuses it, the
    /// dispatcher hears of it later ([`Dispatcher::given_up`]).
    Taken,
    /// The controller could not send it. The task is gone: the controller notes a
    /// refused job and gives it to nobody else.
    Refused,
    /// The controller cannot do what was asked (an unknown robot, one that cannot
    /// take the task, a route that does not start at the right node or does not
    /// connect, a job that does not fit its route, or an addition to a trip whose
    /// pickup is the node it starts at or that the traffic rules do not take).
    /// Nothing has happened to the task: it is the dispatcher's still.
    Invalid,
}

/// The battery of a robot type, for the energy rule (I1b): a robot takes a job only if
/// its charge covers the trip (its way to the pickup, pickup to drop, drop to the
/// nearest charger), the work of the job and the reserve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TypeEnergy {
    /// The battery's capacity (Wh).
    pub capacity_wh: f64,
    /// Energy per metre driven (Wh).
    pub drive_wh_per_m: f64,
    /// Power of the work (pick and drop, W).
    pub work_w: f64,
    /// Seconds of work of one transport job (pick and drop).
    pub work_seconds: f64,
}

/// When robots are sent to a charger (percent of the charge a robot reports).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChargePolicy {
    /// A free robot below this goes to a charger.
    pub low: f64,
    /// A charging robot gets jobs again from this on.
    pub high: f64,
    /// Not used by the baseline dispatcher since S1: a robot below `low` takes no job,
    /// so this limit does nothing there. Kept in the settings.
    pub critical: f64,
}

/// A charging break: in these hours of each day a free robot below `below` goes to a
/// free charger, also when jobs are waiting. It charges as any robot does, up to
/// [`ChargePolicy::high`]; with no charger free it takes jobs as before.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChargeBreak {
    /// Start of the break, milliseconds after midnight of the controller's clock.
    pub from_ms: i64,
    /// End of the break (not included), as `from_ms`.
    pub to_ms: i64,
    /// Percent of charge.
    pub below: f64,
}

/// The figures of a dispatcher that reports use.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Counts {
    /// The parking places of the layout: the interaction nodes of the stations of
    /// type `parking`.
    pub parking_places: usize,
    /// Trips to a parking place started so far, refused ones included.
    pub park_trips: usize,
    /// How often a robot without a job found no free parking place (or none it can
    /// reach) and stayed where it was; counted once until it gets a task again.
    pub no_free_parking: usize,
    /// Trips to a charger started so far, refused ones and charging on the spot
    /// included.
    pub charge_trips: usize,
    /// Seconds that free robots below the low limit have waited for a charger (all
    /// robots together; robots that are busy are not counted).
    pub charge_wait_seconds: f64,
    /// Trips from a keep-clear area to a waiting place started so far (W1).
    pub keep_clear_trips: usize,
    /// How often a robot in a keep-clear area found no free waiting place (or none it can
    /// reach) and stayed where it was; counted once until it gets a task again (W1).
    pub no_free_waiting: usize,
    /// Trips to a charger started because the robot's charge did not cover its job (I1b).
    pub energy_charge_trips: usize,
    /// Jobs given to a robot whose charge did not cover them, after the fallback: it
    /// waited 20 minutes for a charger, or none could be reached (I1b).
    pub energy_fallback_jobs: usize,
}

/// The keep-clear areas of the layout (W1), as the baseline dispatcher uses them.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct KeepClear {
    /// For each node: the keep-clear area it is in, by index into [`KeepClear::waiting`];
    /// `None`: in none. Shorter than the layout: the nodes past its end are in none.
    pub area_of: Vec<Option<usize>>,
    /// For each keep-clear area: its waiting places (layout nodes outside every
    /// keep-clear area). Empty: the robots of the area stay where they are.
    pub waiting: Vec<Vec<NodeIdx>>,
}

/// The nodes no route of another robot may pass now. `stalls`: the parking places and
/// chargers where a robot with no task stands (P1); no route passes them, not even as
/// its target. `transit`: the nodes where a robot with no task stands, and the waiting
/// places (R3); a route may only end there, not pass through.
#[derive(Debug, Clone, Default)]
pub struct Blocked {
    pub stalls: Vec<NodeIdx>,
    pub transit: Vec<NodeIdx>,
}

/// What a dispatcher may ask and decide, implemented by the controller that calls
/// [`Dispatcher::dispatch`].
///
/// **The controller promises:**
/// - The calls are serial: one at a time, from the one thread that dispatches.
/// - A task is carried out before [`give`](Control::give) or
///   [`extend`](Control::extend) returns: the message is sent, and the traffic
///   rules, lifts and doors know of it (an order that cannot be sent gives back its
///   claims).
///   So the next [`node_holder`](Control::node_holder) and
///   [`route_cost`](Control::route_cost) see the effect.
/// - The [`Robot`] list is **not** updated during a dispatch: the dispatcher itself
///   keeps track of the robots it has given tasks to. Nothing else about them
///   changes while it runs.
/// - What cannot be done is answered with [`Answer::Invalid`], never a crash.
pub trait Control {
    /// The robot that holds the node now, as the traffic rules say; `None` if none
    /// does, or none can be named.
    fn node_holder(&self, node: NodeIdx) -> Option<usize>;

    /// The cost of every edge for a route of `robot` now, with the penalties for
    /// busy places; `None`: use the plain lengths of its type.
    fn route_cost(&self, robot: usize) -> Option<Vec<f64>>;

    /// The cost of every edge for a route of `robot` now that does not need the areas
    /// (A1; the job and parking trips pay them, a charging trip does not): as
    /// [`route_cost`](Control::route_cost), with the factors of the areas; `None`: use
    /// the plain area costs of its type.
    fn area_route_cost(&self, robot: usize) -> Option<Vec<f64>>;

    /// Give a robot without a task this one.
    fn give(&mut self, robot: usize, task: Task) -> Answer;

    /// Give a job to a robot on its way to a parking place ([`Work::Parking`]):
    /// `task` starts at the trip's last released node, has [`Purpose::Job`] and its
    /// pickup beyond that node ([`Task::pickup_at`] at least 1: a robot does not
    /// run the actions of the node an update starts at). The released part of the
    /// trip stays in front of it. If the traffic rules do not take the new route,
    /// the answer is [`Answer::Invalid`]: the trip goes on as it was, and from the
    /// next dispatch on the robot shows [`Work::Busy`] until the trip ends.
    fn extend(&mut self, robot: usize, task: Task) -> Answer;

    /// A robot without a task is to start charging where it stands; `trip` is the
    /// number of this charger trip.
    fn charge_here(&mut self, robot: usize, trip: usize);

    /// The keep-clear areas of the layout (W1); `None` (the default): there are none, and
    /// no robot is sent out of any place.
    fn keep_clear(&self) -> Option<KeepClear> {
        None
    }
}

/// Gives jobs to robots and sends them to charge and park.
pub trait Dispatcher: Debug {
    /// Once, before anything else: the layout and the number of robots.
    fn start(&mut self, graph: &Graph, robots: usize);

    /// Send robots to chargers, with these limits (by default none is sent).
    /// Returns the number of charger nodes of the layout (0: nothing will happen).
    fn set_charging(&mut self, policy: ChargePolicy) -> usize;

    /// The energy rule (I1b): the battery of each robot type (by type index, `None` for
    /// a type without a battery model: the old rules for it) and the reserve (percent).
    /// Works only with chargers (see [`Dispatcher::set_charging`]). By default nothing.
    fn set_energy(&mut self, _reserve: f64, _types: Vec<Option<TypeEnergy>>) {}

    /// A daily charging break ([`ChargeBreak`]). Works only with chargers (see
    /// [`Dispatcher::set_charging`]). By default nothing.
    fn set_charge_break(&mut self, _charge_break: ChargeBreak) {}

    /// Several totes per trip: how many each robot type carries (by type index, 1 for
    /// one job per trip), and how many of the oldest waiting jobs a trip may be made
    /// of (`None`: all). By default nothing: one job per trip.
    fn set_trays(&mut self, _trays: Vec<usize>, _window: Option<usize>) {}

    /// A new transport job.
    fn add_job(&mut self, job: Job);

    /// Jobs not yet given to a robot, oldest first.
    fn pending(&self) -> Box<dyn Iterator<Item = &Job> + '_>;

    /// A robot reports `charge` percent: `true` if it was charging and is to stop
    /// now (the controller tells it to). It is free for work again.
    fn stop_charging(&mut self, robot: usize, charge: f64) -> bool;

    /// The robot has done its task and stands on the last node. After a
    /// [`Purpose::Charge`] trip it starts charging now.
    fn arrived(&mut self, robot: usize, purpose: Purpose);

    /// The robot's task is given up: it refused the order or an update of it.
    fn given_up(&mut self, robot: usize, purpose: Purpose);

    /// Give tasks to the robots, one at a time, through `control`.
    fn dispatch(&mut self, site: &Site, robots: &[Robot], cycle: Cycle, control: &mut dyn Control);

    /// The blocked nodes now (P1, R3): see [`Blocked`]. `waiting`: the waiting places of
    /// the keep-clear areas. By default none.
    fn blocked_nodes(&self, _robots: &[Robot], _waiting: &[NodeIdx]) -> Blocked {
        Blocked::default()
    }

    /// The figures so far.
    fn counts(&self) -> Counts;

    /// Write everything the dispatcher keeps that can change from cycle to cycle
    /// into `hasher`, in an order that does not depend on chance (no iteration over
    /// a hashed collection), so that a replay can tell where two runs part. It must
    /// not change anything. A dispatcher that writes nothing is seen only by what it
    /// makes the controller do.
    fn checksum(&self, _hasher: &mut dyn Hasher) {}
}
