//! The robots as the controller keeps them. A robot is a small number, its place
//! in [`Config::robots`](crate::cycle::Config::robots), and every array here is
//! indexed by it. The arrays are split by use:
//!
//! | Use | Arrays |
//! |---|---|
//! | fixed by the setup | `fixed`, and the side table of names `names` |
//! | touched every cycle | `reports` (`known`, `pace`, `node`), `tasks` (routes, waiting) |
//! | changed now and then | `tasks` (the notes on the orders), `sent` |
//! | only until every robot has reported | `reports.first` |
//!
//! What robots of one type share is in [`crate::site`].

use std::collections::VecDeque;
use std::hash::{Hash, Hasher};

use botsim_dispatcher::Purpose;
use botsim_link::ids::{ActionId, OrderId};
use botsim_link::message::Millis;
use botsim_link::state::State;
use botsim_model::errors::ErrorType;
use botsim_model::graph::{EdgeIdx, NodeIdx};
use botsim_model::job::Job;
use botsim_model::robot::{RobotId, RobotNo};

use crate::changes::Changes;
use crate::cycle::{Known, Message};
use crate::order_builder::{Plan, PlanAction};
use crate::policy::ActiveRoute;

/// The robots, one array for each use (see the module text).
#[derive(Debug)]
pub(crate) struct Robots {
    pub fixed: Vec<Fixed>,
    /// The identity of each robot, for records of what a robot did.
    pub names: Vec<RobotId>,
    pub reports: Reports,
    pub tasks: Tasks,
    pub sent: Vec<Outgoing>,
}

/// What of a robot is fixed by the setup.
#[derive(Debug)]
pub(crate) struct Fixed {
    /// The robot's number in the messages.
    pub no: RobotNo,
    /// Its type's number in [`Site::types`](crate::site::Site::types).
    pub type_idx: usize,
}

/// What the robots have reported; only the taking of the reports writes it.
#[derive(Debug)]
pub(crate) struct Reports {
    /// From when every robot has reported: the newest report of every robot, and
    /// whether it arrived in this cycle. Empty before.
    pub known: Vec<Known>,
    /// When each robot was heard.
    pub pace: Vec<Pace>,
    /// The layout node each robot stands on by its newest report, worked out when
    /// the report is taken.
    pub node: Vec<Option<NodeIdx>>,
    /// Until every robot has reported: the newest report of those that have; then
    /// empty.
    pub first: Vec<Option<Known>>,
}

impl Reports {
    /// No robot of `robots` has reported.
    pub(crate) fn new(robots: usize) -> Reports {
        Reports {
            known: Vec::new(),
            pace: vec![Pace::default(); robots],
            node: vec![None; robots],
            first: vec![None; robots],
        }
    }
}

/// When a robot was heard.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Pace {
    /// The clock at the last cycle with a new report of the robot.
    pub heard: Option<Millis>,
    /// With a new report: the seconds that cycle counts for the robot, since the
    /// one before it that had a new report (the first: since the cycle before).
    pub elapsed: f64,
}

/// The messages that have been sent to a robot.
#[derive(Debug, Clone, Copy, Default, Hash)]
pub(crate) struct Outgoing {
    /// The sequence number of the next order to this robot, of the next
    /// `responses` message, of the next `zoneSet` message and of the next
    /// `instantActions` message (each kind counts for itself).
    pub order_seq: u32,
    pub response_seq: u32,
    pub zone_set_seq: u32,
    pub instant_seq: u32,
    /// How many of the site's zone sets were sent to this robot in a `zoneSet`
    /// message (S62).
    pub zone_sets_sent: usize,
    /// How many of them the `enableZoneSet` instant action was sent for (S62).
    pub enables_sent: usize,
}

/// What the controller keeps of the task a robot is on, beside its route.
#[derive(Debug)]
pub(crate) struct OrderNotes {
    pub job: Job,
    /// A transport job, or a trip the dispatcher sends the robot on. The `job` of
    /// a trip is a stand-in (the robot's node and the goal), the route has no
    /// actions, and a trip is not counted as a completed or rejected job.
    pub purpose: Purpose,
    pub order_id: OrderId,
    pub update_id: u32,
    pub assigned: Millis,
    /// The order and the updates the robot's states have not shown yet, oldest
    /// first: any of them may still be refused.
    pub unconfirmed: VecDeque<Sent>,
    /// Set by [`Tasks::cancel`] only.
    cancelling: Option<Cancelling>,
    /// The traffic rules did not take a job added to this parking trip: no further
    /// job is offered to the robot on it.
    pub extension_refused: bool,
    /// Set while the robot steps aside (a yield): its order ends at the node it
    /// stepped to, and the job goes on from there with a new order.
    pub aside: Option<Aside>,
    /// On a trip with several totes: the jobs whose totes are not dropped yet (a job
    /// is counted as done when its drop is). `None`: the order has the one job `job`.
    pub totes: Option<Vec<Job>>,
    /// The ids of the jobs whose tote the robot has picked up, as its states showed.
    /// A job in it cannot go to another robot when this one breaks down.
    pub picked: Vec<u64>,
}

/// A step aside in progress (see [`OrderNotes::aside`]): what the job still has to
/// do after the robot stands back on its free node.
#[derive(Debug, Clone, Hash)]
pub(crate) struct Aside {
    /// The node the robot stepped away from: the one it steps back onto.
    pub back: NodeIdx,
    /// The stops of the job after that node, as (node, actions), in order.
    pub rest: Vec<(NodeIdx, Vec<PlanAction>)>,
}

impl OrderNotes {
    /// The notes on a new order, sent as `order` says.
    pub(crate) fn new(
        job: Job,
        purpose: Purpose,
        order_id: OrderId,
        assigned: Millis,
        order: Sent,
    ) -> OrderNotes {
        OrderNotes {
            job,
            purpose,
            order_id,
            update_id: 0,
            assigned,
            unconfirmed: VecDeque::from([order]),
            cancelling: None,
            extension_refused: false,
            aside: None,
            totes: None,
            picked: Vec::new(),
        }
    }

    /// The jobs of the order that are not done yet.
    pub(crate) fn unfinished(&self) -> Vec<Job> {
        self.totes.clone().unwrap_or_else(|| vec![self.job])
    }

    /// The robot refused an update of the order (S70, e.g. a car-like robot that
    /// cannot take a turn): the order is being cancelled, and the job is given up
    /// as soon as the robot has stopped. Until then the robot keeps what it holds.
    pub(crate) fn cancelling(&self) -> Option<&Cancelling> {
        self.cancelling.as_ref()
    }

    /// The robot's states have not shown the order yet (S58): the controller does
    /// not know whether it was accepted.
    pub(crate) fn awaiting_ack(&self) -> bool {
        self.unconfirmed.front().is_some_and(|s| s.update_id == 0)
    }

    /// Take off the order and the updates that `state` shows as accepted.
    pub(crate) fn confirm(&mut self, state: &State) {
        if state.order_id.as_ref() != Some(&self.order_id) {
            return;
        }
        let before = self.unconfirmed.len();
        while self
            .unconfirmed
            .front()
            .is_some_and(|s| s.update_id <= state.update_id)
        {
            self.unconfirmed.pop_front();
        }
        // a robot clears its errors when it accepts an order, so those it reports
        // now are all new for the messages that come after
        if self.unconfirmed.len() < before {
            for sent in &mut self.unconfirmed {
                sent.orientation_errors = 0;
            }
        }
    }
}

impl Hash for OrderNotes {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let OrderNotes {
            job,
            purpose,
            order_id,
            update_id,
            assigned,
            unconfirmed,
            cancelling,
            extension_refused,
            aside,
            totes,
            // (what the states showed; not part of the checksum)
            picked: _,
        } = self;
        job.hash(h);
        // (the purpose is the dispatcher's type, which has no `Hash`)
        let purpose: u8 = match purpose {
            Purpose::Job => 0,
            Purpose::Charge => 1,
            Purpose::Park => 2,
        };
        purpose.hash(h);
        order_id.hash(h);
        update_id.hash(h);
        assigned.hash(h);
        unconfirmed.hash(h);
        cancelling.hash(h);
        // (only when set, so that a run without a refusal has the state checksum it
        // had before there was this mark)
        if *extension_refused {
            extension_refused.hash(h);
        }
        if let Some(aside) = aside {
            aside.hash(h);
        }
        if let Some(totes) = totes {
            totes.hash(h);
        }
    }
}

/// An order or update on its way: what to take back if the robot refuses it.
#[derive(Debug)]
pub(crate) struct Sent {
    pub update_id: u32,
    /// The released node index before this message.
    pub released_before: usize,
    /// The route before this message, if the message added a job to a trip.
    pub plan_before: Option<Plan>,
    /// The message carried another route (S53).
    pub rerouted: bool,
    /// The edges the message names.
    pub edges: Vec<EdgeIdx>,
    /// The `ORIENTATION_UNREACHABLE` errors naming one of these edges in the
    /// robot's state when the message was sent.
    pub orientation_errors: usize,
    /// The message as it was sent, and when, to send it again if the robot's states
    /// do not show it.
    pub message: Option<Message>,
    pub sent_at: Millis,
}

impl Hash for Sent {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Sent {
            update_id,
            released_before,
            plan_before,
            rerouted,
            edges,
            orientation_errors,
            // (kept to send it again; not part of the checksum)
            message: _,
            sent_at: _,
        } = self;
        update_id.hash(h);
        released_before.hash(h);
        plan_before.hash(h);
        rerouted.hash(h);
        edges.hash(h);
        orientation_errors.hash(h);
    }
}

impl Sent {
    /// This note for the message `message`, sent at `at`.
    pub(crate) fn sent_as(mut self, message: Message, at: Millis) -> Sent {
        self.message = Some(message);
        self.sent_at = at;
        self
    }
}

/// The order is being cancelled: a refused update, or a step aside (the robot's order is
/// still active, and a new order is refused until it is cancelled).
#[derive(Debug, Clone, Hash)]
pub(crate) struct Cancelling {
    /// What is done once the robot has stopped.
    pub then: Then,
    /// The id of the `cancelOrder` action.
    pub action: ActionId,
}

/// What follows a cancel once the robot has stopped.
#[derive(Debug, Clone, Hash)]
pub(crate) enum Then {
    /// The job is given up, for `reason`.
    GiveUp(ErrorType),
    /// The robot steps aside: the route from its node, and the job's bookkeeping.
    StepAside(Plan, Aside),
}

/// A task that has ended: what was kept of it.
#[derive(Debug)]
pub(crate) struct Ended {
    pub route: ActiveRoute,
    pub order: OrderNotes,
    /// Seconds the robot stood still with it, not doing an action.
    pub waiting_seconds: f64,
}

/// The tasks the robots are on. A robot has a route and the notes on its order,
/// or neither: [`begin`](Tasks::begin) and [`end`](Tasks::end) set and empty
/// both. A route can be changed only through the methods here, which note it in
/// [`Changes`].
#[derive(Debug)]
pub(crate) struct Tasks {
    /// Touched every cycle; the traffic rules see this array as it is.
    routes: Vec<Option<ActiveRoute>>,
    /// Touched every cycle: the seconds each robot has stood still with its task,
    /// not doing an action; 0 without one.
    waiting_seconds: Vec<f64>,
    /// Changed now and then.
    orders: Vec<Option<OrderNotes>>,
}

impl Tasks {
    /// No robot of `robots` has a task.
    pub(crate) fn new(robots: usize) -> Tasks {
        Tasks {
            routes: vec![None; robots],
            waiting_seconds: vec![0.0; robots],
            orders: std::iter::repeat_with(|| None).take(robots).collect(),
        }
    }

    /// The route of every robot; `None` for one without a task.
    pub(crate) fn routes(&self) -> &[Option<ActiveRoute>] {
        &self.routes
    }

    /// Does the robot have a task?
    pub(crate) fn has(&self, robot: usize) -> bool {
        self.get(robot).is_some()
    }

    /// The route of the robot's task and the notes on its order.
    pub(crate) fn get(&self, robot: usize) -> Option<(&ActiveRoute, &OrderNotes)> {
        Some((
            self.routes.get(robot)?.as_ref()?,
            self.orders.get(robot)?.as_ref()?,
        ))
    }

    /// [`get`](Tasks::get), with the notes to change them.
    pub(crate) fn get_mut(&mut self, robot: usize) -> Option<(&ActiveRoute, &mut OrderNotes)> {
        Some((
            self.routes.get(robot)?.as_ref()?,
            self.orders.get_mut(robot)?.as_mut()?,
        ))
    }

    /// The tasks there are, in the order of the robots.
    pub(crate) fn orders(&self) -> impl Iterator<Item = &OrderNotes> {
        self.orders.iter().flatten()
    }

    /// Give `robot`, which has none, a task.
    pub(crate) fn begin(
        &mut self,
        robot: usize,
        route: ActiveRoute,
        order: OrderNotes,
        changes: &mut Changes,
    ) {
        self.routes[robot] = Some(route);
        self.orders[robot] = Some(order);
        self.waiting_seconds[robot] = 0.0;
        changes.route(robot);
    }

    /// End the task of `robot`, if it has one.
    pub(crate) fn end(&mut self, robot: usize, changes: &mut Changes) -> Option<Ended> {
        if !self.has(robot) {
            return None;
        }
        let route = self.routes[robot].take()?;
        let order = self.orders[robot].take()?;
        let waiting_seconds = std::mem::take(&mut self.waiting_seconds[robot]);
        changes.route(robot);
        Some(Ended {
            route,
            order,
            waiting_seconds,
        })
    }

    /// The seconds `robot` has stood still with its task so far.
    pub(crate) fn waiting(&self, robot: usize) -> f64 {
        self.waiting_seconds.get(robot).copied().unwrap_or(0.0)
    }

    /// Count `seconds` of standing still for the task of `robot`.
    pub(crate) fn wait(&mut self, robot: usize, seconds: f64) {
        if self.has(robot) {
            self.waiting_seconds[robot] += seconds;
        }
    }

    /// The waiting of the task of `robot` counts from now.
    pub(crate) fn restart_waiting(&mut self, robot: usize) {
        if let Some(seconds) = self.waiting_seconds.get_mut(robot) {
            *seconds = 0.0;
        }
    }

    /// The route of `robot` is released through plan node `through` (further, or
    /// less if a release is taken back).
    pub(crate) fn set_released(&mut self, robot: usize, through: usize, changes: &mut Changes) {
        if let Some(Some(route)) = self.routes.get_mut(robot)
            && route.released_through != through
        {
            route.released_through = through;
            changes.route(robot);
        }
    }

    /// Replace the plan of the route of `robot`; the one it had.
    pub(crate) fn set_plan(
        &mut self,
        robot: usize,
        plan: Plan,
        changes: &mut Changes,
    ) -> Option<Plan> {
        let route = self.routes.get_mut(robot)?.as_mut()?;
        changes.route(robot);
        Some(std::mem::replace(&mut route.route, plan))
    }

    /// The order of `robot` is being cancelled.
    pub(crate) fn cancel(&mut self, robot: usize, cancelling: Cancelling, changes: &mut Changes) {
        let route = self.routes.get_mut(robot).and_then(Option::as_mut);
        let order = self.orders.get_mut(robot).and_then(Option::as_mut);
        if let (Some(route), Some(order)) = (route, order) {
            route.cancelling = true;
            order.cancelling = Some(cancelling);
            changes.route(robot);
        }
    }

    /// The cancel of the order of `robot` is done: the task goes on with a new order.
    pub(crate) fn uncancel(&mut self, robot: usize, changes: &mut Changes) {
        let route = self.routes.get_mut(robot).and_then(Option::as_mut);
        let order = self.orders.get_mut(robot).and_then(Option::as_mut);
        if let (Some(route), Some(order)) = (route, order) {
            route.cancelling = false;
            order.cancelling = None;
            changes.route(robot);
        }
    }
}

impl Hash for Robots {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Robots {
            // (fixed by the setup)
            fixed: _,
            names: _,
            reports,
            tasks,
            sent,
        } = self;
        reports.hash(h);
        tasks.hash(h);
        sent.hash(h);
    }
}

impl Hash for Reports {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Reports {
            known,
            pace,
            // (follows from the reports)
            node: _,
            first,
        } = self;
        known.hash(h);
        pace.hash(h);
        first.hash(h);
    }
}

impl Hash for Pace {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Pace { heard, elapsed } = self;
        heard.hash(h);
        elapsed.to_bits().hash(h);
    }
}

impl Hash for Tasks {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Tasks {
            routes,
            waiting_seconds,
            orders,
        } = self;
        routes.hash(h);
        waiting_seconds.len().hash(h);
        for seconds in waiting_seconds {
            seconds.to_bits().hash(h);
        }
        orders.hash(h);
    }
}
