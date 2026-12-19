//! The server's control loop: it carries out the tasks a [dispatcher] gives out
//! and releases each route as far as the traffic rules in its slot
//! ([`TrafficPolicy`]) say.
//!
//! [dispatcher]: botsim_dispatcher
//!
//! It sees the robots only through their state reports and talks to them, the
//! doors and the lifts only with messages, like any real controller. The messages
//! are those of [`botsim_link`], which for robots have the meaning of VDA 5050. It
//! is given the site once ([`Config`]) and runs in cycles: each call of
//! [`Controller::step`] takes the time and what has arrived since the cycle before,
//! and gives back the messages to send. It reads no clock, and cycles may come at
//! any interval; see [`crate::cycle`], also for a robot that does not report and
//! for the start, before every robot has. In `botsim`'s simulations it runs once
//! per step, after the robots have moved.
//!
//! What the text below says of a robot and its state goes by the newest report of
//! it, and happens only in a cycle with a new one.
//!
//! **Refusals** show only in the state reports. The controller takes each order
//! and update as accepted when it sends it, and notes what to take back. A state
//! that does not show it yet and has an error naming the `orderId`, or a new
//! `ORIENTATION_UNREACHABLE` error for an edge sent (that error names no order),
//! says it was refused: a new order is given up at once; for an update the order
//! is cancelled, and the job is given up as soon as the robot has the cancel and
//! has stopped.
//!
//! - **Free robot**: no job assigned. Its place is the layout node nearest to
//!   its reported position (within [`NODE_TOLERANCE`]); a robot that is not on a
//!   node is not used.
//! - **Tasks**: which robot gets which job, and which one drives to a charger or
//!   a parking place, is decided by a [`Dispatcher`] (by default the baseline's:
//!   the oldest job first, to the nearest robot; see
//!   [`botsim_dispatcher::baseline`]).
//! - **Release**: when the robot reaches plan node `i`, the base is extended (an
//!   order update from the end of the base) as far as the traffic rules say, at
//!   most to the end of their window (by default node `i + 2`,
//!   [`RELEASE_WINDOW`](crate::order_builder::RELEASE_WINDOW)). The rules are
//!   asked every cycle.
//! - **Lifts** (S47): a route with a lift ride needs the lift; one robot uses a
//!   lift at a time, the controller calls, releases and sends the cabin (see
//!   [`crate::lifts`]).
//! - **Doors** (S51): a route with an edge through a door needs the door open;
//!   one robot uses a door at a time, the controller opens and releases it (see
//!   [`crate::doors`]).
//! - **Done**: the robot stands on the last node, nothing is driving, and all
//!   actions are finished.
//!
//! - **Re-routing** (S53): when the traffic rules ask for another way, the robot
//!   gets a new route around the nodes they name (an order update that changes
//!   the unreleased part), if there is one.
//!
//! Not yet: robots that fail. Whether robots can wait for each other for ever is
//! up to the traffic rules.
//!
//! **Parts:** this module and the steps of a cycle carry out the tasks (messages,
//! releases, re-planning, lifts, doors, what becomes of a robot's work). Who gets
//! which task is a [`Dispatcher`]. Who may go now (what is held, conflicts, the
//! wish for another way, zone answers) is a [`TrafficPolicy`] (brief
//! `traffic_policy_slot.md`), which the caller chooses when it makes the
//! controller.
//!
//! **State.** A robot is a small number, its place in [`Config::robots`], and what
//! is kept of the robots is in arrays indexed by it, split by use: fixed by the
//! setup (with the names in a side table), touched every cycle (the newest report,
//! the node it is on, the route), changed now and then (the notes on the order,
//! the messages sent). What robots of one type or the whole site share is kept
//! once. Lifts and doors have their own arrays in their desks.
//!
//! **A cycle** is a fixed row of steps, each naming what it reads and writes:
//! jobs, clock, reports; then, once every robot has reported: refusals, waiting
//! average, the rules' start, releases and arrivals, end of charging, the rules
//! after the releases, lifts and doors, idle robots, zone sets, zone answers,
//! dispatch; last why robots are held back, and the reservations. What a cycle
//! changed is listed in [`Changes`].

use std::hash::{Hash, Hasher};

use botsim_dispatcher::baseline::BaselineDispatcher;
use botsim_dispatcher::{ChargeBreak, ChargePolicy, Dispatcher, Purpose, TypeEnergy};
use botsim_link::message::Millis;
use botsim_model::checksum::Checksum;
use botsim_model::errors::ErrorType;
use botsim_model::job::Job;
use botsim_model::robot::RobotId;

use crate::changes::Changes;
use crate::checksum::History;
use crate::cycle::{Config, Inbox, Message, Outbox, robot_no};
use crate::doors::DoorDesk;
use crate::fleet::{Fixed, Outgoing, Reports, Robots, Tasks};
use crate::lifts::LiftDesk;
use crate::metrics::{Metrics, summarize};
use crate::pipeline::{self, Reads, Writes};
use crate::policy::{Fleet, PolicyRobot, Setup, TrafficPolicy};
use crate::site::{self, Site};
use crate::swerve_desk::SwerveDesk;

/// The time constant of the waiting average per node that the route cost uses
/// (route with load).
pub const WAIT_AVERAGE_SECONDS: f64 = 60.0;

/// How close (metres) a robot must be to a node to count as standing on it.
pub const NODE_TOLERANCE: f64 = 0.1;

/// A job the controller finished.
#[derive(Debug, Clone, PartialEq)]
pub struct Completed {
    pub job: Job,
    pub robot: RobotId,
    /// The controller's clock at the cycle that gave the robot the job.
    pub assigned: Millis,
    /// The clock at the cycle that saw it done.
    pub finished: Millis,
    /// Time the robot stood still with this job, not doing an action.
    pub waiting_seconds: f64,
}

impl Hash for Completed {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Completed {
            job,
            robot,
            assigned,
            finished,
            waiting_seconds,
        } = self;
        job.hash(h);
        robot.hash(h);
        assigned.hash(h);
        finished.hash(h);
        waiting_seconds.to_bits().hash(h);
    }
}

/// A job a robot refused (it stays out of the queue).
#[derive(Debug, Clone, PartialEq, Hash)]
pub struct Rejected {
    pub job: Job,
    pub robot: RobotId,
    pub reason: ErrorType,
}

/// What has become of the tasks, for reports.
#[derive(Debug, Default, Hash)]
pub(crate) struct Records {
    pub completed: History<Completed>,
    pub rejected: History<Rejected>,
    /// How many times a route was changed because the way was held (S53).
    pub reroutes: usize,
}

/// The weights of the route cost; 0 (default) is off.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Weights {
    /// Metres of route cost added for every robot that holds an edge, or the node
    /// it ends at, when a route is planned; 0 is the plain shortest route.
    pub load: f64,
    /// Metres of route cost added per robot that has recently waited on the node an
    /// edge ends at (see `Controller::node_wait`).
    pub wait: f64,
    /// Seconds after which an order or update that the robot's states do not show is
    /// sent again; 0 (default) never.
    pub resend_after: f64,
}

impl Hash for Weights {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Weights {
            load,
            wait,
            resend_after,
        } = self;
        load.to_bits().hash(h);
        wait.to_bits().hash(h);
        // (only when set, so that a run without it has the checksum it had before)
        if *resend_after > 0.0 {
            resend_after.to_bits().hash(h);
        }
    }
}

/// The controller, with the traffic rules behind `P` (the caller's choice) and a
/// [`Dispatcher`] (by default the baseline's, [`BaselineDispatcher`]).
#[derive(Debug)]
pub struct Controller<P: TrafficPolicy> {
    /// The site and the robot types; fixed.
    site: Site,
    /// The robots, one array for each use.
    robots: Robots,
    /// Rides in the routes: who owns which lift (see [`crate::lifts`]).
    lifts: LiftDesk,
    /// Guarded edges in the routes: who owns which door (see [`crate::doors`]).
    doors: DoorDesk,
    /// The answers to the corridor requests (see [`crate::swerve_desk`]).
    swerves: SwerveDesk,
    /// For each node, how many robots stood waiting on it, as a moving average over
    /// [`WAIT_AVERAGE_SECONDS`] (1.0 = one robot waiting all the time).
    node_wait: Vec<f64>,
    /// Set by the caller, between cycles.
    weights: Weights,
    records: Records,
    /// What the last cycle changed.
    changes: Changes,
    /// The latest time a cycle was given (at the start [`Config::start`]).
    clock: Millis,
    /// Who may go now.
    policy: P,
    /// Which robot gets which task; it holds the jobs not yet given out.
    dispatcher: Box<dyn Dispatcher>,
}

impl<P: TrafficPolicy> Controller<P> {
    /// A controller for the fleet of `config` with the traffic rules of `policy`
    /// and the baseline's dispatcher.
    pub fn with_policy(config: &Config, policy: P) -> Controller<P> {
        Controller::with_dispatcher(config, policy, Box::new(BaselineDispatcher::new()))
    }

    /// A controller for the fleet of `config` with the traffic rules of `policy`
    /// and the tasks given out by `dispatcher` (which it starts).
    pub fn with_dispatcher(
        config: &Config,
        mut policy: P,
        mut dispatcher: Box<dyn Dispatcher>,
    ) -> Controller<P> {
        let graph = &config.graph;
        let mut lifts = LiftDesk::new(graph, &config.lifts);
        let (site, type_of) = Site::new(config, lifts.shared_route_rides());
        let fixed: Vec<Fixed> = type_of
            .into_iter()
            .enumerate()
            .map(|(i, type_idx)| Fixed {
                no: robot_no(i),
                type_idx,
            })
            .collect();
        let names: Vec<RobotId> = config.robots.iter().map(|r| r.id.clone()).collect();
        let type_names: Vec<String> = site
            .type_names
            .iter()
            .map(|t| format!("{}/{}", t.manufacturer, t.series))
            .collect();
        // (the body outline of each robot is only the policy's)
        let policy_robots: Vec<PolicyRobot> = fixed
            .iter()
            .zip(&config.robots)
            .map(|(robot, given)| PolicyRobot {
                id: given.id.clone(),
                series: site.type_names[robot.type_idx].series.clone(),
                type_idx: robot.type_idx,
                shape: given.shape,
                omnidirectional: site.types[robot.type_idx].omnidirectional,
            })
            .collect();
        policy.start(&Setup {
            graph,
            types: &type_names,
            robots: &policy_robots,
            zones: site::zones_of(config),
        });
        lifts.keep_clear(graph, |node, edge| policy.in_the_way(node, edge));
        let robots = fixed.len();
        dispatcher.start(graph, robots);
        Controller {
            node_wait: vec![0.0; graph.nodes.len()],
            site,
            robots: Robots {
                fixed,
                names,
                reports: Reports::new(robots),
                tasks: Tasks::new(robots),
                sent: vec![Outgoing::default(); robots],
            },
            lifts,
            doors: DoorDesk::new(&config.doors),
            swerves: SwerveDesk::default(),
            weights: Weights::default(),
            records: Records::default(),
            changes: Changes::default(),
            clock: config.start,
            policy,
            dispatcher,
        }
    }

    /// The robots, in the order of their numbers.
    pub fn robots(&self) -> impl Iterator<Item = &RobotId> {
        self.robots.names.iter()
    }

    /// What the last cycle changed (see [`crate::changes`]).
    pub fn changes(&self) -> &Changes {
        &self.changes
    }

    /// The parking places of the layout (U13): the interaction nodes of the stations
    /// of type `parking`. With none, idle robots stay where they are.
    pub fn parking_places(&self) -> usize {
        self.dispatcher.counts().parking_places
    }

    /// Trips to a parking place started so far.
    pub fn park_trips(&self) -> usize {
        self.dispatcher.counts().park_trips
    }

    /// How often a robot without a job found no free parking place (or none it can
    /// reach) and stayed where it was; counted once until it gets a route again.
    pub fn no_free_parking(&self) -> usize {
        self.dispatcher.counts().no_free_parking
    }

    /// Trips from a keep-clear area to a waiting place started so far (W1).
    pub fn keep_clear_trips(&self) -> usize {
        self.dispatcher.counts().keep_clear_trips
    }

    /// How often a robot in a keep-clear area found no free waiting place (or none it
    /// can reach) and stayed where it was; counted once until it gets a task again (W1).
    pub fn no_free_waiting(&self) -> usize {
        self.dispatcher.counts().no_free_waiting
    }

    /// Send robots to chargers (charging brief, step 2): a free robot whose reported
    /// charge is below `policy.low` drives to the nearest charger that is free (no
    /// robot on it, none on its way there), and the controller sends `startCharging`
    /// when it has arrived. Chargers are the stations of type `charger` (any case) of
    /// the layout. Returns the number of charger nodes (0: nothing will happen).
    pub fn set_charging(&mut self, policy: ChargePolicy) -> usize {
        self.dispatcher.set_charging(policy)
    }

    /// A daily charging break: in its hours a free robot below its limit goes to a free
    /// charger, waiting jobs or not. Works only with chargers (see
    /// [`Controller::set_charging`]).
    pub fn set_charge_break(&mut self, charge_break: ChargeBreak) {
        self.dispatcher.set_charge_break(charge_break);
    }

    /// The energy rule (I1b): the battery of each robot type, by manufacturer and series
    /// name, and the reserve in percent. A type that is not named keeps the old rules.
    /// Works only with chargers (see [`Controller::set_charging`]).
    pub fn set_energy(&mut self, reserve: f64, types: &[(String, String, TypeEnergy)]) {
        let by_type: Vec<Option<TypeEnergy>> = self
            .site
            .type_names
            .iter()
            .map(|t| {
                types
                    .iter()
                    .find(|(m, s, _)| *m == t.manufacturer && *s == t.series)
                    .map(|(_, _, e)| *e)
            })
            .collect();
        self.dispatcher.set_energy(reserve, by_type);
    }

    /// Several totes per trip: how many each robot type carries, by manufacturer and
    /// series name (a type that is not named carries one), and how many of the oldest
    /// waiting jobs a trip is made of at most (`None`: all).
    pub fn set_trays(&mut self, window: Option<usize>, types: &[(String, String, usize)]) {
        let by_type: Vec<usize> = self
            .site
            .type_names
            .iter()
            .map(|t| {
                types
                    .iter()
                    .find(|(m, s, _)| *m == t.manufacturer && *s == t.series)
                    .map_or(1, |(_, _, trays)| *trays)
            })
            .collect();
        self.dispatcher.set_trays(by_type, window);
    }

    /// Trips to a charger started so far.
    pub fn charge_trips(&self) -> usize {
        self.dispatcher.counts().charge_trips
    }

    /// Trips to a charger started because a robot's charge did not cover its job (I1b).
    pub fn energy_charge_trips(&self) -> usize {
        self.dispatcher.counts().energy_charge_trips
    }

    /// Jobs given after the fallback of the energy rule, to a robot whose charge did not
    /// cover them (I1b).
    pub fn energy_fallback_jobs(&self) -> usize {
        self.dispatcher.counts().energy_fallback_jobs
    }

    /// Simulated seconds free robots below the low limit have waited for a charger
    /// (all robots together; robots that are busy with a job are not counted).
    pub fn charge_wait_seconds(&self) -> f64 {
        self.dispatcher.counts().charge_wait_seconds
    }

    /// Route with load, second part: every edge also costs `weight` metres for each
    /// robot that has recently waited on the node it ends at (a moving average over
    /// [`WAIT_AVERAGE_SECONDS`]), so that routes avoid places where robots keep
    /// waiting, also far ahead of a robot. 0 turns it off; a negative or non-finite
    /// weight is taken as 0.
    pub fn set_wait_weight(&mut self, weight: f64) {
        self.weights.wait = if weight.is_finite() && weight > 0.0 {
            weight
        } else {
            0.0
        };
    }

    /// Send an order or update again when the robot's states have not shown it
    /// `seconds` after it was sent (it may have been lost on the way). 0 turns it
    /// off; a negative or non-finite value is taken as 0.
    pub fn set_resend_after(&mut self, seconds: f64) {
        self.weights.resend_after = if seconds.is_finite() && seconds > 0.0 {
            seconds
        } else {
            0.0
        };
    }

    /// Route with load: when a route is planned (at the start of a job and after a
    /// wait timeout), every edge costs its length plus `weight` metres for each
    /// other robot that holds the edge and for each that holds the node it ends at,
    /// so that an equally long empty lane is preferred to a busy one. 0 turns it
    /// off. A negative or non-finite weight is taken as 0.
    pub fn set_load_weight(&mut self, weight: f64) {
        self.weights.load = if weight.is_finite() && weight > 0.0 {
            weight
        } else {
            0.0
        };
    }

    /// How many times a robot's route was changed because the policy asked for it
    /// (the baseline: another robot held the way for too long).
    pub fn reroutes(&self) -> usize {
        self.records.reroutes
    }

    /// The traffic policy.
    pub fn policy(&self) -> &P {
        &self.policy
    }

    /// The traffic policy, e.g. to give it the conflict lists
    /// ([`TrafficPolicy::conflicts`]).
    pub fn policy_mut(&mut self) -> &mut P {
        &mut self.policy
    }

    /// Throughput and waiting of the jobs done so far (see
    /// [`crate::metrics`]); `elapsed_seconds` is the simulated time.
    pub fn metrics(&self, elapsed_seconds: f64) -> Metrics {
        let waits: Vec<f64> = self.completed().iter().map(|c| c.waiting_seconds).collect();
        summarize(&waits, elapsed_seconds)
    }

    /// Jobs not yet assigned, oldest first.
    pub fn pending(&self) -> impl Iterator<Item = &Job> {
        self.dispatcher.pending()
    }

    pub fn completed(&self) -> &[Completed] {
        self.records.completed.entries()
    }

    pub fn rejected(&self) -> &[Rejected] {
        self.records.rejected.entries()
    }

    /// The checksum of everything the controller keeps that can change, the
    /// dispatcher's and the traffic rules' parts included (see
    /// [`crate::checksum`]). It is computed at each call.
    pub fn state_checksum(&self) -> u64 {
        let Controller {
            // (fixed by the setup)
            site: _,
            robots,
            lifts,
            doors,
            swerves,
            node_wait,
            weights,
            records,
            changes,
            clock,
            policy,
            dispatcher,
        } = self;
        let mut sum = Checksum::new();
        clock.hash(&mut sum);
        robots.hash(&mut sum);
        records.hash(&mut sum);
        weights.hash(&mut sum);
        node_wait.len().hash(&mut sum);
        for waiting in node_wait {
            waiting.to_bits().hash(&mut sum);
        }
        lifts.hash_state(&mut sum);
        doors.hash_state(&mut sum);
        swerves.hash_state(&mut sum);
        changes.hash(&mut sum);
        dispatcher.checksum(&mut sum);
        policy.checksum(&mut sum);
        sum.finish()
    }

    /// The jobs robots are working on and not yet done, each with the clock at the
    /// cycle that gave it to the robot.
    pub fn in_progress(&self) -> impl Iterator<Item = (Job, Millis)> + '_ {
        self.robots
            .tasks
            .orders()
            .filter(|order| order.purpose == Purpose::Job)
            .flat_map(|order| {
                let assigned = order.assigned;
                order
                    .unfinished()
                    .into_iter()
                    .map(move |job| (job, assigned))
            })
    }

    /// Number of jobs the robots are working on (a trip to a charger counts as one,
    /// a trip to a parking place as none; a trip with several totes as the jobs not
    /// yet done).
    pub fn busy(&self) -> usize {
        self.robots
            .tasks
            .orders()
            .filter(|order| order.purpose != Purpose::Park)
            .map(|order| order.totes.as_ref().map_or(1, Vec::len))
            .sum()
    }

    /// One control cycle at the time `now`, with what has arrived since the one
    /// before: take the new jobs and reports, move the release windows on, finish
    /// jobs, and assign waiting jobs. Before every robot has reported, only the
    /// jobs and reports are taken (see [`crate::cycle`]).
    pub fn step(&mut self, now: Millis, inbox: Inbox) -> Outbox {
        let Inbox {
            robots: reports,
            lifts: lift_states,
            jobs,
            watched,
        } = inbox;
        self.changes.routes.clear();
        pipeline::take_jobs(jobs, self.dispatcher.as_mut()); // 1
        let elapsed = pipeline::advance_clock(now, &mut self.clock); // 2
        pipeline::take_reports(
            reports,
            elapsed,
            self.clock,
            &self.site,
            &self.robots.fixed,
            &mut self.robots.reports,
            &mut self.changes,
        ); // 3
        if !self.robots.reports.first.is_empty() {
            return Outbox {
                messages: Vec::new(),
                held_back: vec![None; self.robots.fixed.len()],
                reservations: pipeline::reservations(watched, &self.policy), // 16
            };
        }
        let messages = self.carry_out(&lift_states, now, elapsed);
        let out = Outbox {
            messages,
            // why each robot is held back, and by whom (who waits for whom:
            // deadlocks)
            held_back: pipeline::held_back(
                &self.robots.reports,
                &self.robots.tasks,
                &self.lifts,
                &self.doors,
                &self.policy,
            ), // 15
            reservations: pipeline::reservations(watched, &self.policy), // 16
        };
        self.changes.finish();
        out
    }

    /// Steps 4 to 14, of a fleet whose every robot has reported: the messages,
    /// which carry the time `now`.
    fn carry_out(
        &mut self,
        lift_states: &[botsim_link::device::FromLift],
        now: Millis,
        elapsed: f64,
    ) -> Vec<Message> {
        let mut out = Vec::new();

        let (reads, mut writes, dispatcher) = self.parts(now, &mut out);
        pipeline::learn_refusals(reads, &mut writes, dispatcher); // 4

        pipeline::average_waiting(
            elapsed,
            self.weights.wait,
            &self.robots.reports,
            self.robots.tasks.routes(),
            &mut self.node_wait,
        ); // 5

        let fleet = Fleet {
            now: self.clock,
            elapsed,
            robots: &self.robots.reports.known,
            routes: self.robots.tasks.routes(),
        };
        pipeline::rules_cycle_start(&fleet, &mut self.policy); // 6

        let (reads, mut writes, dispatcher) = self.parts(now, &mut out);
        let closed = pipeline::closed_now(reads, &writes, dispatcher);
        pipeline::carry_on(reads, &mut writes, dispatcher, &closed); // 7

        pipeline::stop_charging(
            now,
            &self.robots.reports,
            &self.robots.fixed,
            self.dispatcher.as_mut(),
            &mut self.robots.sent,
            &mut out,
        ); // 8

        let fleet = Fleet {
            now: self.clock,
            elapsed,
            robots: &self.robots.reports.known,
            routes: self.robots.tasks.routes(),
        };
        pipeline::rules_after_releases(&fleet, &mut self.policy); // 9

        pipeline::devices(
            now,
            lift_states,
            &self.robots.reports,
            &self.robots.tasks,
            &mut self.lifts,
            &mut self.doors,
            &mut out,
        ); // 10

        pipeline::idle(
            &self.robots.reports,
            self.robots.tasks.routes(),
            &mut self.policy,
        ); // 11

        pipeline::zone_sets(
            now,
            &self.site,
            &self.robots.fixed,
            &self.robots.reports,
            &mut self.robots.sent,
            &mut out,
        ); // 12

        let corridor = self.swerves.answers(
            &self.site.graph,
            &self.robots.reports,
            &self.robots.tasks,
            &mut self.policy,
        ); // 13
        let fleet = Fleet {
            now: self.clock,
            elapsed,
            robots: &self.robots.reports.known,
            routes: self.robots.tasks.routes(),
        };
        pipeline::zone_answers(
            &fleet,
            now,
            &self.robots.fixed,
            &mut self.policy,
            corridor,
            &mut self.robots.sent,
            &mut out,
        ); // 13

        let (reads, writes, dispatcher) = self.parts(now, &mut out);
        pipeline::dispatch(elapsed, reads, writes, dispatcher); // 14
        out
    }

    /// What the steps that carry out work read and write, and the dispatcher, for
    /// the cycle at `time` whose messages go to `out`.
    fn parts<'a>(
        &'a mut self,
        time: Millis,
        out: &'a mut Vec<Message>,
    ) -> (Reads<'a>, Writes<'a, P>, &'a mut dyn Dispatcher) {
        let reads = Reads {
            site: &self.site,
            fixed: &self.robots.fixed,
            names: &self.robots.names,
            reports: &self.robots.reports,
            weights: self.weights,
            node_wait: &self.node_wait,
            clock: self.clock,
            time,
        };
        let writes = Writes {
            policy: &mut self.policy,
            lifts: &mut self.lifts,
            doors: &mut self.doors,
            tasks: &mut self.robots.tasks,
            sent: &mut self.robots.sent,
            records: &mut self.records,
            changes: &mut self.changes,
            out,
        };
        (reads, writes, self.dispatcher.as_mut())
    }
}
