//! The simulated world: one layout, a clock with a fixed time step, many robots,
//! and the lifts and doors of the site. This is the "plain struct" version (no
//! ECS). It talks in the messages of [`botsim_link`] (VDA 5050 meaning):
//!
//! - **To robots** [`World::send`]: orders, instant actions, responses and zone
//!   sets. [`World::send_unread`] is for what whoever reads a robot's messages
//!   could not read.
//! - **From robots** [`World::reports`]: a state report of every robot; call it
//!   once in every step (with a message delay the reports on their way move on
//!   when they are asked for). [`World::report`] gives one robot's.
//! - **Doors and lifts**: [`World::command_door`], [`World::command_lift`],
//!   [`World::door_reports`], [`World::lift_reports`].
//! - **Time** is a tick counter times a fixed step `dt` (never wall-clock time),
//!   so a run is repeatable. The times of the messages are the simulated time plus
//!   a start date given by the caller.
//! - **Addressing**: robot `i` of the world, in the order they were added, is the
//!   robot number `(i, 0)` ([`World::robot_no`]); door `i` is `DoorNo(i)` and lift
//!   `i` is `LiftNo(i)`. A robot's identity is `(manufacturer, serialNumber)`, as
//!   in the VDA 5050 topics.
//! - **One step** moves every robot, in the order they were added (deterministic).
//!   Messages are applied when sent, i.e. between steps, or with a message delay
//!   ([`World::set_message_delay`]) that many steps later.
//! - Each robot numbers its state reports (as `headerId` does), each door and lift
//!   its own.
//!
//! A message that names what is not there, whatever its numbers, is an error or is
//! refused by the robot, never a panic.
//!
//! Not yet: state publishing rules (`minimumStateInterval`).

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::fmt;
use std::sync::Arc;

use aabb::prelude::AABB;
use togo::prelude::{circle_bounding_rect, orect_bounding_rect};

use vda5050::factsheet::Factsheet;

use crate::actions::{ActionTimes, ShelfLift};
use crate::deadlock::{DEFAULT_TIMEOUT_SECONDS, DeadlockDetector, StandstillCounter};
use crate::disturbances::{DisturbanceError, StopGenerator, StopSpec, check_duration_variation};
use crate::door::{Door, DoorError, DoorSpec, DoorStatus};
use crate::drive::Phase;
use crate::drive::{DriveError, Glance, Pose};
use crate::lift::{DoorState, Lift, LiftError, LiftSpec, LiftStatus};
use crate::observer::{Blocking, Observer, RobotSnapshot, RobotStatus, Snapshot};
use crate::obstacle::{Obstacle, ObstacleReport, ObstacleSpec, ObstacleStatus};
use crate::robot::{Reception, Robot, START_NODE_TOLERANCE, Unread};
use crate::swerve_requests::Things;
use crate::waiting::{Place, Wait, WaitTotal};
use crate::zone_requests::ZoneRequestTiming;
use botsim_crowd::{Crowd, MAX_PER_HOUR, PeopleReport, RobotSeen, WalkError, WalkSpec};
use botsim_link::device::{
    DeviceHeader, DoorCommand, DoorNo, DoorPhase, FromDoor, FromLift, LiftCommand, LiftNo, ToDoor,
    ToLift,
};
use botsim_link::message::{FromRobot, Header, Millis, ToRobot, ToRobotBody};
use botsim_link::state::ZoneRequest;
use botsim_link::zone_set::ZoneSet;
use botsim_model::area::Area;
use botsim_model::collision::{Body, gap, overlap, place};
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_model::protocol::PROTOCOL_VERSION;
use botsim_model::random::Rng;
use botsim_model::reservation::Reservation;
use botsim_model::robot::{RobotId, RobotNo};
use botsim_model::safety::Field;
use botsim_model::spec::RobotSpec;
use botsim_model::swerve::Object;
use botsim_model::time::iso8601;
use botsim_model::waiting::{HeldBack, WaitReason, stands_waiting};

/// A robot that the protective field stops again within this time after it last held
/// it is still in the same safety stop (see [`World::safety_stops`]).
pub const SAFETY_STOP_GAP_SECONDS: f64 = 1.0;

/// What the batteries of a run show (see [`World::battery_report`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryReport {
    /// Robots with a battery model.
    pub robots: usize,
    /// Robots whose battery was empty at some time.
    pub ran_empty: usize,
    /// Robots standing empty now.
    pub empty_now: usize,
    /// Simulated seconds all robots together spent charging.
    pub charging_seconds: f64,
}

/// What one lift that people ride did for them (see [`World::people_lift_report`]).
#[derive(Debug, Clone, PartialEq)]
pub struct PeopleLiftReport {
    /// The lift's id.
    pub lift: String,
    /// People who got out at the floor they went to.
    pub rides: usize,
    /// People who were let in.
    pub boarded: usize,
    /// Seconds those had waited, from coming near the lift to being let in,
    /// added up, and the longest.
    pub waited_seconds: f64,
    pub longest_wait_seconds: f64,
    /// Times a door closed with somebody still waiting on that floor.
    pub left_behind: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub enum WorldError {
    DuplicateRobot(RobotId),
    UnknownRobot(RobotId),
    /// No robot with this number.
    UnknownRobotNo(RobotNo),
    /// No door with this number.
    UnknownDoorNo(DoorNo),
    /// No lift with this number.
    UnknownLiftNo(LiftNo),
    /// The robot cannot be placed on its start node.
    Start(DriveError),
    /// The time step must be a positive, finite number of seconds.
    BadTimeStep,
    /// Wrong disturbance settings.
    Disturbance(DisturbanceError),
    /// The observer interval must be a positive, finite number of seconds.
    BadObserverInterval(f64),
    /// The charger power must be a positive, finite number of watts.
    BadChargerPower(f64),
    /// A breakdown with a wrong time (see [`World::add_breakdown`]).
    BadBreakdown {
        at: f64,
        repair_after: Option<f64>,
    },
    /// An obstacle with a wrong number (see [`World::add_obstacle`]).
    BadObstacle(String),
    /// Two obstacles with one id.
    DuplicateObstacle(String),
    /// A walk with a wrong number or line (see [`World::add_walk`]).
    BadWalk(String),
    /// Two walks with one id.
    DuplicateWalk(String),
    /// A walk with no way round the walls (see [`World::add_wall`]).
    NoWayForWalk(String),
    /// People were to ride a lift that has stops for robots.
    SharedLift(String),
    /// A lift for people needs at least one place, and is set up once.
    BadLiftPlaces(String),
    /// A walk names a lift it cannot ride.
    BadRide {
        walk: String,
        lift: String,
    },
    /// A lift is wrong, or a call to it.
    Lift(LiftError),
    DuplicateLift(String),
    UnknownLift(String),
    /// A door name the lift does not have.
    UnknownDoor(String),
    /// A map id that the layout does not have (a lift floor, a lift call).
    UnknownMap(String),
    /// A door is wrong.
    Door(DoorError),
    DuplicateDoor(String),
    /// No door with this id (not to be mixed up with a door of a lift).
    NoSuchDoor(String),
    /// A door edge is not an edge of the layout, or another door guards it
    /// already.
    BadDoorEdge(String),
}

impl fmt::Display for WorldError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            WorldError::DuplicateRobot(id) => {
                write!(
                    f,
                    "robot {}/{} exists already",
                    id.manufacturer, id.serial_number
                )
            }
            WorldError::UnknownRobot(id) => {
                write!(f, "no robot {}/{}", id.manufacturer, id.serial_number)
            }
            WorldError::UnknownRobotNo(no) => write!(
                f,
                "no robot number {} (generation {})",
                no.slot(),
                no.generation()
            ),
            WorldError::UnknownDoorNo(no) => write!(f, "no door number {}", no.0),
            WorldError::UnknownLiftNo(no) => write!(f, "no lift number {}", no.0),
            WorldError::Start(e) => write!(f, "cannot place the robot: {e}"),
            WorldError::BadTimeStep => write!(f, "the time step must be positive and finite"),
            WorldError::Disturbance(e) => write!(f, "{e}"),
            WorldError::Lift(e) => write!(f, "lift: {e}"),
            WorldError::DuplicateLift(id) => write!(f, "lift \"{id}\" exists already"),
            WorldError::UnknownLift(id) => write!(f, "no lift \"{id}\""),
            WorldError::UnknownDoor(id) => write!(f, "the lift has no door \"{id}\""),
            WorldError::UnknownMap(id) => write!(f, "the layout has no map \"{id}\""),
            WorldError::Door(e) => write!(f, "door: {e}"),
            WorldError::DuplicateDoor(id) => write!(f, "door \"{id}\" exists already"),
            WorldError::NoSuchDoor(id) => write!(f, "no door \"{id}\""),
            WorldError::BadDoorEdge(id) => write!(
                f,
                "edge \"{id}\" is not in the layout, or another door guards it already"
            ),
            WorldError::BadObserverInterval(v) => {
                write!(
                    f,
                    "the observer interval must be positive and finite, got {v}"
                )
            }
            WorldError::BadChargerPower(v) => {
                write!(f, "the charger power must be positive and finite, got {v}")
            }
            WorldError::BadObstacle(id) => write!(
                f,
                "obstacle \"{id}\" needs finite `x` and `y`, a `diameter` above 0, a time `from` \
                 of 0 or more and, if given, an `until` after `from` (seconds)"
            ),
            WorldError::DuplicateObstacle(id) => write!(f, "obstacle \"{id}\" exists already"),
            WorldError::BadWalk(id) => write!(
                f,
                "walk \"{id}\" needs at least two finite `points`, no two in a row the same, a \
                 `per_hour` above 0 and at most {MAX_PER_HOUR}, a `speed` and a `diameter` above \
                 0, a `stand` of 0 or more (seconds) and a `width` of at least the `diameter`; \
                 the `points` of its `ride` as its own"
            ),
            WorldError::SharedLift(id) => write!(
                f,
                "lift \"{id}\" has `stops` for robots: people and robots do not share a lift"
            ),
            WorldError::BadLiftPlaces(id) => write!(
                f,
                "lift \"{id}\": `people` needs to be at least 1, set once"
            ),
            WorldError::BadRide { walk, lift } => write!(
                f,
                "walk \"{walk}\" cannot ride \"{lift}\": it needs to be a lift for people (a \
                 `[[lift]]` with `people`) that stops at the walk's `map` and at the `map` of \
                 its `ride`, two different floors"
            ),
            WorldError::DuplicateWalk(id) => write!(f, "walk \"{id}\" exists already"),
            WorldError::NoWayForWalk(id) => write!(
                f,
                "walk \"{id}\" finds no way round the walls of the `[site]` `geometry` \
                 between its `points`, or those of its `ride`"
            ),
            WorldError::BadBreakdown { at, repair_after } => write!(
                f,
                "a breakdown needs a time `at` of 0 or more and, if given, a `repair_after` above 0 \
                 (seconds, finite), got {at} and {repair_after:?}"
            ),
        }
    }
}

impl std::error::Error for WorldError {}

#[derive(Debug)]
struct Entry {
    id: RobotId,
    robot: Robot,
    /// Sequence number of the next state report.
    next_header_id: u32,
    /// Random stops of this robot, if disturbances are on.
    stops: Option<StopGenerator>,
    /// The state reports asked for, with the tick they were made at (only with a
    /// message delay, S58).
    seen: VecDeque<(u64, FromRobot)>,
    /// The last step in which the protective field stopped the robot.
    obstructed_tick: Option<u64>,
    /// The last step in which an obstacle stopped the robot.
    obstacle_tick: Option<u64>,
    /// The last step in which a person stopped the robot.
    person_tick: Option<u64>,
}

/// What is on its way to a robot (S58).
#[derive(Debug)]
enum Delivery {
    Message(ToRobotBody),
    Unread(Unread),
}

/// One breakdown of the scenario: robot index, the step it starts, and the step it
/// is repaired (if it is).
#[derive(Debug, Clone, Copy)]
struct Breakdown {
    robot: usize,
    at_tick: u64,
    repair_tick: Option<u64>,
}

#[derive(Debug)]
pub struct World {
    /// The power (W) of the chargers, and the nodes where they are ([`World::set_chargers`]).
    charger_power_w: Option<f64>,
    charger_nodes: Vec<NodeIdx>,
    /// Messages to the robots that are on their way: (tick they arrive, index of
    /// the robot, message).
    inbox: VecDeque<(u64, usize, Delivery)>,
    /// How many steps a message takes, each way (S58); 0 = none.
    message_delay: u64,
    /// The breakdowns of the scenario ([`World::add_breakdown`]).
    breakdowns: Vec<Breakdown>,
    /// Seed and spec of the random stops; robots added later get them too.
    stops: Option<(u64, StopSpec)>,
    /// How many random stops started so far.
    stops_started: usize,
    /// Safety stops counted so far ([`World::safety_stops`]).
    safety_stops: usize,
    /// The things on the floors that are not robots ([`World::add_obstacle`]).
    obstacles: Vec<Obstacle>,
    /// The walks of the people ([`World::add_walk`]).
    crowd: Crowd,
    /// The lifts people ride, as positions in `lifts`, in the order the crowd
    /// numbers them.
    people_lifts: Vec<usize>,
    /// What people and robots did to each other ([`World::people_report`]).
    people_stops: usize,
    people_stop_ticks: u64,
    contacts_by_robot: usize,
    contacts_by_person: usize,
    /// (robot, walk, number of the person) that overlap now.
    people_touching: HashSet<(usize, usize, u64)>,
    /// What the obstacles did so far ([`World::obstacle_report`]).
    obstacle_stops: usize,
    obstacle_stop_ticks: u64,
    obstacle_contacts: usize,
    /// (robot, obstacle) that overlap now.
    obstacle_touching: HashSet<(usize, usize)>,
    /// Seed and variation of the random action durations; robots added later get them too.
    duration_variation: Option<(u64, f64)>,
    graph: Graph,
    dt: f64,
    tick: u64,
    /// Date of tick 0, milliseconds since 1970-01-01T00:00:00Z.
    start_unix_ms: i64,
    robots: Vec<Entry>,
    collisions: Vec<Collision>,
    /// Robot index pairs that overlapped after the last step.
    touching: HashSet<(usize, usize)>,
    deadlocks: DeadlockDetector,
    /// Standstills of robots, counted apart from deadlocks (I2).
    standstills: StandstillCounter,
    /// Who waited, why and for whom after the last step.
    waits: Vec<Option<Wait>>,
    /// Steps waited so far, by (waiter, blocker, reason, place).
    wait_ticks: BTreeMap<(usize, Option<usize>, WaitReason, Place), u64>,
    /// For a robot stopped by its protective field after the last step: the robot
    /// in the field (the nearest if there are several).
    field_blocker: Vec<Option<usize>>,
    /// For each robot, why the controller holds it back and who causes it; `None`
    /// until a controller publishes.
    held_back: Option<Vec<Option<HeldBack>>>,
    /// What the controller has published for the observer.
    reservations: Vec<Reservation>,
    observer: Option<Box<dyn Observer>>,
    /// The observer gets a snapshot every this many steps.
    observer_every: u64,
    /// The site's zone sets, at most one per map.
    zones: Vec<Arc<ZoneSet>>,
    /// The areas that routes avoid for trips that do not need them (A1, see
    /// [`World::set_route_areas`]); the controller reads them, the robots do not.
    route_areas: Vec<Area>,
    /// Lifts: peripherals with their own command port.
    lifts: Vec<Lift>,
    /// The layout edges that are lift rides (between two stops of one lift).
    rides: Arc<HashSet<EdgeIdx>>,
    /// Doors: peripherals with their own command port (S50).
    doors: Vec<Door>,
    /// The door that guards an edge → index into `doors`.
    door_of_edge: HashMap<EdgeIdx, usize>,
    /// What the robots read of the doors, stored once and shared with them: the
    /// passage width by edge, all edges with a door, and those of them whose door
    /// is not fully open.
    door_widths: Arc<HashMap<EdgeIdx, f64>>,
    door_edges: Arc<HashSet<EdgeIdx>>,
    closed_door_edges: Arc<HashSet<EdgeIdx>>,
    /// For each door and each lift, the sequence number of its next report.
    door_seqs: Vec<u32>,
    lift_seqs: Vec<u32>,
    /// Broad phase of the collision check (S52): rebuilt every step.
    broad: AABB,
    /// The robots brake when another robot is in their protective field (S54).
    safety_stop: bool,
    /// The robots drive through nodes where they can (S66).
    pass_through: bool,
    /// How fast robots drive round a thing, if the run says (m/s).
    drive_round_speed: Option<f64>,
    /// `zones` were given to the robots already enabled (`set_zones`), not only
    /// set for the site (`set_site_zones`, S62).
    zones_on_robots: bool,
}

/// A deadlock: robots waiting for each other in a cycle (see [`crate::deadlock`]).
#[derive(Debug, Clone, PartialEq)]
pub struct Deadlock {
    /// The robots in the cycle, in the order they were added.
    pub robots: Vec<RobotId>,
    pub first_seen_tick: u64,
    /// When it had lasted for the timeout and was reported.
    pub detected_tick: u64,
    /// `None` if it still lasts.
    pub ended_tick: Option<u64>,
}

/// Two robots started to overlap.
#[derive(Debug, Clone, PartialEq)]
pub struct Collision {
    /// The tick after whose movement the overlap was found.
    pub tick: u64,
    /// The pair, in the order the robots were added.
    pub a: RobotId,
    pub b: RobotId,
}

impl World {
    /// `dt`: the fixed time step in seconds (e.g. 0.05); `start_unix_ms`: the
    /// calendar time of tick 0, used only for message timestamps.
    pub fn new(graph: Graph, dt: f64, start_unix_ms: i64) -> Result<World, WorldError> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(WorldError::BadTimeStep);
        }
        Ok(World {
            graph,
            dt,
            tick: 0,
            start_unix_ms,
            robots: Vec::new(),
            collisions: Vec::new(),
            touching: HashSet::new(),
            deadlocks: DeadlockDetector::new(DEFAULT_TIMEOUT_SECONDS, dt),
            standstills: StandstillCounter::new(DEFAULT_TIMEOUT_SECONDS, dt),
            breakdowns: Vec::new(),
            stops: None,
            stops_started: 0,
            safety_stops: 0,
            obstacles: Vec::new(),
            crowd: Crowd::default(),
            people_lifts: Vec::new(),
            people_stops: 0,
            people_stop_ticks: 0,
            contacts_by_robot: 0,
            contacts_by_person: 0,
            people_touching: HashSet::new(),
            obstacle_stops: 0,
            obstacle_stop_ticks: 0,
            obstacle_contacts: 0,
            obstacle_touching: HashSet::new(),
            duration_variation: None,
            waits: Vec::new(),
            wait_ticks: BTreeMap::new(),
            field_blocker: Vec::new(),
            held_back: None,
            reservations: Vec::new(),
            observer: None,
            observer_every: 1,
            zones: Vec::new(),
            route_areas: Vec::new(),
            lifts: Vec::new(),
            rides: Arc::default(),
            doors: Vec::new(),
            door_of_edge: HashMap::new(),
            door_widths: Arc::default(),
            door_edges: Arc::default(),
            closed_door_edges: Arc::default(),
            door_seqs: Vec::new(),
            lift_seqs: Vec::new(),
            broad: AABB::new(),
            safety_stop: false,
            pass_through: false,
            drive_round_speed: None,
            charger_power_w: None,
            charger_nodes: Vec::new(),
            inbox: VecDeque::new(),
            message_delay: 0,
            zones_on_robots: false,
        })
    }

    /// Every message between the controller and the robots takes `steps` time
    /// steps, in each direction (S58): orders, instant actions, responses and
    /// zone sets arrive at the robot `steps` steps after they were sent, and the
    /// state reports the controller gets ([`World::reports`]) are `steps` steps
    /// old. 0 (the default) = instant. Set it before the run. The robot's answer
    /// to an order is not returned any more ([`Reception::InTransit`]); it shows
    /// in the state. Lift and door commands are not delayed.
    pub fn set_message_delay(&mut self, steps: u64) {
        self.message_delay = steps;
    }

    /// The message delay in steps.
    pub fn message_delay(&self) -> u64 {
        self.message_delay
    }

    /// Deliver the messages whose time has come, oldest first.
    fn deliver_due(&mut self) {
        while self
            .inbox
            .front()
            .is_some_and(|(due, _, _)| *due <= self.tick)
        {
            let Some((_, i, delivery)) = self.inbox.pop_front() else {
                break;
            };
            match delivery {
                Delivery::Message(body) => {
                    self.deliver(i, &body);
                }
                Delivery::Unread(unread) => self.deliver_unread(i, &unread),
            }
        }
    }

    /// Is the onboard safety stop on?
    pub fn safety_stop(&self) -> bool {
        self.safety_stop
    }

    /// Switch the onboard safety stop (S54, see [`botsim_model::safety`]) on or off for
    /// all robots. It is **off** by default in the world (the collision tests
    /// need robots that drive into each other); the scenario switches it on.
    pub fn set_safety_stop(&mut self, on: bool) {
        self.safety_stop = on;
        if !on {
            for e in &mut self.robots {
                e.robot.set_obstructed(false);
            }
        }
    }

    /// How long a cycle of waiting robots must last to be a deadlock (default
    /// 30 s). Call it before the run; it forgets deadlocks seen so far.
    pub fn set_deadlock_timeout(&mut self, seconds: f64) {
        self.deadlocks = DeadlockDetector::new(seconds, self.dt);
        self.standstills = StandstillCounter::new(seconds, self.dt);
    }

    /// How many standstills (a robot stood still for the timeout) were counted so far
    /// (I2); deadlocks are counted apart, see [`World::deadlocks`].
    pub fn standstill_count(&self) -> usize {
        self.standstills.count()
    }

    /// All deadlocks reported so far, oldest first.
    pub fn deadlocks(&self) -> Vec<Deadlock> {
        self.deadlocks
            .records()
            .iter()
            .map(|r| Deadlock {
                robots: r
                    .robots
                    .iter()
                    .map(|&i| self.robots[i].id.clone())
                    .collect(),
                first_seen_tick: r.first_seen_tick,
                detected_tick: r.detected_tick,
                ended_tick: r.ended_tick,
            })
            .collect()
    }

    pub fn graph(&self) -> &Graph {
        &self.graph
    }

    pub fn dt(&self) -> f64 {
        self.dt
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }

    /// Simulated seconds since the start.
    pub fn time(&self) -> f64 {
        self.tick as f64 * self.dt
    }

    /// The current simulated time in milliseconds since 1970.
    pub fn now_ms(&self) -> i64 {
        self.start_unix_ms + (self.time() * 1000.0).round() as i64
    }

    /// The current simulated time as an ISO 8601 UTC string with milliseconds.
    pub fn timestamp(&self) -> String {
        let ms = self.start_unix_ms + (self.time() * 1000.0).round() as i64;
        iso8601(ms)
    }

    /// The robot's `factsheet` (S61): setup data, in the form of the VDA 5050
    /// message. It is the factsheet the robot's spec was made from, as the robot
    /// states it: its own `manufacturer` and `serialNumber`, the protocol version
    /// of the world, and the time now. Not delayed by a message delay (a
    /// controller asks for it once, when it starts). The controller learns the
    /// robot's type from it (`manufacturer`, `typeSpecification.seriesName`).
    pub fn factsheet(&self, id: &RobotId) -> Result<Factsheet, WorldError> {
        let mut f = self.robots[self.find(id)?].robot.spec().factsheet.clone();
        f.header_id = 0;
        f.timestamp = self.timestamp();
        f.version = PROTOCOL_VERSION.to_string();
        f.manufacturer = id.manufacturer.clone();
        f.serial_number = id.serial_number.clone();
        Ok(f)
    }

    /// Put a new, idle robot on `start`, facing `heading`.
    pub fn add_robot(
        &mut self,
        id: RobotId,
        spec: RobotSpec,
        times: ActionTimes,
        start: NodeIdx,
        heading: f64,
    ) -> Result<(), WorldError> {
        if self.index(&id).is_some() {
            return Err(WorldError::DuplicateRobot(id));
        }
        // the layout must allow the robot's type on its start node (S55)
        let robot_type = self.graph.type_idx(&spec.manufacturer, &spec.series_name);
        if !self.graph.node_allows(start, robot_type) {
            return Err(WorldError::Start(DriveError::NotAllowedForType {
                what: format!(
                    "node '{}' (robot type {}/{})",
                    self.graph.nodes[start].id, spec.manufacturer, spec.series_name
                ),
            }));
        }
        let mut robot =
            Robot::new(&self.graph, spec, times, start, heading).map_err(WorldError::Start)?;
        robot.set_time(self.now_ms());
        robot.set_rides(self.rides.clone());
        robot.set_door_widths(self.door_widths.clone());
        robot.set_door_edges(self.door_edges.clone());
        robot.set_pass_through(self.pass_through);
        if let Some(speed) = self.drive_round_speed {
            robot.set_drive_round_speed(speed);
        }
        if self.zones_on_robots {
            for zones in &self.zones {
                robot.set_zones(zones, ZoneRequestTiming::default());
            }
        }
        if let Some((seed, variation)) = self.duration_variation {
            robot.set_duration_noise(
                Rng::stream(seed, &format!("durations-{}", self.robots.len())),
                variation,
            );
        }
        let stops = match self.stops {
            Some((seed, spec)) => Some(
                StopGenerator::new(seed, self.robots.len(), spec, self.dt)
                    .map_err(WorldError::Disturbance)?,
            ),
            None => None,
        };
        self.robots.push(Entry {
            id,
            robot,
            next_header_id: 0,
            stops,
            seen: VecDeque::new(),
            obstructed_tick: None,
            obstacle_tick: None,
            person_tick: None,
        });
        Ok(())
    }

    /// Put an obstacle on a floor (see [`crate::obstacle`]). It appears at its time
    /// `from`, or later if a robot is in the way, and is removed at `until`.
    pub fn add_obstacle(&mut self, spec: ObstacleSpec) -> Result<(), WorldError> {
        let good = spec.x.is_finite()
            && spec.y.is_finite()
            && spec.diameter.is_finite()
            && spec.diameter > 0.0
            && spec.from.is_finite()
            && spec.from >= 0.0
            && spec.until.is_none_or(|u| u.is_finite() && u > spec.from);
        if !good {
            return Err(WorldError::BadObstacle(spec.id));
        }
        if self.obstacles.iter().any(|o| o.status.id == spec.id) {
            return Err(WorldError::DuplicateObstacle(spec.id));
        }
        let Some(map) = self.graph.map_idx(&spec.map) else {
            return Err(WorldError::UnknownMap(spec.map));
        };
        let tick = |seconds: f64| (seconds / self.dt).round() as u64;
        self.obstacles.push(Obstacle {
            status: ObstacleStatus {
                id: spec.id,
                map,
                x: spec.x,
                y: spec.y,
                radius: spec.diameter / 2.0,
            },
            from_tick: tick(spec.from),
            until_tick: spec.until.map(tick),
            present: false,
        });
        Ok(())
    }

    /// Let people walk a route on a floor (see [`botsim_crowd`]). The first one
    /// arrives after a random gap from now; `seed` fixes the arrival times.
    pub fn add_walk(&mut self, seed: u64, spec: WalkSpec) -> Result<(), WorldError> {
        if self.crowd.has_walk(&spec.id) {
            return Err(WorldError::DuplicateWalk(spec.id));
        }
        let Some(map) = self.graph.map_idx(&spec.map) else {
            return Err(WorldError::UnknownMap(spec.map));
        };
        let now = self.tick as f64 * self.dt;
        self.crowd
            .add_walk(seed, &spec, map, now)
            .map_err(|e| match e {
                WalkError::Bad => WorldError::BadWalk(spec.id),
                WalkError::Duplicate => WorldError::DuplicateWalk(spec.id),
                WalkError::NoWay => WorldError::NoWayForWalk(spec.id),
            })
    }

    /// A piece of wall on the floor `map`: people do not step through it. Robots
    /// keep to the layout and do not see it. To be added before the walks.
    pub fn add_wall(
        &mut self,
        map: &str,
        from: (f64, f64),
        to: (f64, f64),
    ) -> Result<(), WorldError> {
        let Some(map) = self.graph.map_idx(map) else {
            return Err(WorldError::UnknownMap(map.to_string()));
        };
        self.crowd.add_wall(map, from, to);
        Ok(())
    }

    /// Make the lift `lift_id` one that people ride, with room for `places` of
    /// them. It must have no stops: people and robots do not share a lift. The
    /// world calls it and closes its door as the people want.
    pub fn set_lift_people(&mut self, lift_id: &str, places: u32) -> Result<(), WorldError> {
        let k = self.lift_index(lift_id)?;
        if !self.lifts[k].spec().stops.is_empty() {
            return Err(WorldError::SharedLift(lift_id.to_string()));
        }
        if places == 0 || self.people_lifts.contains(&k) {
            return Err(WorldError::BadLiftPlaces(lift_id.to_string()));
        }
        self.crowd.add_lift(places);
        self.people_lifts.push(k);
        Ok(())
    }

    /// Let the walk `id` go on by the lift `lift_id` to the floor `map` and walk
    /// `points` there (see [`botsim_crowd::Crowd::set_ride`]).
    pub fn add_ride(
        &mut self,
        id: &str,
        map: &str,
        points: &[(f64, f64)],
        lift_id: &str,
    ) -> Result<(), WorldError> {
        let Some(map) = self.graph.map_idx(map) else {
            return Err(WorldError::UnknownMap(map.to_string()));
        };
        let from = self.crowd.walk_map(id);
        let lift = self.people_lifts.iter().position(|&k| {
            let spec = self.lifts[k].spec();
            spec.id == lift_id
                && from.is_some_and(|m| m != map && spec.floors.contains(&m))
                && spec.floors.contains(&map)
        });
        let Some(lift) = lift else {
            return Err(WorldError::BadRide {
                walk: id.to_string(),
                lift: lift_id.to_string(),
            });
        };
        self.crowd
            .set_ride(id, map, points, lift)
            .map_err(|e| match e {
                WalkError::NoWay => WorldError::NoWayForWalk(id.to_string()),
                _ => WorldError::BadWalk(id.to_string()),
            })
    }

    /// What the obstacles did; `None` if the world has none.
    pub fn obstacle_report(&self) -> Option<ObstacleReport> {
        (!self.obstacles.is_empty()).then_some(ObstacleReport {
            stops: self.obstacle_stops,
            stopped_seconds: self.obstacle_stop_ticks as f64 * self.dt,
            contacts: self.obstacle_contacts,
        })
    }

    /// What people and robots did to each other; `None` if the world has no walk.
    pub fn people_report(&self) -> Option<PeopleReport> {
        let (waited, longest) = self.crowd.waited_ticks();
        let (for_people, longest_for_people) = self.crowd.waited_for_people_ticks();
        let (sat, stood, turned_back) = self.crowd.visits();
        (!self.crowd.is_empty()).then_some(PeopleReport {
            sat: sat as usize,
            stood: stood as usize,
            turned_back: turned_back as usize,
            stops: self.people_stops,
            stopped_seconds: self.people_stop_ticks as f64 * self.dt,
            contacts_by_robot: self.contacts_by_robot,
            contacts_by_person: self.contacts_by_person,
            waited_seconds: waited as f64 * self.dt,
            longest_wait_seconds: longest as f64 * self.dt,
            waited_for_people_seconds: for_people as f64 * self.dt,
            longest_wait_for_people_seconds: longest_for_people as f64 * self.dt,
            squeezes: self.crowd.squeezes() as usize,
        })
    }

    /// What each lift people ride did for them, in the order the lifts were
    /// made people's; empty if there is none.
    pub fn people_lift_report(&self) -> Vec<PeopleLiftReport> {
        self.people_lifts
            .iter()
            .enumerate()
            .map(|(lift, &k)| {
                let t = self.crowd.lift_tally(lift);
                PeopleLiftReport {
                    lift: self.lifts[k].spec().id.clone(),
                    rides: t.rides as usize,
                    boarded: t.boarded as usize,
                    waited_seconds: t.waited_seconds,
                    longest_wait_seconds: t.longest_wait_seconds,
                    left_behind: t.left_behind as usize,
                }
            })
            .collect()
    }

    /// Does robot `i` drive or turn? (A robot that brakes still drives; one that
    /// is stopped on its way does not.)
    fn drives_or_turns(&self, i: usize) -> bool {
        let robot = &self.robots[i].robot;
        robot.speed().abs() > 1e-9
            || (robot.turning_field(self.dt).is_some()
                && !robot.is_obstructed()
                && !robot.is_held()
                && !robot.is_paused())
    }

    /// The robots as people see them: those on a floor.
    fn near(&self) -> Vec<RobotSeen> {
        self.robots
            .iter()
            .enumerate()
            .filter(|(_, e)| !e.robot.is_riding())
            .map(|(i, e)| {
                let p = e.robot.pose();
                let moving = self.drives_or_turns(i);
                RobotSeen {
                    map: p.map,
                    x: p.x,
                    y: p.y,
                    body: place(e.robot.shape(), p.x, p.y, p.heading),
                    moving,
                    field: moving.then(|| self.reach(i)).flatten(),
                }
            })
            .collect()
    }

    /// Count the robots and people that run into each other. `bodies` are the
    /// robots' bodies of this step, with their floors.
    fn update_people_contacts(&mut self, bodies: &[Option<(usize, Body)>]) {
        let mut now = HashSet::new();
        for (i, b) in bodies.iter().enumerate() {
            if let Some((map, own)) = b {
                for (w, number) in self.crowd.touching(*map, own) {
                    now.insert((i, w, number));
                }
            }
        }
        for &(i, w, number) in &now {
            if !self.people_touching.contains(&(i, w, number)) {
                if self.drives_or_turns(i) {
                    self.contacts_by_robot += 1;
                } else {
                    self.contacts_by_person += 1;
                }
            }
        }
        self.people_touching = now;
    }

    /// Is there a person where the robot with `body` looks?
    fn sees_person(&self, looks: Option<&Field>, body: &Option<(usize, Body)>) -> bool {
        let Some((map, _)) = body else {
            return false;
        };
        if self.crowd.is_empty() {
            return false;
        }
        looks.is_some_and(|r| self.crowd.any_in_field(*map, r))
    }

    /// Where robot `i` looks: its protective field while it drives, the one around
    /// its body while it turns.
    fn reach(&self, i: usize) -> Option<Field> {
        let robot = &self.robots[i].robot;
        if let Some(field) = robot.protective_field(self.dt) {
            return Some(field);
        }
        robot.turning_field(self.dt).map(Field::from)
    }

    /// Let obstacles appear and go, and count the robots that run into them.
    /// `bodies` are the robots' bodies of this step, with their floors.
    fn update_obstacles(&mut self, bodies: &[Option<(usize, Body)>]) {
        for k in 0..self.obstacles.len() {
            let o = &self.obstacles[k];
            let (map, body, due) = (o.status.map, o.body(), o.due(self.tick));
            // it appears only on a free spot; once there it stays for its time
            let present = due
                && (o.present
                    || !(0..bodies.len()).any(|i| {
                        bodies[i].as_ref().is_some_and(|(m, own)| {
                            *m == map
                                && (overlap(&body, own)
                                    || self.reach(i).is_some_and(|r| r.overlaps(&body)))
                        })
                    }));
            self.obstacles[k].present = present;
            for (i, b) in bodies.iter().enumerate() {
                let hit = present
                    && b.as_ref()
                        .is_some_and(|(m, own)| *m == map && overlap(&body, own));
                if !hit {
                    self.obstacle_touching.remove(&(i, k));
                } else if self.obstacle_touching.insert((i, k)) {
                    self.obstacle_contacts += 1;
                }
            }
        }
    }

    /// Is there an obstacle where the robot with `body` looks?
    fn sees_obstacle(&self, looks: Option<&Field>, body: &Option<(usize, Body)>) -> bool {
        let Some((map, _)) = body else {
            return false;
        };
        if self.obstacles.iter().all(|o| !o.present) {
            return false;
        }
        looks.is_some_and(|r| {
            self.obstacles
                .iter()
                .any(|o| o.present && o.status.map == *map && r.overlaps(&o.body()))
        })
    }

    /// Turn on random stops (S37) for all robots, now and added later; the
    /// seed makes them repeatable. Call it before the run.
    pub fn enable_random_stops(&mut self, seed: u64, spec: StopSpec) -> Result<(), WorldError> {
        spec.check(self.dt).map_err(WorldError::Disturbance)?;
        self.stops = Some((seed, spec));
        for (i, e) in self.robots.iter_mut().enumerate() {
            e.stops =
                Some(StopGenerator::new(seed, i, spec, self.dt).map_err(WorldError::Disturbance)?);
        }
        Ok(())
    }

    /// Turn on random extra time for every action (S38): each action takes up to
    /// `variation` longer (0.2 = 20 %). For all robots, now and added later; each
    /// robot has its own random stream. Call it before the run.
    pub fn enable_duration_variation(
        &mut self,
        seed: u64,
        variation: f64,
    ) -> Result<(), WorldError> {
        check_duration_variation(variation).map_err(WorldError::Disturbance)?;
        self.duration_variation = Some((seed, variation));
        for (i, e) in self.robots.iter_mut().enumerate() {
            e.robot
                .set_duration_noise(Rng::stream(seed, &format!("durations-{i}")), variation);
        }
        Ok(())
    }

    /// A breakdown of the robot `id` at `at` seconds from the start: it stops where
    /// it is, drops its order, takes no order and reports a FATAL `BREAKDOWN` error
    /// ([`Robot::break_down`]). With `repair_after` (seconds after the breakdown) it
    /// is repaired then; without it the robot stays broken. A robot can have several
    /// breakdowns. Call it before the run; the times are rounded to whole steps.
    pub fn add_breakdown(
        &mut self,
        id: &RobotId,
        at: f64,
        repair_after: Option<f64>,
    ) -> Result<(), WorldError> {
        let bad = !(at.is_finite() && at >= 0.0)
            || repair_after.is_some_and(|r| !(r.is_finite() && r > 0.0));
        if bad {
            return Err(WorldError::BadBreakdown { at, repair_after });
        }
        let robot = self.find(id)?;
        let at_tick = (at / self.dt).round() as u64;
        let repair_tick = repair_after.map(|r| at_tick + ((r / self.dt).round() as u64).max(1));
        self.breakdowns.push(Breakdown {
            robot,
            at_tick,
            repair_tick,
        });
        Ok(())
    }

    /// How many random stops have started so far.
    pub fn random_stops(&self) -> usize {
        self.stops_started
    }

    /// How many safety stops there were: a robot driving or turning was stopped by
    /// its protective field. A new stop of the same robot less than
    /// [`SAFETY_STOP_GAP_SECONDS`] after the field last held it counts as the same
    /// one (the field gets shorter as the robot brakes, so it can let go and catch
    /// again). Random stops are not counted.
    pub fn safety_stops(&self) -> usize {
        self.safety_stops
    }

    /// The robots in the order they were added.
    pub fn robot_ids(&self) -> impl Iterator<Item = &RobotId> {
        self.robots.iter().map(|e| &e.id)
    }

    /// The robot's spec as it is in the run (with any disturbance applied).
    pub fn spec(&self, id: &RobotId) -> Result<&RobotSpec, WorldError> {
        Ok(self.robots[self.find(id)?].robot.spec())
    }

    /// Has `startPause` paused the robot?
    pub fn is_paused(&self, id: &RobotId) -> Result<bool, WorldError> {
        Ok(self.robots[self.find(id)?].robot.is_paused())
    }

    pub fn pose(&self, id: &RobotId) -> Result<Pose, WorldError> {
        Ok(self.robots[self.find(id)?].robot.pose())
    }

    /// Advance the whole world by one time step: move the robots, then check
    /// for collisions.
    pub fn step(&mut self) {
        self.deliver_due();
        let now_ms = self.now_ms();
        self.step_doors();
        self.refresh_chargers();
        for b in &self.breakdowns {
            if let Some(e) = self.robots.get_mut(b.robot) {
                if b.at_tick == self.tick {
                    e.robot.break_down();
                }
                if b.repair_tick == Some(self.tick) {
                    e.robot.repair();
                }
            }
        }
        for e in &mut self.robots {
            e.robot.set_time(now_ms);
            // a robot that is moving, and not stopped already, may be stopped (S37)
            if let Some(g) = e.stops.as_mut()
                && e.robot.is_moving()
                && !e.robot.is_held()
                && !e.robot.is_paused()
                && let Some(seconds) = g.step()
            {
                e.robot.hold(seconds);
                self.stops_started += 1;
            }
            e.robot.step(self.dt);
        }
        for l in &mut self.lifts {
            l.step(self.dt);
        }
        self.update_rides();
        self.tick += 1;
        if !self.crowd.is_empty() {
            let robots = self.near();
            for (lift, &k) in self.people_lifts.iter().enumerate() {
                let spec = self.lifts[k].spec();
                let open = self.lifts[k].open_floor();
                let map = open.and_then(|f| spec.floors.get(f).copied());
                self.crowd.set_lift_door(lift, map);
            }
            self.crowd
                .step(self.tick as f64 * self.dt, self.dt, &robots);
            self.run_people_lifts();
        }
        self.check_collisions();
        self.check_deadlocks();
        self.notify_observer();
    }

    /// Close the doors of the lifts people ride and call them, as the people
    /// want.
    fn run_people_lifts(&mut self) {
        for (lift, &k) in self.people_lifts.iter().enumerate() {
            let wants = self.crowd.lift_wants(lift);
            let cabin = &mut self.lifts[k];
            if wants.release {
                cabin.release();
            }
            // (only an idle one, so that no call is queued over and over)
            if cabin.is_idle() {
                let floors = &cabin.spec().floors;
                let floor = wants
                    .call
                    .and_then(|map| floors.iter().position(|&m| m == map));
                if let Some(floor) = floor {
                    // cannot fail: the floor is one of the lift's
                    let _ = cabin.call(floor);
                }
            }
        }
    }

    /// Attach an observer (brief U5): it gets the layout now and a snapshot after
    /// **every** step. Observing is read-only and changes nothing in the run. A
    /// second call replaces the first observer. For big runs use
    /// [`World::set_observer_at`].
    pub fn set_observer(&mut self, observer: Box<dyn Observer>) {
        self.attach(observer, self.dt);
    }

    /// Like [`World::set_observer`], but the observer gets a snapshot only every
    /// `interval_seconds` of simulated time, like the frame rate of a game: 0.5
    /// is two snapshots per simulated second. The interval is rounded to whole
    /// steps and is at least one step. The first snapshot comes after the first
    /// interval (see [`World::observe_now`] for a snapshot at time 0). What happens between two snapshots (a short overlap, a short
    /// stop) is not seen by the observer; the world still counts it.
    pub fn set_observer_at(
        &mut self,
        observer: Box<dyn Observer>,
        interval_seconds: f64,
    ) -> Result<(), WorldError> {
        if !(interval_seconds.is_finite() && interval_seconds > 0.0) {
            return Err(WorldError::BadObserverInterval(interval_seconds));
        }
        self.attach(observer, interval_seconds);
        Ok(())
    }

    /// Give the observer the snapshot of the current tick now, as an interval
    /// snapshot would be given (tick 0 always is one). A recording calls it once before
    /// the first step, so that it starts at time 0 (P1, item 3). Read-only, as the
    /// other snapshots are.
    pub fn observe_now(&mut self) {
        self.notify_observer();
    }

    /// Give the observer the layout and make it the observer, with a snapshot every
    /// `interval_seconds` (the interval already checked).
    fn attach(&mut self, mut observer: Box<dyn Observer>, interval_seconds: f64) {
        observer.on_layout(&self.graph);
        self.observer = Some(observer);
        self.observer_every = ((interval_seconds / self.dt).round() as u64).max(1);
    }

    /// Is an observer attached? (A controller can skip preparing data for it.)
    pub fn observing(&self) -> bool {
        self.observer.is_some()
    }

    /// Add a door (a peripheral, see [`crate::door`]). Its edges are edge
    /// indices of the layout; an edge has at most one door; the id must be new.
    pub fn add_door(&mut self, spec: DoorSpec) -> Result<(), WorldError> {
        if self.doors.iter().any(|d| d.spec().id == spec.id) {
            return Err(WorldError::DuplicateDoor(spec.id));
        }
        for &e in &spec.edges {
            if e >= self.graph.edges.len() || self.door_of_edge.contains_key(&e) {
                let id = self
                    .graph
                    .edges
                    .get(e)
                    .map_or(format!("#{e}"), |x| x.id.clone());
                return Err(WorldError::BadDoorEdge(id));
            }
        }
        let door = Door::new(spec).map_err(WorldError::Door)?;
        let index = self.doors.len();
        for &e in &door.spec().edges {
            self.door_of_edge.insert(e, index);
            Arc::make_mut(&mut self.door_edges).insert(e);
            if let Some(w) = door.spec().passage_width {
                Arc::make_mut(&mut self.door_widths).insert(e, w);
            }
        }
        for e in &mut self.robots {
            e.robot.set_door_widths(self.door_widths.clone());
            e.robot.set_door_edges(self.door_edges.clone());
        }
        self.doors.push(door);
        self.door_seqs.push(0);
        Ok(())
    }

    /// Let the robots drive **through** nodes without stopping where they can
    /// (S66): straight on, nothing to do at the node, the next edge released and
    /// free to be driven, and not in front of a door or a lift. Off by default in
    /// the world (every robot stops at every node, as before); the scenario switches
    /// it on. See `docs/rules.md` §2.
    pub fn set_pass_through(&mut self, on: bool) {
        self.pass_through = on;
        for e in &mut self.robots {
            e.robot.set_pass_through(on);
        }
    }

    /// Robots drive round a thing at most this fast (m/s), instead of
    /// [`crate::swerve_requests::DRIVE_ROUND_SPEED`]. For all robots, now and added
    /// later.
    pub fn set_drive_round_speed(&mut self, speed: f64) {
        self.drive_round_speed = Some(speed);
        for e in &mut self.robots {
            e.robot.set_drive_round_speed(speed);
        }
    }

    /// Do robots drive through nodes where they can?
    pub fn pass_through(&self) -> bool {
        self.pass_through
    }

    /// Move the doors one step and tell the robots which door edges they must
    /// not start: a door closes only while no robot is on one of its edges.
    fn step_doors(&mut self) {
        if self.doors.is_empty() {
            return;
        }
        let mut occupied = vec![false; self.doors.len()];
        for e in &self.robots {
            if let Some(edge) = e.robot.driving_edge()
                && let Some(&d) = self.door_of_edge.get(&edge)
            {
                occupied[d] = true;
            }
        }
        for (d, door) in self.doors.iter_mut().enumerate() {
            door.step(self.dt, occupied[d]);
        }
        let closed: HashSet<EdgeIdx> = self
            .doors
            .iter()
            .filter(|d| !d.is_open())
            .flat_map(|d| d.spec().edges.iter().copied())
            .collect();
        if closed != *self.closed_door_edges {
            self.closed_door_edges = Arc::new(closed);
        }
        for e in &mut self.robots {
            e.robot
                .set_closed_door_edges(self.closed_door_edges.clone());
        }
    }

    fn door_index(&self, id: &str) -> Result<usize, WorldError> {
        self.doors
            .iter()
            .position(|d| d.spec().id == id)
            .ok_or_else(|| WorldError::NoSuchDoor(id.to_string()))
    }

    /// Door command port: the controller wants door `door_id` open (see [`Door::open`]).
    pub fn open_door(&mut self, door_id: &str) -> Result<(), WorldError> {
        let i = self.door_index(door_id)?;
        self.doors[i].open();
        Ok(())
    }

    /// Door command port: the controller is done with the door; it closes once no
    /// robot is on its edges (see [`Door::release`]).
    pub fn release_door(&mut self, door_id: &str) -> Result<(), WorldError> {
        let i = self.door_index(door_id)?;
        self.doors[i].release();
        Ok(())
    }

    /// What door `door_id` looks like now.
    pub fn door_status(&self, door_id: &str) -> Result<DoorStatus, WorldError> {
        Ok(self.doors[self.door_index(door_id)?].status())
    }

    /// All doors, in the order they were added.
    pub fn doors(&self) -> Vec<DoorStatus> {
        self.doors.iter().map(Door::status).collect()
    }

    /// What the doors are like (edges, width, times), in the order they were added.
    pub fn door_specs(&self) -> Vec<DoorSpec> {
        self.doors.iter().map(|d| d.spec().clone()).collect()
    }

    /// A command to the door the header names: the controller wants it open, or is
    /// done with it (see [`Door::open`], [`Door::release`]).
    pub fn command_door(&mut self, message: &ToDoor) -> Result<(), WorldError> {
        let no = message.header.device;
        let door = usize::try_from(no.0)
            .ok()
            .and_then(|i| self.doors.get_mut(i))
            .ok_or(WorldError::UnknownDoorNo(no))?;
        match message.command {
            DoorCommand::Open => door.open(),
            DoorCommand::Release => door.release(),
        }
        Ok(())
    }

    /// The state of every door, in the order they were added.
    pub fn door_reports(&mut self) -> Vec<FromDoor> {
        let time = Millis(self.now_ms());
        (0u32..)
            .zip(self.doors.iter().zip(&mut self.door_seqs))
            .map(|(i, (door, seq))| {
                let header = DeviceHeader {
                    device: DoorNo(i),
                    seq: *seq,
                    time,
                };
                *seq = seq.wrapping_add(1);
                FromDoor {
                    header,
                    door: door_phase(door.status().state),
                }
            })
            .collect()
    }

    /// Add a lift (a peripheral, see [`crate::lift`]). Its floors are map indices
    /// of the layout; the id must be new.
    pub fn add_lift(&mut self, spec: LiftSpec) -> Result<(), WorldError> {
        if self.lifts.iter().any(|l| l.spec().id == spec.id) {
            return Err(WorldError::DuplicateLift(spec.id));
        }
        if let Some(&bad) = spec.floors.iter().find(|&&m| m >= self.graph.maps.len()) {
            return Err(WorldError::UnknownMap(format!("#{bad}")));
        }
        // a stop is a node of the layout, on the map of its floor, used by one lift only
        for (i, s) in spec.stops.iter().enumerate() {
            let ok = self
                .graph
                .nodes
                .get(s.node)
                .is_some_and(|n| spec.floors.get(s.floor) == Some(&n.map))
                && !self.lifts.iter().any(|l| l.stop_at(s.node).is_some())
                // a waiting node is another node on the same map
                && s.waiting.is_none_or(|w| {
                    w != s.node
                        && self
                            .graph
                            .nodes
                            .get(w)
                            .is_some_and(|n| spec.floors.get(s.floor) == Some(&n.map))
                });
            if !ok {
                return Err(WorldError::Lift(LiftError::BadStop(i)));
            }
        }
        let lift = Lift::new(spec).map_err(WorldError::Lift)?;
        // the layout edges between two stops of this lift on different floors are rides
        for (i, e) in self.graph.edges.iter().enumerate() {
            if let (Some(a), Some(b)) = (lift.stop_at(e.start), lift.stop_at(e.end))
                && a.floor != b.floor
                && e.map_transition
            {
                Arc::make_mut(&mut self.rides).insert(i);
            }
        }
        for e in &mut self.robots {
            e.robot.set_rides(self.rides.clone());
        }
        self.lifts.push(lift);
        self.lift_seqs.push(0);
        Ok(())
    }

    /// Robots get into and out of the cabins. A robot waiting at the start of a
    /// ride gets in when the cabin is at its floor with the door of its stop open
    /// and nobody is in the cabin; a robot in the cabin gets out when the door of
    /// the stop at the end of the ride is open at that floor. Both are instant
    /// (see `docs/rules.md` §7g). Robots are served in the order they were added.
    fn update_rides(&mut self) {
        for i in 0..self.robots.len() {
            let Some(edge) = self.robots[i].robot.ride_edge() else {
                continue;
            };
            let e = &self.graph.edges[edge];
            let Some((li, from, to)) = self
                .lifts
                .iter()
                .enumerate()
                .find_map(|(li, l)| Some((li, l.stop_at(e.start)?, l.stop_at(e.end)?)))
            else {
                continue; // cannot happen: only rides of a lift are accepted
            };
            if self.robots[i].robot.is_riding() {
                if self.lifts[li].open_at(to) {
                    self.robots[i].robot.alight();
                }
            } else if self.lifts[li].open_at(from)
                && !self.robots.iter().any(|r| {
                    r.robot.is_riding()
                        && r.robot
                            .ride_edge()
                            .is_some_and(|re| self.lift_of_ride(re) == Some(li))
                })
            {
                self.robots[i].robot.board();
            }
        }
    }

    /// The index of the lift a ride edge belongs to.
    fn lift_of_ride(&self, edge: EdgeIdx) -> Option<usize> {
        let e = &self.graph.edges[edge];
        self.lifts
            .iter()
            .position(|l| l.stop_at(e.start).is_some() && l.stop_at(e.end).is_some())
    }

    /// The robot in the cabin of lift `lift_id`, if any (one robot at a time).
    pub fn lift_rider(&self, lift_id: &str) -> Result<Option<&RobotId>, WorldError> {
        let li = self.lift_index(lift_id)?;
        Ok(self.rider(li).map(|i| &self.robots[i].id))
    }

    /// The index of the robot in the cabin of lift `li`.
    fn rider(&self, li: usize) -> Option<usize> {
        self.robots.iter().position(|r| {
            r.robot.is_riding()
                && r.robot
                    .ride_edge()
                    .is_some_and(|e| self.lift_of_ride(e) == Some(li))
        })
    }

    /// A command to the lift the header names: bring the cabin to a floor and open
    /// a door there, or close the open door (see [`Lift::call_door`],
    /// [`Lift::release`]).
    pub fn command_lift(&mut self, message: &ToLift) -> Result<(), WorldError> {
        let no = message.header.device;
        let lift = usize::try_from(no.0)
            .ok()
            .and_then(|i| self.lifts.get_mut(i))
            .ok_or(WorldError::UnknownLiftNo(no))?;
        match message.command {
            LiftCommand::Release => lift.release(),
            LiftCommand::Call { map, car_door } => {
                let floor = lift
                    .spec()
                    .floors
                    .iter()
                    .position(|&m| m == map)
                    .ok_or_else(|| WorldError::UnknownMap(format!("number {map}")))?;
                let door = usize::try_from(car_door)
                    .ok()
                    .filter(|&d| d < lift.spec().doors.len())
                    .ok_or_else(|| WorldError::UnknownDoor(format!("number {car_door}")))?;
                lift.call_door(floor, door).map_err(WorldError::Lift)?;
            }
        }
        Ok(())
    }

    /// The state of every lift, in the order they were added, with the robot in its
    /// cabin (which a real lift could not name).
    pub fn lift_reports(&mut self) -> Vec<FromLift> {
        let time = Millis(self.now_ms());
        let mut reports = Vec::with_capacity(self.lifts.len());
        for (i, li) in (0u32..).zip(0..self.lifts.len()) {
            let status = self.lifts[li].status();
            // (the cabin is at a floor of the lift and uses one of its doors)
            let (Some(&map), Ok(car_door)) = (
                self.lifts[li].spec().floors.get(status.floor),
                u32::try_from(status.door_index),
            ) else {
                continue;
            };
            let occupant = self.rider(li).and_then(number);
            let header = DeviceHeader {
                device: LiftNo(i),
                seq: self.lift_seqs[li],
                time,
            };
            self.lift_seqs[li] = self.lift_seqs[li].wrapping_add(1);
            reports.push(FromLift {
                header,
                map,
                car_door,
                door: door_phase(status.door),
                occupant,
            });
        }
        reports
    }

    fn lift_index(&self, id: &str) -> Result<usize, WorldError> {
        self.lifts
            .iter()
            .position(|l| l.spec().id == id)
            .ok_or_else(|| WorldError::UnknownLift(id.to_string()))
    }

    /// Lift command port: bring the cabin of lift `lift_id` to the floor of map
    /// `map_id` and open the door (see [`Lift::call`]).
    pub fn call_lift(&mut self, lift_id: &str, map_id: &str) -> Result<(), WorldError> {
        self.call_lift_door_index(lift_id, map_id, 0)
    }

    /// Like [`World::call_lift`], but opens the door named `door_id` (S45; for a
    /// lift with more than one door).
    pub fn call_lift_door(
        &mut self,
        lift_id: &str,
        map_id: &str,
        door_id: &str,
    ) -> Result<(), WorldError> {
        let door = self.lifts[self.lift_index(lift_id)?]
            .spec()
            .doors
            .iter()
            .position(|d| d == door_id)
            .ok_or_else(|| WorldError::UnknownDoor(door_id.to_string()))?;
        self.call_lift_door_index(lift_id, map_id, door)
    }

    fn call_lift_door_index(
        &mut self,
        lift_id: &str,
        map_id: &str,
        door: usize,
    ) -> Result<(), WorldError> {
        let i = self.lift_index(lift_id)?;
        let map = self
            .graph
            .map_idx(map_id)
            .ok_or_else(|| WorldError::UnknownMap(map_id.to_string()))?;
        let floor = self.lifts[i]
            .spec()
            .floors
            .iter()
            .position(|&m| m == map)
            .ok_or_else(|| WorldError::UnknownMap(map_id.to_string()))?;
        self.lifts[i]
            .call_door(floor, door)
            .map_err(WorldError::Lift)
    }

    /// Lift command port: the controller is done with the open door; close it.
    pub fn release_lift(&mut self, lift_id: &str) -> Result<(), WorldError> {
        let i = self.lift_index(lift_id)?;
        self.lifts[i].release();
        Ok(())
    }

    /// What lift `lift_id` looks like now.
    pub fn lift_status(&self, lift_id: &str) -> Result<LiftStatus, WorldError> {
        Ok(self.lifts[self.lift_index(lift_id)?].status())
    }

    /// What the lifts are like (floors, doors, stops), in the order they were
    /// added. A controller needs it to know which layout edges are lift rides.
    pub fn lift_specs(&self) -> Vec<LiftSpec> {
        self.lifts.iter().map(|l| l.spec().clone()).collect()
    }

    /// All lifts, in the order they were added.
    pub fn lifts(&self) -> Vec<LiftStatus> {
        self.lifts.iter().map(Lift::status).collect()
    }

    /// The map a floor of a lift stands for, for printing.
    pub fn lift_floor_map(&self, lift_id: &str, floor: usize) -> Result<&str, WorldError> {
        let l = &self.lifts[self.lift_index(lift_id)?];
        let map = l
            .spec()
            .floors
            .get(floor)
            .ok_or(WorldError::Lift(LiftError::UnknownFloor(floor)))?;
        Ok(&self.graph.maps[*map])
    }

    /// Add a zone set of the run (already checked against the layout) **and give
    /// every robot, now and added later, that zone set already enabled**, as if
    /// the controller had sent and enabled it (a shortcut for tests and set-up;
    /// S62 added the real messages, see [`World::set_site_zones`]). The robots
    /// state RELEASE zone requests (S41); `set_zone_request_timing` changes when,
    /// per robot. It takes the place of a set of the same map.
    pub fn set_zones(&mut self, zones: Arc<ZoneSet>) {
        for e in &mut self.robots {
            e.robot.set_zones(&zones, ZoneRequestTiming::default());
        }
        self.add_zones(zones);
        self.zones_on_robots = true;
    }

    /// Add a zone set of the site (already checked against the layout) **without**
    /// giving it to the robots (S62): the controller reads it (`zones()`), and
    /// must send it to each robot in a zone set message and enable it with the
    /// `enableZoneSet` instant action. Until then the robots have no zones and
    /// state no requests. It takes the place of a set of the same map.
    pub fn set_site_zones(&mut self, zones: Arc<ZoneSet>) {
        self.add_zones(zones);
        self.zones_on_robots = false;
    }

    fn add_zones(&mut self, zones: Arc<ZoneSet>) {
        match self.zones.iter_mut().find(|z| z.map == zones.map) {
            Some(same_map) => *same_map = zones,
            None => self.zones.push(zones),
        }
    }

    /// When this robot requests a RELEASE zone (S41). Needs the zones to be set.
    pub fn set_zone_request_timing(
        &mut self,
        id: &RobotId,
        timing: ZoneRequestTiming,
    ) -> Result<(), WorldError> {
        let i = self.find(id)?;
        self.robots[i].robot.set_zone_request_timing(timing);
        Ok(())
    }

    /// Give a robot a lift: its `pick` and `drop` at the shelf nodes of `lift`
    /// take longer. Call it before the run.
    pub fn set_shelf_lift(&mut self, id: &RobotId, lift: ShelfLift) -> Result<(), WorldError> {
        let i = self.find(id)?;
        self.robots[i].robot.set_shelf_lift(lift);
        Ok(())
    }

    /// Make the stations of the layout whose `stationType` is `charger` (any case)
    /// chargers with `power_w` watts: a robot with a battery standing on one of their
    /// interaction nodes charges after `startCharging`. Returns the number of
    /// charger nodes. Without this call there are no chargers.
    pub fn set_chargers(&mut self, power_w: f64) -> Result<usize, WorldError> {
        if !(power_w.is_finite() && power_w > 0.0) {
            return Err(WorldError::BadChargerPower(power_w));
        }
        let mut nodes: Vec<NodeIdx> = self
            .graph
            .stations
            .iter()
            .filter(|s| {
                s.station_type
                    .as_deref()
                    .is_some_and(|t| t.eq_ignore_ascii_case("charger"))
            })
            .flat_map(|s| s.interaction_nodes.iter().copied())
            .collect();
        nodes.sort_unstable();
        nodes.dedup();
        self.charger_power_w = Some(power_w);
        self.charger_nodes = nodes;
        self.refresh_chargers();
        Ok(self.charger_nodes.len())
    }

    /// A robot that stands on a charger node gets the charger's power.
    fn refresh_chargers(&mut self) {
        for e in &mut self.robots {
            e.robot.set_charger_power(self.charger_power_w.filter(|_| {
                let p = e.robot.pose();
                self.charger_nodes.iter().any(|&n| {
                    let n = &self.graph.nodes[n];
                    n.map == p.map
                        && (n.x - p.x).hypot(n.y - p.y) <= crate::robot::START_NODE_TOLERANCE
                })
            }));
        }
    }

    /// Battery figures of the run: `None` if no robot has a battery model.
    pub fn battery_report(&self) -> Option<BatteryReport> {
        let with: Vec<_> = self
            .robots
            .iter()
            .filter(|e| e.robot.battery().is_some())
            .collect();
        if with.is_empty() {
            return None;
        }
        Some(BatteryReport {
            robots: with.len(),
            ran_empty: with.iter().filter(|e| e.robot.ran_empty()).count(),
            empty_now: with.iter().filter(|e| e.robot.is_out_of_charge()).count(),
            charging_seconds: with.iter().map(|e| e.robot.charging_seconds()).sum(),
        })
    }

    /// Give a robot a battery (see [`crate::battery`]).
    pub fn set_battery(
        &mut self,
        id: &RobotId,
        battery: crate::battery::Battery,
    ) -> Result<(), WorldError> {
        let i = self.find(id)?;
        self.robots[i].robot.set_battery(battery);
        Ok(())
    }

    /// The charge of a robot in percent; `None` if it has no battery model.
    pub fn battery_percent(&self, id: &RobotId) -> Result<Option<f64>, WorldError> {
        let i = self.find(id)?;
        Ok(self.robots[i].robot.battery().map(|b| b.percent()))
    }

    /// The robot's zone requests as it states them now (its report says them too,
    /// with a message delay later).
    pub fn zone_requests_of(&self, id: &RobotId) -> Result<Vec<ZoneRequest>, WorldError> {
        Ok(self.robots[self.find(id)?].robot.zone_requests())
    }

    /// The site's zone sets, at most one per map, in the order they were added.
    pub fn zones(&self) -> &[Arc<ZoneSet>] {
        &self.zones
    }

    /// The areas that routes avoid for trips that do not need them (A1): the edges that
    /// start or end in an area cost its factor more, for a robot that is not charging
    /// (see `botsim_router::types::TypeRouting`). Set from the scenario's `[[area]]`
    /// sections, which are checked against the layout first; none: the plain routes.
    pub fn set_route_areas(&mut self, areas: Vec<Area>) {
        self.route_areas = areas;
    }

    /// The areas of the routes (see [`World::set_route_areas`]).
    pub fn route_areas(&self) -> &[Area] {
        &self.route_areas
    }

    /// The controller tells the observer what it has reserved; the next
    /// snapshots carry it until it is published again. The simulator does not use it.
    pub fn publish_reservations(&mut self, reservations: Vec<Reservation>) {
        self.reservations = reservations;
    }

    /// The controller says, robot by robot (in the order they were added), why it
    /// holds the robot back and which robots cause it; `None` where it does not.
    /// It holds until published again. Once a controller has published, release,
    /// zone, lift and door waits come only from it (see [`crate::waiting`]).
    pub fn publish_held_back(&mut self, held_back: Vec<Option<HeldBack>>) {
        self.held_back = Some(held_back);
    }

    /// Who waited in the last step, why and for whom, robot by robot in the order
    /// they were added (see [`crate::waiting`]). Empty before the first step.
    pub fn waits(&self) -> &[Option<Wait>] {
        &self.waits
    }

    /// How long robots have waited so far, one entry per waiter, blocker, reason and
    /// place, in that order (see [`crate::waiting`]).
    pub fn wait_totals(&self) -> Vec<WaitTotal> {
        self.wait_ticks
            .iter()
            .map(|(&(waiter, blocker, reason, place), &ticks)| WaitTotal {
                waiter,
                blocker,
                reason,
                place,
                ticks,
            })
            .collect()
    }

    /// The wait of robot `i` as the waiting metric counts it: not while the robot
    /// is in its own stop (a random stop or an empty battery, S170).
    fn counted_wait(&self, i: usize) -> Option<Wait> {
        let robot = &self.robots.get(i)?.robot;
        let own_stop = robot.is_held() || robot.is_out_of_charge() || robot.is_paused();
        self.waits.get(i).copied().flatten().filter(|_| !own_stop)
    }

    /// Where robot `i`, with the progress `now`, stands: on the node it was at or is
    /// going to if it is within [`START_NODE_TOLERANCE`] of it, else on the edge it
    /// drives; `None` if its order names neither.
    fn place_of(&self, i: usize, now: &Glance) -> Option<Place> {
        let p = self.robots[i].robot.pose();
        let last = now.last_node.map(|n| n.node);
        let next = now.remaining_nodes.first().map(|n| n.node);
        let on = [last, next].into_iter().flatten().find(|&n| {
            let node = &self.graph.nodes[n];
            node.map == p.map && (p.x - node.x).hypot(p.y - node.y) <= START_NODE_TOLERANCE
        });
        let edge = || now.remaining_edges.first().map(|e| e.edge);
        on.map(Place::Node)
            .or_else(|| edge().map(Place::Edge))
            .or_else(|| last.map(Place::Node))
    }

    /// The world as it is now.
    pub fn snapshot(&self) -> Snapshot {
        let robots = self
            .robots
            .iter()
            .enumerate()
            .map(|(i, e)| {
                let state = e.robot.report();
                let p = e.robot.pose();
                // (a robot with an empty battery stands still: it is held, also when
                // it was standing already)
                let status = match (
                    e.robot.is_held() || e.robot.is_out_of_charge() || e.robot.is_paused(),
                    e.robot.phase(),
                ) {
                    // (in a lift it is not drawn: it stays `RidingLift`)
                    (_, phase) if e.robot.is_broken() && phase != Phase::Riding => {
                        RobotStatus::Broken
                    }
                    (true, _) => RobotStatus::Held,
                    _ if e.robot.is_obstructed() || e.robot.waits_to_swerve() => {
                        RobotStatus::Obstructed
                    }
                    (_, Phase::Rotating) => RobotStatus::Turning,
                    (_, Phase::Driving) => RobotStatus::Driving,
                    (_, Phase::Acting) => RobotStatus::Acting,
                    (_, Phase::Waiting) => RobotStatus::WaitingForRelease,
                    (_, Phase::WaitingForClearance) => RobotStatus::WaitingForZone,
                    (_, Phase::WaitingForLift) => RobotStatus::WaitingForLift,
                    (_, Phase::Riding) => RobotStatus::RidingLift,
                    (_, Phase::Finished) => RobotStatus::Idle,
                };
                let mut snap = RobotSnapshot {
                    id: e.id.clone(),
                    pose: p,
                    shape: *e.robot.shape(),
                    status,
                    // along the heading (negative backwards); an omnidirectional robot
                    // that moves sideways: the speed over the ground
                    speed: state
                        .velocity
                        .as_ref()
                        .map_or(0.0, |v| if v.vy == 0.0 { v.vx } else { v.vx.hypot(v.vy) }),
                    order_id: state
                        .order_id
                        .as_ref()
                        .map(ToString::to_string)
                        .unwrap_or_default(),
                    job: e.robot.has_job(),
                    // (a robot that reports no last node counts as at the node
                    // with the empty id, if a layout has one)
                    last_node: state
                        .route
                        .last_node()
                        .map(|n| n.node)
                        .or_else(|| self.graph.node_idx("")),
                    released_nodes: Vec::new(),
                    released_edges: Vec::new(),
                    planned_nodes: Vec::new(),
                    planned_edges: Vec::new(),
                    charge: e.robot.battery().map(|b| b.percent()),
                    charging: state.charging,
                    waiting: self.counted_wait(i),
                };
                for (at, ahead) in (0u32..).zip(state.route.ahead()) {
                    if at < state.route.released() {
                        snap.released_nodes.push(ahead.node);
                        snap.released_edges.push(ahead.edge);
                    } else {
                        snap.planned_nodes.push(ahead.node);
                        snap.planned_edges.push(ahead.edge);
                    }
                }
                snap
            })
            .collect();

        let mut overlapping: Vec<(usize, usize)> = self.touching.iter().copied().collect();
        overlapping.sort_unstable();
        let blocking = self
            .waits
            .iter()
            .enumerate()
            .filter_map(|(waiter, w)| {
                let blocker = w.and_then(|w| w.blocker)?;
                Some(Blocking { waiter, blocker })
            })
            .collect();
        let deadlocks = self
            .deadlocks
            .records()
            .iter()
            .filter(|r| r.ended_tick.is_none())
            .map(|r| r.robots.clone())
            .collect();

        Snapshot {
            tick: self.tick,
            time: self.time(),
            robots,
            reservations: self.reservations.clone(),
            blocking,
            overlapping,
            deadlocks,
            lifts: self.lifts.iter().map(Lift::status).collect(),
            doors: self.doors.iter().map(Door::status).collect(),
            obstacles: self
                .obstacles
                .iter()
                .filter(|o| o.present)
                .map(|o| o.status.clone())
                .collect(),
            people: self.crowd.people().collect(),
        }
    }

    /// Give the observer a snapshot if it is due (the snapshot is only built then).
    fn notify_observer(&mut self) {
        if !self.tick.is_multiple_of(self.observer_every) {
            return;
        }
        if let Some(mut o) = self.observer.take() {
            o.on_step(&self.snapshot());
            self.observer = Some(o);
        }
    }

    /// The body of robot `i` where it is now.
    fn body(&self, i: usize) -> Body {
        let e = &self.robots[i];
        let p = e.robot.pose();
        place(e.robot.shape(), p.x, p.y, p.heading)
    }

    /// The robot of `others` nearest to robot `i` (the smallest gap between the
    /// bodies, at equal gaps the one added first); `None` if there is none.
    fn nearest(&self, i: usize, others: &[usize]) -> Option<usize> {
        let mine = self.body(i);
        others
            .iter()
            .copied()
            .filter(|&j| j != i && j < self.robots.len())
            .map(|j| (gap(&mine, &self.body(j)), j))
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
            .map(|(_, j)| j)
    }

    /// Who waits, why and for whom (the rule is in [`crate::waiting`]), from what
    /// the robots' state reports say, read from the robots directly (no report is
    /// built); then look for deadlocks among these waits.
    fn check_deadlocks(&mut self) {
        // a robot in a lift cabin stands on no node (map = none)
        let poses: Vec<Pose> = self
            .robots
            .iter()
            .map(|e| {
                let mut p = e.robot.pose();
                if e.robot.is_riding() {
                    p.map = usize::MAX;
                }
                p
            })
            .collect();
        // Robots by 1 m grid cell (S52), so that "who stands on this node" looks at
        // a few cells and not at every robot. START_NODE_TOLERANCE is under 1 m.
        let cell = |v: f64| (v / 1.0).floor() as i64;
        let mut by_cell: HashMap<(usize, i64, i64), Vec<usize>> = HashMap::new();
        for (j, p) in poses.iter().enumerate() {
            by_cell
                .entry((p.map, cell(p.x), cell(p.y)))
                .or_default()
                .push(j);
        }
        let glances: Vec<_> = self.robots.iter().map(|e| e.robot.glance()).collect();
        // Who holds a node: the robot that has it released ahead of it (a reserved
        // node, S73). The lowest index if several do.
        let mut released_by: HashMap<NodeIdx, usize> = HashMap::new();
        for (j, g) in glances.iter().enumerate().rev() {
            for n in g.remaining_nodes.iter().filter(|n| n.released) {
                released_by.insert(n.node, j);
            }
        }
        let waits: Vec<Option<Wait>> = self
            .robots
            .iter()
            .enumerate()
            .map(|(i, e)| {
                let now = &glances[i];
                // a paused robot waits for nobody: whoever paused it
                if e.robot.is_paused() {
                    return None;
                }
                // a robot stopped by its protective field waits for the robot in the
                // field (S54, S76)
                if e.robot.is_obstructed()
                    && let Some(j) = self.field_blocker.get(i).copied().flatten()
                {
                    return Some(Wait {
                        reason: WaitReason::SafetyStop,
                        blocker: Some(j),
                    });
                }
                let next = now.remaining_nodes.first()?;
                if !stands_waiting(now.driving, now.held, now.acting) {
                    return None;
                }
                // with a controller, its word; without, the two rules below
                if let Some(held_back) = &self.held_back {
                    let held = held_back.get(i)?.as_ref()?;
                    return Some(Wait {
                        reason: held.reason,
                        blocker: self.nearest(i, &held.blockers),
                    });
                }
                let node = &self.graph.nodes[next.node];
                // the robot with the lowest index on the node (within the tolerance)
                let (cx, cy) = (cell(node.x), cell(node.y));
                let standing = (-1..=1)
                    .flat_map(|dx| (-1..=1).map(move |dy| (dx, dy)))
                    .flat_map(|(dx, dy)| {
                        by_cell
                            .get(&(node.map, cx + dx, cy + dy))
                            .into_iter()
                            .flatten()
                    })
                    .copied()
                    .filter(|&j| {
                        j != i
                            && (poses[j].x - node.x).hypot(poses[j].y - node.y)
                                <= START_NODE_TOLERANCE
                    })
                    .min();
                // else the node is reserved, though empty: its holder has it released
                let blocker =
                    standing.or_else(|| released_by.get(&next.node).copied().filter(|&j| j != i));
                blocker.map(|j| Wait {
                    reason: WaitReason::Release,
                    blocker: Some(j),
                })
            })
            .collect();
        let waits_for: Vec<Option<usize>> =
            waits.iter().map(|w| w.and_then(|w| w.blocker)).collect();
        self.deadlocks.observe(self.tick, &waits_for);
        // a standstill: waiting for a robot, or in its own stop (I2)
        let stopped: Vec<bool> = waits
            .iter()
            .enumerate()
            .map(|(i, w)| w.is_some() || self.robots.get(i).is_some_and(|e| e.robot.is_held()))
            .collect();
        self.standstills.observe(&stopped);
        // add the waits up, but not those of a robot in its own stop (S170)
        self.waits = waits;
        for (i, now) in glances.iter().enumerate() {
            if let Some(w) = self.counted_wait(i)
                && let Some(place) = self.place_of(i, now)
            {
                let key = (i, w.blocker, w.reason, place);
                *self.wait_ticks.entry(key).or_insert(0) += 1;
            }
        }
    }

    /// All collisions so far, oldest first. One entry per contact: it is added
    /// when two robots start to overlap, not again on every step they stay
    /// overlapped (they must separate first).
    pub fn collisions(&self) -> &[Collision] {
        &self.collisions
    }

    /// Every pair is tested (fine for tens of robots; a spatial index comes
    /// later). Robots on different maps never collide.
    fn check_collisions(&mut self) {
        // a robot in a lift cabin is not on any floor: it touches nobody
        let bodies: Vec<Option<(usize, Body)>> = self
            .robots
            .iter()
            .map(|e| {
                let p = e.robot.pose();
                (!e.robot.is_riding()).then(|| (p.map, place(e.robot.shape(), p.x, p.y, p.heading)))
            })
            .collect();
        // Broad phase (S52): an `aabb` index of the bounding boxes, rebuilt every
        // step; only robots whose boxes meet go to the narrow phase. The boxes are
        // padded a little so that touching bodies (an overlap) are never missed.
        const PAD: f64 = 1e-6;
        self.broad.clear();
        let mut robot_of: Vec<usize> = Vec::new(); // tree id → robot index
        let mut boxes: Vec<(f64, f64, f64, f64)> = Vec::new(); // by robot index
        for (i, b) in bodies.iter().enumerate() {
            let (x0, y0, x1, y1) = match b {
                Some((_, Body::Rect(r))) => {
                    let b = orect_bounding_rect(r);
                    (b.p1.x, b.p1.y, b.p2.x, b.p2.y)
                }
                Some((_, Body::Circle(c))) => {
                    let b = circle_bounding_rect(c);
                    (b.p1.x, b.p1.y, b.p2.x, b.p2.y)
                }
                None => {
                    boxes.push((0.0, 0.0, 0.0, 0.0));
                    continue;
                }
            };
            let bx = (x0 - PAD, y0 - PAD, x1 + PAD, y1 + PAD);
            boxes.push(bx);
            self.broad.add(bx.0, bx.1, bx.2, bx.3);
            robot_of.push(i);
        }
        self.broad.build();

        let mut now = HashSet::new();
        let mut hits = Vec::new();
        let mut partners: Vec<usize> = Vec::new();
        for &i in &robot_of {
            let (Some(a), bx) = (&bodies[i], boxes[i]) else {
                continue;
            };
            self.broad
                .query_intersecting(bx.0, bx.1, bx.2, bx.3, &mut hits);
            // only later robots, in order: the same pairs in the same order as
            // checking every pair
            partners.clear();
            partners.extend(hits.iter().map(|&h| robot_of[h]).filter(|&j| j > i));
            partners.sort_unstable();
            for &j in &partners {
                let Some(b) = &bodies[j] else {
                    continue;
                };
                if a.0 == b.0 && overlap(&a.1, &b.1) {
                    now.insert((i, j));
                    if !self.touching.contains(&(i, j)) {
                        self.collisions.push(Collision {
                            tick: self.tick,
                            a: self.robots[i].id.clone(),
                            b: self.robots[j].id.clone(),
                        });
                    }
                }
            }
        }
        self.touching = now;
        self.update_obstacles(&bodies);
        self.update_people_contacts(&bodies);

        // Protective fields (S54), with the same index and bodies: a robot whose
        // field meets another robot's body brakes in the next step.
        self.field_blocker = vec![None; self.robots.len()];
        if self.safety_stop {
            // each robot sees what is on its floor: it may stand before something
            // it can go round, to ask (see `crate::swerve_requests`)
            // a robot cannot tell a person from a chair
            if !self.obstacles.is_empty() || !self.crowd.is_empty() {
                for e in &mut self.robots {
                    let map = e.robot.pose().map;
                    let chairs = || {
                        self.obstacles
                            .iter()
                            .filter(move |o| o.present && o.status.map == map)
                            .map(object_of)
                    };
                    // of the people, those near enough to be seen
                    let around = |x: f64, y: f64, reach: f64| -> Vec<Object> {
                        let people = self
                            .crowd
                            .around(map, x, y, reach)
                            .into_iter()
                            .map(|(x, y, radius)| Object { x, y, radius });
                        chairs().chain(people).collect()
                    };
                    let there = |o: Object| {
                        chairs().any(|c| c == o) || self.crowd.is_at(map, o.x, o.y, o.radius)
                    };
                    let things = Things {
                        around: &around,
                        there: &there,
                        largest: self.crowd.largest_radius(map),
                    };
                    e.robot.see(&things, self.dt);
                }
            }
            let mut for_obstacle = vec![false; self.robots.len()];
            let mut for_person = vec![false; self.robots.len()];
            for i in 0..self.robots.len() {
                let driving = self.robots[i].robot.protective_field(self.dt);
                let blocker = match (&driving, &bodies[i]) {
                    (Some(f), Some((map, own))) => {
                        let (x0, y0, x1, y1) = f.bounds();
                        self.broad.query_intersecting(
                            x0 - PAD,
                            y0 - PAD,
                            x1 + PAD,
                            y1 + PAD,
                            &mut hits,
                        );
                        // the nearest robot in the field (at equal gaps the one
                        // added first)
                        hits.iter()
                            .map(|&h| robot_of[h])
                            .filter(|&j| j != i)
                            .filter_map(|j| {
                                let (m, b) = bodies[j].as_ref()?;
                                (m == map && f.overlaps(b)).then(|| (gap(own, b), j))
                            })
                            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
                            .map(|(_, j)| j)
                    }
                    _ => None,
                };
                self.field_blocker[i] = blocker;
                // where it looks (as `reach`), built once for all that is asked
                let looks = driving.or_else(|| {
                    let robot = &self.robots[i].robot;
                    robot.turning_field(self.dt).map(Field::from)
                });
                for_obstacle[i] = self.sees_obstacle(looks.as_ref(), &bodies[i]);
                for_person[i] = self.sees_person(looks.as_ref(), &bodies[i]);
                self.robots[i]
                    .robot
                    .set_obstructed(blocker.is_some() || for_obstacle[i] || for_person[i]);
            }
            // count the safety stops that begin, for robots, obstacles and people
            // apart
            let gap = (SAFETY_STOP_GAP_SECONDS / self.dt).round() as u64;
            for (i, e) in self.robots.iter_mut().enumerate() {
                // standing to ask for a way round is a stop too: for an obstacle
                // if it is one, else for a person
                let waits = e.robot.waits_to_swerve();
                let obstacle_waited = e.robot.waits_for().is_some_and(|object| {
                    self.obstacles
                        .iter()
                        .any(|o| o.present && object_of(o) == object)
                });
                let person_waited = waits && !obstacle_waited;
                let obstructed = e.robot.is_obstructed();
                if !obstructed && !waits {
                    continue;
                }
                let begins =
                    |last: Option<u64>| last.is_none_or(|t| self.tick.saturating_sub(t) > gap);
                if obstructed && self.field_blocker[i].is_some() {
                    if begins(e.obstructed_tick) {
                        self.safety_stops += 1;
                    }
                    e.obstructed_tick = Some(self.tick);
                }
                if (obstructed && for_obstacle[i]) || obstacle_waited {
                    if begins(e.obstacle_tick) {
                        self.obstacle_stops += 1;
                    }
                    e.obstacle_tick = Some(self.tick);
                    self.obstacle_stop_ticks += 1;
                }
                if (obstructed && for_person[i]) || person_waited {
                    if begins(e.person_tick) {
                        self.people_stops += 1;
                    }
                    e.person_tick = Some(self.tick);
                    self.people_stop_ticks += 1;
                }
            }
        }
    }

    /// Send a message to the robot its header names: an order, instant actions,
    /// responses or a zone set (S62: the robot stores it disabled, and the
    /// `enableZoneSet` instant action enables it).
    ///
    /// For an order the robot's answer is returned: without a message delay at
    /// once, with one [`Reception::InTransit`]. `None` for the other messages.
    pub fn send(&mut self, message: &ToRobot) -> Result<Option<Reception>, WorldError> {
        let i = self.numbered(message.header.robot)?;
        if self.message_delay > 0 {
            self.queue(i, Delivery::Message(message.body.clone()));
            let order = matches!(message.body, ToRobotBody::Order(_));
            return Ok(order.then_some(Reception::InTransit));
        }
        Ok(self.deliver(i, &message.body))
    }

    /// Something sent to robot `robot` could not be read (see
    /// [`Robot::take_unread`]). It takes the way of a message: with a message
    /// delay it arrives later, in its turn.
    pub fn send_unread(&mut self, robot: RobotNo, unread: Unread) -> Result<(), WorldError> {
        let i = self.numbered(robot)?;
        if self.message_delay > 0 {
            self.queue(i, Delivery::Unread(unread));
        } else {
            self.deliver_unread(i, &unread);
        }
        Ok(())
    }

    /// Put what is sent to robot `i` on its way.
    fn queue(&mut self, i: usize, delivery: Delivery) {
        let due = self.tick.saturating_add(self.message_delay);
        self.inbox.push_back((due, i, delivery));
    }

    /// A message arrives at robot `i`; the answer to an order is returned.
    fn deliver(&mut self, i: usize, body: &ToRobotBody) -> Option<Reception> {
        let now_ms = self.now_ms();
        let robot = &mut self.robots[i].robot;
        match body {
            ToRobotBody::Order(order) => return Some(robot.take_order(&self.graph, order)),
            ToRobotBody::InstantActions(actions) => {
                robot.take_instant_actions(&self.graph, actions);
            }
            ToRobotBody::Responses(responses) => {
                robot.set_time(now_ms);
                robot.take_responses(responses);
            }
            ToRobotBody::ZoneSet(zone_set) => {
                robot.set_time(now_ms);
                robot.take_zone_set(&self.graph, zone_set);
            }
        }
        None
    }

    /// Something that could not be read arrives at robot `i`.
    fn deliver_unread(&mut self, i: usize, unread: &Unread) {
        let now_ms = self.now_ms();
        let robot = &mut self.robots[i].robot;
        if matches!(unread, Unread::ZoneSet(_)) {
            // (how long its error is reported is counted from now)
            robot.set_time(now_ms);
        }
        robot.take_unread(&self.graph, unread);
    }

    /// What the robot is doing now (turning, driving, waiting for a lift, …).
    pub fn phase(&self, id: &RobotId) -> Result<Phase, WorldError> {
        Ok(self.robots[self.find(id)?].robot.phase())
    }

    /// The number of the robot `id`.
    pub fn robot_no(&self, id: &RobotId) -> Option<RobotNo> {
        self.index(id).and_then(number)
    }

    /// The state report of robot `robot` as the controller gets it: the state now,
    /// or with a message delay ([`World::set_message_delay`]) the one the robot
    /// sent that many steps ago (before the first one has arrived, the first
    /// one). Every call makes a new report with the next sequence number.
    pub fn report(&mut self, robot: RobotNo) -> Result<FromRobot, WorldError> {
        let i = self.numbered(robot)?;
        Ok(self.report_of(i, robot))
    }

    /// The report of every robot, in the order they were added (see
    /// [`World::report`]). Call it once in every step: with a message delay a
    /// report is on its way from the call that made it.
    pub fn reports(&mut self) -> Vec<FromRobot> {
        (0..self.robots.len())
            .filter_map(|i| Some((i, number(i)?)))
            .map(|(i, robot)| self.report_of(i, robot))
            .collect()
    }

    /// The report of robot `i`, whose number is `robot`.
    fn report_of(&mut self, i: usize, robot: RobotNo) -> FromRobot {
        let time = Millis(self.now_ms());
        let (tick, delay) = (self.tick, self.message_delay);
        let entry = &mut self.robots[i];
        let header = Header {
            robot,
            seq: entry.next_header_id,
            time,
        };
        entry.next_header_id = entry.next_header_id.wrapping_add(1);
        let now = FromRobot {
            header,
            state: entry.robot.report(),
        };
        if delay == 0 {
            return now;
        }
        let due = tick.saturating_sub(delay);
        let seen = &mut entry.seen;
        seen.push_back((tick, now));
        // keep the newest report that has arrived by now (made at or before `due`)
        while seen.len() >= 2 && seen[1].0 <= due {
            seen.pop_front();
        }
        seen[0].1.clone()
    }

    fn index(&self, id: &RobotId) -> Option<usize> {
        self.robots.iter().position(|e| e.id == *id)
    }

    fn find(&self, id: &RobotId) -> Result<usize, WorldError> {
        self.index(id)
            .ok_or_else(|| WorldError::UnknownRobot(id.clone()))
    }

    /// The index of the robot with the number `no`.
    fn numbered(&self, no: RobotNo) -> Result<usize, WorldError> {
        usize::try_from(no.slot())
            .ok()
            .filter(|&i| i < self.robots.len() && no.generation() == 0)
            .ok_or(WorldError::UnknownRobotNo(no))
    }
}

/// An obstacle as the robots see it.
fn object_of(o: &Obstacle) -> Object {
    Object {
        x: o.status.x,
        y: o.status.y,
        radius: o.status.radius,
    }
}

/// The number of robot `i`.
fn number(i: usize) -> Option<RobotNo> {
    u32::try_from(i).ok().map(|slot| RobotNo::new(slot, 0))
}

fn door_phase(state: DoorState) -> DoorPhase {
    match state {
        DoorState::Closed => DoorPhase::Closed,
        DoorState::Opening => DoorPhase::Opening,
        DoorState::Open => DoorPhase::Open,
        DoorState::Closing => DoorPhase::Closing,
    }
}
