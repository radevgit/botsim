//! A run is described by one TOML scenario file. Unknown keys are errors, so a
//! misspelled key does not silently fall back to a default.
//!
//! ```toml
//! name = "two-robots"
//! seed = 1                       # fixes the random values; goes into the summary
//! duration = 600.0               # seconds of simulated time
//! time_step = 0.05               # seconds; there is deliberately no default
//! start_time = 2026-11-20T10:00:00Z   # tick 0 in message timestamps (UTC)
//! lif = "layout.lif.json"        # paths are relative to this file
//! deadlock_timeout = 30.0        # optional; seconds, default 30
//! safety_stop = true             # optional, default true: robots brake for robots ahead
//! drive_through_nodes = true     # optional, default true: no stop at nodes straight on
//! drive_round_speed = 0.3        # optional: m/s at most while driving round a thing
//! message_delay = 0.0            # optional: seconds a message takes, each way (default 0)
//! stop_at_first_deadlock = false # optional debug: end the run when a deadlock is reported
//! zone_set = "zones.json"        # optional VDA 5050 zone set; robots react to RELEASE zones only
//! policy = "baseline"            # optional: who decides which robot may go, "baseline"
//!                                # (default) or "traffic" (the traffic module)
//! claim_horizon = 5              # optional, traffic rules: nodes a route is taken ahead
//!                                # of what is released (at least 1); default: no limit
//! claim_whole_stretches = false  # optional, with a horizon: no taken part ends inside
//!                                # a two-way single-lane stretch (default false)
//!
//! [[door]]                       # optional, any number: a door on layout edges
//! id = "D1"
//! edges = ["A-B", "B-A"]         # edgeIds through the door
//! passage_width = 1.0            # optional (m): wider robots cannot pass
//! open_seconds = 3.0
//! close_seconds = 3.0
//! hold_seconds = 20.0            # optional: releases itself after this long
//!
//! [[lift]]                       # optional, any number: a lift between maps
//! id = "L1"
//! floors = ["Map_Z-Level_1", "Map_Z-Level_2"]   # mapIds, lowest first, >= 2
//! doors = ["front", "rear"]      # optional, default: ["front"]; one open at a time
//! stops = [{ node = "N2", waiting = "W1" }, { node = "N102", door = "rear" }]   # optional: where robots ride
//! start_floor = "Map_Z-Level_1"  # optional, default: the first floor
//! travel_seconds_per_floor = 5.0
//! door_open_seconds = 3.0
//! door_close_seconds = 3.0
//! door_hold_seconds = 20.0       # optional: the door closes by itself after this
//! ```
//!
//! ```toml
//!
//! [[robot]]                      # a group of robots of one type
//! manufacturer = "ACME"
//! serial_prefix = "R"            # serials R-001, R-002, ...
//! factsheet = "diff_robot.factsheet.json"
//! start_nodes = ["A", "B"]       # one per robot, so this also sets the count
//! start_heading = 0.0            # optional, radians, default 0; or "road": face along
//!                                # the first road that leaves the start node
//! # start_headings = [0.0, 1.57] # optional: one heading per start node instead
//! action_time = 2.0              # seconds an action takes, unless listed below
//! zone_requests = "on_release"   # optional: when to request a RELEASE zone:
//!                                # "on_release" (default) or "on_horizon"
//! # loaded_speed = 1.5           # optional: top speed (m/s) while carrying a load
//! # lift_speed = 0.3             # optional: m/s of the fork up its mast, needs [shelves]
//! # trays = 6                    # optional: totes a robot carries (default 1); a trip
//! #                              # then takes several jobs of one station
//! [robot.action_times]           # optional, per action type
//! pick = 3.0
//! ```
//!
//! ```toml
//! [shelves]                      # optional: a pick or drop at a station of stationType
//! min_height = 0.4               # "shelf" also takes the fork up and down (see
//! max_height = 5.2               # lift_speed); m, lowest and highest shelf
//! ```
//!
//! ```toml
//! [charge_break]                 # optional, needs charger_power_w: in these hours a
//! from = "12:00"                 # free robot below `below` percent goes to a free
//! to = "14:00"                   # charger also when jobs are waiting
//! below = 70.0                   # (above charge_low, at most 80)
//! ```
//!
//! ```toml
//! [jobs]                         # optional: without it no jobs and no controller
//! rate_per_hour = 60.0           # average new jobs per simulated hour
//! # demand_per_hour = [0.0, 100.0, 150.0]  # instead: a rate for each period from the
//! #                               # start of the run, covering `duration`; the summary
//! #                               # then has figures per period (docs/rules.md §8)
//! # demand_period = 1800.0        # seconds of one value (default 1800)
//! nodes = ["A", "C"]             # where jobs start and end (>= 2 different), or
//! # stations = ["S1", "S2"]       # LIF stations instead (not both); with neither:
//! #                               # between all the stations of the layout
//! # pickup_stations = ["P1"]      # or: jobs from these stations to the drop
//! # drop_stations = ["D1", "D2"]  # stations (both lists, no nodes / stations)
//! # both_directions = true        # and also back, with equal chance
//! # [[jobs.kinds]]                # kinds of job with shares (J1), with `stations`
//! # share = 35.0                  # in percent; the shares add up to 100
//! # from = ["GOODS-IN-1"]         # picked up at one of these, dropped at one of `to`
//! # to = ["RW00"]                 # (both, or neither: neither draws between `stations`)
//! # trip_window = 50              # with `trays`: a trip is made of this many of the
//! #                               # oldest waiting jobs at most (default: of all)
//! ```
//!
//! ```toml
//! [disturbances]                 # optional: without it nothing is disturbed
//! enabled = true                 # switch; false turns the values off
//! speed_variation = 0.05         # each robot's top speed is lowered by 0 to 5 %
//! action_variation = 0.2         # every action takes up to 20 % longer (0 = none)
//! stops_per_hour = 2.0           # random short stops per hour of driving (0 = none)
//! stop_seconds_min = 5.0         # a stop lasts between these (defaults 5 and 15)
//! stop_seconds_max = 15.0
//! ```
//!
//! ```toml
//! [[breakdown]]                  # optional, any number: a robot breaks down
//! manufacturer = "ACME"          # the robot (manufacturer and serial number)
//! serial = "R-001"
//! at = 600.0                     # seconds from the start of the run
//! repair_after = 300.0           # optional: repaired this long after (default: never)
//! ```
//!
//! A broken robot drops its order, stops where it is, takes no new order (error
//! `MOBILE_ROBOT_NOT_AVAILABLE`) and reports a FATAL `BREAKDOWN` error until repaired.
//!
//! ```toml
//! [[obstacle]]                   # optional, any number: a thing that is not a robot
//! id = "chair-1"
//! map = "L1"                     # the floor (map id of the layout)
//! x = 32.1                       # the centre (m), as in the layout
//! y = 40.0
//! diameter = 0.5                 # it is a circle
//! from = 300.0                   # optional: seconds from the start (default 0)
//! until = 420.0                  # optional: removed then (default: stays)
//! ```
//!
//! A robot stops for an obstacle in its protective field (with `safety_stop` on) and
//! goes on when it is removed. Where the order gives a corridor that fits, it asks
//! the controller (VDA 5050 `edgeRequest`) after 3 s and drives round instead, slowly
//! (`drive_round_speed`) and with its field on. The controller
//! does not know of obstacles otherwise. An obstacle that is due appears only when
//! no robot is on its spot or too close to stop. On a curve the straight field can
//! miss an obstacle.
//!
//! ```toml
//! [[walk]]                       # optional, any number: a route people walk
//! id = "ward"
//! map = "L1"                     # the floor (map id of the layout)
//! points = [[28.3, 18.2], [30.1, 18.2], [30.1, 40.0]]   # the line, (x, y) in m
//! per_hour = 30.0                # people who start it per hour, on average
//! speed = 1.2                    # m/s
//! stand = 60.0                   # optional: seconds at the last point (default 0)
//! diameter = 0.5                 # optional: m (default 0.5)
//! width = 2.5                    # optional: m they keep inside (default 2.5)
//! ```
//!
//! People come at random times (from the seed), walk the line, each a little to its
//! left or right and now and then crossing it, stand at its end and are gone. They
//! give way to robots and step around a standing one, and with `safety_stop` a
//! robot's protective field stops for them and a robot goes round one who stays on
//! its line, as round any thing (`botsim_sim::people`).
//!
//! With `[jobs]` a controller runs; the `botsim` command gives it the rules of
//! `policy` ([`Policy`]). The seed (above) fixes the random jobs, so a run is
//! repeatable.
//!
//! ```toml
//! [mqtt]                         # optional: the controller and the robots talk VDA 5050
//!                                # through an MQTT broker (`botsim` command)
//! host = "127.0.0.1"             # default
//! port = 1883                    # default
//! interface = "vda5050"          # default: first level of the topics
//! speed = 1.0                    # default: simulated seconds per real second, at most
//! fleet = "botsim"               # default: botsim's controller; "external": only the
//!                                # robots run, somebody else's controller drives them
//! version = "3.0.1"              # default; "2.1": the robots speak VDA 5050 2.1
//!                                # (topics v2), only with fleet = "external"
//! resend_after = 10.0            # optional: botsim's controller sends an order again that
//!                                # the robot's states do not show after this many seconds
//!
//! [[mqtt.outage]]                # optional, any number: a robot's connection is cut
//! manufacturer = "ACME"          # the robot
//! serial = "R-001"
//! at = 300.0                     # seconds from the start of the run
//! length = 60.0                  # seconds without a connection
//!
//! [[mqtt.loss]]                  # optional, any number: messages of a robot are lost
//! manufacturer = "ACME"          # the robot
//! serial = "R-001"
//! message = "order"              # "order", "instantActions" or "state"
//! at = 300.0                     # seconds from the start of the run
//! count = 1                      # default 1: how many messages are lost from `at` on
//! ```
//!
//! With `[mqtt]` a run is not repeatable: when a message arrives depends on the
//! broker and the computer. With `fleet = "botsim"` there must be a `[jobs]` section;
//! with `fleet = "external"` there is no `[jobs]` section, no door or lift (VDA 5050
//! has no way to command them), and no `zone_set`: the robots have only the zones the
//! other controller sends.

use std::collections::{BTreeMap, HashSet};
use std::fmt;
use std::num::{NonZeroU64, NonZeroUsize};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use botsim_model::area::{Area, AreaPolygon};
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_model::time::unix_ms_from_utc;
use botsim_model::zones::{check_zone, contains_point};
use botsim_sim::actions::{ActionTimes, ShelfLift};
use botsim_sim::battery::{Battery, BatterySpec};
use botsim_sim::disturbances::{Disturbances, StopSpec, check_duration_variation};
use botsim_sim::door::DoorSpec;
use botsim_sim::jobs::{JobGenerator, JobKind, KindRoute, Rng};
use botsim_sim::lift::{LiftSpec, LiftStop};
use botsim_sim::world::World;
use botsim_sim::zone_requests::ZoneRequestTiming;
use botsim_vda::zone_set_of_setup;
use serde::Deserialize;
use vda5050::factsheet::Factsheet;
use vda5050::zone_set::ZoneSet;
use vdma_lif::Lif;

/// How long `pick` and `drop` take if `[robot.action_times]` does not list them
/// (user decision S30).
pub const DEFAULT_PICK_DROP_SECONDS: f64 = 5.0;

/// How long one value of `[jobs] demand_per_hour` holds if `demand_period` is not
/// given: half an hour.
pub const DEFAULT_DEMAND_PERIOD_SECONDS: f64 = 1800.0;

/// A scenario's `policy`: the traffic rules of a run, who decides which robot may
/// go.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Policy {
    /// The bundled baseline rules.
    #[default]
    Baseline,
    /// The traffic module (`botsim-traffic`).
    Traffic,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub name: String,
    pub seed: u64,
    /// Simulated seconds.
    pub duration: f64,
    pub time_step: f64,
    pub start_time: toml::value::Datetime,
    pub lif: PathBuf,
    /// Optional VDA 5050 zone set (a JSON file with the `zoneSet` object, or a
    /// whole `zoneSet` message). It is loaded and checked; the robots react to its
    /// RELEASE zones only.
    #[serde(default)]
    pub zone_set: Option<PathBuf>,
    #[serde(rename = "robot")]
    pub robots: Vec<RobotGroup>,
    /// Without this section no jobs are created and no controller runs.
    #[serde(default)]
    pub jobs: Option<JobsConfig>,
    /// The `[[area]]` sections: areas whose edges cost more for the trips that do not need
    /// them (A1, see [`AreaSpec`]). None: the plain routes.
    #[serde(default, rename = "area")]
    pub areas: Vec<AreaSpec>,
    /// The `[waiting]` section (A12): the waiting places of the run. With it, every node
    /// that is not a waiting place, not a parking station, and not in a kept-clear
    /// `[[area]]` is kept clear: an idle robot there is sent to a waiting place (a fleet
    /// rule). None: no such rule; the kept-clear areas are the only ones.
    #[serde(default)]
    pub waiting: Option<WaitingSpec>,
    /// Seconds a cycle of robots waiting for each other must last to count as a
    /// deadlock; default 30 (S35).
    #[serde(default)]
    pub deadlock_timeout: Option<f64>,
    /// How long a message takes between the controller and a robot, in each
    /// direction, in seconds (S58): orders and answers arrive at the robot that
    /// long after they were sent, and the controller reads states that are that
    /// old. Rounded to whole time steps. Default 0 (instant).
    #[serde(default)]
    pub message_delay: Option<f64>,
    /// Debug option (S59): end the run at the step when the first deadlock is
    /// reported (after `deadlock_timeout`), so that the situation can be looked
    /// at. The result says so (`stopped_at_first_deadlock`) and `ticks` is the
    /// number of steps actually run. Default `false`.
    #[serde(default)]
    pub stop_at_first_deadlock: bool,
    /// The robots' onboard safety stop (S54): a robot brakes when another robot
    /// is in its protective field. Default `true`; `false` lets robots drive
    /// into each other (to test collision detection).
    #[serde(default = "yes")]
    pub safety_stop: bool,
    /// Robots drive through nodes without stopping where they can (S66): straight
    /// on, nothing to do at the node, the next edge released and free, not in
    /// front of a door or a lift. Default `true`; `false` makes every robot stop at
    /// every node (slower, as before S66).
    #[serde(default = "yes")]
    pub drive_through_nodes: bool,
    /// The fastest (m/s) a robot drives round a thing. Default 0.3
    /// ([`botsim_sim::swerve_requests::DRIVE_ROUND_SPEED`]); a slower robot keeps
    /// its own speed.
    #[serde(default)]
    pub drive_round_speed: Option<f64>,
    /// Route with load: metres added to the cost of an edge for each other robot
    /// that holds it or the node it ends at, as the traffic rules say, when a route
    /// is planned, so that an empty parallel lane is preferred to a busy one.
    /// Default 0 (the plain shortest route).
    #[serde(default)]
    pub route_load_weight: f64,
    /// Route with load, second part: metres added to the cost of an edge for each
    /// robot that has recently waited on the node it ends at (a moving average over
    /// 60 s). Default 0.
    #[serde(default)]
    pub route_wait_weight: f64,
    /// Swept-area reservation (baseline): a robot is released onto an edge only if
    /// no other robot holds an edge whose swept outline overlaps it or comes nearer
    /// than `conflict_clearance` (the conflict map of `botsim-space`, per pair of
    /// robot types). Default `true`; `false` reserves nodes and edges only. It needs
    /// the scenario file (the layout and factsheets are read again), so a scenario
    /// from text has none.
    #[serde(default = "yes")]
    pub conflict_reservation: bool,
    /// Charging power (W) of the stations of the layout whose `stationType` is
    /// `charger`; without it there are no chargers. A robot with a battery standing on
    /// the interaction node of such a station charges after `startCharging`.
    #[serde(default)]
    pub charger_power_w: Option<f64>,
    /// Baseline: a free robot whose charge is below this (percent) drives to a free
    /// charger and charges there. Default 25. Used only with `charger_power_w`.
    #[serde(default = "default_charge_low")]
    pub charge_low: f64,
    /// Energy rule (I1b): a robot takes a job only if its charge (percent) covers the
    /// trip to the pickup, pickup to drop, drop to the nearest charger, the work of the
    /// job and this reserve. Default 10. Used only with `charger_power_w` and robots
    /// that have a battery (`battery_wh`).
    #[serde(default = "default_charge_reserve")]
    pub charge_reserve: f64,
    /// The `[charge_break]` section: a daily charging break, see [`ChargeBreakSpec`].
    /// None (default): no break.
    #[serde(default)]
    pub charge_break: Option<ChargeBreakSpec>,
    /// Swept-area reservation: two bodies nearer than this (m), overlap included,
    /// conflict. Default 0.10; 0 keeps only overlaps of 5 cm or more.
    #[serde(default = "default_conflict_clearance")]
    pub conflict_clearance: f64,
    /// Who decides which robot may go. Default: the baseline rules. The `botsim`
    /// command goes by it; the run functions of its library do not read it, there
    /// the caller gives the rules (`botsim::summary`).
    #[serde(default)]
    pub policy: Policy,
    /// Traffic rules (`policy = "traffic"`) only: the claim horizon, how many nodes
    /// beyond the last released one a robot's route is taken into the passing order,
    /// at least 1. Default: no limit.
    #[serde(default)]
    pub claim_horizon: Option<NonZeroUsize>,
    /// Traffic rules only, with a claim horizon: no taken part ends inside a two-way
    /// single-lane stretch of the layout (it goes on to the way out, or ends before
    /// the way in). Default `false`; without a horizon the traffic rules refuse it.
    #[serde(default)]
    pub claim_whole_stretches: bool,
    /// The file the scenario was read from (set by [`Scenario::load`]).
    #[serde(skip)]
    pub source: Option<PathBuf>,
    /// Without this section nothing is disturbed.
    #[serde(default)]
    pub disturbances: Option<DisturbancesConfig>,
    /// The shelf heights, for robots with a `lift_speed`; see [`ShelvesConfig`].
    #[serde(default)]
    pub shelves: Option<ShelvesConfig>,
    /// Lifts (peripherals with their own command port); see [`LiftConfig`].
    #[serde(default, rename = "lift")]
    pub lifts: Vec<LiftConfig>,
    /// Doors (peripherals with their own command port); see [`DoorConfig`].
    #[serde(default, rename = "door")]
    pub doors: Vec<DoorConfig>,
    /// Breakdowns of single robots; see [`BreakdownConfig`].
    #[serde(default, rename = "breakdown")]
    pub breakdowns: Vec<BreakdownConfig>,
    /// Things on the floors that are not robots; see [`ObstacleConfig`].
    #[serde(default, rename = "obstacle")]
    pub obstacles: Vec<ObstacleConfig>,
    /// The routes people walk; see [`WalkConfig`].
    #[serde(default, rename = "walk")]
    pub walks: Vec<WalkConfig>,
    /// The `[mqtt]` section: see [`MqttSpec`]. None: no broker.
    #[serde(default)]
    pub mqtt: Option<MqttSpec>,
}

/// The `[mqtt]` section: the MQTT broker the controller and the robots talk VDA 5050
/// through. The `botsim` command goes by it; the run functions of its library do not
/// read it (as [`Scenario::policy`]).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MqttSpec {
    pub host: String,
    pub port: u16,
    /// The `interfaceName` level the topics start with.
    pub interface: String,
    /// The run goes at most this much faster than real time.
    pub speed: f64,
    /// Whose fleet controller drives the robots.
    pub fleet: FleetController,
    /// The VDA 5050 version the robots speak.
    pub version: MqttVersion,
    /// `[[mqtt.outage]]`: times a robot has no connection to the broker.
    #[serde(rename = "outage")]
    pub outages: Vec<OutageConfig>,
    /// botsim's own controller sends an order or update again when the robot's states
    /// have not shown it after this many seconds; `None`: never.
    pub resend_after: Option<f64>,
    /// `[[mqtt.loss]]`: single messages of a robot that are lost.
    #[serde(rename = "loss")]
    pub losses: Vec<LossConfig>,
}

/// An `[[mqtt.loss]]` section: from a time on, the next `count` messages of one kind
/// to or from a robot are lost. The connection stays; the broker never delivers them.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LossConfig {
    /// The robot's `manufacturer` and serial number (e.g. `ACME` and `R-001`).
    pub manufacturer: String,
    pub serial: String,
    /// Which messages are lost.
    pub message: LostMessage,
    /// Seconds from the start of the run.
    pub at: f64,
    /// How many messages are lost (default 1).
    #[serde(default = "one")]
    pub count: u32,
}

fn one() -> u32 {
    1
}

/// The kind of message an `[[mqtt.loss]]` loses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum LostMessage {
    /// An order (or order update) to the robot.
    #[serde(rename = "order")]
    Order,
    /// An instant action to the robot.
    #[serde(rename = "instantActions")]
    InstantActions,
    /// A state from the robot.
    #[serde(rename = "state")]
    State,
}

/// An `[[mqtt.outage]]` section: a robot's connection to the broker is cut at a
/// time and made again after a length of time. The robot goes on with its order
/// meanwhile; it hears and says nothing, and the broker sends its last will
/// (`CONNECTION_BROKEN`).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutageConfig {
    /// The robot's `manufacturer` and serial number (e.g. `ACME` and `R-001`).
    pub manufacturer: String,
    pub serial: String,
    /// Seconds from the start of the run.
    pub at: f64,
    /// Seconds the connection stays cut.
    pub length: f64,
}

/// The VDA 5050 version of a run through a broker.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
pub enum MqttVersion {
    /// botsim's own.
    #[default]
    #[serde(rename = "3.0.1")]
    V301,
    /// 2.1, converted at the broker; only for somebody else's controller.
    #[serde(rename = "2.1")]
    V21,
}

/// Whose fleet controller drives the robots of a run through a broker.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FleetController {
    /// botsim's own, with the jobs of `[jobs]`.
    #[default]
    Botsim,
    /// Somebody else's: only the robots run.
    External,
}

impl Default for MqttSpec {
    fn default() -> MqttSpec {
        MqttSpec {
            host: "127.0.0.1".to_string(),
            port: 1883,
            interface: "vda5050".to_string(),
            speed: 1.0,
            fleet: FleetController::Botsim,
            version: MqttVersion::V301,
            outages: Vec::new(),
            resend_after: None,
            losses: Vec::new(),
        }
    }
}

impl MqttSpec {
    fn check(&self) -> Result<(), ScenarioError> {
        if self.host.is_empty() {
            return invalid("[mqtt] host must not be empty".into());
        }
        if self.port == 0 {
            return invalid("[mqtt] port must not be 0".into());
        }
        if self.interface.is_empty() || self.interface.contains(['/', '+', '#', '$']) {
            return invalid(format!(
                "[mqtt] interface must be a topic level without / + # $, got '{}'",
                self.interface
            ));
        }
        if self.version == MqttVersion::V21 && self.fleet != FleetController::External {
            return invalid(
                "[mqtt] version = \"2.1\" needs fleet = \"external\": botsim's controller \
                 speaks 3.0.1"
                    .into(),
            );
        }
        for (i, o) in self.outages.iter().enumerate() {
            if !(o.at.is_finite() && o.at >= 0.0) {
                return invalid(format!(
                    "[[mqtt.outage]] {}: at must be 0 or more, got {}",
                    i + 1,
                    o.at
                ));
            }
            positive(&format!("[[mqtt.outage]] {} length", i + 1), o.length)?;
        }
        if let Some(s) = self.resend_after {
            positive("[mqtt] resend_after", s)?;
        }
        for (i, l) in self.losses.iter().enumerate() {
            if !(l.at.is_finite() && l.at >= 0.0) {
                return invalid(format!(
                    "[[mqtt.loss]] {}: at must be 0 or more, got {}",
                    i + 1,
                    l.at
                ));
            }
            if l.count == 0 {
                return invalid(format!("[[mqtt.loss]] {}: count must be 1 or more", i + 1));
            }
        }
        positive("[mqtt] speed", self.speed)
    }
}

/// A charging robot gets jobs again from this charge (percent), or from `charge_low`
/// if that is higher.
pub const CHARGE_HIGH: f64 = 80.0;

/// The `[charge_break]` section: in these hours of each day (the clock of
/// `start_time`) a free robot below `below` goes to a free charger, also when jobs are
/// waiting. Needs `charger_power_w`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChargeBreakSpec {
    /// Start of the break, "HH:MM".
    pub from: String,
    /// End of the break, "HH:MM", later the same day than `from`.
    pub to: String,
    /// Percent of charge: above `charge_low`, at most [`CHARGE_HIGH`].
    pub below: f64,
}

/// "HH:MM" as milliseconds after midnight.
fn time_of_day_ms(name: &str, text: &str) -> Result<i64, ScenarioError> {
    let two_digits = |s: &str, end: i64| {
        (s.len() == 2 && s.bytes().all(|b| b.is_ascii_digit()))
            .then(|| s.parse::<i64>().ok())
            .flatten()
            .filter(|&v| v < end)
    };
    text.split_once(':')
        .and_then(|(h, m)| Some((two_digits(h, 24)? * 60 + two_digits(m, 60)?) * 60_000))
        .map_or_else(
            || {
                invalid(format!(
                    "{name} must be a time of day \"HH:MM\", got \"{text}\""
                ))
            },
            Ok,
        )
}

/// The `[shelves]` section: the stations of the layout whose `stationType` is
/// `shelf` are at shelves, and a robot with a `lift_speed` takes longer for a
/// `pick` or `drop` there. The height is drawn evenly between the two for each
/// job (see `botsim_sim::actions::ShelfLift`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShelvesConfig {
    /// Height (m) of the lowest shelf: there the lift takes no time.
    pub min_height: f64,
    /// Height (m) of the highest shelf.
    pub max_height: f64,
}

/// A `[[door]]` section (S50): a door that guards layout edges. The door model
/// is in `botsim_sim::door`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DoorConfig {
    pub id: String,
    /// The `edgeId`s that lead through the door (at least one, e.g. both
    /// directions of the passage).
    pub edges: Vec<String>,
    /// How wide the passage is (metres); a robot wider than this cannot pass
    /// (its order with such an edge is refused). Default: any robot.
    #[serde(default)]
    pub passage_width: Option<f64>,
    pub open_seconds: f64,
    pub close_seconds: f64,
    /// The door releases itself after being open this long; without it the door
    /// stays open until the controller releases it.
    #[serde(default)]
    pub hold_seconds: Option<f64>,
}

/// A `[[breakdown]]` section: a robot breaks down at a time (see
/// `botsim_sim::world::World::add_breakdown`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BreakdownConfig {
    /// The robot's `manufacturer` and serial number (e.g. `ACME` and `R-001`).
    pub manufacturer: String,
    pub serial: String,
    /// Seconds from the start of the run.
    pub at: f64,
    /// Seconds after the breakdown until the robot is repaired; without it the
    /// robot stays broken.
    #[serde(default)]
    pub repair_after: Option<f64>,
}

/// An `[[obstacle]]` section: a circle on a floor that robots stop for (see
/// `botsim_sim::obstacle`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObstacleConfig {
    pub id: String,
    /// The map id (floor) of the layout.
    pub map: String,
    pub x: f64,
    pub y: f64,
    /// Metres.
    pub diameter: f64,
    /// Seconds from the start of the run.
    #[serde(default)]
    pub from: f64,
    /// Seconds from the start at which it is removed; without it it stays.
    #[serde(default)]
    pub until: Option<f64>,
}

/// A `[[walk]]` section: a route people walk on a floor (see `botsim_sim::people`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WalkConfig {
    pub id: String,
    /// The map id (floor) of the layout.
    pub map: String,
    /// `[[x, y], ...]` in metres, from where they come to where they go.
    pub points: Vec<(f64, f64)>,
    /// People who start this walk per hour, on average.
    pub per_hour: f64,
    /// Metres per second.
    pub speed: f64,
    /// Seconds a person stands at the last point before they are gone.
    #[serde(default)]
    pub stand: f64,
    /// Metres.
    #[serde(default = "person_diameter")]
    pub diameter: f64,
    /// The width people keep inside, around the line, metres.
    #[serde(default = "walk_width")]
    pub width: f64,
}

/// The width of a walk without `width` (assumed). It leaves a person room, inside
/// it, to get past a robot up to about 1.2 m across that stands near their line.
fn walk_width() -> f64 {
    2.5
}

/// The size of a person without `diameter` (assumed).
fn person_diameter() -> f64 {
    0.5
}

/// A `[[lift]]` section: a lift between maps (floors). The lift model is in
/// `botsim_sim::lift`; robots ride it between its `stops`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiftConfig {
    pub id: String,
    /// The maps (`mapId`) the lift stops at, lowest floor first; at least two.
    pub floors: Vec<String>,
    /// The names of the cabin's doors (S45), e.g. `["front", "rear"]` for a
    /// through-cabin. Default: one door, `front`. Only one door is open at a time.
    #[serde(default = "one_door")]
    pub doors: Vec<String>,
    /// Where robots get in and out (S46), e.g.
    /// `stops = [{ node = "N2" }, { node = "N102", door = "rear" }]`. The floor of
    /// a stop is the map of its node. A layout edge between two stops of the lift
    /// is a ride. Without stops no robot can ride the lift.
    #[serde(default)]
    pub stops: Vec<LiftStopConfig>,
    /// The map the cabin starts at (default: the first floor).
    #[serde(default)]
    pub start_floor: Option<String>,
    /// Seconds for the cabin to pass one floor.
    pub travel_seconds_per_floor: f64,
    pub door_open_seconds: f64,
    pub door_close_seconds: f64,
    /// The door closes by itself after being open this long; without it the
    /// door stays open until the controller releases it.
    #[serde(default)]
    pub door_hold_seconds: Option<f64>,
}

/// A stop of a lift: the node where robots get in and out, and the door that
/// opens there.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiftStopConfig {
    /// A `nodeId` of the layout, on one of the lift's floors.
    pub node: String,
    /// The door that opens at this stop (default: the lift's first door).
    #[serde(default)]
    pub door: Option<String>,
    /// A waiting node (lay-by) on the same map, off the lane to the stop (S49):
    /// the baseline controller routes robots through it and parks them there
    /// while the lift is busy.
    #[serde(default)]
    pub waiting: Option<String>,
}

/// The `[disturbances]` section (S36). Seeded by the scenario seed.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DisturbancesConfig {
    /// Switch: `false` keeps the values below in the file but turns them off.
    #[serde(default = "yes")]
    pub enabled: bool,
    /// Each robot's top speed is lowered by a random share of at most this
    /// (0.05 = up to 5 %); from 0 up to, not including, 1.
    #[serde(default)]
    pub speed_variation: f64,
    /// Every action (`pick`, `drop`, …) takes up to this much longer, drawn at
    /// random per action (S38): 0.2 = up to 20 %; 0 = none.
    #[serde(default)]
    pub action_variation: f64,
    /// Random short stops (S37): average number per hour of driving; 0 = none.
    #[serde(default)]
    pub stops_per_hour: f64,
    /// Length of a stop, drawn between these (seconds).
    #[serde(default = "default_stop_min")]
    pub stop_seconds_min: f64,
    #[serde(default = "default_stop_max")]
    pub stop_seconds_max: f64,
}

fn default_stop_min() -> f64 {
    5.0
}

fn default_stop_max() -> f64 {
    15.0
}

fn yes() -> bool {
    true
}

fn default_conflict_clearance() -> f64 {
    0.10
}

fn default_charge_low() -> f64 {
    25.0
}

fn default_charge_reserve() -> f64 {
    10.0
}

fn one_door() -> Vec<String> {
    vec!["front".to_string()]
}

/// The `[waiting]` section (A12): the layout's node ids of the waiting places of the run.
/// See [`Scenario::waiting`].
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaitingSpec {
    /// The waiting places, by layout node id (at least one).
    pub nodes: Vec<String>,
}

/// An `[[area]]` section (A1): the edges that start or end at one of the `nodes` cost
/// `factor` times as much in a route of a robot that is not charging (a job leg whose
/// pickup or drop is in the area pays nothing for that leg, and a charging trip pays
/// nothing). The factor is at least 1.0; 1.0 is no change. A node id that the layout
/// does not have is an error: nothing is loaded.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AreaSpec {
    /// The name, for the error messages.
    pub name: String,
    /// Gone (A12): areas are polygons now. Given, it is an error that says so.
    #[serde(default)]
    pub nodes: Option<Vec<String>>,
    /// The shape of the area (A12): polygons in metres, each a list of corners `[x, y]`
    /// (at least 3, no zero side, not crossing itself). The nodes inside (border included)
    /// are the area's nodes.
    #[serde(default)]
    pub polygons: Vec<Vec<[f64; 2]>>,
    /// The map the polygons are on, by its name in the layout. May be left out when the
    /// layout has one map.
    #[serde(default)]
    pub map: Option<String>,
    /// The factor of the cost of an edge in the area; default 1.0.
    #[serde(default = "no_change")]
    pub factor: f64,
    /// Kept clear (W1): an idle robot in the area (no task, not charging, or waiting for
    /// a charger there) is sent to a waiting place outside every kept-clear area, and
    /// waits there. Default false.
    #[serde(default)]
    pub keep_clear: bool,
    /// The waiting places of a kept-clear area, by node id; default: the nodes outside
    /// every kept-clear area that are not on a one-way through lane. Needs `keep_clear`.
    #[serde(default)]
    pub wait_nodes: Vec<String>,
}

fn no_change() -> f64 {
    1.0
}

impl AreaSpec {
    /// The polygons of the area on its map, checked, and the nodes inside them (A12). An
    /// error names the polygon. An area with no node inside gets a warning on stderr and
    /// no nodes.
    fn shape(&self, graph: &Graph) -> Result<(Vec<NodeIdx>, Vec<AreaPolygon>), String> {
        if self.polygons.is_empty() {
            return Err("it has no polygons".into());
        }
        let map = match &self.map {
            Some(name) => graph
                .maps
                .iter()
                .position(|m| m == name)
                .ok_or_else(|| format!("the layout has no map '{name}'"))?,
            None if graph.maps.len() == 1 => 0,
            None => {
                return Err(format!(
                    "the layout has {} maps: give 'map' to say which one",
                    graph.maps.len()
                ));
            }
        };
        let mut polygons = Vec::with_capacity(self.polygons.len());
        for (k, poly) in self.polygons.iter().enumerate() {
            let corners: Vec<(f64, f64)> = poly.iter().map(|p| (p[0], p[1])).collect();
            let id = format!("{} polygon {}", self.name, k + 1);
            check_zone(&id, &corners, None).map_err(|e| format!("polygon {}: {e}", k + 1))?;
            polygons.push(AreaPolygon { map, corners });
        }
        let nodes: Vec<NodeIdx> = graph
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| {
                n.map == map
                    && polygons
                        .iter()
                        .any(|p| contains_point(&p.corners, n.x, n.y))
            })
            .map(|(i, _)| i)
            .collect();
        if nodes.is_empty() {
            eprintln!(
                "warning: area '{}' has no node inside its polygons",
                self.name
            );
        }
        Ok((nodes, polygons))
    }

    /// The area with its nodes found in `graph`.
    fn resolve(&self, graph: &Graph) -> Result<Area, ScenarioError> {
        let invalid =
            |what: String| ScenarioError::Invalid(format!("area '{}': {what}", self.name));
        if self.nodes.is_some() {
            return Err(invalid(
                "areas are polygons now: the 'nodes' key is gone; give \
                 'polygons = [[[x, y], ...], ...]' in metres instead"
                    .into(),
            ));
        }
        let (nodes, polygons) = self.shape(graph).map_err(&invalid)?;
        if !(self.factor.is_finite() && self.factor >= 1.0) {
            return Err(invalid(format!(
                "the factor must be 1.0 or more, not {}",
                self.factor
            )));
        }
        if !self.keep_clear && !self.wait_nodes.is_empty() {
            return Err(invalid("wait_nodes needs keep_clear = true".into()));
        }
        let find = |id: &String| {
            graph
                .node_idx(id)
                .ok_or_else(|| invalid(format!("the layout has no node '{id}'")))
        };
        let wait_nodes = self
            .wait_nodes
            .iter()
            .map(find)
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Area {
            nodes,
            polygons,
            factor: self.factor,
            keep_clear: self.keep_clear,
            wait_nodes,
        })
    }
}

/// The `[jobs]` section: random transport jobs between the listed nodes or
/// stations, handled by the baseline controller.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JobsConfig {
    /// Average number of new jobs per simulated hour, the same all run long. Give
    /// this or `demand_per_hour`.
    #[serde(default)]
    pub rate_per_hour: Option<f64>,
    /// Instead of `rate_per_hour`: the average new jobs per hour in each period of
    /// `demand_period` seconds, from the start of the run. The list must cover
    /// `duration`. The summary then has figures per period.
    #[serde(default)]
    pub demand_per_hour: Vec<f64>,
    /// Seconds one value of `demand_per_hour` holds for (default 1800), a whole
    /// number of time steps.
    #[serde(default)]
    pub demand_period: Option<f64>,
    /// Node ids where jobs start and end (at least two different ones).
    #[serde(default)]
    pub nodes: Vec<String>,
    /// Station ids (LIF `stationId`) where jobs start and end (S60): a job goes
    /// from one station to another, to one of their interaction nodes. Use
    /// `nodes` **or** `stations`. With neither, jobs go between all the stations
    /// of the layout.
    #[serde(default)]
    pub stations: Vec<String>,
    /// Station ids where jobs are picked up; with `drop_stations`, instead of
    /// `nodes` and `stations`: a job goes from one of these stations to one of the
    /// drop stations.
    #[serde(default)]
    pub pickup_stations: Vec<String>,
    /// Station ids where those jobs are dropped (none of them a pickup station).
    #[serde(default)]
    pub drop_stations: Vec<String>,
    /// With `pickup_stations` and `drop_stations`: also make jobs the other way
    /// round (picked up at a drop station, dropped at a pickup station), with equal
    /// chance. Default `false`.
    #[serde(default)]
    pub both_directions: bool,
    /// Kinds of job with their shares (J1): a job is first of one kind (drawn with the
    /// shares, which add up to 100), then from its pickup to its drop as the kind says.
    /// Use with `stations` or without (see [`JobKindConfig`]), not with `nodes`,
    /// `pickup_stations` or `drop_stations`. Empty: the jobs as before.
    #[serde(default)]
    pub kinds: Vec<JobKindConfig>,
    /// With robots that have several `trays`: a trip is made of this many of the
    /// oldest waiting jobs at most. At least 1; default: of all waiting jobs.
    #[serde(default)]
    pub trip_window: Option<usize>,
}

/// One kind of job in `[[jobs.kinds]]`: `share` in percent, `from` and `to` the station
/// ids where its jobs are picked up and dropped (both, or neither: neither draws between
/// the stations of `stations`, as the jobs without kinds). `name` is for the messages.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JobKindConfig {
    #[serde(default)]
    pub name: String,
    pub share: f64,
    #[serde(default)]
    pub from: Option<Vec<String>>,
    #[serde(default)]
    pub to: Option<Vec<String>>,
}

/// The `start_heading` of a robot group: an angle in radians for all robots, or
/// `"road"` to face along the road that leaves the start node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StartHeading {
    Angle(f64),
    Road,
}

impl Default for StartHeading {
    fn default() -> Self {
        StartHeading::Angle(0.0)
    }
}

impl<'de> Deserialize<'de> for StartHeading {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Raw {
            Angle(f64),
            Text(String),
        }
        match Raw::deserialize(d)? {
            Raw::Angle(a) => Ok(StartHeading::Angle(a)),
            Raw::Text(t) if t == "road" => Ok(StartHeading::Road),
            Raw::Text(t) => Err(serde::de::Error::custom(format!(
                "start_heading must be a number or \"road\", not \"{t}\""
            ))),
        }
    }
}

/// The heading (radians) a robot of type (`manufacturer`, `series`) starts with on
/// `node` so that it faces along the road: the direction at the start of the first
/// edge in the layout that leaves the node and that the type may drive (an edge
/// between maps comes last). `None` if no such edge leaves the node.
pub fn road_heading(
    graph: &botsim_model::graph::Graph,
    node: botsim_model::graph::NodeIdx,
    manufacturer: &str,
    series: &str,
) -> Option<f64> {
    let robot_type = graph.type_idx(manufacturer, series);
    let usable = |e: &&botsim_model::graph::EdgeIdx| graph.edge_allows(**e, robot_type);
    let edges = graph.out_edges(node);
    let e = edges
        .iter()
        .filter(usable)
        .find(|&&e| !graph.edges[e].map_transition)
        .or_else(|| edges.iter().find(usable))?;
    Some(graph.edge_directions(*e, robot_type).0)
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotGroup {
    pub manufacturer: String,
    pub serial_prefix: String,
    pub factsheet: PathBuf,
    pub start_nodes: Vec<String>,
    /// How the robots of the group face at the start: a number (radians, 0 = east,
    /// the same for all) or `"road"` (each faces along the first road that leaves
    /// its start node and that its type may drive; see [`road_heading`]). Default 0.
    #[serde(default)]
    pub start_heading: StartHeading,
    /// One heading (radians) for each start node, in the same order; instead of
    /// `start_heading` when it is not empty. Must have as many entries as
    /// `start_nodes`.
    #[serde(default)]
    pub start_headings: Vec<f64>,
    pub action_time: f64,
    #[serde(default)]
    pub action_times: BTreeMap<String, f64>,
    /// Top speed (m/s) while a robot carries a load, from a finished `pick` to the
    /// next finished `drop`; the factsheet's `maximumSpeed` is the speed without a
    /// load. Above 0 and not above `maximumSpeed`. Default: no difference.
    #[serde(default)]
    pub loaded_speed: Option<f64>,
    /// How many totes a robot carries: with more than one, a trip takes several jobs
    /// that share a station (see `[jobs] trip_window` and `docs/rules.md` §8). At
    /// least 1; default 1, one job per trip.
    #[serde(default)]
    pub trays: Option<usize>,
    /// How fast (m/s) the fork goes up and down the mast; needs `[shelves]`.
    /// Default: no time for the lift.
    #[serde(default)]
    pub lift_speed: Option<f64>,
    /// When these robots request a RELEASE zone (S41): `"on_release"` (default,
    /// when the edge that enters the zone is released) or `"on_horizon"` (as soon
    /// as it is in the order). A real fleet may contain both kinds.
    #[serde(default)]
    pub zone_requests: ZoneRequestsWhen,
    /// Battery capacity (Wh). Without it the robots of the group have no battery
    /// model (they report 100 % for ever); the other battery settings need it.
    #[serde(default)]
    pub battery_wh: Option<f64>,
    /// Energy used per metre driven (Wh/m); default 0.
    #[serde(default)]
    pub drive_wh_per_m: Option<f64>,
    /// Power while standing, rotating or waiting (W); default 0.
    #[serde(default)]
    pub idle_w: Option<f64>,
    /// Power while an action runs at a node (W); default 0.
    #[serde(default)]
    pub work_w: Option<f64>,
    /// The charge at the start, percent: a number (the same for all robots of the
    /// group) or a range `[low, high]` from which each robot gets a random value
    /// (drawn from the scenario seed: the same seed gives the same charges). Default
    /// 100. A random start keeps the robots from reaching a charge limit together.
    #[serde(default)]
    pub start_charge: Option<StartCharge>,
}

impl RobotGroup {
    /// The battery of this group: `None` without `battery_wh`; the text says why
    /// the settings cannot be used.
    pub fn battery_spec(&self) -> Result<Option<BatterySpec>, String> {
        let Some(capacity_wh) = self.battery_wh else {
            if self.drive_wh_per_m.is_some()
                || self.idle_w.is_some()
                || self.work_w.is_some()
                || self.start_charge.is_some()
            {
                return Err("battery settings need battery_wh".to_string());
            }
            return Ok(None);
        };
        let spec = BatterySpec {
            capacity_wh,
            drive_wh_per_m: self.drive_wh_per_m.unwrap_or(0.0),
            idle_w: self.idle_w.unwrap_or(0.0),
            work_w: self.work_w.unwrap_or(0.0),
        };
        spec.check().map_err(|e| e.to_string())?;
        if let Some(StartCharge(lo, hi)) = self.start_charge
            && !(lo.is_finite() && hi.is_finite() && 0.0 <= lo && lo <= hi && hi <= 100.0)
        {
            return Err(format!(
                "start_charge must be 0 to 100 percent, low not above high, got [{lo}, {hi}]"
            ));
        }
        Ok(Some(spec))
    }
}

/// The battery of a robot type for the energy rule (I1b), from [`Scenario::energy_types`].
#[derive(Debug, Clone, PartialEq)]
pub struct EnergyType {
    /// The manufacturer (of the robot group).
    pub manufacturer: String,
    /// The series name of the factsheet.
    pub series: String,
    /// Capacity (Wh).
    pub capacity_wh: f64,
    /// Energy per metre driven (Wh/m).
    pub drive_wh_per_m: f64,
    /// Power of the work (W).
    pub work_w: f64,
    /// Seconds of pick and drop of one transport job.
    pub work_seconds: f64,
}

/// `start_charge`: a percent range; a single number is the range with both ends equal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartCharge(pub f64, pub f64);

impl<'de> Deserialize<'de> for StartCharge {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Raw {
            One(f64),
            Range([f64; 2]),
        }
        Ok(match Raw::deserialize(d)? {
            Raw::One(v) => StartCharge(v, v),
            Raw::Range([lo, hi]) => StartCharge(lo, hi),
        })
    }
}

/// The two values of `zone_requests` in a `[[robot]]` group.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ZoneRequestsWhen {
    #[default]
    OnRelease,
    OnHorizon,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ScenarioError {
    /// A file could not be read.
    Read { path: PathBuf, message: String },
    /// The file is not valid TOML / has wrong or unknown keys.
    Parse(String),
    /// A value is not allowed (the text says which and why).
    Invalid(String),
    /// A referenced file (layout or factsheet) is not usable.
    Input { path: PathBuf, message: String },
}

impl fmt::Display for ScenarioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ScenarioError::Read { path, message } => {
                write!(f, "cannot read {}: {message}", path.display())
            }
            ScenarioError::Parse(m) => write!(f, "scenario: {m}"),
            ScenarioError::Invalid(m) => write!(f, "scenario: {m}"),
            ScenarioError::Input { path, message } => write!(f, "{}: {message}", path.display()),
        }
    }
}

impl std::error::Error for ScenarioError {}

fn invalid<T>(text: String) -> Result<T, ScenarioError> {
    Err(ScenarioError::Invalid(text))
}

fn positive(name: &str, v: f64) -> Result<(), ScenarioError> {
    if v.is_finite() && v > 0.0 {
        Ok(())
    } else {
        invalid(format!("{name} must be a finite number > 0, got {v}"))
    }
}

fn non_negative(name: &str, v: f64) -> Result<(), ScenarioError> {
    if v.is_finite() && v >= 0.0 {
        Ok(())
    } else {
        invalid(format!("{name} must be a finite number >= 0, got {v}"))
    }
}

impl Scenario {
    /// Parse and check the scenario text (no other file is read).
    pub fn from_toml(text: &str) -> Result<Scenario, ScenarioError> {
        let s: Scenario = toml::from_str(text).map_err(|e| ScenarioError::Parse(e.to_string()))?;
        s.check()?;
        Ok(s)
    }

    /// Read and parse a scenario file.
    pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
        let text = read(path)?;
        let mut s = Scenario::from_toml(&text)?;
        s.source = Some(path.to_path_buf());
        Ok(s)
    }

    fn check(&self) -> Result<(), ScenarioError> {
        positive("duration", self.duration)?;
        positive("time_step", self.time_step)?;
        if let Some(v) = self.drive_round_speed {
            positive("drive_round_speed", v)?;
        }
        if !(self.charge_low.is_finite() && (0.0..=100.0).contains(&self.charge_low)) {
            return invalid(format!(
                "charge_low must be 0 to 100 percent, got {}",
                self.charge_low
            ));
        }
        if !(self.charge_reserve.is_finite() && (0.0..=100.0).contains(&self.charge_reserve)) {
            return invalid(format!(
                "charge_reserve must be 0 to 100 percent, got {}",
                self.charge_reserve
            ));
        }
        if let Some(t) = self.deadlock_timeout {
            positive("deadlock_timeout", t)?;
        }
        if let Some(d) = self.message_delay
            && !(d.is_finite() && d >= 0.0)
        {
            return invalid(format!(
                "message_delay must be a finite number >= 0, got {d}"
            ));
        }
        self.disturbances()?; // checks the values
        self.charge_break()?; // checks the values
        if let Some(mqtt) = &self.mqtt {
            mqtt.check()?;
            if mqtt.fleet == FleetController::External {
                let not = [
                    ("[jobs]", self.jobs.is_some()),
                    ("[[door]]", !self.doors.is_empty()),
                    ("[[lift]]", !self.lifts.is_empty()),
                    ("zone_set", self.zone_set.is_some()),
                ];
                if let Some((section, _)) = not.iter().find(|(_, present)| *present) {
                    return invalid(format!("[mqtt] fleet = \"external\" cannot have {section}"));
                }
            }
        }
        self.start_unix_ms()?;
        if let Some(j) = &self.jobs {
            self.check_demand(j)?;
            if j.trip_window == Some(0) {
                return invalid("[jobs] trip_window must be at least 1".into());
            }
            if !j.nodes.is_empty() && !j.stations.is_empty() {
                return invalid("[jobs] use nodes or stations, not both".into());
            }
            if !j.nodes.is_empty() && j.nodes.len() < 2 {
                return invalid("[jobs] nodes needs at least two nodes".into());
            }
            if !j.pickup_stations.is_empty() || !j.drop_stations.is_empty() {
                if j.pickup_stations.is_empty() || j.drop_stations.is_empty() {
                    return invalid("[jobs] pickup_stations and drop_stations go together".into());
                }
                if !j.nodes.is_empty() || !j.stations.is_empty() {
                    return invalid(
                        "[jobs] use pickup_stations and drop_stations without nodes or stations"
                            .into(),
                    );
                }
                if let Some(s) = j
                    .pickup_stations
                    .iter()
                    .find(|s| j.drop_stations.contains(s))
                {
                    return invalid(format!(
                        "[jobs] station \"{s}\" is both a pickup and a drop station"
                    ));
                }
            } else if j.both_directions {
                return invalid(
                    "[jobs] both_directions needs pickup_stations and drop_stations".into(),
                );
            }
            if !j.kinds.is_empty() {
                if !j.nodes.is_empty()
                    || !j.pickup_stations.is_empty()
                    || !j.drop_stations.is_empty()
                {
                    return invalid(
                        "[jobs] kinds go with stations, not with nodes, pickup_stations or drop_stations"
                            .into(),
                    );
                }
                let label = |i: usize, k: &JobKindConfig| {
                    if k.name.is_empty() {
                        format!("kind {}", i + 1)
                    } else {
                        format!("kind \"{}\"", k.name)
                    }
                };
                for (i, k) in j.kinds.iter().enumerate() {
                    if !(k.share.is_finite() && k.share >= 0.0) {
                        return invalid(format!(
                            "[jobs] {} share must be a finite number >= 0, got {}",
                            label(i, k),
                            k.share
                        ));
                    }
                    if k.from.is_some() != k.to.is_some() {
                        return invalid(format!(
                            "[jobs] {} needs both from and to, or neither",
                            label(i, k)
                        ));
                    }
                }
                let total: f64 = j.kinds.iter().map(|k| k.share).sum();
                if (total - 100.0).abs() > 1e-6 {
                    return invalid(format!(
                        "[jobs] the kinds' shares must add up to 100, they add up to {total}"
                    ));
                }
            }
        }
        if self.robots.is_empty() {
            return invalid("at least one [[robot]] group is needed".into());
        }
        for (i, g) in self.robots.iter().enumerate() {
            let at = |what: &str| format!("robot group {}: {what}", i + 1);
            if g.start_nodes.is_empty() {
                return invalid(at("start_nodes is empty"));
            }
            if let StartHeading::Angle(a) = g.start_heading
                && !a.is_finite()
            {
                return invalid(at("start_heading must be a finite number"));
            }
            if !g.start_headings.is_empty() && g.start_headings.len() != g.start_nodes.len() {
                return invalid(at("start_headings needs one entry for each start node"));
            }
            if g.start_headings.iter().any(|a| !a.is_finite()) {
                return invalid(at("start_headings must be finite numbers"));
            }
            g.battery_spec()
                .map_err(|m| ScenarioError::Invalid(at(&m)))?;
            non_negative(&at("action_time"), g.action_time)?;
            if let Some(v) = g.loaded_speed {
                positive(&at("loaded_speed"), v)?;
            }
            if g.trays == Some(0) {
                return invalid(at("trays must be at least 1"));
            }
            for (t, v) in &g.action_times {
                non_negative(&at(&format!("action_times.{t}")), *v)?;
            }
            if let Some(v) = g.lift_speed {
                positive(&at("lift_speed"), v)?;
                if self.shelves.is_none() {
                    return invalid(at("lift_speed needs a [shelves] section"));
                }
            }
        }
        if let Some(s) = &self.shelves {
            non_negative("[shelves] min_height", s.min_height)?;
            non_negative("[shelves] max_height", s.max_height)?;
            if s.min_height > s.max_height {
                return invalid("[shelves] min_height is above max_height".into());
            }
            if self.robots.iter().all(|g| g.lift_speed.is_none()) {
                return invalid("[shelves] but no robot group has a lift_speed".into());
            }
        }
        Ok(())
    }

    /// Seconds the lift of a robot of group `g` takes up and down for the highest
    /// shelf; `None` for a group without a lift.
    fn highest_lift_seconds(&self, g: &RobotGroup) -> Option<f64> {
        let s = self.shelves.as_ref()?;
        Some(2.0 * (s.max_height - s.min_height) / g.lift_speed?)
    }

    /// The generator of the `[[jobs.kinds]]` of the `[jobs]` section: each kind with its
    /// share, from its stations to its stations (or, without `from` and `to`, between
    /// the stations of `stations`, or of all the layout, as the jobs without kinds).
    fn job_kinds_generator(
        &self,
        graph: &Graph,
        j: &JobsConfig,
    ) -> Result<JobGenerator, ScenarioError> {
        let places_of = |ids: &[String]| -> Result<Vec<Vec<_>>, ScenarioError> {
            ids.iter()
                .map(|id| {
                    graph
                        .station_idx(id)
                        .map(|s| graph.stations[s].interaction_nodes.clone())
                        .ok_or_else(|| {
                            ScenarioError::Invalid(format!(
                                "[jobs] station \"{id}\" is not in the layout"
                            ))
                        })
                })
                .collect()
        };
        let mut kinds = Vec::with_capacity(j.kinds.len());
        for (i, k) in j.kinds.iter().enumerate() {
            let route = match (&k.from, &k.to) {
                (Some(from), Some(to)) => KindRoute::FromTo {
                    pickups: places_of(from)?,
                    drops: places_of(to)?,
                },
                (None, None) => {
                    let places: Vec<Vec<_>> = if j.stations.is_empty() {
                        graph
                            .stations
                            .iter()
                            .map(|s| s.interaction_nodes.clone())
                            .collect()
                    } else {
                        places_of(&j.stations)?
                    };
                    KindRoute::Between(places)
                }
                _ => {
                    return Err(ScenarioError::Invalid(format!(
                        "[jobs] kind {} needs both from and to, or neither",
                        i + 1
                    )));
                }
            };
            kinds.push(JobKind {
                share: k.share,
                route,
            });
        }
        let rate = j.rate_per_hour.unwrap_or(0.0);
        JobGenerator::mixed(self.seed, &kinds, rate, self.time_step)
            .map_err(|e| ScenarioError::Invalid(format!("[jobs] {e}")))
    }

    /// How many jobs come: a constant `rate_per_hour`, or `demand_per_hour` over the
    /// whole run.
    fn check_demand(&self, j: &JobsConfig) -> Result<(), ScenarioError> {
        match (j.rate_per_hour, j.demand_per_hour.as_slice()) {
            (Some(rate), []) => {
                non_negative("[jobs] rate_per_hour", rate)?;
                if j.demand_period.is_some() {
                    return invalid("[jobs] demand_period goes with demand_per_hour".into());
                }
            }
            (None, rates @ [_, ..]) => {
                for &rate in rates {
                    non_negative("[jobs] demand_per_hour", rate)?;
                }
                let period = j.demand_period.unwrap_or(DEFAULT_DEMAND_PERIOD_SECONDS);
                positive("[jobs] demand_period", period)?;
                let steps = period / self.time_step;
                if steps < 0.5 || (steps - steps.round()).abs() > 1e-6 {
                    return invalid(format!(
                        "[jobs] demand_period must be a whole number of time steps, got {period} s"
                    ));
                }
                let covered = period * rates.len() as f64;
                if covered + 1e-6 < self.duration {
                    return invalid(format!(
                        "[jobs] demand_per_hour covers {covered} s, the run lasts {} s",
                        self.duration
                    ));
                }
            }
            (Some(_), _) => {
                return invalid("[jobs] use rate_per_hour or demand_per_hour, not both".into());
            }
            (None, []) => {
                return invalid("[jobs] needs rate_per_hour or demand_per_hour".into());
            }
        }
        Ok(())
    }

    /// With `[jobs] demand_per_hour`: the time steps one value holds for, and the
    /// values.
    pub fn demand(&self) -> Option<(NonZeroU64, &[f64])> {
        let j = self.jobs.as_ref()?;
        if j.demand_per_hour.is_empty() {
            return None;
        }
        let period = j.demand_period.unwrap_or(DEFAULT_DEMAND_PERIOD_SECONDS);
        let steps = NonZeroU64::new((period / self.time_step).round() as u64)?;
        Some((steps, &j.demand_per_hour))
    }

    /// The job generator for this scenario's `[jobs]` section (seeded with the
    /// scenario seed), or `None` without that section.
    pub fn job_generator(&self, graph: &Graph) -> Result<Option<JobGenerator>, ScenarioError> {
        let Some(generator) = self.generator_of_places(graph)? else {
            return Ok(None);
        };
        let Some((period, rates)) = self.demand() else {
            return Ok(Some(generator));
        };
        generator
            .with_rates(rates, period, self.time_step)
            .map(Some)
            .map_err(|e| ScenarioError::Invalid(format!("[jobs] {e}")))
    }

    /// The generator with the places of `[jobs]`, at its `rate_per_hour` (0 with
    /// `demand_per_hour`).
    fn generator_of_places(&self, graph: &Graph) -> Result<Option<JobGenerator>, ScenarioError> {
        let Some(j) = &self.jobs else {
            return Ok(None);
        };
        let rate = j.rate_per_hour.unwrap_or(0.0);
        let too_few = |e: botsim_sim::jobs::JobError| ScenarioError::Invalid(format!("[jobs] {e}"));
        if !j.kinds.is_empty() {
            return self.job_kinds_generator(graph, j).map(Some);
        }
        if !j.pickup_stations.is_empty() {
            let places = |ids: &[String]| -> Result<Vec<Vec<_>>, ScenarioError> {
                ids.iter()
                    .map(|id| {
                        graph
                            .station_idx(id)
                            .map(|s| graph.stations[s].interaction_nodes.clone())
                            .ok_or_else(|| {
                                ScenarioError::Invalid(format!(
                                    "[jobs] station \"{id}\" is not in the layout"
                                ))
                            })
                    })
                    .collect()
            };
            return JobGenerator::between_groups(
                self.seed,
                &places(&j.pickup_stations)?,
                &places(&j.drop_stations)?,
                j.both_directions,
                rate,
                self.time_step,
            )
            .map(Some)
            .map_err(too_few);
        }
        if j.nodes.is_empty() {
            // between stations: the listed ones, or all of the layout
            let stations: Vec<usize> = if j.stations.is_empty() {
                (0..graph.stations.len()).collect()
            } else {
                j.stations
                    .iter()
                    .map(|id| {
                        graph.station_idx(id).ok_or_else(|| {
                            ScenarioError::Invalid(format!(
                                "[jobs] station \"{id}\" is not in the layout"
                            ))
                        })
                    })
                    .collect::<Result<_, _>>()?
            };
            if stations.len() < 2 {
                return invalid(
                    "[jobs] needs `nodes`, or at least two stations (listed or in the layout)"
                        .into(),
                );
            }
            let places: Vec<Vec<_>> = stations
                .iter()
                .map(|&s| graph.stations[s].interaction_nodes.clone())
                .collect();
            return JobGenerator::between_places(self.seed, &places, rate, self.time_step)
                .map(Some)
                .map_err(too_few);
        }
        let mut nodes = Vec::new();
        for id in &j.nodes {
            match graph.node_idx(id) {
                Some(n) => nodes.push(n),
                None => return invalid(format!("[jobs] node \"{id}\" is not in the layout")),
            }
        }
        JobGenerator::new(self.seed, &nodes, rate, self.time_step)
            .map(Some)
            .map_err(too_few)
    }

    /// The `[charge_break]` section, checked: its start and end in milliseconds after
    /// midnight, and its limit (percent).
    pub fn charge_break(&self) -> Result<Option<(i64, i64, f64)>, ScenarioError> {
        let Some(b) = &self.charge_break else {
            return Ok(None);
        };
        if self.charger_power_w.is_none() {
            return invalid("[charge_break] needs charger_power_w".into());
        }
        let from = time_of_day_ms("[charge_break] from", &b.from)?;
        let to = time_of_day_ms("[charge_break] to", &b.to)?;
        if from >= to {
            return invalid(format!(
                "[charge_break] from must be before to, got {} to {}",
                b.from, b.to
            ));
        }
        let high = CHARGE_HIGH.max(self.charge_low);
        if !(b.below > self.charge_low && b.below <= high) {
            return invalid(format!(
                "[charge_break] below must be above charge_low ({}) and at most {high} \
                 percent, got {}",
                self.charge_low, b.below
            ));
        }
        Ok(Some((from, to, b.below)))
    }

    /// `start_time` as milliseconds since the Unix epoch. It must be a full UTC
    /// date and time (`...Z`): an offset or a missing part would be a guess.
    pub fn start_unix_ms(&self) -> Result<i64, ScenarioError> {
        use toml::value::Offset;
        let t = &self.start_time;
        match (t.date, t.time, t.offset) {
            (Some(d), Some(tm), Some(Offset::Z)) => Ok(unix_ms_from_utc(
                d.year.into(),
                d.month.into(),
                d.day.into(),
                tm.hour.into(),
                tm.minute.into(),
                tm.second.unwrap_or(0).into(),
            )),
            _ => invalid(format!(
                "start_time must be a full UTC date and time like 2026-11-20T10:00:00Z, got {t}"
            )),
        }
    }

    /// The `[[area]]` sections with their nodes found in `graph` (A1); an error names the
    /// area and what is wrong with it.
    pub fn route_areas(&self, graph: &Graph) -> Result<Vec<Area>, ScenarioError> {
        let areas = self
            .areas
            .iter()
            .map(|spec| spec.resolve(graph))
            .collect::<Result<Vec<_>, _>>()?;
        // a waiting place is outside every kept-clear area
        for (spec, area) in self.areas.iter().zip(&areas) {
            for (id, &node) in spec.wait_nodes.iter().zip(&area.wait_nodes) {
                if let Some(other) = self
                    .areas
                    .iter()
                    .zip(&areas)
                    .find(|(s, a)| s.keep_clear && a.contains(node))
                {
                    return Err(ScenarioError::Invalid(format!(
                        "area '{}': the waiting place '{id}' is inside the kept-clear area '{}'",
                        spec.name, other.0.name
                    )));
                }
            }
        }
        let mut areas = areas;
        if let Some(waiting) = &self.waiting {
            areas.push(self.fleet_area(graph, waiting, &areas)?);
        }
        Ok(areas)
    }

    /// The fleet rule (A12, the `[waiting]` section): the area of every node that is not a
    /// waiting place, not a parking station, and not in a kept-clear `[[area]]` (its nodes
    /// and waiting places), kept clear, with the `[waiting]` nodes as its waiting places.
    /// It is the last area of the run: the scenario's own areas come first.
    fn fleet_area(
        &self,
        graph: &Graph,
        waiting: &WaitingSpec,
        areas: &[Area],
    ) -> Result<Area, ScenarioError> {
        let invalid = |what: String| ScenarioError::Invalid(format!("[waiting]: {what}"));
        if waiting.nodes.is_empty() {
            return Err(invalid("it has no nodes".into()));
        }
        let wait_nodes = waiting
            .nodes
            .iter()
            .map(|id| {
                graph
                    .node_idx(id)
                    .ok_or_else(|| invalid(format!("the layout has no node '{id}'")))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let parking: std::collections::HashSet<NodeIdx> = graph
            .stations
            .iter()
            .filter(|s| {
                s.station_type
                    .as_deref()
                    .is_some_and(|t| t.eq_ignore_ascii_case("parking"))
            })
            .flat_map(|s| s.interaction_nodes.iter().copied())
            .collect();
        let mut excluded: std::collections::HashSet<NodeIdx> = parking;
        excluded.extend(wait_nodes.iter().copied());
        for area in areas.iter().filter(|a| a.keep_clear) {
            excluded.extend(area.nodes.iter().copied());
            excluded.extend(area.wait_nodes.iter().copied());
        }
        let nodes = (0..graph.nodes.len())
            .filter(|n| !excluded.contains(n))
            .collect();
        Ok(Area {
            nodes,
            polygons: Vec::new(),
            factor: 1.0,
            keep_clear: true,
            wait_nodes,
        })
    }

    /// Build the world: read the layout and the factsheets (paths relative to
    /// `base_dir`, normally the scenario file's folder) and place all robots.
    pub fn build_world(&self, base_dir: &Path) -> Result<World, ScenarioError> {
        // (the controller reads the trays on its own; an error in them is found here)
        self.tray_types(base_dir)?;
        let lif_path = base_dir.join(&self.lif);
        let lif: Lif = parse_json(&lif_path)?;
        let graph = Graph::from_lif(&lif).map_err(|e| ScenarioError::Input {
            path: lif_path.clone(),
            message: e.to_string(),
        })?;

        let zones = match &self.zone_set {
            Some(file) => {
                let path = base_dir.join(file);
                let set = load_zone_set(&path)?;
                let set = zone_set_of_setup(&graph, &set).map_err(|e| ScenarioError::Input {
                    path: path.clone(),
                    message: e.to_string(),
                })?;
                Some(Arc::new(set))
            }
            None => None,
        };

        let mut world = World::new(graph, self.time_step, self.start_unix_ms()?)
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        if let Some(z) = zones {
            // the controller sends the zone set to the robots and enables it (S62)
            world.set_site_zones(z);
        }
        world.set_route_areas(self.route_areas(world.graph())?);
        world.set_safety_stop(self.safety_stop);
        world.set_pass_through(self.drive_through_nodes);
        if let Some(speed) = self.drive_round_speed {
            world.set_drive_round_speed(speed);
        }
        if let Some(d) = self.message_delay {
            world.set_message_delay((d / self.time_step).round() as u64);
        }
        if let Some(t) = self.deadlock_timeout {
            world.set_deadlock_timeout(t);
        }
        for l in &self.lifts {
            let map = |name: &str| {
                world.graph().map_idx(name).ok_or_else(|| {
                    ScenarioError::Invalid(format!(
                        "lift \"{}\": the layout has no map \"{name}\"",
                        l.id
                    ))
                })
            };
            let floors = l
                .floors
                .iter()
                .map(|f| map(f))
                .collect::<Result<Vec<_>, _>>()?;
            let start_floor = match &l.start_floor {
                None => 0,
                Some(s) => {
                    let m = map(s)?;
                    floors.iter().position(|f| *f == m).ok_or_else(|| {
                        ScenarioError::Invalid(format!(
                            "lift \"{}\": start_floor \"{s}\" is not one of its floors",
                            l.id
                        ))
                    })?
                }
            };
            let bad = |what: String| ScenarioError::Invalid(format!("lift \"{}\": {what}", l.id));
            let mut stops = Vec::new();
            for s in &l.stops {
                let node = world
                    .graph()
                    .node_idx(&s.node)
                    .ok_or_else(|| bad(format!("the layout has no node \"{}\"", s.node)))?;
                let map = world.graph().nodes[node].map;
                let floor = floors.iter().position(|f| *f == map).ok_or_else(|| {
                    bad(format!(
                        "stop node \"{}\" is on a map that is not one of the lift's floors",
                        s.node
                    ))
                })?;
                let door = match &s.door {
                    None => 0,
                    Some(d) => l.doors.iter().position(|x| x == d).ok_or_else(|| {
                        bad(format!("stop \"{}\": the lift has no door \"{d}\"", s.node))
                    })?,
                };
                let waiting = match &s.waiting {
                    None => None,
                    Some(w) => Some(world.graph().node_idx(w).ok_or_else(|| {
                        bad(format!(
                            "stop \"{}\": the layout has no waiting node \"{w}\"",
                            s.node
                        ))
                    })?),
                };
                stops.push(LiftStop {
                    node,
                    floor,
                    door,
                    waiting,
                });
            }
            let spec = LiftSpec {
                id: l.id.clone(),
                floors,
                doors: l.doors.clone(),
                stops,
                start_floor,
                travel_seconds_per_floor: l.travel_seconds_per_floor,
                door_open_seconds: l.door_open_seconds,
                door_close_seconds: l.door_close_seconds,
                door_hold_seconds: l.door_hold_seconds,
            };
            world
                .add_lift(spec)
                .map_err(|e| ScenarioError::Invalid(format!("lift \"{}\": {e}", l.id)))?;
        }
        for d in &self.doors {
            let edges = d
                .edges
                .iter()
                .map(|e| {
                    world.graph().edge_idx(e).ok_or_else(|| {
                        ScenarioError::Invalid(format!(
                            "door \"{}\": the layout has no edge \"{e}\"",
                            d.id
                        ))
                    })
                })
                .collect::<Result<Vec<_>, _>>()?;
            world
                .add_door(DoorSpec {
                    id: d.id.clone(),
                    edges,
                    passage_width: d.passage_width,
                    open_seconds: d.open_seconds,
                    close_seconds: d.close_seconds,
                    hold_seconds: d.hold_seconds,
                })
                .map_err(|e| ScenarioError::Invalid(format!("door \"{}\": {e}", d.id)))?;
        }
        let mut disturbances = self.disturbances()?;
        if let Some(d) = &self.disturbances
            && d.enabled
            && d.action_variation > 0.0
        {
            world
                .enable_duration_variation(self.seed, d.action_variation)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
        if let Some(spec) = self.stop_spec() {
            // robots added below get their stops too
            world
                .enable_random_stops(self.seed, spec)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }

        // the nodes of the shelf stations, where the lift of a robot takes time
        let shelf_nodes: Arc<HashSet<NodeIdx>> = Arc::new(
            world
                .graph()
                .stations
                .iter()
                .filter(|s| {
                    s.station_type
                        .as_deref()
                        .is_some_and(|t| t.eq_ignore_ascii_case("shelf"))
                })
                .flat_map(|s| s.interaction_nodes.iter().copied())
                .collect(),
        );
        if self.shelves.is_some() && shelf_nodes.is_empty() {
            return invalid(
                "[shelves] but the layout has no station of stationType \"shelf\"".into(),
            );
        }

        // an own random stream: runs without batteries are not changed by it
        let mut battery_rng = Rng::stream(self.seed, "battery");
        for (gi, g) in self.robots.iter().enumerate() {
            let battery = g
                .battery_spec()
                .map_err(|m| ScenarioError::Invalid(format!("robot group {}: {m}", gi + 1)))?;
            let path = base_dir.join(&g.factsheet);
            let factsheet: Factsheet = parse_json(&path)?;
            let spec = RobotSpec::from_factsheet(&factsheet).map_err(|e| ScenarioError::Input {
                path: path.clone(),
                message: e.to_string(),
            })?;
            let mut spec = spec;
            if let Some(v) = g.loaded_speed {
                if v > spec.limits.max_speed {
                    return invalid(format!(
                        "robot group {}: loaded_speed {v} m/s is above the factsheet's maximumSpeed {} m/s",
                        gi + 1,
                        spec.limits.max_speed
                    ));
                }
                spec.loaded_speed = Some(v);
            }
            // transport jobs use `pick` and `drop`: 5 s unless the scenario says otherwise
            let mut times = ActionTimes::new(g.action_time)
                .with("pick", DEFAULT_PICK_DROP_SECONDS)
                .with("drop", DEFAULT_PICK_DROP_SECONDS);
            for (t, v) in &g.action_times {
                times = times.with(t, *v);
            }
            for (i, node) in g.start_nodes.iter().enumerate() {
                let Some(start) = world.graph().node_idx(node) else {
                    return invalid(format!(
                        "robot group {}: start node \"{node}\" is not in the layout",
                        gi + 1
                    ));
                };
                let id = RobotId::new(
                    &g.manufacturer,
                    &format!("{}-{:03}", g.serial_prefix, i + 1),
                );
                // S36: this robot's top speed is lowered by a random share
                let spec = match disturbances.as_mut() {
                    Some(d) => spec.with_speed_factor(d.next_speed_factor()),
                    None => spec.clone(),
                };
                let heading = match (g.start_headings.get(i), g.start_heading) {
                    (Some(&a), _) | (None, StartHeading::Angle(a)) => a,
                    // a node without a road: east, as the default
                    (None, StartHeading::Road) => road_heading(
                        world.graph(),
                        start,
                        &factsheet.manufacturer,
                        &factsheet.type_specification.series_name,
                    )
                    .unwrap_or(0.0),
                };
                world
                    .add_robot(id.clone(), spec, times.clone(), start, heading)
                    .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                // S41: when this robot type requests RELEASE zones
                let timing = match g.zone_requests {
                    ZoneRequestsWhen::OnRelease => ZoneRequestTiming::OnRelease,
                    ZoneRequestsWhen::OnHorizon => ZoneRequestTiming::OnHorizon,
                };
                world
                    .set_zone_request_timing(&id, timing)
                    .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                if let Some(highest_seconds) = self.highest_lift_seconds(g) {
                    let lift = ShelfLift {
                        nodes: shelf_nodes.clone(),
                        highest_seconds,
                        seed: self.seed,
                        job: String::new(),
                    };
                    world
                        .set_shelf_lift(&id, lift)
                        .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                }
                // the battery, with a start charge drawn from the seed
                if let Some(bspec) = battery {
                    let StartCharge(lo, hi) = g.start_charge.unwrap_or(StartCharge(100.0, 100.0));
                    let percent = lo + (hi - lo) * battery_rng.next_f64();
                    let b = Battery::new(bspec, percent)
                        .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                    world
                        .set_battery(&id, b)
                        .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                }
            }
        }
        for (i, b) in self.breakdowns.iter().enumerate() {
            world
                .add_breakdown(
                    &RobotId::new(&b.manufacturer, &b.serial),
                    b.at,
                    b.repair_after,
                )
                .map_err(|e| ScenarioError::Invalid(format!("breakdown {}: {e}", i + 1)))?;
        }
        for o in &self.obstacles {
            world
                .add_obstacle(botsim_sim::obstacle::ObstacleSpec {
                    id: o.id.clone(),
                    map: o.map.clone(),
                    x: o.x,
                    y: o.y,
                    diameter: o.diameter,
                    from: o.from,
                    until: o.until,
                })
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
        for w in &self.walks {
            world
                .add_walk(
                    self.seed,
                    botsim_sim::people::WalkSpec {
                        id: w.id.clone(),
                        map: w.map.clone(),
                        points: w.points.clone(),
                        per_hour: w.per_hour,
                        speed: w.speed,
                        stand: w.stand,
                        diameter: w.diameter,
                        width: w.width,
                    },
                )
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
        if let Some(p) = self.charger_power_w {
            world
                .set_chargers(p)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
        Ok(world)
    }

    /// The trays of the robot types that carry more than one tote: the manufacturer
    /// of the group, the series of its factsheet (in `base_dir`) and the number. Empty
    /// if no group has more than one. An error if two groups of one type differ.
    pub fn tray_types(
        &self,
        base_dir: &Path,
    ) -> Result<Vec<(String, String, usize)>, ScenarioError> {
        if self.robots.iter().all(|g| g.trays.unwrap_or(1) <= 1) {
            return Ok(Vec::new());
        }
        let mut types: Vec<(String, String, usize)> = Vec::new();
        for (gi, g) in self.robots.iter().enumerate() {
            let factsheet: Factsheet = parse_json(&base_dir.join(&g.factsheet))?;
            let series = factsheet.type_specification.series_name.clone();
            let trays = g.trays.unwrap_or(1);
            match types
                .iter()
                .find(|(m, s, _)| *m == g.manufacturer && *s == series)
            {
                Some((_, _, same)) if *same != trays => {
                    return invalid(format!(
                        "robot group {}: type {} {series} has another number of trays in another group",
                        gi + 1,
                        g.manufacturer
                    ));
                }
                Some(_) => {}
                None => types.push((g.manufacturer.clone(), series, trays)),
            }
        }
        types.retain(|&(_, _, trays)| trays > 1);
        Ok(types)
    }

    /// The batteries of the robot types, for the energy rule (I1b): one entry for each
    /// type of a group with `battery_wh`, by the manufacturer of the group and the series
    /// of its factsheet. `base_dir` is where the scenario file is (the factsheets are
    /// read again). An error if two groups of one type have different batteries.
    pub fn energy_types(&self, base_dir: &Path) -> Result<Vec<EnergyType>, ScenarioError> {
        let mut types: Vec<EnergyType> = Vec::new();
        for (gi, g) in self.robots.iter().enumerate() {
            let battery = g
                .battery_spec()
                .map_err(|m| ScenarioError::Invalid(format!("robot group {}: {m}", gi + 1)))?;
            let Some(b) = battery else {
                continue;
            };
            let factsheet: Factsheet = parse_json(&base_dir.join(&g.factsheet))?;
            // transport jobs use `pick` and `drop`: 5 s unless the scenario says otherwise
            let pick = g
                .action_times
                .get("pick")
                .copied()
                .unwrap_or(DEFAULT_PICK_DROP_SECONDS);
            let drop = g
                .action_times
                .get("drop")
                .copied()
                .unwrap_or(DEFAULT_PICK_DROP_SECONDS);
            let entry = EnergyType {
                manufacturer: g.manufacturer.clone(),
                series: factsheet.type_specification.series_name.clone(),
                capacity_wh: b.capacity_wh,
                drive_wh_per_m: b.drive_wh_per_m,
                work_w: b.work_w,
                // with a lift: as if both ends of a job were at a shelf of
                // middle height
                work_seconds: pick + drop + self.highest_lift_seconds(g).unwrap_or(0.0),
            };
            match types
                .iter()
                .find(|t| t.manufacturer == entry.manufacturer && t.series == entry.series)
            {
                Some(same) if *same != entry => {
                    return invalid(format!(
                        "robot group {}: type {} {} has another battery or work time in another group",
                        gi + 1,
                        entry.manufacturer,
                        entry.series
                    ));
                }
                Some(_) => {}
                None => types.push(entry),
            }
        }
        Ok(types)
    }

    /// The disturbances to apply: `None` without a `[disturbances]` section or
    /// with `enabled = false`.
    fn disturbances(&self) -> Result<Option<Disturbances>, ScenarioError> {
        let Some(d) = &self.disturbances else {
            return Ok(None);
        };
        let made = Disturbances::new(self.seed, d.speed_variation)
            .map_err(|e| ScenarioError::Invalid(format!("[disturbances] {e}")))?;
        self.stop_spec_checked()?;
        check_duration_variation(d.action_variation)
            .map_err(|e| ScenarioError::Invalid(format!("[disturbances] {e}")))?;
        Ok(d.enabled.then_some(made))
    }

    /// The random stops to apply: `None` without a `[disturbances]` section,
    /// with `enabled = false` or with `stops_per_hour = 0`.
    pub fn stop_spec(&self) -> Option<StopSpec> {
        let d = self.disturbances.as_ref()?;
        (d.enabled && d.stops_per_hour > 0.0).then_some(StopSpec {
            per_hour: d.stops_per_hour,
            min_seconds: d.stop_seconds_min,
            max_seconds: d.stop_seconds_max,
        })
    }

    /// Check the stop settings (also when switched off or 0).
    fn stop_spec_checked(&self) -> Result<(), ScenarioError> {
        let Some(d) = &self.disturbances else {
            return Ok(());
        };
        StopSpec {
            per_hour: d.stops_per_hour,
            min_seconds: d.stop_seconds_min,
            max_seconds: d.stop_seconds_max,
        }
        .check(self.time_step)
        .map_err(|e| ScenarioError::Invalid(format!("[disturbances] {e}")))
    }
}

/// A zone set file: the `zoneSet` object, or a whole `zoneSet` message (the
/// header is ignored; it names one robot, the zones are for the whole run).
fn load_zone_set(path: &Path) -> Result<ZoneSet, ScenarioError> {
    let value: serde_json::Value = parse_json(path)?;
    let object = match value.get("zoneSet") {
        Some(inner) => inner.clone(),
        None => value,
    };
    serde_json::from_value(object).map_err(|e| ScenarioError::Input {
        path: path.to_path_buf(),
        message: e.to_string(),
    })
}

fn read(path: &Path) -> Result<String, ScenarioError> {
    std::fs::read_to_string(path).map_err(|e| ScenarioError::Read {
        path: path.to_path_buf(),
        message: e.to_string(),
    })
}

fn parse_json<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, ScenarioError> {
    serde_json::from_str(&read(path)?).map_err(|e| ScenarioError::Input {
        path: path.to_path_buf(),
        message: e.to_string(),
    })
}

#[cfg(test)]
mod area_shape_tests {
    use super::*;

    /// The four nodes G0 (0, 0), G1 (15, 0), G2 (15, 15) and G3 (0, 15) of a one-floor layout.
    fn graph() -> Graph {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scenarios/two_floors/two_floors.lif.json"
        ))
        .unwrap();
        let lif: Lif = serde_json::from_str(&text).unwrap();
        Graph::from_lif(&lif).unwrap()
    }

    fn spec(text: &str) -> AreaSpec {
        toml::from_str(text).unwrap()
    }

    #[test]
    fn a_polygon_gives_the_nodes_inside_it_border_included() {
        // the strip x in [0, 10]: G0 and G3 lie on its left border, G1 and G2 outside
        let area = spec(
            "name = \"strip\"\nkeep_clear = true\nmap = \"Level_1\"\npolygons = [[[0.0, 0.0], [10.0, 0.0], [10.0, 20.0], [0.0, 20.0]]]",
        )
        .resolve(&graph())
        .unwrap();
        assert_eq!(area.nodes, vec![0, 3]);
        assert_eq!(area.polygons.len(), 1);
        assert_eq!(area.polygons[0].corners.len(), 4);
    }

    #[test]
    fn a_bad_polygon_is_an_error_that_names_the_area_and_the_polygon_not_a_panic() {
        let error =
            spec("name = \"bad\"\nmap = \"Level_1\"\npolygons = [[[0.0, 0.0], [1.0, 1.0]]]")
                .resolve(&graph())
                .unwrap_err()
                .to_string();
        assert!(error.contains("bad"), "{error}");
        assert!(error.contains("polygon 1"), "{error}");
    }

    #[test]
    fn a_nodes_key_is_a_clear_error_that_says_areas_are_polygons() {
        let error = spec("name = \"old\"\nnodes = [\"G0\", \"G1\"]\npolygons = [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]]")
            .resolve(&graph())
            .unwrap_err()
            .to_string();
        assert!(error.contains("areas are polygons now"), "{error}");
    }

    #[test]
    fn an_area_with_no_node_inside_has_no_nodes_and_is_not_an_error() {
        // a triangle far from every node: it loads with no nodes (a warning goes to stderr)
        let area = spec("name = \"far\"\nmap = \"Level_1\"\npolygons = [[[100.0, 100.0], [101.0, 100.0], [101.0, 101.0]]]")
            .resolve(&graph())
            .unwrap();
        assert!(area.nodes.is_empty());
    }
}
