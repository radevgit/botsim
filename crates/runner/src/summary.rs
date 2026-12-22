//! Run a scenario to its end and describe the result as JSON.
//!
//! The summary has no wall-clock times or file paths, so the same scenario
//! gives byte-identical output on every run and machine. A run through an MQTT
//! broker ([`run_over_mqtt`]) is the exception: it is not repeatable.
//!
//! With a `[jobs]` section the scenario creates jobs and the server's controller
//! runs ([`botsim_server::controller`]), by default with the baseline's traffic
//! rules (`botsim-baseline`); without it the robots stand still. Metrics:
//! throughput, waiting (avg, max), collisions.
//!
//! Not yet: deadlocks, controller time per step.

use botsim_dispatcher::{ChargeBreak, ChargePolicy, TypeEnergy};
use botsim_link::zone_set::ZoneSet;
use botsim_model::job::Job;
use botsim_model::time::Millis;
use botsim_replay::{Call, Dispatch, Recorder, Rules, Setup, apply};
use botsim_server::conflicts::{ConflictInput, NodeConflictInput, NodeNodeConflictInput};
use botsim_server::controller::Controller;
use botsim_server::cycle::Config;
use botsim_server::policy::TrafficPolicy;
use botsim_sim::lift::DoorState;
use botsim_sim::world::World;
use botsim_space::{MapOptions, TypeRef};
use serde::Serialize;

use crate::build::{BuildWorld, Built};
use crate::connect::{self, Connected, Output};
use crate::mqtt_route::Broker;
use crate::periods::{PeriodSummary, Periods};
use crate::scenario::{CHARGE_HIGH, FleetController, MqttSpec, Scenario, ScenarioError, SiteFiles};
use crate::vda_route;
use crate::vda_route::report::Untranslated;
use crate::waiting_summary::{WaitingSummary, waiting_summary};

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Summary {
    pub scenario: String,
    pub seed: u64,
    pub duration: f64,
    pub time_step: f64,
    /// The number of steps run: the scenario's duration, or fewer if the run was
    /// stopped at the first deadlock.
    pub ticks: u64,
    /// The run ended early because the scenario said `stop_at_first_deadlock` and
    /// a deadlock was reported (S59).
    pub stopped_at_first_deadlock: bool,
    /// The collision metric; it must be 0 for a good controller.
    pub collision_count: usize,
    pub collisions: Vec<CollisionSummary>,
    pub deadlock_count: usize,
    pub deadlocks: Vec<DeadlockSummary>,
    /// Standstills (I2): times a robot stood still (waiting for a robot, or in its own
    /// stop) for at least the deadlock timeout. Counted apart from deadlocks; left out
    /// when 0, so runs without any keep their summaries.
    #[serde(skip_serializing_if = "is_zero")]
    pub standstill_count: usize,
    /// Random stops that started (0 without disturbances).
    pub random_stops: usize,
    /// Times a robot was stopped by its protective field (stops of one robot less
    /// than 1 s apart count once; see `World::safety_stops`).
    pub safety_stops: usize,
    /// What the obstacles did; left out without `[[obstacle]]` in the scenario.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub obstacles: Option<ObstacleSummary>,
    /// What people and robots did to each other; left out without `[[walk]]` in the
    /// scenario.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub people: Option<PeopleSummary>,
    /// The first zone set of the site; left out without `zone_sets` in the scenario.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub zone_set: Option<ZoneSetSummary>,
    /// The sets of the other floors, in the scenario's order; left out with one set
    /// at most.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub other_zone_sets: Vec<ZoneSetSummary>,
    /// The lifts as they stand at the end of the run; left out without lifts.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lifts: Vec<LiftSummary>,
    /// The doors as they stand at the end of the run; left out without doors.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub doors: Vec<DoorSummary>,
    /// The batteries; left out when no robot has a battery model.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub battery: Option<BatterySummary>,
    /// Parking of idle robots; left out if the layout has no parking places (or no
    /// controller runs).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub parking: Option<ParkingSummary>,
    /// Robots sent out of the keep-clear areas (W1); left out without such areas.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub keep_clear: Option<KeepClearSummary>,
    pub jobs: JobsSummary,
    pub metrics: MetricsSummary,
    /// The figures per period of `[jobs] demand_per_hour`; left out without it.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub periods: Vec<PeriodSummary>,
    /// Waiting caused by other robots (U12); left out if no controller runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub waiting_for_others: Option<WaitingSummary>,
    pub robots: Vec<RobotSummary>,
    /// Wall-clock time of the controller; only with `--timing` (S39), because it
    /// differs from run to run and so breaks identical output.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub timing: Option<TimingSummary>,
}

/// The obstacles of the run (see `botsim_sim::obstacle`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ObstacleSummary {
    /// Times a robot was stopped by an obstacle.
    pub stops: usize,
    /// Seconds robots braked or stood for an obstacle, all robots added up.
    pub stopped_seconds: f64,
    /// Times a robot ran into an obstacle.
    pub contacts: usize,
}

/// The people of the run (see `botsim_crowd`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PeopleSummary {
    /// Times a robot was stopped by a person.
    pub stops: usize,
    /// Seconds robots braked or stood for a person, all robots added up.
    pub stopped_seconds: f64,
    /// Times a moving robot ran into a person.
    pub contacts_by_robot: usize,
    /// Times a person walked into a standing robot.
    pub contacts_by_person: usize,
    /// Seconds people waited for robots, all people added up.
    pub waited_seconds: f64,
    /// The most seconds of one person's wait without a break that were for
    /// robots.
    pub longest_wait_seconds: f64,
    /// Seconds people waited for other people, all people added up.
    pub waited_for_people_seconds: f64,
    /// As `longest_wait_seconds`, for other people.
    pub longest_wait_for_people_seconds: f64,
    /// Times a person held by people walked through them.
    pub squeezes: usize,
    /// People on a visit who got to a chair.
    pub sat: usize,
    /// Those who got to a standing place, with no chair free.
    pub stood: usize,
    /// Those who turned back with no place free.
    pub turned_back: usize,
    /// The lifts people ride, one each; left out if there is none.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lifts: Vec<PeopleLiftSummary>,
}

/// What a lift that people ride did for them.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PeopleLiftSummary {
    /// The lift's id.
    pub lift: String,
    /// People who got out at the floor they went to.
    pub rides: usize,
    /// Seconds one waited for the lift on average, from coming near it to being
    /// let in (0 if none was).
    pub mean_wait_seconds: f64,
    /// The longest such wait.
    pub longest_wait_seconds: f64,
    /// Times a door closed with somebody still waiting on that floor.
    pub left_behind: usize,
}

/// The batteries of the run (charging brief).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BatterySummary {
    /// Robots with a battery model.
    pub robots: usize,
    /// Robots whose battery was empty at some time (they stopped where they were).
    pub ran_empty: usize,
    /// Robots standing empty at the end.
    pub empty_at_end: usize,
    /// Simulated seconds all robots together spent charging.
    pub charging_seconds: f64,
    /// Trips the controller sent robots on to a charger (0 without chargers).
    pub charge_trips: usize,
    /// Simulated seconds free robots below the low limit waited for a charger (all
    /// robots together).
    pub waiting_for_charger_seconds: f64,
    /// Trips to a charger started because a robot's charge did not cover its next job
    /// (the energy rule, I1b). Left out when 0.
    #[serde(skip_serializing_if = "is_zero")]
    pub energy_charge_trips: usize,
    /// Jobs given to a robot whose charge did not cover them, after the energy rule's
    /// fallback (20 min of waiting, or no charger reachable). Left out when 0.
    #[serde(skip_serializing_if = "is_zero")]
    pub energy_fallback_jobs: usize,
}

/// Keep-clear areas (W1): idle robots sent out of them to waiting places.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct KeepClearSummary {
    /// Trips from a keep-clear area to a waiting place the controller started.
    pub trips: usize,
    /// Times a robot in such an area got no waiting place and stayed where it was
    /// (counted once until it gets a task again).
    pub no_free_place: usize,
}

/// Idle robots and parking places (U13).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ParkingSummary {
    /// Parking places of the layout (interaction nodes of `parking` stations).
    pub places: usize,
    /// Trips to a parking place the controller started.
    pub trips: usize,
    /// Times a robot without a job got no place and stayed where it was (counted
    /// once until it gets a route again).
    pub no_free_place: usize,
}

/// How long the controller took per step (real time, not simulated time).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TimingSummary {
    /// How many times the controller ran (0 without a `[jobs]` section).
    pub controller_steps: u64,
    pub controller_total_ms: f64,
    /// `null` if the controller did not run.
    pub controller_mean_us: Option<f64>,
    pub controller_max_us: Option<f64>,
}

/// A door at the end of the run.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DoorSummary {
    pub id: String,
    /// `closed`, `opening`, `open` or `closing`.
    pub state: String,
}

/// The name of a door state, for the summary.
fn door_name(s: DoorState) -> &'static str {
    match s {
        DoorState::Closed => "closed",
        DoorState::Opening => "opening",
        DoorState::Open => "open",
        DoorState::Closing => "closing",
    }
}

/// A lift at the end of the run.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LiftSummary {
    pub id: String,
    /// The map the cabin is at (or left, if it is moving).
    pub floor_map_id: String,
    /// `closed`, `opening`, `open` or `closing`.
    pub door: String,
    /// The door that is open or was used last (`front` for a lift with one door).
    pub door_id: String,
    /// Calls still waiting.
    pub queued_calls: usize,
}

/// The zones that were loaded (they are not used by any behaviour yet).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ZoneSetSummary {
    pub zone_set_id: String,
    pub map_id: String,
    pub zones: Vec<ZoneEntry>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ZoneEntry {
    pub zone_id: String,
    /// `RELEASE`, `BLOCKED`, `SPEED_LIMIT`, …
    pub zone_type: String,
}

/// A cycle of robots waiting for each other for longer than the timeout.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DeadlockSummary {
    /// `manufacturer/serialNumber` of the robots in the cycle.
    pub robots: Vec<String>,
    /// Simulated seconds since the start when the cycle formed.
    pub first_seen_time: f64,
    /// When it had lasted for the timeout and was reported.
    pub detected_time: f64,
    /// `null` if it still lasted at the end of the run.
    pub ended_time: Option<f64>,
    /// From forming to its end, or to the end of the run.
    pub duration_seconds: f64,
}

/// What happened to the jobs (all 0 without a `[jobs]` section).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct JobsSummary {
    pub created: usize,
    pub done: usize,
    /// Created but no robot has taken them.
    pub waiting_for_robot: usize,
    /// A robot is working on them at the end of the run.
    pub in_progress: usize,
    /// Refused by a robot.
    pub rejected: usize,
    /// How many times the baseline controller gave a robot a new route because
    /// another robot had held the way for too long (S53).
    pub rerouted: usize,
}

/// The metrics of the run. Waiting is the time robots stood still with a job
/// and not doing an action; `null` if no job was finished.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MetricsSummary {
    pub throughput_per_hour: f64,
    /// Mean time of a finished job, from the moment a robot got it to its end
    /// (the time it waited for a robot is not in it); `null` if none was finished.
    pub job_time_avg_seconds: Option<f64>,
    pub waiting_avg_seconds: Option<f64>,
    pub waiting_max_seconds: Option<f64>,
}

/// Two robots started to overlap.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CollisionSummary {
    pub tick: u64,
    /// Simulated seconds since the start.
    pub time: f64,
    /// `manufacturer/serialNumber` of the two robots.
    pub robots: [String; 2],
}
/// Where a robot ended.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RobotSummary {
    pub manufacturer: String,
    /// The robot's type (factsheet `seriesName`); with `manufacturer` it is the
    /// type the layout lists on the nodes and edges it may use (S57).
    pub series_name: String,
    pub serial_number: String,
    /// Jobs this robot finished (0 without a `[jobs]` section).
    pub jobs_done: usize,
    pub map_id: String,
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    /// The robot's top speed in this run (m/s), after any disturbance.
    pub max_speed: f64,
    /// Empty if the robot never had an order (VDA 5050 `lastNodeId` rule).
    pub last_node_id: String,
}

/// Adds up the real time of the controller steps.
#[derive(Default)]
struct StepClock {
    steps: u64,
    total: std::time::Duration,
    max: std::time::Duration,
}

impl StepClock {
    /// Run `f`; if `measure`, count its real time.
    fn time(&mut self, measure: bool, f: impl FnOnce()) {
        if !measure {
            return f();
        }
        let start = std::time::Instant::now();
        f();
        let took = start.elapsed();
        self.steps += 1;
        self.total += took;
        self.max = self.max.max(took);
    }

    fn report(&self) -> TimingSummary {
        let us = |d: std::time::Duration| d.as_secs_f64() * 1e6;
        TimingSummary {
            controller_steps: self.steps,
            controller_total_ms: round_micro(self.total.as_secs_f64() * 1e3),
            controller_mean_us: (self.steps > 0)
                .then(|| round_micro(us(self.total) / self.steps as f64)),
            controller_max_us: (self.steps > 0).then(|| round_micro(us(self.max))),
        }
    }
}

/// Round to a microsecond, so that sums like 0.05 × 1531 print as 76.55 and not
/// 76.55000000000001.
/// For `skip_serializing_if`: a count of 0 is left out.
fn is_zero(n: &usize) -> bool {
    *n == 0
}

pub(crate) fn round_micro(x: f64) -> f64 {
    (x * 1e6).round() / 1e6
}

/// `ticks` steps of `dt` seconds, rounded for printing.
fn seconds(ticks: u64, dt: f64) -> f64 {
    round_micro(ticks as f64 * dt)
}

/// The number of steps of `dt` seconds that `ms` milliseconds of the world's time
/// are. (The times of the world are whole milliseconds; for a step above 2 ms
/// this is the number of steps that passed between two of them.)
fn steps_of(ms: i64, dt: f64) -> u64 {
    (ms as f64 / (dt * 1000.0)).round() as u64
}

/// Number of steps that cover `duration` seconds (rounded to the nearest step).
pub fn ticks_for(duration: f64, time_step: f64) -> u64 {
    (duration / time_step).round() as u64
}

/// Step `world` for the scenario's duration and describe the robots. With `[jobs]`
/// the controller has the baseline's rules: the scenario's `policy` is not read
/// here (the `botsim` command goes by it; [`run_with_policy`] takes other rules).
///
/// `world` is what [`BuildWorld::build_world`] gives, or any [`World`].
pub fn run(scenario: &Scenario, world: impl Into<Built>) -> Result<Summary, ScenarioError> {
    run_with(scenario, world, false)
}

/// Like [`run`]; with `measure_time` the real time of every controller step is
/// measured and reported in `timing` (S39).
///
/// Unless the scenario says `conflict_reservation = false`, a world with its files
/// ([`Built`]) also gets swept-area reservation: the conflict map of `botsim-space`
/// (made from the layout and the factsheets) goes to the controller.
///
/// The rules are the baseline's, whatever the scenario's `policy` says.
pub fn run_with(
    scenario: &Scenario,
    world: impl Into<Built>,
    measure_time: bool,
) -> Result<Summary, ScenarioError> {
    let Built { world, files } = world.into();
    let make = |w: &World| set_up(scenario, files.as_ref(), w, connect::controller(w));
    run_controller(scenario, world, measure_time, make, on_the_spot, None)
        .map(|(summary, _)| summary)
}

/// One step of a run with the controller and the world connected directly: a
/// cycle of the controller with the new jobs, or with `None` (a step between two
/// cycles) only what the world says is taken into the inbox.
fn on_the_spot<P: TrafficPolicy>(
    connected: &mut Connected<P>,
    world: &mut World,
    new_jobs: Option<Vec<Job>>,
) -> Result<(), ScenarioError> {
    match new_jobs {
        Some(jobs) => connect::step(connected, world, jobs),
        None => connect::collect(connected, world),
    }
    Ok(())
}

/// Why a run through a broker did not come to its end.
enum Stopped {
    Scenario(ScenarioError),
    Broker(String),
}

impl From<ScenarioError> for Stopped {
    fn from(error: ScenarioError) -> Stopped {
        Stopped::Scenario(error)
    }
}

impl std::fmt::Display for Stopped {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Stopped::Scenario(error) => error.fmt(f),
            Stopped::Broker(reason) => f.write_str(reason),
        }
    }
}

/// A run with the controller and the robots talking through the MQTT broker of
/// the scenario's `[mqtt]` section ([`crate::mqtt_route`]), with the rules of
/// `policy`, or the baseline's without one (the scenario's `policy` is not read).
/// Such a run is not repeatable.
///
/// The second value is what should be told about the run besides, a line each:
/// messages that could not be read or translated. An error if the scenario has
/// no `[mqtt]` section (or, with botsim's controller, no `[jobs]` section), or the
/// broker cannot be reached or is lost.
///
/// With `fleet = "external"` in `[mqtt]` only the robots run: there is no
/// controller, `policy` is not used and no `[jobs]` section is needed. The job
/// figures of the summary are 0.
pub fn run_over_mqtt(
    scenario: &Scenario,
    world: impl Into<Built>,
    policy: Option<Box<dyn TrafficPolicy>>,
) -> Result<(Summary, Vec<String>), String> {
    let world = world.into();
    if let Some(spec) = &scenario.mqtt
        && spec.fleet == FleetController::External
    {
        return robots_over_mqtt(scenario, spec, world.world);
    }
    match policy {
        Some(policy) => over_mqtt(scenario, world, |config| {
            Controller::with_policy(&config, policy)
        }),
        None => over_mqtt(scenario, world, |config| {
            botsim_baseline::controller(&config)
        }),
    }
}

fn over_mqtt<P: TrafficPolicy>(
    scenario: &Scenario,
    world: Built,
    make: impl FnOnce(Config) -> Controller<P>,
) -> Result<(Summary, Vec<String>), String> {
    let Built { world, files } = world;
    let spec = scenario.mqtt.as_ref().ok_or("the scenario has no [mqtt]")?;
    if scenario.jobs.is_none() {
        return Err("[mqtt] needs a scenario with [jobs]".into());
    }
    let ids: Vec<_> = world.robot_ids().cloned().collect();
    let mut broker = Broker::connect(spec, world.dt(), &ids)?;
    let (summary, connected) = run_controller(
        scenario,
        world,
        false,
        |w| {
            let connected = vda_route::with_controller(w, make);
            set_up(scenario, files.as_ref(), w, connected)
        },
        |c, w, new| broker.step(c, w, new).map_err(Stopped::Broker),
        None,
    )
    .map_err(|stopped| stopped.to_string())?;
    let mut notes = broker.close();
    if let Some(untranslated) = connected.as_ref().and_then(|c| c.untranslated()) {
        notes.extend(untranslated_note(untranslated));
    }
    Ok((summary, notes))
}

/// [`run_over_mqtt`] without a controller: somebody else's drives the robots.
fn robots_over_mqtt(
    scenario: &Scenario,
    spec: &MqttSpec,
    world: World,
) -> Result<(Summary, Vec<String>), String> {
    let ids: Vec<_> = world.robot_ids().cloned().collect();
    let mut broker = Broker::connect(spec, world.dt(), &ids)?;
    let (mut route, count) = vda_route::robots_only(&world);
    broker.publish_factsheets(&world)?;
    // (the world's robots are in the order of the scenario's start nodes)
    let start_nodes = scenario.robots.iter().flat_map(|g| g.start_nodes.clone());
    let start_nodes: std::collections::HashMap<_, _> =
        ids.iter().cloned().zip(start_nodes).collect();
    let mut step = |w: &mut World| {
        broker
            .step_robots(&mut route, count, &start_nodes, w)
            .map_err(Stopped::Broker)
    };
    let (summary, _) = run_controller(
        scenario,
        world,
        false,
        connect::controller, // (not called: no controller runs)
        |_, _, _| Ok(()),
        Some(&mut step),
    )
    .map_err(|stopped| stopped.to_string())?;
    let mut notes = broker.close();
    notes.extend(untranslated_note(route.untranslated()));
    Ok((summary, notes))
}

/// What to say of what could not be translated; `None` if all could.
fn untranslated_note(untranslated: &Untranslated) -> Option<String> {
    let first = untranslated.entries().first()?;
    Some(format!(
        "{} messages or parts of them could not be translated, the first: {} of {}: {}",
        untranslated.total(),
        first.what,
        first.name,
        first.reason
    ))
}

/// Like [`run`], with the traffic rules of `policy` instead of the baseline's: the
/// controller dispatches as usual and asks `policy` who may go now (see
/// [`botsim_server::policy`]). The policy gets the same conflict lists the baseline
/// gets, computed by the runner (unless the scenario says
/// `conflict_reservation = false`). Without a `[jobs]` section no controller runs and
/// the policy is not used. To record the run, attach the observer to `world` first,
/// as for [`run`]. The scenario's `policy` is not read: the rules are those given.
pub fn run_with_policy(
    scenario: &Scenario,
    world: impl Into<Built>,
    policy: Box<dyn TrafficPolicy>,
) -> Result<Summary, ScenarioError> {
    let Built { world, files } = world.into();
    let make = |w: &World| set_up(scenario, files.as_ref(), w, connect::with_policy(w, policy));
    run_controller(scenario, world, false, make, on_the_spot, None).map(|(summary, _)| summary)
}

/// What a run needs to record the controller's inputs ([`run_recorded`]).
#[derive(Debug)]
pub struct InputRecording {
    /// The text of the scenario's layout file
    /// ([`layout_text`](crate::traffic_setup::layout_text)).
    pub lif: String,
    /// The traffic rules of the run; [`rules`](crate::traffic_setup::rules) makes
    /// the traffic module's.
    pub rules: Rules,
    /// Where the recording is written (best buffered).
    pub output: Box<dyn Output>,
}

/// Like [`run_with`] with the rules of `recording`, and the controller's inputs
/// are written to its output (see [`botsim_replay`]): the setup, and the time and
/// the inbox of every cycle with the checksums. The summary is the same as without.
/// The scenario's `policy` is not read: the rules are `recording.rules`.
///
/// The second value says whether the recording was written whole; a failure to
/// write does not stop the run. An error if the scenario has no `[jobs]` section
/// (no controller runs), or if the recording cannot be started.
pub fn run_recorded(
    scenario: &Scenario,
    world: impl Into<Built>,
    measure_time: bool,
    recording: InputRecording,
) -> Result<(Summary, Result<(), botsim_replay::Error>), String> {
    let Built { world, files } = world.into();
    if scenario.jobs.is_none() {
        return Err("a scenario without [jobs] has no controller to record".into());
    }
    let InputRecording { lif, rules, output } = recording;
    let config = connect::config(&world);
    let calls = set_up_calls(scenario, files.as_ref(), &config);
    let setup = Setup {
        lif,
        config,
        rules,
        dispatch: Dispatch::Baseline,
        calls,
    };
    let recorder = Recorder::new(output, &setup).map_err(|e| e.to_string())?;
    // (made from what was written down, as a replay makes it)
    let controller = botsim_replay::controller(&setup).map_err(|e| e.to_string())?;
    let mut connected = connect::with_controller(&world, |_| controller);
    connected.record(recorder);
    let (summary, controller) = run_controller(
        scenario,
        world,
        measure_time,
        |_| connected,
        on_the_spot,
        None,
    )
    .map_err(|e| e.to_string())?;
    let written = controller
        .and_then(|mut connected| connected.finish_recording())
        .unwrap_or(Ok(()));
    Ok((summary, written))
}

/// The set-up calls the scenario makes on its controller, in their order. Without
/// `files` the rules made from them are left out.
fn set_up_calls(scenario: &Scenario, files: Option<&SiteFiles>, config: &Config) -> Vec<Call> {
    let mut calls = vec![
        Call::LoadWeight(scenario.server.route_load_weight),
        Call::WaitWeight(scenario.server.route_wait_weight),
    ];
    if let Some(seconds) = scenario.mqtt.as_ref().and_then(|m| m.resend_after) {
        calls.push(Call::ResendAfter(seconds));
    }
    // robots with a low battery go to a charger (only with chargers in the world)
    if scenario.site.charger_power_w.is_some() {
        calls.push(Call::Charging(ChargePolicy {
            low: scenario.server.charge_low,
            high: CHARGE_HIGH.max(scenario.server.charge_low),
            critical: 10.0,
        }));
        calls.extend(files.and_then(|files| energy_call(scenario, files)));
        // (checked when the scenario was read)
        if let Ok(Some((from_ms, to_ms, below))) = scenario.charge_break() {
            calls.push(Call::ChargeBreak(ChargeBreak {
                from_ms,
                to_ms,
                below,
            }));
        }
    }
    calls.extend(files.and_then(|files| trays_call(scenario, files)));
    if scenario.server.conflict_reservation
        && let Some(files) = files
    {
        let (edges, nodes, node_nodes) = conflict_input(scenario, files, config);
        calls.push(Call::Conflicts(edges));
        calls.push(Call::NodeConflicts(nodes));
        calls.push(Call::NodeNodeConflicts(node_nodes));
    }
    calls
}

/// The set-up call for robots that carry several totes: `None` if no robot group has
/// more than one tray.
fn trays_call(scenario: &Scenario, files: &SiteFiles) -> Option<Call> {
    // (two groups that differ are refused when the world is built)
    let types = scenario.tray_types(&files.factsheets).ok()?;
    (!types.is_empty()).then(|| Call::Trays {
        window: scenario.jobs.as_ref().and_then(|j| j.trip_window),
        types,
    })
}

/// The energy rule's set-up call (I1b): the batteries of the robot types, read from the
/// factsheets. `None` (the old rules apply) if there are no batteries.
fn energy_call(scenario: &Scenario, files: &SiteFiles) -> Option<Call> {
    let types = scenario.energy_types(&files.factsheets).ok()?;
    if types.is_empty() {
        return None;
    }
    Some(Call::Energy {
        reserve: scenario.server.charge_reserve,
        types: types
            .into_iter()
            .map(|t| {
                let energy = TypeEnergy {
                    capacity_wh: t.capacity_wh,
                    drive_wh_per_m: t.drive_wh_per_m,
                    work_w: t.work_w,
                    work_seconds: t.work_seconds,
                };
                (t.manufacturer, t.series, energy)
            })
            .collect(),
    })
}

/// `connected`, made for `world`, with the scenario's set-up calls made on its
/// controller.
fn set_up<P: TrafficPolicy>(
    scenario: &Scenario,
    files: Option<&SiteFiles>,
    world: &World,
    mut connected: Connected<P>,
) -> Connected<P> {
    let calls = set_up_calls(scenario, files, &connect::config(world));
    apply(&mut connected.controller, &calls);
    connected
}

/// What connects the robots to somebody else's controller, in one step.
type Outside<'a, E> = &'a mut dyn FnMut(&mut World) -> Result<(), E>;

/// The run itself; `make` builds the controller for the world, ready for its first
/// cycle. The controller is returned with the summary. With `outside`, no
/// controller runs: it is called before every step of the world, and once at the
/// end, to connect the robots to somebody else's.
fn run_controller<P: TrafficPolicy, E: From<ScenarioError>>(
    scenario: &Scenario,
    mut world: World,
    measure_time: bool,
    make: impl FnOnce(&World) -> Connected<P>,
    // between the controller and the world, once before each step: a cycle with
    // the new jobs, or `None` in a step without a cycle
    mut cycle: impl FnMut(&mut Connected<P>, &mut World, Option<Vec<Job>>) -> Result<(), E>,
    mut outside: Option<Outside<'_, E>>,
) -> Result<(Summary, Option<Connected<P>>), E> {
    let ticks = ticks_for(scenario.run.duration, scenario.sim.time_step);
    let mut generator = scenario.job_generator(world.graph())?;
    // (a controller only with jobs)
    let mut controller = (outside.is_none() && generator.is_some()).then(|| make(&world));
    let mut created = 0;
    let mut clock = StepClock::default();
    let mut stopped_at_first_deadlock = false;
    let mut periods = Periods::new(scenario);
    let start = Millis(world.now_ms());
    // the controller has a cycle in every `every`th step of the world
    let every = scenario.cycle_steps();
    // the jobs that came since its last cycle
    let mut new: Vec<Job> = Vec::new();

    while world.tick() < ticks {
        // one step: new jobs → on a cycle, the controller → the world moves
        if let (Some(g), Some(c)) = (generator.as_mut(), controller.as_mut()) {
            let waiting = new.len();
            new.extend(g.step(Millis(world.now_ms())));
            created += new.len() - waiting;
            if let Some(p) = periods.as_mut() {
                p.arrived(world.tick(), &new[waiting..]);
            }
            if world.tick().is_multiple_of(every) {
                let jobs = std::mem::take(&mut new);
                let mut done = Ok(());
                clock.time(measure_time, || done = cycle(c, &mut world, Some(jobs)));
                done?;
            } else {
                cycle(c, &mut world, None)?;
            }
        }
        if let Some(robots) = outside.as_mut() {
            robots(&mut world)?;
        }
        world.step();
        if let (Some(p), Some(c)) = (periods.as_mut(), controller.as_ref()) {
            p.stepped(world.tick(), || c.pending().count() + new.len());
        }
        if scenario.run.stop_at_first_deadlock && !world.deadlocks().is_empty() {
            stopped_at_first_deadlock = true;
            break;
        }
    }
    if let Some(c) = controller.as_mut() {
        // see jobs that finished in the last step
        let mut done = Ok(());
        clock.time(measure_time, || done = cycle(c, &mut world, Some(new)));
        done?;
    }
    if let Some(robots) = outside.as_mut() {
        robots(&mut world)?;
    }
    let (jobs, metrics) = match &controller {
        Some(c) => {
            let m = c.metrics(world.time());
            let waiting_for_robot = c.pending().count();
            (
                JobsSummary {
                    created,
                    done: c.completed().len(),
                    waiting_for_robot,
                    in_progress: c.busy(),
                    rejected: c.rejected().len(),
                    rerouted: c.reroutes(),
                },
                MetricsSummary {
                    throughput_per_hour: m.throughput_per_hour,
                    job_time_avg_seconds: (!c.completed().is_empty()).then(|| {
                        let ticks: u64 = c
                            .completed()
                            .iter()
                            .map(|d| steps_of(d.finished.millis_since(d.assigned), world.dt()))
                            .sum();
                        round_micro(ticks as f64 * world.dt() / c.completed().len() as f64)
                    }),
                    waiting_avg_seconds: m.waiting_avg_seconds.map(round_micro),
                    waiting_max_seconds: m.waiting_max_seconds.map(round_micro),
                },
            )
        }
        None => (
            JobsSummary {
                created: 0,
                done: 0,
                waiting_for_robot: 0,
                in_progress: 0,
                rejected: 0,
                rerouted: 0,
            },
            MetricsSummary {
                throughput_per_hour: 0.0,
                job_time_avg_seconds: None,
                waiting_avg_seconds: None,
                waiting_max_seconds: None,
            },
        ),
    };
    let ids: Vec<_> = world.robot_ids().cloned().collect();
    let robots = ids
        .iter()
        // (the ids come from the world, so every lookup succeeds; a robot that
        // somehow cannot be read is left out of the list)
        .filter_map(|id| {
            let p = world.pose(id).ok()?;
            // (the robot's own last node, as its report says it: with a message
            // delay an old one)
            let report = world.report(world.robot_no(id)?).ok()?;
            let last_node = report.state.route.last_node();
            let last_node_id = last_node
                .and_then(|n| world.graph().nodes.get(n.node))
                .map(|n| n.id.clone())
                .unwrap_or_default();
            let spec = world.spec(id).ok()?;
            Some(RobotSummary {
                manufacturer: id.manufacturer.clone(),
                series_name: spec.series_name.clone(),
                jobs_done: controller.as_ref().map_or(0, |c| {
                    c.completed().iter().filter(|d| d.robot == *id).count()
                }),
                serial_number: id.serial_number.clone(),
                map_id: world.graph().maps.get(p.map).cloned().unwrap_or_default(),
                x: p.x,
                y: p.y,
                heading: p.heading,
                max_speed: round_micro(spec.limits.max_speed),
                last_node_id,
            })
        })
        .collect();
    let name =
        |id: &botsim_model::robot::RobotId| format!("{}/{}", id.manufacturer, id.serial_number);
    let collisions: Vec<_> = world
        .collisions()
        .iter()
        .map(|c| CollisionSummary {
            tick: c.tick,
            time: seconds(c.tick, world.dt()),
            robots: [name(&c.a), name(&c.b)],
        })
        .collect();
    let dt = world.dt();
    let deadlocks: Vec<_> = world
        .deadlocks()
        .iter()
        .map(|d| DeadlockSummary {
            robots: d.robots.iter().map(name).collect(),
            first_seen_time: seconds(d.first_seen_tick, dt),
            detected_time: seconds(d.detected_tick, dt),
            ended_time: d.ended_tick.map(|t| seconds(t, dt)),
            duration_seconds: seconds(d.ended_tick.unwrap_or(world.tick()) - d.first_seen_tick, dt),
        })
        .collect();
    let periods = match (periods, &controller) {
        (Some(p), Some(c)) => {
            let end = Millis(world.now_ms());
            p.finish(c, start, end, world.tick(), world.dt())
        }
        _ => Vec::new(),
    };
    let summary = Summary {
        timing: measure_time.then(|| clock.report()),
        scenario: scenario.run.name.clone(),
        deadlock_count: deadlocks.len(),
        deadlocks,
        standstill_count: world.standstill_count(),
        parking: controller
            .as_ref()
            .filter(|c| c.parking_places() > 0)
            .map(|c| ParkingSummary {
                places: c.parking_places(),
                trips: c.park_trips(),
                no_free_place: c.no_free_parking(),
            }),
        keep_clear: controller
            .as_ref()
            .filter(|_| world.route_areas().iter().any(|a| a.keep_clear))
            .map(|c| KeepClearSummary {
                trips: c.keep_clear_trips(),
                no_free_place: c.no_free_waiting(),
            }),
        random_stops: world.random_stops(),
        safety_stops: world.safety_stops(),
        obstacles: world.obstacle_report().map(|o| ObstacleSummary {
            stops: o.stops,
            stopped_seconds: round_micro(o.stopped_seconds),
            contacts: o.contacts,
        }),
        people: world.people_report().map(|p| PeopleSummary {
            stops: p.stops,
            stopped_seconds: round_micro(p.stopped_seconds),
            contacts_by_robot: p.contacts_by_robot,
            contacts_by_person: p.contacts_by_person,
            waited_seconds: round_micro(p.waited_seconds),
            longest_wait_seconds: round_micro(p.longest_wait_seconds),
            waited_for_people_seconds: round_micro(p.waited_for_people_seconds),
            longest_wait_for_people_seconds: round_micro(p.longest_wait_for_people_seconds),
            squeezes: p.squeezes,
            sat: p.sat,
            stood: p.stood,
            turned_back: p.turned_back,
            lifts: world
                .people_lift_report()
                .into_iter()
                .map(|l| PeopleLiftSummary {
                    lift: l.lift,
                    rides: l.rides,
                    mean_wait_seconds: if l.boarded == 0 {
                        0.0
                    } else {
                        round_micro(l.waited_seconds / l.boarded as f64)
                    },
                    longest_wait_seconds: round_micro(l.longest_wait_seconds),
                    left_behind: l.left_behind,
                })
                .collect(),
        }),
        battery: world.battery_report().map(|b| BatterySummary {
            robots: b.robots,
            ran_empty: b.ran_empty,
            empty_at_end: b.empty_now,
            charging_seconds: round_micro(b.charging_seconds),
            charge_trips: controller.as_ref().map_or(0, |c| c.charge_trips()),
            waiting_for_charger_seconds: round_micro(
                controller.as_ref().map_or(0.0, |c| c.charge_wait_seconds()),
            ),
            energy_charge_trips: controller.as_ref().map_or(0, |c| c.energy_charge_trips()),
            energy_fallback_jobs: controller.as_ref().map_or(0, |c| c.energy_fallback_jobs()),
        }),
        lifts: world
            .lifts()
            .iter()
            .map(|l| LiftSummary {
                id: l.id.clone(),
                floor_map_id: world
                    .lift_floor_map(&l.id, l.floor)
                    .unwrap_or_default()
                    .to_string(),
                door: door_name(l.door).to_string(),
                door_id: l.door_id.clone(),
                queued_calls: l.queue.len(),
            })
            .collect(),
        doors: world
            .doors()
            .iter()
            .map(|d| DoorSummary {
                id: d.id.clone(),
                state: door_name(d.state).to_string(),
            })
            .collect(),
        zone_set: world.zones().first().map(|z| zone_set_summary(&world, z)),
        other_zone_sets: world
            .zones()
            .iter()
            .skip(1)
            .map(|z| zone_set_summary(&world, z))
            .collect(),
        collision_count: collisions.len(),
        collisions,
        jobs,
        metrics,
        periods,
        waiting_for_others: controller.as_ref().map(|_| waiting_summary(&world)),
        seed: scenario.run.seed,
        duration: scenario.run.duration,
        time_step: scenario.sim.time_step,
        ticks: world.tick(),
        stopped_at_first_deadlock,
        robots,
    };
    Ok((summary, controller))
}

fn zone_set_summary(world: &World, z: &ZoneSet) -> ZoneSetSummary {
    ZoneSetSummary {
        zone_set_id: z.id.as_str().to_string(),
        map_id: world.graph().maps[z.map].clone(),
        zones: z
            .zones
            .iter()
            .map(|zone| ZoneEntry {
                zone_id: zone.id.as_str().to_string(),
                zone_type: zone.kind.name().to_string(),
            })
            .collect(),
    }
}

/// What the baseline reads of the conflict map: edge pairs, node-edge pairs and
/// node-node pairs.
type ConflictLists = (
    Vec<ConflictInput>,
    Vec<NodeConflictInput>,
    Vec<NodeNodeConflictInput>,
);

/// The conflict map of the layout for the fleet (`botsim-space`): edge pairs whose
/// swept outlines overlap or come nearer than the scenario's `conflict_clearance`
/// and that have no node in common (the node reservation covers the others), nodes
/// against edges, and all pairs of nodes too close for a robot on each, all by the
/// numbers of the controller made from `config`. Empty if a factsheet gives no
/// robot type or the layout is not a graph.
fn conflict_input(scenario: &Scenario, files: &SiteFiles, config: &Config) -> ConflictLists {
    let none = (Vec::new(), Vec::new(), Vec::new());
    let mut types: Vec<TypeRef> = Vec::new();
    for factsheet in &files.factsheets {
        let Ok(t) = TypeRef::from_factsheet(factsheet) else {
            return none;
        };
        if !types.iter().any(|x| x.name == t.name) {
            types.push(t);
        }
    }
    let options = MapOptions {
        clearance: scenario.server.conflict_clearance,
        ..MapOptions::default()
    };
    let Some(map) = botsim_space::compute(&files.lif, &types, &options) else {
        return none;
    };
    // from the map's names to the controller's numbers; what names a type that is
    // not in the fleet, or a node or edge that is not in the layout, is left out
    let graph = &config.graph;
    let fleet = config.robot_types();
    let type_no = |name: &str| fleet.iter().position(|t| t == name);
    let node_ids: std::collections::HashMap<&str, usize> = graph
        .nodes
        .iter()
        .enumerate()
        .map(|(i, n)| (n.id.as_str(), i))
        .collect();
    let edge_ids: std::collections::HashMap<&str, usize> = graph
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| (e.id.as_str(), i))
        .collect();
    let node = |id: &str| node_ids.get(id).copied();
    let edge = |id: &str| edge_ids.get(id).copied();
    let edges = map
        .pairs
        .into_iter()
        .filter_map(|p| {
            Some(ConflictInput {
                type_a: type_no(&p.type_a)?,
                type_b: type_no(&p.type_b)?,
                edges: p
                    .conflicts
                    .into_iter()
                    .filter(|c| !c.shares_node && c.junction_nodes.is_some())
                    .filter_map(|c| Some((edge(&c.edge_a)?, edge(&c.edge_b)?)))
                    .collect(),
            })
        })
        .collect();
    // a robot standing on a node against an edge that does not touch it
    let nodes = map
        .node_pairs
        .into_iter()
        .filter_map(|p| {
            Some(NodeConflictInput {
                type_node: type_no(&p.type_node)?,
                type_edge: type_no(&p.type_edge)?,
                pairs: p
                    .conflicts
                    .into_iter()
                    .filter(|c| c.junction_nodes.is_some())
                    .filter_map(|c| Some((node(&c.node)?, edge(&c.edge)?)))
                    .collect(),
            })
        })
        .collect();
    // two robots on two nodes
    let node_nodes = map
        .node_node_pairs
        .into_iter()
        .filter_map(|p| {
            Some(NodeNodeConflictInput {
                type_a: type_no(&p.type_a)?,
                type_b: type_no(&p.type_b)?,
                pairs: p
                    .conflicts
                    .into_iter()
                    .filter_map(|c| Some((node(&c.node_a)?, node(&c.node_b)?)))
                    .collect(),
            })
        })
        .collect();
    (edges, nodes, node_nodes)
}
