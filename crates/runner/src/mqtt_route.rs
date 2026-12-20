//! **The route through an MQTT broker** (a scenario with `[mqtt]`): the
//! controller and the simulated robots talk VDA 5050 through the broker.
//!
//! - States, orders, instant actions, responses and zone sets go through the
//!   broker (`botsim-mqtt`); the translation is that of [`crate::vda_route`].
//!   Instant actions that cannot be written are left out, and counted.
//! - Doors and lifts are outside VDA 5050 and go directly.
//! - With `fleet = "external"` only the robots are connected: their factsheets
//!   go out once (retained), their states when something happens and at least
//!   every 30 s, and somebody else's controller sends what arrives.
//! - With `version = "2.1"` those robots speak VDA 5050 2.1. An order that
//!   cannot be converted stands as a warning in the robot's state until it has
//!   another order. A new order also takes out of the state the instant actions
//!   that are over, as 2.1 has it.
//! - An `[[mqtt.outage]]` cuts a robot's connection for a time: the broker sends
//!   its last will, the robot goes on with its order but hears and says nothing,
//!   and after the outage it connects again and sends its state at once.
//! - An `[[mqtt.loss]]` loses single messages of a robot: from a time on, the next
//!   `count` orders, instant actions or states of it never arrive. Its connection
//!   stays.
//! - The world runs at most `speed` times as fast as real time. When a message
//!   arrives depends on the broker and the computer, so a run is not repeatable.

use std::thread;
use std::time::{Duration, Instant};

use botsim_model::job::Job;
use botsim_model::robot::RobotId;
use botsim_mqtt::{Event, Fleet, FleetEvent, Robots, Version};
use botsim_server::cycle::Message;
use botsim_server::policy::TrafficPolicy;
use botsim_sim::world::World;
use botsim_vda::translator::RobotMessage;

use crate::connect::{self, Connected};
use crate::scenario::{FleetController, LostMessage, MqttSpec, MqttVersion};
use crate::vda_route::VdaRoute;

mod events;

use events::Events;

/// The connections of one run to the broker.
pub struct Broker {
    /// botsim's fleet server; `None` if somebody else's controller drives.
    fleet: Option<Fleet>,
    robots: Robots,
    /// What the robots sent last, if only events are sent (somebody else's
    /// controller drives); botsim's own takes every step's state.
    events: Option<Events>,
    /// The shortest time between two states of each robot, in ms.
    state_intervals: Vec<(RobotId, i64)>,
    /// Real time for one step of the world.
    pace: Duration,
    /// When the first cycle ran, and at which tick.
    started: Option<(Instant, u64)>,
    /// Messages on the run's topics that could not be read, and the first.
    unreadable: (u64, Option<String>),
    /// The scenario's `[[mqtt.outage]]`s.
    outages: Vec<Outage>,
    /// The scenario's `[[mqtt.loss]]`es.
    losses: Vec<Loss>,
    /// How many messages were lost so far.
    lost: u64,
}

/// Messages of a robot that are lost from a time on.
struct Loss {
    robot: RobotId,
    message: LostMessage,
    from_s: f64,
    /// How many are still to be lost.
    left: u32,
}

/// A robot's connection that is cut for a time (seconds since the start of the run).
struct Outage {
    robot: RobotId,
    cut_s: f64,
    back_s: f64,
    /// 0: not yet cut, 1: cut, 2: connected again.
    phase: u8,
}

impl Broker {
    /// Connect each of `robots` as `spec` says, and before them the fleet server's
    /// side if botsim's controller drives, for a world of steps of `dt` seconds.
    pub fn connect(spec: &MqttSpec, dt: f64, robots: &[RobotId]) -> Result<Broker, String> {
        let failed = |e: botsim_mqtt::Error| {
            let said = format!("{}:{}: {e}", spec.host, spec.port);
            if said.contains("Connection refused") {
                format!("{said} (is an MQTT broker running there?)")
            } else {
                said
            }
        };
        // (the fleet server first, so that it hears the robots' first states)
        let fleet = match spec.fleet {
            FleetController::Botsim => Some(
                Fleet::connect(&spec.host, spec.port, &spec.interface, robots).map_err(failed)?,
            ),
            FleetController::External => None,
        };
        let mut outages = Vec::new();
        for (i, o) in spec.outages.iter().enumerate() {
            let robot = RobotId::new(&o.manufacturer, &o.serial);
            if !robots.contains(&robot) {
                return Err(format!(
                    "[[mqtt.outage]] {}: no robot {}/{}",
                    i + 1,
                    o.manufacturer,
                    o.serial
                ));
            }
            outages.push(Outage {
                robot,
                cut_s: o.at,
                back_s: o.at + o.length,
                phase: 0,
            });
        }
        let mut losses = Vec::new();
        for (i, l) in spec.losses.iter().enumerate() {
            let robot = RobotId::new(&l.manufacturer, &l.serial);
            if !robots.contains(&robot) {
                return Err(format!(
                    "[[mqtt.loss]] {}: no robot {}/{}",
                    i + 1,
                    l.manufacturer,
                    l.serial
                ));
            }
            losses.push(Loss {
                robot,
                message: l.message,
                from_s: l.at,
                left: l.count,
            });
        }
        let version = match spec.version {
            MqttVersion::V301 => Version::V301,
            MqttVersion::V21 => Version::V21,
        };
        let robots = Robots::connect_as(version, &spec.host, spec.port, &spec.interface, robots)
            .map_err(failed)?;
        let pace = Duration::try_from_secs_f64(dt / spec.speed)
            .map_err(|_| "[mqtt] speed is too small".to_string())?;
        let events = fleet
            .is_none()
            .then(|| Events::new(version == Version::V21));
        Ok(Broker {
            fleet,
            robots,
            events,
            state_intervals: Vec::new(),
            pace,
            started: None,
            unreadable: (0, None),
            outages,
            losses,
            lost: 0,
        })
    }

    /// Is this message of `robot`, at `now_s` seconds since the start of the run, one
    /// that an `[[mqtt.loss]]` loses? If so it is counted and used up.
    fn is_lost(&mut self, robot: &RobotId, message: LostMessage, now_s: f64) -> bool {
        let Some(loss) = self
            .losses
            .iter_mut()
            .find(|l| l.left > 0 && l.message == message && l.robot == *robot && now_s >= l.from_s)
        else {
            return false;
        };
        loss.left -= 1;
        self.lost = self.lost.saturating_add(1);
        true
    }

    /// Cut the connections that are to be cut by `now_s` (seconds since the start of
    /// the run) and connect those that are to be again. A robot that is connected
    /// again has its state sent at once.
    fn apply_outages(&mut self, now_s: f64) -> Result<(), String> {
        for o in &mut self.outages {
            if o.phase == 0 && now_s >= o.cut_s {
                self.robots.cut(&o.robot).map_err(|e| e.to_string())?;
                o.phase = 1;
            }
            if o.phase == 1 && now_s >= o.back_s {
                self.robots.reconnect(&o.robot).map_err(|e| e.to_string())?;
                if let Some(events) = self.events.as_mut() {
                    events.order_arrived(&o.robot);
                }
                o.phase = 2;
            }
        }
        Ok(())
    }

    /// [`connect::step`] through the broker; with no `new_jobs`, a step between
    /// two cycles of the controller ([`connect::collect`]). `connected` must be on
    /// the route through `vda`. The messages travel while the run goes on: what was
    /// sent in one cycle is taken in this one or a later one. An error if the
    /// broker is lost.
    pub fn step<P: TrafficPolicy>(
        &mut self,
        connected: &mut Connected<P>,
        world: &mut World,
        new_jobs: Option<Vec<Job>>,
    ) -> Result<(), String> {
        let tick = world.tick();
        let Some(route) = connected.route.as_mut() else {
            return Err("the controller is not on the route through vda".to_string());
        };
        self.apply_outages(world.time())?;
        // the robots say where they are
        let count = connected.controller.robots().count();
        self.publish_states(route, world, count, &[])?;
        self.wait(tick);
        // the fleet server takes what has arrived
        while let Some(event) = self.fleet.as_mut().and_then(|f| f.try_event()) {
            match event {
                FleetEvent::State(state) => {
                    connected
                        .inbox
                        .robots
                        .extend(route.read_state(&state, tick));
                }
                FleetEvent::Unreadable { topic, reason } => self.unreadable(topic, reason),
                FleetEvent::Lost { reason } => {
                    return Err(format!("the fleet server lost the broker: {reason}"));
                }
            }
        }
        let mut lifts = world.lift_reports();
        lifts.truncate(connected.lifts);
        connected.inbox.lifts.append(&mut lifts);
        let Some(new_jobs) = new_jobs else {
            // what was sent before still arrives
            return self.take_messages(world, |world, message| {
                connected.receive(world, message);
            });
        };
        let output = connect::cycle(connected, world, new_jobs);
        for message in &output.messages {
            match message {
                Message::Robot(message) => {
                    let route = connected.route.as_mut();
                    if let Some(written) = route.and_then(|r| r.write(world, message))
                        && let Some(fleet) = self.fleet.as_mut()
                    {
                        fleet.publish(&written.message).map_err(|e| e.to_string())?;
                    }
                }
                Message::Door(_) | Message::Lift(_) => connected.send(world, message),
            }
        }
        connect::publish(world, output);
        self.take_messages(world, |world, message| {
            connected.receive(world, message);
        })
    }

    /// Publish every robot's factsheet, and keep from it the shortest time
    /// between its states. Call it once, before the first
    /// [`Broker::step_robots`].
    pub(crate) fn publish_factsheets(&mut self, world: &World) -> Result<(), String> {
        for id in world.robot_ids() {
            let factsheet = world.factsheet(id).map_err(|e| e.to_string())?;
            let seconds = factsheet.protocol_limits.timing.minimum_state_interval;
            // (not a number or below 0: no limit)
            let ms = (seconds * 1000.0).max(0.0) as i64;
            self.state_intervals.push((id.clone(), ms));
            self.robots
                .publish_factsheet(&factsheet)
                .map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    /// The step of a run that only has the robots: their states go out, and they
    /// get what has arrived. `count` is how many of the world's robots `route`
    /// knows, and `start_nodes` the node each robot starts on: a robot reports it
    /// as its last node until it has an order, so that the other controller knows
    /// where to begin one. An error if the broker is lost.
    pub(crate) fn step_robots(
        &mut self,
        route: &mut VdaRoute,
        count: usize,
        start_nodes: &[(RobotId, String)],
        world: &mut World,
    ) -> Result<(), String> {
        self.apply_outages(world.time())?;
        self.publish_states(route, world, count, start_nodes)?;
        self.wait(world.tick());
        self.take_messages(world, |world, message| route.receive(world, message))
    }

    /// Publish the state of each of the first `count` robots of the world. A state
    /// without a last node gets the robot's of `start_nodes`, if it has one there.
    fn publish_states(
        &mut self,
        route: &mut VdaRoute,
        world: &mut World,
        count: usize,
        start_nodes: &[(RobotId, String)],
    ) -> Result<(), String> {
        let tick = world.tick();
        let mut reports = world.reports();
        reports.truncate(count);
        for report in &reports {
            if let Some(mut state) = route.write_state(report, tick) {
                let start = start_nodes.iter().find(|(id, _)| {
                    id.manufacturer == state.manufacturer && id.serial_number == state.serial_number
                });
                if state.last_node_id.is_empty()
                    && let Some((_, node)) = start
                {
                    state.last_node_id.clone_from(node);
                }
                if let Some(events) = self.events.as_mut() {
                    let id = RobotId::new(&state.manufacturer, &state.serial_number);
                    // (only another controller pauses: botsim's link has no such field)
                    state.paused = Some(world.is_paused(&id).map_err(|e| e.to_string())?);
                    events.add_refused(&mut state);
                    events.drop_old_instant_actions(&mut state);
                    // the factsheet goes before the state that says it went
                    if let Some(header_id) = events.factsheet_asked(&state) {
                        let mut factsheet = world.factsheet(&id).map_err(|e| e.to_string())?;
                        factsheet.header_id = header_id;
                        self.robots
                            .publish_factsheet(&factsheet)
                            .map_err(|e| e.to_string())?;
                    }
                    let min_ms = self.state_intervals.iter().find(|(id, _)| {
                        id.manufacturer == state.manufacturer
                            && id.serial_number == state.serial_number
                    });
                    let min_ms = min_ms.map_or(0, |(_, ms)| *ms);
                    if !events.take(&mut state, world.now_ms(), min_ms) {
                        continue;
                    }
                    events.went_out(&state);
                }
                // (a lost state is sent, as far as the robot knows)
                let id = RobotId::new(&state.manufacturer, &state.serial_number);
                if self.is_lost(&id, LostMessage::State, world.time()) {
                    continue;
                }
                self.robots
                    .publish_state(&state)
                    .map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }

    /// The robots take what has arrived.
    fn take_messages(
        &mut self,
        world: &mut World,
        mut receive: impl FnMut(&mut World, &RobotMessage),
    ) -> Result<(), String> {
        while let Some(event) = self.robots.try_event() {
            match event {
                Event::Message { robot, message } => {
                    let kind = match &message {
                        RobotMessage::Order(_) => Some(LostMessage::Order),
                        RobotMessage::InstantActions(_) => Some(LostMessage::InstantActions),
                        _ => None,
                    };
                    if let Some(kind) = kind
                        && self.is_lost(&robot, kind, world.time())
                    {
                        continue;
                    }
                    if let (Some(events), RobotMessage::Order(_)) = (self.events.as_mut(), &message)
                    {
                        events.order_arrived(&robot);
                    }
                    receive(world, &message);
                }
                Event::Unreadable {
                    robot,
                    topic,
                    reason,
                } => {
                    if let Some(events) = self.events.as_mut().filter(|e| e.speaks_21()) {
                        events.unreadable(robot, topic.clone(), reason.clone());
                    }
                    self.unreadable(topic, reason);
                }
                Event::Refused {
                    robot,
                    order_id,
                    order_update_id,
                    reason,
                } => {
                    // (only 2.1 robots refuse here, and they have another controller)
                    if let Some(events) = self.events.as_mut() {
                        events.order_refused(robot, order_id, order_update_id, reason);
                    }
                }
                Event::Lost { robot, reason } => {
                    return Err(format!(
                        "robot {}/{} lost the broker: {reason}",
                        robot.manufacturer, robot.serial_number
                    ));
                }
            }
        }
        Ok(())
    }

    /// Say goodbye to the broker. What came of the run that should be told is
    /// returned, a line each.
    pub fn close(self) -> Vec<String> {
        let mut notes = Vec::new();
        if self.lost > 0 {
            notes.push(format!("{} messages lost as [[mqtt.loss]] said", self.lost));
        }
        if let (count, Some(first)) = self.unreadable {
            notes.push(format!(
                "{count} messages from the broker could not be read, the first: {first}"
            ));
        }
        for closed in [Some(self.robots.close()), self.fleet.map(Fleet::close)] {
            if let Some(Err(error)) = closed {
                notes.push(format!("closing: {error}"));
            }
        }
        notes
    }

    /// Wait until the real time of the world's tick `tick` has come.
    fn wait(&mut self, tick: u64) {
        let (start, first) = *self.started.get_or_insert_with(|| (Instant::now(), tick));
        let steps = u32::try_from(tick.saturating_sub(first)).unwrap_or(u32::MAX);
        let due = self.pace.checked_mul(steps);
        if let Some(rest) = due.and_then(|due| due.checked_sub(start.elapsed())) {
            thread::sleep(rest);
        }
    }

    fn unreadable(&mut self, topic: String, reason: String) {
        self.unreadable.0 = self.unreadable.0.saturating_add(1);
        self.unreadable
            .1
            .get_or_insert_with(|| format!("{topic}: {reason}"));
    }
}
