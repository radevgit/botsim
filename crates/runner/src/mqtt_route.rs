//! **The route through an MQTT broker** (a scenario with `[mqtt]`): the
//! controller and the simulated robots talk VDA 5050 through the broker.
//!
//! - States, orders, instant actions, responses and zone sets go through the
//!   broker (`botsim-mqtt`); the translation is that of [`crate::vda_route`].
//!   Instant actions that cannot be written are left out, and counted.
//! - Doors and lifts are outside VDA 5050 and go directly.
//! - The world runs at most `speed` times as fast as real time. When a message
//!   arrives depends on the broker and the computer, so a run is not repeatable.

use std::thread;
use std::time::{Duration, Instant};

use botsim_model::job::Job;
use botsim_model::robot::RobotId;
use botsim_mqtt::{Event, Fleet, FleetEvent, Robots};
use botsim_server::cycle::Message;
use botsim_server::policy::TrafficPolicy;
use botsim_sim::world::World;

use crate::connect::{self, Connected};
use crate::scenario::MqttSpec;

/// The connections of one run to the broker.
pub struct Broker {
    fleet: Fleet,
    robots: Robots,
    /// Real time for one step of the world.
    pace: Duration,
    /// When the first cycle ran, and at which tick.
    started: Option<(Instant, u64)>,
    /// Messages on the run's topics that could not be read, and the first.
    unreadable: (u64, Option<String>),
}

impl Broker {
    /// Connect the fleet server's side and each of `robots` as `spec` says, for a
    /// world of steps of `dt` seconds.
    pub fn connect(spec: &MqttSpec, dt: f64, robots: &[RobotId]) -> Result<Broker, String> {
        let failed = |e: botsim_mqtt::Error| format!("{}:{}: {e}", spec.host, spec.port);
        // (the fleet server first, so that it hears the robots' first states)
        let fleet =
            Fleet::connect(&spec.host, spec.port, &spec.interface, robots).map_err(failed)?;
        let robots =
            Robots::connect(&spec.host, spec.port, &spec.interface, robots).map_err(failed)?;
        let pace = Duration::try_from_secs_f64(dt / spec.speed)
            .map_err(|_| "[mqtt] speed is too small".to_string())?;
        Ok(Broker {
            fleet,
            robots,
            pace,
            started: None,
            unreadable: (0, None),
        })
    }

    /// [`connect::step`] through the broker. `connected` must be on the route
    /// through `vda`. The messages travel while the run goes on: what was sent
    /// in one cycle is taken in this one or a later one. An error if the broker
    /// is lost.
    pub fn step<P: TrafficPolicy>(
        &mut self,
        connected: &mut Connected<P>,
        world: &mut World,
        new_jobs: impl IntoIterator<Item = Job>,
    ) -> Result<(), String> {
        let tick = world.tick();
        let Some(route) = connected.route.as_mut() else {
            return Err("the controller is not on the route through vda".to_string());
        };
        // the robots say where they are
        let mut reports = world.reports();
        reports.truncate(connected.controller.robots().count());
        for report in &reports {
            if let Some(state) = route.write_state(report, tick) {
                self.robots
                    .publish_state(&state)
                    .map_err(|e| e.to_string())?;
            }
        }
        self.wait(tick);
        // the fleet server takes what has arrived
        while let Some(event) = self.fleet.try_event() {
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
        let output = connect::cycle(connected, world, new_jobs);
        for message in &output.messages {
            match message {
                Message::Robot(message) => {
                    let route = connected.route.as_mut();
                    if let Some(written) = route.and_then(|r| r.write(world, message)) {
                        self.fleet
                            .publish(&written.message)
                            .map_err(|e| e.to_string())?;
                    }
                }
                Message::Door(_) | Message::Lift(_) => connected.send(world, message),
            }
        }
        connect::publish(world, output);
        // the robots take what has arrived
        while let Some(event) = self.robots.try_event() {
            match event {
                Event::Message { message, .. } => {
                    connected.receive(world, &message);
                }
                Event::Unreadable { topic, reason, .. } => self.unreadable(topic, reason),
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
        if let (count, Some(first)) = self.unreadable {
            notes.push(format!(
                "{count} messages from the broker could not be read, the first: {first}"
            ));
        }
        for closed in [self.robots.close(), self.fleet.close()] {
            if let Err(error) = closed {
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
