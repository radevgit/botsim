//! The fleet server's side: it listens to the robots' `state` and publishes what
//! the server says to them. One connection for all.

use std::collections::HashMap;
use std::sync::mpsc::{self, Receiver};

use botsim_model::robot::RobotId;
use botsim_vda::translator::{RobotMessage, identity_fits_topic};
use rumqttc::QoS;
use serde::Serialize;

use crate::session::{self, Opening, Session};
use crate::{Error, topic};

/// What has come from the broker to the fleet server.
#[derive(Debug)]
pub enum FleetEvent {
    /// A robot's state message.
    State(Box<vda5050::state::State>),
    /// A message on a robot's `state` topic that cannot be read, or that names
    /// another robot.
    Unreadable { topic: String, reason: String },
    /// The connection to the broker is lost and stays so.
    Lost { reason: String },
}

/// The fleet server's connection to a broker. [`Fleet::close`] says goodbye;
/// dropped without it, the connection is cut.
pub struct Fleet {
    interface: String,
    session: Session,
    events: Receiver<FleetEvent>,
}

impl Fleet {
    /// Connect to the broker at `host`:`port` and subscribe to the `state` of
    /// each of `robots`. (The `connection` messages are not listened to: the
    /// server has no use for them.)
    pub fn connect(
        host: &str,
        port: u16,
        interface: &str,
        robots: &[RobotId],
    ) -> Result<Fleet, Error> {
        if let Some(id) = robots.iter().find(|id| !identity_fits_topic(id)) {
            return Err(Error::Identity(id.clone()));
        }
        let filters: Vec<String> = robots
            .iter()
            .map(|id| topic(interface, id, "state"))
            .collect();
        let topics: HashMap<String, RobotId> = filters
            .iter()
            .cloned()
            .zip(robots.iter().cloned())
            .collect();
        let options = session::options("fleet", host, port);
        let opening = Opening::new(options, &filters, 256).map_err(Error::Fleet)?;
        let (sender, events) = mpsc::channel();
        let session = opening.run(move |arrived| {
            let event = match arrived {
                Ok((topic, payload)) => read(&topics, topic, payload),
                Err(reason) => FleetEvent::Lost { reason },
            };
            // (a receiver that is gone takes nothing)
            let _ = sender.send(event);
        });
        Ok(Fleet {
            interface: interface.to_string(),
            session,
            events,
        })
    }

    /// Publish a message to the robot it names, on the topic of its kind.
    pub fn publish(&self, message: &RobotMessage) -> Result<(), Error> {
        match message {
            RobotMessage::Order(m) => self.send(&m.manufacturer, &m.serial_number, "order", m),
            RobotMessage::InstantActions(m) => {
                self.send(&m.manufacturer, &m.serial_number, "instantActions", m)
            }
            RobotMessage::Responses(m) => {
                self.send(&m.manufacturer, &m.serial_number, "responses", m)
            }
            RobotMessage::ZoneSet(m) => self.send(&m.manufacturer, &m.serial_number, "zoneSet", m),
        }
    }

    fn send<T: Serialize>(
        &self,
        manufacturer: &str,
        serial: &str,
        name: &str,
        message: &T,
    ) -> Result<(), Error> {
        let id = RobotId::new(manufacturer, serial);
        let failed = |reason: String| Error::Broker {
            robot: id.clone(),
            reason,
        };
        let payload = serde_json::to_vec(message).map_err(|e| failed(e.to_string()))?;
        let topic = topic(&self.interface, &id, name);
        self.session
            .client
            .publish(topic, QoS::AtMostOnce, false, payload)
            .map_err(|e| failed(e.to_string()))
    }

    /// The next thing that has come from the broker, without waiting.
    pub fn try_event(&self) -> Option<FleetEvent> {
        self.events.try_recv().ok()
    }

    /// Disconnect.
    pub fn close(mut self) -> Result<(), Error> {
        self.session.disconnect().map_err(Error::Fleet)
    }
}

/// The state message on `topic`.
fn read(topics: &HashMap<String, RobotId>, topic: &str, payload: &[u8]) -> FleetEvent {
    let unreadable = |reason: String| FleetEvent::Unreadable {
        topic: topic.to_string(),
        reason,
    };
    let Some(robot) = topics.get(topic) else {
        return unreadable("not a topic that was asked for".to_string());
    };
    let state: vda5050::state::State = match serde_json::from_slice(payload) {
        Ok(state) => state,
        Err(error) => return unreadable(error.to_string()),
    };
    if state.manufacturer != robot.manufacturer || state.serial_number != robot.serial_number {
        let reason = format!("it names {}/{}", state.manufacturer, state.serial_number);
        return unreadable(reason);
    }
    FleetEvent::State(Box::new(state))
}
