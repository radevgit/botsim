//! botsim's messages as VDA 5050 3.0.1 over an MQTT broker.
//!
//! [`Robots`] is the robots' side. It holds one connection for each robot (the
//! last will belongs to a connection), publishes the robots' `state`, `factsheet`
//! and `connection` messages and hands on what arrives on `order`, `instantActions`,
//! `responses` and `zoneSet`. [`Fleet`] is the fleet server's side. The
//! translation between botsim's messages and VDA 5050 is `botsim-vda`'s; this
//! crate has the JSON, the topics and the connections.
//!
//! MQTT itself is the `rumqttc` client's. There is no TLS and no password, and a
//! lost connection is reported, not made again.
//!
//! Topics are `interfaceName/v3/manufacturer/serialNumber/topic` (VDA 5050
//! §4.2). QoS is 0, and 1 for `connection`, which is retained (§4.1, §6.5).

mod fleet;
mod session;
pub mod v21;

use std::fmt;
use std::sync::mpsc::{self, Receiver, Sender};
use std::time::{SystemTime, UNIX_EPOCH};

use botsim_model::protocol::PROTOCOL_VERSION;
use botsim_model::robot::RobotId;
use botsim_model::time::iso8601;
use botsim_vda::translator::{RobotMessage, identity_fits_topic};
use rumqttc::{LastWill, QoS};
use serde::de::DeserializeOwned;
use vda5050::connection::ConnectionState;

pub use fleet::{Fleet, FleetEvent};
use session::{Opening, Session};

/// The interface name VDA 5050 suggests.
pub const INTERFACE: &str = "vda5050";

/// The topics a robot subscribes to.
const INCOMING: [&str; 4] = ["order", "instantActions", "responses", "zoneSet"];

/// The topic `name` of the robot `id`.
pub fn topic(interface: &str, id: &RobotId, name: &str) -> String {
    let (manufacturer, serial) = (&id.manufacturer, &id.serial_number);
    format!("{interface}/v3/{manufacturer}/{serial}/{name}")
}

/// What has come from the broker to the robots.
#[derive(Debug)]
pub enum Event {
    /// A message to the robot.
    Message {
        robot: RobotId,
        message: RobotMessage,
    },
    /// A message on one of the robot's topics that cannot be read, or that names
    /// another robot. It is not handed on.
    Unreadable {
        robot: RobotId,
        topic: String,
        reason: String,
    },
    /// The robot's connection to the broker is lost and stays so.
    Lost { robot: RobotId, reason: String },
}

/// Why a side cannot do what was asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// The robot's identity cannot be a topic level.
    Identity(RobotId),
    /// No such robot was connected.
    UnknownRobot(RobotId),
    /// The broker did not take the robot's connection or a message of or to it.
    Broker { robot: RobotId, reason: String },
    /// The broker did not take the fleet server's connection or its end.
    Fleet(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = |id: &RobotId| format!("{}/{}", id.manufacturer, id.serial_number);
        match self {
            Error::Identity(id) => {
                write!(f, "robot {} cannot be a level of a topic", name(id))
            }
            Error::UnknownRobot(id) => write!(f, "robot {} is not connected", name(id)),
            Error::Broker { robot, reason } => {
                write!(f, "broker, for robot {}: {reason}", name(robot))
            }
            Error::Fleet(reason) => write!(f, "broker, for the fleet server: {reason}"),
        }
    }
}

impl std::error::Error for Error {}

/// The robots' connections to a broker. [`Robots::close`] says goodbye; dropped
/// without it, the connections are cut and the broker sends each robot's last
/// will (`CONNECTION_BROKEN`).
pub struct Robots {
    interface: String,
    links: Vec<(RobotId, Session)>,
    events: Receiver<Event>,
}

impl Robots {
    /// Connect each of `robots` to the broker at `host`:`port`. When this
    /// returns, every robot has subscribed to its topics and then published
    /// `ONLINE`.
    pub fn connect(
        host: &str,
        port: u16,
        interface: &str,
        robots: &[RobotId],
    ) -> Result<Robots, Error> {
        if let Some(id) = robots.iter().find(|id| !identity_fits_topic(id)) {
            return Err(Error::Identity(id.clone()));
        }
        let (sender, events) = mpsc::channel();
        let mut all = Robots {
            interface: interface.to_string(),
            links: Vec::new(),
            events,
        };
        for robot in robots {
            let session = robot_session(host, port, interface, robot, sender.clone())?;
            all.links.push((robot.clone(), session));
        }
        Ok(all)
    }

    /// Publish a robot's state message, to the topic of the robot it names.
    pub fn publish_state(&self, state: &vda5050::state::State) -> Result<(), Error> {
        let id = RobotId::new(&state.manufacturer, &state.serial_number);
        let Some((_, session)) = self.links.iter().find(|(robot, _)| *robot == id) else {
            return Err(Error::UnknownRobot(id));
        };
        let failed = |reason: String| Error::Broker {
            robot: id.clone(),
            reason,
        };
        let payload = serde_json::to_vec(state).map_err(|e| failed(e.to_string()))?;
        let topic = topic(&self.interface, &id, "state");
        session
            .client
            .publish(topic, QoS::AtMostOnce, false, payload)
            .map_err(|e| failed(e.to_string()))
    }

    /// Publish a robot's factsheet, retained, to the topic of the robot it
    /// names.
    pub fn publish_factsheet(
        &self,
        factsheet: &vda5050::factsheet::Factsheet,
    ) -> Result<(), Error> {
        let id = RobotId::new(&factsheet.manufacturer, &factsheet.serial_number);
        let Some((_, session)) = self.links.iter().find(|(robot, _)| *robot == id) else {
            return Err(Error::UnknownRobot(id));
        };
        let failed = |reason: String| Error::Broker {
            robot: id.clone(),
            reason,
        };
        let payload = serde_json::to_vec(factsheet).map_err(|e| failed(e.to_string()))?;
        let topic = topic(&self.interface, &id, "factsheet");
        session
            .client
            .publish(topic, QoS::AtMostOnce, true, payload)
            .map_err(|e| failed(e.to_string()))
    }

    /// The next thing that has come from the broker, without waiting.
    pub fn try_event(&self) -> Option<Event> {
        self.events.try_recv().ok()
    }

    /// Publish `OFFLINE` for every robot and disconnect.
    pub fn close(mut self) -> Result<(), Error> {
        let mut first_error = Ok(());
        for (robot, session) in &mut self.links {
            let said = goodbye(&self.interface, robot, session);
            let said = said.map_err(|reason| Error::Broker {
                robot: robot.clone(),
                reason,
            });
            if first_error.is_ok() {
                first_error = said;
            }
        }
        first_error
    }
}

fn robot_session(
    host: &str,
    port: u16,
    interface: &str,
    robot: &RobotId,
    events: Sender<Event>,
) -> Result<Session, Error> {
    let failed = |reason: String| Error::Broker {
        robot: robot.clone(),
        reason,
    };
    let name = format!("{}-{}", robot.manufacturer, robot.serial_number);
    let mut options = session::options(&name, host, port);
    let state_topic = topic(interface, robot, "connection");
    let broken = connection(robot, 0, ConnectionState::ConnectionBroken).map_err(&failed)?;
    options.set_last_will(LastWill::new(
        state_topic.clone(),
        broken,
        QoS::AtLeastOnce,
        true,
    ));
    let incoming = INCOMING.map(|name| topic(interface, robot, name));
    let mut opening = Opening::new(options, &incoming, 64).map_err(&failed)?;
    let online = connection(robot, 1, ConnectionState::Online).map_err(&failed)?;
    opening.retain(state_topic, online).map_err(&failed)?;
    let robot = robot.clone();
    Ok(opening.run(move |arrived| {
        let event = match arrived {
            Ok((topic, payload)) => read(&robot, topic, payload),
            Err(reason) => Event::Lost {
                robot: robot.clone(),
                reason,
            },
        };
        // (a receiver that is gone takes nothing)
        let _ = events.send(event);
    }))
}

fn goodbye(interface: &str, robot: &RobotId, session: &mut Session) -> Result<(), String> {
    let offline = connection(robot, 2, ConnectionState::Offline)?;
    let topic = topic(interface, robot, "connection");
    session
        .client
        .publish(topic, QoS::AtLeastOnce, true, offline)
        .map_err(|e| e.to_string())?;
    session.disconnect()
}

/// The message on `topic`, one of the robot's.
fn read(robot: &RobotId, topic: &str, payload: &[u8]) -> Event {
    fn parse<T: DeserializeOwned>(payload: &[u8]) -> Result<T, String> {
        serde_json::from_slice(payload).map_err(|e| e.to_string())
    }
    // (the message, and the robot it names)
    macro_rules! named {
        ($kind:ident, $message:ty) => {
            parse::<$message>(payload).map(|m| {
                let id = RobotId::new(&m.manufacturer, &m.serial_number);
                (id, RobotMessage::$kind(m))
            })
        };
    }
    let read = match topic.rsplit('/').next() {
        Some("order") => named!(Order, vda5050::order::Order),
        Some("instantActions") => {
            named!(InstantActions, vda5050::instant_actions::InstantActions)
        }
        Some("responses") => named!(Responses, vda5050::responses::Responses),
        Some("zoneSet") => named!(ZoneSet, vda5050::zone_set::ZoneSetMessage),
        _ => Err("not a topic of a robot".to_string()),
    };
    let reason = match read {
        Ok((id, message)) if id == *robot => {
            return Event::Message { robot: id, message };
        }
        Ok((id, _)) => format!("it names {}/{}", id.manufacturer, id.serial_number),
        Err(reason) => reason,
    };
    Event::Unreadable {
        robot: robot.clone(),
        topic: topic.to_string(),
        reason,
    }
}

/// A `connection` message, as JSON.
fn connection(robot: &RobotId, header_id: u32, state: ConnectionState) -> Result<Vec<u8>, String> {
    let now = SystemTime::now().duration_since(UNIX_EPOCH);
    let now = now.map_or(0, |d| i64::try_from(d.as_millis()).unwrap_or(i64::MAX));
    let message = vda5050::connection::Connection {
        header_id,
        timestamp: iso8601(now),
        version: PROTOCOL_VERSION.to_string(),
        manufacturer: robot.manufacturer.clone(),
        serial_number: robot.serial_number.clone(),
        connection_state: state,
    };
    serde_json::to_vec(&message).map_err(|e| e.to_string())
}
