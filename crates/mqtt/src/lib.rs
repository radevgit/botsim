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
//!
//! The robots can also speak VDA 5050 2.1 ([`Version::V21`]): the topics start
//! with `v2`, the messages are converted ([`v21`]), and they take `order` and
//! `instantActions` only. The fleet server's side is 3.0.1.

mod fleet;
mod session;
pub mod v21;

use std::collections::HashMap;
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

/// The VDA 5050 version the robots speak.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    V301,
    V21,
}

impl Version {
    /// The topics a robot subscribes to.
    fn incoming(self) -> &'static [&'static str] {
        match self {
            Version::V301 => &["order", "instantActions", "responses", "zoneSet"],
            Version::V21 => &["order", "instantActions"],
        }
    }

    fn topic(self, interface: &str, id: &RobotId, name: &str) -> String {
        let major = match self {
            Version::V301 => "v3",
            Version::V21 => "v2",
        };
        let (manufacturer, serial) = (&id.manufacturer, &id.serial_number);
        format!("{interface}/{major}/{manufacturer}/{serial}/{name}")
    }
}

/// The 3.0.1 topic `name` of the robot `id`.
pub fn topic(interface: &str, id: &RobotId, name: &str) -> String {
    Version::V301.topic(interface, id, name)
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
    /// A 2.1 order to the robot that reads but cannot be converted. It is not
    /// handed on.
    Refused {
        robot: RobotId,
        order_id: String,
        order_update_id: u32,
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
    version: Version,
    interface: String,
    /// Each robot's connection; `None` while it is cut ([`Robots::cut`]).
    links: Vec<(RobotId, Option<Session>)>,
    /// Where each robot is in `links`.
    places: HashMap<RobotId, usize>,
    events: Receiver<Event>,
    sender: Sender<Event>,
    host: String,
    port: u16,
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
        Robots::connect_as(Version::V301, host, port, interface, robots)
    }

    /// [`Robots::connect`] for robots that speak `version`.
    pub fn connect_as(
        version: Version,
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
            version,
            interface: interface.to_string(),
            links: Vec::new(),
            places: HashMap::new(),
            events,
            sender,
            host: host.to_string(),
            port,
        };
        for robot in robots {
            let sender = all.sender.clone();
            let session = robot_session(version, host, port, interface, robot, sender)?;
            all.places.entry(robot.clone()).or_insert(all.links.len());
            all.links.push((robot.clone(), Some(session)));
        }
        Ok(all)
    }

    /// Cut a robot's connection without a goodbye, as when its network fails: the
    /// broker sends the robot's last will (`CONNECTION_BROKEN`). Until
    /// [`Robots::reconnect`] the robot hears nothing, and what is published for it
    /// is left out. A robot that is cut already stays so.
    pub fn cut(&mut self, id: &RobotId) -> Result<(), Error> {
        let Some(&at) = self.places.get(id) else {
            return Err(Error::UnknownRobot(id.clone()));
        };
        let link = &mut self.links[at].1;
        // (dropping a session cuts it)
        *link = None;
        // (what had come before the cut belongs to the robot's past)
        let mut kept = Vec::new();
        while let Ok(event) = self.events.try_recv() {
            if !matches!(&event, Event::Message { robot, .. } | Event::Unreadable { robot, .. }
                | Event::Refused { robot, .. } if robot == id)
            {
                kept.push(event);
            }
        }
        for event in kept {
            // (the receiver is ours)
            let _ = self.sender.send(event);
        }
        Ok(())
    }

    /// Connect a robot that was cut again: it subscribes and publishes `ONLINE`.
    /// A robot that is connected already is left as it is.
    pub fn reconnect(&mut self, id: &RobotId) -> Result<(), Error> {
        let Some(&at) = self.places.get(id) else {
            return Err(Error::UnknownRobot(id.clone()));
        };
        if self.links[at].1.is_some() {
            return Ok(());
        }
        let sender = self.sender.clone();
        let (version, host, port) = (self.version, self.host.clone(), self.port);
        let session = robot_session(version, &host, port, &self.interface, id, sender)?;
        self.links[at].1 = Some(session);
        Ok(())
    }

    /// Is the robot connected? A robot that is not known is not.
    pub fn is_connected(&self, id: &RobotId) -> bool {
        self.places
            .get(id)
            .is_some_and(|&at| self.links[at].1.is_some())
    }

    /// Publish a robot's state message, to the topic of the robot it names.
    pub fn publish_state(&self, state: &vda5050::state::State) -> Result<(), Error> {
        let id = RobotId::new(&state.manufacturer, &state.serial_number);
        let Some(&at) = self.places.get(&id) else {
            return Err(Error::UnknownRobot(id));
        };
        let link = &self.links[at].1;
        // (a robot that is cut says nothing)
        let Some(session) = link else {
            return Ok(());
        };
        let failed = |reason: String| Error::Broker {
            robot: id.clone(),
            reason,
        };
        let payload = match self.version {
            Version::V301 => serde_json::to_vec(state),
            Version::V21 => serde_json::to_vec(&v21::state(state)),
        };
        let payload = payload.map_err(|e| failed(e.to_string()))?;
        let topic = self.version.topic(&self.interface, &id, "state");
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
        let Some(&at) = self.places.get(&id) else {
            return Err(Error::UnknownRobot(id));
        };
        let Some(session) = &self.links[at].1 else {
            return Ok(());
        };
        let failed = |reason: String| Error::Broker {
            robot: id.clone(),
            reason,
        };
        let payload = match self.version {
            Version::V301 => serde_json::to_vec(factsheet),
            Version::V21 => serde_json::to_vec(&v21::factsheet(factsheet).map_err(failed)?),
        };
        let payload = payload.map_err(|e| failed(e.to_string()))?;
        let topic = self.version.topic(&self.interface, &id, "factsheet");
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
        for (robot, link) in &mut self.links {
            // (a robot that is cut has nothing to close)
            let Some(session) = link else {
                continue;
            };
            let said = goodbye(self.version, &self.interface, robot, session);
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
    version: Version,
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
    let state_topic = version.topic(interface, robot, "connection");
    let broken =
        connection(version, robot, 0, ConnectionState::ConnectionBroken).map_err(&failed)?;
    options.set_last_will(LastWill::new(
        state_topic.clone(),
        broken,
        QoS::AtLeastOnce,
        true,
    ));
    let incoming: Vec<String> = version
        .incoming()
        .iter()
        .map(|name| version.topic(interface, robot, name))
        .collect();
    let mut opening = Opening::new(options, &incoming, 64).map_err(&failed)?;
    let online = connection(version, robot, 1, ConnectionState::Online).map_err(&failed)?;
    opening.retain(state_topic, online).map_err(&failed)?;
    let robot = robot.clone();
    Ok(opening.run(move |arrived| {
        let event = match arrived {
            Ok((topic, payload)) => match version {
                Version::V301 => read(&robot, topic, payload),
                Version::V21 => read_21(&robot, topic, payload),
            },
            Err(reason) => Event::Lost {
                robot: robot.clone(),
                reason,
            },
        };
        // (a receiver that is gone takes nothing)
        let _ = events.send(event);
    }))
}

fn goodbye(
    version: Version,
    interface: &str,
    robot: &RobotId,
    session: &mut Session,
) -> Result<(), String> {
    let offline = connection(version, robot, 2, ConnectionState::Offline)?;
    let topic = version.topic(interface, robot, "connection");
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

/// The message on `topic`, one of a 2.1 robot's.
fn read_21(robot: &RobotId, topic: &str, payload: &[u8]) -> Event {
    let unreadable = |reason: String| Event::Unreadable {
        robot: robot.clone(),
        topic: topic.to_string(),
        reason,
    };
    let other = |manufacturer: &str, serial: &str| {
        let id = RobotId::new(manufacturer, serial);
        (id != *robot).then(|| format!("it names {}/{}", id.manufacturer, id.serial_number))
    };
    let message = match topic.rsplit('/').next() {
        Some("order") => {
            let m: vda5050::v2::order::Order = match serde_json::from_slice(payload) {
                Ok(m) => m,
                Err(e) => return unreadable(e.to_string()),
            };
            if let Some(reason) = other(&m.manufacturer, &m.serial_number) {
                return unreadable(reason);
            }
            match v21::order(&m) {
                Ok(order) => RobotMessage::Order(order),
                Err(reason) => {
                    return Event::Refused {
                        robot: robot.clone(),
                        order_id: m.order_id,
                        order_update_id: m.order_update_id,
                        reason,
                    };
                }
            }
        }
        Some("instantActions") => {
            let m: vda5050::v2::instant_actions::InstantActions =
                match serde_json::from_slice(payload) {
                    Ok(m) => m,
                    Err(e) => return unreadable(e.to_string()),
                };
            if let Some(reason) = other(&m.manufacturer, &m.serial_number) {
                return unreadable(reason);
            }
            match v21::instant_actions(&m) {
                Ok(actions) => RobotMessage::InstantActions(actions),
                Err(reason) => return unreadable(reason),
            }
        }
        _ => return unreadable("not a topic of a robot".to_string()),
    };
    Event::Message {
        robot: robot.clone(),
        message,
    }
}

/// A `connection` message, as JSON.
fn connection(
    version: Version,
    robot: &RobotId,
    header_id: u32,
    state: ConnectionState,
) -> Result<Vec<u8>, String> {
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
    let payload = match version {
        Version::V301 => serde_json::to_vec(&message),
        Version::V21 => serde_json::to_vec(&v21::connection(&message)),
    };
    payload.map_err(|e| e.to_string())
}
