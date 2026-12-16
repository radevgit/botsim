//! The robots' side: what it says of the connection, and what it hands on.

use std::sync::mpsc::Receiver;
use std::thread;
use std::time::Instant;

use botsim_model::robot::RobotId;
use botsim_mqtt::{Error, Event, INTERFACE, Robots, topic};
use botsim_vda::translator::RobotMessage;
use rumqttc::QoS;
use serde_json::{Value, json};

mod setup;
use setup::{WAIT, broker, fleet, wire};

fn id() -> RobotId {
    RobotId::new("ACME", "R-001")
}

/// The next `connectionState` the fleet hears of `robot`.
fn said(arrived: &Receiver<(String, Vec<u8>)>, robot: &RobotId) -> String {
    let (got, payload) = arrived.recv_timeout(WAIT).expect("nothing heard");
    assert_eq!(got, topic(INTERFACE, robot, "connection"));
    let message: Value = serde_json::from_slice(&payload).unwrap();
    message["connectionState"].as_str().unwrap().to_string()
}

fn event(robots: &Robots) -> Event {
    let end = Instant::now() + WAIT;
    loop {
        if let Some(event) = robots.try_event() {
            return event;
        }
        assert!(Instant::now() < end, "no event");
        thread::sleep(std::time::Duration::from_millis(1));
    }
}

#[test]
fn closing_says_offline_and_dropping_leaves_the_last_will() {
    let port = broker();
    let (_fleet, arrived) = fleet(port);

    let robots = Robots::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    assert_eq!(said(&arrived, &id()), "ONLINE");
    robots.close().unwrap();
    assert_eq!(said(&arrived, &id()), "OFFLINE");

    // (another robot: the test's broker may send the last will of a second
    // connection of one client when it ends the first one)
    let other = RobotId::new("ACME", "R-002");
    let ids = std::slice::from_ref(&other);
    let robots = Robots::connect("127.0.0.1", port, INTERFACE, ids).unwrap();
    assert_eq!(said(&arrived, &other), "ONLINE");
    drop(robots);
    assert_eq!(said(&arrived, &other), "CONNECTION_BROKEN");
}

#[test]
fn a_cut_robot_leaves_its_last_will_and_comes_back_online() {
    let port = broker();
    let (fleet, arrived) = fleet(port);
    let mut robots = Robots::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    assert_eq!(said(&arrived, &id()), "ONLINE");

    robots.cut(&id()).unwrap();
    assert!(!robots.is_connected(&id()));
    assert_eq!(said(&arrived, &id()), "CONNECTION_BROKEN");
    // (a robot that is cut hears nothing and says nothing, and that is no error)
    let to = topic(INTERFACE, &id(), "order");
    let order = json!({"orderId": "o", "orderUpdateId": 0, "nodes": [], "edges": []});
    fleet
        .publish(to, QoS::AtMostOnce, false, message("R-001", order))
        .unwrap();
    thread::sleep(std::time::Duration::from_millis(300));
    assert!(robots.try_event().is_none());

    robots.reconnect(&id()).unwrap();
    assert!(robots.is_connected(&id()));
    assert_eq!(said(&arrived, &id()), "ONLINE");
    robots.close().unwrap();
    assert_eq!(said(&arrived, &id()), "OFFLINE");
}

#[test]
fn cutting_or_reconnecting_an_unknown_robot_is_an_error() {
    let port = broker();
    let mut robots = Robots::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    let other = RobotId::new("ACME", "R-9");
    assert_eq!(robots.cut(&other), Err(Error::UnknownRobot(other.clone())));
    assert_eq!(
        robots.reconnect(&other),
        Err(Error::UnknownRobot(other.clone()))
    );
    assert!(!robots.is_connected(&other));
    // (a robot that is connected stays so)
    robots.reconnect(&id()).unwrap();
    assert!(robots.is_connected(&id()));
}

/// A message with the header of the robot `serial` and the fields `rest`.
fn message(serial: &str, rest: Value) -> Vec<u8> {
    let mut message = json!({"headerId": 0, "timestamp": "2026-11-20T10:00:00.000Z",
        "version": "3.0.1", "manufacturer": "ACME", "serialNumber": serial});
    for (key, value) in rest.as_object().unwrap() {
        message[key] = value.clone();
    }
    serde_json::to_vec(&message).unwrap()
}

#[test]
fn what_arrives_is_handed_on_and_what_cannot_be_read_is_said() {
    let port = broker();
    let (fleet, _arrived) = fleet(port);
    let robots = Robots::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    let send = |name: &str, payload: Vec<u8>| {
        let to = topic(INTERFACE, &id(), name);
        fleet.publish(to, QoS::AtMostOnce, false, payload).unwrap();
    };
    let order = json!({"orderId": "o", "orderUpdateId": 0, "nodes": [], "edges": []});
    let zone_set = json!({"zoneSet": {"mapId": "M", "zoneSetId": "z", "zones": []}});

    send("order", message("R-001", order.clone()));
    send("instantActions", message("R-001", json!({"actions": []})));
    send("responses", message("R-001", json!({"responses": []})));
    send("zoneSet", message("R-001", zone_set));
    // (each topic is taken on its own: the order among them is not fixed)
    let mut kinds: Vec<&str> = (0..4)
        .map(|_| match event(&robots) {
            Event::Message { robot, message } => {
                assert_eq!(robot, id());
                match message {
                    RobotMessage::Order(_) => "order",
                    RobotMessage::InstantActions(_) => "instantActions",
                    RobotMessage::Responses(_) => "responses",
                    RobotMessage::ZoneSet(_) => "zoneSet",
                }
            }
            other => panic!("{other:?}"),
        })
        .collect();
    kinds.sort_unstable();
    assert_eq!(kinds, ["instantActions", "order", "responses", "zoneSet"]);

    for payload in [b"not JSON".to_vec(), message("R-002", order)] {
        send("order", payload);
        let got = event(&robots);
        assert!(matches!(got, Event::Unreadable { .. }), "{got:?}");
    }
}

#[test]
fn an_identity_that_cannot_be_a_topic_level_is_refused() {
    let bad = RobotId::new("ACME", "R/1");
    let got = Robots::connect("127.0.0.1", 1, INTERFACE, std::slice::from_ref(&bad));
    assert_eq!(got.map(|_| ()), Err(Error::Identity(bad)));
}

#[test]
fn no_broker_is_an_error() {
    // (port 1 of this machine has no broker)
    let got = Robots::connect("127.0.0.1", 1, INTERFACE, &[id()]).map(|_| ());
    assert!(matches!(got, Err(Error::Broker { .. })), "{got:?}");
}

#[test]
fn a_lost_broker_is_said_and_not_a_panic() {
    let (port, cut) = wire(broker());
    let robots = Robots::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    cut();
    let got = event(&robots);
    assert!(
        matches!(&got, Event::Lost { robot, .. } if *robot == id()),
        "{got:?}"
    );
    let state = serde_json::from_slice(&message(
        "R-001",
        json!({"orderId": "", "orderUpdateId": 0, "lastNodeId": "", "lastNodeSequenceId": 0,
            "nodeStates": [], "edgeStates": [], "driving": false, "actionStates": [],
            "instantActionStates": [], "powerSupply": {"stateOfCharge": 100.0, "charging": false},
            "operatingMode": "AUTOMATIC", "errors": [],
            "safetyState": {"activeEmergencyStop": "NONE", "fieldViolation": false}}),
    ))
    .unwrap();
    let said = robots.publish_state(&state);
    assert!(matches!(said, Err(Error::Broker { .. })), "{said:?}");
    assert!(matches!(robots.close(), Err(Error::Broker { .. })));
}
