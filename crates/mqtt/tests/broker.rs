//! The broker the tests run inside themselves does what VDA 5050 needs: retained
//! messages, the last will of a lost connection, and wildcard subscriptions.

use rumqttc::{Client, Connection, LastWill, Packet, QoS};

mod setup;
use setup::{broker, next, options, subscribed};

/// The next message: topic and payload.
fn message(connection: &mut Connection) -> (String, Vec<u8>) {
    next(connection, |packet| match packet {
        Packet::Publish(p) => Some((p.topic, p.payload.to_vec())),
        _ => None,
    })
}

fn acknowledged(connection: &mut Connection) {
    next(connection, |packet| {
        matches!(packet, Packet::PubAck(_)).then_some(())
    });
}

#[test]
fn a_late_subscriber_gets_what_was_retained() {
    let port = broker();
    let (robot, mut robot_in) = Client::new(options("robot", port), 16);
    let topic = "vda5050/v3/ACME/R-001/connection";
    robot
        .publish(topic, QoS::AtLeastOnce, true, "ONLINE")
        .unwrap();
    acknowledged(&mut robot_in);

    let (fleet, mut fleet_in) = Client::new(options("fleet", port), 16);
    subscribed(&fleet, &mut fleet_in, "vda5050/v3/+/+/connection");
    let (got, payload) = message(&mut fleet_in);
    assert_eq!((got.as_str(), payload.as_slice()), (topic, &b"ONLINE"[..]));
}

#[test]
fn a_lost_connection_leaves_its_last_will() {
    let port = broker();
    let (fleet, mut fleet_in) = Client::new(options("fleet", port), 16);
    subscribed(&fleet, &mut fleet_in, "vda5050/v3/+/+/connection");

    let topic = "vda5050/v3/ACME/R-001/connection";
    let mut with_will = options("robot", port);
    with_will.set_last_will(LastWill::new(topic, "BROKEN", QoS::AtLeastOnce, true));
    let (robot, mut robot_in) = Client::new(with_will, 16);
    robot
        .publish(topic, QoS::AtLeastOnce, true, "ONLINE")
        .unwrap();
    acknowledged(&mut robot_in);
    assert_eq!(message(&mut fleet_in).1, b"ONLINE");

    // the socket closes without a DISCONNECT
    drop(robot_in);
    drop(robot);
    assert_eq!(message(&mut fleet_in).1, b"BROKEN");

    // and it stays for who asks later
    let (late, mut late_in) = Client::new(options("late", port), 16);
    subscribed(&late, &mut late_in, topic);
    assert_eq!(message(&mut late_in).1, b"BROKEN");
}
