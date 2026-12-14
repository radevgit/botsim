//! The fleet server's side: what it cannot read, and a broker that is lost.

use std::thread;
use std::time::{Duration, Instant};

use botsim_model::robot::RobotId;
use botsim_mqtt::{Error, Fleet, FleetEvent, INTERFACE, topic};
use botsim_vda::translator::RobotMessage;
use rumqttc::{Client, QoS};
use serde_json::json;

mod setup;
use setup::{WAIT, broker, options, wire};

fn id() -> RobotId {
    RobotId::new("ACME", "R-001")
}

fn event(fleet: &Fleet) -> FleetEvent {
    let end = Instant::now() + WAIT;
    loop {
        if let Some(event) = fleet.try_event() {
            return event;
        }
        assert!(Instant::now() < end, "no event");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn a_state_that_cannot_be_read_is_said() {
    let port = broker();
    let fleet = Fleet::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    let (robot, mut connection) = Client::new(options("robot", port), 16);
    thread::spawn(move || connection.iter().take_while(Result::is_ok).count());
    let other = json!({"headerId": 0, "timestamp": "2026-11-20T10:00:00.000Z",
        "version": "3.0.1", "manufacturer": "ACME", "serialNumber": "R-002",
        "orderId": "", "orderUpdateId": 0, "lastNodeId": "", "lastNodeSequenceId": 0,
        "nodeStates": [], "edgeStates": [], "driving": false, "actionStates": [],
        "instantActionStates": [], "powerSupply": {"stateOfCharge": 100.0, "charging": false},
        "operatingMode": "AUTOMATIC", "errors": [],
        "safetyState": {"activeEmergencyStop": "NONE", "fieldViolation": false}});
    for payload in ["not JSON".to_string(), other.to_string()] {
        let to = topic(INTERFACE, &id(), "state");
        robot.publish(to, QoS::AtMostOnce, false, payload).unwrap();
        let got = event(&fleet);
        assert!(matches!(got, FleetEvent::Unreadable { .. }), "{got:?}");
    }
    fleet.close().unwrap();
}

#[test]
fn a_lost_broker_is_said_and_not_a_panic() {
    let (port, cut) = wire(broker());
    let fleet = Fleet::connect("127.0.0.1", port, INTERFACE, &[id()]).unwrap();
    cut();
    let got = event(&fleet);
    assert!(matches!(got, FleetEvent::Lost { .. }), "{got:?}");
    let message = serde_json::from_value(json!({"headerId": 0,
        "timestamp": "2026-11-20T10:00:00.000Z", "version": "3.0.1",
        "manufacturer": "ACME", "serialNumber": "R-001", "actions": []}))
    .unwrap();
    let said = fleet.publish(&RobotMessage::InstantActions(message));
    assert!(matches!(said, Err(Error::Broker { .. })), "{said:?}");
    assert!(matches!(fleet.close(), Err(Error::Fleet(_))));
}
