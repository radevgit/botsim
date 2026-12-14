//! `startPause` and `stopPause`.

use botsim_model::graph::Graph;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::robot::Robot;
use vda5050::factsheet::Factsheet;
use vda5050::instant_actions::InstantActions;
use vda5050::order::Order;
use vda5050::state::ActionStatus::{self, Failed, Finished, Running};
use vda5050::state::State;
use vdma_lif::Lif;

mod vda_port;
use vda_port::{Header, VdaRobot};

const DT: f64 = 0.05;

fn graph() -> Graph {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    Graph::from_lif(&lif).unwrap()
}

fn robot() -> Robot {
    let g = graph();
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    let spec = RobotSpec::from_factsheet(&f).unwrap();
    let start = g.node_idx("A").unwrap();
    Robot::new(&g, spec, ActionTimes::new(2.0), start, 0.0).unwrap()
}

/// A→B→C (10 m east, then 5 m north), fully released; no actions.
fn order() -> Order {
    serde_json::from_str(
        r#"{"headerId":1,"timestamp":"2026-11-20T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-001","orderId":"o1","orderUpdateId":0,
        "nodes":[{"nodeId":"A","sequenceId":0,"released":true,"actions":[]},
                 {"nodeId":"B","sequenceId":2,"released":true,"actions":[]},
                 {"nodeId":"C","sequenceId":4,"released":true,"actions":[]}],
        "edges":[{"edgeId":"A-B","sequenceId":1,"released":true,"actions":[]},
                 {"edgeId":"B-C","sequenceId":3,"released":true,"actions":[]}]}"#,
    )
    .unwrap()
}

fn send(r: &mut Robot, action_type: &str, id: &str) {
    let message: InstantActions = serde_json::from_str(&format!(
        r#"{{"headerId":2,"timestamp":"2026-11-20T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-001",
        "actions":[{{"actionType":"{action_type}","actionId":"{id}","blockingType":"NONE"}}]}}"#
    ))
    .unwrap();
    r.receive_instant_actions(&graph(), &message);
}

fn state(r: &Robot) -> State {
    let header = Header {
        header_id: 1,
        timestamp: "2026-11-20T10:00:00.000Z".into(),
        version: "3.0.1".into(),
        manufacturer: "ACME".into(),
        serial_number: "R-001".into(),
    };
    r.state(&graph(), &header)
}

fn status(r: &Robot, id: &str) -> ActionStatus {
    let states = state(r).instant_action_states;
    states
        .iter()
        .find(|a| a.action_id == id)
        .unwrap()
        .action_status
}

fn steps(r: &mut Robot, n: u32) {
    for _ in 0..n {
        r.step(DT);
    }
}

#[test]
fn a_paused_robot_brakes_stands_and_goes_on_after_stop_pause() {
    let mut r = robot();
    r.receive_order(&graph(), &order());
    steps(&mut r, 60); // well on the way to B
    send(&mut r, "startPause", "p");
    assert!(r.is_paused() && state(&r).driving);
    assert_eq!(status(&r, "p"), Running);
    steps(&mut r, 60);
    assert!(!state(&r).driving);
    assert_eq!(status(&r, "p"), Finished);
    // (not a hold: no protective field is violated)
    assert!(!state(&r).safety_state.field_violation);
    let x = r.pose().x;
    assert!(x > 0.0 && x < 10.0, "{x}");
    steps(&mut r, 200);
    assert_eq!(r.pose().x, x);
    send(&mut r, "stopPause", "q");
    assert!(!r.is_paused());
    assert_eq!(status(&r, "q"), Finished);
    steps(&mut r, 600);
    assert!(state(&r).node_states.is_empty());
}

#[test]
fn an_order_to_a_paused_robot_waits_for_stop_pause() {
    let mut r = robot();
    send(&mut r, "startPause", "p");
    assert_eq!(status(&r, "p"), Finished); // it stood already
    r.receive_order(&graph(), &order());
    steps(&mut r, 100);
    assert_eq!(r.pose().x, 0.0);
    assert!(!state(&r).driving);
    send(&mut r, "stopPause", "q");
    steps(&mut r, 100);
    assert!(r.pose().x > 0.0);
}

#[test]
fn a_start_pause_ended_while_braking_has_failed() {
    let mut r = robot();
    r.receive_order(&graph(), &order());
    steps(&mut r, 60);
    send(&mut r, "startPause", "p");
    send(&mut r, "stopPause", "q");
    assert_eq!(status(&r, "p"), Failed);
    assert_eq!(status(&r, "q"), Finished);
}
