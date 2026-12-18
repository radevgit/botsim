//! Breakdowns: a robot stops, drops its order, takes no order and reports a FATAL
//! `BREAKDOWN` error until it is repaired.

use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::observer::RobotStatus;
use botsim_sim::robot::Reception::{Accepted, Rejected};
use botsim_sim::world::{World, WorldError};
use vda5050::factsheet::Factsheet;
use vda5050::order::Order;
use vda5050::state::State;
use vdma_lif::Lif;

mod vda_port;
use vda_port::VdaWorld;

const DT: f64 = 0.05;
/// 2026-11-20T10:00:00Z
const START_MS: i64 = 1_795_168_800_000;

fn graph() -> Graph {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    Graph::from_lif(&lif).unwrap()
}

fn spec() -> RobotSpec {
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    RobotSpec::from_factsheet(&f).unwrap()
}

fn id() -> RobotId {
    RobotId::new("ACME", "R-1")
}

/// Robot R-1 on A.
fn world() -> World {
    let g = graph();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, START_MS).unwrap();
    w.add_robot(id(), spec(), ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w
}

fn order(order_id: &str, from: &str, edge: &str, to: &str) -> Order {
    let json = format!(
        r#"{{"headerId":1,"timestamp":"2026-11-20T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","orderId":"{order_id}","orderUpdateId":0,
        "nodes":[{{"nodeId":"{from}","sequenceId":0,"released":true,"actions":[]}},
                 {{"nodeId":"{to}","sequenceId":2,"released":true,"actions":[]}}],
        "edges":[{{"edgeId":"{edge}","sequenceId":1,"released":true,"actions":[]}}]}}"#
    );
    serde_json::from_str(&json).unwrap()
}

fn run(w: &mut World, seconds: f64) {
    for _ in 0..(seconds / DT).round() as usize {
        w.step();
    }
}

fn breakdown_errors(s: &State) -> usize {
    s.errors
        .iter()
        .filter(|e| e.error_type == "BREAKDOWN" && format!("{:?}", e.error_level) == "Fatal")
        .count()
}

#[test]
fn a_broken_robot_stops_reports_the_error_and_takes_no_order() {
    let mut w = world();
    w.add_breakdown(&id(), 2.0, None).unwrap();
    assert_eq!(w.send_order(&order("o1", "A", "A-B", "B")), Ok(Accepted));
    run(&mut w, 1.0);
    assert_eq!(breakdown_errors(&w.state(&id()).unwrap()), 0, "not yet");

    run(&mut w, 30.0);
    let s = w.state(&id()).unwrap();
    assert_eq!(breakdown_errors(&s), 1, "one FATAL BREAKDOWN error");
    // it stopped on the way to B: it did not arrive, and it stands still
    let p = w.pose(&id()).unwrap();
    assert!(
        p.x > 0.0 && p.x < 10.0,
        "stopped between the nodes: {}",
        p.x
    );
    run(&mut w, 5.0);
    assert_eq!(w.pose(&id()).unwrap().x, p.x, "still standing");
    assert!(!s.driving, "reports not driving");
    assert_eq!(w.snapshot().robots[0].status, RobotStatus::Broken);
    // the order is dropped (cancelled): no further nodes after the one it brakes to
    assert!(s.node_states.len() <= 1, "{:?}", s.node_states);

    // no new order, whatever it is
    assert_eq!(
        w.send_order(&order("o2", "A", "A-B", "B")),
        Ok(Rejected(
            botsim_model::errors::ErrorType::MobileRobotNotAvailable
        ))
    );
}

#[test]
fn a_repaired_robot_goes_on_and_takes_orders_again() {
    let mut w = world();
    w.add_breakdown(&id(), 2.0, Some(20.0)).unwrap();
    assert_eq!(w.send_order(&order("o1", "A", "A-B", "B")), Ok(Accepted));
    run(&mut w, 15.0);
    assert_eq!(breakdown_errors(&w.state(&id()).unwrap()), 1);

    run(&mut w, 15.0); // repaired at 22 s
    let s = w.state(&id()).unwrap();
    assert_eq!(breakdown_errors(&s), 0, "the error is gone");
    // the dropped order ended at the node it was braking towards: B
    run(&mut w, 30.0);
    let p = w.pose(&id()).unwrap();
    assert!((p.x - 10.0).abs() < 1e-6, "it reached B: {}", p.x);
    assert_eq!(
        w.send_order(&order("o3", "B", "B-C", "C")),
        Ok(Accepted),
        "it takes an order from B"
    );
}

#[test]
fn a_robot_without_an_order_can_break_down_too() {
    let mut w = world();
    w.add_breakdown(&id(), 1.0, None).unwrap();
    run(&mut w, 2.0);
    assert_eq!(breakdown_errors(&w.state(&id()).unwrap()), 1);
    assert!(matches!(
        w.send_order(&order("o1", "A", "A-B", "B")),
        Ok(Rejected(_))
    ));
}

#[test]
fn wrong_breakdowns_are_errors() {
    let mut w = world();
    assert!(matches!(
        w.add_breakdown(&id(), -1.0, None),
        Err(WorldError::BadBreakdown { .. })
    ));
    assert!(matches!(
        w.add_breakdown(&id(), 1.0, Some(0.0)),
        Err(WorldError::BadBreakdown { .. })
    ));
    assert!(matches!(
        w.add_breakdown(&id(), f64::NAN, None),
        Err(WorldError::BadBreakdown { .. })
    ));
    assert_eq!(
        w.add_breakdown(&RobotId::new("ACME", "R-9"), 1.0, None),
        Err(WorldError::UnknownRobot(RobotId::new("ACME", "R-9")))
    );
}
