//! Obstacles (chairs, standing people): a robot's protective field stops for them.

use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::observer::RobotStatus;
use botsim_sim::obstacle::ObstacleSpec;
use botsim_sim::robot::Reception;
use botsim_sim::world::{World, WorldError};
use vda5050::factsheet::Factsheet;
use vda5050::order::Order;
use vdma_lif::Lif;

mod vda_port;
use vda_port::VdaWorld;

const DT: f64 = 0.05;

fn spec() -> RobotSpec {
    // 1.2 m long, 0.8 m wide, up to 1.5 m/s, braking 0.8 m/s²
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    RobotSpec::from_factsheet(&f).unwrap()
}

fn id() -> RobotId {
    RobotId::new("ACME", "R-1")
}

/// Layout A(0,0) – B(10,0) – C(10,5); one robot on A.
fn world(safety: bool) -> World {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    let g = Graph::from_lif(&lif).unwrap();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    w.add_robot(id(), spec(), ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w.set_safety_stop(safety);
    w
}

/// An order along A → B.
fn go(w: &mut World) {
    let json = r#"{"headerId":1,"timestamp":"2026-11-21T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","orderId":"o1","orderUpdateId":0,
        "nodes":[{"nodeId":"A","sequenceId":0,"released":true,"actions":[]},
                 {"nodeId":"B","sequenceId":2,"released":true,"actions":[]}],
        "edges":[{"edgeId":"A-B","sequenceId":1,"released":true,"actions":[]}]}"#;
    let o: Order = serde_json::from_str(json).unwrap();
    assert_eq!(w.send_order(&o), Ok(Reception::Accepted));
}

/// A chair of 0.5 m on the path from A to B.
fn chair(w: &World, x: f64, from: f64, until: Option<f64>) -> ObstacleSpec {
    ObstacleSpec {
        id: "chair".into(),
        map: w.graph().maps[0].clone(),
        x,
        y: 0.0,
        diameter: 0.5,
        from,
        until,
    }
}

fn run(w: &mut World, seconds: f64) {
    for _ in 0..(seconds / DT).round() as u64 {
        w.step();
    }
}

fn x(w: &World) -> f64 {
    w.pose(&id()).unwrap().x
}

#[test]
fn a_robot_stops_before_an_obstacle_and_goes_on_when_it_is_removed() {
    let mut w = world(true);
    let c = chair(&w, 5.0, 0.0, Some(30.0));
    w.add_obstacle(c).unwrap();
    go(&mut w);
    run(&mut w, 25.0);
    // the chair's near side is at 4.75 m and the robot's front 0.6 m ahead of its centre
    let p = x(&w);
    assert!(p < 4.15 && p > 3.5, "stopped at x = {p}");
    assert_eq!(w.snapshot().robots[0].status, RobotStatus::Obstructed);
    assert_eq!(w.snapshot().obstacles.len(), 1);
    assert!(w.state(&id()).unwrap().safety_state.field_violation);

    run(&mut w, 35.0);
    assert!(w.snapshot().obstacles.is_empty());
    assert!((x(&w) - 10.0).abs() < 0.01, "arrived, x = {}", x(&w));
    let report = w.obstacle_report().unwrap();
    assert_eq!((report.stops, report.contacts), (1, 0));
    assert!(report.stopped_seconds > 10.0, "{report:?}");
    // it is not counted as a safety stop for a robot
    assert_eq!(w.safety_stops(), 0);
}

/// A robot on A that starts at `heading` and has to turn towards B, with a chair of
/// 0.5 m at (`x`, `y`): how it stands after 20 s.
fn turned_beside_a_chair(heading: f64, x: f64, y: f64) -> (f64, f64, usize) {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    let g = Graph::from_lif(&lif).unwrap();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    w.add_robot(id(), spec(), ActionTimes::new(1.0), a, heading)
        .unwrap();
    w.set_safety_stop(true);
    let mut c = chair(&w, x, 0.0, None);
    c.y = y;
    w.add_obstacle(c).unwrap();
    go(&mut w);
    run(&mut w, 20.0);
    let p = w.pose(&id()).unwrap();
    (p.x, p.heading, w.obstacle_report().unwrap().contacts)
}

/// The robot is 1.2 m long and 0.8 m wide, so its corners go round at 0.72 m.
#[test]
fn a_thing_beside_a_turn_holds_the_robot_only_if_the_body_comes_to_it() {
    let small = 5.0_f64.to_radians();
    // beside the robot, its near side 0.6 m from the centre
    let (x, _, contacts) = turned_beside_a_chair(small, 0.0, -0.85);
    assert!((x - 10.0).abs() < 0.01, "arrived, x = {x}");
    assert_eq!(contacts, 0);
    // a turn from a right angle would take the robot's back over it: it stops part way
    let (x, heading, contacts) = turned_beside_a_chair(90.0_f64.to_radians(), -0.85, 0.0);
    assert_eq!((x, contacts), (0.0, 0));
    assert!(heading > small && heading < 1.5, "heading {heading}");
}

#[test]
fn an_obstacle_does_not_appear_where_a_robot_stands() {
    let mut w = world(true);
    // on the robot's start, due at once
    let c = chair(&w, 0.0, 0.0, None);
    w.add_obstacle(c).unwrap();
    run(&mut w, 1.0);
    assert!(w.snapshot().obstacles.is_empty());
    // it appears once the robot has driven off
    go(&mut w);
    run(&mut w, 20.0);
    assert_eq!(w.snapshot().obstacles.len(), 1);
    assert_eq!(w.obstacle_report().unwrap().contacts, 0);
}

#[test]
fn without_the_safety_stop_the_robot_runs_into_it() {
    let mut w = world(false);
    let c = chair(&w, 5.0, 0.0, None);
    w.add_obstacle(c).unwrap();
    go(&mut w);
    run(&mut w, 20.0);
    let report = w.obstacle_report().unwrap();
    assert_eq!((report.stops, report.contacts), (0, 1));
}

#[test]
fn a_wrong_obstacle_is_refused() {
    let mut w = world(true);
    let good = chair(&w, 5.0, 0.0, None);
    let mut bad = good.clone();
    bad.diameter = 0.0;
    assert_eq!(
        w.add_obstacle(bad),
        Err(WorldError::BadObstacle("chair".into()))
    );
    let mut bad = good.clone();
    bad.until = Some(0.0);
    assert_eq!(
        w.add_obstacle(bad),
        Err(WorldError::BadObstacle("chair".into()))
    );
    let mut bad = good.clone();
    bad.map = "nowhere".into();
    assert_eq!(
        w.add_obstacle(bad),
        Err(WorldError::UnknownMap("nowhere".into()))
    );
    assert_eq!(w.add_obstacle(good.clone()), Ok(()));
    assert_eq!(
        w.add_obstacle(good),
        Err(WorldError::DuplicateObstacle("chair".into()))
    );
    assert!(world(true).obstacle_report().is_none());
}
