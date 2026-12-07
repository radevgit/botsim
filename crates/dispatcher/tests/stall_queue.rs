//! The stall queue (A) and the waiting places of W1 that a robot may leave for a stall (B):
//! the robot that has been idle off a stall longest gets a freed stall first, a tie goes
//! to the nearer robot; a robot at a waiting place takes a stall like any idle robot; a
//! charger is never a waiting place.

use botsim_dispatcher::{Dispatcher, Purpose};
use botsim_model::area::Area;
use botsim_model::graph::{Graph, GraphStation, NodeIdx};
use botsim_model::spec::Kinematics;

mod common;
use common::*;

/// The nodes of [`road`]: W – D – A – X on one two-way road.
const W: NodeIdx = 0;
const D: NodeIdx = 1;
const A: NodeIdx = 2;
const X: NodeIdx = 3;
/// A branch off D, 5 m: nearer to X than W is, and off the way from W (R3: a robot
/// standing on a route blocks it).
const B: NodeIdx = 4;

/// W – D – A – X, 10 m each, two-way, with a station of `kind` on X.
fn road(kind: &str) -> Graph {
    road_with_branch(kind, false)
}

/// [`road`], with the branch B off D if `branch`.
fn road_with_branch(kind: &str, branch: bool) -> Graph {
    let mut nodes = vec![
        ("W", 0.0, 0.0),
        ("D", 10.0, 0.0),
        ("A", 20.0, 0.0),
        ("X", 30.0, 0.0),
    ];
    let mut edges = vec![
        ("W", "D"),
        ("D", "W"),
        ("D", "A"),
        ("A", "D"),
        ("A", "X"),
        ("X", "A"),
    ];
    if branch {
        nodes.push(("B", 10.0, 5.0));
        edges.extend([("B", "D"), ("D", "B")]);
    }
    let mut g = graph(&nodes, &edges);
    g.stations.push(GraphStation {
        id: "S".into(),
        name: None,
        station_type: Some(kind.into()),
        interaction_nodes: vec![X],
    });
    g
}

/// The dock D and A, kept clear.
fn dock() -> Vec<Area> {
    vec![Area {
        nodes: vec![D, A],
        polygons: Vec::new(),
        factor: 1.0,
        keep_clear: true,
        wait_nodes: Vec::new(),
    }]
}

#[test]
fn the_robot_idle_off_a_stall_longest_gets_the_freed_stall_first() {
    // robot 1 sits on the branch B, not on the way of robot 0 (an idle robot on a route
    // blocks it, R3), and is nearer to X (25 m) than robot 0 (30 m)
    let g = road_with_branch("parking", true);
    let mut rig = Rig::with_kinematics(g.clone(), 2, Kinematics::Omnidirectional);
    // the stall is held while the robots wait for it
    rig.script.held.insert(X, 99);
    // robot 0 at W is idle from the first dispatch; robot 1 at B is busy, then idle later
    for _ in 0..3 {
        rig.dispatch(&[at(W), busy(B)]);
    }
    rig.dispatch(&[at(W), at(B)]);
    assert!(rig.script.given.is_empty(), "the stall is held");
    // the stall is free: robot 0 (idle longer, 30 m away) before robot 1 (25 m away)
    rig.script.held.remove(&X);
    rig.dispatch(&[at(W), at(B)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, X)]);
}

#[test]
fn robots_idle_together_take_the_nearer_one_first() {
    let g = road("parking");
    let mut rig = Rig::with_kinematics(g.clone(), 2, Kinematics::Omnidirectional);
    rig.dispatch(&[at(W), at(A)]);
    assert_eq!(rig.script.summary(&g), vec![(1, Purpose::Park, X)]);
}

#[test]
fn a_robot_at_a_waiting_place_takes_a_stall_when_one_is_free() {
    let g = road("parking");
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock());
    rig.script.held.insert(X, 99);
    // the robot in the dock steps out to W, the only waiting place (X is a stall)
    rig.dispatch(&[at(D)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, W)]);
    rig.script.clear();
    // at W, with the stall still held: no trip, and it is not sent back into the dock
    rig.dispatch(&[at(W)]);
    assert!(rig.script.given.is_empty());
    // the stall is free: the robot at W takes it
    rig.script.held.remove(&X);
    rig.dispatch(&[at(W)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, X)]);
}

#[test]
fn a_charger_is_never_a_waiting_place() {
    let g = road("charger");
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock());
    // W is held: the only other place outside the dock is the charger on X
    rig.script.held.insert(W, 98);
    rig.dispatch(&[at(D)]);
    assert!(rig.script.given.is_empty(), "no trip to the charger");
    assert_eq!(rig.dispatcher.counts().no_free_waiting, 1);
}
