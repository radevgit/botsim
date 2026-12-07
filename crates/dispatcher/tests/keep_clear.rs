//! W1: an idle robot in a kept-clear area goes to a waiting place outside every
//! kept-clear area; a robot below the low limit that waits for a charger in such an area
//! goes too and charges from there; a robot that has left is not sent back; a robot with
//! no free waiting place stays and is counted.

use botsim_dispatcher::{ChargePolicy, Dispatcher, Purpose};
use botsim_model::area::Area;
use botsim_model::graph::{Graph, GraphStation, NodeIdx};
use botsim_model::spec::Kinematics;

mod common;
use common::*;

const LIMITS: ChargePolicy = ChargePolicy {
    low: 25.0,
    high: 80.0,
    critical: 10.0,
};

/// The nodes of [`road`]: W – D – A – X on one two-way road; D and A are the dock.
const W: NodeIdx = 0;
const D: NodeIdx = 1;
const A: NodeIdx = 2;
const X: NodeIdx = 3;

/// W – D – A – X, 10 m each, two-way. With `charger`, a charger station on X.
fn road(charger: bool) -> Graph {
    let nodes = [
        ("W", 0.0, 0.0),
        ("D", 10.0, 0.0),
        ("A", 20.0, 0.0),
        ("X", 30.0, 0.0),
    ];
    let edges = [
        ("W", "D"),
        ("D", "W"),
        ("D", "A"),
        ("A", "D"),
        ("A", "X"),
        ("X", "A"),
    ];
    let mut g = graph(&nodes, &edges);
    if charger {
        g.stations.push(GraphStation {
            id: "PARK".into(),
            name: None,
            station_type: Some("charger".into()),
            interaction_nodes: vec![X],
        });
    }
    g
}

/// The dock: D and A, kept clear or not.
fn dock(keep_clear: bool) -> Vec<Area> {
    vec![Area {
        nodes: vec![D, A],
        polygons: Vec::new(),
        factor: 1.0,
        keep_clear,
        wait_nodes: Vec::new(),
    }]
}

#[test]
fn an_idle_robot_in_a_kept_clear_area_goes_to_the_nearest_waiting_place_outside() {
    let g = road(false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock(true));
    rig.dispatch(&[at(D)]);
    // W is 10 m away, X 20 m: W, outside the dock
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, W)]);
    assert_eq!(rig.dispatcher.counts().keep_clear_trips, 1);
}

#[test]
fn a_low_robot_in_the_area_waits_outside_and_charges_from_there_when_a_charger_is_free() {
    let g = road(true);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock(true));
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 1, "one charger");
    // the charger on X is held by another robot: no charger trip for this one
    rig.script.held.insert(X, 99);
    rig.dispatch(&[low(D, 5.0)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, W)]);
    rig.script.clear();

    // it stands at W, low, and the charger is free: the charger trip starts from W
    rig.script.held.clear();
    rig.dispatch(&[low(W, 5.0)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Charge, X)]);
}

#[test]
fn an_idle_robot_outside_the_area_does_not_move() {
    let mut rig = Rig::with_areas(road(false), 1, Kinematics::Omnidirectional, &dock(true));
    rig.dispatch(&[at(W)]);
    assert!(rig.script.given.is_empty());
    assert_eq!(rig.dispatcher.counts().keep_clear_trips, 0);
}

#[test]
fn with_no_free_waiting_place_the_robot_stays_and_is_counted_once() {
    let mut rig = Rig::with_areas(road(false), 1, Kinematics::Omnidirectional, &dock(true));
    // both waiting places are held by other robots
    rig.script.held.insert(W, 98);
    rig.script.held.insert(X, 99);
    rig.dispatch(&[at(D)]);
    assert!(rig.script.given.is_empty(), "no trip, no panic");
    assert_eq!(rig.dispatcher.counts().no_free_waiting, 1);
    rig.dispatch(&[at(D)]);
    assert_eq!(rig.dispatcher.counts().no_free_waiting, 1, "counted once");
}

#[test]
fn a_robot_that_has_left_the_area_is_not_sent_back() {
    let g = road(false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock(true));
    rig.dispatch(&[at(D)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Park, W)]);
    rig.script.clear();
    // it has arrived at W: idle outside, it gets nothing, dispatch after dispatch
    rig.dispatch(&[at(W)]);
    rig.dispatch(&[at(W)]);
    assert!(rig.script.given.is_empty());
    assert_eq!(rig.dispatcher.counts().keep_clear_trips, 1);
}

#[test]
fn a_robot_in_the_area_with_a_job_takes_the_job_and_is_not_sent_out() {
    let g = road(false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &dock(true));
    rig.jobs(&[job(1, D, A)]);
    rig.dispatch(&[at(D)]);
    assert_eq!(rig.script.summary(&g), vec![(0, Purpose::Job, A)]);
    assert_eq!(rig.dispatcher.counts().keep_clear_trips, 0);
}

#[test]
fn an_area_that_is_not_kept_clear_sends_no_robot_out() {
    let mut rig = Rig::with_areas(road(false), 1, Kinematics::Omnidirectional, &dock(false));
    rig.dispatch(&[at(D)]);
    assert!(rig.script.given.is_empty());
    assert_eq!(rig.dispatcher.counts().keep_clear_trips, 0);
    assert_eq!(rig.dispatcher.counts().no_free_waiting, 0);
}
