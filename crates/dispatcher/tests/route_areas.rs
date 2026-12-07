//! A1: the route areas. A robot that is not charging takes the longer way round an area
//! when one exists, a charging trip goes through it as before, with no other way a route
//! goes through it, and a job leg whose pickup or drop is in the area pays nothing for
//! that leg.

use botsim_dispatcher::{ChargePolicy, Dispatcher};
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

/// The node ids of the layout of [`roads`] (the area is B).
const S: NodeIdx = 0;
const B: NodeIdx = 1;
const C: NodeIdx = 2;

/// S – B – C straight (10 m and 10 m), and a bypass S – D – C of about 21.5 m, with D – B
/// for the way from D into B. With `bypass` false only the straight road is there. The
/// charger, if any, is on C (its interaction node).
fn roads(bypass: bool, charger: bool) -> Graph {
    let nodes = [
        ("S", 0.0, 0.0),
        ("B", 10.0, 0.0),
        ("C", 20.0, 0.0),
        ("D", 10.0, -4.0),
    ];
    let mut edges = vec![("S", "B"), ("B", "C"), ("C", "B"), ("B", "S")];
    if bypass {
        edges.extend([
            ("S", "D"),
            ("D", "C"),
            ("C", "D"),
            ("D", "S"),
            ("D", "B"),
            ("B", "D"),
        ]);
    }
    let mut g = graph(&nodes, &edges);
    if charger {
        g.stations.push(GraphStation {
            id: "PARK".into(),
            name: None,
            station_type: Some("charger".into()),
            interaction_nodes: vec![C],
        });
    }
    g
}

/// The area of the test: B, three times the cost of the edges that touch it.
fn area() -> Area {
    Area {
        nodes: vec![B],
        polygons: Vec::new(),
        factor: 3.0,
        keep_clear: false,
        wait_nodes: Vec::new(),
    }
}

/// The edge ids of a route, as the controller's task names them.
fn route_names(g: &Graph, edges: &[usize]) -> Vec<String> {
    edges.iter().map(|&e| g.edges[e].id.clone()).collect()
}

fn names(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

#[test]
fn a_robot_with_a_job_takes_the_longer_way_round_an_area_when_there_is_one() {
    let g = roads(true, false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[area()]);
    // a job from S (where the robot stands) to C: the straight road costs 3 × 20 m
    rig.jobs(&[job(1, S, C)]);
    rig.dispatch(&[at(S)]);
    let task = &rig.script.given[0].1;
    assert_eq!(route_names(&g, &task.edges), names(&["S-D", "D-C"]));

    // without the area it is the straight road
    let mut plain = Rig::with_kinematics(g.clone(), 1, Kinematics::Omnidirectional);
    plain.jobs(&[job(1, S, C)]);
    plain.dispatch(&[at(S)]);
    assert_eq!(
        route_names(&g, &plain.script.given[0].1.edges),
        names(&["S-B", "B-C"])
    );
}

#[test]
fn a_charging_trip_goes_through_the_area_as_before() {
    // the charger is on C; the bypass round B is the longer way with the area's costs
    let g = roads(true, true);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[area()]);
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 1, "one charger");
    rig.dispatch(&[low(S, 5.0)]);
    let trip = rig
        .script
        .given
        .iter()
        .find(|(_, t)| t.purpose == botsim_dispatcher::Purpose::Charge)
        .expect("a charge trip");
    assert_eq!(route_names(&g, &trip.1.edges), names(&["S-B", "B-C"]));
}

#[test]
fn with_no_other_way_a_job_goes_through_the_area() {
    let g = roads(false, false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[area()]);
    rig.jobs(&[job(1, S, C)]);
    rig.dispatch(&[at(S)]);
    assert_eq!(
        route_names(&g, &rig.script.given[0].1.edges),
        names(&["S-B", "B-C"])
    );
}

#[test]
fn a_job_leg_whose_pickup_is_in_the_area_pays_nothing_for_that_leg() {
    // the pickup is B: the leg from S to B is the direct edge, though the bypass round B
    // (through D) would be shorter with the area's costs
    let g = roads(true, false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[area()]);
    rig.jobs(&[job(1, B, C)]);
    rig.dispatch(&[at(S)]);
    assert_eq!(
        route_names(&g, &rig.script.given[0].1.edges),
        names(&["S-B", "B-C"])
    );
}

#[test]
fn a_job_leg_whose_drop_is_in_the_area_pays_nothing_for_that_leg() {
    // the drop is B: the leg from the pickup S to B is paid by none of its edges
    let g = roads(true, false);
    let mut rig = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[area()]);
    rig.jobs(&[job(1, S, B)]);
    rig.dispatch(&[at(S)]);
    assert_eq!(
        route_names(&g, &rig.script.given[0].1.edges),
        names(&["S-B"])
    );
}

#[test]
fn a_rig_without_areas_gives_the_same_routes_as_before_the_areas() {
    let g = roads(true, false);
    let mut a = Rig::with_kinematics(g.clone(), 1, Kinematics::Omnidirectional);
    let mut b = Rig::with_areas(g.clone(), 1, Kinematics::Omnidirectional, &[]);
    for rig in [&mut a, &mut b] {
        rig.jobs(&[job(1, S, C)]);
        rig.dispatch(&[at(S)]);
    }
    assert_eq!(a.script.given[0].1.edges, b.script.given[0].1.edges);
}
