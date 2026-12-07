//! W1: the waiting places of a kept-clear area: by default the nodes outside every kept-clear
//! area that are not on a one-way through lane; the explicit `wait_nodes` of the area
//! override them.

use botsim_model::area::{Area, waiting_places};
use botsim_model::graph::NodeIdx;

mod common;
use common::*;

const W: NodeIdx = 0;
const D: NodeIdx = 1;
const A: NodeIdx = 2;
const X: NodeIdx = 3;
const L: NodeIdx = 4;
const Y: NodeIdx = 5;

/// W – D – A – X on two-way roads, and a one-way lane X → L → Y. The dock is D and A.
fn road_with_lane() -> botsim_model::graph::Graph {
    let nodes = [
        ("W", 0.0, 0.0),
        ("D", 10.0, 0.0),
        ("A", 20.0, 0.0),
        ("X", 30.0, 0.0),
        ("L", 40.0, 0.0),
        ("Y", 50.0, 0.0),
    ];
    let edges = [
        ("W", "D"),
        ("D", "W"),
        ("D", "A"),
        ("A", "D"),
        ("A", "X"),
        ("X", "A"),
        ("X", "L"),
        ("L", "Y"),
    ];
    graph(&nodes, &edges)
}

fn dock(wait_nodes: Vec<NodeIdx>) -> Vec<Area> {
    vec![Area {
        nodes: vec![D, A],
        polygons: Vec::new(),
        factor: 1.0,
        keep_clear: true,
        wait_nodes,
    }]
}

#[test]
fn by_default_the_waiting_places_are_outside_the_dock_and_not_on_a_one_way_lane() {
    // L is on the one-way lane X → L → Y (one road in, one out): not a place. Y is a dead
    // end, which is a place.
    let g = road_with_lane();
    let places = waiting_places(&g, &dock(Vec::new()));
    assert_eq!(places, vec![vec![W, X, Y]]);
    assert!(!places[0].contains(&L), "the lane node is not a place");
}

#[test]
fn explicit_waiting_places_override_the_default_ones() {
    let g = road_with_lane();
    assert_eq!(waiting_places(&g, &dock(vec![Y])), vec![vec![Y]]);
}

#[test]
fn an_area_that_is_not_kept_clear_has_no_waiting_places() {
    let g = road_with_lane();
    let mut areas = dock(Vec::new());
    areas[0].keep_clear = false;
    assert_eq!(waiting_places(&g, &areas), vec![Vec::<NodeIdx>::new()]);
}
