//! R1, fix A: a route that drives through a charger bow (an interaction node of a
//! station of type `charger`) pays [`CHARGER_BOW_PENALTY`] on its edge into the bow,
//! so a bypass that is up to that much longer is taken; a route to the bow itself
//! is not changed, and with no other way the route through the bow stays possible.

use std::collections::HashSet;

use botsim_model::graph::Graph;
use botsim_model::spec::Kinematics;
use botsim_router::route::{Arrival, plan_path};
use botsim_router::types::{CHARGER_BOW_PENALTY, TypeRouting, charger_bows};

mod common;
use common::{graph, graph_with_stations};

/// The route from `from` to `to` as edge ids, for a robot of the test type.
fn route_ids(g: &Graph, from: &str, to: &str) -> Option<Vec<String>> {
    let x1 = g.type_idx("ACME", "X1");
    let types = TypeRouting::new(g, Kinematics::Omnidirectional, x1, &[]);
    let path = plan_path(
        g,
        &types.mover(),
        Arrival::Free,
        g.node_idx(from)?,
        g.node_idx(to)?,
        &HashSet::new(),
        |_| false,
    )?;
    Some(path.iter().map(|&e| g.edges[e].id.clone()).collect())
}

fn ids(v: &[&str]) -> Option<Vec<String>> {
    Some(v.iter().map(|s| s.to_string()).collect())
}

/// S → B → C is the straight road (10 m + 10 m) and B is a charger bow. S → D → C is
/// a bypass of 2 × √(10² + 4²) ≈ 21.5 m, which is more than the 20 m through the bow
/// but less than the 20 m + the penalty.
fn bow_and_bypass(station_kind: &str) -> Graph {
    graph_with_stations(
        &[
            ("S", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 10.0, -4.0),
        ],
        &[("S", "B"), ("B", "C"), ("S", "D"), ("D", "C"), ("D", "B")],
        &[(station_kind, &["B"])],
    )
}

#[test]
fn a_robot_with_another_destination_takes_the_bypass_round_a_charger_bow() {
    // with the penalty the bow costs 30 m, the bypass about 21.5 m; without it 20 m
    let g = bow_and_bypass("charger");
    assert_eq!(route_ids(&g, "S", "C"), ids(&["S-D", "D-C"]));
}

#[test]
fn without_another_way_a_route_still_goes_through_the_charger_bow() {
    let g = graph_with_stations(
        &[("S", 0.0, 0.0), ("B", 10.0, 0.0), ("C", 20.0, 0.0)],
        &[("S", "B"), ("B", "C")],
        &[("charger", &["B"])],
    );
    assert_eq!(route_ids(&g, "S", "C"), ids(&["S-B", "B-C"]));
}

#[test]
fn a_route_to_the_charger_bow_itself_is_not_changed() {
    let g = bow_and_bypass("charger");
    // the direct edge into the bow, the bypass D → B included or not
    assert_eq!(route_ids(&g, "S", "B"), ids(&["S-B"]));
    let plain = bow_and_bypass("parking");
    assert_eq!(route_ids(&plain, "S", "B"), ids(&["S-B"]));
}

#[test]
fn a_station_that_is_not_a_charger_has_no_penalty() {
    let g = bow_and_bypass("parking");
    assert_eq!(route_ids(&g, "S", "C"), ids(&["S-B", "B-C"]));
    let bows = charger_bows(&g);
    assert_eq!(bows.get(g.node_idx("B").unwrap()), Some(&false));
    // a layout without stations has no bows at all
    let plain = graph(
        &[
            ("S", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 10.0, -4.0),
        ],
        &[("S", "B"), ("B", "C"), ("S", "D"), ("D", "C")],
    );
    assert_eq!(route_ids(&plain, "S", "C"), ids(&["S-B", "B-C"]));
}

#[test]
fn the_penalty_is_on_the_edges_into_the_bow_only() {
    let g = bow_and_bypass("charger");
    let x1 = g.type_idx("ACME", "X1");
    let types = TypeRouting::new(&g, Kinematics::Omnidirectional, x1, &[]);
    let edge = |id: &str| g.edges.iter().position(|e| e.id == id).unwrap();
    // the search cost has the penalty on the edge into the bow, the distance does not
    assert_eq!(
        types.route_cost[edge("S-B")],
        types.cost[edge("S-B")] + CHARGER_BOW_PENALTY
    );
    assert_eq!(
        types.route_cost[edge("D-B")],
        types.cost[edge("D-B")] + CHARGER_BOW_PENALTY
    );
    assert_eq!(types.route_cost[edge("B-C")], types.cost[edge("B-C")]);
    assert_eq!(types.route_cost[edge("S-D")], types.cost[edge("S-D")]);
    assert_eq!(types.cost[edge("S-B")], 10.0);
}
