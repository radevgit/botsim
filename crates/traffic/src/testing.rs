//! Small hand-built layouts and conflict maps for the unit tests.
//!
//! The module knows nodes, edges and types by number; the tests name them. The
//! names are turned into numbers by the layout built last on the test's thread.

use std::cell::RefCell;
use std::collections::BTreeSet;

use botsim_space::{Conflict, ConflictMap, TypePair};
use vdma_lif::Lif;

use crate::groups::Route;
use crate::spots::Piece;

/// The two robot types of [`empty_map`], by number and by name.
pub const SMALL: usize = 0;
pub const LARGE: usize = 1;
pub const SMALL_NAME: &str = "ACME/Small";
pub const LARGE_NAME: &str = "ACME/Large";

/// The name of a type number; a number the map does not have gets another name.
pub fn type_name(robot_type: usize) -> &'static str {
    match robot_type {
        SMALL => SMALL_NAME,
        LARGE => LARGE_NAME,
        _ => "ACME/Other",
    }
}

thread_local! {
    /// The node ids and the edge ids of the layout built last, in layout order.
    static IDS: RefCell<(Vec<String>, Vec<String>)> = RefCell::default();
}

/// The place of `id` in `ids`; a number no layout has for an id that is not there.
fn number_of(ids: &[String], id: &str) -> usize {
    ids.iter().position(|i| i == id).unwrap_or(usize::MAX)
}

pub fn node_number(id: &str) -> usize {
    IDS.with(|ids| number_of(&ids.borrow().0, id))
}

pub fn edge_number(id: &str) -> usize {
    IDS.with(|ids| number_of(&ids.borrow().1, id))
}

/// A layout of these nodes and edges `(id, from, to)`. The module never uses
/// positions, so all nodes are at the origin.
pub fn lif(nodes: &[&str], edges: &[(&str, &str, &str)]) -> Lif {
    IDS.with(|ids| {
        *ids.borrow_mut() = (
            nodes.iter().map(|n| n.to_string()).collect(),
            edges.iter().map(|e| e.0.to_string()).collect(),
        );
    });
    let ty = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"Small"}]}"#;
    let nodes: Vec<String> = nodes
        .iter()
        .map(|id| {
            format!(
                r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":0,"y":0}},"mobileRobotTypeNodeProperties":[{ty}]}}"#
            )
        })
        .collect();
    let edges: Vec<String> = edges
        .iter()
        .map(|(id, a, b)| {
            format!(
                r#"{{"edgeId":"{id}","startNodeId":"{a}","endNodeId":"{b}","mobileRobotTypeEdgeProperties":[{ty}]}}"#
            )
        })
        .collect();
    serde_json::from_str(&format!(
        r#"{{"metaInformation":{{"lifId":"x","creator":"t","exportTimestamp":"2026-01-01T00:00:00Z","lifVersion":"1.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1","nodes":[{}],"edges":[{}]}}]}}]}}"#,
        nodes.join(","),
        edges.join(",")
    ))
    .expect("test LIF parses")
}

/// A route of a small robot through these nodes; the edge from `a` to `b` has the
/// id `a-b`.
pub fn route(nodes: &[&str]) -> Route {
    let edges: Vec<String> = nodes.windows(2).map(|w| w.join("-")).collect();
    let edges: Vec<&str> = edges.iter().map(String::as_str).collect();
    route_of(SMALL, nodes, &edges).expect("route")
}

/// [`Route::new`] with the ids of nodes and edges.
pub fn route_of(robot_type: usize, nodes: &[&str], edges: &[&str]) -> Option<Route> {
    let nodes: Vec<usize> = nodes.iter().map(|n| node_number(n)).collect();
    let edges: Vec<usize> = edges.iter().map(|e| edge_number(e)).collect();
    Route::new(robot_type, &nodes, &edges)
}

/// The layout with the nodes and edges these routes use.
pub fn layout(routes: &[&[&str]]) -> Lif {
    let nodes: BTreeSet<&str> = routes.iter().flat_map(|r| r.iter().copied()).collect();
    let edges: BTreeSet<(String, &str, &str)> = routes
        .iter()
        .flat_map(|r| r.windows(2))
        .map(|w| (w.join("-"), w[0], w[1]))
        .collect();
    let nodes: Vec<&str> = nodes.into_iter().collect();
    let edges: Vec<(&str, &str, &str)> = edges
        .iter()
        .map(|(id, a, b)| (id.as_str(), *a, *b))
        .collect();
    lif(&nodes, &edges)
}

/// A map for the two types without any listed conflict.
pub fn empty_map() -> ConflictMap {
    ConflictMap {
        sample_step: 0.25,
        min_overlap: 0.05,
        clearance: 0.1,
        types: vec![SMALL_NAME.into(), LARGE_NAME.into()],
        pairs: Vec::new(),
        node_pairs: Vec::new(),
        node_node_pairs: Vec::new(),
    }
}

/// One listed edge–edge conflict.
pub fn edge_pair(type_a: usize, edge_a: &str, type_b: usize, edge_b: &str) -> TypePair {
    TypePair {
        type_a: type_name(type_a).into(),
        type_b: type_name(type_b).into(),
        conflicts: vec![Conflict {
            edge_a: edge_a.into(),
            edge_b: edge_b.into(),
            shares_node: false,
            junction_nodes: None,
            depth: 0.2,
            distance: 0.0,
        }],
    }
}

pub fn node(id: &str) -> Piece {
    Piece::Node(node_number(id))
}

pub fn edge(id: &str) -> Piece {
    Piece::Edge(edge_number(id))
}
