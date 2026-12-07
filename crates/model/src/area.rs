//! An area of the layout: the routes of robots avoid it for trips that do not need it
//! (A1: the edges that start or end in it cost more, by a factor, for a robot that is
//! not charging; see `botsim_router::types::TypeRouting`), and a keep-clear area is one
//! where an idle robot is not wanted (W1: the dispatcher sends it to a waiting place
//! outside every keep-clear area). The area is a shape on the floor (polygons, A12); the
//! nodes inside it are found once, when the scenario is loaded.

use crate::graph::{Graph, MapIdx, NodeIdx};

/// One polygon of the shape of an area: its map and its corners in metres, in order.
#[derive(Debug, Clone, PartialEq)]
pub struct AreaPolygon {
    pub map: MapIdx,
    pub corners: Vec<(f64, f64)>,
}

/// An area: the factor its edges cost (`1.0` for no change), and whether it is kept clear.
#[derive(Debug, Clone, PartialEq)]
pub struct Area {
    /// The nodes inside the polygons, in the layout's numbering (a node on a border is
    /// inside). Found when the scenario is loaded; empty if no node is inside.
    pub nodes: Vec<NodeIdx>,
    /// The polygons of the shape (A12); empty for an area made without a shape.
    pub polygons: Vec<AreaPolygon>,
    /// The factor of the cost of an edge that starts or ends in the area: at least 1.
    pub factor: f64,
    /// Kept clear (W1): an idle robot in the area (no task, not charging, or waiting for a
    /// charger) is sent to a waiting place outside every keep-clear area.
    pub keep_clear: bool,
    /// The waiting places named for a keep-clear area; empty: the default places (see
    /// [`waiting_places`]). Not used without `keep_clear`.
    pub wait_nodes: Vec<NodeIdx>,
}

impl Area {
    /// Whether the node is in the area.
    pub fn contains(&self, node: NodeIdx) -> bool {
        self.nodes.contains(&node)
    }
}

/// The waiting places of each area, by index (W1): for a keep-clear area its
/// `wait_nodes` if it names some, else the default places: the nodes outside every
/// keep-clear area that are not on a one-way through lane (a node with one road in and
/// one road out, not the same road back). An area that is not kept clear has none.
pub fn waiting_places(graph: &Graph, areas: &[Area]) -> Vec<Vec<NodeIdx>> {
    let n = graph.nodes.len();
    let mut inside = vec![false; n];
    for area in areas.iter().filter(|a| a.keep_clear) {
        for &node in area.nodes.iter().filter(|&&node| node < n) {
            inside[node] = true;
        }
    }
    let lane = one_way_lanes(graph);
    let default: Vec<NodeIdx> = (0..n)
        .filter(|&node| !inside[node] && !lane[node])
        .collect();
    areas
        .iter()
        .map(|area| {
            if !area.keep_clear {
                Vec::new()
            } else if area.wait_nodes.is_empty() {
                default.clone()
            } else {
                area.wait_nodes.clone()
            }
        })
        .collect()
}

/// Per node: whether it is a one-way through lane, one road in and one road out, not the
/// same road back.
fn one_way_lanes(graph: &Graph) -> Vec<bool> {
    let n = graph.nodes.len();
    let mut ins: Vec<Vec<NodeIdx>> = vec![Vec::new(); n];
    for edge in &graph.edges {
        if edge.end < n {
            ins[edge.end].push(edge.start);
        }
    }
    (0..n)
        .map(|node| {
            let outs = graph.out_edges(node);
            match (ins[node].as_slice(), outs) {
                ([from], [out]) => graph.edges[*out].end != *from,
                _ => false,
            }
        })
        .collect()
}
