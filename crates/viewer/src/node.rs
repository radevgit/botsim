//! The nodes of the floor: their ids, and what the viewer says about one of them.

use std::collections::HashMap;

use botsim_record::{LayoutLine, SnapshotLine};

/// The camera after a jump to a node at (`x`, `y`) metres: the same zoom, centred on the
/// node. A camera of `None` (the whole floor, no zoom) has nothing to pan, so it stays
/// `None`: the zoom is never changed by a jump.
pub fn centre_on_node(
    camera: Option<(f64, (f64, f64))>,
    x: f64,
    y: f64,
) -> Option<(f64, (f64, f64))> {
    camera.map(|(zoom, _)| (zoom, (x, y)))
}

/// The number in a node id: `N466`, `n466` and `466` all give 466. `None` for any other
/// text.
pub fn node_number(text: &str) -> Option<u64> {
    let text = text.trim();
    let digits = text.strip_prefix(['N', 'n']).unwrap_or(text);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    digits.parse().ok()
}

/// The index of the node that a typed id names: the node with that id, or else the node
/// with the same number (see [`node_number`]). `None` if there is no such node.
pub fn find_node(layout: &LayoutLine, text: &str) -> Option<usize> {
    let text = text.trim();
    if let Some(index) = layout.nodes.iter().position(|n| n.id == text) {
        return Some(index);
    }
    let number = node_number(text)?;
    layout
        .nodes
        .iter()
        .position(|n| node_number(&n.id) == Some(number))
}

/// What the viewer says about one node at one moment.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeInfo {
    pub id: String,
    /// Metres.
    pub x: f64,
    pub y: f64,
    /// The id of the node's map.
    pub map: String,
    /// The station the node belongs to, as the LIF file names it (`charger, Charger 1`);
    /// `None` for a plain node.
    pub station: Option<String>,
    /// The robots whose reservation (the held road) includes the node.
    pub held_by: Vec<String>,
    /// The robots whose released route (the nodes ahead they may drive) includes the node.
    pub released_by: Vec<String>,
}

/// The information on the node at index `node`, as the snapshot shows it. `station_kinds`
/// maps a node id to its station (see `station_kinds`). `None` if there is no such node.
pub fn node_info(
    layout: &LayoutLine,
    snapshot: &SnapshotLine,
    station_kinds: &HashMap<String, String>,
    node: usize,
) -> Option<NodeInfo> {
    let n = layout.nodes.get(node)?;
    let id_of = |robot: usize| {
        snapshot
            .robots
            .get(robot)
            .map_or_else(|| format!("#{robot}"), |r| r.id.clone())
    };
    Some(NodeInfo {
        id: n.id.clone(),
        x: n.x,
        y: n.y,
        map: layout
            .maps
            .get(n.map)
            .cloned()
            .unwrap_or_else(|| format!("#{}", n.map)),
        station: station_kinds.get(&n.id).cloned(),
        held_by: snapshot
            .reservations
            .iter()
            .filter(|r| r.nodes.contains(&node))
            .map(|r| id_of(r.robot))
            .collect(),
        released_by: snapshot
            .robots
            .iter()
            .filter(|r| r.released.nodes.contains(&node))
            .map(|r| r.id.clone())
            .collect(),
    })
}
