//! Check: a robot parked on a place (a waiting bay, a parking stall, a charger stall)
//! conflicts with a robot standing on the road node the place hangs off, or on a road
//! node next to it.
//!
//! - **Places**: the `wait_nodes` of the scenario's kept-clear areas (waiting bays), and
//!   the interaction nodes of stations of type `parking` or `charger` (stalls). A node
//!   that is both is a waiting bay.
//! - **Road nodes**: the neighbours of the place and their neighbours, not the place.
//! - **Conflict**: a node-node pair of the conflict map (`node_node_pairs`): two robots
//!   on the two nodes whose swept bodies overlap or come nearer than the clearance.
//!   The map sweeps the body of a standing robot over every heading its edges give it
//!   (see `botsim_space::node_bodies`), so a parked heading is covered by it.
//! - **Through**: a robot on the road node holds up a through route when a route of its
//!   type can enter the node from one neighbour and leave to another, neither of them
//!   the place (turn rules applied). Then the finding is an error; otherwise a warning.
//!
//! It reads the conflict map and changes nothing in the simulator.

use std::collections::{BTreeSet, HashMap, HashSet};

use vdma_lif::{Layout, Lif};

use crate::conflict::ConflictMap;
use crate::finding::{Finding, Level};
use crate::places::LayoutIndex;
use crate::reach::{self, Analysis, TypeRef};

const CHECK: &str = "place-conflict";

fn layouts(lif: &Lif) -> impl Iterator<Item = &Layout> {
    lif.origins.iter().flat_map(|o| &o.layouts)
}

/// The places of a LIF file as (node id, label): the waiting bays first (in layout
/// order), then the stalls of the stations of type `parking` and `charger`.
pub fn place_labels(lif: &Lif, waiting: &HashSet<String>) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();
    for layout in layouts(lif) {
        for n in &layout.nodes {
            if waiting.contains(&n.node_id) && seen.insert(n.node_id.clone()) {
                out.push((n.node_id.clone(), "waiting bay".to_string()));
            }
        }
    }
    for layout in layouts(lif) {
        for s in layout.stations.iter().flatten() {
            let kind = match s.station_type.as_deref() {
                Some("parking") => "parking stall",
                Some("charger") => "charger stall",
                _ => continue,
            };
            for n in &s.interaction_node_ids {
                if seen.insert(n.clone()) {
                    out.push((n.clone(), format!("{kind} {}", s.station_id)));
                }
            }
        }
    }
    out
}

/// The neighbours of each node over all edges of all layouts, either direction.
fn neighbours(lif: &Lif) -> HashMap<String, BTreeSet<String>> {
    let mut adj: HashMap<String, BTreeSet<String>> = HashMap::new();
    for layout in layouts(lif) {
        for e in &layout.edges {
            if e.start_node_id == e.end_node_id {
                continue;
            }
            adj.entry(e.start_node_id.clone())
                .or_default()
                .insert(e.end_node_id.clone());
            adj.entry(e.end_node_id.clone())
                .or_default()
                .insert(e.start_node_id.clone());
        }
    }
    adj
}

/// The layout a node belongs to.
fn layout_of<'a>(lif: &'a Lif, node: &str) -> Option<&'a Layout> {
    layouts(lif).find(|l| l.nodes.iter().any(|n| n.node_id == node))
}

/// The node-node conflicts of the map by (type of the first node, type of the second,
/// first node, second node), both orders, to (depth, distance).
fn node_pair_index(map: &ConflictMap) -> HashMap<(&str, &str, &str, &str), (f64, f64)> {
    let mut index = HashMap::new();
    for p in &map.node_node_pairs {
        for c in &p.conflicts {
            let v = (c.depth, c.distance);
            index.insert(
                (
                    p.type_a.as_str(),
                    p.type_b.as_str(),
                    c.node_a.as_str(),
                    c.node_b.as_str(),
                ),
                v,
            );
            index.insert(
                (
                    p.type_b.as_str(),
                    p.type_a.as_str(),
                    c.node_b.as_str(),
                    c.node_a.as_str(),
                ),
                v,
            );
        }
    }
    index
}

/// Does a route of `t` pass `road` coming from one node and leaving to another, neither
/// of them `place`? Turn rules apply, the usable edges only.
fn through(a: &Analysis, t: &TypeRef, road: &str, place: &str) -> bool {
    let g = &a.graph;
    let (Some(r), Some(p)) = (g.node_idx(road), g.node_idx(place)) else {
        return false;
    };
    let edges = 0..g.edges.len();
    let ins: Vec<usize> = edges
        .clone()
        .filter(|&e| a.usable[e] && g.edges[e].end == r && g.edges[e].start != p)
        .collect();
    let outs: Vec<usize> = edges
        .filter(|&f| a.usable[f] && g.edges[f].start == r && g.edges[f].end != p)
        .collect();
    ins.iter().any(|&e| {
        outs.iter().any(|&f| {
            g.edges[e].start != g.edges[f].end
                && g.can_follow(e, f, t.kinematics, &t.manufacturer, &t.series)
        })
    })
}

/// One finding per (place, road node, type on the place, type on the road node) that the
/// map has as a conflict. `waiting` is the set of waiting-bay node ids of the scenario.
pub fn check(
    lif: &Lif,
    types: &[TypeRef],
    map: &ConflictMap,
    waiting: &HashSet<String>,
) -> Vec<Finding> {
    let adj = neighbours(lif);
    let index = node_pair_index(map);
    let analyses: Vec<Option<Analysis>> =
        types.iter().map(|t| reach::analyze(lif, t).ok()).collect();
    let mut out = Vec::new();
    for (place, label) in place_labels(lif, waiting) {
        let Some(layout) = layout_of(lif, &place) else {
            continue;
        };
        let Some(near) = adj.get(&place) else {
            continue;
        };
        let mut roads: BTreeSet<String> = BTreeSet::new();
        for n in near {
            roads.insert(n.clone());
            if let Some(next) = adj.get(n) {
                roads.extend(next.iter().cloned());
            }
        }
        roads.remove(&place);
        for tp in types {
            for road in &roads {
                for (j, tx) in types.iter().enumerate() {
                    let key = (
                        tp.name.as_str(),
                        tx.name.as_str(),
                        place.as_str(),
                        road.as_str(),
                    );
                    let Some(&(depth, distance)) = index.get(&key) else {
                        continue;
                    };
                    let on_route = analyses[j]
                        .as_ref()
                        .is_some_and(|a| through(a, tx, road, &place));
                    let (level, route) = if on_route {
                        (
                            Level::Error,
                            "on a through route: a robot there holds it up",
                        )
                    } else {
                        (Level::Warning, "on a spur off the place")
                    };
                    let how = if depth > 0.0 {
                        format!("overlap {depth:.2} m")
                    } else if distance > 0.0 {
                        format!("gap {distance:.2} m (clearance {:.2} m)", map.clearance)
                    } else {
                        "touching".to_string()
                    };
                    let text = format!(
                        "{label} {place}: a robot of {} parked there and one of {} on {road} conflict ({how}); {road} is {route}",
                        tp.name, tx.name
                    );
                    out.push(
                        Finding::new(level, CHECK, text)
                            .layout(&layout.layout_id)
                            .robot(&tp.name)
                            .with_places(
                                LayoutIndex::new(layout).nodes([place.as_str(), road.as_str()]),
                            )
                            .with_ids([place.clone(), road.clone()]),
                    );
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_model::spec::Kinematics;
    use botsim_space::{MapOptions, compute};

    /// A road A - R - B (both ways) with a dead-end bay P off R, `y` metres from it.
    /// The bay is a waiting bay of the test; `spur` leaves B out, so R is a spur end.
    fn bay_lif(y: f64, spur: bool, stations: &str) -> Lif {
        let ty = r#""mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
        let mut nodes = vec![
            ("A".to_string(), 0.0, 0.0),
            ("R".to_string(), 10.0, 0.0),
            ("P".to_string(), 10.0, y),
        ];
        let mut pairs = vec![("A", "R"), ("R", "P")];
        if !spur {
            nodes.push(("B".to_string(), 20.0, 0.0));
            pairs.push(("R", "B"));
        }
        let mut edges = Vec::new();
        for (a, b) in pairs {
            edges.push((a.to_string(), b.to_string()));
            edges.push((b.to_string(), a.to_string()));
        }
        let nodes: Vec<String> = nodes
            .iter()
            .map(|(id, x, y)| {
                format!(
                    r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},"mobileRobotTypeNodeProperties":[{{{ty}}}]}}"#
                )
            })
            .collect();
        let edges: Vec<String> = edges
            .iter()
            .map(|(a, b)| {
                format!(
                    r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}","mobileRobotTypeEdgeProperties":[{{{ty}}}]}}"#
                )
            })
            .collect();
        serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"x","creator":"t","exportTimestamp":"2026-01-01T00:00:00Z","lifVersion":"1.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1","nodes":[{}],"edges":[{}]{stations}}}]}}]}}"#,
            nodes.join(","),
            edges.join(",")
        ))
        .expect("test LIF parses")
    }

    fn one_type() -> Vec<TypeRef> {
        vec![TypeRef::test_rect(
            "ACME/X1",
            Kinematics::Differential,
            1.2,
            0.7,
        )]
    }

    fn waiting_p() -> HashSet<String> {
        ["P".to_string()].into_iter().collect()
    }

    fn run(lif: &Lif, types: &[TypeRef], waiting: &HashSet<String>) -> Vec<Finding> {
        let map = compute(lif, types, &MapOptions::default()).expect("map");
        check(lif, types, &map, waiting)
    }

    #[test]
    fn a_parked_robot_on_a_through_road_is_an_error() {
        // the bay 1.0 m off the road: the parked body reaches the robot on R
        let f = run(&bay_lif(1.0, false, ""), &one_type(), &waiting_p());
        let on_r: Vec<_> = f
            .iter()
            .filter(|f| f.ids == ["P".to_string(), "R".to_string()])
            .collect();
        assert_eq!(on_r.len(), 1, "{f:?}");
        assert_eq!(on_r[0].level, Level::Error);
        assert_eq!(on_r[0].check, CHECK);
        assert_eq!(on_r[0].robot_type.as_deref(), Some("ACME/X1"));
        assert!(on_r[0].text.contains("waiting bay P"), "{}", on_r[0].text);
        assert!(on_r[0].text.contains("through route"), "{}", on_r[0].text);
        assert!(on_r[0].text.contains("overlap"), "{}", on_r[0].text);
        assert_eq!(on_r[0].places.len(), 2);
    }

    #[test]
    fn a_bay_at_the_spur_end_is_a_warning() {
        // R is a spur end: a route into R can only turn back, so nothing passes it
        let f = run(&bay_lif(1.0, true, ""), &one_type(), &waiting_p());
        let on_r: Vec<_> = f
            .iter()
            .filter(|f| f.ids == ["P".to_string(), "R".to_string()])
            .collect();
        assert_eq!(on_r.len(), 1, "{f:?}");
        assert_eq!(on_r[0].level, Level::Warning);
    }

    #[test]
    fn a_bay_far_from_the_road_has_no_finding() {
        let f = run(&bay_lif(5.0, false, ""), &one_type(), &waiting_p());
        assert!(f.is_empty(), "{f:?}");
    }

    #[test]
    fn only_waiting_places_and_stalls_are_places() {
        // P is no waiting bay here and no stall: no place, no finding
        let f = run(&bay_lif(1.0, false, ""), &one_type(), &HashSet::new());
        assert!(f.is_empty(), "{f:?}");
        // a parking station makes P a stall, with its station id in the label
        let stations = r#","stations":[{"stationId":"PARK-1","stationType":"parking","interactionNodeIds":["P"]}]"#;
        let lif = bay_lif(1.0, false, stations);
        assert_eq!(
            place_labels(&lif, &HashSet::new()),
            [("P".to_string(), "parking stall PARK-1".to_string())]
        );
        let f = run(&lif, &one_type(), &HashSet::new());
        assert!(
            f.iter().any(|f| f.text.contains("parking stall PARK-1")),
            "{f:?}"
        );
    }
}
