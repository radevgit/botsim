//! Check: a waiting robot can block the only way out of a place another robot
//! stands on (brief U6).
//!
//! - **Place** (per type): an interaction node of a station, or a dead-end node (one
//!   neighbour), with exactly one edge the type may drive out of it.
//! - **Way out**: from the place along the only edge that may follow (turn rules,
//!   the way back not counted), up to the first node with two or more choices
//!   (included); it also stops where it ends or meets itself.
//! - A node **blocks** the way if it is on it, or a robot on it conflicts with an
//!   edge or a node of the way (conflict map).
//! - **Both can be there at once**: the node is not the place; a robot there and one
//!   on the place, each standing as it arrived, do not conflict; and some edge into
//!   the node is clear of the robot on the place.
//! - **Waiting for the place** (the condition for a finding): on a shortest drivable
//!   way from the node to the place the next edge, or its end node, conflicts with
//!   the robot on the place, or the edge ends at the place. A robot that can drive
//!   on is not stuck there.
//!
//! It tells which layouts carry the risk of that deadlock; it cannot say whether a
//! controller ever lets a robot wait there. botsim's own traffic rules
//! (`policy = "traffic"`) are known: while a robot is on a [`spur`], a robot whose
//! route enters it is not released onto it or onto the junction in front of it
//! (that is the waiting robot of this check), so for a scenario that uses them a
//! blocking node there is only information.

use std::collections::{HashMap, HashSet};

use botsim_layout::exit_block::held_nodes;
use botsim_model::graph::Graph;
use vdma_lif::{Layout, Lif};

use crate::conflict::ConflictMap;
use crate::finding::{Finding, Level};
use crate::place_conflict;
use crate::places::LayoutIndex;
use crate::reach::TypeRef;

/// The analysis itself lives in `botsim-layout`; the server uses it too.
pub use botsim_layout::exit_block::{Blocker, Case, Stub, cases, spur, stubs};

const CHECK: &str = "exit-block";

/// How many blocking nodes a finding's text names for its first place.
const TEXT_NODES: usize = 5;

/// Divide `cases` by what botsim's traffic rules do about them: first the blocking nodes
/// they keep a robot off (see [`held_nodes`], only for a place that is a stub), then the
/// others.
fn split_held(
    lif: &Lif,
    types: &[TypeRef],
    map: &ConflictMap,
    cases: Vec<Case>,
) -> (Vec<Case>, Vec<Case>) {
    let Ok(graph) = Graph::from_lif(lif) else {
        return (Vec::new(), cases);
    };
    let locked: HashSet<String> = stubs(lif, types, map)
        .into_iter()
        .map(|s| s.place)
        .collect();
    let (mut held, mut open) = (Vec::new(), Vec::new());
    for c in cases {
        let kept_off = if locked.contains(&c.place) {
            held_nodes(&graph, &c.place)
        } else {
            HashSet::new()
        };
        let (inside, outside): (Vec<Blocker>, Vec<Blocker>) = c
            .blockers
            .iter()
            .cloned()
            .partition(|b| kept_off.contains(&b.node));
        if !inside.is_empty() {
            held.push(Case {
                blockers: inside,
                ..c.clone()
            });
        }
        if !outside.is_empty() {
            open.push(Case {
                blockers: outside,
                ..c
            });
        }
    }
    (held, open)
}

/// One finding per layout and pair of types: the places a waiting robot can block. An
/// error if one of the places is a waiting bay (`waiting`: the `wait_nodes` of the
/// scenario) or a stall (a station of type parking or charger); otherwise a warning.
/// With `traffic` (the scenario uses botsim's traffic rules) the cases those rules
/// prevent are a finding of their own, information only.
pub fn check(
    lif: &Lif,
    types: &[TypeRef],
    map: &ConflictMap,
    waiting: &HashSet<String>,
    traffic: bool,
) -> Vec<Finding> {
    let all = cases(lif, types, map);
    let (held, open) = if traffic {
        split_held(lif, types, map, all)
    } else {
        (Vec::new(), all)
    };
    let labels: HashMap<String, String> = place_conflict::place_labels(lif, waiting)
        .into_iter()
        .collect();
    let mut out = Vec::new();
    for (cases, held) in [(&open, false), (&held, true)] {
        let mut pairs: Vec<(&str, &str)> = Vec::new();
        for c in cases {
            let pair = (c.type_place.as_str(), c.type_wait.as_str());
            if !pairs.contains(&pair) {
                pairs.push(pair);
            }
        }
        for pair in pairs {
            for layout in lif.origins.iter().flat_map(|o| &o.layouts) {
                report(layout, pair, cases, held, &labels, &mut out);
            }
        }
    }
    out
}

fn report(
    layout: &Layout,
    pair: (&str, &str),
    all: &[Case],
    held: bool,
    labels: &HashMap<String, String>,
    out: &mut Vec<Finding>,
) {
    let here: HashSet<&str> = layout.nodes.iter().map(|n| n.node_id.as_str()).collect();
    let mine: Vec<(&Case, Vec<&str>)> = all
        .iter()
        .filter(|c| (c.type_place.as_str(), c.type_wait.as_str()) == pair)
        .filter(|c| here.contains(c.place.as_str()))
        .filter_map(|c| {
            let waiting: Vec<&str> = c
                .blockers
                .iter()
                .filter(|b| b.waiting)
                .map(|b| b.node.as_str())
                .collect();
            (!waiting.is_empty()).then_some((c, waiting))
        })
        .collect();
    let Some((first, blockers)) = mine.first() else {
        return;
    };
    let count: usize = mine.iter().map(|(_, b)| b.len()).sum();
    let mut ids: Vec<&str> = Vec::new();
    for (c, waiting) in &mine {
        for id in std::iter::once(c.place.as_str()).chain(waiting.iter().copied()) {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
    }
    let name = match &first.station {
        Some(s) => format!("{} (station {s})", first.place),
        None => first.place.clone(),
    };
    let named = blockers
        .iter()
        .take(TEXT_NODES)
        .copied()
        .collect::<Vec<_>>()
        .join(", ");
    let more = blockers.len().saturating_sub(TEXT_NODES);
    let more = if more > 0 {
        format!(" and {more} more")
    } else {
        String::new()
    };
    // every place by name: a waiting bay, a stall or a charger, or a plain node
    let mut listed: Vec<String> = Vec::new();
    let mut seen: HashSet<&str> = HashSet::new();
    for (c, _) in &mine {
        if seen.insert(c.place.as_str()) {
            listed.push(match labels.get(&c.place) {
                Some(label) => format!("{} ({label})", c.place),
                None => c.place.clone(),
            });
        }
    }
    let stall = mine.iter().any(|(c, _)| labels.contains_key(&c.place));
    let level = match (held, stall) {
        (true, _) => Level::Info,
        (false, true) => Level::Error,
        (false, false) => Level::Warning,
    };
    let outcome = if held {
        "the traffic rules of the scenario keep the waiting robot off that node, so this is information only"
    } else {
        "then neither can move"
    };
    let idx = LayoutIndex::new(layout);
    out.push(
        Finding::new(
            level,
            CHECK,
            format!(
                "{} place(s) whose only way out a waiting robot can block ({count} (place, node) case(s)): a robot of {} on the place and one of {} waiting for it, {outcome}; places: {}; first: {name} blocked from {named}{more}, way out {} to {} ({} node(s))",
                mine.len(),
                pair.0,
                pair.1,
                listed.join(", "),
                first.way.first().map_or("", String::as_str),
                first.way.last().map_or("", String::as_str),
                first.way.len(),
            ),
        )
        .layout(&layout.layout_id)
        .robot(pair.0)
        .with_places(idx.nodes(ids.iter().copied()))
        .with_ids(ids),
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::finding::PlaceKind;
    use botsim_model::spec::Kinematics;
    use botsim_space::{MapOptions, compute};

    /// The neighbourhood of the drop-off `D001` (node N0053) of the roadmap
    /// `W_real_L`: coordinates and curves from the roadmap file. The queue comes by
    /// N0048 - N0049 - N0052; the way out is N0053 - N0052 - N0050 - N0051.
    fn d001() -> (Lif, Vec<TypeRef>) {
        let ty = r#""mobileRobotTypes":[{"manufacturer":"Zuzek2024","seriesName":"AGV"}]"#;
        let node = |(id, x, y): &(&str, f64, f64)| {
            format!(
                r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},"mobileRobotTypeNodeProperties":[{{{ty}}}]}}"#
            )
        };
        // a quarter circle, by its middle control point
        let edge = |(a, b, curve): &(&str, &str, Option<[(f64, f64); 3]>)| {
            let curve = curve.map_or(String::new(), |[p, q, r]| {
                format!(
                    r#","trajectory":{{"degree":2,"knotVector":[0,0,0,1,1,1],"controlPoints":[{{"x":{},"y":{}}},{{"x":{},"y":{},"weight":0.7071067811865476}},{{"x":{},"y":{}}}]}}"#,
                    p.0, p.1, q.0, q.1, r.0, r.1
                )
            });
            format!(
                r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}","mobileRobotTypeEdgeProperties":[{{{ty}{curve}}}]}}"#
            )
        };
        let nodes: Vec<String> = [
            ("N0048", 14.0, 12.25),
            ("N0049", 14.5, 12.25),
            ("N0050", 15.0, 12.25),
            ("N0051", 19.5, 12.25),
            ("N0052", 14.75, 12.5),
            ("N0053", 14.75, 12.75),
        ]
        .iter()
        .map(node)
        .collect();
        let edges: Vec<String> = [
            ("N0048", "N0049", None),
            ("N0049", "N0050", None),
            (
                "N0049",
                "N0052",
                Some([(14.5, 12.25), (14.75, 12.25), (14.75, 12.5)]),
            ),
            ("N0050", "N0051", None),
            (
                "N0052",
                "N0050",
                Some([(14.75, 12.5), (14.75, 12.25), (15.0, 12.25)]),
            ),
            ("N0052", "N0053", None),
            ("N0053", "N0052", None),
        ]
        .iter()
        .map(edge)
        .collect();
        let lif: Lif = serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"x","creator":"t","exportTimestamp":"2026-01-01T00:00:00Z","lifVersion":"1.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1","nodes":[{}],"edges":[{}],
            "stations":[{{"stationId":"D001","interactionNodeIds":["N0053"]}}]}}]}}]}}"#,
            nodes.join(","),
            edges.join(",")
        ))
        .expect("test LIF parses");
        let agv = TypeRef::test_rect("Zuzek2024/AGV", Kinematics::Differential, 0.48, 0.24);
        (lif, vec![agv])
    }

    #[test]
    fn the_queue_node_blocks_the_drop_off() {
        let (lif, types) = d001();
        let map = compute(&lif, &types, &MapOptions::default()).expect("map");
        let cases = cases(&lif, &types, &map);
        let c = cases.iter().find(|c| c.place == "N0053").expect("D001");
        assert_eq!(c.station.as_deref(), Some("D001"));
        assert_eq!(c.way, ["N0053", "N0052", "N0050", "N0051"]);
        let blocker = |n: &str| c.blockers.iter().find(|b| b.node == n);
        // a robot waiting on N0049: in the way, there at once, waiting for the place
        assert!(blocker("N0049").expect("N0049").waiting);
        // next to the place: both cannot be there at once
        assert!(blocker("N0052").is_none());
        // far down the way: in it, but a robot there is not waiting for the place
        assert!(!blocker("N0051").expect("N0051").waiting);

        let f = check(&lif, &types, &map, &HashSet::new(), false);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!(f[0].level, Level::Warning);
        assert!(f[0].ids.contains(&"N0053".to_string()) && f[0].ids.contains(&"N0049".to_string()));
        assert!(!f[0].ids.contains(&"N0051".to_string()));
        assert!(f[0].places.iter().all(|p| p.kind == PlaceKind::Node));
        assert!(f[0].text.contains("station D001"), "{}", f[0].text);
        assert!(f[0].text.contains("places: N0053;"), "{}", f[0].text);

        // the same place as a waiting bay: an error, and the bay is named in the places
        let bay: HashSet<String> = ["N0053".to_string()].into_iter().collect();
        let f = check(&lif, &types, &map, &bay, false);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!(f[0].level, Level::Error);
        assert!(
            f[0].text.contains("places: N0053 (waiting bay);"),
            "{}",
            f[0].text
        );

        // the traffic rules keep a robot off the junction N0052 only: the queue node
        // further back stays an error
        let f = check(&lif, &types, &map, &bay, true);
        assert!(
            f.iter()
                .any(|f| f.level == Level::Error && f.ids.contains(&"N0049".to_string())),
            "{f:?}"
        );
    }

    #[test]
    fn a_blocking_junction_is_information_under_the_traffic_rules() {
        // a road A - B - C and a two-way spur from B up to the station on P
        let (mut lif, types) = d001();
        let l = &mut lif.origins[0].layouts[0];
        let node = l.nodes[0].clone();
        l.nodes = [
            ("A", 0.0, 0.0),
            ("B", 1.0, 0.0),
            ("C", 2.0, 0.0),
            ("P", 1.0, 1.0),
        ]
        .iter()
        .map(|&(id, x, y)| {
            let mut n = node.clone();
            n.node_id = id.into();
            (n.node_position.x, n.node_position.y) = (x, y);
            n
        })
        .collect();
        let edge = l
            .edges
            .iter()
            .find(|e| e.edge_id == "N0048-N0049")
            .expect("edge")
            .clone();
        l.edges = [("A", "B"), ("B", "C"), ("B", "P"), ("P", "B")]
            .iter()
            .map(|&(a, b)| {
                let mut e = edge.clone();
                e.edge_id = format!("{a}-{b}");
                e.start_node_id = a.into();
                e.end_node_id = b.into();
                e
            })
            .collect();
        l.stations.as_mut().expect("stations")[0].interaction_node_ids = vec!["P".into()];
        let map = compute(&lif, &types, &MapOptions::default()).expect("map");
        let bay: HashSet<String> = ["P".to_string()].into_iter().collect();

        let f = check(&lif, &types, &map, &bay, false);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!(f[0].level, Level::Error);
        assert!(f[0].ids.contains(&"B".to_string()), "{f:?}");

        let f = check(&lif, &types, &map, &bay, true);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!(f[0].level, Level::Info);
        assert!(f[0].ids.contains(&"B".to_string()), "{f:?}");
    }

    #[test]
    fn a_place_with_two_ways_out_is_none() {
        let (mut lif, types) = d001();
        // a second edge out of D001: no case for it any more
        let l = &mut lif.origins[0].layouts[0];
        let mut second = l
            .edges
            .iter()
            .find(|e| e.edge_id == "N0053-N0052")
            .expect("edge")
            .clone();
        second.edge_id = "N0053-N0048".into();
        second.end_node_id = "N0048".into();
        l.edges.push(second);
        let map = compute(&lif, &types, &MapOptions::default()).expect("map");
        assert!(cases(&lif, &types, &map).iter().all(|c| c.place != "N0053"));
    }
}
