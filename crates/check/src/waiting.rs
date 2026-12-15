//! Check: can every robot type reach a waiting place?
//!
//! The scenario names waiting places (the `wait_nodes` of kept-clear areas and the
//! `[waiting]` section). An idle robot is sent to a free one. A robot type whose
//! allowed edges lead to none of them is never sent: it stays where its last job
//! ended, on a rack or a lane, until the next job. The check counts a place as
//! reachable if it is in the type's biggest connected set (`reach`), so a robot can
//! get there and out again.

use std::collections::HashSet;

use crate::finding::{Finding, Level};
use crate::places::LayoutIndex;
use crate::reach::{Analysis, TypeRef};

const CHECK: &str = "waiting";

/// A warning if the scenario has waiting places and none of them is in the main
/// connected set of the type `t` (analysis `a`). Waiting places that the layout
/// does not have are not this check's business.
pub fn check(
    lif: &vdma_lif::Lif,
    a: &Analysis,
    t: &TypeRef,
    waiting: &HashSet<String>,
) -> Vec<Finding> {
    let mut names: Vec<&str> = Vec::new();
    let mut places = Vec::new();
    for layout in lif.origins.iter().flat_map(|o| &o.layouts) {
        let here: Vec<&str> = layout
            .nodes
            .iter()
            .map(|n| n.node_id.as_str())
            .filter(|id| waiting.contains(*id))
            .collect();
        for id in &here {
            if a.graph.node_idx(id).is_some_and(|i| a.node_in_main(i)) {
                return Vec::new();
            }
        }
        places.extend(LayoutIndex::new(layout).nodes(here.iter().copied()));
        names.extend(here);
    }
    if names.is_empty() {
        return Vec::new();
    }
    let count = names.len();
    vec![
        Finding::new(
            Level::Warning,
            CHECK,
            format!(
                "none of the {count} waiting places can be reached by {}: its idle robots are never sent to one and stay where their last job ended",
                t.name
            ),
        )
        .robot(&t.name)
        .with_places(places)
        .with_ids(names),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_model::spec::Kinematics;
    use vdma_lif::Lif;

    /// A ring A B C D that X1 may drive, and a node W with a road to and from C that
    /// only Y2 may drive.
    fn lif() -> Lif {
        let x = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]}"#;
        let y = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"Y2"}]}"#;
        let node = |id: &str, px: f64, py: f64, ty: &str| {
            format!(
                r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{px},"y":{py}}},"mobileRobotTypeNodeProperties":[{ty}]}}"#
            )
        };
        let edge = |id: &str, a: &str, b: &str, ty: &str| {
            format!(
                r#"{{"edgeId":"{id}","startNodeId":"{a}","endNodeId":"{b}","mobileRobotTypeEdgeProperties":[{ty}]}}"#
            )
        };
        let nodes = [
            node("A", 0.0, 0.0, x),
            node("B", 10.0, 0.0, x),
            node("C", 10.0, 10.0, x),
            node("D", 0.0, 10.0, x),
            node("W", 20.0, 10.0, y),
        ];
        let edges = [
            edge("AB", "A", "B", x),
            edge("BC", "B", "C", x),
            edge("CD", "C", "D", x),
            edge("DA", "D", "A", x),
            edge("CW", "C", "W", y),
            edge("WC", "W", "C", y),
        ];
        serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"x","creator":"t","exportTimestamp":"2026-01-01T00:00:00Z","lifVersion":"1.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1","nodes":[{}],"edges":[{}]}}]}}]}}"#,
            nodes.join(","),
            edges.join(",")
        ))
        .expect("test LIF parses")
    }

    fn run(waiting: &[&str]) -> Vec<Finding> {
        let lif = lif();
        let t = TypeRef::test_rect("ACME/X1", Kinematics::Differential, 1.0, 0.6);
        let a = crate::reach::analyze(&lif, &t).expect("analysis");
        let waiting: HashSet<String> = waiting.iter().map(|s| s.to_string()).collect();
        check(&lif, &a, &t, &waiting)
    }

    #[test]
    fn a_type_with_no_road_to_any_waiting_place_is_warned() {
        let f = run(&["W"]);
        assert_eq!(f.len(), 1);
        assert_eq!(f[0].level, Level::Warning);
        assert_eq!(f[0].ids, ["W"]);
        assert_eq!(f[0].robot_type.as_deref(), Some("ACME/X1"));
        assert!(
            f[0].text.starts_with("none of the 1 waiting"),
            "{}",
            f[0].text
        );
        assert_eq!(f[0].places.len(), 1);
    }

    #[test]
    fn one_place_it_can_reach_is_enough() {
        assert!(run(&["W", "D"]).is_empty());
    }

    #[test]
    fn no_waiting_places_or_none_in_the_layout_is_no_finding() {
        assert!(run(&[]).is_empty());
        assert!(run(&["Z"]).is_empty());
    }
}
