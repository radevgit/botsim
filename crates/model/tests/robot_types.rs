//! Per-robot-type properties of the LIF (S55) in the graph. What they mean for a
//! robot is tested in `botsim-sim`.

use botsim_model::graph::{Graph, GraphError, Rotation};
use vdma_lif::Lif;

const X1: (&str, &str) = ("ACME", "X1");
const Y2: (&str, &str) = ("ACME", "Y2");

fn types(list: &[(&str, &str)]) -> String {
    let t: Vec<String> = list
        .iter()
        .map(|(m, s)| format!(r#"{{"manufacturer":"{m}","seriesName":"{s}"}}"#))
        .collect();
    format!("[{}]", t.join(","))
}

/// A layout A(0,0) – B(10,0) – C(20,0). Nodes A and B allow both types, node C
/// only X1. Edge A-B allows both types, with `y2_speed` for Y2; edge B-C only X1.
fn layout(y2_speed: Option<f64>) -> Result<Graph, GraphError> {
    let node = |id: &str, x: f64, allowed: &[(&str, &str)]| {
        format!(
            r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":0.0}},
            "mobileRobotTypeNodeProperties":[{{"mobileRobotTypes":{}}}]}}"#,
            types(allowed)
        )
    };
    let speed = y2_speed.map_or(String::new(), |v| format!(r#","maximumSpeed":{v}"#));
    let json = format!(
        r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-21T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[{},{},{}],
        "edges":[
          {{"edgeId":"A-B","startNodeId":"A","endNodeId":"B","mobileRobotTypeEdgeProperties":[
            {{"mobileRobotTypes":{},"orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]}},
            {{"mobileRobotTypes":{},"orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]{speed}}}]}},
          {{"edgeId":"B-C","startNodeId":"B","endNodeId":"C","mobileRobotTypeEdgeProperties":[
            {{"mobileRobotTypes":{},"orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]}}]}}
        ]}}]}}]}}"#,
        node("A", 0.0, &[X1, Y2]),
        node("B", 10.0, &[X1, Y2]),
        node("C", 20.0, &[X1]),
        types(&[X1]),
        types(&[Y2]),
        types(&[X1]),
    );
    let lif: Lif = serde_json::from_str(&json).unwrap();
    Graph::from_lif(&lif)
}

#[test]
fn the_graph_knows_which_types_may_use_what_and_the_speed_limits() {
    let g = layout(Some(0.5)).unwrap();
    let (a, c) = (g.node_idx("A").unwrap(), g.node_idx("C").unwrap());
    let (ab, bc) = (g.edge_idx("A-B").unwrap(), g.edge_idx("B-C").unwrap());

    let x1 = g.type_idx(X1.0, X1.1);
    let y2 = g.type_idx(Y2.0, Y2.1);
    assert_ne!(x1, y2);

    assert!(g.node_allows(a, x1) && g.node_allows(a, y2));
    assert!(g.node_allows(c, x1) && !g.node_allows(c, y2));
    // a type that is not listed at all
    let (z9, other) = (g.type_idx("ACME", "Z9"), g.type_idx("Other", "X1"));
    assert!(!g.node_allows(a, z9) && !g.node_allows(a, other));
    assert_eq!(g.type_key(z9), None);
    assert_eq!(g.type_key(y2).map(|k| k.1.as_str()), Some(Y2.1));

    assert!(g.edge_allows(ab, x1) && g.edge_allows(ab, y2));
    assert!(g.edge_allows(bc, x1) && !g.edge_allows(bc, y2));

    assert_eq!(g.edge_max_speed(ab, x1), None);
    assert_eq!(g.edge_max_speed(ab, y2), Some(0.5));
    assert_eq!(g.edge_max_speed(bc, y2), None, "not allowed: no entry");

    // for a type that is not listed, the layout has no rule: any rotation, and
    // the straight line between the nodes
    assert!(!g.edge_allows(ab, z9));
    assert_eq!(g.edge_max_speed(ab, z9), None);
    assert_eq!(g.edge_rotation(ab, z9), (Rotation::Both, Rotation::Both));
    assert_eq!(g.edge_travel_length(ab, z9), g.edges[ab].length);
    assert!(g.edge_path(ab, z9).is_straight());
}

#[test]
fn a_maximum_speed_of_zero_or_less_is_refused_when_the_layout_is_read() {
    for v in [0.0, -1.0] {
        let e = layout(Some(v)).unwrap_err();
        assert_eq!(e, GraphError::BadMaximumSpeed { edge: "A-B".into() });
        assert!(e.to_string().contains("A-B"));
    }
}
