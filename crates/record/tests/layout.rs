use botsim_model::graph::{Graph, GraphError};
use botsim_record::{FORMAT_VERSION, LayoutLine};
use vdma_lif::Lif;

fn two_floors() -> Graph {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../scenarios/two_floors/two_floors.lif.json"
    ))
    .unwrap();
    let lif: Lif = serde_json::from_str(&text).unwrap();
    Graph::from_lif(&lif).unwrap()
}

#[test]
fn layout_line_copies_the_graph() {
    let graph = two_floors();
    let line = LayoutLine::from_graph(&graph);
    assert_eq!(line.version, FORMAT_VERSION);
    assert_eq!(line.maps, graph.maps);
    assert_eq!(line.nodes.len(), graph.nodes.len());
    assert_eq!(line.edges.len(), graph.edges.len());
    assert!(line.maps.len() >= 2);
    assert!(line.edges.iter().any(|e| e.map_transition));
}

#[test]
fn layout_line_json_round_trip() {
    let line = LayoutLine::from_graph(&two_floors());
    let text = serde_json::to_string(&line).unwrap();
    assert!(!text.contains('\n'), "one line");
    assert!(
        text.starts_with(r#"{"type":"layout","version":2,"#),
        "{text}"
    );
    let back: LayoutLine = serde_json::from_str(&text).unwrap();
    assert_eq!(back, line);
}

/// 2026-12-12T07:00:00Z
const SEVEN_O_CLOCK_MS: i64 = 1_797_058_800_000;

#[test]
fn the_start_of_the_run_is_optional_in_the_line() {
    let plain = LayoutLine::from_graph(&two_floors());
    let text = serde_json::to_string(&plain).unwrap();
    assert!(!text.contains("start_unix_ms"), "{text}");
    assert_eq!(serde_json::from_str::<LayoutLine>(&text).unwrap(), plain);

    let started = plain.with_start(SEVEN_O_CLOCK_MS);
    let text = serde_json::to_string(&started).unwrap();
    assert!(text.contains(r#""start_unix_ms":1797058800000"#), "{text}");
    assert_eq!(serde_json::from_str::<LayoutLine>(&text).unwrap(), started);
}

#[test]
fn the_clock_shows_the_time_of_day() {
    let line = LayoutLine::from_graph(&two_floors()).with_start(SEVEN_O_CLOCK_MS);
    let hour = 3600.0;
    assert_eq!(line.clock_seconds(0.0), 7.0 * hour);
    assert_eq!(line.clock_seconds(4.0 * hour), 11.0 * hour);
    // past midnight the clock starts again
    assert_eq!(line.clock_seconds(18.0 * hour), hour);
    assert_eq!(line.run_seconds(11.0 * hour), 4.0 * hour);
    assert_eq!(line.run_seconds(hour), 18.0 * hour);
    // what is not a time stays as it is
    assert_eq!(line.clock_seconds(-1.0), -1.0);
    assert!(line.clock_seconds(f64::NAN).is_nan());

    let plain = LayoutLine::from_graph(&two_floors());
    assert_eq!(plain.clock_seconds(100_000.0), 100_000.0);
    assert_eq!(plain.run_seconds(100.0), 100.0);
}

/// One edge with a corridor for type X1.
fn corridor_lif(left: f64) -> Lif {
    let node = |id: &str, x: f64| {
        format!(
            r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":0.0}},
            "mobileRobotTypeNodeProperties":[{{"mobileRobotTypes":[{{"manufacturer":"ACME","seriesName":"X1"}}]}}]}}"#
        )
    };
    let text = format!(
        r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-21T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[{},{}],
        "edges":[{{"edgeId":"A-B","startNodeId":"A","endNodeId":"B","mobileRobotTypeEdgeProperties":[
          {{"mobileRobotTypes":[{{"manufacturer":"ACME","seriesName":"X1"}}],"orientationType":"TANGENTIAL",
          "corridor":{{"maximumLeftWidth":{left},"maximumRightWidth":0.7}}}}]}}]}}]}}]}}"#,
        node("A", 0.0),
        node("B", 10.0)
    );
    serde_json::from_str(&text).unwrap()
}

#[test]
fn the_line_carries_the_corridors_of_the_layout() {
    let line = LayoutLine::from_graph(&Graph::from_lif(&corridor_lif(1.5)).unwrap());
    let c = &line.edges[0].corridors;
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].types, ["ACME/X1"]);
    assert_eq!((c[0].left, c[0].right), (1.5, 0.7));
    let text = serde_json::to_string(&line).unwrap();
    assert_eq!(serde_json::from_str::<LayoutLine>(&text).unwrap(), line);

    // without a corridor nothing is written, as in an older recording
    let plain = LayoutLine::from_graph(&two_floors());
    let text = serde_json::to_string(&plain).unwrap();
    assert!(!text.contains("corridors"), "{text}");

    let e = Graph::from_lif(&corridor_lif(-0.1)).unwrap_err();
    assert_eq!(e, GraphError::BadCorridor { edge: "A-B".into() });
}
