//! Z1: the header of a recording lists the areas of the scenario, with their kind and the
//! positions of their nodes; a recording without the list shows no zones.

use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

use botsim::recorder::Recorder;
use botsim_model::area::{Area, AreaPolygon};
use botsim_model::graph::Graph;
use botsim_record::{AreaRecord, LayoutLine};
use botsim_sim::observer::Observer;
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

/// An area of the first two nodes of the graph.
fn bays() -> Area {
    Area {
        nodes: vec![0, 1],
        polygons: Vec::new(),
        factor: 3.0,
        keep_clear: true,
        wait_nodes: Vec::new(),
    }
}

/// A writer whose bytes stay readable after the recorder has taken it.
#[derive(Clone, Default)]
struct Bytes(Rc<RefCell<Vec<u8>>>);

impl Write for Bytes {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_record_has_the_kind_factor_and_node_positions_of_its_area() {
    let graph = two_floors();
    let record = AreaRecord::new("bays", &bays(), &graph).unwrap();
    assert_eq!(record.name, "bays");
    assert!(record.keep_clear, "the kind: kept clear");
    assert_eq!(record.factor, 3.0);
    assert_eq!(record.nodes.len(), 2);
    for (node, index) in record.nodes.iter().zip([0usize, 1]) {
        let graph_node = &graph.nodes[index];
        assert_eq!(node.id, graph_node.id);
        assert_eq!(node.map, graph_node.map);
        assert_eq!((node.x, node.y), (graph_node.x, graph_node.y));
    }
}

#[test]
fn a_route_cost_area_is_recorded_as_not_kept_clear() {
    let graph = two_floors();
    let area = Area {
        keep_clear: false,
        factor: 2.0,
        ..bays()
    };
    let record = AreaRecord::new("charging", &area, &graph).unwrap();
    assert!(!record.keep_clear);
    assert_eq!(record.factor, 2.0);
}

#[test]
fn the_header_line_of_a_recording_lists_each_area() {
    let graph = two_floors();
    let out = Bytes::default();
    let (recorder, handle) = Recorder::new(out.clone());
    let areas = vec![AreaRecord::new("bays", &bays(), &graph).unwrap()];
    let mut recorder = recorder.with_areas(areas);
    recorder.on_layout(&graph);
    handle.finish().unwrap();
    let text = String::from_utf8(out.0.borrow().clone()).unwrap();
    let first = text.lines().next().unwrap();
    let line: LayoutLine = serde_json::from_str(first).unwrap();
    assert_eq!(line.areas.len(), 1);
    assert_eq!(line.areas[0].name, "bays");
    assert_eq!(line.areas[0].nodes[0].id, graph.nodes[0].id);
}

#[test]
fn an_old_layout_line_without_areas_loads_and_shows_none() {
    let graph = two_floors();
    let line = LayoutLine::from_graph(&graph);
    let text = serde_json::to_string(&line).unwrap();
    assert!(
        !text.contains("areas"),
        "no areas, no field in the line: {text}"
    );
    let old: LayoutLine = serde_json::from_str(&text).unwrap();
    assert!(old.areas.is_empty());
}

#[test]
fn a_layout_line_with_areas_round_trips() {
    let graph = two_floors();
    let line = LayoutLine::from_graph(&graph)
        .with_areas(vec![AreaRecord::new("bays", &bays(), &graph).unwrap()]);
    let text = serde_json::to_string(&line).unwrap();
    let back: LayoutLine = serde_json::from_str(&text).unwrap();
    assert_eq!(back, line);
}

#[test]
fn an_area_with_a_node_that_is_not_in_the_layout_is_an_error_not_a_panic() {
    let graph = two_floors();
    let area = Area {
        nodes: vec![graph.nodes.len() + 5],
        ..bays()
    };
    let error = AreaRecord::new("lost", &area, &graph).unwrap_err();
    assert!(error.contains("lost"), "{error}");
    assert!(error.contains("is not in the layout"), "{error}");
}

#[test]
fn the_recording_carries_the_polygons_of_an_area() {
    let graph = two_floors();
    let area = Area {
        polygons: vec![AreaPolygon {
            map: 0,
            corners: vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)],
        }],
        ..bays()
    };
    let record = AreaRecord::new("strip", &area, &graph).unwrap();
    assert_eq!(record.polygons.len(), 1);
    assert_eq!(record.polygons[0].map, 0);
    assert_eq!(
        record.polygons[0].corners,
        vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]
    );
}
