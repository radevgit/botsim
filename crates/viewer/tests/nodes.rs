use std::collections::HashMap;

use botsim_export::View;
use botsim_record::{
    LayoutLine, NodeRecord, ReservationRecord, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine,
    StatusRecord,
};
use botsim_viewer::{NODE_PICK_PX, find_node, node_info, node_number, pick_node};

/// 50 pixels per metre, the world point (0, 0) in the middle of a 1000 × 600 image.
fn view() -> View {
    View {
        width: 1000,
        height: 600,
        scale: 50.0,
        centre: (0.0, 0.0),
    }
}

fn node(id: &str, map: usize, x: f64, y: f64) -> NodeRecord {
    NodeRecord {
        id: id.into(),
        map,
        x,
        y,
    }
}

fn click(view: &View, x: f64, y: f64) -> (f32, f32) {
    view.to_px(x, y)
}

#[test]
fn a_click_on_a_node_picks_it() {
    let nodes = [node("N000", 0, 1.0, 0.0), node("N001", 0, -2.0, 1.0)];
    let v = view();
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.0, 0.0)), Some(0));
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, -2.0, 1.0)), Some(1));
}

#[test]
fn of_two_nodes_the_nearer_one_is_picked() {
    // 0.1 m (5 px) apart: a click on the first is nearer to it
    let nodes = [node("N000", 0, 1.0, 0.0), node("N001", 0, 1.1, 0.0)];
    let v = view();
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.0, 0.0)), Some(0));
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.1, 0.0)), Some(1));
}

#[test]
fn at_the_same_distance_the_lower_index_is_picked() {
    let nodes = [node("N000", 0, 1.0, 0.0), node("N001", 0, 1.0, 0.0)];
    let v = view();
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.0, 0.0)), Some(0));
}

#[test]
fn a_click_outside_the_tolerance_picks_nothing() {
    let nodes = [node("N000", 0, 1.0, 0.0)];
    let v = view();
    // NODE_PICK_PX (10) pixels is 0.2 m at 50 pixels per metre
    assert_eq!(NODE_PICK_PX, 10.0);
    assert_eq!(
        pick_node(&nodes, 0, &v, click(&v, 1.0 + 0.18, 0.0)),
        Some(0)
    );
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.0 + 0.22, 0.0)), None);
}

#[test]
fn nodes_of_another_floor_are_not_picked() {
    let nodes = [node("N000", 1, 1.0, 0.0)];
    let v = view();
    assert_eq!(pick_node(&nodes, 0, &v, click(&v, 1.0, 0.0)), None);
    assert_eq!(pick_node(&nodes, 1, &v, click(&v, 1.0, 0.0)), Some(0));
}

#[test]
fn a_node_number_is_read_with_or_without_the_n() {
    assert_eq!(node_number("N466"), Some(466));
    assert_eq!(node_number("n466"), Some(466));
    assert_eq!(node_number("466"), Some(466));
    assert_eq!(node_number("  N466 "), Some(466));
}

#[test]
fn bad_input_is_no_node_number() {
    for text in ["", "N", "bad", "N4x", "4 66", "-3", "N-3"] {
        assert_eq!(node_number(text), None, "{text:?}");
    }
    // far too big for a number: no node either, and no panic
    assert_eq!(node_number("N99999999999999999999999999"), None);
}

fn layout() -> LayoutLine {
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("N000", 0, 0.0, 0.0), node("N466", 0, 4.0, 3.0)],
        edges: vec![],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

#[test]
fn a_typed_id_finds_its_node_by_id_or_by_number() {
    let l = layout();
    assert_eq!(find_node(&l, "N466"), Some(1));
    assert_eq!(find_node(&l, "n466"), Some(1));
    assert_eq!(find_node(&l, "466"), Some(1));
    assert_eq!(find_node(&l, " N000 "), Some(0));
}

#[test]
fn an_unknown_or_bad_id_finds_no_node() {
    let l = layout();
    assert_eq!(find_node(&l, "N999"), None);
    assert_eq!(find_node(&l, "bad input"), None);
    assert_eq!(find_node(&l, ""), None);
}

fn robot(id: &str, released: Vec<usize>, planned: Vec<usize>) -> RobotRecord {
    RobotRecord {
        id: id.into(),
        map: 0,
        x: 0.0,
        y: 0.0,
        heading: 0.0,
        shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
        status: StatusRecord::Driving,
        speed: 0.0,
        order: String::new(),
        job: false,
        last_node: None,
        released: RouteRecord {
            nodes: released,
            edges: vec![],
        },
        planned: RouteRecord {
            nodes: planned,
            edges: vec![],
        },
        charge: None,
        charging: false,
        waiting: None,
    }
}

fn snapshot() -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![
            robot("ACME/R-1", vec![0, 1], vec![2]),
            robot("ACME/R-2", vec![], vec![]),
        ],
        // robot 0 holds node 1 (and 0)
        reservations: vec![ReservationRecord {
            robot: 0,
            nodes: vec![0, 1],
            edges: vec![],
        }],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

#[test]
fn the_node_info_says_who_holds_it_and_whose_released_route_it_is_on() {
    let l = layout();
    let kinds = HashMap::from([("N466".to_string(), "charger, Charger 1".to_string())]);
    let info = node_info(&l, &snapshot(), &kinds, 1).expect("node 1 exists");
    assert_eq!(info.id, "N466");
    assert_eq!((info.x, info.y), (4.0, 3.0));
    assert_eq!(info.map, "M");
    assert_eq!(info.station.as_deref(), Some("charger, Charger 1"));
    assert_eq!(info.held_by, vec!["ACME/R-1".to_string()]);
    assert_eq!(info.released_by, vec!["ACME/R-1".to_string()]);
}

#[test]
fn a_node_past_the_layout_has_no_info_and_a_plain_node_has_no_station() {
    let l = layout();
    let kinds = HashMap::new();
    // the layout has nodes 0 and 1 only: no info for node 2
    assert!(node_info(&l, &snapshot(), &kinds, 2).is_none());
    let info = node_info(&l, &snapshot(), &kinds, 0).expect("node 0 exists");
    assert_eq!(info.station, None);
    assert_eq!(info.held_by, vec!["ACME/R-1".to_string()]);
}
