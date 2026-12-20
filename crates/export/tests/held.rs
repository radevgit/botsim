//! The held road of the renderer (C1a): off at first, only the held nodes and edges
//! of the floor are drawn, bad indices are left out, and with a robot selected its
//! own held road is the strong one.

use botsim_export::Renderer;
use botsim_record::{
    EdgeRecord, GeometryFile, LayoutLine, NodeRecord, ReservationRecord, RobotRecord, RouteRecord,
    ShapeRecord, SnapshotLine, StatusRecord,
};
use tiny_skia::Pixmap;

const W: u32 = 1920;
const H: u32 = 1080;

fn node(id: &str, x: f64, y: f64) -> NodeRecord {
    NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y,
    }
}

fn edge(id: &str, start: usize, end: usize) -> EdgeRecord {
    EdgeRecord {
        id: id.into(),
        start,
        end,
        length: 10.0,
        map_transition: false,
        paths: vec![],
        corridors: vec![],
    }
}

/// The corridor A - B - C of the corridor_deadlock scenario, two-way edges, with its
/// geometry; a second, empty map "N".
/// Edges: 0 = A-B, 1 = B-A, 2 = B-C, 3 = C-B.
fn corridor() -> LayoutLine {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../scenarios/corridor/corridor_deadlock.geometry.json"
    );
    let geometry = GeometryFile::load(std::path::Path::new(path)).unwrap();
    LayoutLine {
        version: 1,
        maps: vec!["M".into(), "N".into()],
        nodes: vec![
            node("A", 0.0, 0.0),
            node("B", 10.0, 0.0),
            node("C", 20.0, 0.0),
        ],
        edges: vec![
            edge("A-B", 0, 1),
            edge("B-A", 1, 0),
            edge("B-C", 1, 2),
            edge("C-B", 2, 1),
        ],
        geometry: Vec::new(),
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
    .with_geometry(&geometry)
    .unwrap()
}

/// A robot of the fleet, off the picture, on floor 0.
fn robot(id: &str) -> RobotRecord {
    RobotRecord {
        id: id.into(),
        map: 0,
        x: -50.0,
        y: 50.0,
        heading: 0.0,
        shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
        status: StatusRecord::Idle,
        speed: 0.0,
        order: String::new(),
        job: false,
        last_node: None,
        released: RouteRecord::default(),
        planned: RouteRecord::default(),
        charge: None,
        charging: false,
        waiting: None,
    }
}

fn snapshot(robots: Vec<RobotRecord>, reservations: Vec<ReservationRecord>) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time: 0.0,
        robots,
        reservations,
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// Robot 0 holds node B and edge A-B; robot 1 holds edge B-C.
fn held() -> Vec<ReservationRecord> {
    vec![
        ReservationRecord {
            robot: 0,
            nodes: vec![1],
            edges: vec![0],
        },
        ReservationRecord {
            robot: 1,
            nodes: vec![],
            edges: vec![2],
        },
    ]
}

/// The pixel at world point (x, y) of the picture, as RGBA.
fn at(renderer: &Renderer, pixmap: &Pixmap, x: f64, y: f64) -> [u8; 4] {
    let (px, py) = renderer.view().to_px(x, y);
    let i = (py as usize * pixmap.width() as usize + px as usize) * 4;
    pixmap.data()[i..i + 4].try_into().unwrap()
}

#[test]
fn off_at_first_and_then_the_picture_without_reservations() {
    let layout = corridor();
    let renderer = Renderer::new(&layout, 0, W, H).unwrap();
    let plain = renderer.frame(&snapshot(vec![], vec![]));
    let with = renderer.frame(&snapshot(vec![], held()));
    assert_eq!(with.data(), plain.data(), "the held road is off at first");
}

#[test]
fn on_it_draws_the_held_edge_and_leaves_the_others() {
    let layout = corridor();
    let mut renderer = Renderer::new(&layout, 0, W, H).unwrap();
    let off = renderer.frame(&snapshot(vec![], held()));
    renderer.set_held(true);
    let on = renderer.frame(&snapshot(vec![], held()));
    assert_ne!(on.data(), off.data());
    // the middle of A-B is held by robot 0 and the middle of B-C by robot 1
    assert_ne!(at(&renderer, &on, 5.0, 0.0), at(&renderer, &off, 5.0, 0.0));
    assert_ne!(
        at(&renderer, &on, 15.0, 0.0),
        at(&renderer, &off, 15.0, 0.0)
    );
}

#[test]
fn held_road_of_another_floor_or_out_of_range_is_left_out() {
    let mut layout = corridor();
    let mut renderer = Renderer::new(&layout, 0, W, H).unwrap();
    let off = renderer.frame(&snapshot(vec![], vec![]));
    renderer.set_held(true);
    // an edge and a node that the layout does not have: nothing, and no panic
    let bad = renderer.frame(&snapshot(
        vec![],
        vec![ReservationRecord {
            robot: 0,
            nodes: vec![99],
            edges: vec![99],
        }],
    ));
    assert_eq!(bad.data(), off.data());
    // C is on the other floor: node C and edge B-C are not drawn on this one
    layout.nodes[2].map = 1;
    let mut on_this_floor = Renderer::new(&layout, 0, W, H).unwrap();
    on_this_floor.set_held(true);
    let plain = Renderer::new(&layout, 0, W, H).unwrap();
    let only_c = snapshot(
        vec![],
        vec![ReservationRecord {
            robot: 1,
            nodes: vec![2],
            edges: vec![2],
        }],
    );
    assert_eq!(
        on_this_floor.frame(&only_c).data(),
        plain.frame(&snapshot(vec![], vec![])).data()
    );
}

#[test]
fn with_a_robot_selected_its_held_road_is_drawn_over_the_others() {
    let layout = corridor();
    let mut renderer = Renderer::new(&layout, 0, W, H).unwrap();
    renderer.set_held(true);
    let robots = vec![robot("ACME/R-1"), robot("ACME/R-2")];
    let snap = snapshot(robots, held());
    let none = renderer.frame_selected(&snap, None);
    let first = renderer.frame_selected(&snap, Some("ACME/R-1"));
    let second = renderer.frame_selected(&snap, Some("ACME/R-2"));
    // robot 0's own road (A-B) is the same full colour with and without a selection
    assert_eq!(
        at(&renderer, &first, 5.0, 0.0),
        at(&renderer, &none, 5.0, 0.0)
    );
    // the others are faded while a robot is selected, and the pictures differ
    assert_ne!(
        at(&renderer, &first, 15.0, 0.0),
        at(&renderer, &none, 15.0, 0.0)
    );
    assert_ne!(
        at(&renderer, &second, 5.0, 0.0),
        at(&renderer, &none, 5.0, 0.0)
    );
    // with the robot selected, its own road is strong: the picture is not the same
    assert_ne!(first.data(), none.data());
}
