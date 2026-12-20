//! V4 (drawing): a charging robot has the grey of an idle robot and the steady orange
//! border; an idle robot has no orange.

use botsim_export::{Renderer, palette};
use botsim_record::{
    EdgeRecord, LayoutLine, NodeRecord, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine,
    StatusRecord,
};
use tiny_skia::Pixmap;

const W: u32 = 640;
const H: u32 = 360;

fn corridor() -> LayoutLine {
    let node = |id: &str, x: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    let edge = |id: &str, start, end| EdgeRecord {
        id: id.into(),
        start,
        end,
        length: 10.0,
        map_transition: false,
        paths: vec![],
        corridors: vec![],
    };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0), node("B", 10.0)],
        edges: vec![edge("A-B", 0, 1), edge("B-A", 1, 0)],
        geometry: Vec::new(),
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

/// One robot standing at (5, 0) on the corridor, with `status`.
fn snapshot(status: StatusRecord) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![RobotRecord {
            id: "ACME/R-0".into(),
            map: 0,
            x: 5.0,
            y: 0.0,
            heading: 0.0,
            shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
            status,
            speed: 0.0,
            order: String::new(),
            job: false,
            last_node: None,
            released: RouteRecord::default(),
            planned: RouteRecord::default(),
            charge: None,
            charging: status == StatusRecord::Charging,
            waiting: None,
        }],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// How many pixels of the picture have exactly this colour (opaque).
fn pixels_of(pixmap: &Pixmap, [r, g, b]: [u8; 3]) -> usize {
    pixmap
        .data()
        .chunks(4)
        .filter(|p| *p == [r, g, b, 255])
        .count()
}

#[test]
fn a_charging_robot_has_the_idle_grey_as_its_fill() {
    assert_eq!(
        palette::status(StatusRecord::Charging),
        palette::status(StatusRecord::Idle)
    );
}

#[test]
fn a_charging_robot_has_the_orange_border_and_an_idle_one_has_none() {
    let renderer = Renderer::new(&corridor(), 0, W, H).unwrap();
    let charging = renderer.frame(&snapshot(StatusRecord::Charging));
    let idle = renderer.frame(&snapshot(StatusRecord::Idle));
    let orange = palette::CHARGING_BORDER;
    assert!(
        pixels_of(&charging, orange) > 0,
        "the charging robot has the orange border"
    );
    assert_eq!(pixels_of(&idle, orange), 0, "an idle robot has no orange");
}
