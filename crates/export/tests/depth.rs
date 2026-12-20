//! The depth look (the `depth` key of the movie file, and `Renderer::set_depth`): soft
//! shadows and bevelled edges, seen straight from above.

use botsim_export::{Renderer, Roads, movie_file};
use botsim_record::{
    GeometryKind, LayoutLine, NodeRecord, Outline, RobotRecord, RouteRecord, ShapeRecord,
    SnapshotLine, StaticShape, StatusRecord, Vertex,
};
use tiny_skia::Pixmap;

/// A rack of 4 m × 2 m in the middle of a hall of 20 m × 10 m.
fn hall() -> LayoutLine {
    let node = |id: &str, x: f64, y: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y,
    };
    let corner = |x: f64, y: f64| Vertex { x, y };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0, 0.0), node("B", 20.0, 10.0)],
        edges: vec![],
        geometry: vec![StaticShape {
            id: None,
            map: 0,
            kind: GeometryKind::Rack,
            shape: Outline::Polygon,
            vertices: vec![
                corner(8.0, 4.0),
                corner(12.0, 4.0),
                corner(12.0, 6.0),
                corner(8.0, 6.0),
            ],
            label: None,
            label_angle: None,
            label_size: None,
            image: None,
        }],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn renderer(depth: bool) -> Renderer {
    let mut renderer = Renderer::new(&hall(), 0, 800, 400).unwrap();
    renderer.set_depth(depth);
    renderer
}

/// The brightness of the pixel at a world point.
fn brightness(renderer: &Renderer, picture: &Pixmap, x: f64, y: f64) -> u32 {
    let (px, py) = renderer.view().to_px(x, y);
    let pixel = picture.pixel(px as u32, py as u32).unwrap();
    pixel.red() as u32 + pixel.green() as u32 + pixel.blue() as u32
}

const WHITE: u32 = 3 * 255;

#[test]
fn a_rack_casts_a_shadow_to_the_lower_right_only() {
    let (flat, deep) = (renderer(false), renderer(true));
    let (a, b) = (flat.empty_frame(), deep.empty_frame());
    assert_eq!(brightness(&flat, &a, 12.1, 5.0), WHITE);
    assert!(
        brightness(&deep, &b, 12.1, 5.0) < WHITE,
        "right of the rack"
    );
    assert!(brightness(&deep, &b, 10.0, 3.9) < WHITE, "below the rack");
    assert_eq!(brightness(&deep, &b, 7.6, 5.0), WHITE, "left of the rack");
    assert_eq!(brightness(&deep, &b, 10.0, 6.4), WHITE, "above the rack");
}

#[test]
fn a_rack_is_lit_upper_left_and_dark_lower_right() {
    let deep = renderer(true);
    let picture = deep.empty_frame();
    let middle = brightness(&deep, &picture, 10.0, 5.0);
    // 0.08 m inside a side: past the outline, inside the bevel
    assert!(brightness(&deep, &picture, 8.08, 5.0) > middle);
    assert!(brightness(&deep, &picture, 11.92, 5.0) < middle);
}

#[test]
fn depth_turned_off_again_gives_the_flat_picture_back() {
    let flat = renderer(false).empty_frame();
    let mut back = renderer(true);
    back.set_depth(false);
    assert_eq!(back.empty_frame().data(), flat.data());
}

#[test]
fn every_style_of_roads_has_the_depth() {
    for roads in [Roads::Lines, Roads::Off] {
        let mut deep = renderer(false);
        deep.set_roads(roads);
        deep.set_depth(true);
        let picture = deep.empty_frame();
        assert!(brightness(&deep, &picture, 12.1, 5.0) < WHITE, "{roads:?}");
    }
}

#[test]
fn a_robot_casts_a_shadow() {
    let robot = RobotRecord {
        id: "r".into(),
        map: 0,
        x: 4.0,
        y: 5.0,
        heading: 0.0,
        shape: ShapeRecord::Rect([0.0, 0.0, 0.8, 0.5]),
        status: StatusRecord::Driving,
        speed: 0.0,
        order: String::new(),
        job: false,
        last_node: None,
        released: RouteRecord::default(),
        planned: RouteRecord::default(),
        charge: None,
        charging: false,
        waiting: None,
    };
    let snapshot = SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![robot],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    };
    let deep = renderer(true);
    let picture = deep.frame(&snapshot);
    assert!(brightness(&deep, &picture, 4.9, 5.0) < WHITE);
    // (the body begins at 3.2 m; the soft edge of the shadow reaches a little past it)
    assert_eq!(brightness(&deep, &picture, 2.6, 5.0), WHITE);
}

/// A tiny picture, and a robot and a rack far outside it: nothing to draw, no failure.
#[test]
fn a_tiny_picture_does_not_fail() {
    for size in [1, 2, 3] {
        let mut renderer = Renderer::new(&hall(), 0, size, size).unwrap();
        renderer.set_depth(true);
        renderer.empty_frame();
    }
}

#[test]
fn the_name_and_roads_keys_have_defaults_and_reject_other_values() {
    let plain = movie_file::parse("").unwrap();
    assert!(plain.name);
    assert_eq!(plain.roads, Roads::Arrows);
    let set = movie_file::parse("name = false\nroads = \"lines\"").unwrap();
    assert!(!set.name);
    assert_eq!(set.roads, Roads::Lines);
    assert_eq!(
        movie_file::parse("roads = \"off\"").unwrap().roads,
        Roads::Off
    );
    for (text, message) in [
        ("name = 0", "name must be true or false"),
        ("roads = \"dots\"", "not \"dots\""),
        ("roads = true", "not a boolean"),
    ] {
        let error = movie_file::parse(text).unwrap_err();
        assert!(error.contains(message), "{error}");
    }
}

#[test]
fn the_depth_key_is_off_by_default_and_takes_true_or_false() {
    assert!(!movie_file::parse("").unwrap().depth);
    assert!(movie_file::parse("depth = true").unwrap().depth);
    assert!(!movie_file::parse("depth = false").unwrap().depth);
    let error = movie_file::parse("depth = 1").unwrap_err();
    assert!(error.contains("depth must be true or false"), "{error}");
}
