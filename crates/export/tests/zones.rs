//! Z1: the areas of the scenario drawn as light discs (the `zones` key of the movie file,
//! and `Renderer::set_zones`): a kept-clear area has one tint, an area whose edges cost more
//! another, an area with neither is not drawn, and the key is off by default.

use botsim_export::{Renderer, movie_file};
use botsim_record::{AreaNodeRecord, AreaRecord, LayoutLine, NodeRecord, SnapshotLine};
use tiny_skia::Pixmap;

const W: u32 = 640;
const H: u32 = 360;

/// Two nodes, A at (0, 0) and B at (10, 0), on floor `M` (0).
fn corridor(areas: Vec<AreaRecord>) -> LayoutLine {
    let node = |id: &str, x: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0), node("B", 10.0)],
        edges: vec![],
        geometry: Vec::new(),
        robots: vec![],
        areas,
        start_unix_ms: None,
    }
}

/// An area of the nodes A and B (both on floor 0).
fn area(name: &str, keep_clear: bool, factor: f64) -> AreaRecord {
    let node = |id: &str, x: f64| AreaNodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    AreaRecord {
        name: name.into(),
        keep_clear,
        factor,
        nodes: vec![node("A", 0.0), node("B", 10.0)],
        polygons: Vec::new(),
    }
}

fn empty_snapshot() -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// The picture of the floor with no robots, with the zones on or off.
fn picture(layout: &LayoutLine, zones: bool) -> Pixmap {
    let mut renderer = Renderer::new(layout, 0, W, H).unwrap();
    renderer.set_zones(zones);
    renderer.frame(&empty_snapshot())
}

/// The pixels that are light blue (the keep-clear tint over white): blue well above red.
fn keep_clear_pixels(pixmap: &Pixmap) -> usize {
    pixmap
        .data()
        .chunks(4)
        .filter(|p| {
            let (r, g, b) = (i32::from(p[0]), i32::from(p[1]), i32::from(p[2]));
            b >= r + 25 && b >= g
        })
        .count()
}

/// The pixels that are light amber (the route-cost tint over white): red and green well
/// above blue.
fn route_cost_pixels(pixmap: &Pixmap) -> usize {
    pixmap
        .data()
        .chunks(4)
        .filter(|p| {
            let (r, g, b) = (i32::from(p[0]), i32::from(p[1]), i32::from(p[2]));
            r >= b + 25 && g >= b + 25
        })
        .count()
}

#[test]
fn zones_are_not_drawn_unless_the_key_is_on() {
    let layout = corridor(vec![area("bays", true, 1.0)]);
    assert_eq!(
        keep_clear_pixels(&picture(&layout, false)),
        0,
        "off: no zone"
    );
    assert!(
        keep_clear_pixels(&picture(&layout, true)) > 0,
        "on: the zone is drawn"
    );
}

#[test]
fn a_kept_clear_area_has_the_keep_clear_tint() {
    let layout = corridor(vec![area("bays", true, 1.0)]);
    let on = picture(&layout, true);
    assert!(keep_clear_pixels(&on) > 0);
    assert_eq!(route_cost_pixels(&on), 0);
}

#[test]
fn an_area_whose_edges_cost_more_has_the_route_cost_tint() {
    let layout = corridor(vec![area("charging", false, 3.0)]);
    let on = picture(&layout, true);
    assert!(route_cost_pixels(&on) > 0);
    assert_eq!(keep_clear_pixels(&on), 0);
}

#[test]
fn a_kept_clear_area_wins_over_its_route_cost() {
    let layout = corridor(vec![area("bays", true, 3.0)]);
    let on = picture(&layout, true);
    assert!(keep_clear_pixels(&on) > 0);
    assert_eq!(route_cost_pixels(&on), 0);
}

#[test]
fn an_area_with_neither_is_not_drawn() {
    let layout = corridor(vec![area("plain", false, 1.0)]);
    let on = picture(&layout, true);
    assert_eq!(keep_clear_pixels(&on), 0);
    assert_eq!(route_cost_pixels(&on), 0);
}

#[test]
fn a_layout_without_areas_shows_no_zones_when_the_key_is_on() {
    // an old recording has no areas (the field is missing): nothing to draw
    let layout = corridor(Vec::new());
    let on = picture(&layout, true);
    assert_eq!(keep_clear_pixels(&on), 0);
    assert_eq!(route_cost_pixels(&on), 0);
}

#[test]
fn an_area_on_another_floor_is_not_drawn_on_this_one() {
    let mut other = area("bays", true, 1.0);
    for node in &mut other.nodes {
        node.map = 1;
    }
    let mut layout = corridor(vec![other]);
    layout.maps.push("N".into());
    let on = picture(&layout, true);
    assert_eq!(keep_clear_pixels(&on), 0);
}

#[test]
fn the_zones_key_is_off_by_default_and_takes_true_or_false() {
    assert!(
        !movie_file::parse("").unwrap().zones,
        "off when the file gives no key"
    );
    assert!(movie_file::parse("zones = true").unwrap().zones);
    assert!(!movie_file::parse("zones = false").unwrap().zones);
}

#[test]
fn the_zones_key_with_a_value_of_the_wrong_type_is_an_error() {
    let error = movie_file::parse("zones = 1").unwrap_err();
    assert!(error.contains("zones must be true or false"), "{error}");
}
