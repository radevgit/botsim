//! The labels of the geometry: a shape's `label` is written over the middle of its box, as
//! high as `label_size` metres, turned `label_angle` degrees counter-clockwise.

use botsim_export::{Clock, Renderer};
use botsim_record::{
    GeometryKind, LayoutLine, NodeRecord, Outline, SnapshotLine, StaticShape, Vertex,
};
use tiny_skia::Pixmap;

const W: u32 = 800;
const H: u32 = 400;

fn node(id: &str, x: f64, y: f64) -> NodeRecord {
    NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y,
    }
}

/// A floor 40 by 20 m (the corner nodes give the view its bounds) with one wide rack box in
/// the middle, which has the given label.
fn floor(label: Option<(&str, Option<f64>, Option<f64>)>) -> LayoutLine {
    let v = |x: f64, y: f64| Vertex { x, y };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0, 0.0), node("B", 40.0, 20.0)],
        edges: vec![],
        geometry: vec![StaticShape {
            id: Some("box".into()),
            map: 0,
            kind: GeometryKind::Rack,
            shape: Outline::Polygon,
            vertices: vec![v(5.0, 5.0), v(35.0, 5.0), v(35.0, 15.0), v(5.0, 15.0)],
            label: label.map(|l| l.0.to_string()),
            label_angle: label.and_then(|l| l.1),
            label_size: label.and_then(|l| l.2),
            image: None,
        }],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn snapshot() -> SnapshotLine {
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

fn picture(layout: &LayoutLine) -> Pixmap {
    Renderer::new(layout, 0, W, H).unwrap().frame(&snapshot())
}

/// The pixels that differ between two pictures, as a box `(x0, y0, x1, y1)`; `None` if none.
fn changed(a: &Pixmap, b: &Pixmap) -> Option<(u32, u32, u32, u32)> {
    let mut found: Option<(u32, u32, u32, u32)> = None;
    for y in 0..a.height() {
        for x in 0..a.width() {
            if a.pixel(x, y) != b.pixel(x, y) {
                found = Some(match found {
                    None => (x, y, x, y),
                    Some((x0, y0, x1, y1)) => (x0.min(x), y0.min(y), x1.max(x), y1.max(y)),
                });
            }
        }
    }
    found
}

fn has_font() -> bool {
    Clock::new().is_ok()
}

#[test]
fn a_label_is_written_over_the_middle_of_its_shape_and_nowhere_else() {
    if !has_font() {
        return;
    }
    let without = picture(&floor(None));
    let with = picture(&floor(Some(("Rack 12", None, Some(2.0)))));
    let (x0, y0, x1, y1) = changed(&without, &with).expect("the label draws something");
    // the box of the shape is (5, 5)..(35, 15) m; the picture is about 20 px per metre
    let (cx, cy) = ((x0 + x1) as f32 / 2.0, (y0 + y1) as f32 / 2.0);
    let (mid_x, mid_y) = (W as f32 / 2.0, H as f32 / 2.0);
    assert!((cx - mid_x).abs() < 12.0, "x {cx} against {mid_x}");
    assert!((cy - mid_y).abs() < 12.0, "y {cy} against {mid_y}");
    // it reads left to right: wider than high
    assert!(x1 - x0 > 2 * (y1 - y0), "{x0},{y0} {x1},{y1}");
}

#[test]
fn a_turned_label_reads_upwards_and_a_bigger_one_is_bigger() {
    if !has_font() {
        return;
    }
    let without = picture(&floor(None));
    let flat = changed(
        &without,
        &picture(&floor(Some(("Rack 12", None, Some(2.0))))),
    )
    .unwrap();
    let up = changed(
        &without,
        &picture(&floor(Some(("Rack 12", Some(90.0), Some(2.0))))),
    )
    .unwrap();
    let (flat_w, flat_h) = (flat.2 - flat.0, flat.3 - flat.1);
    let (up_w, up_h) = (up.2 - up.0, up.3 - up.1);
    assert!(up_h > 2 * up_w, "{up:?}");
    // the same text, turned: its width and height swap (within a pixel or two)
    assert!(up_h.abs_diff(flat_w) <= 3, "{up_h} against {flat_w}");
    assert!(up_w.abs_diff(flat_h) <= 3, "{up_w} against {flat_h}");
    let big = changed(
        &without,
        &picture(&floor(Some(("Rack 12", None, Some(4.0))))),
    )
    .unwrap();
    assert!(big.2 - big.0 > (flat_w * 3) / 2, "{big:?} against {flat_w}");
}

#[test]
fn a_shape_without_a_label_or_with_an_empty_one_draws_nothing_extra() {
    let plain = picture(&floor(None));
    let empty = picture(&floor(Some(("", None, None))));
    assert_eq!(changed(&plain, &empty), None);
}

#[test]
fn a_label_too_small_to_read_is_left_out() {
    if !has_font() {
        return;
    }
    let plain = picture(&floor(None));
    // 0.1 m is 2 pixels here
    let tiny = picture(&floor(Some(("Rack 12", None, Some(0.1)))));
    assert_eq!(changed(&plain, &tiny), None);
}
