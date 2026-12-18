//! A shape of kind `image`: the PNG the geometry file names is read into the shape and drawn
//! over the box of its vertices, the right way up.

use base64::Engine;
use base64::engine::general_purpose::STANDARD;
use botsim_export::Renderer;
use botsim_record::{GeometryFile, LayoutLine, NodeRecord, SnapshotLine};
use tiny_skia::{Color, Paint, Pixmap, Rect, Transform};

fn node(id: &str, x: f64, y: f64) -> NodeRecord {
    NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y,
    }
}

#[test]
fn a_picture_of_the_geometry_file_is_drawn_in_its_box() {
    // a picture whose upper half is red and lower half blue
    let mut picture = Pixmap::new(20, 20).unwrap();
    picture.fill(Color::from_rgba8(0, 0, 255, 255));
    let mut red = Paint::default();
    red.set_color_rgba8(255, 0, 0, 255);
    let upper = Rect::from_xywh(0.0, 0.0, 20.0, 10.0).unwrap();
    picture.fill_rect(upper, &red, Transform::identity(), None);
    let folder = std::env::temp_dir().join(format!("botsim-image-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    picture.save_png(folder.join("plan.png")).unwrap();
    std::fs::write(
        folder.join("geometry.json"),
        r#"{"version":1,"shapes":[{"mapId":"M","kind":"image","shape":"polygon",
            "image":"plan.png",
            "vertices":[{"x":10,"y":5},{"x":30,"y":5},{"x":30,"y":15},{"x":10,"y":15}]}]}"#,
    )
    .unwrap();

    let file = GeometryFile::load(&folder.join("geometry.json")).unwrap();
    std::fs::remove_dir_all(&folder).unwrap();
    let png = STANDARD.decode(file.shapes[0].image.as_ref().unwrap());
    assert!(png.unwrap().starts_with(b"\x89PNG"));

    let layout = LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0, 0.0), node("B", 40.0, 20.0)],
        edges: vec![],
        geometry: Vec::new(),
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
    .with_geometry(&file)
    .unwrap();
    let snapshot = SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    };
    let renderer = Renderer::new(&layout, 0, 800, 400).unwrap();
    let frame = renderer.frame(&snapshot);
    let at = |x: f64, y: f64| {
        let (px, py) = renderer.view().to_px(x, y);
        let p = frame.pixel(px as u32, py as u32).unwrap();
        (p.red(), p.green(), p.blue())
    };
    assert_eq!(at(20.0, 13.0), (255, 0, 0), "upper half");
    assert_eq!(at(20.0, 7.0), (0, 0, 255), "lower half");
    assert_eq!(at(5.0, 10.0), (255, 255, 255), "outside the box");
}
