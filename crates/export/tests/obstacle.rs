//! An obstacle is drawn while it is there, and on its floor only.

use botsim_export::{Renderer, palette};
use botsim_record::{LayoutLine, NodeRecord, ObstacleRecord, SnapshotLine};

fn node(id: &str, map: usize, x: f64, y: f64) -> NodeRecord {
    NodeRecord {
        id: id.into(),
        map,
        x,
        y,
    }
}

fn layout() -> LayoutLine {
    LayoutLine {
        version: 1,
        maps: vec!["L1".into(), "L2".into()],
        nodes: vec![
            node("A", 0, 0.0, 0.0),
            node("B", 0, 10.0, 10.0),
            node("C", 1, 0.0, 0.0),
            node("D", 1, 10.0, 10.0),
        ],
        edges: vec![],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn at(time: f64) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time,
        robots: vec![],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// Pixels of the obstacle's colour in the frame of floor `map` at `time`.
fn obstacle_pixels(map: usize, time: f64) -> usize {
    let mut renderer = Renderer::new(&layout(), map, 200, 200).unwrap();
    renderer.set_obstacles(&[ObstacleRecord {
        id: "chair".into(),
        map: 0,
        x: 5.0,
        y: 5.0,
        radius: 0.5,
        from: 1.0,
        until: Some(2.0),
    }]);
    let [r, g, b] = palette::OBSTACLE;
    renderer
        .frame(&at(time))
        .pixels()
        .iter()
        .filter(|p| (p.red(), p.green(), p.blue()) == (r, g, b))
        .count()
}

#[test]
fn an_obstacle_is_drawn_while_it_is_there() {
    assert!(obstacle_pixels(0, 1.5) > 10);
    assert_eq!(obstacle_pixels(0, 0.5), 0);
    assert_eq!(obstacle_pixels(0, 2.0), 0);
    assert_eq!(obstacle_pixels(1, 1.5), 0);
}
