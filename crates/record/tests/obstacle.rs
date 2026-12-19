//! Obstacle lines of a recording: read into [`botsim_record::Recording::obstacles`], and
//! no snapshot of their own.

use std::io::Cursor;

use botsim_record::{
    LayoutLine, ObstacleLine, SnapshotLine, read_recording, read_recording_partial,
};

fn json<T: serde::Serialize>(line: &T) -> String {
    serde_json::to_string(line).unwrap()
}

fn snapshot(time: f64) -> SnapshotLine {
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

fn obstacle(id: &str, time: f64, present: bool) -> ObstacleLine {
    ObstacleLine {
        id: id.into(),
        map: 0,
        x: 1.0,
        y: 2.0,
        radius: 0.25,
        time,
        present,
    }
}

#[test]
fn obstacle_lines_say_when_an_obstacle_was_there() {
    let layout = LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![],
        edges: vec![],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    };
    let text = [
        json(&layout),
        json(&snapshot(0.0)),
        json(&obstacle("a", 1.0, true)),
        json(&obstacle("b", 1.0, true)),
        json(&snapshot(1.0)),
        json(&obstacle("a", 2.0, false)),
        json(&snapshot(2.0)),
    ]
    .join("\n");
    let whole = read_recording(Cursor::new(&text)).unwrap();
    let (partial, cut) = read_recording_partial(Cursor::new(&text)).unwrap();
    assert!(!cut);
    assert_eq!(whole, partial);
    assert_eq!(whole.snapshots.len(), 3);
    let [a, b] = &whole.obstacles[..] else {
        panic!("{:?}", whole.obstacles);
    };
    assert_eq!((a.id.as_str(), a.from, a.until), ("a", 1.0, Some(2.0)));
    assert_eq!((b.id.as_str(), b.from, b.until), ("b", 1.0, None));
    assert!(!a.is_there_at(0.5) && a.is_there_at(1.0) && !a.is_there_at(2.0));
    assert!(b.is_there_at(100.0));
}
