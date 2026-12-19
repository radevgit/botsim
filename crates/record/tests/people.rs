//! People lines of a recording: read into [`botsim_record::Recording::people`], and no
//! snapshot of their own.

use std::io::Cursor;

use botsim_record::{
    LayoutLine, PeopleLine, PersonRecord, SnapshotLine, people_at, read_recording,
    read_recording_partial,
};

fn json<T: serde::Serialize>(line: &T) -> String {
    serde_json::to_string(line).unwrap()
}

fn layout() -> LayoutLine {
    LayoutLine {
        version: 1,
        maps: vec!["L1".into()],
        nodes: vec![],
        edges: vec![],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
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

fn person(id: &str, x: f64) -> PersonRecord {
    PersonRecord {
        id: id.into(),
        map: 0,
        x,
        y: 2.0,
        radius: 0.25,
    }
}

fn people(time: f64, people: Vec<PersonRecord>) -> PeopleLine {
    PeopleLine { time, people }
}

#[test]
fn people_lines_are_read_beside_the_snapshots() {
    let text = [
        json(&layout()),
        json(&people(1.0, vec![person("a-1", 1.0)])),
        json(&snapshot(1.0)),
        json(&people(2.0, vec![])),
        json(&snapshot(2.0)),
    ]
    .join("\n");
    let whole = read_recording(Cursor::new(&text)).unwrap();
    assert_eq!(whole.snapshots.len(), 2);
    assert!(whole.obstacles.is_empty());
    assert_eq!(
        *whole.people,
        vec![people(1.0, vec![person("a-1", 1.0)]), people(2.0, vec![])]
    );
    let (partial, cut) = read_recording_partial(Cursor::new(&text)).unwrap();
    assert!(!cut);
    assert_eq!(partial, whole);
}

#[test]
fn between_two_lines_a_person_has_moved_in_a_straight_line() {
    let lines = [
        people(1.0, vec![person("a-1", 1.0)]),
        people(2.0, vec![person("a-1", 3.0), person("a-2", 0.0)]),
        people(3.0, vec![person("a-2", 1.0)]),
        people(4.0, vec![]),
    ];
    let at = |time: f64| {
        people_at(&lines, time)
            .into_iter()
            .map(|p| (p.id, p.x))
            .collect::<Vec<_>>()
    };
    let one = |id: &str, x: f64| (id.to_string(), x);
    assert_eq!(at(0.5), vec![]);
    assert_eq!(at(1.0), vec![one("a-1", 1.0)]);
    assert_eq!(at(1.5), vec![one("a-1", 2.0)]);
    // gone at the next line: stays where last seen until then
    assert_eq!(at(2.5), vec![one("a-1", 3.0), one("a-2", 0.5)]);
    assert_eq!(at(3.5), vec![one("a-2", 1.0)]);
    assert_eq!(at(4.0), vec![]);
    assert_eq!(at(99.0), vec![]);
}
