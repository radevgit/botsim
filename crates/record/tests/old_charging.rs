//! V5 (b) to (d): a recording made before V4 writes `Idle` for a charging robot, which still
//! has the `charging` flag; the reader reads such a robot as `Charging`. Other robots, and
//! a recording already written with `Charging`, are read unchanged.

use std::io::Cursor;

use botsim_record::{
    LayoutLine, Recording, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine, StatusRecord,
    read_recording, read_recording_partial,
};

fn robot(id: &str, status: StatusRecord, charging: bool) -> RobotRecord {
    RobotRecord {
        id: id.into(),
        map: 0,
        x: 1.0,
        y: 2.0,
        heading: 0.0,
        shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
        status,
        speed: 0.0,
        order: String::new(),
        last_node: None,
        released: RouteRecord::default(),
        planned: RouteRecord::default(),
        charge: Some(20.0),
        charging,
        waiting: None,
    }
}

fn snapshot(robots: Vec<RobotRecord>) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time: 0.0,
        robots,
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// A recording file of one layout line and the given snapshot.
fn file(snapshot: &SnapshotLine) -> String {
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
    format!(
        "{}\n{}\n",
        serde_json::to_string(&layout).unwrap(),
        serde_json::to_string(snapshot).unwrap()
    )
}

/// The snapshots of the file, read by both readers (the whole one and the partial one).
fn read_both(text: &str) -> [Recording; 2] {
    let whole = read_recording(Cursor::new(text)).unwrap();
    let (partial, cut) = read_recording_partial(Cursor::new(text)).unwrap();
    assert!(!cut);
    assert_eq!(whole, partial, "both readers give the same recording");
    [whole, partial]
}

#[test]
fn an_idle_robot_with_the_charging_flag_reads_as_charging() {
    // written before V4: Idle, and the flag set
    let old = snapshot(vec![robot("ACME/R-0", StatusRecord::Idle, true)]);
    for recording in read_both(&file(&old)) {
        let robots = &recording.snapshots[0].robots;
        assert_eq!(robots[0].status, StatusRecord::Charging);
        // nothing else changes
        assert!(robots[0].charging);
        assert_eq!(robots[0].charge, Some(20.0));
    }
}

#[test]
fn a_robot_that_is_not_idle_or_not_charging_keeps_its_status() {
    let old = snapshot(vec![
        robot("ACME/R-0", StatusRecord::Held, true),
        robot("ACME/R-1", StatusRecord::Driving, true),
        robot("ACME/R-2", StatusRecord::Idle, false),
    ]);
    for recording in read_both(&file(&old)) {
        let statuses: Vec<StatusRecord> = recording.snapshots[0]
            .robots
            .iter()
            .map(|r| r.status)
            .collect();
        assert_eq!(
            statuses,
            vec![
                StatusRecord::Held,
                StatusRecord::Driving,
                StatusRecord::Idle
            ]
        );
    }
}

#[test]
fn a_recording_already_written_with_charging_is_unchanged() {
    // written by V4 or later: Charging, and the flag set as before
    let new = snapshot(vec![
        robot("ACME/R-0", StatusRecord::Charging, true),
        robot("ACME/R-1", StatusRecord::Idle, false),
    ]);
    for recording in read_both(&file(&new)) {
        assert_eq!(recording.snapshots, vec![new.clone()]);
    }
}
