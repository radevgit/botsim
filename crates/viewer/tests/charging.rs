//! V4 (d): the status panel and the strip count a charging robot as Charging, directly
//! after Idle, and not as Idle.

use botsim_record::{
    LayoutLine, Recording, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine, StatusRecord,
};
use botsim_viewer::{ALL_STATUSES, N_STATUSES, status_colour, status_series};

fn robot(id: &str, status: StatusRecord) -> RobotRecord {
    RobotRecord {
        id: id.into(),
        map: 0,
        x: 0.0,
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
    }
}

fn snapshot(time: f64, robots: Vec<RobotRecord>) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time,
        robots,
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

fn index(status: StatusRecord) -> usize {
    ALL_STATUSES
        .iter()
        .position(|&s| s == status)
        .expect("every status is in the panel")
}

#[test]
fn charging_is_listed_directly_after_idle() {
    assert_eq!(N_STATUSES, ALL_STATUSES.len());
    assert_eq!(ALL_STATUSES[0], StatusRecord::Idle);
    assert_eq!(ALL_STATUSES[1], StatusRecord::Charging);
    assert_ne!(
        status_colour(StatusRecord::Charging),
        status_colour(StatusRecord::Idle)
    );
}

#[test]
fn a_charging_robot_is_counted_as_charging_and_not_as_idle() {
    let recording = Recording {
        layout: LayoutLine {
            version: 1,
            maps: vec!["M".into()],
            nodes: vec![],
            edges: vec![],
            geometry: vec![],
            robots: vec![],
            areas: Vec::new(),
            start_unix_ms: None,
        },
        snapshots: vec![snapshot(
            0.0,
            vec![
                robot("ACME/R-0", StatusRecord::Charging),
                robot("ACME/R-1", StatusRecord::Idle),
            ],
        )],
        obstacles: vec![],
        people: Default::default(),
    };
    let series = status_series(&recording);
    let counts = series[0].counts;
    assert_eq!(counts[index(StatusRecord::Charging)], 1);
    assert_eq!(counts[index(StatusRecord::Idle)], 1, "the idle robot only");
    assert_eq!(counts.iter().sum::<usize>(), 2);
}

#[test]
fn an_idle_robot_that_is_not_charging_is_not_counted_as_charging() {
    let recording = Recording {
        layout: LayoutLine {
            version: 1,
            maps: vec!["M".into()],
            nodes: vec![],
            edges: vec![],
            geometry: vec![],
            robots: vec![],
            areas: Vec::new(),
            start_unix_ms: None,
        },
        snapshots: vec![snapshot(0.0, vec![robot("ACME/R-0", StatusRecord::Idle)])],
        obstacles: vec![],
        people: Default::default(),
    };
    let counts = status_series(&recording)[0].counts;
    assert_eq!(counts[index(StatusRecord::Charging)], 0);
    assert_eq!(counts[index(StatusRecord::Idle)], 1);
}
