use botsim_record::{RobotRecord, RouteRecord, ShapeRecord, SnapshotLine, StatusRecord};
use botsim_viewer::{CHARGE_LOW, fleet_figures, wait_starts};

fn robot(id: &str, status: StatusRecord, charge: Option<f64>) -> RobotRecord {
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
        last_node: None,
        released: RouteRecord::default(),
        planned: RouteRecord::default(),
        charge,
        charging: false,
        waiting: None,
    }
}

fn snapshot(time: f64, robots: Vec<RobotRecord>) -> SnapshotLine {
    SnapshotLine {
        tick: time as u64,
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

#[test]
fn a_wait_starts_when_the_robot_first_has_a_waiting_status() {
    // A waits at 1, 2 and 3 s; B waits at 2 s and 3 s; both are free at 4 s
    let snapshots = [
        snapshot(0.0, vec![robot("A", StatusRecord::Driving, None)]),
        snapshot(1.0, vec![robot("A", StatusRecord::WaitingForRelease, None)]),
        snapshot(
            2.0,
            vec![
                robot("A", StatusRecord::WaitingForRelease, None),
                robot("B", StatusRecord::WaitingForZone, None),
            ],
        ),
        snapshot(
            3.0,
            vec![
                robot("A", StatusRecord::Driving, None),
                robot("B", StatusRecord::WaitingForLift, None),
            ],
        ),
        snapshot(4.0, vec![robot("B", StatusRecord::Driving, None)]),
    ];
    // the earliest start among the robots waiting in each snapshot
    assert_eq!(
        wait_starts(&snapshots),
        vec![None, Some(1.0), Some(1.0), Some(2.0), None]
    );
}

#[test]
fn a_wait_that_is_broken_starts_again_when_it_resumes() {
    let snapshots = [
        snapshot(1.0, vec![robot("A", StatusRecord::WaitingForRelease, None)]),
        snapshot(2.0, vec![robot("A", StatusRecord::Held, None)]),
        snapshot(3.0, vec![robot("A", StatusRecord::WaitingForRelease, None)]),
    ];
    assert_eq!(wait_starts(&snapshots), vec![Some(1.0), None, Some(3.0)]);
}

#[test]
fn the_longest_wait_is_the_time_since_its_start() {
    let snapshots = [snapshot(
        5.0,
        vec![robot("A", StatusRecord::WaitingForRelease, None)],
    )];
    let starts = wait_starts(&snapshots);
    let f = fleet_figures(&snapshots[0], starts[0], 65.0);
    assert_eq!(f.longest_wait, Some(60.0));
}

#[test]
fn no_waiting_robot_means_no_longest_wait() {
    let s = snapshot(10.0, vec![robot("A", StatusRecord::Driving, Some(50.0))]);
    let f = fleet_figures(&s, None, 10.0);
    assert_eq!(f.longest_wait, None);
}

#[test]
fn the_average_charge_is_over_the_robots_that_report_one() {
    let s = snapshot(
        0.0,
        vec![
            robot("A", StatusRecord::Driving, Some(10.0)),
            robot("B", StatusRecord::Driving, Some(0.0)),
            robot("C", StatusRecord::Driving, Some(50.0)),
            robot("D", StatusRecord::Driving, None),
        ],
    );
    let f = fleet_figures(&s, None, 0.0);
    assert_eq!(f.average_charge, Some(20.0));
}

#[test]
fn robots_below_the_limit_are_counted_and_those_at_zero_too() {
    let s = snapshot(
        0.0,
        vec![
            robot("A", StatusRecord::Held, Some(0.0)),
            robot("B", StatusRecord::Driving, Some(CHARGE_LOW - 0.5)),
            robot("C", StatusRecord::Driving, Some(CHARGE_LOW)),
            robot("D", StatusRecord::Held, Some(0.0)),
            robot("E", StatusRecord::Driving, Some(80.0)),
        ],
    );
    let f = fleet_figures(&s, None, 0.0);
    // at the limit is not below it
    assert_eq!(f.low, 3);
    assert_eq!(f.empty, 2);
}

#[test]
fn a_recording_without_charges_has_no_charge_figures() {
    let s = snapshot(0.0, vec![robot("A", StatusRecord::Driving, None)]);
    let f = fleet_figures(&s, None, 0.0);
    assert_eq!(f.average_charge, None);
    assert_eq!(f.low, 0);
    assert_eq!(f.empty, 0);
}
