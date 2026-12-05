use std::collections::HashMap;

use botsim_record::{RobotRecord, RouteRecord, ShapeRecord, SnapshotLine, StatusRecord};
use botsim_viewer::{CHARGE_LOW, chargers_total, fleet_figures, wait_starts};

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

/// A robot with a job (or a charge order) and a charging flag.
fn working(id: &str, order: &str, charging: bool) -> RobotRecord {
    RobotRecord {
        order: order.into(),
        charging,
        ..robot(id, StatusRecord::Driving, Some(50.0))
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
    let f = fleet_figures(&snapshots[0], starts[0], 65.0, 0, None);
    assert_eq!(f.longest_wait, Some(60.0));
}

#[test]
fn no_waiting_robot_means_no_longest_wait() {
    let s = snapshot(10.0, vec![robot("A", StatusRecord::Driving, Some(50.0))]);
    let f = fleet_figures(&s, None, 10.0, 0, None);
    assert_eq!(f.longest_wait, None);
}

#[test]
fn the_median_charge_is_over_the_robots_that_report_one() {
    // three charges reporting: the middle one is 10, the mean would be 20
    let s = snapshot(
        0.0,
        vec![
            robot("A", StatusRecord::Driving, Some(10.0)),
            robot("B", StatusRecord::Driving, Some(0.0)),
            robot("C", StatusRecord::Driving, Some(50.0)),
            robot("D", StatusRecord::Driving, None),
        ],
    );
    let f = fleet_figures(&s, None, 0.0, 0, None);
    assert_eq!(f.median_charge, Some(10.0));
}

#[test]
fn an_even_number_of_charges_has_the_mean_of_the_middle_two() {
    let s = snapshot(
        0.0,
        vec![
            robot("A", StatusRecord::Driving, Some(80.0)),
            robot("B", StatusRecord::Driving, Some(10.0)),
            robot("C", StatusRecord::Driving, Some(50.0)),
            robot("D", StatusRecord::Driving, Some(20.0)),
        ],
    );
    let f = fleet_figures(&s, None, 0.0, 0, None);
    assert_eq!(f.median_charge, Some(35.0));
}

#[test]
fn the_jobs_done_and_in_progress_and_the_chargers_busy_are_counted_from_the_snapshot() {
    let s = snapshot(
        0.0,
        vec![
            working("A", "J1", false),
            working("B", "J2", false),
            working("C", "charge", true),
            working("D", "", true),
        ],
    );
    let f = fleet_figures(&s, None, 0.0, 7, Some(28));
    assert_eq!(f.jobs_done, 7, "the count it is given");
    assert_eq!(
        f.jobs_in_progress, 2,
        "a charge and an empty order are no job"
    );
    assert_eq!(f.chargers_busy, 2);
    assert_eq!(f.chargers_total, Some(28));
    let lines = f.lines();
    assert_eq!(lines[0], ("jobs done".to_string(), "7".to_string()));
    assert_eq!(lines[1], ("jobs in progress".to_string(), "2".to_string()));
    assert_eq!(
        lines[5],
        ("chargers busy".to_string(), "2 / 28".to_string())
    );
}

#[test]
fn without_a_layout_of_chargers_the_busy_count_stands_alone() {
    let s = snapshot(0.0, vec![working("A", "charge", true)]);
    let f = fleet_figures(&s, None, 0.0, 0, None);
    assert_eq!(f.lines()[5], ("chargers busy".to_string(), "1".to_string()));
}

#[test]
fn the_chargers_are_the_nodes_of_the_charger_stations_in_the_lif() {
    let kinds: HashMap<String, String> = [
        ("N1", "charger, PARK"),
        ("N2", "charger, PARK"),
        ("N3", "charger"),
        ("N4", "dock, GOODS-IN-1"),
        ("N5", "lift"),
    ]
    .into_iter()
    .map(|(n, k)| (n.to_string(), k.to_string()))
    .collect();
    assert_eq!(chargers_total(&kinds), Some(3));
    assert_eq!(chargers_total(&HashMap::new()), None, "no LIF: no total");
    let no_chargers: HashMap<String, String> =
        [("N4".to_string(), "dock, GOODS-IN-1".to_string())].into();
    assert_eq!(chargers_total(&no_chargers), None);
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
    let f = fleet_figures(&s, None, 0.0, 0, None);
    // at the limit is not below it
    assert_eq!(f.low, 3);
    assert_eq!(f.empty, 2);
}

#[test]
fn a_recording_without_charges_has_no_charge_figures() {
    let s = snapshot(0.0, vec![robot("A", StatusRecord::Driving, None)]);
    let f = fleet_figures(&s, None, 0.0, 0, None);
    assert_eq!(f.median_charge, None);
    assert_eq!(f.low, 0);
    assert_eq!(f.empty, 0);
}
