//! V5: every status with a robot gets a band of at least 1 px in the strip, the column keeps
//! its height, and an old recording shows its charging robots as Charging.

use std::io::Cursor;

use botsim_record::{
    LayoutLine, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine, StatusRecord,
    read_recording_partial,
};
use botsim_viewer::{ALL_STATUSES, N_STATUSES, band_heights, status_series};

fn index(status: StatusRecord) -> usize {
    ALL_STATUSES
        .iter()
        .position(|&s| s == status)
        .expect("every status is in the strip")
}

/// The counts of the statuses (by status) as the index array of the strip.
fn counts(list: &[(StatusRecord, usize)]) -> [usize; N_STATUSES] {
    let mut c = [0usize; N_STATUSES];
    for &(status, n) in list {
        c[index(status)] += n;
    }
    c
}

#[test]
fn two_robots_of_90_in_a_status_get_at_least_one_pixel_and_the_height_is_kept() {
    // 88 driving, 2 held, 20 px for 90 robots: the held robots are 0.44 px before rounding,
    // less than the driving ones' 0.56 left over, so rounding alone would give them 0 px
    let c = counts(&[(StatusRecord::Driving, 88), (StatusRecord::Held, 2)]);
    let h = band_heights(&c, 90, 20);
    assert!(h[index(StatusRecord::Held)] >= 1, "{h:?}");
    assert_eq!(h.iter().sum::<u32>(), 20, "{h:?}");
    assert_eq!(h[index(StatusRecord::Held)], 1);
    assert_eq!(h[index(StatusRecord::Driving)], 19);
    // 30 px: the same two robots, the height kept
    let h = band_heights(&c, 90, 30);
    assert!(h[index(StatusRecord::Held)] >= 1, "{h:?}");
    assert_eq!(h.iter().sum::<u32>(), 30, "{h:?}");
}

#[test]
fn the_extra_pixels_of_the_minimum_come_from_the_largest_band() {
    // 1 + 1 + 98 robots of 100 in 10 px: the two small bands get 1 px each (their share is
    // 0.1 px), so the large band, 9.8 px, gives up the pixel they need more than it does
    let c = counts(&[
        (StatusRecord::Idle, 1),
        (StatusRecord::Driving, 1),
        (StatusRecord::Held, 98),
    ]);
    let h = band_heights(&c, 100, 10);
    assert_eq!(h[index(StatusRecord::Idle)], 1);
    assert_eq!(h[index(StatusRecord::Driving)], 1);
    assert_eq!(h[index(StatusRecord::Held)], 8);
    assert_eq!(h.iter().sum::<u32>(), 10);
}

#[test]
fn the_height_is_kept_for_any_column_and_every_status_with_a_robot_is_drawn() {
    let samples: [&[(StatusRecord, usize)]; 4] = [
        &[(StatusRecord::Idle, 45), (StatusRecord::Driving, 45)],
        &[(StatusRecord::Charging, 1), (StatusRecord::Driving, 89)],
        &[
            (StatusRecord::Idle, 30),
            (StatusRecord::Charging, 3),
            (StatusRecord::Driving, 40),
            (StatusRecord::Held, 1),
            (StatusRecord::Obstructed, 2),
        ],
        &[(StatusRecord::WaitingForZone, 7)],
    ];
    for list in samples {
        let c = counts(list);
        let sum: usize = c.iter().sum();
        for height in [30u32, 56] {
            let h = band_heights(&c, 90, height);
            let expected = (height as f64 * sum as f64 / 90.0).round() as u32;
            assert_eq!(h.iter().sum::<u32>(), expected, "{list:?} at {height} px");
            for (k, &n) in c.iter().enumerate() {
                if n > 0 {
                    assert!(h[k] >= 1, "{list:?} at {height} px: {h:?}");
                } else {
                    assert_eq!(h[k], 0);
                }
            }
        }
    }
}

fn robot(id: &str, status: StatusRecord, charging: bool) -> RobotRecord {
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
        charge: Some(10.0),
        charging,
        waiting: None,
    }
}

#[test]
fn an_old_recording_counts_its_charging_robots_as_charging() {
    // written before V4: the charging robot is Idle with the flag set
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
    let snapshot = SnapshotLine {
        tick: 0,
        time: 0.0,
        robots: vec![
            robot("ACME/R-0", StatusRecord::Idle, true),
            robot("ACME/R-1", StatusRecord::Idle, false),
        ],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    };
    let text = format!(
        "{}\n{}\n",
        serde_json::to_string(&layout).unwrap(),
        serde_json::to_string(&snapshot).unwrap()
    );
    let (recording, _) = read_recording_partial(Cursor::new(text)).unwrap();
    let series = status_series(&recording);
    assert_eq!(series[0].counts[index(StatusRecord::Charging)], 1);
    assert_eq!(series[0].counts[index(StatusRecord::Idle)], 1);
}
