//! The fleet figures: the jobs done, the jobs in progress, the median charge, and their
//! place in the bottom strip of the frames (left of the digital clock).

use botsim_export::{
    Figures, Renderer, jobs_done_by_snapshot, jobs_in_progress, median_charge, recorded_index,
};
use botsim_record::{
    EdgeRecord, LayoutLine, NodeRecord, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine,
    StatusRecord,
};
use tiny_skia::Pixmap;

fn robot(id: &str, order: &str, charge: Option<f64>) -> RobotRecord {
    RobotRecord {
        id: id.into(),
        map: 0,
        x: 0.0,
        y: 0.0,
        heading: 0.0,
        shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
        status: StatusRecord::Driving,
        speed: 0.0,
        order: order.into(),
        // as the simulator says for these orders: a charge trip is no job
        job: !order.is_empty() && !order.starts_with("charge"),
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
fn a_job_is_done_when_its_robots_order_changes_away_from_it() {
    let snapshots = [
        snapshot(0.0, vec![robot("A", "J1", None), robot("B", "", None)]),
        // B gets a job: nothing is done yet
        snapshot(1.0, vec![robot("A", "J1", None), robot("B", "J7", None)]),
        // A moves on to J2: J1 is done
        snapshot(2.0, vec![robot("A", "J2", None), robot("B", "J7", None)]),
        // J2 and J7 end (an empty order, and a charge): two more
        snapshot(3.0, vec![robot("A", "", None), robot("B", "charge", None)]),
        snapshot(4.0, vec![robot("A", "", None), robot("B", "charge", None)]),
    ];
    assert_eq!(jobs_done_by_snapshot(&snapshots), vec![0, 0, 1, 3, 3]);
}

#[test]
fn the_first_snapshot_counts_no_job_and_no_snapshots_count_none() {
    let snapshots = [snapshot(0.0, vec![robot("A", "J1", None)])];
    assert_eq!(jobs_done_by_snapshot(&snapshots), vec![0]);
    assert!(jobs_done_by_snapshot(&[]).is_empty());
}

#[test]
fn a_new_order_for_the_same_job_is_no_job_done() {
    let snapshots = [
        snapshot(0.0, vec![robot("A", "job-5", None)]),
        snapshot(1.0, vec![robot("A", "job-5-r", None)]),
        snapshot(2.0, vec![robot("A", "job-5-r-r", None)]),
        snapshot(3.0, vec![robot("A", "", None)]),
    ];
    assert_eq!(jobs_done_by_snapshot(&snapshots), vec![0, 0, 0, 1]);
}

#[test]
fn a_job_is_what_the_recording_says_is_one() {
    let mut robots = [
        robot("A", "J1", None),
        robot("B", "", None),
        robot("C", "charge", None),
        // a trip to park, and one that has taken a job on the way
        robot("D", "park-1", None),
        robot("E", "park-2", None),
    ];
    robots[3].job = false;
    assert_eq!(jobs_in_progress(&robots), 2);
    // the parking trip that ends was no job
    let parked = robot("D", "", None);
    let snapshots = [
        snapshot(0.0, vec![robots[3].clone(), robots[4].clone()]),
        snapshot(1.0, vec![parked, robot("E", "", None)]),
    ];
    assert_eq!(jobs_done_by_snapshot(&snapshots), vec![0, 1]);
}

#[test]
fn the_median_is_over_the_robots_that_report_a_charge() {
    assert_eq!(median_charge(&[]), None);
    assert_eq!(median_charge(&[robot("A", "", None)]), None);
    let odd = [
        robot("A", "", Some(90.0)),
        robot("B", "", Some(10.0)),
        robot("C", "", Some(40.0)),
        robot("D", "", None),
    ];
    assert_eq!(median_charge(&odd), Some(40.0));
    let even = [
        robot("A", "", Some(90.0)),
        robot("B", "", Some(10.0)),
        robot("C", "", Some(40.0)),
        robot("D", "", Some(20.0)),
    ];
    assert_eq!(median_charge(&even), Some(30.0));
}

#[test]
fn the_shown_snapshot_is_the_last_one_at_or_before_the_time() {
    let snapshots = [
        snapshot(0.0, vec![]),
        snapshot(10.0, vec![]),
        snapshot(20.0, vec![]),
    ];
    assert_eq!(recorded_index(&snapshots, -5.0), 0);
    assert_eq!(recorded_index(&snapshots, 0.0), 0);
    assert_eq!(recorded_index(&snapshots, 9.9), 0);
    assert_eq!(recorded_index(&snapshots, 10.0), 1);
    assert_eq!(recorded_index(&snapshots, 25.0), 2);
    assert_eq!(recorded_index(&[], 25.0), 0);
}

// ---- the figures in the bottom strip of a frame ----

fn layout() -> LayoutLine {
    let node = |id: &str, x: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0), node("B", 20.0)],
        edges: vec![EdgeRecord {
            id: "A-B".into(),
            start: 0,
            end: 1,
            length: 20.0,
            map_transition: true,
            paths: vec![],
            corridors: vec![],
        }],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn empty_at(time: f64) -> SnapshotLine {
    snapshot(time, vec![])
}

fn figures(jobs_done: usize, median_charge: Option<f64>) -> Figures {
    Figures {
        jobs_done,
        median_charge,
    }
}

/// The pixels that differ between two pictures of the same size.
fn differing(a: &Pixmap, b: &Pixmap) -> Vec<(u32, u32)> {
    assert_eq!((a.width(), a.height()), (b.width(), b.height()));
    (0..a.height())
        .flat_map(|y| (0..a.width()).map(move |x| (x, y)))
        .filter(|&(x, y)| a.pixel(x, y) != b.pixel(x, y))
        .collect()
}

type Plate = (f32, f32, f32, f32);

fn overlaps(a: Plate, b: Plate) -> bool {
    a.0 < b.0 + b.2 && b.0 < a.0 + a.2 && a.1 < b.1 + b.3 && b.1 < a.1 + a.3
}

fn inside(area: Plate, (x, y): (u32, u32)) -> bool {
    let (ax, ay, w, h) = area;
    (x as f32) >= ax - 1.0
        && (x as f32) <= ax + w + 1.0
        && (y as f32) >= ay - 1.0
        && (y as f32) <= ay + h + 1.0
}

/// The picture sizes the checks use: a wide one, a small one and a tall, narrow one (where the
/// figures have no room beside the clock, so they are left out).
const PICTURES: [(u32, u32); 3] = [(1920, 1080), (640, 360), (160, 640)];

#[test]
fn the_figures_are_left_of_the_clock_in_the_bottom_strip_with_a_gap() {
    for (w, h) in [(1920, 1080), (640, 360)] {
        let r = Renderer::new(&layout(), 0, w, h)
            .unwrap()
            .with_digital_clock(true)
            .with_brand(true)
            .unwrap();
        let clock = r.clock_area(3_725.0).unwrap();
        let name = r.name_area(3_725.0);
        let plate = r
            .figures_area(3_725.0, &figures(1234, Some(48.2)))
            .unwrap_or_else(|| panic!("{w}x{h}: no room for the figures"));
        // left of the clock, with a gap, at the clock's height and in the bottom strip
        assert!(plate.0 + plate.2 < clock.0, "{w}x{h}: {plate:?} {clock:?}");
        assert!((plate.1 - clock.1).abs() < 1e-3, "{w}x{h}");
        assert!((plate.3 - clock.3).abs() < 1e-3, "{w}x{h}");
        assert!(plate.1 >= h as f32 * 0.955 - 0.5, "{w}x{h}: {plate:?}");
        assert!(plate.0 >= 0.0 && plate.0 + plate.2 <= w as f32, "{w}x{h}");
        // not on the name
        if let Some(name) = name {
            assert!(!overlaps(plate, name), "{w}x{h}: {plate:?} {name:?}");
        }
    }
}

#[test]
fn the_figures_change_with_the_jobs_done_and_the_charge_in_their_place_only() {
    let (w, h) = (1920, 1080);
    let r = Renderer::new(&layout(), 0, w, h)
        .unwrap()
        .with_digital_clock(true)
        .with_brand(true)
        .unwrap();
    let snap = empty_at(7.0);
    let a = r.frame_with_figures(&snap, &figures(3, Some(48.0)));
    let b = r.frame_with_figures(&snap, &figures(300, Some(48.0)));
    let plate = r.figures_area(7.0, &figures(300, Some(48.0))).unwrap();
    let changed = differing(&a, &b);
    assert!(!changed.is_empty(), "the job count is drawn");
    assert!(changed.iter().all(|&p| inside(plate, p)));
    // the median charge is drawn too
    let c = r.frame_with_figures(&snap, &figures(3, Some(12.0)));
    let changed = differing(&a, &c);
    assert!(!changed.is_empty());
    assert!(changed.iter().all(|&p| inside(plate, p)));
}

#[test]
fn the_map_and_the_clock_keep_their_pixels_when_the_figures_are_drawn() {
    for (w, h) in PICTURES {
        let r = Renderer::new(&layout(), 0, w, h)
            .unwrap()
            .with_digital_clock(true)
            .with_brand(true)
            .unwrap();
        for seconds in [0.0, 3_725.0] {
            let snap = empty_at(seconds);
            let without = r.frame(&snap);
            let with = r.frame_with_figures(&snap, &figures(1234, None));
            let mut plates: Vec<Plate> = [r.clock_area(seconds), r.name_area(seconds)]
                .into_iter()
                .flatten()
                .collect();
            plates.extend(r.figures_area(seconds, &figures(1234, None)));
            let changed = differing(&without, &with);
            // where the figures have room they are drawn (the narrow picture has none)
            let placed = r.figures_area(seconds, &figures(1234, None)).is_some();
            assert_eq!(placed, (w, h) != (160, 640), "{w}x{h}");
            if placed {
                assert!(!changed.is_empty(), "{w}x{h}: no figures drawn");
            }
            assert!(
                changed
                    .iter()
                    .all(|&p| plates.iter().any(|&area| inside(area, p))),
                "{w}x{h} at {seconds} s: changed outside the strip's plates"
            );
        }
    }
}

#[test]
fn the_figures_are_left_out_without_the_digital_clock_and_where_there_is_no_room() {
    // the words clock: no figures
    let words = Renderer::new(&layout(), 0, 1920, 1080)
        .unwrap()
        .with_clock(true)
        .unwrap()
        .with_brand(true)
        .unwrap();
    assert_eq!(words.figures_area(3.0, &figures(1, Some(1.0))), None);
    let snap = empty_at(3.0);
    assert!(
        differing(
            &words.frame(&snap),
            &words.frame_with_figures(&snap, &figures(1, Some(1.0)))
        )
        .is_empty()
    );
    // a picture too small for the figures next to the clock: none, and no panic
    let tiny = Renderer::new(&layout(), 0, 12, 8)
        .unwrap()
        .with_digital_clock(true)
        .with_brand(true)
        .unwrap();
    assert_eq!(tiny.figures_area(3.0, &figures(1, Some(1.0))), None);
    let _ = tiny.frame_with_figures(&snap, &figures(1, Some(1.0)));
}
