use botsim_analysis::{JobsDone, StatusTime, WaitPlaces, run};
use botsim_record::{
    FORMAT_VERSION, LayoutLine, NodeRecord, RobotRecord, RouteRecord, ShapeRecord, SnapshotLine,
    StatusRecord, Writer,
};

fn layout() -> LayoutLine {
    LayoutLine {
        version: FORMAT_VERSION,
        maps: vec!["M".into()],
        nodes: vec![NodeRecord {
            id: "a,b".into(),
            map: 0,
            x: 1.0,
            y: 2.0,
        }],
        edges: Vec::new(),
        geometry: Vec::new(),
        robots: Vec::new(),
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn snapshot(tick: u64, status: StatusRecord) -> SnapshotLine {
    SnapshotLine {
        tick,
        time: tick as f64 * 0.5,
        robots: vec![RobotRecord {
            id: "ACME/1".into(),
            map: 0,
            x: 1.0,
            y: 2.0,
            heading: 0.0,
            shape: ShapeRecord::Circle([0.0, 0.0, 0.5]),
            status,
            speed: 0.0,
            order: String::new(),
            job: false,
            last_node: Some(0),
            released: RouteRecord::default(),
            planned: RouteRecord::default(),
            charge: None,
            charging: false,
            waiting: None,
        }],
        reservations: Vec::new(),
        blocking: Vec::new(),
        overlapping: Vec::new(),
        deadlocks: Vec::new(),
        lifts: Vec::new(),
        doors: Vec::new(),
    }
}

#[test]
fn time_in_status_and_waiting_per_node() {
    let mut writer = Writer::new(Vec::new(), &layout()).unwrap();
    for (tick, status) in [
        (0, StatusRecord::Driving),
        (1, StatusRecord::Driving),
        (2, StatusRecord::WaitingForRelease),
        (3, StatusRecord::Held),
    ] {
        writer.snapshot(snapshot(tick, status)).unwrap();
    }
    let mut bytes = writer.into_inner().unwrap();

    let analyse = |bytes: &[u8]| {
        let (mut status, mut places) = (StatusTime::default(), WaitPlaces::default());
        run(bytes, &mut [&mut status, &mut places]).unwrap()
    };
    let whole = analyse(&bytes);
    assert!(!whole.cut);
    assert_eq!(whole.interval, 0.5);
    let robot = &whole.tables[0].rows[0];
    // robot, Idle, Charging, Driving, Turning, Acting, WaitingForRelease, ...
    assert_eq!([&robot[3], &robot[6], &robot[10]], ["0.5", "0.5", "0.5"]);
    assert_eq!(
        whole.tables[1].to_string(),
        "node,map,x,y,seconds,robots\n\"a,b\",M,1.00,2.00,0.5,1\n"
    );

    bytes.pop();
    let cut = analyse(&bytes);
    assert!(cut.cut);
    assert_eq!(cut.tables[0].rows[0][10], "0.0");
}

#[test]
fn jobs_done_per_slice() {
    let mut writer = Writer::new(Vec::new(), &layout()).unwrap();
    for (tick, order, job) in [
        (0, "job-1", true),
        (1, "job-1-r", true),
        (2, "park-1", false),
        (3, "job-2", true),
        (4, "", false),
    ] {
        let mut line = snapshot(tick, StatusRecord::Driving);
        line.robots[0].order = order.into();
        line.robots[0].job = job;
        writer.snapshot(line).unwrap();
    }
    let bytes = writer.into_inner().unwrap();
    // snapshots at 0, 0.5, 1, 1.5 and 2 s: jobs done at 1 s and at 2 s
    let mut jobs = JobsDone::new(1.0);
    let analysis = run(bytes.as_slice(), &mut [&mut jobs]).unwrap();
    assert_eq!(
        analysis.tables[0].to_string(),
        "from_seconds,done,total\n0,1,1\n1,1,2\n"
    );
}
