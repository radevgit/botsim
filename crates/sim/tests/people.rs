//! People who walk set routes: on their own, and with a robot in their way.

use botsim_crowd::{PersonStatus, WalkSpec};
use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::observer::RobotStatus;
use botsim_sim::robot::Reception;
use botsim_sim::world::{World, WorldError};
use vda5050::factsheet::Factsheet;
use vda5050::order::Order;
use vdma_lif::Lif;

mod vda_port;
use vda_port::VdaWorld;

const DT: f64 = 0.1;

fn id() -> RobotId {
    RobotId::new("ACME", "R-1")
}

/// [`world`] with a robot on A, 1.2 m long and 0.8 m wide, up to 1.5 m/s.
fn world_with_robot() -> World {
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    let mut w = world();
    let a = w.graph().node_idx("A").unwrap();
    let spec = RobotSpec::from_factsheet(&f).unwrap();
    w.add_robot(id(), spec, ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w.set_safety_stop(true);
    w
}

/// An order along A → B.
fn go(w: &mut World) {
    let json = r#"{"headerId":1,"timestamp":"2026-11-21T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","orderId":"o1","orderUpdateId":0,
        "nodes":[{"nodeId":"A","sequenceId":0,"released":true,"actions":[]},
                 {"nodeId":"B","sequenceId":2,"released":true,"actions":[]}],
        "edges":[{"edgeId":"A-B","sequenceId":1,"released":true,"actions":[]}]}"#;
    let o: Order = serde_json::from_str(json).unwrap();
    assert_eq!(w.send_order(&o), Ok(Reception::Accepted));
}

/// A walk along `points` that brings a person about every `3600 / per_hour`
/// seconds.
fn route(w: &World, points: &[(f64, f64)], per_hour: f64, stand: f64) -> WalkSpec {
    let mut s = walk(w, "w", per_hour);
    s.points = points.to_vec();
    s.stand = (stand, stand);
    s
}

fn x(w: &World) -> f64 {
    w.pose(&id()).unwrap().x
}

#[test]
fn a_robot_stops_for_a_person() {
    let mut w = world_with_robot();
    // they come from the side and stay on the robot's path
    let mut s = route(&w, &[(5.0, -3.0), (5.0, 0.0)], 3600.0, 10_000.0);
    s.width = s.diameter;
    w.add_walk(1, s).unwrap();
    seen(&mut w, 30.0);
    go(&mut w);
    seen(&mut w, 30.0);
    assert!(x(&w) < 4.2 && x(&w) > 3.0, "stopped at x = {}", x(&w));
    let snapshot = w.snapshot();
    assert_eq!(snapshot.robots[0].status, RobotStatus::Obstructed);
    assert!(w.state(&id()).unwrap().safety_state.field_violation);
    let report = w.people_report().unwrap();
    assert_eq!(report.stops, 1, "{report:?}");
    assert!(report.stopped_seconds > 20.0, "{report:?}");
    assert_eq!(
        (report.contacts_by_robot, report.contacts_by_person),
        (0, 0)
    );
    // counted apart from the stops for robots and obstacles
    assert_eq!(w.safety_stops(), 0);
    assert!(w.obstacle_report().is_none());
}

#[test]
fn people_who_cross_wait_for_a_moving_robot_or_stop_it() {
    let mut w = world_with_robot();
    let s = route(&w, &[(5.0, -3.0), (5.0, 3.0)], 1200.0, 0.0);
    w.add_walk(1, s).unwrap();
    go(&mut w);
    seen(&mut w, 120.0);
    assert!((x(&w) - 10.0).abs() < 0.01, "arrived, x = {}", x(&w));
    let report = w.people_report().unwrap();
    assert_eq!(
        (report.contacts_by_robot, report.contacts_by_person),
        (0, 0),
        "{report:?}"
    );
    assert!(report.stops > 0 || report.waited_seconds > 0.0);
}

#[test]
fn a_person_steps_around_a_standing_robot() {
    let mut w = world_with_robot();
    // towards the robot along its own path
    let s = route(&w, &[(9.0, 0.0), (1.0, 0.0)], 600.0, 0.0);
    w.add_walk(1, s).unwrap();
    go(&mut w);
    let all = seen(&mut w, 300.0);
    let aside = all.iter().map(|(_, p)| p.y.abs()).fold(0.0, f64::max);
    // at least half the robot and half the person, and inside the walk's width
    // (farther than the robot needs where they also step round each other)
    assert!(aside > 0.65 && aside <= 1.0 + 1e-9, "{aside}");
    // they walk towards -x, and the robot that drives off does not take them back
    let mut farthest = std::collections::HashMap::new();
    let mut back: f64 = 0.0;
    for (_, p) in &all {
        let least = farthest.entry(p.id.clone()).or_insert(p.x);
        *least = p.x.min(*least);
        back = back.max(p.x - *least);
    }
    assert!(back < 0.5, "a person went {back} m back");
    assert!((x(&w) - 10.0).abs() < 0.01, "arrived, x = {}", x(&w));
    let report = w.people_report().unwrap();
    assert_eq!(
        (report.contacts_by_robot, report.contacts_by_person),
        (0, 0),
        "{report:?}"
    );
    assert!(report.stops > 0, "{report:?}");
    assert!(report.longest_wait_seconds < 30.0, "{report:?}");
}

#[test]
fn a_person_gets_past_a_robot_that_leaves_no_room_in_the_width() {
    let mut w = world_with_robot();
    let mut s = route(&w, &[(9.0, 0.0), (1.0, 0.0)], 1200.0, 0.0);
    s.width = s.diameter;
    w.add_walk(1, s).unwrap();
    go(&mut w);
    let all = seen(&mut w, 300.0);
    // past the robot, farther out than the width
    let aside = all.iter().map(|(_, p)| p.y.abs()).fold(0.0, f64::max);
    assert!(aside > 0.65, "{aside}");
    assert!((x(&w) - 10.0).abs() < 0.01, "arrived, x = {}", x(&w));
    let report = w.people_report().unwrap();
    assert_eq!(
        (report.contacts_by_robot, report.contacts_by_person),
        (0, 0),
        "{report:?}"
    );
    assert!(report.longest_wait_seconds < 30.0, "{report:?}");
}

#[test]
fn nobody_is_held_for_good_by_a_robot_that_stands_at_a_corner() {
    // routes that turn on the robot, pass through it and pass beside it
    let routes: [&[(f64, f64)]; 4] = [
        &[(-5.0, 0.0), (0.0, 0.0), (0.0, 5.0)],
        &[(-5.0, 0.0), (5.0, 0.0)],
        &[(5.0, 0.3), (-5.0, 0.3)],
        &[(0.4, -5.0), (0.4, 5.0)],
    ];
    for (i, points) in routes.iter().enumerate() {
        for seed in 1..=3 {
            let mut w = world_with_robot();
            let mut s = route(&w, points, 1200.0, 0.0);
            s.width = 2.5;
            w.add_walk(seed, s).unwrap();
            seen(&mut w, 900.0);
            let report = w.people_report().unwrap();
            assert!(
                report.longest_wait_seconds < 30.0,
                "route {i}, seed {seed}: {report:?}"
            );
        }
    }
}

#[test]
fn a_person_appears_beside_a_robot_that_stands_at_the_start() {
    let mut w = world_with_robot();
    let mut s = route(&w, &[(0.0, 0.0), (0.0, 5.0)], 600.0, 0.0);
    s.width = s.diameter;
    w.add_walk(1, s).unwrap();
    assert!(!seen(&mut w, 60.0).is_empty());
    assert_eq!(w.people_report().unwrap().contacts_by_person, 0);
}

#[test]
fn people_keep_beside_the_route_and_cross_it_now_and_then() {
    let mut w = world();
    let mut s = route(&w, &[(0.0, 0.0), (60.0, 0.0)], 360.0, 0.0);
    s.width = 2.5;
    w.add_walk(1, s).unwrap();
    let all = seen(&mut w, 900.0);
    let ids: std::collections::BTreeSet<&str> = all.iter().map(|(_, p)| p.id.as_str()).collect();
    let (mut left, mut right, mut crossed) = (0, 0, 0);
    for id in ids {
        let track = of(&all, id);
        // inside the width, never back and never faster than they walk
        assert!(track.iter().all(|(_, p)| p.y.abs() <= 1.0 + 1e-6), "{id}");
        for pair in track.windows(2) {
            let (a, b) = (&pair[0].1, &pair[1].1);
            assert!(b.x >= a.x - 1e-9, "{id}: {a:?} {b:?}");
            assert!(
                (b.x - a.x).hypot(b.y - a.y) <= DT + 1e-9,
                "{id}: {a:?} {b:?}"
            );
        }
        left += usize::from(track[0].1.y > 0.2);
        right += usize::from(track[0].1.y < -0.2);
        let sides = |f: fn(f64) -> bool| track.iter().any(|(_, p)| f(p.y));
        crossed += usize::from(sides(|y| y > 0.2) && sides(|y| y < -0.2));
    }
    assert!(
        left > 10 && right > 10 && crossed > 10,
        "{left} {right} {crossed}"
    );
}

#[test]
fn nobody_walks_back_or_faster_at_a_corner() {
    let mut w = world();
    // with a piece shorter than the offsets, as routes have near doors
    let points = [(0.0, 0.0), (10.0, 0.0), (10.3, 0.3), (10.3, 8.0)];
    let mut s = route(&w, &points, 360.0, 0.0);
    s.width = 2.5;
    w.add_walk(1, s).unwrap();
    let all = seen(&mut w, 900.0);
    let ids: std::collections::BTreeSet<&str> = all.iter().map(|(_, p)| p.id.as_str()).collect();
    assert!(ids.len() > 30, "{}", ids.len());
    for id in ids {
        for pair in of(&all, id).windows(2) {
            let (a, b) = (&pair[0].1, &pair[1].1);
            assert!(
                (b.x - a.x).hypot(b.y - a.y) <= DT + 1e-9,
                "{id}: {a:?} {b:?}"
            );
            // along the first leg, then along the last one
            assert!(a.x >= 8.5 || b.x >= a.x - 1e-9, "{id}: {a:?} {b:?}");
            assert!(a.y <= 1.8 || b.y >= a.y - 1e-9, "{id}: {a:?} {b:?}");
        }
    }
}

/// The layout A(0,0) – B(10,0) – C(10,5), without robots.
fn world() -> World {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    World::new(Graph::from_lif(&lif).unwrap(), DT, 0).unwrap()
}

/// 10 m east, then 5 m north, at 1 m/s, then 2 s standing.
fn walk(w: &World, id: &str, per_hour: f64) -> WalkSpec {
    WalkSpec {
        id: id.into(),
        map: w.graph().maps[0].clone(),
        points: vec![(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)],
        per_hour,
        speed: 1.0,
        stand: (2.0, 2.0),
        diameter: 0.5,
        width: 2.0,
        seats: Vec::new(),
        standing_places: Vec::new(),
    }
}

/// Where each person was after each step, by their id.
fn seen(w: &mut World, seconds: f64) -> Vec<(f64, PersonStatus)> {
    let mut all = Vec::new();
    for tick in 1..=(seconds / DT).round() as u64 {
        w.step();
        let time = tick as f64 * DT;
        all.extend(w.snapshot().people.into_iter().map(|p| (time, p)));
    }
    all
}

fn of<'a>(all: &'a [(f64, PersonStatus)], id: &str) -> Vec<&'a (f64, PersonStatus)> {
    all.iter().filter(|(_, p)| p.id == id).collect()
}

#[test]
fn a_person_walks_the_line_stands_at_the_end_and_is_gone() {
    let mut w = world();
    let mut s = walk(&w, "w", 60.0);
    s.width = s.diameter;
    w.add_walk(1, s).unwrap();
    let all = seen(&mut w, 1200.0);
    let first = of(&all, "w-1");
    let came = first[0].0;
    // on the line all the way, at 1 m/s from the first point
    for &(time, p) in &first {
        assert!((p.y).abs() < 1e-9 || (p.x - 10.0).abs() < 1e-9, "{p:?}");
        let walked = p.x + p.y;
        // (the arrival is between two steps)
        let since = time - came;
        assert!(
            walked - since >= -1e-6 && walked - since <= DT + 1e-6 || walked > 15.0 - 1e-6,
            "{time} {walked}"
        );
        assert_eq!(p.radius, 0.25);
    }
    // 15 s of walking and 2 s of standing at the last point
    let there = first.last().unwrap().0 - came;
    assert!((there - 17.0).abs() < 2.0 * DT, "{there}");
    let standing = first
        .iter()
        .filter(|(_, p)| (p.x, p.y) == (10.0, 5.0))
        .count();
    assert!((standing as f64 * DT - 2.0).abs() < 2.0 * DT, "{standing}");
}

#[test]
fn about_as_many_arrive_as_asked_for() {
    let mut w = world();
    w.add_walk(1, walk(&w, "w", 360.0)).unwrap();
    let all = seen(&mut w, 3600.0);
    let arrived = all
        .iter()
        .map(|(_, p)| p.id.as_str())
        .collect::<std::collections::HashSet<_>>()
        .len();
    assert!((300..420).contains(&arrived), "{arrived}");
}

#[test]
fn the_seed_and_the_id_of_a_walk_fix_when_its_people_come() {
    let run = |seed: u64, ids: &[&str]| {
        let mut w = world();
        for id in ids {
            w.add_walk(seed, walk(&w, id, 120.0)).unwrap();
        }
        let all = seen(&mut w, 300.0);
        let mine: Vec<(f64, PersonStatus)> = all
            .into_iter()
            .filter(|(_, p)| p.id.starts_with("a-"))
            .collect();
        mine
    };
    assert_eq!(run(1, &["a"]), run(1, &["a"]));
    // another walk beside it changes nothing about this one
    assert_eq!(run(1, &["a"]), run(1, &["b", "a"]));
    assert_ne!(run(1, &["a"]), run(2, &["a"]));
}

#[test]
fn a_wrong_walk_is_refused() {
    let mut w = world();
    let good = walk(&w, "w", 60.0);
    let bad: [fn(&mut WalkSpec); 13] = [
        |s| s.width = 0.4,
        |s| s.points.truncate(1),
        |s| s.points.clear(),
        |s| s.points[1] = s.points[0],
        |s| s.points[1].0 = f64::NAN,
        |s| s.per_hour = 0.0,
        |s| s.per_hour = 1e9,
        |s| s.speed = 0.0,
        |s| s.speed = f64::INFINITY,
        |s| s.stand = (-1.0, 1.0),
        |s| s.stand = (2.0, 1.0),
        |s| s.stand = (0.0, f64::INFINITY),
        |s| s.diameter = 0.0,
    ];
    for (i, change) in bad.iter().enumerate() {
        let mut s = good.clone();
        change(&mut s);
        let refused = w.add_walk(1, s);
        assert!(
            matches!(refused, Err(WorldError::BadWalk(_))),
            "{i}: {refused:?}"
        );
    }
    let mut elsewhere = good.clone();
    elsewhere.map = "no such floor".into();
    assert!(matches!(
        w.add_walk(1, elsewhere),
        Err(WorldError::UnknownMap(_))
    ));
    w.add_walk(1, good.clone()).unwrap();
    assert!(matches!(
        w.add_walk(1, good),
        Err(WorldError::DuplicateWalk(_))
    ));
}
