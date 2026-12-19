//! People who walk set routes; robots and people do not see each other yet.

use botsim_model::graph::Graph;
use botsim_sim::people::{PersonStatus, WalkSpec};
use botsim_sim::world::{World, WorldError};
use vdma_lif::Lif;

const DT: f64 = 0.1;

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
        stand: 2.0,
        diameter: 0.5,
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
    w.add_walk(1, walk(&w, "w", 60.0)).unwrap();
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
    let bad: [fn(&mut WalkSpec); 10] = [
        |s| s.points.truncate(1),
        |s| s.points.clear(),
        |s| s.points[1] = s.points[0],
        |s| s.points[1].0 = f64::NAN,
        |s| s.per_hour = 0.0,
        |s| s.per_hour = 1e9,
        |s| s.speed = 0.0,
        |s| s.speed = f64::INFINITY,
        |s| s.stand = -1.0,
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
