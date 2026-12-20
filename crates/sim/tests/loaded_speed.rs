//! A robot with a `loaded_speed` drives at most that fast from a finished `pick` to the next
//! finished `drop`, and at its normal top speed otherwise.

use botsim_model::graph::Graph;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::drive::Driver;
use vda5050::factsheet::Factsheet;
use vda5050::order::Order;
use vdma_lif::Lif;

mod vda_port;
use vda_port::route_from_order;

const DT: f64 = 0.05;
const LOADED: f64 = 0.5;

fn graph() -> Graph {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    Graph::from_lif(&lif).unwrap()
}

/// The test robot (top speed 1.5 m/s) with a loaded speed of 0.5 m/s, or without one.
fn spec(loaded: Option<f64>) -> RobotSpec {
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    let mut s = RobotSpec::from_factsheet(&f).unwrap();
    s.loaded_speed = loaded;
    s
}

/// Order A (10 m) B (5 m) C with the given action types (HARD) on A, B and C.
fn order(a: &[&str], b: &[&str], c: &[&str]) -> Order {
    let list = |v: &[&str]| {
        let items: Vec<String> = v
            .iter()
            .enumerate()
            .map(|(i, t)| {
                format!(r#"{{"actionId":"{t}{i}","actionType":"{t}","blockingType":"HARD"}}"#)
            })
            .collect();
        format!("[{}]", items.join(","))
    };
    let json = format!(
        r#"{{"headerId":1,"timestamp":"2026-11-20T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-001","orderId":"o1","orderUpdateId":0,
        "nodes":[
          {{"nodeId":"A","sequenceId":0,"released":true,"actions":{}}},
          {{"nodeId":"B","sequenceId":2,"released":true,"actions":{}}},
          {{"nodeId":"C","sequenceId":4,"released":true,"actions":{}}}],
        "edges":[
          {{"edgeId":"A-B","sequenceId":1,"released":true,"actions":[]}},
          {{"edgeId":"B-C","sequenceId":3,"released":true,"actions":[]}}]}}"#,
        list(a),
        list(b),
        list(c)
    );
    serde_json::from_str(&json).unwrap()
}

/// The highest speed on the way from A to B, and from B to C, and the time to the end.
fn run(loaded: Option<f64>, o: &Order) -> (f64, f64, f64) {
    let g = graph();
    let r = route_from_order(&g, o).unwrap();
    let mut d =
        Driver::from_order_route(&g, &spec(loaded), 0.0, &r, ActionTimes::new(1.0)).unwrap();
    let (mut first, mut second, mut steps) = (0.0_f64, 0.0_f64, 0);
    while !d.is_finished() {
        d.step(DT);
        steps += 1;
        assert!(steps < 100_000);
        // the robot is on the first edge until it has been at B (x = 10 and y = 0)
        let p = d.pose();
        if p.y.abs() < 1e-9 && p.x < 10.0 - 1e-9 {
            first = first.max(d.speed());
        } else {
            second = second.max(d.speed());
        }
    }
    (first, second, steps as f64 * DT)
}

#[test]
fn without_a_load_the_robot_drives_at_its_top_speed() {
    let (a, b, _) = run(Some(LOADED), &order(&[], &[], &[]));
    assert!((a - 1.5).abs() < 1e-9, "first edge {a}");
    assert!(b > LOADED + 0.1, "second edge {b}");
}

#[test]
fn a_finished_pick_slows_it_to_the_loaded_speed() {
    let (a, b, _) = run(Some(LOADED), &order(&["pick"], &[], &[]));
    assert!(a <= LOADED + 1e-9, "first edge {a}");
    assert!(b <= LOADED + 1e-9, "second edge {b}");
    assert!(a > LOADED - 0.05, "it does reach the loaded speed: {a}");
}

#[test]
fn a_finished_drop_lets_it_drive_fast_again() {
    let (a, b, t) = run(Some(LOADED), &order(&["pick"], &["drop"], &[]));
    assert!(a <= LOADED + 1e-9, "first edge {a}");
    assert!(b > LOADED + 0.1, "second edge {b}");
    // slower than without a loaded speed, faster than carrying the load to the end
    let (_, _, t_free) = run(None, &order(&["pick"], &["drop"], &[]));
    let (_, _, t_all) = run(Some(LOADED), &order(&["pick"], &[], &[]));
    assert!(
        t_free + 5.0 < t && t < t_all - 1.0,
        "{t_free} < {t} < {t_all}"
    );
}

#[test]
fn without_a_loaded_speed_a_pick_changes_nothing() {
    let (a, _, _) = run(None, &order(&["pick"], &[], &[]));
    assert!((a - 1.5).abs() < 1e-9, "first edge {a}");
}
