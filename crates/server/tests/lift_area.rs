//! Where robots wait for a lift and how long it stays one robot's (the lift desk), on
//! hand-written data.

use botsim_link::device::{DeviceHeader, DoorPhase, FromLift, LiftNo};
use botsim_link::message::Millis;
use botsim_model::graph::Graph;
use botsim_server::cycle::robot_no;
use botsim_server::lifts::{Lift, LiftDesk, LiftRobot, LiftStop};
use botsim_server::order_builder::Plan;

#[allow(dead_code)] // (only the graph of the layout builder is used here)
#[path = "../../runner/tests/setup/mod.rs"]
mod setup;

/// On each floor (`G` on F1, `U` on F2) the two-way lane `A - R - J - F - S` to the
/// stop `S`, with `T` beside the junction `J` and the lay-by `W` beside `F`. The ride
/// is `GS` - `US`.
fn layout() -> Graph {
    let names = [
        ("A", 0.0, 0.0),
        ("R", 4.0, 0.0),
        ("J", 8.0, 0.0),
        ("F", 12.0, 0.0),
        ("S", 16.0, 0.0),
        ("T", 8.0, 6.0),
        ("W", 12.0, 4.0),
    ];
    let mut nodes = Vec::new();
    let mut edges = Vec::new();
    for (p, map) in [("G", "F1"), ("U", "F2")] {
        for (n, x, y) in names {
            nodes.push((format!("{p}{n}"), map, x, y));
        }
        for (a, b) in [
            ("A", "R"),
            ("R", "J"),
            ("J", "F"),
            ("F", "S"),
            ("J", "T"),
            ("F", "W"),
        ] {
            edges.push((format!("{p}{a}"), format!("{p}{b}")));
            edges.push((format!("{p}{b}"), format!("{p}{a}")));
        }
    }
    edges.push(("GS".into(), "US".into()));
    edges.push(("US".into(), "GS".into()));
    let nodes: Vec<_> = nodes
        .iter()
        .map(|(n, m, x, y)| (n.as_str(), *m, *x, *y))
        .collect();
    let edges: Vec<_> = edges
        .iter()
        .map(|(a, b)| (a.as_str(), b.as_str()))
        .collect();
    setup::graph(&nodes, &edges)
}

fn desk(g: &Graph, lay_by: bool) -> LiftDesk {
    let stop = |p: &str| LiftStop {
        node: g.node_idx(&format!("{p}S")).unwrap(),
        door: 0,
        waiting: lay_by.then(|| g.node_idx(&format!("{p}W")).unwrap()),
    };
    let lift = Lift {
        id: "L".into(),
        doors: vec!["front".into()],
        stops: vec![stop("G"), stop("U")],
    };
    LiftDesk::new(g, &[lift])
}

fn plan(g: &Graph, ids: &[&str]) -> Plan {
    let edges = ids
        .windows(2)
        .map(|w| g.edge_idx(&format!("{}-{}", w[0], w[1])).unwrap())
        .collect();
    Plan::new(g, g.node_idx(ids[0]).unwrap(), edges)
}

/// Up, by way of the lay-by: the junction is node 2, the lay-by node 4, the ride edge 6.
const UP: [&str; 10] = ["GA", "GR", "GJ", "GF", "GW", "GF", "GS", "US", "UF", "UJ"];

#[test]
fn one_robot_waits_in_the_lay_by_and_the_next_before_the_junction() {
    let g = layout();
    let up = plan(&g, &UP);
    let mut desk = desk(&g, true);
    // the first gets the lift at the node before the junction
    assert_eq!(desk.window(0, &up, 1, 1, 9), 9);
    assert_eq!(desk.claim(0, &up, 1, 1), None);
    // its route still passes the lay-by, so nobody else is given it yet
    assert_eq!(desk.window(1, &up, 1, 1, 9), 1);
    // once it is past, the second may go to the lay-by, the third stays before the
    // junction
    let past = LiftRobot {
        at: Some(5),
        node: g.node_idx("GF"),
        new: true,
        last: g.node_idx("GF"),
    };
    desk.update(&[], &[past], Millis(1), &mut Vec::new());
    assert_eq!(desk.window(1, &up, 1, 1, 9), 4);
    assert_eq!(desk.claim(1, &up, 1, 1), Some(4));
    assert_eq!(desk.window(2, &up, 1, 1, 9), 1);
    assert_eq!(desk.claim(2, &up, 1, 1), Some(1));
}

#[test]
fn only_a_robot_that_has_to_wait_is_sent_to_the_lay_by() {
    let g = layout();
    let lay_by = g.node_idx("GW").unwrap();
    // straight to the lift: the ride is edge 4, the gate node 1
    let direct = plan(&g, &["GA", "GR", "GJ", "GF", "GS", "US", "UF", "UJ"]);
    let mut desk = desk(&g, true);
    // the lift is free: nothing to wait for
    assert_eq!(desk.wants_lay_by(0, &direct, 1), None);
    assert_eq!(desk.window(0, &direct, 1, 1, 7), 7);
    // it is taken: the next one is sent there once it stands at its gate
    assert_eq!(desk.wants_lay_by(1, &direct, 0), None);
    assert_eq!(desk.wants_lay_by(1, &direct, 1), Some((lay_by, 4)));
    let up = plan(&g, &UP);
    assert_eq!(desk.window(1, &up, 1, 1, 9), 4);
    // its plan leads there now, and nobody else is sent after it
    assert_eq!(desk.wants_lay_by(1, &up, 1), None);
    assert_eq!(desk.wants_lay_by(2, &direct, 1), None);
}

#[test]
fn nobody_waits_for_a_lift_in_the_way_of_the_road_around_it() {
    let g = layout();
    let up = plan(&g, &UP);
    let mut desk = desk(&g, true);
    // a robot on R, the node before the junction, is in the way of the branch J - T
    let (r, branch) = (g.node_idx("GR").unwrap(), g.edge_idx("GJ-GT").unwrap());
    desk.keep_clear(&g, |node, edge| (node, edge) == (r, branch));
    assert_eq!(desk.window(0, &up, 0, 0, 9), 9);
    // the other one waits a node further back
    assert_eq!(desk.claim(1, &up, 0, 0), Some(0));
    assert_eq!(desk.window(2, &up, 0, 0, 9), 0);
}

#[test]
fn a_one_way_lane_to_the_stop_has_no_area() {
    let g = setup::graph(
        &[
            ("P", "F1", 0.0, 0.0),
            ("Q", "F1", 5.0, 0.0),
            ("E1", "F1", 10.0, 0.0),
            ("E2", "F2", 10.0, 0.0),
        ],
        &[("P", "Q"), ("Q", "E1"), ("E1", "E2")],
    );
    let stop = |n: &str| LiftStop {
        node: g.node_idx(n).unwrap(),
        door: 0,
        waiting: None,
    };
    let lift = Lift {
        id: "L".into(),
        doors: vec!["front".into()],
        stops: vec![stop("E1"), stop("E2")],
    };
    let desk = LiftDesk::new(&g, &[lift]);
    // the node before the entrance
    let up = plan(&g, &["P", "Q", "E1", "E2"]);
    assert_eq!(desk.claim(0, &up, 0, 0), Some(1));
}

#[test]
fn the_lift_is_the_owners_until_it_has_left_the_area() {
    let g = layout();
    let up = plan(&g, &UP);
    // (the lay-by is set, so its branch is no junction; `short` does not pass it)
    let mut desk = desk(&g, true);
    let short = plan(&g, &["GA", "GR", "GJ", "GF", "GS", "US", "UF", "UJ"]);
    assert_eq!(desk.window(0, &short, 1, 1, 7), 7);
    // the robot at plan node `at`
    let at = |at: usize, name: &str| LiftRobot {
        at: Some(at),
        node: g.node_idx(name),
        new: true,
        last: g.node_idx(name),
    };
    let state = FromLift {
        header: DeviceHeader {
            device: LiftNo(0),
            seq: 0,
            time: Millis(1),
        },
        map: 0,
        car_door: 0,
        door: DoorPhase::Open,
        occupant: Some(robot_no(0)),
    };
    let mut out = Vec::new();
    for robot in [at(4, "GS"), at(5, "US"), at(6, "UF")] {
        desk.update(&[state], &[robot], Millis(1), &mut out);
        // out of the cabin, still on the lane: the lift is its own
        assert!(desk.owns(0));
    }
    assert_ne!(desk.claim(1, &up, 1, 1), None);
    // the other one goes to the lay-by and no further
    assert_eq!(desk.window(1, &up, 1, 1, 9), 4);
    // at the junction it has left
    desk.update(&[], &[at(7, "UJ")], Millis(2), &mut out);
    assert!(!desk.owns(0));
    assert_eq!(desk.window(1, &up, 1, 1, 9), 9);
}
