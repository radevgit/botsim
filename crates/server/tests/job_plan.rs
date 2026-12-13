use botsim_link::ids::OrderId;
use botsim_link::message::Millis;
use botsim_model::graph::Graph;
use botsim_model::job::Job;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_model::time::unix_ms_from_utc;
use botsim_router::route::shortest_path;
use botsim_server::cycle::robot_no;
use botsim_server::order_builder::{
    OrderHeader, Plan, RELEASE_WINDOW, build_order as try_build_order,
};
use botsim_sim::actions::ActionTimes;
use botsim_sim::robot::Reception::Accepted;
use botsim_sim::world::World;
use vda5050::factsheet::Factsheet;
use vda5050::state::ActionStatus::{Finished, Running};

mod common;
use common::graph;
mod translate;
#[path = "../../sim/tests/vda_port/mod.rs"]
mod vda_port;
use vda_port::VdaWorld;

/// The order message as VDA 5050, for the robot of these tests; they build only
/// valid ones.
fn build_order(
    g: &Graph,
    h: &OrderHeader,
    p: &Plan,
    from: usize,
    through: usize,
) -> vda5050::order::Order {
    let message = try_build_order(g, h, p, from, through).unwrap();
    translate::vda_order(g, &RobotId::new("ACME", "R-001"), &message)
}

/// The header of the order `order_id`, or of its update, to that robot.
fn header(order_id: &OrderId, update: u32) -> OrderHeader<'_> {
    OrderHeader {
        robot: robot_no(0),
        seq: 1 + update,
        time: Millis(unix_ms_from_utc(2026, 11, 20, 10, 0, 0)),
        order_id,
        order_update_id: update,
    }
}

const DT: f64 = 0.05;

/// N0 – N1 – … – N6, 5 m apart, one way.
fn chain() -> Graph {
    let nodes: Vec<(String, f64, f64)> = (0..7)
        .map(|i| (format!("N{i}"), 5.0 * i as f64, 0.0))
        .collect();
    let nodes: Vec<(&str, f64, f64)> = nodes.iter().map(|(n, x, y)| (n.as_str(), *x, *y)).collect();
    let edges: Vec<(String, String)> = (0..6)
        .map(|i| (format!("N{i}"), format!("N{}", i + 1)))
        .collect();
    let edges: Vec<(&str, &str)> = edges
        .iter()
        .map(|(a, b)| (a.as_str(), b.as_str()))
        .collect();
    graph(&nodes, &edges)
}

fn job(g: &Graph, pickup: &str, drop: &str) -> Job {
    Job {
        id: 1,
        pickup: g.node_idx(pickup).unwrap(),
        drop: g.node_idx(drop).unwrap(),
        created: Millis(0),
    }
}

fn action_nodes(plan: &Plan) -> Vec<(usize, Vec<&str>)> {
    plan.actions
        .iter()
        .enumerate()
        .filter(|(_, a)| !a.is_empty())
        .map(|(i, a)| (i, a.iter().map(|a| a.kind.as_str()).collect()))
        .collect()
}

#[test]
fn a_job_plan_drives_to_the_pickup_then_the_drop() {
    let g = chain();
    let p = Plan::for_job(&g, g.node_idx("N0").unwrap(), &job(&g, "N2", "N5")).unwrap();
    assert_eq!(p.nodes.len(), 6, "N0 … N5");
    assert_eq!(action_nodes(&p), vec![(2, vec!["pick"]), (5, vec!["drop"])]);

    // the robot already stands on the pickup node: pick is on the first node
    let p = Plan::for_job(&g, g.node_idx("N2").unwrap(), &job(&g, "N2", "N4")).unwrap();
    assert_eq!(action_nodes(&p), vec![(0, vec!["pick"]), (2, vec!["drop"])]);

    // unreachable (the chain is one-way): no plan
    assert!(Plan::for_job(&g, g.node_idx("N4").unwrap(), &job(&g, "N1", "N5")).is_none());
    assert!(Plan::for_job(&g, g.node_idx("N0").unwrap(), &job(&g, "N5", "N1")).is_none());
}

#[test]
fn a_plan_along_a_found_route_picks_and_drops_also_where_the_places_fall_together() {
    let g = chain();
    let n = |name: &str| g.node_idx(name).unwrap();
    // (start, pickup, drop) → the plan nodes with their actions
    let cases = [
        // pickup and drop apart
        ("N0", "N2", "N3", vec![(2, vec!["pick"]), (3, vec!["drop"])]),
        // the robot stands on the pickup
        ("N2", "N2", "N4", vec![(0, vec!["pick"]), (2, vec!["drop"])]),
        // pickup and drop are one node: pick first
        ("N0", "N3", "N3", vec![(3, vec!["pick", "drop"])]),
        // all three are one node
        ("N3", "N3", "N3", vec![(0, vec!["pick", "drop"])]),
    ];
    for (start, pickup, drop, actions) in cases {
        let found = |a, b| shortest_path(&g, n(a), n(b)).unwrap();
        let mut edges = found(start, pickup);
        let pickup_at = edges.len();
        edges.extend(found(pickup, drop));
        let p = Plan::for_edges(&g, n(start), edges.clone(), pickup_at).unwrap();
        assert_eq!(action_nodes(&p), actions, "{start} {pickup} {drop}");
        // the route itself is the one given
        let bare = Plan::new(&g, n(start), edges);
        assert_eq!((&p.nodes, &p.edges), (&bare.nodes, &bare.edges));
        assert_eq!(p.actions.len(), p.nodes.len());
        assert_eq!(Plan::for_job(&g, n(start), &job(&g, pickup, drop)), Some(p));
    }
    // a pickup beyond the route, or an edge the graph does not have: no plan
    assert!(Plan::for_edges(&g, n("N0"), vec![0], 2).is_none());
    assert!(Plan::for_edges(&g, n("N0"), vec![g.edges.len()], 0).is_none());
}

#[test]
fn the_order_carries_the_actions_with_ids_and_hard_blocking() {
    let g = chain();
    let p = Plan::for_job(&g, g.node_idx("N0").unwrap(), &job(&g, "N2", "N5")).unwrap();
    let j1 = OrderId::new("j1");
    let h = header(&j1, 0);
    let o = build_order(&g, &h, &p, 0, p.released_through(0, RELEASE_WINDOW));
    let acts = |i: usize| -> Vec<(String, String)> {
        o.nodes[i]
            .actions
            .iter()
            .map(|a| (a.action_id.clone(), a.action_type.clone()))
            .collect()
    };
    assert!(acts(0).is_empty() && acts(1).is_empty());
    assert_eq!(acts(2), vec![("pick-2".to_string(), "pick".to_string())]);
    assert_eq!(acts(5), vec![("drop-5".to_string(), "drop".to_string())]);
    assert!(
        o.nodes[2]
            .actions
            .iter()
            .all(|a| a.blocking_type == vda5050::common::BlockingType::Hard)
    );
}

#[test]
fn a_robot_runs_a_whole_job_in_the_world() {
    let g = chain();
    let n0 = g.node_idx("N0").unwrap();
    let p = Plan::for_job(&g, n0, &job(&g, "N2", "N5")).unwrap();
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    let r = RobotId::new("ACME", "R-001");
    let times = ActionTimes::new(1.0).with("pick", 5.0).with("drop", 5.0);
    w.add_robot(
        r.clone(),
        RobotSpec::from_factsheet(&f).unwrap(),
        times,
        n0,
        0.0,
    )
    .unwrap();

    let j1 = OrderId::new("j1");
    let header = |update| header(&j1, update);
    let o = build_order(
        w.graph(),
        &header(0),
        &p,
        0,
        p.released_through(0, RELEASE_WINDOW),
    );
    assert_eq!(w.send_order(&o), Ok(Accepted));

    // it reaches N2 and picks for 5 s: it stands still there
    let mut ticks_picking = 0;
    for _ in 0..6000 {
        w.step();
        let s = w.state(&r).unwrap();
        if s.action_states
            .iter()
            .any(|a| a.action_id == "pick-2" && a.action_status == Running)
        {
            assert_eq!(s.last_node_id, "N2");
            assert!(!s.driving);
            ticks_picking += 1;
        }
    }
    assert_eq!(ticks_picking, 100, "5 s at 50 ms");

    // the window (2) ended at N2, where the pick was done: update 1 releases up
    // to N4 (the robot is at N2, the decision node)
    let s = w.state(&r).unwrap();
    assert_eq!(s.last_node_id, "N2");
    let u = build_order(
        w.graph(),
        &header(1),
        &p,
        2,
        p.released_through(2, RELEASE_WINDOW),
    );
    assert_eq!(w.send_order(&u), Ok(Accepted));
    for _ in 0..6000 {
        w.step();
    }
    assert_eq!(w.state(&r).unwrap().last_node_id, "N4", "waits at N4");

    // update 2 releases the last node, N5, where the drop is done
    let u = build_order(
        w.graph(),
        &header(2),
        &p,
        4,
        p.released_through(4, RELEASE_WINDOW),
    );
    assert_eq!(w.send_order(&u), Ok(Accepted));
    for _ in 0..6000 {
        w.step();
    }
    let s = w.state(&r).unwrap();
    assert_eq!(s.last_node_id, "N5");
    let status = |id: &str| {
        s.action_states
            .iter()
            .find(|a| a.action_id == id)
            .unwrap()
            .action_status
    };
    assert_eq!(status("pick-2"), Finished);
    assert_eq!(status("drop-5"), Finished);
    assert!(w.collisions().is_empty());
}
