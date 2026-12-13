//! The server with the traffic module behind its slot, on a hand-written layout
//! and robot type.

use botsim_dispatcher::ChargePolicy;
use botsim_link::ids::ActionId;
use botsim_link::instant::InstantKind;
use botsim_link::message::{FromRobot, ToRobotBody};
use botsim_link::state::{ActionState, ActionStatus};
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::spec::{Kinematics, Shape};
use botsim_model::waiting::{HeldBack, WaitReason};
use botsim_server::controller::Controller;
use botsim_server::cycle::{Message, Outbox};
use botsim_server::policy::TrafficPolicy;
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

mod hand;
use hand::{config, cycle, job, orders, report};

/// A layout of these nodes (id, x, y) and directed edges (from, to) for the type
/// ACME/X1; edge ids are "from-to".
fn lif(nodes: &[(&str, f64, f64)], edges: &[(&str, &str)]) -> Lif {
    let ty = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
    let nodes: Vec<String> = nodes
        .iter()
        .map(|(id, x, y)| {
            format!(
                r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},
                "mobileRobotTypeNodeProperties":[{ty}}}]}}"#
            )
        })
        .collect();
    let edges: Vec<String> = edges
        .iter()
        .map(|(a, b)| {
            format!(
                r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}",
                "mobileRobotTypeEdgeProperties":[{ty},
                "orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]}}]}}"#
            )
        })
        .collect();
    serde_json::from_str(&format!(
        r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-20T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[{}],"edges":[{}]}}]}}]}}"#,
        nodes.join(","),
        edges.join(",")
    ))
    .unwrap()
}

/// `layout` with a station of the type `kind` at the node `at`.
fn with_station(mut layout: Lif, at: &str, kind: &str) -> Lif {
    let station =
        format!(r#"{{"stationId":"S","interactionNodeIds":["{at}"],"stationType":"{kind}"}}"#);
    layout.origins[0].layouts[0].stations = Some(vec![serde_json::from_str(&station).unwrap()]);
    layout
}

/// The type ACME/X1, 1.2 m by 0.8 m.
fn x1() -> TypeRef {
    TypeRef {
        name: "ACME/X1".into(),
        manufacturer: "ACME".into(),
        series: "X1".into(),
        kinematics: Kinematics::Differential,
        length: 1.2,
        width: 0.8,
        field_margin: 0.3,
        field_from_factsheet: true,
        shape: Shape::Rect {
            cx: 0.0,
            cy: 0.0,
            half_length: 0.6,
            half_width: 0.4,
        },
    }
}

#[test]
fn under_the_traffic_rules_a_silent_robot_keeps_its_way_and_gets_no_more() {
    let layout = lif(
        &[
            ("A", -10.0, 0.0),
            ("M", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, -10.0),
            ("D", 0.0, 10.0),
        ],
        &[("A", "M"), ("M", "B"), ("C", "M"), ("M", "D")],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, m, b, c, d] = ["A", "M", "B", "C", "D"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);
    let (first, second) = ([a, m, b], [c, m, d]);
    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[c], 0, false),
    ];
    cycle(&mut ctl, 0, &idle, [job(1, a, b), job(2, c, d)]);

    // the first is silent: the second waits for its way
    let waiting = [report(&g, 1, "job-2", &second, 0, false)];
    for tick in [1, 2, 100_000] {
        let out = cycle(&mut ctl, tick, &waiting, []);
        assert!(out.messages.is_empty(), "tick {tick}: {:?}", out.messages);
        let held = HeldBack {
            reason: WaitReason::Release,
            blockers: vec![0],
        };
        assert_eq!(out.held_back, vec![None, Some(held)], "tick {tick}");
    }

    // the second is silent while the first leaves the crossing and arrives:
    // nothing for the second
    let gone = [report(&g, 0, "job-1", &first, 2, false)];
    let out = cycle(&mut ctl, 100_001, &gone, []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
    let out = cycle(&mut ctl, 100_002, &waiting, []);
    assert_eq!(orders(&out), [(1, 1, vec![c, m, d])]);
}

#[test]
fn the_second_robot_waits_for_the_first_at_a_crossing() {
    // A → M → B and C → M → D cross at M
    let layout = lif(
        &[
            ("A", -10.0, 0.0),
            ("M", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, -10.0),
            ("D", 0.0, 10.0),
        ],
        &[("A", "M"), ("M", "B"), ("C", "M"), ("M", "D")],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, m, b, c, d] = ["A", "M", "B", "C", "D"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);
    let (first, second) = ([a, m, b], [c, m, d]);

    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[c], 0, false),
    ];
    let out = cycle(&mut ctl, 0, &idle, [job(1, a, b), job(2, c, d)]);
    assert_eq!(orders(&out), [(0, 0, vec![a, m, b]), (1, 0, vec![c])]);

    // the first drives to the crossing and onto it: the second waits for it
    for (tick, at) in [(1, 0), (2, 1)] {
        let states = [
            report(&g, 0, "job-1", &first, at, true),
            report(&g, 1, "job-2", &second, 0, false),
        ];
        let out = cycle(&mut ctl, tick, &states, []);
        assert!(out.messages.is_empty(), "tick {tick}: {:?}", out.messages);
        let held = HeldBack {
            reason: WaitReason::Release,
            blockers: vec![0],
        };
        assert_eq!(out.held_back, vec![None, Some(held)], "tick {tick}");
    }

    // it has left the crossing
    let states = [
        report(&g, 0, "job-1", &first, 2, false),
        report(&g, 1, "job-2", &second, 0, false),
    ];
    let out = cycle(&mut ctl, 3, &states, []);
    assert_eq!(orders(&out), [(1, 1, vec![c, m, d])]);
    assert_eq!(ctl.completed().len(), 1);
}

/// Which robot the rules name for each of these nodes, and for each of these edges
/// (start, end).
fn holders(
    ctl: &Controller<TrafficAdapter>,
    graph: &Graph,
    nodes: &[NodeIdx],
    edges: &[(NodeIdx, NodeIdx)],
) -> (Vec<Option<usize>>, Vec<Option<usize>>) {
    let rules = ctl.policy();
    let nodes = nodes.iter().map(|&n| rules.node_holder(n)).collect();
    let edges = edges
        .iter()
        .map(|&(from, to)| {
            let edge = graph
                .edges
                .iter()
                .position(|e| (e.start, e.end) == (from, to));
            rules.edge_holder(edge.expect("an edge of the layout"))
        })
        .collect();
    (nodes, edges)
}

#[test]
fn a_node_or_edge_has_a_holder_from_its_release_until_it_is_left() {
    // A → M → B and C → M → D cross at M
    let layout = lif(
        &[
            ("A", -10.0, 0.0),
            ("M", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, -10.0),
            ("D", 0.0, 10.0),
        ],
        &[("A", "M"), ("M", "B"), ("C", "M"), ("M", "D")],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, m, b, c, d] = ["A", "M", "B", "C", "D"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);
    let (first, second) = ([a, m, b], [c, m, d]);
    let nodes = [a, m, b, c, d];
    let edges = [(a, m), (m, b), (c, m), (m, d)];
    let now = |ctl: &Controller<TrafficAdapter>| holders(ctl, &g, &nodes, &edges);
    let (r1, r2) = (Some(0), Some(1));

    // before a robot has reported, nothing is held
    assert_eq!(now(&ctl), (vec![None; 5], vec![None; 4]));
    // without a route each holds the node it stands on
    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[c], 0, false),
    ];
    cycle(&mut ctl, 0, &idle, []);
    assert_eq!(now(&ctl), (vec![r1, None, None, r2, None], vec![None; 4]));

    // the first is released to B; the second, which must wait, holds C only
    cycle(&mut ctl, 1, &idle, [job(1, a, b), job(2, c, d)]);
    assert_eq!(
        now(&ctl),
        (vec![r1, r1, r1, r2, None], vec![r1, r1, None, None])
    );

    // the first is on M: what is behind it is free
    let states = [
        report(&g, 0, "job-1", &first, 1, true),
        report(&g, 1, "job-2", &second, 0, false),
    ];
    cycle(&mut ctl, 2, &states, []);
    assert_eq!(
        now(&ctl),
        (vec![None, r1, r1, r2, None], vec![None, r1, None, None])
    );

    // it has arrived and has no route: it holds B. The second is released.
    let states = [
        report(&g, 0, "job-1", &first, 2, false),
        report(&g, 1, "job-2", &second, 0, false),
    ];
    cycle(&mut ctl, 3, &states, []);
    cycle(&mut ctl, 4, &states, []);
    assert_eq!(ctl.completed().len(), 1);
    assert_eq!(
        now(&ctl),
        (vec![None, r2, r1, r2, r2], vec![None, None, r2, r2])
    );
}

/// The nodes of the whole route of the order sent to `robot`.
fn route_of(out: &Outbox, robot: u32) -> Vec<NodeIdx> {
    let order = out.messages.iter().find_map(|m| match m {
        Message::Robot(m) if m.header.robot.slot() == robot => match &m.body {
            ToRobotBody::Order(order) => Some(order),
            _ => None,
        },
        _ => None,
    });
    let order = order.expect("an order");
    std::iter::once(order.start())
        .chain(order.legs().iter().map(|leg| leg.end))
        .collect()
}

/// Two ways from A to J, by U and, 0.34 m longer, by L; J leads on to B and to D.
/// R-1 stands on A and gets a job to B, R-2 stands before A and gets one to D, both
/// in one cycle. Returns their routes.
fn two_ways(weight: f64) -> [Vec<String>; 2] {
    let layout = lif(
        &[
            ("C", -10.0, 0.0),
            ("A", 0.0, 0.0),
            ("U", 20.0, 3.0),
            ("L", 20.0, -4.0),
            ("J", 40.0, 0.0),
            ("B", 50.0, 5.0),
            ("D", 50.0, -5.0),
        ],
        &[
            ("C", "A"),
            ("A", "U"),
            ("A", "L"),
            ("U", "J"),
            ("L", "J"),
            ("J", "B"),
            ("J", "D"),
        ],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, b, c, d] = ["A", "B", "C", "D"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);
    ctl.set_load_weight(weight);
    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[c], 0, false),
    ];
    let out = cycle(&mut ctl, 0, &idle, [job(1, a, b), job(2, c, d)]);
    [0, 1].map(|robot| {
        let route = route_of(&out, robot);
        route.iter().map(|&n| g.nodes[n].id.clone()).collect()
    })
}

#[test]
fn without_a_load_weight_a_route_takes_the_shorter_way_though_it_is_held() {
    let [first, second] = two_ways(0.0);
    assert_eq!(first, ["A", "U", "J", "B"]);
    assert_eq!(second, ["C", "A", "U", "J", "D"]);
}

#[test]
fn with_a_load_weight_a_route_takes_the_free_one_of_two_ways() {
    let [first, second] = two_ways(5.0);
    assert_eq!(first, ["A", "U", "J", "B"]);
    assert_eq!(second, ["C", "A", "L", "J", "D"]);
}

/// R-1 drives from A through P, a station of the type `kind`, to B. R-2 stands on
/// C, from where P is one edge away, and has `charge` percent from the second cycle
/// on (the dispatcher looks to the chargers before it gives out jobs, so in the
/// first cycle P is still free for it). R-2 gets nothing while P is released to
/// R-1, in the cycle of the job and while R-1 is on P, and goes there once R-1 has
/// left.
fn a_station_held_by_a_robot_passing(kind: &str, charge: f64) {
    let layout = lif(
        &[
            ("A", -10.0, 0.0),
            ("P", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, -10.0),
        ],
        &[("A", "P"), ("P", "B"), ("C", "P")],
    );
    let layout = with_station(layout, "P", kind);
    let g = Graph::from_lif(&layout).unwrap();
    let [a, p, b, c] = ["A", "P", "B", "C"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);
    ctl.set_charging(ChargePolicy {
        low: 25.0,
        high: 80.0,
        critical: 10.0,
    });
    let low = |mut report: FromRobot| {
        report.state.charge = charge;
        report
    };
    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[c], 0, false),
    ];
    let out = cycle(&mut ctl, 0, &idle, [job(1, a, b)]);
    assert_eq!(orders(&out), [(0, 0, vec![a, p, b])]);

    let on_it = [
        report(&g, 0, "job-1", &[a, p, b], 1, true),
        low(report(&g, 1, "", &[c], 0, false)),
    ];
    let out = cycle(&mut ctl, 1, &on_it, []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // R-1 is on B: P is free
    let gone = [
        report(&g, 0, "job-1", &[a, p, b], 2, false),
        low(report(&g, 1, "", &[c], 0, false)),
    ];
    let out = cycle(&mut ctl, 2, &gone, []);
    assert_eq!(orders(&out), [(1, 0, vec![c, p])]);
}

#[test]
fn no_robot_is_sent_to_a_charger_another_robot_holds() {
    a_station_held_by_a_robot_passing("charger", 20.0);
}

#[test]
fn no_robot_is_sent_to_a_parking_place_another_robot_holds() {
    a_station_held_by_a_robot_passing("parking", 100.0);
}

/// A parking place P at the end of R-1's way there, A - B - C - D - P, and a
/// second, Y, where R-2 stands. C - X - V - Y is a two-way line, which R-2 takes
/// westwards on its way over C to Z and W.
fn two_parking_places() -> Lif {
    let layout = lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 20.0, -10.0),
            ("P", 20.0, -20.0),
            ("X", 30.0, 0.0),
            ("V", 40.0, 0.0),
            ("Y", 50.0, 0.0),
            ("Z", 20.0, 10.0),
            ("W", 20.0, 20.0),
        ],
        &[
            ("A", "B"),
            ("B", "C"),
            ("C", "D"),
            ("D", "P"),
            ("P", "D"),
            ("D", "C"),
            ("C", "X"),
            ("X", "C"),
            ("X", "V"),
            ("V", "X"),
            ("V", "Y"),
            ("Y", "V"),
            ("C", "Z"),
            ("Z", "W"),
        ],
    );
    let mut layout = with_station(layout, "P", "parking");
    let second = r#"{"stationId":"T","interactionNodeIds":["Y"],"stationType":"parking"}"#;
    let stations = layout.origins[0].layouts[0].stations.as_mut().unwrap();
    stations.push(serde_json::from_str(second).unwrap());
    layout
}

#[test]
fn a_job_the_rules_cannot_take_leaves_the_parking_robot_on_its_trip() {
    let layout = two_parking_places();
    let g = Graph::from_lif(&layout).unwrap();
    let [a, b, c, d, p, x, v, y, z, w] =
        ["A", "B", "C", "D", "P", "X", "V", "Y", "Z", "W"].map(|id| g.node_idx(id).unwrap());
    let controller = || {
        let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
        Controller::with_policy(&config(g.clone()), adapter)
    };
    // the same run with and without the job that cannot be taken
    let (mut ctl, mut without) = (controller(), controller());
    let waiting = |ctl: &Controller<TrafficAdapter>| -> Vec<u64> {
        ctl.pending().map(|job| job.id).collect()
    };
    let (trip, round) = ([a, b, c, d, p], [y, v, x, c, z, w]);

    // R-1 is sent to P and released to C
    let idle = [
        report(&g, 0, "", &[a], 0, false),
        report(&g, 1, "", &[y], 0, false),
    ];
    for ctl in [&mut ctl, &mut without] {
        let out = cycle(ctl, 0, &idle, []);
        assert_eq!(orders(&out), [(0, 0, vec![a, b, c])]);
    }

    // R-2 gets job 1 and is released to X. Job 2, from X to V, is offered to R-1:
    // from C it would meet R-2, which has to pass C after it
    let states = [
        report(&g, 0, "park-0", &trip[..3], 0, true),
        report(&g, 1, "", &[y], 0, false),
    ];
    let out = cycle(&mut ctl, 1, &states, [job(1, y, w), job(2, x, v)]);
    let plain = cycle(&mut without, 1, &states, [job(1, y, w)]);
    assert_eq!(orders(&out), [(1, 0, vec![y, v, x])]);
    assert_eq!(out.messages, plain.messages);
    assert_eq!(waiting(&ctl), [2]);

    // R-1 goes on to P as if there had been no job 2, and R-2 behind it. Once D
    // is released to R-1, the rules would take job 2 (R-1 would come to C again
    // after R-2): it is not offered again on this trip, as an offer taken would
    // send R-1 another order
    let on_b = [
        report(&g, 0, "park-0", &trip[..3], 1, true),
        report(&g, 1, "job-1", &round[..3], 0, true),
    ];
    let on_d = [
        report(&g, 0, "park-0", &trip[..4], 3, true),
        report(&g, 1, "job-1", &round[..3], 2, false),
    ];
    for (tick, states) in [(2, &on_b), (3, &on_d)] {
        let out = cycle(&mut ctl, tick, states, []);
        let plain = cycle(&mut without, tick, states, []);
        assert!(!out.messages.is_empty(), "tick {tick}");
        assert_eq!(out.messages, plain.messages, "tick {tick}");
        assert_eq!(out.held_back, plain.held_back, "tick {tick}");
        assert_eq!(waiting(&ctl), [2], "tick {tick}");
    }

    // nor once R-2 has passed C, while R-1 is still on its trip
    let passed = [
        report(&g, 0, "park-0", &trip, 3, true),
        report(&g, 1, "job-1", &round, 4, true),
    ];
    for tick in 4..8 {
        let out = cycle(&mut ctl, tick, &passed, []);
        let plain = cycle(&mut without, tick, &passed, []);
        assert_eq!(out.messages, plain.messages, "tick {tick}");
        assert_eq!(waiting(&ctl), [2], "tick {tick}");
    }

    // it has arrived, so the trip has ended: it gets job 2
    let arrived = [
        report(&g, 0, "park-0", &trip, 4, false),
        report(&g, 1, "job-1", &round, 4, true),
    ];
    let out = cycle(&mut ctl, 8, &arrived, []);
    let given = orders(&out);
    assert!(
        matches!(&given[..], [(0, 0, nodes)] if nodes.starts_with(&[p, d])),
        "{given:?}"
    );
    assert!(waiting(&ctl).is_empty());
    assert!(ctl.rejected().is_empty());
}

#[test]
fn a_layout_that_gives_no_graph_is_an_error() {
    // an edge to a node that is not there
    let layout = lif(&[("A", 0.0, 0.0)], &[("A", "Z")]);
    let error = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap_err();
    assert_eq!(
        error,
        "no conflict map: the layout cannot be turned into a graph"
    );
}

/// The robots that are sent a `cancelOrder`, by slot.
fn cancelled(out: &Outbox) -> Vec<u32> {
    out.messages
        .iter()
        .filter_map(|m| {
            let Message::Robot(m) = m else {
                return None;
            };
            let ToRobotBody::InstantActions(actions) = &m.body else {
                return None;
            };
            actions
                .iter()
                .any(|a| matches!(a.kind, InstantKind::CancelOrder { .. }))
                .then(|| m.header.robot.slot())
        })
        .collect()
}

#[test]
fn a_robot_on_the_mouth_of_a_stub_steps_aside_for_the_one_in_it() {
    // P ends a spur from M; from M the way goes on to A, and F is a side node
    let layout = lif(
        &[
            ("P", 0.0, 0.0),
            ("M", 10.0, 0.0),
            ("A", 20.0, 0.0),
            ("F", 10.0, 10.0),
        ],
        &[
            ("P", "M"),
            ("M", "P"),
            ("M", "A"),
            ("A", "M"),
            ("M", "F"),
            ("F", "M"),
        ],
    );
    let layout = with_station(layout, "P", "parking");
    let g = Graph::from_lif(&layout).unwrap();
    let [p, m, a] = ["P", "M", "A"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);

    // R-1 stands in the stub and leaves it by M for A; R-2 stands on M and goes into it
    let idle = [
        report(&g, 0, "", &[p], 0, false),
        report(&g, 1, "", &[m], 0, false),
    ];
    let out = cycle(&mut ctl, 0, &idle, [job(1, p, a), job(2, p, p)]);
    assert!(cancelled(&out).is_empty(), "tick 0: {:?}", out.messages);

    // both stand for a minute: each holds what the other needs, so the one on M steps aside
    let standing = [
        report(&g, 0, "job-1", &[p], 0, false),
        report(&g, 1, "job-2", &[m], 0, false),
    ];
    cycle(&mut ctl, 1, &standing, []);
    let out = cycle(&mut ctl, 1300, &standing, []);
    assert_eq!(cancelled(&out), [1], "tick 1300: {:?}", out.messages);
}

/// The stub of the test above, but the way past M goes one way, M → F → Z → M, and the
/// robot that leaves the stub (R-1) takes it. R-2 on M has to step aside for it. With
/// `side` there is also the node G beside M, which no route passes. Returns the node R-2
/// is sent to step to, `None` if it is left where it is.
fn step_aside_from_a_one_way_road(side: bool) -> Option<&'static str> {
    let mut nodes = vec![
        ("P", 0.0, 0.0),
        ("M", 10.0, 0.0),
        ("F", 20.0, 0.0),
        ("Z", 20.0, 10.0),
    ];
    let mut edges = vec![("P", "M"), ("M", "P"), ("M", "F"), ("F", "Z"), ("Z", "M")];
    if side {
        nodes.push(("G", 10.0, -10.0));
        edges.extend([("M", "G"), ("G", "M")]);
    }
    let layout = with_station(lif(&nodes, &edges), "P", "parking");
    let g = Graph::from_lif(&layout).unwrap();
    let [p, m, z] = ["P", "M", "Z"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let mut ctl = Controller::with_policy(&config(g.clone()), adapter);

    let idle = [
        report(&g, 0, "", &[p], 0, false),
        report(&g, 1, "", &[m], 0, false),
    ];
    cycle(&mut ctl, 0, &idle, [job(1, p, z), job(2, p, p)]);
    let mut standing = [
        report(&g, 0, "job-1", &[p], 0, false),
        report(&g, 1, "job-2", &[m], 0, false),
    ];
    cycle(&mut ctl, 1, &standing, []);
    let out = cycle(&mut ctl, 1300, &standing, []);
    if cancelled(&out).is_empty() {
        return None;
    }
    assert_eq!(cancelled(&out), [1], "tick 1300: {:?}", out.messages);
    standing[1].state.instant_actions = vec![ActionState {
        id: ActionId::new("cancel-job-2"),
        kind: None,
        status: ActionStatus::Finished,
    }];
    let out = cycle(&mut ctl, 1301, &standing, []);
    let given = orders(&out);
    let (_, _, released) = given.iter().find(|(robot, ..)| *robot == 1).unwrap();
    let to = *released.last().unwrap();
    ["F", "G", "M", "P"]
        .into_iter()
        .find(|id| g.node_idx(id) == Some(to))
}

#[test]
fn a_robot_does_not_step_aside_onto_the_road_of_a_robot_waiting_to_pass_it() {
    // F is where R-1 goes next: from there R-2 would wait for R-1, which waits for it
    assert_eq!(step_aside_from_a_one_way_road(false), None);
    assert_eq!(step_aside_from_a_one_way_road(true), Some("G"));
}
