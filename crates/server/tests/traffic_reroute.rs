//! A refused update that was a reroute past the part the robot held, at the adapter:
//! the controller cannot be driven into this state with the layouts the hand harness
//! builds (a reroute comes from a robot standing on the way), so the policy's calls
//! are made in the order the controller makes them.
//!
//! Layout: `A → B → C → D → F` (the first way) and `C → E → F` (the second way).
//! Robot 1 stands on `D` with a route that ends there, so robot 0 may not take `D`.

use botsim_link::ids::ActionId;
use botsim_link::ids::OrderId;
use botsim_link::message::{FromRobot, Millis};
use botsim_link::state::{ActionState, ActionStatus, LastNode, Route};
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::robot::RobotId;
use botsim_model::spec::{Kinematics, Shape};
use botsim_server::cycle::Known;
use botsim_server::order_builder::Plan;
use botsim_server::policy::{ActiveRoute, Ask, Fleet, PolicyRobot, Setup, TrafficPolicy};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

#[allow(dead_code)]
mod hand;
use hand::report;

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

/// The route through these nodes, as a plan with the edges between them.
fn plan(g: &Graph, nodes: &[NodeIdx]) -> Plan {
    let edges = nodes
        .windows(2)
        .map(|w| {
            g.edges
                .iter()
                .position(|e| e.start == w[0] && e.end == w[1])
                .expect("an edge of the layout")
        })
        .collect();
    Plan {
        nodes: nodes.to_vec(),
        edges,
        actions: vec![Vec::new(); nodes.len()],
    }
}

/// The state of a robot on `order` standing on `route[step]`, nothing ahead of it,
/// with `action` (`cancel-job-1`) in `status` if given.
fn stood(
    g: &Graph,
    order: &str,
    route: &[NodeIdx],
    step: usize,
    action: Option<ActionStatus>,
) -> FromRobot {
    let mut r = report(g, 0, order, route, step, false);
    r.state.route = Route::new(
        Some(LastNode {
            node: route[step],
            step: step as u32,
        }),
        Vec::new(),
        0,
    )
    .unwrap();
    if let Some(status) = action {
        r.state.instant_actions.push(ActionState {
            id: ActionId::new("cancel-job-1"),
            kind: None,
            status,
        });
    }
    r
}

#[test]
fn a_refused_reroute_past_the_common_part_holds_until_the_cancel_is_over() {
    let layout = lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 30.0, 0.0),
            ("F", 40.0, 0.0),
            ("E", 25.0, 10.0),
        ],
        &[
            ("A", "B"),
            ("B", "C"),
            ("C", "D"),
            ("D", "F"),
            ("C", "E"),
            ("E", "F"),
        ],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, b, c, d, f, e] = ["A", "B", "C", "D", "F", "E"].map(|id| g.node_idx(id).unwrap());
    let mut adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let types = ["ACME/X1".to_string()];
    let shape = Shape::Rect {
        cx: 0.0,
        cy: 0.0,
        half_length: 0.6,
        half_width: 0.4,
    };
    let robots: Vec<PolicyRobot> = ["R-1", "R-2"]
        .iter()
        .map(|serial| PolicyRobot {
            id: RobotId::new("ACME", serial),
            series: "X1".into(),
            type_idx: 0,
            shape,
            omnidirectional: false,
        })
        .collect();
    adapter.start(&Setup {
        graph: &g,
        types: &types,
        robots: &robots,
        zones: None,
    });
    let way = [a, b, c, d, f];
    let detour = [a, b, c, e, f];

    // robot 0 is placed on the first way and released to C
    let state = report(&g, 0, "", &[a], 0, false).state;
    let x = plan(&g, &way);
    let ask = Ask {
        robot: 0,
        state: &state,
        route: &x,
        at: 0,
        released_through: 0,
        limit: 2,
        elapsed: 0.0,
    };
    assert_eq!(adapter.place(&ask).through, 2);

    // robot 1 stands on D, and its route ends there: robot 0 may not take D
    adapter.idle(1, d);
    let at_b = report(&g, 0, "job-1", &way, 1, false).state;
    let ask = Ask {
        robot: 0,
        state: &at_b,
        route: &x,
        at: 1,
        released_through: 2,
        limit: 3,
        elapsed: 0.0,
    };
    let release = adapter.release(&ask);
    assert_eq!(release.through, 2);
    let wish = release.reroute.expect("a reroute past D");
    assert!(wish.avoid.contains(&d), "{wish:?}");

    // the controller takes the detour, released to E, and sends the update: the robot
    // refuses it (E → F), and the old route is restored
    let y = plan(&g, &detour);
    adapter.route_changed(0, &y);
    let ask = Ask {
        robot: 0,
        state: &at_b,
        route: &y,
        at: 1,
        released_through: 2,
        limit: 3,
        elapsed: 0.0,
    };
    assert_eq!(adapter.release(&ask).through, 3);
    assert_eq!(adapter.node_holder(e), Some(0));
    adapter.route_changed(0, &x);
    // what was released of the detour is held: the restore is no way to free it
    assert_eq!(adapter.node_holder(e), Some(0));
    assert_eq!(adapter.node_holder(c), Some(0));
    assert_eq!(adapter.node_holder(d), Some(1));

    // the robot has stopped on C: the controller gives up the route, and the cancel
    // is still running
    adapter.route_dropped(0, &x, 2, Some(&OrderId::new("job-1")));
    let robots_states = |state: FromRobot, robot1: FromRobot| {
        vec![
            Known {
                report: state,
                new: true,
            },
            Known {
                report: robot1,
                new: true,
            },
        ]
    };
    let idle_at_d = report(&g, 1, "", &[d], 0, false);
    let routes: [Option<ActiveRoute>; 2] = [None, None];
    let running = stood(&g, "job-1", &detour, 2, Some(ActionStatus::Running));
    let known = robots_states(running, idle_at_d.clone());
    let fleet = Fleet {
        now: Millis(0),
        elapsed: 0.0,
        robots: &known,
        routes: &routes,
    };
    adapter.cycle_start(&fleet);
    assert_eq!(
        adapter.node_holder(e),
        Some(0),
        "still held while the cancel runs"
    );
    assert_eq!(adapter.node_holder(c), Some(0));

    // the cancel is FINISHED: E is free, the node the robot stands on is not
    let done = stood(&g, "job-1", &detour, 2, Some(ActionStatus::Finished));
    let known = robots_states(done, idle_at_d);
    let fleet = Fleet {
        now: Millis(0),
        elapsed: 0.0,
        robots: &known,
        routes: &routes,
    };
    adapter.cycle_start(&fleet);
    assert_eq!(adapter.node_holder(e), None);
    assert_eq!(adapter.node_holder(c), Some(0));
    assert_eq!(adapter.node_holder(d), Some(1));
}
