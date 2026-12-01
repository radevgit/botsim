//! The traffic module behind the controller when a robot refuses an order or an
//! update, or its order is cancelled: what the module holds and when it frees it.
//! Hand-written states, no simulator.
//!
//! Layout: `A → B → C → D → E` (robot 0's route) and `F → C → G` (robot 1's route),
//! which cross at `C`. The window is two nodes: robot 0 gets `A, B, C` at once and
//! `D` when it reaches `B`; robot 1 gets `F` while `C` is held by robot 0.

use std::sync::Arc;

use botsim_link::ids::ActionId;
use botsim_link::message::{FromRobot, ToRobotBody};
use botsim_link::state::{ActionState, ActionStatus, Error, ErrorKind, LastNode, Route, State};
use botsim_model::errors::{ErrorLevel, ErrorType};
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::robot::RobotId;
use botsim_model::spec::{Kinematics, Shape};
use botsim_server::controller::Controller;
use botsim_server::cycle::{Message, Outbox};
use botsim_server::order_builder::Plan;
use botsim_server::policy::{Ask, PolicyRobot, Setup, TrafficPolicy};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

mod hand;
use hand::{config, cycle, job, orders, report};

const RUNNING: ActionStatus = ActionStatus::Running;
const FINISHED: ActionStatus = ActionStatus::Finished;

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

/// The site: its graph, its controller and the nodes `A` to `H` (`G` is `h`).
struct Site {
    g: Graph,
    ctl: Controller<TrafficAdapter>,
    a: NodeIdx,
    b: NodeIdx,
    c: NodeIdx,
    d: NodeIdx,
    e: NodeIdx,
    f: NodeIdx,
    h: NodeIdx,
}

fn site() -> Site {
    let layout = lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 30.0, 0.0),
            ("E", 40.0, 0.0),
            ("F", 20.0, -10.0),
            ("G", 20.0, 10.0),
        ],
        &[
            ("A", "B"),
            ("B", "C"),
            ("C", "D"),
            ("D", "E"),
            ("F", "C"),
            ("C", "G"),
        ],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, b, c, d, e, f, h] =
        ["A", "B", "C", "D", "E", "F", "G"].map(|id| g.node_idx(id).unwrap());
    let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
    let ctl = Controller::with_policy(&config(g.clone()), adapter);
    Site {
        g,
        ctl,
        a,
        b,
        c,
        d,
        e,
        f,
        h,
    }
}

/// The state of `r` with `edit` applied.
fn with(mut r: FromRobot, edit: impl FnOnce(&mut State)) -> FromRobot {
    edit(&mut r.state);
    r
}

/// An error that names the order, as a robot reports a refused order.
fn refused(order: &str) -> Error {
    Error {
        kind: ErrorKind::Predefined(ErrorType::ValidationFailure),
        level: ErrorLevel::Warning,
        references: vec![(Arc::from("orderId"), Arc::from(order))],
        description: None,
        hint: None,
    }
}

fn action(id: &str, status: ActionStatus) -> ActionState {
    ActionState {
        id: ActionId::new(id),
        kind: None,
        status,
    }
}

/// The report of `robot` standing on `route[step]` with nothing ahead of it: what a
/// robot reports once it has stopped and has nothing left of its order.
fn stood(
    graph: &Graph,
    robot: usize,
    order: &str,
    route: &[NodeIdx],
    step: usize,
    driving: bool,
) -> FromRobot {
    let mut r = report(graph, robot, order, route, step, driving);
    r.state.route = Route::new(
        Some(LastNode {
            node: route[step],
            step: step as u32,
        }),
        Vec::new(),
        0,
    )
    .unwrap();
    r
}

/// The ids of the instant actions sent in `out`.
fn instant_ids(out: &Outbox) -> Vec<String> {
    out.messages
        .iter()
        .filter_map(|m| match m {
            Message::Robot(m) => match &m.body {
                ToRobotBody::InstantActions(list) => Some(list),
                _ => None,
            },
            _ => None,
        })
        .flatten()
        .map(|a| a.id.as_str().to_string())
        .collect()
}

/// Robot 0 gets `job-1` from `A` to `E` (released to `C`), and robot 1 gets `job-2`
/// from `F` to `G` (released to `F` only: `C` is held by robot 0).
fn start(s: &mut Site) {
    let idle = [
        report(&s.g, 0, "", &[s.a], 0, false),
        report(&s.g, 1, "", &[s.f], 0, false),
    ];
    let out = cycle(&mut s.ctl, 0, &idle, [job(1, s.a, s.e), job(2, s.f, s.h)]);
    assert_eq!(
        orders(&out),
        [(0, 0, vec![s.a, s.b, s.c]), (1, 0, vec![s.f])]
    );
}

/// Robot 0 on `job-1` at `B` with the update refused: the state keeps the error that
/// names the order.
fn refusing_at_b(s: &Site, driving: bool) -> FromRobot {
    let r1 = [s.a, s.b, s.c, s.d, s.e];
    with(report(&s.g, 0, "job-1", &r1, 1, driving), |st| {
        st.errors.push(refused("job-1"));
    })
}

/// Robot 0 at `B` on `job-1` with the cancel listed as `status`.
fn cancelling_at_b(s: &Site, status: ActionStatus, driving: bool) -> FromRobot {
    with(refusing_at_b(s, driving), |st| {
        st.instant_actions.push(action("cancel-job-1", status));
    })
}

/// Robot 0 stopped on `B` with nothing left, its cancel FINISHED.
fn cancelled_at_b(s: &Site) -> FromRobot {
    let r1 = [s.a, s.b, s.c, s.d, s.e];
    with(stood(&s.g, 0, "job-1", &r1, 1, false), |st| {
        st.instant_actions.push(action("cancel-job-1", FINISHED));
    })
}

/// Start, then robot 0's update is refused at `B`: its cancel is sent, and robot 1
/// waits behind what robot 0 still holds.
fn refused_update(s: &mut Site) {
    start(s);
    let r1 = [s.a, s.b, s.c, s.d, s.e];
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    let out = cycle(
        &mut s.ctl,
        1,
        &[report(&s.g, 0, "job-1", &r1, 1, false), waiting.clone()],
        [],
    );
    assert_eq!(orders(&out), [(0, 1, vec![s.c, s.d])]);
    let refusal = refusing_at_b(s, false);
    let out = cycle(&mut s.ctl, 2, &[refusal, waiting], []);
    assert_eq!(instant_ids(&out), ["cancel-job-1"]);
    assert!(orders(&out).is_empty(), "{:?}", orders(&out));
}

#[test]
fn a_refused_update_frees_what_it_held_only_once_its_cancel_is_over() {
    let mut s = site();
    refused_update(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    let (f, c, h) = (s.f, s.c, s.h);

    // the cancel is running and the robot has stopped: robot 0 is given up, and what
    // it held stays held while the cancel runs
    let running = cancelling_at_b(&s, RUNNING, false);
    let out = cycle(&mut s.ctl, 3, &[running.clone(), waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
    let out = cycle(&mut s.ctl, 4, &[running, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // the cancel is FINISHED and robot 0 stands on B with nothing left: C and D are
    // free, and robot 1 gets its route
    let done = cancelled_at_b(&s);
    let out = cycle(&mut s.ctl, 5, &[done.clone(), waiting.clone()], []);
    assert_eq!(orders(&out), [(1, 1, vec![f, c, h])]);

    // the same report again sends nothing
    let out = cycle(&mut s.ctl, 6, &[done, waiting], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
}

#[test]
fn a_cancel_that_finishes_while_the_robot_still_drives_frees_nothing() {
    let mut s = site();
    refused_update(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    let r1 = [s.a, s.b, s.c, s.d, s.e];

    // FINISHED while the robot still drives: nothing is proven, nothing is freed
    let finished_driving = with(stood(&s.g, 0, "job-1", &r1, 1, true), |st| {
        st.instant_actions.push(action("cancel-job-1", FINISHED));
    });
    let out = cycle(&mut s.ctl, 3, &[finished_driving, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // stopped, with nothing left: given up on this report, freed on the next one
    let done = cancelled_at_b(&s);
    let out = cycle(&mut s.ctl, 4, &[done, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
    let out = cycle(&mut s.ctl, 5, &[waiting], []);
    assert_eq!(orders(&out), [(1, 1, vec![s.f, s.c, s.h])]);
}

#[test]
fn a_silent_robot_holds_what_its_cancel_held_until_it_reports_the_cancel_over() {
    let mut s = site();
    refused_update(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    // robot 0 is silent for many cycles: nothing is freed
    for tick in 3..20 {
        let out = cycle(&mut s.ctl, tick, std::slice::from_ref(&waiting), []);
        assert!(out.messages.is_empty(), "tick {tick}: {:?}", out.messages);
    }
    let done = cancelled_at_b(&s);
    let out = cycle(&mut s.ctl, 20, &[done, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
    let out = cycle(&mut s.ctl, 21, &[waiting], []);
    assert_eq!(orders(&out), [(1, 1, vec![s.f, s.c, s.h])]);
}

#[test]
fn a_cancel_that_fails_for_want_of_an_order_is_over_and_any_other_failure_holds() {
    let mut s = site();
    refused_update(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    let r1 = [s.a, s.b, s.c, s.d, s.e];
    let running = cancelling_at_b(&s, RUNNING, false);
    let out = cycle(&mut s.ctl, 3, &[running, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // another failure of the cancel: not a proof, robot 1 waits
    let other_failure = with(stood(&s.g, 0, "job-1", &r1, 1, false), |st| {
        st.instant_actions
            .push(action("cancel-job-1", ActionStatus::Failed));
        st.errors.push(Error {
            kind: ErrorKind::Predefined(ErrorType::InvalidInstantAction),
            level: ErrorLevel::Warning,
            references: vec![(Arc::from("actionId"), Arc::from("cancel-job-1"))],
            description: None,
            hint: None,
        });
    });
    let out = cycle(&mut s.ctl, 4, &[other_failure, waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
    let out = cycle(&mut s.ctl, 5, std::slice::from_ref(&waiting), []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // NO_ORDER_TO_CANCEL for the cancel: the robot had no order, so nothing is driven
    let no_order = with(stood(&s.g, 0, "job-1", &r1, 1, false), |st| {
        st.instant_actions
            .push(action("cancel-job-1", ActionStatus::Failed));
        st.errors.push(Error {
            kind: ErrorKind::Predefined(ErrorType::NoOrderToCancel),
            level: ErrorLevel::Warning,
            references: vec![(Arc::from("actionId"), Arc::from("cancel-job-1"))],
            description: None,
            hint: None,
        });
    });
    let out = cycle(&mut s.ctl, 6, &[no_order, waiting], []);
    assert_eq!(orders(&out), [(1, 1, vec![s.f, s.c, s.h])]);
}

#[test]
fn a_new_order_refused_and_never_taken_frees_what_it_held_on_the_report_that_shows_it() {
    let mut s = site();
    start(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    // robot 0 never took its order: it refuses it, standing on A with nothing of the
    // order left. That report shows the order is not driven, so C is free at once.
    let refusal = with(report(&s.g, 0, "", &[s.a], 0, false), |st| {
        st.errors.push(refused("job-1"));
    });
    let out = cycle(&mut s.ctl, 1, &[refusal.clone(), waiting.clone()], []);
    assert_eq!(orders(&out), [(1, 1, vec![s.f, s.c, s.h])]);
    let out = cycle(&mut s.ctl, 2, &[refusal, waiting], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);
}

#[test]
fn a_new_order_waiting_behind_a_cancel_starts_once_the_cancel_is_over() {
    let mut s = site();
    refused_update(&mut s);
    let waiting = report(&s.g, 1, "job-2", &[s.f, s.c, s.h], 0, false);
    let (b, e) = (s.b, s.e);
    let running = cancelling_at_b(&s, RUNNING, false);
    let out = cycle(&mut s.ctl, 3, &[running.clone(), waiting.clone()], []);
    assert!(out.messages.is_empty(), "{:?}", out.messages);

    // a new job for robot 0 waits behind the cancel: its order goes out from B, and it
    // is released to B only, C being held by robot 1 through the cancelled route
    let out = cycle(&mut s.ctl, 4, &[running, waiting.clone()], [job(3, b, e)]);
    assert_eq!(orders(&out), [(0, 0, vec![b])]);

    // the cancel is over: robot 1 gets its route, and the waiting order is started
    let done = cancelled_at_b(&s);
    let out = cycle(&mut s.ctl, 5, &[done, waiting], []);
    assert_eq!(orders(&out), [(1, 1, vec![s.f, s.c, s.h])]);
}

#[test]
fn a_route_never_sent_frees_what_it_held_at_once() {
    // The controller builds no message it cannot send for these layouts, so this
    // calls the policy directly: a route placed, released to C, and given up before
    // any message of it was sent.
    let layout = lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 30.0, 0.0),
            ("E", 40.0, 0.0),
        ],
        &[("A", "B"), ("B", "C"), ("C", "D"), ("D", "E")],
    );
    let g = Graph::from_lif(&layout).unwrap();
    let [a, b, c, d, e] = ["A", "B", "C", "D", "E"].map(|id| g.node_idx(id).unwrap());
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
    let edge = |from, to| {
        g.edges
            .iter()
            .position(|x| x.start == from && x.end == to)
            .unwrap()
    };
    let plan = Plan {
        nodes: vec![a, b, c, d, e],
        edges: vec![edge(a, b), edge(b, c), edge(c, d), edge(d, e)],
        actions: vec![Vec::new(); 5],
    };
    let state = report(&g, 0, "", &[a], 0, false).state;
    let ask = Ask {
        robot: 0,
        state: &state,
        route: &plan,
        at: 0,
        released_through: 0,
        limit: 2,
        elapsed: 0.0,
    };
    let release = adapter.place(&ask);
    assert_eq!(release.through, 2);
    assert_eq!(adapter.node_holder(c), Some(0));

    // no message was sent: nothing of the route is driven, and it is free at once
    adapter.route_dropped(0, &plan, 2, None);
    assert_eq!(adapter.node_holder(b), None);
    assert_eq!(adapter.node_holder(c), None);
    // the robot still stands on its first node
    assert_eq!(adapter.node_holder(a), Some(0));
}
