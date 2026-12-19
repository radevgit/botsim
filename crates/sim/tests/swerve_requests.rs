//! A simulated robot that could go round a chair inside the corridor stands where
//! the way round begins and asks for it (`edgeRequest` with its
//! `intermediatePath`). The answers are written by hand.

use botsim_link::message::{Header, Millis, ToRobot, ToRobotBody};
use botsim_link::response::{Grant, Response};
use botsim_link::state::{RequestStatus, State};
use botsim_model::collision::{Body, gap, place};
use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::observer::RobotStatus;
use botsim_sim::obstacle::ObstacleSpec;
use botsim_sim::robot::Reception;
use botsim_sim::world::World;
use togo::prelude::{Circle, point};
use vda5050::factsheet::Factsheet;
use vda5050::instant_actions::InstantActions;
use vda5050::order::Order;
use vdma_lif::Lif;

mod vda_port;
use vda_port::VdaWorld;

const DT: f64 = 0.05;

fn id() -> RobotId {
    RobotId::new("ACME", "R-1")
}

/// 1.2 m long, 0.8 m wide, braking 0.8 m/s², slowed to `speed`.
fn spec(speed: f64) -> RobotSpec {
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    let mut spec = RobotSpec::from_factsheet(&f).unwrap();
    spec.limits.max_speed = speed;
    spec
}

/// A robot on A of A(0,0) – B(10,0), sent to B with this corridor, and a chair at
/// x = 5 until second 60.
fn world(speed: f64, left: f64, release_required: bool) -> World {
    world_with_chair(5.0, speed, left, release_required)
}

fn world_with_chair(chair: f64, speed: f64, left: f64, release_required: bool) -> World {
    let lif: Lif = serde_json::from_str(include_str!("data/three_nodes.lif.json")).unwrap();
    let g = Graph::from_lif(&lif).unwrap();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    w.add_robot(id(), spec(speed), ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w.set_safety_stop(true);
    let map = w.graph().maps[0].clone();
    w.add_obstacle(ObstacleSpec {
        id: "chair".into(),
        map,
        x: chair,
        y: 0.0,
        diameter: 0.5,
        from: 0.0,
        until: Some(60.0),
    })
    .unwrap();
    let json = format!(
        r#"{{"headerId":1,"timestamp":"2026-11-21T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","orderId":"o1","orderUpdateId":0,
        "nodes":[{{"nodeId":"A","sequenceId":0,"released":true,"actions":[]}},
                 {{"nodeId":"B","sequenceId":2,"released":true,"actions":[]}}],
        "edges":[{{"edgeId":"A-B","sequenceId":1,"released":true,"actions":[],
                  "corridor":{{"leftWidth":{left},"rightWidth":0.5,
                  "corridorReferencePoint":"CONTOUR",
                  "releaseRequired":{release_required}}}}}]}}"#
    );
    let order: Order = serde_json::from_str(&json).unwrap();
    assert_eq!(w.send_order(&order), Ok(Reception::Accepted));
    w
}

fn run(w: &mut World, seconds: f64) {
    for _ in 0..(seconds / DT).round() as u64 {
        w.step();
    }
}

fn x(w: &World) -> f64 {
    w.pose(&id()).unwrap().x
}

fn report(w: &mut World) -> State {
    let no = w.robot_no(&id()).unwrap();
    w.report(no).unwrap().state
}

/// The status of each request the robot states.
fn statuses(w: &mut World) -> Vec<RequestStatus> {
    let state = report(w);
    state
        .edge_requests
        .iter()
        .flatten()
        .map(|q| q.status)
        .collect()
}

/// The same answer to every request the robot states.
fn answer(w: &mut World, grant: Grant) {
    let responses = report(w)
        .edge_requests
        .unwrap()
        .iter()
        .map(|q| Response {
            request: q.id.clone(),
            grant,
            lease_expiry: None,
        })
        .collect();
    let message = ToRobot {
        header: Header {
            robot: w.robot_no(&id()).unwrap(),
            seq: 1,
            time: Millis(0),
        },
        body: ToRobotBody::Responses(responses),
    };
    w.send(&message).unwrap();
}

/// A robot on A of A(0,0) – M – B(10,0), M at `middle`, a chair at x = 5; the order
/// allows `across` m to each side of the line at M (`None`: nothing). `through`:
/// the robot drives through nodes.
fn world_over_a_node(middle: f64, across: Option<f64>, through: bool) -> World {
    let ty = r#""mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
    let node = |id: &str, x: f64| {
        format!(
            r#"{{"nodeId":"{id}","mapId":"m1","nodePosition":{{"x":{x},"y":0.0}},
            "mobileRobotTypeNodeProperties":[{{{ty}}}]}}"#
        )
    };
    let edge = |a: &str, b: &str| {
        format!(
            r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}",
            "mobileRobotTypeEdgeProperties":[{{{ty}}}]}}"#
        )
    };
    let lif: Lif = serde_json::from_str(&format!(
        r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-20T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[{},{},{}],"edges":[{},{}]}}]}}]}}"#,
        node("A", 0.0),
        node("M", middle),
        node("B", 10.0),
        edge("A", "M"),
        edge("M", "B"),
    ))
    .unwrap();
    let g = Graph::from_lif(&lif).unwrap();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    w.add_robot(id(), spec(0.5), ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w.set_safety_stop(true);
    w.set_pass_through(through);
    w.add_obstacle(ObstacleSpec {
        id: "chair".into(),
        map: "m1".into(),
        x: 5.0,
        y: 0.0,
        diameter: 0.5,
        from: 0.0,
        until: Some(60.0),
    })
    .unwrap();
    let position = across.map_or(String::new(), |a| {
        format!(
            r#""nodePosition":{{"x":{middle},"y":0.0,"mapId":"m1",
            "allowedDeviationXY":{{"a":{a},"b":0.1,"theta":1.5707963267948966}}}},"#
        )
    });
    let corridor = r#""corridor":{"leftWidth":2.0,"rightWidth":0.5,
        "corridorReferencePoint":"CONTOUR","releaseRequired":true}"#;
    let json = format!(
        r#"{{"headerId":1,"timestamp":"2026-11-21T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","orderId":"o1","orderUpdateId":0,
        "nodes":[{{"nodeId":"A","sequenceId":0,"released":true,"actions":[]}},
                 {{"nodeId":"M","sequenceId":2,"released":true,{position}"actions":[]}},
                 {{"nodeId":"B","sequenceId":4,"released":true,"actions":[]}}],
        "edges":[{{"edgeId":"A-M","sequenceId":1,"released":true,"actions":[],{corridor}}},
                 {{"edgeId":"M-B","sequenceId":3,"released":true,"actions":[],{corridor}}}]}}"#
    );
    let order: Order = serde_json::from_str(&json).unwrap();
    assert_eq!(w.send_order(&order), Ok(Reception::Accepted));
    w
}

/// M in the bend of the way round, and beside the chair: the robot passes beside it
/// without stopping or turning on the spot.
#[test]
fn over_a_node_it_drives_round_beside_it() {
    for middle in [4.0, 5.0] {
        let mut w = world_over_a_node(middle, Some(1.0), true);
        run(&mut w, 20.0);
        assert_eq!(statuses(&mut w), [RequestStatus::Requested; 2], "{middle}");
        answer(&mut w, Grant::Granted);

        let mut before = w.pose(&id()).unwrap();
        let (mut aside, mut passed_beside) = (0.0_f64, false);
        for _ in 0..(30.0 / DT) as u64 {
            w.step();
            let p = w.pose(&id()).unwrap();
            aside = aside.max(p.y);
            // no jump of the heading, at the node either
            assert!((p.heading - before.heading).abs() < 0.1, "{middle} {p:?}");
            if p.y > 0.05 {
                assert_eq!(statuses(&mut w), [RequestStatus::Granted; 2], "{p:?}");
                assert_eq!(w.snapshot().robots[0].status, RobotStatus::Driving);
                assert!(p.x > before.x, "{middle}: stands or turns at {p:?}");
                passed_beside |= report(&mut w).last_step() == 1;
            }
            before = p;
        }
        assert!(
            aside > 0.6 && passed_beside,
            "{middle}: {aside} {passed_beside}"
        );
        let p = w.pose(&id()).unwrap();
        assert!(
            (p.x - 10.0).abs() < 0.01 && p.y.abs() < 1e-6,
            "{middle} {p:?}"
        );
        assert!(p.heading.abs() < 1e-6, "{middle} {p:?}");
        assert_eq!(statuses(&mut w), []);
        assert_eq!(w.obstacle_report().unwrap().contacts, 0);
    }
}

/// A node the order lets the robot pass only on the line, or too near it, or a
/// robot that stops at every node: it does not ask for a way it may not drive.
#[test]
fn over_a_node_it_may_not_pass_it_stops_at_its_field() {
    for (across, through) in [(None, true), (Some(0.3), true), (Some(1.0), false)] {
        let mut w = world_over_a_node(5.0, across, through);
        run(&mut w, 20.0);
        let at = x(&w);
        assert!(at > 3.5 && at < 4.15, "{across:?} {through}: x = {at}");
        assert_eq!(statuses(&mut w), [], "{across:?} {through}");
    }
}

/// Cancelled before the node, it does not stop beside it.
#[test]
fn cancelled_before_the_node_it_finishes_the_way() {
    let mut w = world_over_a_node(5.0, Some(1.0), true);
    run(&mut w, 20.0);
    answer(&mut w, Grant::Granted);
    let mut steps = 0;
    while w.pose(&id()).unwrap().y < 0.4 {
        w.step();
        steps += 1;
        assert!(steps < 1000, "never left the line");
    }
    assert!(x(&w) < 5.0);
    cancel(&mut w);
    run(&mut w, 0.2);
    assert_eq!(statuses(&mut w), [RequestStatus::Granted; 2]);
    run(&mut w, 40.0);
    assert_eq!(statuses(&mut w), []);
    let p = w.pose(&id()).unwrap();
    assert!((p.x - 10.0).abs() < 0.01 && p.y.abs() < 1e-6, "{p:?}");
}

#[test]
fn a_robot_stands_where_the_way_round_begins_and_asks() {
    let mut w = world(0.5, 2.0, true);
    run(&mut w, 20.0);
    let at = x(&w);
    // the last place to start a way round is well before the protective field's stop
    assert!(at > 2.0 && at < 3.8, "stands at x = {at}");
    let state = report(&mut w);
    assert!(!state.driving);
    assert!(!state.field_violation);
    let requests = state.edge_requests.unwrap();
    assert_eq!(requests.len(), 1);
    assert_eq!(requests[0].sequence_id, 1);
    assert_eq!(requests[0].edge, w.graph().edge_idx("A-B").unwrap());
    assert_eq!(requests[0].status, RequestStatus::Requested);
    // the path starts where the robot stands and goes round on the left
    let path = state.intermediate_path.unwrap();
    assert!((path[0].x - at).abs() < 0.01 && path[0].y.abs() < 0.01);
    assert!(path.iter().any(|p| p.y > 0.5));
    // a viewer shows it stopped by the chair
    assert_eq!(w.snapshot().robots[0].status, RobotStatus::Obstructed);
    let stops = w.obstacle_report().unwrap();
    assert_eq!((stops.stops, stops.contacts), (1, 0));
    assert!(stops.stopped_seconds > 5.0, "{stops:?}");
}

fn cancel(w: &mut World) {
    let cancel: InstantActions = serde_json::from_str(
        r#"{"headerId":1,"timestamp":"2026-11-21T10:00:00.000Z","version":"3.0.1",
        "manufacturer":"ACME","serialNumber":"R-1","actions":[
        {"actionId":"x","actionType":"cancelOrder","blockingType":"NONE"}]}"#,
    )
    .unwrap();
    w.send_instant_actions(&cancel).unwrap();
}

/// The gap (m) from the robot's body, taken as its rectangle, to the chair.
fn gap_to_chair(w: &World) -> f64 {
    let p = w.pose(&id()).unwrap();
    let shape = spec(0.5).shape;
    let chair = Body::Circle(Circle::new(point(5.0, 0.0), 0.25));
    gap(&place(&shape, p.x, p.y, p.heading), &chair)
}

#[test]
fn granted_it_drives_round_and_returns_to_its_line() {
    let mut w = world(0.5, 2.0, true);
    run(&mut w, 20.0);
    let at = x(&w);
    answer(&mut w, Grant::Queued);
    run(&mut w, 1.0);
    assert_eq!(statuses(&mut w), [RequestStatus::Queued]);
    assert_eq!(x(&w), at);
    answer(&mut w, Grant::Granted);

    let (mut nearest, mut aside, mut off_the_line) = (f64::MAX, 0.0_f64, 0);
    for _ in 0..(30.0 / DT) as u64 {
        w.step();
        let p = w.pose(&id()).unwrap();
        nearest = nearest.min(gap_to_chair(&w));
        aside = aside.max(p.y);
        if p.y.abs() > 0.05 {
            off_the_line += 1;
            assert_eq!(statuses(&mut w), [RequestStatus::Granted], "at x = {}", p.x);
            assert_eq!(w.snapshot().robots[0].status, RobotStatus::Driving);
            // the path begins where the robot is
            let path = report(&mut w).intermediate_path.unwrap();
            assert!((path[0].x - p.x).hypot(path[0].y - p.y) < 0.11);
        }
    }
    assert!(off_the_line > 20, "{off_the_line} steps beside the line");
    assert!(aside > 0.6 && aside < 1.0, "{aside} m to the left");
    assert!(nearest > 0.08, "{nearest} m from the chair");
    // back on the line, past the chair that is still there, and arrived
    let p = w.pose(&id()).unwrap();
    assert!((p.x - 10.0).abs() < 0.01 && p.y.abs() < 1e-6, "{p:?}");
    assert!(p.heading.abs() < 1e-6, "{p:?}");
    let state = report(&mut w);
    assert_eq!((state.edge_requests, state.intermediate_path), (None, None));
    assert!(state.route.ahead().is_empty(), "{:?}", state.route);
    assert_eq!(w.obstacle_report().unwrap().contacts, 0);
}

/// Here the way is back on the line only just before the node: the robot still
/// arrives heading along the line.
#[test]
fn a_way_round_that_ends_at_the_node_leaves_the_heading_straight() {
    let mut w = world_with_chair(8.1, 0.5, 2.0, true);
    run(&mut w, 30.0);
    answer(&mut w, Grant::Granted);
    run(&mut w, 30.0);
    let p = w.pose(&id()).unwrap();
    assert!((p.x - 10.0).abs() < 0.01 && p.y.abs() < 1e-6, "{p:?}");
    assert!(p.heading.abs() < 1e-6, "{p:?}");
}

/// Off the line it finishes the way round, holding its floor, whatever happens.
#[test]
fn cancelled_beside_the_line_it_keeps_its_request_until_it_is_back() {
    let mut w = world(0.5, 2.0, true);
    run(&mut w, 20.0);
    answer(&mut w, Grant::Granted);
    let mut steps = 0;
    while w.pose(&id()).unwrap().y < 0.5 {
        w.step();
        steps += 1;
        assert!(steps < 1000, "never left the line");
    }
    cancel(&mut w);
    run(&mut w, 0.2);
    assert_eq!(statuses(&mut w), [RequestStatus::Granted]);
    run(&mut w, 40.0);
    assert_eq!(statuses(&mut w), []);
    let p = w.pose(&id()).unwrap();
    assert!((p.x - 10.0).abs() < 0.01 && p.y.abs() < 1e-6, "{p:?}");
}

#[test]
fn refused_it_asks_no_more_and_stays() {
    let mut w = world(0.5, 2.0, true);
    run(&mut w, 20.0);
    let at = x(&w);
    answer(&mut w, Grant::Rejected);
    run(&mut w, 20.0);
    assert_eq!(statuses(&mut w), []);
    assert_eq!(x(&w), at);
    run(&mut w, 40.0);
    assert!((x(&w) - 10.0).abs() < 0.01, "arrived, x = {}", x(&w));
}

#[test]
fn a_cancelled_order_takes_its_requests_along() {
    let mut w = world(0.5, 2.0, true);
    run(&mut w, 20.0);
    cancel(&mut w);
    assert_eq!(statuses(&mut w), []);
}

/// No way round, or none that has to be asked for: the protective field stops the
/// robot as before, and it asks for nothing.
#[test]
fn without_a_way_to_ask_for_it_stops_at_its_field() {
    // a narrow corridor; a corridor that needs no release; a robot too fast to
    // stop where a way round would still begin
    for (speed, left, release) in [(0.5, 0.5, true), (0.5, 2.0, false), (1.5, 2.0, true)] {
        let mut w = world(speed, left, release);
        run(&mut w, 20.0);
        let at = x(&w);
        assert!(at > 3.5 && at < 4.15, "{speed} {left} {release}: x = {at}");
        assert_eq!(statuses(&mut w), [], "{speed} {left} {release}");
    }
}
