//! RELEASE zones under the traffic rules, with the controller and state reports
//! written by hand.

use std::sync::Arc;

use botsim_link::ids::{RequestId, ZoneId, ZoneSetId};
use botsim_link::message::{FromRobot, Millis, ToRobotBody};
use botsim_link::response::Grant;
use botsim_link::state::{
    Error, ErrorKind, LastNode, RequestStatus, Route, ZoneRequest, ZoneRequestType, ZoneSetInfo,
};
use botsim_link::zone_set::{Zone as LinkZone, ZoneKind as LinkZoneKind, ZoneSet as LinkZoneSet};
use botsim_model::errors::{ErrorLevel, ErrorType};
use botsim_model::graph::Graph;
use botsim_model::graph::NodeIdx;
use botsim_model::robot::{RobotId, RobotNo};
use botsim_model::spec::{Kinematics, Shape};
use botsim_model::waiting::{HeldBack, WaitReason};
use botsim_model::zones::Zones;
use botsim_server::controller::Controller;
use botsim_server::cycle::{Config, FleetRobot, Message, Outbox, robot_no};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vda5050::zone_set::ZoneSet as VdaZoneSet;
use vdma_lif::Lif;

#[allow(dead_code)]
mod hand;
use hand::{cycle, job, report};

/// A layout of these nodes (id, x, y) and edges (from, to) for ACME/X1; edge ids are
/// "from-to".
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
    let json = format!(
        r#"{{"metaInformation":{{"lifId":"zones","creator":"radevgit","exportTimestamp":"2026-12-01T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[{}],"edges":[{}]}}]}}]}}"#,
        nodes.join(","),
        edges.join(",")
    );
    serde_json::from_str(&json).unwrap()
}

/// Two lanes, X1 → Y1 along y = 0 and X2 → Y2 along y = 5, for the two robots.
fn lanes() -> Lif {
    lif(
        &[
            ("X1", -10.0, 0.0),
            ("Y1", 10.0, 0.0),
            ("X2", -10.0, 5.0),
            ("Y2", 10.0, 5.0),
        ],
        &[("X1", "Y1"), ("X2", "Y2")],
    )
}

fn robot_type() -> TypeRef {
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

/// A zone: (id, x0, y0, x1, y1), a rectangle, RELEASE.
type Rect = (&'static str, f64, f64, f64, f64);

/// The zone `gate`: x -2 … 2, y -1 … 6; both lanes run through it.
const GATE: Rect = ("gate", -2.0, -1.0, 2.0, 6.0);

/// The zone set (in the form of the module's checks and of the controller's
/// messages) with these zones, in this order, on map M.
fn zone_sets(zones: &[Rect]) -> (VdaZoneSet, LinkZoneSet) {
    let vda_zones: Vec<String> = zones
        .iter()
        .map(|&(id, x0, y0, x1, y1)| {
            format!(
                r#"{{"zoneId":"{id}","zoneType":"RELEASE","vertices":[{{"x":{x0},"y":{y0}}},{{"x":{x1},"y":{y0}}},{{"x":{x1},"y":{y1}}},{{"x":{x0},"y":{y1}}}]}}"#
            )
        })
        .collect();
    let json = format!(
        r#"{{"mapId":"M","zoneSetId":"zs1","zones":[{}]}}"#,
        vda_zones.join(",")
    );
    let vda: VdaZoneSet = serde_json::from_str(&json).unwrap();
    let link = LinkZoneSet {
        id: ZoneSetId::new("zs1"),
        map: 0,
        descriptor: None,
        zones: zones
            .iter()
            .map(|&(id, x0, y0, x1, y1)| LinkZone {
                id: ZoneId::new(id),
                descriptor: None,
                vertices: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
                kind: LinkZoneKind::Release { loss: None },
            })
            .collect(),
    };
    (vda, link)
}

/// The controller of two robots (R-1, R-2) on `layout` with these zones.
fn site(layout: &Lif, zones: &[Rect]) -> (Controller<TrafficAdapter>, Graph) {
    let g = Graph::from_lif(layout).unwrap();
    let (vda, link) = zone_sets(zones);
    let robot = |serial: &str| FleetRobot {
        id: RobotId::new("ACME", serial),
        series: "X1".into(),
        kinematics: Kinematics::Differential,
        shape: Shape::Rect {
            cx: 0.0,
            cy: 0.0,
            half_length: 0.6,
            half_width: 0.4,
        },
    };
    let config = Config {
        graph: g.clone(),
        robots: vec![robot("R-1"), robot("R-2")],
        zones: Some(Zones::new(&g, vda).unwrap()),
        zone_set: Some(Arc::new(link)),
        lifts: Vec::new(),
        doors: Vec::new(),
        areas: Vec::new(),
        start: Millis(0),
    };
    let adapter = TrafficAdapter::new(layout, &[robot_type()], &MapOptions::default()).unwrap();
    (Controller::with_policy(&config, adapter), g)
}

/// A state report of a robot that has the zone set enabled, so it is ready for tasks.
fn ready(mut r: FromRobot) -> FromRobot {
    r.state.zone_sets = vec![ZoneSetInfo {
        id: ZoneSetId::new("zs1"),
        map: 0,
        enabled: true,
    }];
    r
}

/// The report of `robot` standing on `route[step]` with nothing ahead of it.
fn stood(g: &Graph, robot: usize, order: &str, route: &[NodeIdx], step: usize) -> FromRobot {
    let mut r = report(g, robot, order, route, step, false);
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

/// The zone request of a robot, as its state shows it.
fn request(id: &str, zone: &str, status: RequestStatus) -> ZoneRequest {
    ZoneRequest {
        id: RequestId::new(id),
        kind: ZoneRequestType::Access,
        zone: ZoneId::new(zone),
        zone_set: ZoneSetId::new("zs1"),
        status,
    }
}

/// The controller's number of the robot a message is for.
fn robot_index(no: &RobotNo) -> u32 {
    (0..2)
        .find(|&i| robot_no(i as usize) == *no)
        .expect("one of the two robots")
}

/// The responses sent, as (robot, request, grant).
fn responses(out: &Outbox) -> Vec<(u32, String, Grant)> {
    out.messages
        .iter()
        .filter_map(|m| match m {
            Message::Robot(to) => match &to.body {
                ToRobotBody::Responses(rs) => Some(
                    rs.iter()
                        .map(|r| {
                            (
                                robot_index(&to.header.robot),
                                r.request.as_str().to_string(),
                                r.grant,
                            )
                        })
                        .collect::<Vec<_>>(),
                ),
                _ => None,
            },
            _ => None,
        })
        .flatten()
        .collect()
}

/// Both robots have their jobs, R-1 from X1 to Y1 and R-2 from X2 to Y2, and stand on
/// their first nodes.
fn both_jobs(ctl: &mut Controller<TrafficAdapter>, g: &Graph) {
    let [x1, y1, x2, y2] = ["X1", "Y1", "X2", "Y2"].map(|id| g.node_idx(id).unwrap());
    let idle = [
        ready(report(g, 0, "", &[x1], 0, false)),
        ready(report(g, 1, "", &[x2], 0, false)),
    ];
    cycle(ctl, 0, &idle, [job(1, x1, y1), job(2, x2, y2)]);
}

#[test]
fn a_robot_held_back_only_by_a_zone_waits_for_it_and_is_shown_with_its_holder() {
    let (mut ctl, g) = site(&lanes(), &[GATE]);
    both_jobs(&mut ctl, &g);
    let [x1, y1, x2, y2] = ["X1", "Y1", "X2", "Y2"].map(|id| g.node_idx(id).unwrap());

    // robot 0 is on its lane and asks for the zone: its edge into it is released
    let mut first = ready(report(&g, 0, "job-1", &[x1, y1], 0, false));
    first.state.zone_requests = Some(vec![request("req-1", "gate", RequestStatus::Requested)]);
    let mut second = ready(report(&g, 1, "job-2", &[x2, y2], 0, false));
    second.state.zone_requests = Some(vec![request("req-2", "gate", RequestStatus::Requested)]);
    let out = cycle(&mut ctl, 1, &[first, second], []);

    // the first is granted, the second queued behind it
    assert_eq!(
        responses(&out),
        vec![
            (0, "req-1".to_string(), Grant::Granted),
            (1, "req-2".to_string(), Grant::Queued),
        ]
    );
    // the second waits for the zone, held by the first; the first does not wait
    assert_eq!(
        out.held_back,
        vec![
            None,
            Some(HeldBack {
                reason: WaitReason::Zone,
                blockers: vec![0],
            }),
        ]
    );
}

#[test]
fn a_granted_robot_is_not_shown_as_held_back_by_the_zone_it_has_just_got() {
    // the cycle in which a robot is granted: nothing holds it back any more, and the
    // state it reports still says REQUESTED
    let (mut ctl, g) = site(&lanes(), &[GATE]);
    both_jobs(&mut ctl, &g);
    let [x1, y1, x2, y2] = ["X1", "Y1", "X2", "Y2"].map(|id| g.node_idx(id).unwrap());
    let mut first = ready(report(&g, 0, "job-1", &[x1, y1], 0, false));
    first.state.zone_requests = Some(vec![request("req-1", "gate", RequestStatus::Requested)]);
    let second = ready(report(&g, 1, "job-2", &[x2, y2], 0, false));
    let out = cycle(&mut ctl, 1, &[first, second], []);
    assert_eq!(
        responses(&out),
        vec![(0, "req-1".to_string(), Grant::Granted)]
    );
    assert_eq!(out.held_back[0], None, "granted: nothing holds it");
}

#[test]
fn a_robot_queued_for_one_zone_of_its_edge_is_held_by_it_though_another_zone_of_the_edge_grants_it()
{
    // Robot 1 drives X2 → M2 and then M2 → Y2. Zone `b` (first in the zone set) holds
    // X2 → M2 and the start of M2 → Y2, so robot 1 is granted `b`; `gate` holds
    // M2 → Y2 too and robot 0 holds it, so robot 1 is queued for `gate`. The edge is
    // held back by `gate` alone.
    let layout = lif(
        &[
            ("X1", -10.0, 0.0),
            ("Y1", 10.0, 0.0),
            ("X2", -10.0, 5.0),
            ("M2", -4.0, 5.0),
            ("Y2", 10.0, 5.0),
        ],
        &[("X1", "Y1"), ("X2", "M2"), ("M2", "Y2")],
    );
    let b: Rect = ("b", -7.0, 4.0, -3.0, 6.0);
    let (mut ctl, g) = site(&layout, &[b, GATE]);
    both_jobs(&mut ctl, &g);
    let [x1, y1, x2, m2, y2] = ["X1", "Y1", "X2", "M2", "Y2"].map(|id| g.node_idx(id).unwrap());

    // robot 0 on its lane asks for the gate: granted
    let mut first = ready(report(&g, 0, "job-1", &[x1, y1], 0, false));
    first.state.zone_requests = Some(vec![request("req-1", "gate", RequestStatus::Requested)]);
    // robot 1 has reached M2 and asks for the gate for M2 → Y2
    let mut second = ready(report(&g, 1, "job-2", &[x2, m2, y2], 1, false));
    second.state.zone_requests = Some(vec![request("req-2", "gate", RequestStatus::Requested)]);
    let out = cycle(&mut ctl, 1, &[first, second], []);
    assert_eq!(
        responses(&out),
        vec![
            (0, "req-1".to_string(), Grant::Granted),
            (1, "req-2".to_string(), Grant::Queued),
        ]
    );
    assert_eq!(
        out.held_back[1],
        Some(HeldBack {
            reason: WaitReason::Zone,
            blockers: vec![0],
        }),
        "held by the gate, though the first zone of its edge grants it"
    );
}

#[test]
fn a_robot_queued_for_a_zone_gets_it_once_the_robot_holding_it_refuses_its_order() {
    let (mut ctl, g) = site(&lanes(), &[GATE]);
    both_jobs(&mut ctl, &g);
    let [x1, y1, x2, y2] = ["X1", "Y1", "X2", "Y2"].map(|id| g.node_idx(id).unwrap());

    // robot 0 has not taken its order yet and is granted the gate; robot 1 is queued
    let mut first = ready(report(&g, 0, "", &[x1, y1], 0, false));
    first.state.zone_requests = Some(vec![request("req-1", "gate", RequestStatus::Requested)]);
    let mut second = ready(report(&g, 1, "job-2", &[x2, y2], 0, false));
    second.state.zone_requests = Some(vec![request("req-2", "gate", RequestStatus::Requested)]);
    let out = cycle(&mut ctl, 1, &[first, second.clone()], []);
    assert_eq!(
        responses(&out),
        vec![
            (0, "req-1".to_string(), Grant::Granted),
            (1, "req-2".to_string(), Grant::Queued),
        ]
    );

    // robot 0 never took its order: it refuses it, standing on X1 with nothing of the
    // order left, so the gate is free and robot 1 is granted it
    let mut refusal = ready(stood(&g, 0, "", &[x1], 0));
    refusal.state.errors.push(refused("job-1"));
    let out = cycle(&mut ctl, 2, &[refusal, second], []);
    assert_eq!(
        responses(&out),
        vec![(1, "req-2".to_string(), Grant::Granted)]
    );
}
