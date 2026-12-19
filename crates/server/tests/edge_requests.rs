//! Corridor requests (`edgeRequest`) a robot states in its reports, and the answers
//! the controller sends, with the traffic module's rules, on hand-written layouts:
//! R-1 on the road A → B, R-2 beside it. No robot drives.

use botsim_link::ids::RequestId;
use botsim_link::message::{Millis, ToRobotBody};
use botsim_link::response::Grant;
use botsim_link::state::{EdgeRequest, RequestStatus, Waypoint};
use botsim_model::graph::{Corridor, CorridorReference, Graph};
use botsim_model::path::Path;
use botsim_model::spec::Shape;
use botsim_model::swerve::{Object, Piece, swerve};
use botsim_server::controller::Controller;
use botsim_server::cycle::{Message, Outbox};
use botsim_server::policy::{SwerveAnswer, SwerveAsk, TrafficPolicy};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

#[allow(dead_code)]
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
                "mobileRobotTypeEdgeProperties":[{ty}}}]}}"#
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

/// The type of the robots of [`config`]: 1.2 m by 0.8 m.
const SHAPE: Shape = Shape::Rect {
    cx: 0.0,
    cy: 0.0,
    half_length: 0.6,
    half_width: 0.4,
};

fn x1() -> TypeRef {
    TypeRef {
        name: "ACME/X1".into(),
        manufacturer: "ACME".into(),
        series: "X1".into(),
        kinematics: botsim_model::spec::Kinematics::Differential,
        length: 1.2,
        width: 0.8,
        field_margin: 0.3,
        field_from_factsheet: true,
        shape: SHAPE,
    }
}

/// The way round a chair in the middle of A → B, on the left, as a robot states it.
fn way_round() -> Vec<Waypoint> {
    let road = Piece {
        path: Path::straight((0.0, 0.0), (10.0, 0.0)),
        corridor: Corridor {
            left: 2.0,
            right: 0.5,
            reference: CorridorReference::Contour,
        },
    };
    let chair = Object {
        x: 5.0,
        y: 0.0,
        radius: 0.25,
    };
    let aside = swerve(&[road], &SHAPE, chair, 0.0, 0.375).unwrap().aside;
    points(aside.points())
}

fn points(at: &[(f64, f64)]) -> Vec<Waypoint> {
    at.iter()
        .map(|&(x, y)| Waypoint {
            x,
            y,
            theta: None,
            eta: Millis(0),
        })
        .collect()
}

/// The road A → B and a second road C → D `beside` metres to the left of it, with
/// a node E beside the middle of A → B.
fn layout(beside: f64) -> Lif {
    lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, beside),
            ("D", 10.0, beside),
            ("E", 5.0, beside),
            ("F", 5.0, beside + 8.0),
        ],
        &[("A", "B"), ("C", "D"), ("E", "F")],
    )
}

/// The road A → M → N → B in three edges, the road C → D beside it.
fn three_edges() -> Lif {
    lif(
        &[
            ("A", 0.0, 0.0),
            ("M", 4.0, 0.0),
            ("N", 6.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, 1.6),
            ("D", 10.0, 1.6),
        ],
        &[("A", "M"), ("M", "N"), ("N", "B"), ("C", "D")],
    )
}

struct Site {
    graph: Graph,
    controller: Controller<TrafficAdapter>,
    /// The nodes of R-1's route.
    route: Vec<usize>,
    /// What R-1 states.
    requests: Vec<EdgeRequest>,
    path: Option<Vec<Waypoint>>,
    /// Where R-2 stands.
    other: usize,
    /// The job given to R-2: its number and the nodes of its route's ends.
    other_job: Option<(u64, [usize; 2])>,
    /// R-2 reports that it has driven to the end of its job's edge.
    arrived: bool,
    /// The nodes of the last order sent to each of the two.
    own: Vec<String>,
    released: Vec<String>,
    tick: u64,
}

impl Site {
    /// R-1 is given a job along `route`; R-2 stands on the node `other`.
    fn new(layout: Lif, route: &[&str], other: &str) -> Site {
        let graph = Graph::from_lif(&layout).unwrap();
        let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
        let controller = Controller::with_policy(&config(graph.clone()), adapter);
        let node = |id: &str| graph.node_idx(id).unwrap();
        let route: Vec<usize> = route.iter().map(|id| node(id)).collect();
        let other = node(other);
        let mut site = Site {
            graph,
            controller,
            route,
            requests: Vec::new(),
            path: None,
            other,
            other_job: None,
            arrived: false,
            own: Vec::new(),
            released: Vec::new(),
            tick: 0,
        };
        let ends = (site.route[0], site.route[site.route.len() - 1]);
        site.step(Some(ends), true);
        site
    }

    fn node(&self, id: &str) -> usize {
        self.graph.node_idx(id).unwrap()
    }

    /// A request of R-1 for the edge `step` of its route.
    fn request(&self, id: &str, edge: &str, step: u32) -> EdgeRequest {
        EdgeRequest {
            id: RequestId::new(id),
            edge: self.graph.edge_idx(edge).unwrap(),
            sequence_id: 2 * step + 1,
            status: RequestStatus::Requested,
        }
    }

    /// R-1 asks for these edges of its route, with the path `path`.
    fn ask(&mut self, edges: &[(&str, &str, u32)], path: Vec<Waypoint>) {
        self.requests = edges
            .iter()
            .map(|&(id, edge, step)| self.request(id, edge, step))
            .collect();
        self.path = Some(path);
    }

    /// One cycle: the answers R-1 gets. With `reports` false, R-1 sends none.
    fn step(&mut self, job_of: Option<(usize, usize)>, reports: bool) -> Vec<(String, Grant)> {
        let other = match self.other_job {
            Some((id, [from, to])) => report(
                &self.graph,
                1,
                &format!("job-{id}"),
                &[from, to],
                usize::from(self.arrived),
                false,
            ),
            None => report(&self.graph, 1, "", &[self.other], 0, false),
        };
        let mut states = vec![other];
        if reports {
            let mut first = if self.tick == 0 {
                report(&self.graph, 0, "", &self.route[..1], 0, false)
            } else {
                report(&self.graph, 0, "job-1", &self.route, 0, false)
            };
            if !self.requests.is_empty() {
                first.state.edge_requests = Some(self.requests.clone());
                first.state.intermediate_path = self.path.clone();
            }
            states.insert(0, first);
        }
        let jobs = job_of.map(|(from, to)| job(self.tick + 1, from, to));
        let out = cycle(&mut self.controller, self.tick, &states, jobs);
        self.tick += 1;
        for (robot, _, nodes) in orders(&out) {
            let nodes = nodes
                .iter()
                .map(|&n| self.graph.nodes[n].id.clone())
                .collect();
            if robot == 0 {
                self.own = nodes;
            } else {
                self.released = nodes;
            }
        }
        answers(&out)
    }

    fn next(&mut self) -> Vec<(String, Grant)> {
        self.step(None, true)
    }

    /// Give R-2 a job along the edge `from` → `to`.
    fn send_other(&mut self, from: &str, to: &str) -> Vec<(String, Grant)> {
        let ends = [self.node(from), self.node(to)];
        let id = self.tick + 1;
        let answers = self.step(Some((ends[0], ends[1])), true);
        self.other_job = Some((id, ends));
        answers
    }

    /// Would the rules keep R-2 off the straight line from `from` to `to`?
    fn kept_off(&mut self, from: (f64, f64), to: (f64, f64)) -> bool {
        let aside = Path::straight(from, to);
        let answer = self.controller.policy_mut().swerve_take(&SwerveAsk {
            graph: &self.graph,
            robot: 1,
            map: 0,
            aside: &aside,
            edges: &[],
        });
        answer != SwerveAnswer::Free
    }
}

/// The answers sent to R-1: (request id, grant).
fn answers(out: &Outbox) -> Vec<(String, Grant)> {
    out.messages
        .iter()
        .filter_map(|m| match m {
            Message::Robot(m) if m.header.robot.slot() == 0 => match &m.body {
                ToRobotBody::Responses(responses) => Some(responses),
                _ => None,
            },
            _ => None,
        })
        .flatten()
        .map(|r| (r.request.as_str().to_string(), r.grant))
        .collect()
}

fn answered(id: &str, grant: Grant) -> Vec<(String, Grant)> {
    vec![(id.to_string(), grant)]
}

#[test]
fn a_free_swerve_is_granted_once_and_kept_until_the_request_is_gone() {
    let mut site = Site::new(layout(1.6), &["A", "B"], "C");
    site.ask(&[("c-1", "A-B", 0)], way_round());
    assert_eq!(site.next(), answered("c-1", Grant::Granted));
    assert_eq!(site.next(), []);
    // the robot has the grant; the path it states goes on changing
    site.requests[0].status = RequestStatus::Granted;
    site.path = Some(points(&[(6.0, 0.0), (7.0, 0.0)]));
    site.send_other("C", "D");
    site.next();
    assert!(!site.released.contains(&"D".into()), "{:?}", site.released);
    site.requests.clear();
    site.next();
    site.next();
    assert_eq!(site.released, ["C", "D"]);
}

#[test]
fn a_report_that_is_not_new_ends_no_swerve() {
    let mut site = Site::new(layout(1.6), &["A", "B"], "C");
    site.ask(&[("c-1", "A-B", 0)], way_round());
    assert_eq!(site.next(), answered("c-1", Grant::Granted));
    site.send_other("C", "D");
    assert_eq!(site.step(None, false), []);
    assert_eq!(site.step(None, false), []);
    assert!(!site.released.contains(&"D".into()), "{:?}", site.released);
}

#[test]
fn a_blocked_swerve_is_queued_and_granted_when_the_floor_is_free() {
    let mut site = Site::new(layout(1.7), &["A", "B"], "E");
    site.ask(&[("c-1", "A-B", 0)], way_round());
    assert_eq!(site.next(), answered("c-1", Grant::Queued));
    site.requests[0].status = RequestStatus::Queued;
    assert_eq!(site.next(), []);
    // R-2 drives 8 m further off
    let mut got = site.send_other("E", "F");
    site.arrived = true;
    got.extend(site.next());
    got.extend(site.next());
    assert_eq!(got, answered("c-1", Grant::Granted));
}

#[test]
fn a_swerve_over_two_edges_gets_one_answer() {
    let mut site = Site::new(three_edges(), &["A", "M", "N", "B"], "C");
    // (the robot is released two edges ahead, up to N)
    let asked = [("c-1", "A-M", 0), ("c-2", "M-N", 1)];
    site.ask(&asked, way_round());
    let granted: Vec<_> = asked
        .iter()
        .map(|(id, ..)| (id.to_string(), Grant::Granted))
        .collect();
    assert_eq!(site.next(), granted, "{:?}", site.own);
}

#[test]
fn a_new_request_does_not_keep_the_floor_of_one_that_is_gone() {
    let mut site = Site::new(layout(1.7), &["A", "B"], "E");
    // a first floor far from R-2 and from the road, to the right
    site.ask(&[("c-1", "A-B", 0)], points(&[(1.0, -3.0), (2.0, -3.0)]));
    assert_eq!(site.next(), answered("c-1", Grant::Granted));
    assert!(site.kept_off((1.0, -3.0), (2.0, -3.0)));
    // and in its place one that R-2 is in the way of
    site.ask(&[("c-2", "A-B", 0)], way_round());
    assert_eq!(site.next(), answered("c-2", Grant::Queued));
    assert!(!site.kept_off((1.0, -3.0), (2.0, -3.0)));
}

#[test]
fn a_request_without_a_usable_path_is_refused_and_nothing_is_kept() {
    let unusable = [
        None,
        Some(Vec::new()),
        Some(points(&[(3.0, 1.0)])),
        Some(points(&[(3.0, 1.0), (3.0, 1.0)])),
        Some(points(&[(3.0, 1.0), (f64::NAN, 1.0)])),
        Some(points(&[(0.0, 1.0), (1000.0, 1.0)])),
        Some(points(&[(0.0, 1.0), (1.0, 1.0)].repeat(600))),
    ];
    for path in unusable {
        let mut site = Site::new(layout(1.6), &["A", "B"], "C");
        site.ask(&[("c-1", "A-B", 0)], way_round());
        site.path = path.clone();
        assert_eq!(site.next(), answered("c-1", Grant::Rejected), "{path:?}");
        site.send_other("C", "D");
        assert_eq!(site.released, ["C", "D"], "{path:?}");
    }
}

#[test]
fn a_request_for_an_edge_that_is_not_the_robots_is_refused() {
    // (the edge, and the sequence id)
    let wrong = [("C-D", 1), ("A-B", 3), ("A-B", 2)];
    for (edge, sequence_id) in wrong {
        let mut site = Site::new(layout(3.0), &["A", "B"], "C");
        site.ask(&[("c-1", edge, 0)], way_round());
        site.requests[0].sequence_id = sequence_id;
        assert_eq!(
            site.next(),
            answered("c-1", Grant::Rejected),
            "{edge} {sequence_id}"
        );
    }
}

#[test]
fn a_request_for_an_edge_not_yet_released_is_refused() {
    // R-2 stands on N, so R-1 is not released beyond it
    let mut site = Site::new(three_edges(), &["A", "M", "N", "B"], "N");
    site.ask(&[("c-3", "N-B", 2)], way_round());
    assert_eq!(site.next(), answered("c-3", Grant::Rejected));
}
