//! "May this robot swerve here?" asked of the traffic rules, and what an allowed
//! swerve then keeps the other robot off, on hand-written layouts: the swerving
//! robot R-1 on the road A → B, the other robot R-2 beside it. No robot drives.

use botsim_link::ids::OrderId;
use botsim_model::graph::{Corridor, CorridorReference};
use botsim_model::graph::{EdgeIdx, Graph};
use botsim_model::path::Path;
use botsim_model::spec::Shape;
use botsim_model::swerve::{Object, Piece, swerve};
use botsim_server::controller::Controller;
use botsim_server::order_builder::Plan;
use botsim_server::policy::{Ask, SwerveAnswer, SwerveAsk, TrafficPolicy};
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

/// The way round a chair in the middle of A → B, on the left: its part off the line
/// reaches about 1.25 m to the left of the road.
fn way_round() -> Path {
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
    swerve(&[road], &SHAPE, chair, 0.0, 0.375).unwrap().aside
}

/// The road A → B, a second road C → D `beside` metres to the left of it, and a
/// short road E → F that starts `beside` metres left of the middle of A → B.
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

struct Site {
    graph: Graph,
    controller: Controller<TrafficAdapter>,
    /// Where R-2 stands.
    other: String,
    /// The job given to R-2: its number and the nodes of its route's ends.
    other_job: Option<(u64, [usize; 2])>,
    /// The nodes of the last order sent to R-2.
    released: Vec<String>,
    /// R-1 reports that it has driven to B, on its order `job-1`.
    at_end: bool,
    tick: u64,
}

impl Site {
    /// R-1 is released along A → B; R-2 stands on the node `other`.
    fn new(layout: Lif, other: &str) -> Site {
        let graph = Graph::from_lif(&layout).unwrap();
        let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
        let controller = Controller::with_policy(&config(graph.clone()), adapter);
        let mut site = Site {
            graph,
            controller,
            other: other.into(),
            other_job: None,
            released: Vec::new(),
            at_end: false,
            tick: 0,
        };
        site.cycle(false, Some(("A", "B")));
        site
    }

    fn node(&self, id: &str) -> usize {
        self.graph.node_idx(id).unwrap()
    }

    fn edge(&self, id: &str) -> EdgeIdx {
        self.graph.edge_idx(id).unwrap()
    }

    /// One cycle, with a new job from and to these nodes if given (the first goes
    /// to R-1, a later one to R-2); `driving` is what R-1 reports. R-2 reports that
    /// it has the order of its job.
    fn cycle(&mut self, driving: bool, new_job: Option<(&str, &str)>) {
        let [a, c] = ["A", self.other.as_str()].map(|id| self.node(id));
        let other = match self.other_job {
            // (a route with an edge is needed only where the layout has one)
            Some((id, [from, to])) => {
                let direct = self
                    .graph
                    .edges
                    .iter()
                    .any(|e| e.start == from && e.end == to);
                let route = if direct { vec![from, to] } else { vec![from] };
                report(&self.graph, 1, &format!("job-{id}"), &route, 0, false)
            }
            None => report(&self.graph, 1, "", &[c], 0, false),
        };
        let first = if self.at_end {
            report(&self.graph, 0, "job-1", &[a, self.node("B")], 1, driving)
        } else {
            report(&self.graph, 0, "", &[a], 0, driving)
        };
        let states = [first, other];
        let id = self.tick + 1;
        let jobs = new_job.map(|(from, to)| job(id, self.node(from), self.node(to)));
        if let (Some((from, to)), true) = (new_job, id > 1) {
            self.other_job = Some((id, [self.node(from), self.node(to)]));
        }
        let out = cycle(&mut self.controller, self.tick, &states, jobs);
        self.tick += 1;
        for (robot, _, nodes) in orders(&out) {
            if robot == 1 {
                self.released = nodes
                    .iter()
                    .map(|&n| self.graph.nodes[n].id.clone())
                    .collect();
            }
        }
    }

    fn take(&mut self, robot: usize, aside: &Path, line: &[&str]) -> SwerveAnswer {
        let edges: Vec<EdgeIdx> = line.iter().map(|id| self.edge(id)).collect();
        self.controller.policy_mut().swerve_take(&SwerveAsk {
            graph: &self.graph,
            robot,
            map: 0,
            aside,
            edges: &edges,
        })
    }

    /// R-1 asks to go round the chair on the edges of `line`.
    fn ask(&mut self, line: &[&str]) -> SwerveAnswer {
        self.take(0, &way_round(), line)
    }

    fn over(&mut self) {
        self.controller.policy_mut().swerve_over(0);
    }

    /// R-1's route A → B is given up, sent to it as `order` or never.
    fn give_up(&mut self, order: Option<&str>) {
        let plan = Plan {
            nodes: vec![self.node("A"), self.node("B")],
            edges: vec![self.edge("A-B")],
            actions: vec![Vec::new(), Vec::new()],
        };
        let order = order.map(OrderId::new);
        self.controller
            .policy_mut()
            .route_dropped(0, &plan, 0, order.as_ref());
    }
}

fn blocked_by(robot: usize) -> SwerveAnswer {
    SwerveAnswer::Blocked(vec![robot])
}

#[test]
fn a_robot_on_the_road_beside_is_in_the_way_only_if_it_is_near() {
    let asked = |beside| {
        let mut site = Site::new(layout(beside), "C");
        site.cycle(false, Some(("C", "D")));
        site.ask(&["A-B"])
    };
    // 1.6 m: the two pass each other on their lines, but not while R-1 swerves
    assert_eq!(asked(1.6), blocked_by(1));
    assert_eq!(asked(3.0), SwerveAnswer::Free);
}

#[test]
fn a_robot_standing_on_a_node_beside_is_in_the_way_only_if_it_is_near() {
    let asked = |beside| Site::new(layout(beside), "E").ask(&["A-B"]);
    assert_eq!(asked(1.7), blocked_by(1));
    assert_eq!(asked(3.0), SwerveAnswer::Free);
}

#[test]
fn another_robot_on_an_edge_of_the_line_is_in_the_way() {
    // C → D is far, but if the swerve ran along it, R-2 would be on it
    let mut site = Site::new(layout(3.0), "C");
    site.cycle(false, Some(("C", "D")));
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    assert_eq!(site.ask(&["A-B", "C-D"]), blocked_by(1));
}

#[test]
fn an_allowed_swerve_keeps_the_other_robot_off_until_it_is_over() {
    let mut site = Site::new(layout(1.6), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.cycle(false, Some(("C", "D")));
    site.cycle(false, None);
    assert!(!site.released.contains(&"D".into()), "{:?}", site.released);
    site.over();
    site.cycle(false, None);
    assert_eq!(site.released, ["C", "D"]);
}

#[test]
fn a_road_far_from_an_allowed_swerve_is_released() {
    let mut site = Site::new(layout(3.0), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.cycle(false, Some(("C", "D")));
    assert_eq!(site.released, ["C", "D"]);
}

#[test]
fn the_other_robot_waits_on_the_last_node_before_the_swerve() {
    // C → M ends before the swerve begins, M → D passes it
    let road = lif(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 0.0, 1.6),
            ("M", 0.5, 1.6),
            ("D", 10.0, 1.6),
        ],
        &[("A", "B"), ("C", "M"), ("M", "D")],
    );
    let mut site = Site::new(road, "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.cycle(false, Some(("C", "D")));
    assert_eq!(site.released, ["C", "M"]);
    // and the rules name R-1 as the one it waits for
    let plan = Plan {
        nodes: ["C", "M", "D"].map(|id| site.node(id)).to_vec(),
        edges: ["C-M", "M-D"].map(|id| site.edge(id)).to_vec(),
        actions: vec![Vec::new(); 3],
    };
    assert_eq!(site.controller.policy_mut().blocker(1, &plan, 1), Some(0));
}

#[test]
fn a_swerve_already_allowed_is_in_the_way_only_if_it_is_near() {
    let mut site = Site::new(layout(30.0), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    let line = |y: f64| Path::straight((3.0, y), (7.0, y));
    assert_eq!(site.take(1, &line(1.6), &[]), blocked_by(0));
    assert_eq!(site.take(1, &line(3.0), &[]), SwerveAnswer::Free);
    site.over();
    assert_eq!(site.take(1, &line(1.6), &[]), SwerveAnswer::Free);
}

#[test]
fn a_swerve_that_is_not_allowed_keeps_nothing() {
    let mut site = Site::new(layout(1.7), "E");
    assert_eq!(site.ask(&["A-B"]), blocked_by(1));
    site.cycle(false, Some(("E", "F")));
    assert_eq!(site.released, ["E", "F"]);
}

#[test]
fn a_swerve_of_a_route_never_sent_is_dropped_with_it() {
    let mut site = Site::new(layout(1.6), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.give_up(None);
    site.cycle(false, Some(("C", "D")));
    assert_eq!(site.released, ["C", "D"]);
}

#[test]
fn a_swerve_of_a_given_up_route_is_kept_until_the_robot_has_stopped() {
    let mut site = Site::new(layout(1.6), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.give_up(Some("o-1"));
    // R-1 still drives
    site.cycle(true, Some(("C", "D")));
    site.cycle(true, None);
    assert!(!site.released.contains(&"D".into()), "{:?}", site.released);
    // it stands, on no order: the route and the swerve are over
    site.cycle(false, None);
    assert_eq!(site.released, ["C", "D"]);
}

#[test]
fn a_swerve_of_a_given_up_route_is_dropped_when_the_next_order_is_started() {
    let mut site = Site::new(layout(1.6), "C");
    assert_eq!(site.ask(&["A-B"]), SwerveAnswer::Free);
    site.give_up(Some("o-1"));
    // R-1 has driven to B; that alone does not show the order to be cancelled
    site.at_end = true;
    site.cycle(false, Some(("C", "D")));
    site.cycle(false, None);
    assert!(!site.released.contains(&"D".into()), "{:?}", site.released);
    // the rules start its next order, from B
    let [a, b] = ["A", "B"].map(|id| site.node(id));
    let state = report(&site.graph, 0, "job-1", &[a, b], 1, false).state;
    let plan = Plan {
        nodes: vec![b],
        edges: Vec::new(),
        actions: vec![Vec::new()],
    };
    site.controller.policy_mut().place(&Ask {
        robot: 0,
        state: &state,
        route: &plan,
        at: 0,
        released_through: 0,
        limit: 0,
        elapsed: 0.0,
    });
    site.cycle(false, None);
    assert_eq!(site.released, ["C", "D"]);
}
