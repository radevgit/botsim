//! "Is the floor of this swerve free?" asked of the traffic rules, on a hand-written
//! layout: the swerving robot R-1 on the road A → B, the other robot R-2 beside it.

use botsim_model::graph::{Corridor, CorridorReference};
use botsim_model::graph::{EdgeIdx, Graph};
use botsim_model::path::Path;
use botsim_model::spec::Shape;
use botsim_model::swerve::{Object, Piece, swerve};
use botsim_server::controller::Controller;
use botsim_server::policy::{SwerveAnswer, SwerveArea, SwerveAsk, TrafficPolicy};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

#[allow(dead_code)]
mod hand;
use hand::{config, cycle, job, report};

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
    swerve(&[road], &SHAPE, chair, 0.0).unwrap().aside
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
}

impl Site {
    /// R-1 is released along A → B. R-2 has a job along `other`, or stands at its
    /// first node without one.
    fn new(beside: f64, other: [&str; 2], with_job: bool) -> Site {
        let layout = layout(beside);
        let graph = Graph::from_lif(&layout).unwrap();
        let [a, b] = ["A", "B"].map(|id| graph.node_idx(id).unwrap());
        let [c, d] = other.map(|id| graph.node_idx(id).unwrap());
        let adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
        let mut controller = Controller::with_policy(&config(graph.clone()), adapter);
        let idle = [
            report(&graph, 0, "", &[a], 0, false),
            report(&graph, 1, "", &[c], 0, false),
        ];
        let mut jobs = vec![job(1, a, b)];
        if with_job {
            jobs.push(job(2, c, d));
        }
        cycle(&mut controller, 0, &idle, jobs);
        Site { graph, controller }
    }

    fn edge(&self, id: &str) -> EdgeIdx {
        self.graph.edge_idx(id).unwrap()
    }

    fn ask(&mut self, line: &[&str], granted: &[SwerveArea]) -> SwerveAnswer {
        let edges: Vec<EdgeIdx> = line.iter().map(|id| self.edge(id)).collect();
        let aside = way_round();
        self.controller.policy_mut().swerve_free(&SwerveAsk {
            graph: &self.graph,
            area: SwerveArea {
                robot: 0,
                map: 0,
                aside: &aside,
            },
            edges: &edges,
            granted,
        })
    }
}

#[test]
fn a_robot_on_the_road_beside_is_in_the_way_only_if_it_is_near() {
    // 1.6 m: the two pass each other on their lines, but not while R-1 swerves
    let near = Site::new(1.6, ["C", "D"], true).ask(&["A-B"], &[]);
    assert_eq!(near, SwerveAnswer::Blocked(vec![1]));
    let far = Site::new(3.0, ["C", "D"], true).ask(&["A-B"], &[]);
    assert_eq!(far, SwerveAnswer::Free);
}

#[test]
fn a_robot_standing_on_a_node_beside_is_in_the_way_only_if_it_is_near() {
    let near = Site::new(1.7, ["E", "F"], false).ask(&["A-B"], &[]);
    assert_eq!(near, SwerveAnswer::Blocked(vec![1]));
    let far = Site::new(3.0, ["E", "F"], false).ask(&["A-B"], &[]);
    assert_eq!(far, SwerveAnswer::Free);
}

#[test]
fn another_robot_on_an_edge_of_the_line_is_in_the_way() {
    // C → D is far, but if the swerve ran along it, R-2 would be on it
    let mut site = Site::new(3.0, ["C", "D"], true);
    assert_eq!(site.ask(&["A-B"], &[]), SwerveAnswer::Free);
    assert_eq!(
        site.ask(&["A-B", "C-D"], &[]),
        SwerveAnswer::Blocked(vec![1])
    );
}

#[test]
fn a_swerve_already_allowed_is_in_the_way_only_if_it_is_near() {
    let mut site = Site::new(30.0, ["C", "D"], true);
    let line = |y: f64| Path::straight((3.0, y), (7.0, y));
    let (near, far) = (line(1.6), line(3.0));
    let other = |aside| SwerveArea {
        robot: 1,
        map: 0,
        aside,
    };
    assert_eq!(
        site.ask(&["A-B"], &[other(&near)]),
        SwerveAnswer::Blocked(vec![1])
    );
    assert_eq!(site.ask(&["A-B"], &[other(&far)]), SwerveAnswer::Free);
}
