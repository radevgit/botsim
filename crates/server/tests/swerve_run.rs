//! Simulated robots and the controller together: R-1 meets a chair on the road
//! A → M → B, stands where the way round begins and asks, is granted, and R-2 on the
//! road beside it is kept off that floor until the chair is gone.

use botsim_link::state::{RequestStatus, State};
use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_server::controller::Controller;
use botsim_server::cycle::Message;
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_sim::actions::ActionTimes;
use botsim_sim::obstacle::ObstacleSpec;
use botsim_sim::world::World;
use botsim_space::{MapOptions, TypeRef};
use vda5050::factsheet::Factsheet;
use vdma_lif::Lif;

#[allow(dead_code)]
mod hand;
use hand::{config, cycle, job};

const DT: f64 = 0.05;

/// The road A → M → B, M at `middle`, and the road C → D 1.6 m to the left of it;
/// every edge with a corridor of 2 m to the left and 0.5 m to the right.
fn layout(middle: f64) -> Lif {
    let ty = r#""mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
    let nodes: Vec<String> = [
        ("A", 0.0, 0.0),
        ("M", middle, 0.0),
        ("B", 12.0, 0.0),
        ("C", 0.0, 1.6),
        ("D", 12.0, 1.6),
    ]
    .iter()
    .map(|(id, x, y)| {
        format!(
            r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},
            "mobileRobotTypeNodeProperties":[{{{ty}}}]}}"#
        )
    })
    .collect();
    let edges: Vec<String> = [("A", "M"), ("M", "B"), ("C", "D")]
        .iter()
        .map(|(a, b)| {
            format!(
                r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}",
                "mobileRobotTypeEdgeProperties":[{{{ty},"corridor":{{
                "maximumLeftWidth":2.0,"maximumRightWidth":0.5,
                "corridorReferencePoint":"CONTOUR"}}}}]}}"#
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

/// The type of the robots: 1.2 m by 0.8 m, slowed to 0.5 m/s.
fn spec() -> RobotSpec {
    let f: Factsheet = serde_json::from_str(include_str!(
        "../../sim/tests/data/diff_robot.factsheet.json"
    ))
    .unwrap();
    let mut spec = RobotSpec::from_factsheet(&f).unwrap();
    spec.limits.max_speed = 0.5;
    spec
}

struct Site {
    world: World,
    controller: Controller<TrafficAdapter>,
    ids: [RobotId; 2],
    tick: u64,
}

impl Site {
    /// R-1 on A, R-2 on C, a chair at x = 6 from the start until second 60.
    fn new(middle: f64) -> Site {
        let layout = layout(middle);
        let graph = Graph::from_lif(&layout).unwrap();
        let shape = spec().shape;
        let types = [TypeRef {
            name: "ACME/X1".into(),
            manufacturer: "ACME".into(),
            series: "X1".into(),
            kinematics: botsim_model::spec::Kinematics::Differential,
            length: 1.2,
            width: 0.8,
            field_margin: 0.3,
            field_from_factsheet: true,
            shape,
        }];
        let adapter = TrafficAdapter::new(&layout, &types, &MapOptions::default()).unwrap();
        let controller = Controller::with_policy(&config(graph.clone()), adapter);
        let mut world = World::new(graph.clone(), DT, 0).unwrap();
        let ids = ["R-1", "R-2"].map(|serial| RobotId::new("ACME", serial));
        for (id, node) in ids.iter().zip(["A", "C"]) {
            let at = graph.node_idx(node).unwrap();
            world
                .add_robot(id.clone(), spec(), ActionTimes::new(1.0), at, 0.0)
                .unwrap();
        }
        world.set_safety_stop(true);
        world
            .add_obstacle(ObstacleSpec {
                id: "chair".into(),
                map: "M".into(),
                x: 6.0,
                y: 0.0,
                diameter: 0.5,
                from: 0.0,
                until: Some(60.0),
            })
            .unwrap();
        Site {
            world,
            controller,
            ids,
            tick: 0,
        }
    }

    /// Run to `seconds`; a job from one node to another is given at once if asked.
    fn run_to(&mut self, seconds: f64, mut new_job: Option<(&str, &str)>) {
        while (self.tick as f64) * DT < seconds {
            self.world.step();
            let states = self.world.reports();
            let jobs = new_job.take().map(|(from, to)| {
                let node = |id: &str| self.world.graph().node_idx(id).unwrap();
                job(self.tick + 1, node(from), node(to))
            });
            let out = cycle(&mut self.controller, self.tick, &states, jobs);
            for message in &out.messages {
                if let Message::Robot(message) = message {
                    self.world.send(message).unwrap();
                }
            }
            self.tick += 1;
        }
    }

    fn x(&self, robot: usize) -> f64 {
        self.world.pose(&self.ids[robot]).unwrap().x
    }

    fn state(&mut self) -> State {
        let no = self.world.robot_no(&self.ids[0]).unwrap();
        self.world.report(no).unwrap().state
    }
}

/// With `middle` metres to the node M, R-1 asks for the edges of `asked`.
fn run(middle: f64, asked: &[&str]) {
    let mut site = Site::new(middle);
    site.run_to(0.1, Some(("A", "B")));
    site.run_to(20.0, None);
    let at = site.x(0);
    assert!(at > 2.5 && at < 4.8, "R-1 stands at x = {at}");
    let requests = site.state().edge_requests.unwrap();
    let edges: Vec<&str> = requests
        .iter()
        .map(|q| site.world.graph().edges[q.edge].id.as_str())
        .collect();
    assert_eq!(edges, asked);
    assert!(
        requests.iter().all(|q| q.status == RequestStatus::Granted),
        "{requests:?}"
    );
    // R-2 gets a job on the road beside: it may not pass the floor of the way round
    site.run_to(20.1, Some(("C", "D")));
    site.run_to(55.0, None);
    assert!(site.x(1) < 1.0, "R-2 at x = {}", site.x(1));
    assert_eq!(site.x(0), at);
    // the chair is gone: the request with it, and both arrive
    site.run_to(120.0, None);
    assert_eq!(site.state().edge_requests, None);
    assert!((site.x(0) - 12.0).abs() < 0.01, "R-1 at {}", site.x(0));
    assert!((site.x(1) - 12.0).abs() < 0.01, "R-2 at {}", site.x(1));
    assert_eq!(site.world.obstacle_report().unwrap().contacts, 0);
    assert_eq!(site.world.collisions().len(), 0);
}

#[test]
fn a_way_round_over_a_node_is_asked_for_edge_by_edge() {
    run(5.0, &["A-M", "M-B"]);
}

/// The robot drives through M and stands on the second edge.
#[test]
fn a_way_round_that_begins_on_the_next_edge_asks_for_that_one() {
    run(2.0, &["M-B"]);
}
