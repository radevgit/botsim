//! The lists of what a cycle changed ([`botsim_server::changes`]), on
//! hand-written data: the robots with a new report, and the robots whose route
//! changed, for each way a route can change.

use std::cell::RefCell;
use std::rc::Rc;

use botsim_dispatcher::{
    Answer, ChargePolicy, Control, Counts, Cycle, Dispatcher, Purpose, Robot, Site, Task, Work,
};
use botsim_link::ids::ActionId;
use botsim_link::message::{FromRobot, Millis};
use botsim_link::state::{ActionState, ActionStatus, Error, ErrorKind, ErrorLevel};
use botsim_model::errors::ErrorType;
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::job::Job;
use botsim_model::robot::RobotNo;
use botsim_server::controller::Controller;
use botsim_server::cycle::{Inbox, Outbox};
use botsim_server::order_builder::Plan;
use botsim_server::policy::{Ask, Fleet, Release, Reroute, Setup, TrafficPolicy, ZoneAnswer};

mod common;
use common::graph;
#[allow(dead_code)] // (not every part of the helper is used here)
mod hand;
use hand::{config, job, orders, report};

/// A line A → B → C → D → E with a second way C → Y → E, and away from it F → G.
fn site() -> (Graph, [NodeIdx; 8]) {
    let g = graph(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 30.0, 0.0),
            ("E", 40.0, 0.0),
            ("Y", 30.0, 10.0),
            ("F", 0.0, 50.0),
            ("G", 10.0, 50.0),
        ],
        &[
            ("A", "B"),
            ("B", "C"),
            ("C", "D"),
            ("D", "E"),
            ("C", "Y"),
            ("Y", "E"),
            ("F", "G"),
        ],
    );
    let nodes = ["A", "B", "C", "D", "E", "Y", "F", "G"].map(|id| g.node_idx(id).unwrap());
    (g, nodes)
}

/// What the rules are to do, and what they saw.
#[derive(Debug, Default)]
struct Script {
    /// Ask for a route around this node.
    avoid: Option<NodeIdx>,
    /// The routes at the start of the last cycle: the nodes and the last released
    /// one.
    routes: Vec<Option<(Vec<NodeIdx>, usize)>>,
}

/// Rules that let every robot go as far as its window.
#[derive(Debug, Default)]
struct Scripted(Rc<RefCell<Script>>);

impl TrafficPolicy for Scripted {
    fn start(&mut self, _setup: &Setup) {}

    fn cycle_start(&mut self, fleet: &Fleet) {
        self.0.borrow_mut().routes = fleet
            .routes
            .iter()
            .map(|r| {
                r.as_ref()
                    .map(|r| (r.route.nodes.clone(), r.released_through))
            })
            .collect();
    }

    fn place(&mut self, ask: &Ask) -> Release {
        Release {
            through: ask.limit,
            reroute: None,
        }
    }

    fn release(&mut self, ask: &Ask) -> Release {
        let avoid = self.0.borrow_mut().avoid.take();
        Release {
            through: ask.limit,
            reroute: avoid.map(|node| Reroute {
                avoid: [node].into(),
                aside: false,
            }),
        }
    }

    fn route_changed(&mut self, _robot: usize, _route: &Plan) {}

    fn zone_answers(&mut self, _fleet: &Fleet) -> Vec<ZoneAnswer> {
        Vec::new()
    }
}

fn controller(g: &Graph) -> (Controller<Scripted>, Rc<RefCell<Script>>) {
    let script = Rc::new(RefCell::new(Script::default()));
    let c = Controller::with_policy(&config(g.clone()), Scripted(script.clone()));
    (c, script)
}

/// `report` as made at `ms`.
fn at(mut report: FromRobot, ms: i64) -> FromRobot {
    report.header.time = Millis(ms);
    report
}

/// A robot without an order, standing on `node`.
fn idle(g: &Graph, robot: usize, node: NodeIdx) -> FromRobot {
    report(g, robot, "", &[node], 0, false)
}

/// `report` with an error that names `order`.
fn refusing(mut report: FromRobot, order: &str) -> FromRobot {
    report.state.errors = vec![Error {
        kind: ErrorKind::Predefined(ErrorType::ValidationFailure),
        level: ErrorLevel::Warning,
        references: vec![("orderId".into(), order.into())],
        description: None,
        hint: None,
    }];
    report
}

/// `report` that lists the instant action `id`.
fn listing(mut report: FromRobot, id: &str) -> FromRobot {
    report.state.instant_actions = vec![ActionState {
        id: ActionId::new(id),
        kind: None,
        status: ActionStatus::Finished,
    }];
    report
}

/// One cycle at `ms`; the two lists afterwards.
fn step<P: TrafficPolicy>(
    c: &mut Controller<P>,
    ms: i64,
    robots: Vec<FromRobot>,
    jobs: Vec<Job>,
) -> (Outbox, Vec<usize>, Vec<usize>) {
    let inbox = Inbox {
        robots,
        jobs,
        ..Inbox::default()
    };
    let out = c.step(Millis(ms), inbox);
    let changes = c.changes();
    (out, changes.reported().to_vec(), changes.routes().to_vec())
}

fn lists<P: TrafficPolicy>(
    c: &mut Controller<P>,
    ms: i64,
    robots: Vec<FromRobot>,
    jobs: Vec<Job>,
) -> (Vec<usize>, Vec<usize>) {
    let (_, reported, routes) = step(c, ms, robots, jobs);
    (reported, routes)
}

const NONE: Vec<usize> = Vec::new();

#[test]
fn the_robots_with_a_new_report_are_listed_in_order_and_once() {
    let (g, [a, .., f, _]) = site();
    let (mut c, _) = controller(&g);
    assert!(c.changes().reported().is_empty() && c.changes().routes().is_empty());
    // before every robot has reported
    let twice = vec![at(idle(&g, 1, f), 0), at(idle(&g, 1, f), 10)];
    assert_eq!(lists(&mut c, 10, twice, vec![]), (vec![1], NONE));
    assert_eq!(lists(&mut c, 20, vec![], vec![]), (NONE, NONE));
    // an older report is not new, one of a robot the fleet does not have neither
    let mut stranger = at(idle(&g, 0, a), 30);
    stranger.header.robot = RobotNo::new(0, 1);
    let older = at(idle(&g, 1, f), 5);
    assert_eq!(
        lists(&mut c, 30, vec![stranger, older], vec![]),
        (NONE, NONE)
    );
    // the cycle in which the last robot reports for the first time
    let first = vec![at(idle(&g, 0, a), 40)];
    assert_eq!(lists(&mut c, 40, first, vec![]), (vec![0], NONE));
    // any order in the inbox, several reports of one robot
    let several = vec![
        at(idle(&g, 1, f), 50),
        at(idle(&g, 0, a), 50),
        at(idle(&g, 1, f), 60),
    ];
    assert_eq!(lists(&mut c, 60, several, vec![]), (vec![0, 1], NONE));
    // silent, then one of them
    assert_eq!(lists(&mut c, 70, vec![], vec![]), (NONE, NONE));
    let one = vec![at(idle(&g, 1, f), 80)];
    assert_eq!(lists(&mut c, 80, one, vec![]), (vec![1], NONE));
}

#[test]
fn a_route_given_released_replaced_cancelled_and_ended_is_listed() {
    let (g, [a, b, c_, d, e, y, f, gg]) = site();
    let (mut c, script) = controller(&g);
    let on =
        |step, node_list: &[NodeIdx], ms| at(report(&g, 0, "job-1", node_list, step, false), ms);
    // robot 0 gets job 1, A → E
    let both = vec![idle(&g, 0, a), idle(&g, 1, f)];
    let (out, reported, routes) = step(&mut c, 0, both, vec![job(1, a, e)]);
    assert_eq!(orders(&out), [(0, 0, vec![a, b, c_])]);
    assert_eq!((reported, routes), (vec![0, 1], vec![0]));
    let straight = [a, b, c_, d, e];

    // accepted, nothing more to release
    assert_eq!(
        lists(&mut c, 50, vec![on(0, &straight, 50)], vec![]),
        (vec![0], NONE)
    );
    // replaced: the rules want a way around D
    script.borrow_mut().avoid = Some(d);
    let (out, _, routes) = step(&mut c, 100, vec![on(0, &straight, 100)], vec![]);
    // (the update starts at the last released node)
    assert_eq!(orders(&out), [(0, 1, vec![c_])]);
    assert_eq!(routes, [0]);
    let around = [a, b, c_, y, e];
    // released further
    let mut moved = on(1, &around, 150);
    moved.state.update_id = 1;
    let (out, _, routes) = step(&mut c, 150, vec![moved.clone()], vec![]);
    assert_eq!(orders(&out), [(0, 2, vec![c_, y])]);
    assert_eq!(routes, [0]);
    assert_eq!(script.borrow().routes[0], Some((around.to_vec(), 2)));

    // the update is refused: the release is taken back and the order cancelled
    moved.header.time = Millis(200);
    let refused = refusing(moved.clone(), "job-1");
    assert_eq!(
        lists(&mut c, 200, vec![refused.clone()], vec![]),
        (vec![0], vec![0])
    );
    assert_eq!(script.borrow().routes[0], Some((around.to_vec(), 2)));
    // waiting for the robot to stop: nothing changes
    let mut waiting = refused.clone();
    waiting.header.time = Millis(250);
    assert_eq!(lists(&mut c, 250, vec![waiting], vec![]), (vec![0], NONE));
    assert_eq!(c.busy(), 1);
    // it has the cancel and stands: the route ends
    let mut stopped = listing(refused, "cancel-job-1");
    stopped.header.time = Millis(300);
    assert_eq!(
        lists(&mut c, 300, vec![stopped], vec![]),
        (vec![0], vec![0])
    );
    assert_eq!((c.busy(), c.rejected().len()), (0, 1));

    // a new order of robot 1 that it refuses
    let job_2 = vec![job(2, f, gg)];
    let there = vec![at(idle(&g, 1, f), 350)];
    assert_eq!(lists(&mut c, 350, there, job_2), (vec![1], vec![1]));
    let no = vec![refusing(at(idle(&g, 1, f), 400), "job-2")];
    assert_eq!(lists(&mut c, 400, no, vec![]), (vec![1], vec![1]));
    assert_eq!((c.busy(), c.rejected().len()), (0, 2));

    // a job that is done
    let job_3 = vec![job(3, f, gg)];
    let there = vec![at(idle(&g, 1, f), 450)];
    assert_eq!(lists(&mut c, 450, there, job_3), (vec![1], vec![1]));
    let done = vec![at(report(&g, 1, "job-3", &[f, gg], 1, false), 500)];
    assert_eq!(lists(&mut c, 500, done, vec![]), (vec![1], vec![1]));
    assert_eq!(c.completed().len(), 1);
}

/// A dispatcher that sends robot 0 towards a parking place and then adds a job to
/// that trip.
#[derive(Debug)]
struct Extending {
    nodes: [NodeIdx; 8],
    edges: [usize; 4],
    sent: bool,
    answers: Rc<RefCell<Vec<Answer>>>,
}

impl Dispatcher for Extending {
    fn start(&mut self, _graph: &Graph, _robots: usize) {}
    fn set_charging(&mut self, _policy: ChargePolicy) -> usize {
        0
    }
    fn add_job(&mut self, _job: Job) {}
    fn pending(&self) -> Box<dyn Iterator<Item = &Job> + '_> {
        Box::new(std::iter::empty())
    }
    fn stop_charging(&mut self, _robot: usize, _charge: f64) -> bool {
        false
    }
    fn arrived(&mut self, _robot: usize, _purpose: Purpose) {}
    fn given_up(&mut self, _robot: usize, _purpose: Purpose) {}

    fn dispatch(&mut self, _site: &Site, robots: &[Robot], _cycle: Cycle, c: &mut dyn Control) {
        let [a, _, c_, d, e, ..] = self.nodes;
        let [ab, bc, cd, de] = self.edges;
        let answer = match robots[0].work {
            Work::None if !self.sent => {
                self.sent = true;
                let trip = Task {
                    job: job(0, a, c_),
                    purpose: Purpose::Park,
                    from: a,
                    edges: vec![ab, bc],
                    pickup_at: 0,
                    stops: Vec::new(),
                };
                c.give(0, trip)
            }
            Work::Parking { .. } => {
                let task = Task {
                    job: job(7, d, e),
                    purpose: Purpose::Job,
                    from: c_,
                    edges: vec![cd, de],
                    pickup_at: 1,
                    stops: Vec::new(),
                };
                c.extend(0, task)
            }
            _ => return,
        };
        self.answers.borrow_mut().push(answer);
    }

    fn counts(&self) -> Counts {
        Counts::default()
    }
}

#[test]
fn a_job_added_to_a_trip_and_taken_back_is_listed() {
    let (g, nodes) = site();
    let [a, b, c_, d, e, _, f, _] = nodes;
    let edge = |id: &str| g.edge_idx(id).unwrap();
    let answers = Rc::new(RefCell::new(Vec::new()));
    let dispatcher = Box::new(Extending {
        nodes,
        edges: [edge("A-B"), edge("B-C"), edge("C-D"), edge("D-E")],
        sent: false,
        answers: answers.clone(),
    });
    let script = Rc::new(RefCell::new(Script::default()));
    let mut c =
        Controller::with_dispatcher(&config(g.clone()), Scripted(script.clone()), dispatcher);
    let both = vec![idle(&g, 0, a), idle(&g, 1, f)];
    assert_eq!(lists(&mut c, 0, both, vec![]), (vec![0, 1], vec![0]));
    // the robot shows the trip: the job is added to it
    let trip = at(report(&g, 0, "park-0", &[a, b, c_], 0, true), 50);
    assert_eq!(
        lists(&mut c, 50, vec![trip.clone()], vec![]),
        (vec![0], vec![0])
    );
    assert_eq!(*answers.borrow(), [Answer::Taken, Answer::Taken]);
    // it refuses that: the trip's route comes back, and the order is cancelled
    let mut refused = refusing(trip, "park-0");
    refused.header.time = Millis(100);
    assert_eq!(
        lists(&mut c, 100, vec![refused], vec![]),
        (vec![0], vec![0])
    );
    assert_eq!(script.borrow().routes[0], Some((vec![a, b, c_], 2)));
    assert_ne!(script.borrow().routes[0], Some((vec![a, b, c_, d, e], 2)));
}
