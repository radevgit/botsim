//! The node the controller keeps for each robot, worked out when a report is
//! taken, is at every cycle the node of the newest report: also after refused and
//! cancelled orders, in cycles without a report, and after reports that do not
//! count. Seen where the dispatcher and the rules are told it.

use std::cell::RefCell;
use std::rc::Rc;

use botsim_dispatcher::baseline::BaselineDispatcher;
use botsim_dispatcher::{ChargePolicy, Control, Counts, Cycle, Dispatcher, Purpose, Robot, Site};
use botsim_link::ids::ActionId;
use botsim_link::message::{FromRobot, Millis};
use botsim_link::state::{ActionState, ActionStatus, Error, ErrorKind, ErrorLevel};
use botsim_model::errors::ErrorType;
use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::job::Job;
use botsim_server::controller::{Controller, NODE_TOLERANCE};
use botsim_server::cycle::Inbox;
use botsim_server::node_grid::NodeGrid;
use botsim_server::policy::{Ask, Fleet, Release, Setup, TrafficPolicy, ZoneAnswer};

mod common;
use common::graph;
#[allow(dead_code)] // (not every part of the helper is used here)
mod hand;
use hand::{config, job, report};

/// A line A → B → C → D and, away from it, F → G.
fn site() -> (Graph, [NodeIdx; 6]) {
    let g = graph(
        &[
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("C", 20.0, 0.0),
            ("D", 30.0, 0.0),
            ("F", 0.0, 50.0),
            ("G", 10.0, 50.0),
        ],
        &[("A", "B"), ("B", "C"), ("C", "D"), ("F", "G")],
    );
    let nodes = ["A", "B", "C", "D", "F", "G"].map(|id| g.node_idx(id).unwrap());
    (g, nodes)
}

/// What the dispatcher and the rules were told in the last cycle.
#[derive(Debug, Default)]
struct Told {
    /// The node of each robot, to the dispatcher.
    dispatched: Vec<Option<NodeIdx>>,
    /// The robots without a route and their node, to the rules.
    idle: Vec<(usize, NodeIdx)>,
}

/// The baseline's dispatcher, noting where it is told the robots are.
#[derive(Debug)]
struct Noting {
    inner: BaselineDispatcher,
    told: Rc<RefCell<Told>>,
}

impl Dispatcher for Noting {
    fn start(&mut self, graph: &Graph, robots: usize) {
        self.inner.start(graph, robots);
    }
    fn set_charging(&mut self, policy: ChargePolicy) -> usize {
        self.inner.set_charging(policy)
    }
    fn add_job(&mut self, job: Job) {
        self.inner.add_job(job);
    }
    fn pending(&self) -> Box<dyn Iterator<Item = &Job> + '_> {
        self.inner.pending()
    }
    fn stop_charging(&mut self, robot: usize, charge: f64) -> bool {
        self.inner.stop_charging(robot, charge)
    }
    fn arrived(&mut self, robot: usize, purpose: Purpose) {
        self.inner.arrived(robot, purpose);
    }
    fn given_up(&mut self, robot: usize, purpose: Purpose) {
        self.inner.given_up(robot, purpose);
    }
    fn dispatch(&mut self, site: &Site, robots: &[Robot], cycle: Cycle, c: &mut dyn Control) {
        self.told.borrow_mut().dispatched = robots.iter().map(|r| r.node).collect();
        self.inner.dispatch(site, robots, cycle, c);
    }
    fn counts(&self) -> Counts {
        self.inner.counts()
    }
}

/// Rules that let every robot go as far as its window.
#[derive(Debug)]
struct Open(Rc<RefCell<Told>>);

impl TrafficPolicy for Open {
    fn start(&mut self, _setup: &Setup) {}
    fn cycle_start(&mut self, _fleet: &Fleet) {
        self.0.borrow_mut().idle.clear();
    }
    fn place(&mut self, ask: &Ask) -> Release {
        Release {
            through: ask.limit,
            reroute: None,
        }
    }
    fn release(&mut self, ask: &Ask) -> Release {
        self.place(ask)
    }
    fn idle(&mut self, robot: usize, node: NodeIdx) {
        self.0.borrow_mut().idle.push((robot, node));
    }
    fn zone_answers(&mut self, _fleet: &Fleet) -> Vec<ZoneAnswer> {
        Vec::new()
    }
}

/// The controller, and beside it the newest report of each robot as the test
/// reckons it.
struct Run {
    controller: Controller<Open>,
    told: Rc<RefCell<Told>>,
    grid: NodeGrid,
    newest: [Option<FromRobot>; 2],
    ms: i64,
}

impl Run {
    fn new(g: &Graph) -> Run {
        let told = Rc::new(RefCell::new(Told::default()));
        let dispatcher = Box::new(Noting {
            inner: BaselineDispatcher::new(),
            told: told.clone(),
        });
        Run {
            controller: Controller::with_dispatcher(
                &config(g.clone()),
                Open(told.clone()),
                dispatcher,
            ),
            told,
            grid: NodeGrid::new(g),
            newest: [None, None],
            ms: 0,
        }
    }

    /// One cycle, 50 ms on: the reports `robots` (each made now, unless it has a
    /// time already) and `jobs`; then what was told is checked against the newest
    /// reports.
    fn step(&mut self, robots: Vec<FromRobot>, jobs: Vec<Job>) {
        self.ms += 50;
        let robots: Vec<FromRobot> = robots
            .into_iter()
            .map(|mut r| {
                if r.header.time == Millis(0) {
                    r.header.time = Millis(self.ms);
                }
                r
            })
            .collect();
        for r in &robots {
            let kept = &mut self.newest[r.header.robot.index()];
            if kept.as_ref().is_none_or(|k| r.header.time >= k.header.time) {
                *kept = Some(r.clone());
            }
        }
        let inbox = Inbox {
            robots,
            jobs,
            ..Inbox::default()
        };
        self.controller.step(Millis(self.ms), inbox);
        if self.newest.iter().any(Option::is_none) {
            return;
        }
        let expected: Vec<Option<NodeIdx>> = self
            .newest
            .iter()
            .map(|r| {
                let p = r.as_ref()?.state.position.as_ref()?;
                self.grid.node_near(p.map, p.x, p.y, NODE_TOLERANCE)
            })
            .collect();
        let told = self.told.borrow();
        assert_eq!(told.dispatched, expected, "at {} ms", self.ms);
        for &(robot, node) in &told.idle {
            assert_eq!(Some(node), expected[robot], "idle at {} ms", self.ms);
        }
    }
}

/// `report` moved `x` metres along the x axis.
fn moved(mut report: FromRobot, x: f64) -> FromRobot {
    report.state.position.as_mut().unwrap().x += x;
    report
}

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

fn listing(mut report: FromRobot, id: &str) -> FromRobot {
    report.state.instant_actions = vec![ActionState {
        id: ActionId::new(id),
        kind: None,
        status: ActionStatus::Finished,
    }];
    report
}

#[test]
fn the_kept_node_is_the_node_of_the_newest_report() {
    let (g, [a, b, c, d, f, gg]) = site();
    let mut run = Run::new(&g);
    let idle = |robot, node| report(&g, robot, "", &[node], 0, false);
    let route = [a, b, c, d];
    let job_1 = |step| report(&g, 0, "job-1", &route, step, false);

    // before every robot has reported: the first moves meanwhile
    run.step(vec![idle(0, b)], vec![]);
    run.step(vec![idle(0, a)], vec![]);
    run.step(vec![], vec![]);
    run.step(vec![idle(1, f)], vec![job(1, a, d)]);
    run.step(vec![idle(0, a)], vec![]);
    assert_eq!(run.controller.busy(), 1);
    // between nodes, within the tolerance, without a position
    run.step(vec![moved(job_1(0), 5.0)], vec![]);
    run.step(vec![moved(job_1(1), 0.05)], vec![]);
    let mut lost = job_1(1);
    lost.state.position = None;
    run.step(vec![lost, moved(idle(1, f), 4.0)], vec![]);
    // silent cycles
    run.step(vec![], vec![]);
    run.step(vec![idle(1, gg)], vec![]);
    run.step(vec![], vec![]);
    // an older report does not count; of two in one inbox the newer one
    let mut old = idle(0, d);
    old.header.time = Millis(1);
    run.step(vec![old], vec![]);
    let mut earlier = idle(1, a);
    earlier.header.time = Millis(run.ms + 10);
    run.step(vec![idle(1, f), earlier], vec![]);

    // a refused update, the cancel, the job given up
    run.step(vec![job_1(2)], vec![]);
    run.step(vec![refusing(job_1(2), "job-1")], vec![]);
    run.step(vec![], vec![]);
    run.step(vec![moved(refusing(job_1(2), "job-1"), 3.0)], vec![]);
    run.step(vec![listing(job_1(2), "cancel-job-1")], vec![]);
    assert_eq!(
        (run.controller.busy(), run.controller.rejected().len()),
        (0, 1)
    );
    // a refused new order
    run.step(vec![idle(1, f)], vec![job(2, f, gg)]);
    run.step(vec![refusing(idle(1, f), "job-2")], vec![]);
    assert_eq!(run.controller.rejected().len(), 2);
    run.step(vec![], vec![]);
    run.step(vec![idle(0, b), idle(1, gg)], vec![]);
}
