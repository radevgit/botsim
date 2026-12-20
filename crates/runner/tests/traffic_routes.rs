//! The server's plans and the traffic module's routes name the same nodes: in every
//! cycle of runs under the traffic rules, with and without a claim horizon, what the
//! module holds for a robot lies on the part of the server's route that is released
//! to it, the last released node among it. Else the module would keep others clear
//! of one place while the robot drives to another.

use std::cell::Cell;
use std::fs;
use std::hash::Hasher;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary;
use botsim::traffic_setup;
use botsim_model::graph::{EdgeIdx, NodeIdx};
use botsim_server::order_builder::Plan;
use botsim_server::policy::{Ask, Fleet, Release, Setup, TrafficPolicy, ZoneAnswer};
use botsim_server::traffic_policy::TrafficAdapter;

/// Seconds of simulated time for each run.
const SECONDS: u32 = 3600;

/// What the checks of a run have come to.
#[derive(Debug, Default)]
struct Counts {
    /// The routes checked, over all cycles.
    routes: Cell<u64>,
    /// Jobs offered to parking robots that the rules took, and did not take.
    taken: Cell<u64>,
    refused: Cell<u64>,
}

/// The traffic rules as the adapter gives them, with the routes checked before and
/// after the releases of every cycle.
#[derive(Debug)]
struct Checked {
    inner: TrafficAdapter,
    /// How many nodes and edges the layout has.
    nodes: usize,
    edges: usize,
    cycle: u64,
    counts: Rc<Counts>,
}

impl Checked {
    fn check(&mut self, fleet: &Fleet) {
        // who holds what, as the module says
        let nodes: Vec<Option<usize>> = (0..self.nodes)
            .map(|node| self.inner.node_holder(node))
            .collect();
        let edges: Vec<Option<usize>> = (0..self.edges)
            .map(|edge| self.inner.edge_holder(edge))
            .collect();
        for (robot, route) in fleet.routes.iter().enumerate() {
            let Some(route) = route else { continue };
            let through = route.released_through;
            let released = &route.route.nodes[..=through];
            let here = format!(
                "cycle {} ({:?}), robot {robot}, released {released:?}",
                self.cycle, fleet.now
            );
            for (node, _) in nodes.iter().enumerate().filter(|(_, h)| **h == Some(robot)) {
                assert!(
                    released.contains(&node),
                    "{here}: the module holds node {node}"
                );
            }
            for (edge, _) in edges.iter().enumerate().filter(|(_, h)| **h == Some(robot)) {
                assert!(
                    route.route.edges[..through].contains(&edge),
                    "{here}: the module holds edge {edge}"
                );
            }
            assert_eq!(
                nodes[route.route.nodes[through]],
                Some(robot),
                "{here}: the last released node"
            );
            self.counts.routes.set(self.counts.routes.get() + 1);
        }
    }
}

impl TrafficPolicy for Checked {
    fn start(&mut self, setup: &Setup) {
        self.nodes = setup.graph.nodes.len();
        self.edges = setup.graph.edges.len();
        self.inner.start(setup);
    }

    fn cycle_start(&mut self, fleet: &Fleet) {
        self.cycle += 1;
        self.inner.cycle_start(fleet);
        // (with what was given out at the end of the cycle before)
        self.check(fleet);
    }

    fn place(&mut self, ask: &Ask) -> Release {
        self.inner.place(ask)
    }

    fn release(&mut self, ask: &Ask) -> Release {
        self.inner.release(ask)
    }

    fn route_changed(&mut self, robot: usize, route: &Plan) {
        self.inner.route_changed(robot, route);
    }

    fn extend_route(&mut self, robot: usize, route: &Plan) -> bool {
        let taken = self.inner.extend_route(robot, route);
        let count = if taken {
            &self.counts.taken
        } else {
            &self.counts.refused
        };
        count.set(count.get() + 1);
        taken
    }

    fn after_releases(&mut self, fleet: &Fleet) {
        self.inner.after_releases(fleet);
        self.check(fleet);
    }

    fn idle(&mut self, robot: usize, node: NodeIdx) {
        self.inner.idle(robot, node);
    }

    fn zone_answers(&mut self, fleet: &Fleet) -> Vec<ZoneAnswer> {
        self.inner.zone_answers(fleet)
    }

    fn node_holder(&self, node: NodeIdx) -> Option<usize> {
        self.inner.node_holder(node)
    }

    fn edge_holder(&self, edge: EdgeIdx) -> Option<usize> {
        self.inner.edge_holder(edge)
    }

    fn blocker(&self, robot: usize, route: &Plan, released_through: usize) -> Option<usize> {
        self.inner.blocker(robot, route, released_through)
    }

    fn checksum(&self, hasher: &mut dyn Hasher) {
        self.inner.checksum(hasher);
    }
}

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// A new folder holding the layouts of the example scenarios and the scenario
/// `name` with its text changed by `edit`.
fn scenario_file(test: &str, name: &str, edit: impl Fn(&str) -> String) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("traffic_routes")
        .join(test);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    // every layout's files side by side, the factsheets too
    let mut text = String::new();
    for sub in fs::read_dir(scenarios()).unwrap() {
        for entry in fs::read_dir(sub.unwrap().path()).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "json") {
                fs::copy(&path, dir.join(path.file_name().unwrap())).unwrap();
            } else if path.file_name().is_some_and(|f| f == name) {
                text = fs::read_to_string(&path).unwrap().replace("../robots/", "");
            }
        }
    }
    let file = dir.join(name);
    fs::write(&file, edit(&text)).unwrap();
    file
}

/// `text` with each line that begins with `key` replaced by `line` (`None`: left
/// out); there has to be one.
fn with_line(text: &str, key: &str, line: Option<&str>) -> String {
    assert!(text.lines().any(|l| l.starts_with(key)), "no line {key}");
    text.lines()
        .filter_map(|l| if l.starts_with(key) { line } else { Some(l) })
        .map(|l| format!("{l}\n"))
        .collect()
}

/// A run of `m1_short.toml` at 120 jobs per hour, changed further by `edit`, with
/// the checks in place.
fn checked_run(test: &str, edit: impl Fn(String) -> String) -> Rc<Counts> {
    let file = scenario_file(test, "m1_short.toml", |text| {
        let lasting = format!("duration = {SECONDS}.0");
        let text = with_line(text, "duration", Some(&lasting));
        edit(with_line(
            &text,
            "rate_per_hour",
            Some("rate_per_hour = 120.0"),
        ))
    });
    let scenario = Scenario::load(&file).unwrap();
    let world = scenario.build_world(file.parent().unwrap()).unwrap();
    let counts = Rc::new(Counts::default());
    let checked = Checked {
        inner: traffic_setup::adapter(&scenario, &file).unwrap(),
        nodes: 0,
        edges: 0,
        cycle: 0,
        counts: counts.clone(),
    };
    summary::run_with_policy(&scenario, world, Box::new(checked)).unwrap();
    counts
}

/// The checks have seen routes, and jobs offered to parking robots both ways.
fn assert_all_came_up(counts: &Counts) {
    println!("{counts:?}");
    assert!(counts.routes.get() > 10_000, "{counts:?}");
    assert!(counts.taken.get() > 0, "{counts:?}");
    assert!(counts.refused.get() > 0, "{counts:?}");
}

#[test]
fn server_and_module_name_the_same_nodes_with_a_horizon() {
    let counts = checked_run("horizon", |text| {
        assert!(text.lines().any(|l| l.starts_with("claim_horizon = 3 ")));
        text
    });
    assert_all_came_up(&counts);
}

#[test]
fn server_and_module_name_the_same_nodes_without_a_horizon() {
    let counts = checked_run("no-horizon", |text| with_line(&text, "claim_horizon", None));
    assert_all_came_up(&counts);
}
