//! What a watcher is shown under the traffic rules (C1a). In every watched cycle the
//! reservations say what the holder queries say, for every node and edge, and
//! watching changes no message and no state.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::fs;
use std::hash::Hasher;
use std::io::{self, BufReader, Write};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::{Arc, Mutex};

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary::{self, InputRecording};
use botsim::traffic_setup;
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_model::reservation::Reservation;
use botsim_replay::{Cycle, Reader};
use botsim_server::checksum::of_outbox;
use botsim_server::cycle::Inbox;
use botsim_server::order_builder::Plan;
use botsim_server::policy::{Ask, Fleet, Release, Setup, TrafficPolicy, ZoneAnswer};
use botsim_server::traffic_policy::TrafficAdapter;
use botsim_sim::observer::{Observer, Snapshot};

/// Seconds of simulated time for each run.
const SECONDS: u32 = 600;

/// The traffic rules as the adapter gives them, and a check of what the watcher is
/// shown in every cycle that asks for it.
#[derive(Debug)]
struct Checked {
    inner: TrafficAdapter,
    nodes: usize,
    edges: usize,
    /// The cycles in which the reservations were checked.
    checks: Rc<Cell<u64>>,
    /// Of those, the cycles in which something was held.
    held: Rc<Cell<u64>>,
}

impl TrafficPolicy for Checked {
    fn start(&mut self, setup: &Setup) {
        self.nodes = setup.graph.nodes.len();
        self.edges = setup.graph.edges.len();
        self.inner.start(setup);
    }

    fn cycle_start(&mut self, fleet: &Fleet) {
        self.inner.cycle_start(fleet);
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
        self.inner.extend_route(robot, route)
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

    fn reservations(&self) -> Vec<Reservation> {
        let shown = self.inner.reservations();
        // what the holder queries say, robot by robot, in index order
        let mut asked: BTreeMap<usize, (Vec<NodeIdx>, Vec<EdgeIdx>)> = BTreeMap::new();
        for node in 0..self.nodes {
            if let Some(robot) = self.inner.node_holder(node) {
                asked.entry(robot).or_default().0.push(node);
            }
        }
        for edge in 0..self.edges {
            if let Some(robot) = self.inner.edge_holder(edge) {
                asked.entry(robot).or_default().1.push(edge);
            }
        }
        let asked: Vec<Reservation> = asked
            .into_iter()
            .map(|(robot, (nodes, edges))| Reservation {
                robot,
                nodes,
                edges,
            })
            .collect();
        assert_eq!(
            shown, asked,
            "the reservations are the holder queries' answers"
        );
        self.checks.set(self.checks.get() + 1);
        if !shown.is_empty() {
            self.held.set(self.held.get() + 1);
        }
        shown
    }

    fn checksum(&self, hasher: &mut dyn Hasher) {
        self.inner.checksum(hasher);
    }
}

/// An observer that does nothing: attaching it makes the run watched.
#[derive(Debug)]
struct Watcher;

impl Observer for Watcher {
    fn on_layout(&mut self, _: &Graph) {}

    fn on_step(&mut self, _: &Snapshot) {}
}

/// A recording written into memory.
#[derive(Debug, Clone, Default)]
struct Memory(Arc<Mutex<Vec<u8>>>);

impl Memory {
    fn bytes(&self) -> Vec<u8> {
        self.0.lock().unwrap().clone()
    }
}

impl Write for Memory {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// A new folder holding the layouts of the example scenarios and the scenario
/// `name` with its text changed by `edit`.
fn scenario_file(test: &str, name: &str, edit: impl FnOnce(String) -> String) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("traffic_reservations")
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
    fs::write(&file, edit(text)).unwrap();
    file
}

/// `text` with the run lasting `seconds`.
fn lasting(text: &str, seconds: u32) -> String {
    text.lines()
        .map(|line| {
            if line.starts_with("duration") {
                format!("duration = {seconds}.0\n")
            } else {
                format!("{line}\n")
            }
        })
        .collect()
}

/// `text` without its line for `key`.
fn without_setting(text: &str, key: &str) -> String {
    text.lines()
        .filter(|line| !line.starts_with(key))
        .map(|line| format!("{line}\n"))
        .collect()
}

/// `text` with `lines` first in its section `[server]`.
fn with_server_setting(text: &str, lines: &str) -> String {
    text.replacen("\n[server]\n", &format!("\n[server]\n{lines}\n"), 1)
}

fn load(file: &Path) -> (Scenario, botsim::Built) {
    let scenario = Scenario::load(file).unwrap();
    let world = scenario.build_world(file.parent().unwrap()).unwrap();
    (scenario, world)
}

/// The run under the traffic rules with the checks in place; watched or not. The
/// summary, the number of cycles checked and of those with something held.
fn checked_run(file: &Path, watched: bool) -> (summary::Summary, u64, u64) {
    let (scenario, mut world) = load(file);
    if watched {
        world.set_observer(Box::new(Watcher));
    }
    let adapter = traffic_setup::adapter(&scenario, file).unwrap();
    let checks = Rc::new(Cell::new(0));
    let held = Rc::new(Cell::new(0));
    let checked = Checked {
        inner: adapter,
        nodes: 0,
        edges: 0,
        checks: checks.clone(),
        held: held.clone(),
    };
    let summary = summary::run_with_policy(&scenario, world, Box::new(checked)).unwrap();
    (summary, checks.get(), held.get())
}

/// The run under the traffic rules with its controller's inputs recorded, watched or
/// not: the summary and the recording.
fn recorded_run(file: &Path, watched: bool) -> (summary::Summary, Vec<u8>) {
    let (scenario, mut world) = load(file);
    if watched {
        world.set_observer(Box::new(Watcher));
    }
    let lif = traffic_setup::layout_text(&scenario, file).unwrap();
    let memory = Memory::default();
    let recording = InputRecording {
        rules: traffic_setup::rules(&scenario, file, &lif).unwrap(),
        lif,
        output: Box::new(memory.clone()),
    };
    let (summary, written) = summary::run_recorded(&scenario, world, false, recording).unwrap();
    written.unwrap();
    (summary, memory.bytes())
}

/// Every cycle of a recording: its time, inputs, and the checksums of its messages
/// and of the state left.
fn cycles(bytes: &[u8]) -> Vec<Cycle> {
    let mut reader = Reader::new(BufReader::new(bytes)).unwrap();
    let mut all = Vec::new();
    while let Some(cycle) = reader.next_cycle().unwrap() {
        all.push(cycle);
    }
    all
}

#[test]
fn a_watcher_is_shown_what_the_holder_queries_say_in_every_cycle() {
    // (each case: its name and how its scenario text is changed)
    type Edit = fn(String) -> String;
    let cases: [(&str, Edit); 3] = [
        ("horizon-as-written", |t| lasting(&t, SECONDS)),
        ("no-horizon", |t| {
            without_setting(&lasting(&t, SECONDS), "claim_horizon")
        }),
        ("horizon-2-whole-stretches", |t| {
            let lines = "claim_horizon = 2\nclaim_whole_stretches = true";
            with_server_setting(
                &without_setting(&lasting(&t, SECONDS), "claim_horizon"),
                lines,
            )
        }),
    ];
    for (test, edit) in cases {
        let file = scenario_file(test, "m1_short.toml", edit);
        let (summary, checks, held) = checked_run(&file, true);
        // a cycle in every step and one at the end, as the replays count them
        assert_eq!(checks, summary.ticks + 1, "{test}");
        assert!(held > 0, "{test}: nothing was ever shown as held");
        assert!(summary.jobs.created > 0, "{test}: {:?}", summary.jobs);
    }
}

#[test]
fn an_unwatched_run_asks_for_no_reservations() {
    let file = scenario_file("unwatched", "m1_short.toml", |t| lasting(&t, SECONDS));
    let (_, checks, held) = checked_run(&file, false);
    assert_eq!((checks, held), (0, 0));
}

#[test]
fn watching_changes_no_message_and_no_state() {
    let file = scenario_file("watch-changes-nothing", "m1_short.toml", |t| {
        lasting(&t, SECONDS)
    });
    let (plain, plain_bytes) = recorded_run(&file, false);
    let (watched, watched_bytes) = recorded_run(&file, true);
    assert_eq!(watched, plain, "the summary");

    let plain_cycles = cycles(&plain_bytes);
    let watched_cycles = cycles(&watched_bytes);
    assert_eq!(watched_cycles.len(), plain_cycles.len());
    assert!(!plain_cycles.is_empty());
    // a watched run says so in its inputs and in nothing else
    assert!(watched_cycles.iter().any(|c| c.inbox.watched));
    assert!(plain_cycles.iter().all(|c| !c.inbox.watched));
    // The messages checksum of a recording covers the reservations too, so it differs
    // here by design; the messages are compared in the test below. The inputs and the
    // state left are compared here: every later cycle depends on them.
    for (w, p) in watched_cycles.iter().zip(&plain_cycles) {
        let inbox = Inbox {
            watched: false,
            ..w.inbox.clone()
        };
        assert_eq!(w.now, p.now);
        assert_eq!(inbox, p.inbox);
        assert_eq!(w.state, p.state);
    }
}

#[test]
fn the_outbox_apart_from_its_reservations_is_the_same_watched_or_not() {
    // the same inputs into two controllers, one told it is watched
    let file = scenario_file("outbox-apart", "m1_short.toml", |t| lasting(&t, SECONDS));
    let (_, bytes) = recorded_run(&file, true);
    let mut reader = Reader::new(&bytes[..]).unwrap();
    let mut watched = botsim_replay::controller(reader.setup()).unwrap();
    let mut unwatched = botsim_replay::controller(reader.setup()).unwrap();
    let mut with_reservations = 0;
    while let Some(cycle) = reader.next_cycle().unwrap() {
        let mut shown = cycle.inbox.clone();
        shown.watched = true;
        let mut hidden = cycle.inbox;
        hidden.watched = false;
        let mut outbox = watched.step(cycle.now, shown);
        let plain = unwatched.step(cycle.now, hidden);
        assert!(plain.reservations.is_none(), "not watched: none reserved");
        if outbox.reservations.as_ref().is_some_and(|r| !r.is_empty()) {
            with_reservations += 1;
        }
        // the messages and the holds are the same; only the reservations differ
        outbox.reservations = None;
        assert_eq!(of_outbox(&outbox), of_outbox(&plain), "at {:?}", cycle.now);
        assert_eq!(watched.state_checksum(), unwatched.state_checksum());
    }
    assert!(
        with_reservations > 0,
        "the watched outboxes carry reservations"
    );
}
