//! RELEASE zones under the traffic rules, checked in every step of a run: never two
//! robots inside one RELEASE zone, by the simulator's own robot positions (not by
//! what the module believes).

use std::cell::RefCell;
use std::fs;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary;
use botsim::traffic_setup;
use botsim_link::zone_set::ZoneSet;
use botsim_model::graph::Graph;
use botsim_model::zones::{AreaKind, contains_point};
use botsim_sim::observer::{Observer, Snapshot};
use botsim_vda::zone_set_of_setup;

/// Counts, in every step, the robots inside each RELEASE zone and keeps the steps
/// where two were inside one.
#[derive(Debug)]
struct TwoInside {
    zone_set: String,
    zones: Option<ZoneSet>,
    steps: Rc<RefCell<u64>>,
    /// The most robots inside one RELEASE zone in any step.
    most: Rc<RefCell<usize>>,
    /// Steps with two or more robots inside one RELEASE zone: (time, zone index).
    violations: Rc<RefCell<Vec<(f64, usize)>>>,
}

impl Observer for TwoInside {
    fn on_layout(&mut self, layout: &Graph) {
        let set = serde_json::from_str(&self.zone_set).unwrap();
        self.zones = Some(zone_set_of_setup(layout, &set).unwrap());
    }

    fn on_step(&mut self, snapshot: &Snapshot) {
        *self.steps.borrow_mut() += 1;
        let zones = self.zones.as_ref().expect("the layout comes first");
        let areas: Vec<_> = zones.areas().collect();
        let mut inside = vec![0usize; areas.len()];
        for robot in &snapshot.robots {
            if robot.pose.map != zones.map {
                continue;
            }
            for (i, area) in areas.iter().enumerate() {
                if matches!(area.kind, AreaKind::Release { .. })
                    && contains_point(&area.corners, robot.pose.x, robot.pose.y)
                {
                    inside[i] += 1;
                }
            }
        }
        for (i, &n) in inside.iter().enumerate() {
            let mut most = self.most.borrow_mut();
            *most = (*most).max(n);
            if n >= 2 {
                self.violations.borrow_mut().push((snapshot.time, i));
            }
        }
    }
}

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// The robots of the ring: two of the differential robot (`ring_jobs.toml`).
const RING_ROBOTS: &str = r#"[[robot]]
manufacturer = "ACME"
serial_prefix = "R"
factsheet = "diff_robot.factsheet.json"
start_nodes = ["N0", "N2"]
action_time = 1.0

[robot.action_times]
pick = 5.0
drop = 5.0
"#;

/// One robot of each of two types: the differential robot and the small robot
/// (0.5 m × 0.5 m, `small_robot.factsheet.json`).
const TWO_TYPES: &str = r#"[[robot]]
manufacturer = "ACME"
serial_prefix = "R"
factsheet = "diff_robot.factsheet.json"
start_nodes = ["N0"]
action_time = 1.0

[robot.action_times]
pick = 5.0
drop = 5.0

[[robot]]
manufacturer = "ACME"
serial_prefix = "C"
factsheet = "small_robot.factsheet.json"
start_nodes = ["N2"]
action_time = 1.0

[robot.action_times]
pick = 5.0
drop = 5.0
"#;

/// The zone `west`, RELEASE: x 3 … 8, y -4 … 4. With `crossing` of the ring it shares
/// the edge N0 → N1 with it.
const WEST: &str = r#"{"zoneId":"west","zoneType":"RELEASE","releaseLossBehavior":"STOP",
    "vertices":[{"x":3.0,"y":-4.0},{"x":8.0,"y":-4.0},{"x":8.0,"y":4.0},{"x":3.0,"y":4.0}]}"#;

/// A folder of the test with the ring's layout and factsheets and a scenario file
/// `ring.toml` of these settings: `robots` are the robot blocks, `zones` the RELEASE
/// zones (besides the ring's own `crossing`), `horizon` the claim horizon.
fn ring_run(test: &str, seed: u64, horizon: Option<u32>, robots: &str, zones: &[&str]) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("traffic_zones")
        .join(test);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    for name in ["diff_robot.factsheet.json", "small_robot.factsheet.json"] {
        fs::copy(scenarios().join("robots").join(name), dir.join(name)).unwrap();
    }
    // the ring's layout, which admits the differential robot only; with the small
    // robot (C5) every node and edge admits it too
    let mut lif = fs::read_to_string(scenarios().join("ring/ring.lif.json")).unwrap();
    if robots.contains("small_robot") {
        lif = lif.replace(
            r#"{"manufacturer": "ACME", "seriesName": "X1"}]"#,
            r#"{"manufacturer": "ACME", "seriesName": "X1"}, {"manufacturer": "ACME", "seriesName": "C5"}]"#,
        );
    }
    fs::write(dir.join("ring.lif.json"), lif).unwrap();
    // the ring's own zone set, with the extra zones after it
    let own: serde_json::Value = serde_json::from_str(
        &fs::read_to_string(scenarios().join("ring/ring_zones.json")).unwrap(),
    )
    .unwrap();
    let mut all = own["zones"].as_array().unwrap().clone();
    for z in zones {
        all.push(serde_json::from_str(z).unwrap());
    }
    let mut set = own.clone();
    set["zones"] = serde_json::Value::Array(all);
    fs::write(dir.join("ring_zones.json"), set.to_string()).unwrap();
    let horizon = horizon.map_or(String::new(), |h| format!("claim_horizon = {h}\n"));
    let text = format!(
        r#"version = 1

[run]
name = "ring-jobs"
seed = {seed}
duration = 1800.0
start_time = 2026-11-20T10:00:00Z

[site]
lif = "ring.lif.json"
zone_sets = ["ring_zones.json"]

[sim]
time_step = 0.05

[server]
policy = "traffic"
{horizon}
{robots}
[jobs]
rate_per_hour = 60.0
nodes = ["N0", "N1", "N2", "N3"]

[disturbances]
enabled = true
speed_variation = 0.05
action_variation = 0.2
stops_per_hour = 12.0
stop_seconds_min = 5.0
stop_seconds_max = 15.0
"#
    );
    let file = dir.join("ring.toml");
    fs::write(&file, text).unwrap();
    file
}

/// What one checked run came to.
struct Checked {
    steps: u64,
    /// The most robots inside one RELEASE zone in any step.
    most: usize,
    /// The steps with two or more inside one RELEASE zone: (time, zone index).
    violations: Vec<(f64, usize)>,
    collisions: usize,
    done: usize,
}

fn checked(file: &Path) -> Checked {
    let scenario = Scenario::load(file).unwrap();
    let mut world = scenario.build_world(file.parent().unwrap()).unwrap();
    let steps = Rc::new(RefCell::new(0));
    let most = Rc::new(RefCell::new(0));
    let violations = Rc::new(RefCell::new(Vec::new()));
    let zone_set = fs::read_to_string(file.parent().unwrap().join("ring_zones.json")).unwrap();
    world.set_observer(Box::new(TwoInside {
        zone_set,
        zones: None,
        steps: steps.clone(),
        most: most.clone(),
        violations: violations.clone(),
    }));
    let adapter = traffic_setup::adapter(&scenario, file).unwrap();
    let result = summary::run_with_policy(&scenario, world, Box::new(adapter)).unwrap();
    Checked {
        steps: *steps.borrow(),
        most: *most.borrow(),
        violations: violations.borrow().clone(),
        collisions: result.collision_count,
        done: result.jobs.done,
    }
}

fn assert_safe(c: &Checked) {
    assert_eq!(c.steps, 36_000, "every step of the run was checked");
    assert_eq!(c.violations, vec![], "two robots inside one RELEASE zone");
    assert_eq!(c.collisions, 0);
    assert!(c.done > 0, "jobs are done: {}", c.done);
}

#[test]
fn never_two_robots_in_one_release_zone_with_no_horizon() {
    let file = ring_run("no_horizon", 7, None, RING_ROBOTS, &[]);
    let c = checked(&file);
    assert_safe(&c);
    assert_eq!(c.most, 1, "a robot does go into the zone");
}

#[test]
fn never_two_robots_in_one_release_zone_with_horizon_3() {
    let file = ring_run("horizon_3", 7, Some(3), RING_ROBOTS, &[]);
    let c = checked(&file);
    assert_safe(&c);
    assert_eq!(c.most, 1);
}

#[test]
fn two_release_zones_sharing_a_road_are_both_kept_to_one_robot() {
    // `west` and the ring's `crossing` both hold the edge N0 → N1: a robot on it must
    // be granted both
    let file = ring_run("two_zones", 7, Some(3), RING_ROBOTS, &[WEST]);
    let c = checked(&file);
    assert_safe(&c);
    assert_eq!(c.most, 1);
}

#[test]
fn two_robot_types_of_different_size_keep_to_the_zone_too() {
    let file = ring_run("two_types", 7, Some(3), TWO_TYPES, &[]);
    let c = checked(&file);
    assert_safe(&c);
    assert_eq!(c.most, 1);
}

#[test]
fn several_seeds_with_and_without_a_horizon_are_safe() {
    for seed in [8, 9, 10] {
        for horizon in [None, Some(3)] {
            let name = format!("seed_{seed}_{horizon:?}");
            let file = ring_run(&name, seed, horizon, RING_ROBOTS, &[]);
            let c = checked(&file);
            assert_safe(&c);
        }
    }
}
