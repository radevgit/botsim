use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim::scenario::Scenario;

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

fn scenario(extra: &str) -> String {
    format!(
        r#"
version = 1

[run]
name = "safety"
seed = 1
duration = 10.0
start_time = 2026-11-21T10:00:00Z

[site]
lif = "ring.lif.json"

[sim]
time_step = 0.05
{extra}

[[robot]]
manufacturer = "ACME"
serial_prefix = "R"
factsheet = "diff_robot.factsheet.json"
start_nodes = ["N0"]
action_time = 1.0
"#
    )
}

fn safety_stop(extra: &str) -> bool {
    Scenario::from_toml(&scenario(extra))
        .unwrap()
        .build_world(&data())
        .unwrap()
        .safety_stop()
}

#[test]
fn the_safety_stop_is_on_unless_the_scenario_switches_it_off() {
    assert!(safety_stop(""));
    assert!(safety_stop("safety_stop = true"));
    assert!(!safety_stop("safety_stop = false"));
}

#[test]
fn the_safety_stop_must_be_a_boolean() {
    assert!(Scenario::from_toml(&scenario("safety_stop = \"yes\"")).is_err());
}
