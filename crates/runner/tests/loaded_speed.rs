//! The `loaded_speed` setting of a `[[robot]]` group: taken over by the robots, checked, and
//! slowing the jobs down.

use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary;

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

/// One robot at A and jobs between A and C, 20 m apart on a two-way road (the test robot: top
/// speed 1.5 m/s).
fn text(extra: &str) -> String {
    format!(
        r#"
version = 1

[run]
name = "t"
seed = 1
duration = 600.0
start_time = 2026-11-20T10:00:00Z

[site]
lif = "corridor.lif.json"

[sim]
time_step = 0.05

[jobs]
rate_per_hour = 600.0                   # more jobs than the robot can do: the number done is its speed
nodes = ["A", "C"]

[[robot]]
manufacturer = "ACME"
serial_prefix = "R"
factsheet = "diff_robot.factsheet.json"
start_nodes = ["A"]
action_time = 2.0
{extra}
"#
    )
}

fn invalid(extra: &str) -> String {
    let s = match Scenario::from_toml(&text(extra)) {
        Err(e) => return e.to_string(),
        Ok(s) => s,
    };
    match s.build_world(&data()) {
        Err(e) => e.to_string(),
        Ok(_) => panic!("accepted: {extra}"),
    }
}

fn done(extra: &str) -> usize {
    let s = Scenario::from_toml(&text(extra)).unwrap();
    let r = summary::run(&s, s.build_world(&data()).unwrap()).unwrap();
    r.jobs.done
}

#[test]
fn a_loaded_speed_above_the_top_speed_or_not_above_zero_is_refused() {
    assert!(invalid("loaded_speed = 2.0").contains("above the factsheet's maximumSpeed"));
    assert!(invalid("loaded_speed = 0.0").contains("loaded_speed"));
    assert!(invalid("loaded_speed = -1.0").contains("loaded_speed"));
}

#[test]
fn a_loaded_speed_equal_to_the_top_speed_changes_nothing() {
    assert_eq!(done("loaded_speed = 1.5"), done(""));
}

#[test]
fn a_slow_loaded_speed_makes_the_jobs_take_longer() {
    // 20 m of the job are driven loaded: at 0.3 m/s that is 67 s instead of 14 s
    let (fast, slow) = (done(""), done("loaded_speed = 0.3"));
    assert!(
        slow < fast,
        "{slow} jobs done with a load speed of 0.3, {fast} without"
    );
}
