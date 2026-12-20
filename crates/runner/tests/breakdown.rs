//! `[[breakdown]]` in a scenario: a robot breaks down at a time, with or without a repair.

use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary::{self, Summary};

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data")
}

fn run_text(text: &str) -> Summary {
    let s = Scenario::from_toml(text).unwrap();
    summary::run(&s, s.build_world(&data()).unwrap()).unwrap()
}

/// jobs.toml (2 robots R-001 and R-002 on a ring, random jobs, 2400 s) with a section appended.
fn with(section: &str) -> String {
    let base = std::fs::read_to_string(data().join("jobs.toml")).unwrap();
    format!("{base}\n{section}\n")
}

#[test]
fn a_robot_that_stays_broken_does_no_more_work_and_the_run_goes_on() {
    let plain = run_text(&with(""));
    let broken = run_text(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 600.0",
    ));
    eprintln!("jobs done {} → {}", plain.jobs.done, broken.jobs.done);
    assert_eq!(broken.jobs.created, plain.jobs.created);
    assert!(broken.jobs.done < plain.jobs.done);
    assert_eq!(broken.collision_count, 0);
    let r1 = broken
        .robots
        .iter()
        .find(|r| r.serial_number == "R-001")
        .unwrap();
    let r2 = broken
        .robots
        .iter()
        .find(|r| r.serial_number == "R-002")
        .unwrap();
    assert!(
        r2.jobs_done > r1.jobs_done,
        "{} vs {}",
        r2.jobs_done,
        r1.jobs_done
    );
}

#[test]
fn the_jobs_of_a_broken_robot_go_to_the_other_robot() {
    let broken = run_text(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 600.0",
    ));
    eprintln!("{:?}", broken.jobs);
    // only R-002 works on a job at the end; at most the one tote R-001 carried is lost
    assert!(broken.jobs.in_progress <= 1, "{:?}", broken.jobs);
    assert!(broken.jobs.rejected <= 1, "{:?}", broken.jobs);
    assert_eq!(broken.collision_count, 0);
    assert_eq!(broken.deadlock_count, 0);
}

#[test]
fn a_repaired_robot_works_again() {
    let never = run_text(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 600.0",
    ));
    let repaired = run_text(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 600.0\nrepair_after = 300.0",
    ));
    eprintln!("jobs done {} → {}", never.jobs.done, repaired.jobs.done);
    assert!(repaired.jobs.done >= never.jobs.done);
}

#[test]
fn wrong_breakdowns_are_refused_and_name_the_entry() {
    let unknown = Scenario::from_toml(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-9\"\nat = 10.0",
    ))
    .unwrap();
    let e = match unknown.build_world(&data()) {
        Ok(_) => panic!("an unknown robot must be refused"),
        Err(e) => e.to_string(),
    };
    assert!(e.contains("breakdown 1") && e.contains("R-9"), "{e}");

    let negative = Scenario::from_toml(&with(
        "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = -5.0",
    ))
    .unwrap();
    assert!(negative.build_world(&data()).is_err());
    // a misspelled key
    assert!(
        Scenario::from_toml(&with(
            "[[breakdown]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\natt = 5.0"
        ))
        .is_err()
    );
}
