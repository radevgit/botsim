//! J1: `[[jobs.kinds]]` in a scenario: each kind with its share, from its stations to its
//! stations; the errors of bad input. The layout is the mixed fleet example: Goods-In (P0),
//! Rack-A (P1 and P4), Rack-B (P2), Goods-Out (P3); P5 is on no station.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim_model::time::Millis;

fn dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/mixed")
}

/// The mixed fleet scenario with the given text in place of its `[jobs]` section.
fn text(jobs: &str) -> String {
    let base = std::fs::read_to_string(dir().join("mixed_fleet.toml")).unwrap();
    format!("{}[jobs]\n{jobs}\n", base.split("[jobs]").next().unwrap())
}

/// The (pickup, drop) node ids of the jobs of a long run.
fn pairs(jobs: &str) -> BTreeSet<(String, String)> {
    let s = Scenario::from_toml(&text(jobs)).unwrap();
    let w = s.build_world(&dir()).unwrap();
    let mut g = s.job_generator(w.graph()).unwrap().unwrap();
    let mut used = BTreeSet::new();
    for t in 0..400_000 {
        if let Some(j) = g.step(Millis(t)) {
            used.insert((
                w.graph().nodes[j.pickup].id.clone(),
                w.graph().nodes[j.drop].id.clone(),
            ));
        }
    }
    used
}

/// The error the scenario gives for the `[jobs]` section, when reading it or making the
/// generator.
fn refused(jobs: &str) -> String {
    let s = match Scenario::from_toml(&text(jobs)) {
        Ok(s) => s,
        Err(e) => return format!("{e}"),
    };
    let w = s.build_world(&dir()).unwrap();
    match s.job_generator(w.graph()) {
        Ok(_) => panic!("the scenario is accepted: {jobs}"),
        Err(e) => format!("{e}"),
    }
}

fn set(ids: &[&str]) -> BTreeSet<String> {
    ids.iter().map(|s| s.to_string()).collect()
}

#[test]
fn an_inbound_kind_goes_from_the_goods_in_to_the_racks_only() {
    // 100 % inbound: the pickup is the goods-in node, the drop a rack node (P1, P2, P4)
    let used = pairs(
        "rate_per_hour = 600.0\n\
         [[jobs.kinds]]\nshare = 100.0\nfrom = [\"Goods-In\"]\nto = [\"Rack-A\", \"Rack-B\"]",
    );
    assert!(used.len() >= 3, "{used:?}");
    for (pickup, drop) in &used {
        assert_eq!(pickup, "P0");
        assert!(["P1", "P2", "P4"].contains(&drop.as_str()), "drop {drop}");
    }
    assert_eq!(
        used.iter().map(|(_, d)| d.clone()).collect::<BTreeSet<_>>(),
        set(&["P1", "P2", "P4"])
    );
}

#[test]
fn a_kind_without_stations_draws_between_all_stations_as_the_jobs_without_kinds() {
    // every node that is on a station, as without kinds: P0 to P4 (P5 is on no station)
    let used = pairs("rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = 100.0");
    let nodes: BTreeSet<String> = used
        .iter()
        .flat_map(|(a, b)| [a.clone(), b.clone()])
        .collect();
    assert_eq!(nodes, set(&["P0", "P1", "P2", "P3", "P4"]));
    assert!(used.iter().all(|(a, b)| a != b));
}

#[test]
fn a_kind_without_stations_uses_the_listed_stations_when_there_are_some() {
    let used = pairs(
        "rate_per_hour = 600.0\nstations = [\"Goods-In\", \"Rack-B\"]\n\
         [[jobs.kinds]]\nshare = 100.0",
    );
    let nodes: BTreeSet<String> = used
        .iter()
        .flat_map(|(a, b)| [a.clone(), b.clone()])
        .collect();
    assert_eq!(nodes, set(&["P0", "P2"]));
}

#[test]
fn two_kinds_with_shares_are_both_used() {
    let used = pairs(
        "rate_per_hour = 600.0\n\
         [[jobs.kinds]]\nname = \"inbound\"\nshare = 50.0\nfrom = [\"Goods-In\"]\nto = [\"Rack-B\"]\n\
         [[jobs.kinds]]\nname = \"other\"\nshare = 50.0",
    );
    // the inbound job, and the other kind's jobs between all the stations
    assert!(
        used.contains(&("P0".to_string(), "P2".to_string())),
        "{used:?}"
    );
    assert!(used.len() > 3, "{used:?}");
}

#[test]
fn bad_kinds_are_refused_with_a_message_and_no_panic() {
    let msg = refused("rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = 99.0");
    assert!(msg.contains("add up to 100"), "{msg}");

    let msg =
        refused("rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = 100.0\nfrom = [\"Goods-In\"]");
    assert!(msg.contains("needs both from and to"), "{msg}");

    let msg = refused(
        "rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = 100.0\nfrom = [\"Nope\"]\nto = [\"Rack-B\"]",
    );
    assert!(
        msg.contains("station \"Nope\" is not in the layout"),
        "{msg}"
    );

    let msg = refused(
        "rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = -5.0\nfrom = [\"Goods-In\"]\nto = [\"Rack-B\"]\n[[jobs.kinds]]\nshare = 105.0",
    );
    assert!(msg.contains("share must be a finite number >= 0"), "{msg}");

    let msg =
        refused("rate_per_hour = 600.0\nnodes = [\"P0\", \"P2\"]\n[[jobs.kinds]]\nshare = 100.0");
    assert!(msg.contains("kinds go with stations"), "{msg}");

    let msg = refused(
        "rate_per_hour = 600.0\n[[jobs.kinds]]\nshare = 100.0\nfrom = [\"Goods-In\"]\nto = [\"Goods-In\"]",
    );
    assert!(
        msg.contains("no pickup node and drop node that differ"),
        "{msg}"
    );
}
