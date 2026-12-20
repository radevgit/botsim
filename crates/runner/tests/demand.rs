//! `[jobs] demand_per_hour`: a rate per period, and the summary's figures per period.

use std::path::{Path, PathBuf};

use botsim::BuildWorld;
use botsim::scenario::Scenario;
use botsim::summary::{self, Summary};

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// The M1 scenario with short stops (12 robots) for `seconds`.
fn m1(seconds: f64) -> Scenario {
    let mut scenario = Scenario::load(&scenarios().join("m1/m1_short.toml")).unwrap();
    scenario.run.duration = seconds;
    scenario
}

fn run(scenario: &Scenario) -> Summary {
    let world = scenario.build_world(&scenarios().join("m1")).unwrap();
    summary::run(scenario, world).unwrap()
}

fn demand(seconds: f64, period: f64, values: &[f64]) -> Scenario {
    let mut scenario = m1(seconds);
    let jobs = scenario.jobs.as_mut().unwrap();
    jobs.rate_per_hour = None;
    jobs.demand_per_hour = values.to_vec();
    jobs.demand_period = Some(period);
    scenario
}

#[test]
fn the_same_value_in_every_period_gives_the_run_of_that_constant_rate() {
    let mut constant = m1(600.0);
    constant.jobs.as_mut().unwrap().rate_per_hour = Some(360.0);
    let constant = run(&constant);
    let mut periods = run(&demand(600.0, 100.0, &[360.0; 6]));
    assert!(constant.periods.is_empty());
    assert_eq!(periods.periods.len(), 6);
    periods.periods.clear();
    assert_eq!(periods, constant);
}

#[test]
fn the_periods_follow_the_demand_and_add_up_to_the_totals() {
    let s = run(&demand(
        650.0,
        100.0,
        &[0.0, 720.0, 720.0, 0.0, 0.0, 0.0, 0.0],
    ));
    assert_eq!(s.periods.len(), 7);
    let arrived: Vec<usize> = s.periods.iter().map(|p| p.arrived).collect();
    assert_eq!(arrived[0], 0);
    assert!(arrived[1] > 0 && arrived[2] > 0);
    assert_eq!(&arrived[3..], [0, 0, 0, 0]);
    assert_eq!(arrived.iter().sum::<usize>(), s.jobs.created);
    assert_eq!(s.periods.iter().map(|p| p.done).sum::<usize>(), s.jobs.done);
    assert_eq!(
        s.periods.iter().map(|p| p.not_done).sum::<usize>(),
        s.jobs.created - s.jobs.done
    );
    let last = s.periods.last().unwrap();
    assert_eq!(last.queue_at_end, s.jobs.waiting_for_robot);
    // a period without orders has no ratio and no waits
    assert_eq!(s.periods[0].fulfilment, None);
    assert_eq!(s.periods[0].order_wait_max_seconds, None);
}

#[test]
fn a_bad_demand_is_an_error() {
    let cases = [
        (
            "demand_per_hour = [1.0]\ndemand_period = 500.0",
            "covers 500 s",
        ),
        ("demand_per_hour = [-1.0]", "demand_per_hour"),
        (
            "demand_per_hour = [1.0]\ndemand_period = 1800.02",
            "whole number of time steps",
        ),
        ("demand_per_hour = [1.0]\nrate_per_hour = 1.0", "not both"),
        (
            "rate_per_hour = 1.0\ndemand_period = 100.0",
            "goes with demand_per_hour",
        ),
        ("", "needs rate_per_hour or demand_per_hour"),
    ];
    for (jobs, text) in cases {
        let toml = format!(
            "version = 1\nrobot = []\n\
             [run]\nname = \"d\"\nseed = 1\nduration = 600.0\n\
             start_time = 2026-11-20T00:00:00Z\n\
             [site]\nlif = \"m1.lif.json\"\n[sim]\ntime_step = 0.05\n\
             [jobs]\n{jobs}\n"
        );
        let error = Scenario::from_toml(&toml).err().map(|e| e.to_string());
        assert!(
            error.as_deref().is_some_and(|e| e.contains(text)),
            "{jobs:?}: {error:?}"
        );
    }
}
