//! J1: jobs of several kinds with shares (`JobGenerator::mixed`): the kind comes first, the
//! shares are met, a pickup and a drop are never the same node, the same seed gives the
//! same jobs, and bad input is an error, not a panic.

use botsim_model::job::Job;
use botsim_model::time::Millis;
use botsim_sim::jobs::{JobError, JobGenerator, JobKind, KindRoute};

/// 0.05 s steps, 3600 jobs per hour: a job in about one step in twenty.
const DT: f64 = 0.05;
const RATE: f64 = 3600.0;

fn kind(share: f64, route: KindRoute) -> JobKind {
    JobKind { share, route }
}

fn from_to(pickups: &[&[usize]], drops: &[&[usize]]) -> KindRoute {
    KindRoute::FromTo {
        pickups: pickups.iter().map(|p| p.to_vec()).collect(),
        drops: drops.iter().map(|p| p.to_vec()).collect(),
    }
}

/// The four kinds of the share test, each with its own nodes: a kind of 35 % from node 0,
/// one of 35 % from node 2, 25 % from node 4, and 5 % between nodes 6, 7 and 8.
fn four_kinds() -> Vec<JobKind> {
    vec![
        kind(35.0, from_to(&[&[0]], &[&[1]])),
        kind(35.0, from_to(&[&[2]], &[&[3]])),
        kind(25.0, from_to(&[&[4]], &[&[5]])),
        kind(5.0, KindRoute::Between(vec![vec![6], vec![7], vec![8]])),
    ]
}

/// All jobs of `steps` steps.
fn run(g: &mut JobGenerator, steps: u64) -> Vec<Job> {
    (1..=steps)
        .filter_map(|t| g.step(Millis(50 * t as i64)))
        .collect()
}

#[test]
fn a_kind_with_all_the_share_gives_only_its_pickups_and_drops() {
    // 100 % from node 0 to nodes 1 or 2: every job, and nothing else
    let kinds = [kind(100.0, from_to(&[&[0]], &[&[1], &[2]]))];
    let mut g = JobGenerator::mixed(1, &kinds, RATE, DT).unwrap();
    let jobs = run(&mut g, 20_000);
    assert!(jobs.len() > 500, "{} jobs", jobs.len());
    for j in &jobs {
        assert_eq!(j.pickup, 0);
        assert!(j.drop == 1 || j.drop == 2, "drop {}", j.drop);
    }
}

#[test]
fn the_shares_are_met_within_a_statistical_bound() {
    // 200 000 steps: about 10 000 jobs; each share within 5 standard deviations
    let mut g = JobGenerator::mixed(3, &four_kinds(), RATE, DT).unwrap();
    let jobs = run(&mut g, 200_000);
    let n = jobs.len();
    assert!((9_500..=10_500).contains(&n), "{n} jobs");
    let count = |f: &dyn Fn(usize) -> bool| jobs.iter().filter(|j| f(j.pickup)).count();
    let shares = [
        (count(&|p| p == 0), 0.35),
        (count(&|p| p == 2), 0.35),
        (count(&|p| p == 4), 0.25),
        (count(&|p| (6..=8).contains(&p)), 0.05),
    ];
    for (got, p) in shares {
        let f = got as f64 / n as f64;
        let sd = (p * (1.0 - p) / n as f64).sqrt();
        assert!(
            (f - p).abs() <= 5.0 * sd,
            "share {f:.4}, wanted {p}: {got} of {n}"
        );
    }
}

#[test]
fn a_pickup_and_a_drop_are_never_the_same_node() {
    // rack to rack: the same places at both ends, with a station of two nodes; and a
    // route between places of two nodes each
    let kinds = [
        kind(40.0, from_to(&[&[0], &[1, 2]], &[&[0], &[1, 2]])),
        // overlapping places: node 1 is a pickup and a drop, but not for the same job
        kind(30.0, from_to(&[&[0, 1]], &[&[1, 2]])),
        kind(30.0, KindRoute::Between(vec![vec![1, 3], vec![4, 5]])),
    ];
    let mut g = JobGenerator::mixed(5, &kinds, RATE, DT).unwrap();
    let jobs = run(&mut g, 50_000);
    assert!(jobs.len() > 1_000);
    for j in &jobs {
        assert_ne!(j.pickup, j.drop, "job {}", j.id);
    }
}

#[test]
fn the_same_seed_gives_the_same_jobs_and_another_seed_other_jobs() {
    let mk = |seed| JobGenerator::mixed(seed, &four_kinds(), RATE, DT).unwrap();
    let a = run(&mut mk(9), 20_000);
    assert!(!a.is_empty());
    assert_eq!(a, run(&mut mk(9), 20_000));
    assert_ne!(a, run(&mut mk(10), 20_000));
}

#[test]
fn the_kinds_draw_from_their_own_stream() {
    // the same seed with and without kinds gives other jobs: the kinds use "job-kinds"
    let kinds = [kind(100.0, from_to(&[&[0, 1, 2, 3]], &[&[4, 5, 6]]))];
    let mut with = JobGenerator::mixed(11, &kinds, RATE, DT).unwrap();
    let mut without = JobGenerator::new(11, &[0, 1, 2, 3, 4, 5, 6], RATE, DT).unwrap();
    assert_ne!(run(&mut with, 20_000), run(&mut without, 20_000));
}

#[test]
fn bad_input_is_an_error_not_a_panic() {
    let err = |kinds: &[JobKind]| JobGenerator::mixed(1, kinds, RATE, DT).err();
    assert_eq!(err(&[]), Some(JobError::NoKinds));
    assert_eq!(
        err(&[kind(99.0, from_to(&[&[0]], &[&[1]]))]),
        Some(JobError::SharesNot100(99.0))
    );
    assert_eq!(
        err(&[
            kind(-1.0, from_to(&[&[0]], &[&[1]])),
            kind(101.0, from_to(&[&[0]], &[&[1]]))
        ]),
        Some(JobError::BadShare(-1.0))
    );
    assert!(matches!(
        err(&[kind(f64::NAN, from_to(&[&[0]], &[&[1]]))]),
        Some(JobError::BadShare(_))
    ));
    assert_eq!(
        err(&[kind(100.0, from_to(&[], &[&[1]]))]),
        Some(JobError::EmptyGroup)
    );
    assert_eq!(
        err(&[kind(100.0, from_to(&[&[1]], &[]))]),
        Some(JobError::EmptyGroup)
    );
    // one node, the pickup and the drop: no pair of different nodes
    assert_eq!(
        err(&[kind(100.0, from_to(&[&[0]], &[&[0]]))]),
        Some(JobError::NoPair)
    );
    // a route between one place only
    assert_eq!(
        err(&[kind(100.0, KindRoute::Between(vec![vec![0], vec![0]]))]),
        Some(JobError::TooFewNodes)
    );
    // two places that share a node: a pickup could be the drop
    assert_eq!(
        err(&[kind(
            100.0,
            KindRoute::Between(vec![vec![0, 1], vec![1, 2]])
        )]),
        Some(JobError::PlacesShareNode)
    );
}

#[test]
fn without_kinds_the_jobs_are_the_same_as_before() {
    // the first jobs of a seed, from plain nodes (as before J1); the values are pinned
    let mut g = JobGenerator::new(29, &[0, 1, 2, 3, 4], 900.0, DT).unwrap();
    let got: Vec<(usize, usize)> = run(&mut g, 4_000)
        .iter()
        .take(8)
        .map(|j| (j.pickup, j.drop))
        .collect();
    assert_eq!(got, PINNED);
}

const PINNED: &[(usize, usize)] = &[
    (2, 3),
    (1, 0),
    (3, 4),
    (0, 3),
    (0, 1),
    (3, 1),
    (0, 1),
    (1, 0),
];
