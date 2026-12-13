//! Several totes per trip: which jobs a robot takes together, and the stops it gets.
//!
//! The line: A – B – C – D – E, 10 m apart, both ways. Racks are at A to D, a pick
//! station at E.

use botsim_dispatcher::{Dispatcher, StopAction, Task};
use botsim_model::graph::NodeIdx;

mod common;
use common::*;

/// Racks at A to D, a station at E.
fn racks_and_station() -> Vec<(&'static str, NodeIdx)> {
    vec![
        ("shelf", A),
        ("shelf", B),
        ("shelf", C),
        ("shelf", D),
        ("workstation", E),
    ]
}

/// A rig with one robot that carries `trays` totes.
fn rig(trays: usize, window: Option<usize>) -> Rig {
    let mut rig = Rig::new(line(&racks_and_station()), 1);
    rig.dispatcher.set_trays(vec![trays], window);
    rig
}

/// The stops of a task: (node, job, picks).
fn stops(task: &Task) -> Vec<(NodeIdx, u64, bool)> {
    task.stops
        .iter()
        .map(|s| {
            let picks = s.action == StopAction::Pick;
            let node = if picks { s.job.pickup } else { s.job.drop };
            (node, s.job.id, picks)
        })
        .collect()
}

#[test]
fn totes_for_one_station_are_picked_rack_by_rack_the_nearest_next() {
    let mut rig = rig(3, None);
    rig.jobs(&[job(1, A, E), job(2, D, E), job(3, B, E), job(4, C, E)]);
    rig.dispatch(&[at(A)]);
    let task = &rig.script.given[0].1;
    // the oldest job first, then the rack nearest to the one before; three trays
    assert_eq!(
        stops(task),
        [
            (A, 1, true),
            (B, 3, true),
            (C, 4, true),
            (E, 1, false),
            (E, 3, false),
            (E, 4, false),
        ]
    );
    assert_eq!(task.job, job(1, A, E));
    assert_eq!(task.pickup_at, 0);
    let ats: Vec<usize> = task.stops.iter().map(|s| s.at).collect();
    assert_eq!(ats, [0, 1, 2, 4, 4, 4]);
    assert_eq!(task.edges.len(), 4);
    assert_eq!(rig.pending(), [2], "no tray for it");
}

#[test]
fn the_window_limits_which_waiting_jobs_join() {
    let mut rig = rig(3, Some(3));
    rig.jobs(&[job(1, A, E), job(2, D, E), job(3, B, E), job(4, C, E)]);
    rig.dispatch(&[at(A)]);
    let picked: Vec<u64> = stops(&rig.script.given[0].1)
        .iter()
        .filter(|s| s.2)
        .map(|s| s.1)
        .collect();
    assert_eq!(picked, [1, 3, 2], "job 4 is the fourth waiting job");
    assert_eq!(rig.pending(), [4]);
}

#[test]
fn totes_from_one_station_are_loaded_there_and_stored_one_by_one() {
    let mut rig = rig(3, None);
    rig.jobs(&[job(1, E, C), job(2, E, A), job(3, A, E), job(4, E, B)]);
    rig.dispatch(&[at(E)]);
    let task = &rig.script.given[0].1;
    assert_eq!(
        stops(task),
        [
            (E, 1, true),
            (E, 4, true),
            (E, 2, true),
            (C, 1, false),
            (B, 4, false),
            (A, 2, false),
        ]
    );
    assert_eq!(rig.pending(), [3], "the other direction");
}

#[test]
fn a_job_from_rack_to_rack_goes_alone() {
    let mut rig = rig(3, None);
    rig.jobs(&[job(1, A, B), job(2, A, E)]);
    rig.dispatch(&[at(A)]);
    assert!(rig.script.given[0].1.stops.is_empty());
    assert_eq!(rig.pending(), [2]);
}

#[test]
fn with_one_tray_a_task_is_as_before() {
    let mut rig = rig(1, None);
    rig.jobs(&[job(1, A, E), job(2, B, E)]);
    rig.dispatch(&[at(A)]);
    let task = &rig.script.given[0].1;
    assert!(task.stops.is_empty());
    assert_eq!((task.pickup_at, task.edges.len()), (0, 4));
    assert_eq!(rig.pending(), [2]);
}

#[test]
fn an_invalid_task_leaves_every_job_of_the_trip_waiting_in_order() {
    let mut rig = rig(3, None);
    rig.script.invalid.insert(0);
    rig.jobs(&[job(1, A, E), job(2, B, E)]);
    rig.dispatch(&[at(A)]);
    assert_eq!(rig.pending(), [1, 2]);
}
