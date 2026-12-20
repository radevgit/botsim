//! The fleet figures shown with a recording: the jobs done, the jobs in progress and the
//! median charge. The viewer's side panel and the bottom strip of the exported frames both
//! use these, so they count the same things. Only what the recording holds is used.

use std::collections::HashMap;

use botsim_record::{RobotRecord, SnapshotLine};

/// The figures of the bottom strip of an exported frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Figures {
    /// The jobs done up to the frame (see [`jobs_done_by_snapshot`]).
    pub jobs_done: usize,
    /// The median charge of the robots that report one, in percent; `None` if none does.
    pub median_charge: Option<f64>,
}

/// Whether an order is a job: not empty, and not a charge (`charge…`).
pub fn is_job(order: &str) -> bool {
    !order.is_empty() && !order.starts_with("charge")
}

/// The order without the `-r` that each new order for the same job gets at its end (a
/// new route, a step aside).
fn job_of(order: &str) -> &str {
    order.trim_end_matches("-r")
}

/// For each snapshot, the jobs done up to and including it. A job is done when a robot's
/// order changes away from it (to another job, to a charge, or to nothing); a new order
/// for the same job (`job-5`, then `job-5-r`) is no change. The first snapshot has no
/// earlier order, so it counts nothing. One entry per snapshot, in order.
pub fn jobs_done_by_snapshot(snapshots: &[SnapshotLine]) -> Vec<usize> {
    let mut last: HashMap<&str, &str> = HashMap::new();
    let mut done = 0;
    let mut out = Vec::with_capacity(snapshots.len());
    for s in snapshots {
        for r in &s.robots {
            if last
                .get(r.id.as_str())
                .is_some_and(|&previous| is_job(previous) && job_of(previous) != job_of(&r.order))
            {
                done += 1;
            }
            last.insert(r.id.as_str(), r.order.as_str());
        }
        out.push(done);
    }
    out
}

/// The robots that have a job now.
pub fn jobs_in_progress(robots: &[RobotRecord]) -> usize {
    robots.iter().filter(|r| is_job(&r.order)).count()
}

/// The median of the charges of the robots that report one, in percent: the middle one,
/// or the mean of the two middle ones. `None` if no robot reports a charge.
pub fn median_charge(robots: &[RobotRecord]) -> Option<f64> {
    let mut charges: Vec<f64> = robots.iter().filter_map(|r| r.charge).collect();
    if charges.is_empty() {
        return None;
    }
    charges.sort_by(f64::total_cmp);
    let n = charges.len();
    Some(if n % 2 == 1 {
        charges[n / 2]
    } else {
        (charges[n / 2 - 1] + charges[n / 2]) / 2.0
    })
}

/// The index of the recorded snapshot that is shown at `t`: the last one at or before `t`,
/// or the first one if `t` is before all of them (0 for no snapshots).
pub fn recorded_index(snapshots: &[SnapshotLine], t: f64) -> usize {
    snapshots.partition_point(|s| s.time <= t).saturating_sub(1)
}
