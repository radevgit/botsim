//! Jobs done, as the recording shows them: the count that the viewer, the exported
//! frames and the [`JobsDone`] report share.

use std::collections::{BTreeMap, HashMap};

use botsim_record::{LayoutLine, RobotRecord, SnapshotLine};

use crate::{Report, Table};

/// The order without the `-r` that each new order for the same job gets at its end (a
/// new route, a step aside).
fn job_of(order: &str) -> &str {
    order.trim_end_matches("-r")
}

/// Counts the jobs done, a snapshot at a time. A job is done when a robot's order
/// changes away from one that is a job (see [`RobotRecord::job`]); a new order for the
/// same job (`job-5`, then `job-5-r`) is no change. The first snapshot has no earlier
/// order, so it counts nothing.
#[derive(Debug, Default)]
struct Counter {
    /// Of each robot, in the snapshot before: whether it had a job, and its order.
    last: HashMap<String, (bool, String)>,
}

impl Counter {
    /// The jobs done since the snapshot before.
    fn step(&mut self, snapshot: &SnapshotLine) -> usize {
        let mut done = 0;
        for robot in &snapshot.robots {
            if let Some((job, order)) = self.last.get_mut(&robot.id) {
                if *job && job_of(order) != job_of(&robot.order) {
                    done += 1;
                }
                *job = robot.job;
                order.clone_from(&robot.order);
            } else {
                self.last
                    .insert(robot.id.clone(), (robot.job, robot.order.clone()));
            }
        }
        done
    }
}

/// For each snapshot, the jobs done up to and including it. One entry per snapshot, in
/// order.
pub fn jobs_done_by_snapshot(snapshots: &[SnapshotLine]) -> Vec<usize> {
    let mut counter = Counter::default();
    let mut done = 0;
    snapshots
        .iter()
        .map(|s| {
            done += counter.step(s);
            done
        })
        .collect()
}

/// The robots that have a job now.
pub fn jobs_in_progress(robots: &[RobotRecord]) -> usize {
    robots.iter().filter(|r| r.job).count()
}

/// The length of a time slice of [`JobsDone`] if none is given, in seconds (assumed).
const SLICE_SECONDS: f64 = 300.0;

/// One row per time slice: the jobs done in it, and up to its end.
#[derive(Debug)]
pub struct JobsDone {
    /// The length of a slice in simulated seconds.
    slice: f64,
    counter: Counter,
    /// The jobs done in each slice that has a snapshot, by its number.
    slices: BTreeMap<u64, usize>,
}

impl JobsDone {
    /// Slices of `seconds`; of the default length (300 s) if that is not above 0.
    pub fn new(seconds: f64) -> JobsDone {
        JobsDone {
            slice: if seconds.is_finite() && seconds > 0.0 {
                seconds
            } else {
                SLICE_SECONDS
            },
            counter: Counter::default(),
            slices: BTreeMap::new(),
        }
    }
}

impl Default for JobsDone {
    fn default() -> JobsDone {
        JobsDone::new(SLICE_SECONDS)
    }
}

impl Report for JobsDone {
    fn snapshot(&mut self, _: &LayoutLine, snapshot: &SnapshotLine, _: f64) {
        // A slice holds the times after its start, up to and including its end.
        let number = ((snapshot.time / self.slice).ceil() - 1.0).max(0.0) as u64;
        *self.slices.entry(number).or_default() += self.counter.step(snapshot);
    }

    fn finish(&mut self, _: &LayoutLine) -> Table {
        let mut total = 0;
        let rows = self
            .slices
            .iter()
            .map(|(&number, &done)| {
                total += done;
                vec![
                    format!("{}", number as f64 * self.slice),
                    done.to_string(),
                    total.to_string(),
                ]
            })
            .collect();
        Table {
            title: format!("Jobs done, per {} s", self.slice),
            columns: ["from_seconds", "done", "total"].map(String::from).to_vec(),
            rows,
        }
    }
}
