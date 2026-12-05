//! The fleet figures in the side panel: the longest current wait, the median charge, the
//! robots below the charge limit, the jobs done and in progress, and the chargers in use.
//! Only what the recording holds is used; a wait's start is the first snapshot at which the
//! robot has the waiting status, as the recording has no time for it. The chargers in total
//! come from the LIF file next to the recording (see `read_station_kinds`).

use std::collections::HashMap;

use botsim_export::{digital_text, jobs_in_progress, median_charge};
use botsim_record::{SnapshotLine, StatusRecord};

/// The charge below which a robot counts as low: the dispatcher's default `charge_low`
/// (25 %). The recording does not hold the scenario's value, so this is fixed here.
pub const CHARGE_LOW: f64 = 25.0;

/// The figures of the fleet at one moment. `None` where the recording has no robot to
/// count (no waiting robot, no robot with a charge, no charger in the LIF file).
#[derive(Debug, Clone, PartialEq)]
pub struct FleetFigures {
    /// Seconds the longest current wait has lasted.
    pub longest_wait: Option<f64>,
    /// Median charge of the robots that report one, in percent.
    pub median_charge: Option<f64>,
    /// Robots that report a charge below [`CHARGE_LOW`].
    pub low: usize,
    /// Of those, the robots at 0 %.
    pub empty: usize,
    /// Jobs finished so far (see `jobs_done_by_snapshot`).
    pub jobs_done: usize,
    /// Robots that have a job now.
    pub jobs_in_progress: usize,
    /// Robots charging now.
    pub chargers_busy: usize,
    /// Chargers in the layout, if the LIF file next to the recording has any.
    pub chargers_total: Option<usize>,
}

/// A dash for a figure the recording does not give.
fn dash() -> String {
    "–".to_string()
}

impl FleetFigures {
    /// The six lines of the stats block, each as a label and a value, the jobs first: the jobs
    /// done, the jobs in progress, the longest current wait (hh:mm:ss), the median charge, the
    /// robots below the charge limit with those at 0 % in brackets, and the chargers busy (of
    /// the total when the layout has one). A dash where there is nothing to count.
    pub fn lines(&self) -> [(String, String); 6] {
        [
            ("jobs done".to_string(), self.jobs_done.to_string()),
            (
                "jobs in progress".to_string(),
                self.jobs_in_progress.to_string(),
            ),
            (
                "longest wait".to_string(),
                self.longest_wait.map_or_else(dash, digital_text),
            ),
            (
                "median charge".to_string(),
                self.median_charge
                    .map_or_else(dash, |c| format!("{c:.0} %")),
            ),
            (
                format!("below {CHARGE_LOW:.0} %"),
                if self.median_charge.is_some() {
                    format!("{} ({} empty)", self.low, self.empty)
                } else {
                    dash()
                },
            ),
            (
                "chargers busy".to_string(),
                match self.chargers_total {
                    Some(total) => format!("{} / {total}", self.chargers_busy),
                    None => self.chargers_busy.to_string(),
                },
            ),
        ]
    }
}

/// The chargers of the layout: the nodes of the stations of type `charger` in the LIF file
/// (see `read_station_kinds`, which gives each node its station as `type, name`). `None` if
/// there are none.
pub fn chargers_total(station_kinds: &HashMap<String, String>) -> Option<usize> {
    let n = station_kinds
        .values()
        .filter(|kind| *kind == "charger" || kind.starts_with("charger,"))
        .count();
    (n > 0).then_some(n)
}

/// Whether a robot in this status is waiting: for a robot ahead, a zone or a lift.
fn is_waiting(status: StatusRecord) -> bool {
    matches!(
        status,
        StatusRecord::WaitingForRelease
            | StatusRecord::WaitingForZone
            | StatusRecord::WaitingForLift
    )
}

/// For each snapshot, the earliest time at which a robot that waits in it started its
/// current wait (the robot has been waiting since then without a break), or `None` if no
/// robot waits in it. One entry per snapshot, in order.
pub fn wait_starts(snapshots: &[SnapshotLine]) -> Vec<Option<f64>> {
    let mut since: HashMap<&str, f64> = HashMap::new();
    snapshots
        .iter()
        .map(|s| {
            let mut next: HashMap<&str, f64> = HashMap::new();
            for r in &s.robots {
                if is_waiting(r.status) {
                    let start = since.get(r.id.as_str()).copied().unwrap_or(s.time);
                    next.insert(r.id.as_str(), start);
                }
            }
            let earliest = next.values().copied().reduce(f64::min);
            since = next;
            earliest
        })
        .collect()
}

/// The figures at `now`, for the snapshot shown then: `wait_start` is the earliest start
/// of a current wait in that snapshot (see [`wait_starts`]); `jobs_done` is the number of
/// jobs done up to the recorded snapshot at or before `now`; `chargers_total` is from
/// [`chargers_total`].
pub fn fleet_figures(
    snapshot: &SnapshotLine,
    wait_start: Option<f64>,
    now: f64,
    jobs_done: usize,
    chargers_total: Option<usize>,
) -> FleetFigures {
    let charges: Vec<f64> = snapshot.robots.iter().filter_map(|r| r.charge).collect();
    FleetFigures {
        longest_wait: wait_start.map(|start| (now - start).max(0.0)),
        median_charge: median_charge(&snapshot.robots),
        low: charges.iter().filter(|&&c| c < CHARGE_LOW).count(),
        empty: charges.iter().filter(|&&c| c <= 0.0).count(),
        jobs_done,
        jobs_in_progress: jobs_in_progress(&snapshot.robots),
        chargers_busy: snapshot.robots.iter().filter(|r| r.charging).count(),
        chargers_total,
    }
}
