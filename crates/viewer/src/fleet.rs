//! The fleet figures in the side panel: the longest current wait, the average charge, and
//! the robots below the charge limit. Only what the recording holds is used; a wait's start
//! is the first snapshot at which the robot has the waiting status, as the recording has no
//! time for it.

use std::collections::HashMap;

use botsim_export::digital_text;
use botsim_record::{SnapshotLine, StatusRecord};

/// The charge below which a robot counts as low: the dispatcher's default `charge_low`
/// (25 %). The recording does not hold the scenario's value, so this is fixed here.
pub const CHARGE_LOW: f64 = 25.0;

/// The figures of the fleet at one moment. `None` where the recording has no robot to
/// count (no waiting robot, no robot with a charge).
#[derive(Debug, Clone, PartialEq)]
pub struct FleetFigures {
    /// Seconds the longest current wait has lasted.
    pub longest_wait: Option<f64>,
    /// Mean charge of the robots that report one, in percent.
    pub average_charge: Option<f64>,
    /// Robots that report a charge below [`CHARGE_LOW`].
    pub low: usize,
    /// Of those, the robots at 0 %.
    pub empty: usize,
}

/// A dash for a figure the recording does not give.
fn dash() -> String {
    "–".to_string()
}

impl FleetFigures {
    /// The three lines of the stats block, each as a label and a value: the longest
    /// current wait (hh:mm:ss), the average charge, and the robots below the charge limit
    /// with those at 0 % in brackets. A dash where there is nothing to count.
    pub fn lines(&self) -> [(String, String); 3] {
        [
            (
                "longest wait".to_string(),
                self.longest_wait.map_or_else(dash, digital_text),
            ),
            (
                "average charge".to_string(),
                self.average_charge
                    .map_or_else(dash, |c| format!("{c:.0} %")),
            ),
            (
                format!("below {CHARGE_LOW:.0} %"),
                if self.average_charge.is_some() {
                    format!("{} ({} empty)", self.low, self.empty)
                } else {
                    dash()
                },
            ),
        ]
    }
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
/// of a current wait in that snapshot (see [`wait_starts`]).
pub fn fleet_figures(snapshot: &SnapshotLine, wait_start: Option<f64>, now: f64) -> FleetFigures {
    let charges: Vec<f64> = snapshot.robots.iter().filter_map(|r| r.charge).collect();
    let average_charge = if charges.is_empty() {
        None
    } else {
        Some(charges.iter().sum::<f64>() / charges.len() as f64)
    };
    FleetFigures {
        longest_wait: wait_start.map(|start| (now - start).max(0.0)),
        average_charge,
        low: charges.iter().filter(|&&c| c < CHARGE_LOW).count(),
        empty: charges.iter().filter(|&&c| c <= 0.0).count(),
    }
}
