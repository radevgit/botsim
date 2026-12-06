//! The fleet figures in the side panel: the median charge, the robots below the charge
//! limit, the jobs done and in progress, and the chargers in use. Only what the recording
//! holds is used. The chargers in total come from the LIF file next to the recording (see
//! `read_station_kinds`).

use std::collections::HashMap;

use botsim_export::{jobs_in_progress, median_charge};
use botsim_record::SnapshotLine;

/// The charge below which a robot counts as low: the dispatcher's default `charge_low`
/// (25 %). The recording does not hold the scenario's value, so this is fixed here.
pub const CHARGE_LOW: f64 = 25.0;

/// The figures of the fleet at one moment. `None` where the recording has no robot to
/// count (no robot with a charge, no charger in the LIF file).
#[derive(Debug, Clone, PartialEq)]
pub struct FleetFigures {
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
    /// The five lines of the stats block, each as a label and a value, the jobs first: the
    /// jobs done, the jobs in progress, the median charge, the robots below the charge limit
    /// with those at 0 % in brackets, and the chargers busy (of the total when the layout has
    /// one). A dash where there is nothing to count.
    pub fn lines(&self) -> [(String, String); 5] {
        [
            ("jobs done".to_string(), self.jobs_done.to_string()),
            (
                "jobs in progress".to_string(),
                self.jobs_in_progress.to_string(),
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

/// The figures at the snapshot shown: `jobs_done` is the number of jobs done up to the
/// recorded snapshot at or before the time shown; `chargers_total` is from
/// [`chargers_total`].
pub fn fleet_figures(
    snapshot: &SnapshotLine,
    jobs_done: usize,
    chargers_total: Option<usize>,
) -> FleetFigures {
    let charges: Vec<f64> = snapshot.robots.iter().filter_map(|r| r.charge).collect();
    FleetFigures {
        median_charge: median_charge(&snapshot.robots),
        low: charges.iter().filter(|&&c| c < CHARGE_LOW).count(),
        empty: charges.iter().filter(|&&c| c <= 0.0).count(),
        jobs_done,
        jobs_in_progress: jobs_in_progress(&snapshot.robots),
        chargers_busy: snapshot.robots.iter().filter(|r| r.charging).count(),
        chargers_total,
    }
}
