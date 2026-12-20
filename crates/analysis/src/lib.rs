//! Reports made from a recording after the run. The file is read once, a snapshot
//! at a time, and every [`Report`] sees each snapshot; at the end each one gives a
//! [`Table`].

mod jobs;
mod status_time;
mod table;
mod wait_places;

use std::io::BufRead;

use botsim_record::{LayoutLine, ReadError, Reader, SnapshotLine};

pub use jobs::{JobsDone, jobs_done_by_snapshot, jobs_in_progress};
pub use status_time::StatusTime;
pub use table::Table;
pub use wait_places::WaitPlaces;

/// One report. To write your own, implement this and give it to [`run`].
pub trait Report {
    /// The world after a step. `seconds` is the simulated time since the snapshot
    /// before, which the report counts this state for; 0 for the first.
    fn snapshot(&mut self, layout: &LayoutLine, snapshot: &SnapshotLine, seconds: f64);

    /// The result, after the last snapshot.
    fn finish(&mut self, layout: &LayoutLine) -> Table;
}

/// What [`run`] gives back.
#[derive(Debug, Clone, PartialEq)]
pub struct Analysis {
    /// One table per report, in the order of the reports.
    pub tables: Vec<Table>,
    /// The longest time between two snapshots, in simulated seconds: what happens
    /// between two snapshots is not recorded.
    pub interval: f64,
    /// The file ends inside a record, as that of a stopped run may: the tables cover
    /// what is before it.
    pub cut: bool,
}

/// Read a recording once and make the reports.
pub fn run<R: BufRead>(input: R, reports: &mut [&mut dyn Report]) -> Result<Analysis, ReadError> {
    let mut reader = Reader::new(input)?;
    let layout = reader.layout().clone();
    let mut before: Option<f64> = None;
    let mut interval = 0.0_f64;
    let cut = loop {
        let (snapshot, cut) = reader.next_or_cut()?;
        let Some(snapshot) = snapshot else {
            break cut;
        };
        // `max` also turns a time that is no number into 0.
        let seconds = before.map_or(0.0, |time| (snapshot.time - time).max(0.0));
        before = Some(snapshot.time);
        interval = interval.max(seconds);
        for report in reports.iter_mut() {
            report.snapshot(&layout, &snapshot, seconds);
        }
    };
    let tables = reports.iter_mut().map(|r| r.finish(&layout)).collect();
    Ok(Analysis {
        tables,
        interval,
        cut,
    })
}
