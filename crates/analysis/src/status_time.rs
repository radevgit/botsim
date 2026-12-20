//! The time each robot spends in each status.

use std::collections::BTreeMap;

use botsim_record::{LayoutLine, SnapshotLine, StatusRecord};

use crate::{Report, Table};

/// The columns, in this order.
const STATUSES: [StatusRecord; 12] = [
    StatusRecord::Idle,
    StatusRecord::Charging,
    StatusRecord::Driving,
    StatusRecord::Turning,
    StatusRecord::Acting,
    StatusRecord::WaitingForRelease,
    StatusRecord::WaitingForZone,
    StatusRecord::WaitingForLift,
    StatusRecord::RidingLift,
    StatusRecord::Held,
    StatusRecord::Obstructed,
    StatusRecord::Broken,
];

/// One row per robot, one column per status, in seconds.
#[derive(Debug, Default)]
pub struct StatusTime {
    robots: BTreeMap<String, [f64; STATUSES.len()]>,
}

impl Report for StatusTime {
    fn snapshot(&mut self, _: &LayoutLine, snapshot: &SnapshotLine, seconds: f64) {
        for robot in &snapshot.robots {
            let Some(column) = STATUSES.iter().position(|&s| s == robot.status) else {
                continue;
            };
            if !self.robots.contains_key(&robot.id) {
                self.robots.insert(robot.id.clone(), [0.0; STATUSES.len()]);
            }
            if let Some(times) = self.robots.get_mut(&robot.id) {
                times[column] += seconds;
            }
        }
    }

    fn finish(&mut self, _: &LayoutLine) -> Table {
        let columns = std::iter::once("robot".to_string())
            .chain(STATUSES.iter().map(|s| format!("{s:?}")))
            .collect();
        let rows = self
            .robots
            .iter()
            .map(|(id, times)| {
                std::iter::once(id.clone())
                    .chain(times.iter().map(|t| format!("{t:.1}")))
                    .collect()
            })
            .collect();
        Table {
            title: "Seconds in each status, per robot".to_string(),
            columns,
            rows,
        }
    }
}
