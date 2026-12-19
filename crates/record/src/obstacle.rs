//! Obstacles in a recording: a line of its own when one appears or is removed, before
//! the first snapshot in which that shows.

use serde::{Deserialize, Serialize};

/// The line: an obstacle appears (`present`) or is removed at `time`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename = "obstacle")]
pub struct ObstacleLine {
    pub id: String,
    /// The position of the map in the layout line's maps.
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
    /// Simulated seconds since the start.
    pub time: f64,
    pub present: bool,
}

/// An obstacle of a recording and the time it was there.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleRecord {
    pub id: String,
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
    pub from: f64,
    /// `None`: still there where the recording ends.
    pub until: Option<f64>,
}

impl ObstacleRecord {
    /// Was it there at `time`?
    pub fn is_there_at(&self, time: f64) -> bool {
        time >= self.from && self.until.is_none_or(|until| time < until)
    }

    /// Take `line` into the list of a recording's obstacles.
    pub(crate) fn take(list: &mut Vec<ObstacleRecord>, line: ObstacleLine) {
        if line.present {
            list.push(ObstacleRecord {
                id: line.id,
                map: line.map,
                x: line.x,
                y: line.y,
                radius: line.radius,
                from: line.time,
                until: None,
            });
        } else if let Some(o) = list
            .iter_mut()
            .find(|o| o.id == line.id && o.until.is_none())
        {
            o.until = Some(line.time);
        }
    }
}
