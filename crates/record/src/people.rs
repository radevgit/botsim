//! People in a recording: a line of its own with everyone who is there, before each
//! snapshot with people in it, and once more, empty, when the last one has gone.
//! A recording without people has no such line.

use serde::{Deserialize, Serialize};

/// The line: who is where at `time`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename = "people")]
pub struct PeopleLine {
    /// Simulated seconds since the start.
    pub time: f64,
    pub people: Vec<PersonRecord>,
}

/// One person.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PersonRecord {
    pub id: String,
    /// The position of the map in the layout line's maps.
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
}

/// The people at `time`, from the lines of a recording in their order: between two
/// lines a person who is in both has moved in a straight line.
pub fn people_at(lines: &[PeopleLine], time: f64) -> Vec<PersonRecord> {
    let after = lines.partition_point(|l| l.time <= time);
    let Some(before) = after.checked_sub(1).map(|i| &lines[i]) else {
        return Vec::new();
    };
    let next = lines.get(after);
    before
        .people
        .iter()
        .map(|p| {
            let mut p = p.clone();
            if let Some(next) = next
                && let Some(q) = next.people.iter().find(|q| q.id == p.id && q.map == p.map)
            {
                let share = (time - before.time) / (next.time - before.time);
                p.x += (q.x - p.x) * share;
                p.y += (q.y - p.y) * share;
            }
            p
        })
        .collect()
}
