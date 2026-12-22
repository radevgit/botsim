//! The lifts people ride. The crowd knows of a lift only how many it takes and on
//! which floor its door is open; it says where it wants the cabin and when it is
//! done at the open door. Who runs the cabin is not its business.
//!
//! The rules (assumed): with the door open those inside who are there for that
//! floor get out first, then those waiting get in, the longest waiting first, up
//! to the lift's places, one each [`STEP_IN`].

use std::collections::HashMap;

use crate::Floor;
use crate::walk::{Rider, Stage, Walk};

/// Seconds between two who get out or in.
const STEP_IN: f64 = 1.0;
/// A door that has been open for this long, and twice the time all places take to
/// get in, is not held for more to get in.
const HOLD: f64 = 10.0;

/// What the people want of a lift after a step.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LiftWants {
    /// The floor (the position of its map) the cabin should go to.
    pub call: Option<usize>,
    /// Nobody gets out or in any more: the open door can close.
    pub release: bool,
}

/// What a lift did for the people so far.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LiftTally {
    /// People who got out at the floor they went to.
    pub rides: u64,
    /// People who were let in, with the seconds they had waited (from coming
    /// near the lift to being let in), added up and the longest.
    pub boarded: u64,
    pub waited_seconds: f64,
    pub longest_wait_seconds: f64,
    /// Times a door closed on a floor with somebody still waiting there (the
    /// cabin was full, or the hold ran out).
    pub left_behind: u64,
}

#[derive(Debug, Clone)]
pub(crate) struct Cabin {
    places: u32,
    /// The floor whose door is open.
    pub(crate) open: Option<usize>,
    /// Since when it has been, seconds.
    since: Option<f64>,
    /// When the next one can get out or in, seconds.
    next: f64,
    pub(crate) wants: LiftWants,
    pub(crate) tally: LiftTally,
    /// Somebody was left waiting at this opening of the door, and counted.
    left_counted: bool,
}

impl Cabin {
    pub(crate) fn new(places: u32) -> Cabin {
        Cabin {
            places,
            open: None,
            since: None,
            next: 0.0,
            wants: LiftWants::default(),
            tally: LiftTally::default(),
            left_counted: false,
        }
    }

    /// Let one out or in, if it is time, and note what is wanted of the lift,
    /// which is the `lift`th of the crowd.
    pub(crate) fn serve(
        &mut self,
        lift: usize,
        now: f64,
        walks: &mut [Walk],
        floors: &mut HashMap<usize, Floor>,
    ) {
        let mut riders: Vec<(usize, Rider)> = walks
            .iter()
            .enumerate()
            .filter(|(_, w)| w.lift() == Some(lift))
            .flat_map(|(k, w)| w.riders().map(move |r| (k, r)))
            .collect();
        // the longest waiting first (equal ones in the order of the walks)
        riders.sort_by(|a, b| a.1.since.total_cmp(&b.1.since));
        let first = |stage: Stage, map: Option<usize>| {
            riders
                .iter()
                .find(|(_, r)| r.stage == stage && map.is_none_or(|m| r.map == m))
                .copied()
        };
        // to where those inside go, else to the one who has waited the longest
        let next_floor = first(Stage::Inside, None).or_else(|| first(Stage::Waiting, None));
        self.wants = LiftWants {
            call: next_floor.map(|(_, r)| r.map),
            release: false,
        };
        let Some(here) = self.open else {
            self.since = None;
            self.left_counted = false;
            return;
        };
        let since = *self.since.get_or_insert(now);
        // (one on the way in has their place already)
        let taken = riders
            .iter()
            .filter(|(_, r)| matches!(r.stage, Stage::Inside | Stage::Entering))
            .count();
        let room = taken < self.places as usize;
        let out = first(Stage::Inside, Some(here));
        let waiting = first(Stage::Waiting, Some(here)).filter(|_| room);
        if now >= self.next {
            if let Some((k, r)) = out {
                walks[k].go_out(r.index);
                self.tally.rides += 1;
                self.next = now + STEP_IN;
                return;
            }
            if let Some((k, r)) = waiting {
                walks[k].go_in(r.index, floors.entry(here).or_default());
                let waited = now - r.since;
                self.tally.boarded += 1;
                self.tally.waited_seconds += waited;
                self.tally.longest_wait_seconds = self.tally.longest_wait_seconds.max(waited);
                self.next = now + STEP_IN;
                return;
            }
        }
        let held = now - since < HOLD + 2.0 * f64::from(self.places) * STEP_IN;
        let more = waiting.is_some() || first(Stage::Entering, Some(here)).is_some();
        // (one who has no room yet to step out keeps the door open for good)
        self.wants.release =
            out.is_none() && first(Stage::Leaving, Some(here)).is_none() && !(held && more);
        if self.wants.release && !self.left_counted && first(Stage::Waiting, Some(here)).is_some() {
            self.tally.left_behind += 1;
            self.left_counted = true;
        }
    }
}
