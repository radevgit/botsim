//! R1, fix B: when a robot waits behind a robot that stands still, it is asked for a
//! new route that keeps clear of the standing robot's node. This module keeps the
//! time the controller knows of: how long each robot has stood on its node, and how
//! often each robot has been asked, so that the re-routes cannot become a storm.

use std::collections::BTreeMap;
use std::hash::{Hash, Hasher};

/// A robot that has not reached a new node for this long (seconds of simulated time)
/// stands still. A robot waits behind a standing robot only if both stand this long.
pub const STANDING_SECONDS: f64 = 60.0;

/// The least time (seconds) between two re-route requests for one robot.
pub const REROUTE_COOLDOWN_SECONDS: f64 = 60.0;

/// The most re-route requests for one robot in any hour (seconds 3600).
pub const REROUTES_PER_HOUR: usize = 10;

/// The time of the stall count and the request history, by robot number (the
/// traffic module's number).
#[derive(Debug, Default)]
pub struct Standing {
    /// By robot: the node it reached last, and when it reached it.
    reached: BTreeMap<usize, (usize, f64)>,
    /// By robot: the times of its re-route requests in the last hour.
    asks: BTreeMap<usize, Vec<f64>>,
}

impl Standing {
    /// The robot reports that it has reached `node` at time `now`. Only a new node
    /// restarts its stall.
    pub fn report(&mut self, robot: usize, node: usize, now: f64) {
        match self.reached.get(&robot) {
            Some(&(last, _)) if last == node => {}
            _ => {
                self.reached.insert(robot, (node, now));
            }
        }
    }

    /// Seconds since the robot reached its node; 0 for a robot never reported.
    pub fn stood_for(&self, robot: usize, now: f64) -> f64 {
        self.reached
            .get(&robot)
            .map_or(0.0, |&(_, since)| (now - since).max(0.0))
    }

    /// The robot has stood still for [`STANDING_SECONDS`].
    pub fn is_standing(&self, robot: usize, now: f64) -> bool {
        self.stood_for(robot, now) >= STANDING_SECONDS
    }

    /// Has any robot been asked for a new route so far?
    pub fn has_asks(&self) -> bool {
        self.asks.values().any(|asks| !asks.is_empty())
    }

    /// Feeds the state to a checksum (times as their bits, `f64` is not `Hash`).
    pub fn hash_into<H: Hasher>(&self, hasher: &mut H) {
        for (robot, (node, since)) in &self.reached {
            (robot, node, since.to_bits()).hash(hasher);
        }
        for (robot, asks) in &self.asks {
            robot.hash(hasher);
            for t in asks {
                t.to_bits().hash(hasher);
            }
        }
    }

    /// May the robot be asked for a new route now? If so, the request is counted;
    /// not if it was asked less than [`REROUTE_COOLDOWN_SECONDS`] ago, or
    /// [`REROUTES_PER_HOUR`] times in the last hour.
    pub fn ask(&mut self, robot: usize, now: f64) -> bool {
        let asks = self.asks.entry(robot).or_default();
        asks.retain(|&t| now - t < 3600.0);
        if asks
            .last()
            .is_some_and(|&t| now - t < REROUTE_COOLDOWN_SECONDS)
        {
            return false;
        }
        if asks.len() >= REROUTES_PER_HOUR {
            return false;
        }
        asks.push(now);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_robot_that_waits_briefly_is_not_standing() {
        // (f): a robot that reached its node 30 s ago is not standing; nor is one never seen
        let mut s = Standing::default();
        s.report(1, 7, 100.0);
        assert!(!s.is_standing(1, 130.0));
        assert!(!s.is_standing(2, 1000.0));
        assert!(s.is_standing(1, 160.0), "60 s on the same node");
    }

    #[test]
    fn a_new_node_restarts_the_stall() {
        let mut s = Standing::default();
        s.report(1, 7, 100.0);
        s.report(1, 7, 150.0);
        assert!(
            s.is_standing(1, 160.0),
            "same node reported again: the stall goes on"
        );
        s.report(1, 8, 170.0);
        assert!(
            !s.is_standing(1, 180.0),
            "a new node: the stall starts again"
        );
    }

    #[test]
    fn requests_are_spaced_and_capped_per_hour() {
        // (e): one request per cooldown, and at most REROUTES_PER_HOUR in an hour
        let mut s = Standing::default();
        assert!(s.ask(1, 0.0));
        assert!(!s.ask(1, 30.0), "inside the cooldown");
        assert!(s.ask(1, 60.0));
        let mut t = 120.0;
        for _ in 2..REROUTES_PER_HOUR {
            assert!(s.ask(1, t));
            t += 60.0;
        }
        // REROUTES_PER_HOUR requests so far, all within the hour
        assert!(!s.ask(1, t), "the cap for the hour is reached");
        assert!(
            s.ask(1, 3600.0 + 1.0),
            "the first one is older than an hour"
        );
        // another robot has its own count
        assert!(s.ask(2, t));
    }

    #[test]
    fn the_count_is_bounded_over_a_long_stall() {
        // a robot that stands for 24 h is asked at most REROUTES_PER_HOUR times an hour
        let mut s = Standing::default();
        let mut asked = 0;
        let mut now = 0.0;
        while now < 24.0 * 3600.0 {
            if s.ask(1, now) {
                asked += 1;
            }
            now += 1.0;
        }
        assert!(asked <= 24 * REROUTES_PER_HOUR, "{asked}");
        assert!(asked >= 24, "still asked every hour: {asked}");
    }
}
