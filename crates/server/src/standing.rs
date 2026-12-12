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

/// R2: the least time (seconds) between two requests for one robot that waits at a
/// charger bow held by a standing robot. An internal constant, not a setting.
pub const CHARGER_COOLDOWN_SECONDS: f64 = 60.0;

/// R2: the most requests of that kind for one robot in any hour. A constant of its
/// own: it does not share the budget of [`REROUTES_PER_HOUR`]. Not a setting.
pub const CHARGER_REROUTES_PER_HOUR: usize = 10;

/// R4: the least time (seconds) between two module re-route requests for one robot
/// (the release-path re-route of the traffic module). No hourly cap: a route that
/// cannot be placed must get its re-route at once. An internal constant, not a setting.
pub const RELEASE_COOLDOWN_SECONDS: f64 = 60.0;

/// The time of the stall count and the request history, by robot number (the
/// traffic module's number).
#[derive(Debug, Default)]
pub struct Standing {
    /// By robot: the node it reached last, and when it reached it.
    reached: BTreeMap<usize, (usize, f64)>,
    /// By robot: the times of its re-route requests in the last hour.
    asks: BTreeMap<usize, Vec<f64>>,
    /// By robot: the times of its charger-bow requests in the last hour (R2).
    charger_asks: BTreeMap<usize, Vec<f64>>,
    /// By robot: the times of its module re-route requests in the last minute (R4).
    release_asks: BTreeMap<usize, Vec<f64>>,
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
            || self.charger_asks.values().any(|asks| !asks.is_empty())
            || self.release_asks.values().any(|asks| !asks.is_empty())
    }

    /// Feeds the state to a checksum (times as their bits, `f64` is not `Hash`).
    /// The charger and release histories add nothing while they are empty.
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
        for (robot, asks) in &self.charger_asks {
            (robot, 1u8).hash(hasher);
            for t in asks {
                t.to_bits().hash(hasher);
            }
        }
        for (robot, asks) in &self.release_asks {
            (robot, 2u8).hash(hasher);
            for t in asks {
                t.to_bits().hash(hasher);
            }
        }
    }

    /// May the robot be asked for a new route now? If so, the request is counted;
    /// not if it was asked less than [`REROUTE_COOLDOWN_SECONDS`] ago, or
    /// [`REROUTES_PER_HOUR`] times in the last hour.
    pub fn ask(&mut self, robot: usize, now: f64) -> bool {
        count(
            self.asks.entry(robot).or_default(),
            now,
            REROUTE_COOLDOWN_SECONDS,
            REROUTES_PER_HOUR,
        )
    }

    /// R2: the same for a robot that waits at a charger bow held by a standing robot:
    /// its own cooldown ([`CHARGER_COOLDOWN_SECONDS`]) and its own hourly bound
    /// ([`CHARGER_REROUTES_PER_HOUR`]). Requests of the other kind do not count here.
    pub fn ask_charger(&mut self, robot: usize, now: f64) -> bool {
        count(
            self.charger_asks.entry(robot).or_default(),
            now,
            CHARGER_COOLDOWN_SECONDS,
            CHARGER_REROUTES_PER_HOUR,
        )
    }

    /// Takes back the request [`Standing::ask_release`] counted at `now`: what it was made
    /// for did not happen, so the robot may be asked again without the wait. A request of
    /// an earlier time stays counted.
    pub fn give_back_release(&mut self, robot: usize, now: f64) {
        if let Some(asks) = self.release_asks.get_mut(&robot)
            && asks.last() == Some(&now)
        {
            asks.pop();
        }
    }

    /// R4: may the module's own re-route be requested for the robot now? Only the
    /// cooldown of [`RELEASE_COOLDOWN_SECONDS`] applies: no hourly cap, so the first
    /// request always passes. Counted when it is made. Other kinds do not count here.
    pub fn ask_release(&mut self, robot: usize, now: f64) -> bool {
        count(
            self.release_asks.entry(robot).or_default(),
            now,
            RELEASE_COOLDOWN_SECONDS,
            usize::MAX,
        )
    }
}

/// Counts a request at `now` in `asks` (the times of the last hour) unless one was
/// made less than `cooldown` seconds ago or `per_hour` are in the last hour.
fn count(asks: &mut Vec<f64>, now: f64, cooldown: f64, per_hour: usize) -> bool {
    asks.retain(|&t| now - t < 3600.0);
    if asks.last().is_some_and(|&t| now - t < cooldown) {
        return false;
    }
    if asks.len() >= per_hour {
        return false;
    }
    asks.push(now);
    true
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

    #[test]
    fn a_charger_request_waits_a_minute_and_comes_ten_times_an_hour() {
        // R2 (e): its own bound: the cooldown, then 10 in any hour
        let mut s = Standing::default();
        assert!(s.ask_charger(1, 0.0));
        assert!(!s.ask_charger(1, 30.0), "less than a minute after the last");
        assert!(s.ask_charger(1, 60.0));
        let mut granted = 2;
        for k in 3..=10 {
            granted += usize::from(s.ask_charger(1, 60.0 * k as f64));
        }
        assert_eq!(granted, CHARGER_REROUTES_PER_HOUR, "ten in the first hour");
        assert!(!s.ask_charger(1, 3000.0), "the hour is full");
        assert!(
            s.ask_charger(1, 3600.0),
            "the first request is over an hour old"
        );
    }

    #[test]
    fn a_charger_request_does_not_use_the_budget_of_the_other_kind() {
        // R2: fix B's ten an hour and the charger requests are counted apart
        let mut s = Standing::default();
        for k in 0..REROUTES_PER_HOUR {
            assert!(s.ask(1, 100.0 * k as f64));
        }
        assert!(!s.ask(1, 1000.0), "fix B's hour is full");
        assert!(s.ask_charger(1, 1000.0), "the charger budget is its own");
    }

    #[test]
    fn a_robot_that_asked_and_found_no_way_is_not_asked_again_each_cycle() {
        // R2: the request is counted when it is made; cycles within a minute do not
        // make another one (0.05 s cycles, as the run's time step)
        let mut s = Standing::default();
        assert!(s.ask_charger(1, 10.0));
        let again = (1..1200)
            .filter(|&k| s.ask_charger(1, 10.0 + k as f64 * 0.05))
            .count();
        assert_eq!(again, 0, "no request within 60 s of the last");
        assert!(s.ask_charger(1, 70.0), "a minute later it may ask again");
    }

    #[test]
    fn the_charger_history_counts_as_state_only_once_used() {
        // R2: the checksum gets the charger history only when there is one
        let mut s = Standing::default();
        assert!(!s.has_asks());
        assert!(s.ask_charger(1, 0.0));
        assert!(s.has_asks());
    }

    #[test]
    fn a_robot_re_asked_every_tick_gets_one_release_reroute_a_minute() {
        // R4 (a): cycles of 0.05 s for ten minutes; the grants are a minute apart
        let mut s = Standing::default();
        let mut granted = Vec::new();
        let mut t = 0.0;
        while t < 600.0 {
            if s.ask_release(1, t) {
                granted.push(t);
            }
            t += 0.05;
        }
        assert!((10..=11).contains(&granted.len()), "{granted:?}");
        assert!(
            granted.windows(2).all(|w| w[1] - w[0] >= 60.0),
            "{granted:?}"
        );
    }

    #[test]
    fn a_route_that_cannot_be_placed_is_re_routed_at_once() {
        // R4 (b): the first request of a robot passes at once
        let mut s = Standing::default();
        assert!(s.ask_release(1, 5.0));
        assert!(!s.ask_release(1, 30.0), "inside the minute");
    }

    #[test]
    fn after_a_minute_the_robot_may_be_asked_again() {
        // R4 (c)
        let mut s = Standing::default();
        assert!(s.ask_release(1, 0.0));
        assert!(!s.ask_release(1, 59.9));
        assert!(s.ask_release(1, 60.0));
    }

    #[test]
    fn a_request_given_back_at_once_may_be_made_again() {
        let mut s = Standing::default();
        assert!(s.ask_release(1, 0.0));
        s.give_back_release(1, 0.0);
        assert!(s.ask_release(1, 0.05), "given back: no wait");
        // a later time gives back nothing: the request of 0.05 s stays counted
        s.give_back_release(1, 1.0);
        assert!(!s.ask_release(1, 1.0));
        // a robot with no request: nothing to give back
        s.give_back_release(2, 1.0);
        assert!(s.ask_release(2, 1.0));
    }

    #[test]
    fn the_release_requests_are_bounded_over_an_hour_with_no_hourly_cap() {
        // R4 (d): at most one a minute in any hour, and no cap of ten an hour
        let mut s = Standing::default();
        let granted = (0..3600).filter(|&k| s.ask_release(1, k as f64)).count();
        assert_eq!(
            granted, 60,
            "one a minute, and more than the ten of the other kinds"
        );
        assert!(s.ask_release(2, 0.0), "another robot has its own count");
    }

    #[test]
    fn the_release_requests_do_not_use_the_other_budgets() {
        // R4: fix B's and the charger's budgets are counted apart
        let mut s = Standing::default();
        assert!(s.ask_release(1, 0.0));
        assert!(s.ask(1, 0.0), "fix B's first request is not blocked by R4");
        assert!(
            s.ask_charger(1, 0.0),
            "the charger's first request is not blocked"
        );
        assert!(s.has_asks());
    }
}
