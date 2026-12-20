//! Seeded random disturbances (user decision S36: start with speed variation).
//!
//! **Speed variation**: each robot's top speed is lowered by a random share
//! between 0 and `speed_variation` (e.g. 0.05 = up to 5 %), fixed for the whole
//! run. Acceleration and turning speed are not changed. The shares come from
//! their own random stream ("disturbances"), so switching disturbances on or off
//! never changes the jobs of a seed. One number is drawn per robot, in the
//! order the robots are added, so a robot's share does not depend on how many
//! robots follow it.
//!
//! **Random short stops** (S37) and **varying action durations** (S38) are
//! described at [`StopSpec`] and [`crate::actions::DurationNoise`].
//!
//! Breakdowns are scripted in the scenario (`[[breakdown]]`), see `World::add_breakdown`; random ones: not yet.

pub use botsim_model::disturbance::{
    DisturbanceError, StopSpec, check_duration_variation, check_speed_variation,
};

use botsim_model::random::Rng;

/// The stops of one robot. Every robot has its own random stream, so a robot's
/// stops do not depend on how many other robots there are.
#[derive(Debug, Clone)]
pub struct StopGenerator {
    rng: Rng,
    spec: StopSpec,
    p_step: f64,
}

impl StopGenerator {
    /// For robot number `robot` (its index in the world), time step `dt`.
    pub fn new(
        seed: u64,
        robot: usize,
        spec: StopSpec,
        dt: f64,
    ) -> Result<StopGenerator, DisturbanceError> {
        spec.check(dt)?;
        Ok(StopGenerator {
            rng: Rng::stream(seed, &format!("stops-{robot}")),
            spec,
            p_step: spec.per_hour / 3600.0 * dt,
        })
    }

    /// Call once per step while the robot is moving: the length of a new stop in
    /// seconds, or `None`.
    pub fn step(&mut self) -> Option<f64> {
        if self.rng.next_f64() >= self.p_step {
            return None;
        }
        let s = self.spec;
        Some(s.min_seconds + self.rng.next_f64() * (s.max_seconds - s.min_seconds))
    }
}

#[derive(Debug, Clone)]
pub struct Disturbances {
    rng: Rng,
    speed_variation: f64,
}

impl Disturbances {
    pub fn new(seed: u64, speed_variation: f64) -> Result<Disturbances, DisturbanceError> {
        check_speed_variation(speed_variation)?;
        Ok(Disturbances {
            rng: Rng::stream(seed, "disturbances"),
            speed_variation,
        })
    }

    /// The speed factor of the next robot: 1.0 minus a random share of at most
    /// `speed_variation`, so in `(1 - speed_variation, 1]`.
    pub fn next_speed_factor(&mut self) -> f64 {
        1.0 - self.rng.next_f64() * self.speed_variation
    }
}
