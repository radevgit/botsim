//! The settings of the seeded random disturbances of a run, and which values can
//! be used. What they do is in the simulator.

use std::fmt;

/// A disturbance setting that cannot be used.
#[derive(Debug, Clone, PartialEq)]
pub enum DisturbanceError {
    /// The speed variation must be a finite number from 0 up to (not including) 1.
    BadSpeedVariation(f64),
    /// `stops_per_hour` must be a finite number >= 0, and small enough for one
    /// stop per step at most.
    BadStopRate(f64),
    /// The stop duration range must be finite with 0 <= min <= max.
    BadStopDuration { min: f64, max: f64 },
    /// The action duration variation must be a finite number >= 0.
    BadDurationVariation(f64),
}

impl fmt::Display for DisturbanceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DisturbanceError::BadSpeedVariation(v) => write!(
                f,
                "speed_variation must be a number from 0 up to (not including) 1, got {v}"
            ),
            DisturbanceError::BadStopRate(r) => write!(
                f,
                "stops_per_hour must be a number >= 0 and at most one stop per time step, got {r}"
            ),
            DisturbanceError::BadDurationVariation(v) => write!(
                f,
                "action_variation must be a finite number >= 0 (0.2 = up to 20 % longer), got {v}"
            ),
            DisturbanceError::BadStopDuration { min, max } => write!(
                f,
                "stop_seconds_min and stop_seconds_max must satisfy 0 <= min <= max, got {min} and {max}"
            ),
        }
    }
}

impl std::error::Error for DisturbanceError {}

/// Check the speed variation (S36): from 0 up to (not including) 1.
pub fn check_speed_variation(variation: f64) -> Result<(), DisturbanceError> {
    if variation.is_finite() && (0.0..1.0).contains(&variation) {
        Ok(())
    } else {
        Err(DisturbanceError::BadSpeedVariation(variation))
    }
}

/// Check the action duration variation (S38): finite and not negative.
pub fn check_duration_variation(variation: f64) -> Result<(), DisturbanceError> {
    if variation.is_finite() && variation >= 0.0 {
        Ok(())
    } else {
        Err(DisturbanceError::BadDurationVariation(variation))
    }
}

/// Random short stops (S37): a robot that is driving or turning is stopped for a
/// random time, as if something stood in its way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopSpec {
    /// Average number of stops per hour **of driving or turning** (a robot that
    /// stands still cannot be stopped).
    pub per_hour: f64,
    pub min_seconds: f64,
    pub max_seconds: f64,
}

impl StopSpec {
    /// Check the numbers for time step `dt`.
    pub fn check(&self, dt: f64) -> Result<(), DisturbanceError> {
        if !(self.per_hour.is_finite()
            && self.per_hour >= 0.0
            && self.per_hour / 3600.0 * dt <= 1.0)
        {
            return Err(DisturbanceError::BadStopRate(self.per_hour));
        }
        let ok = self.min_seconds.is_finite()
            && self.max_seconds.is_finite()
            && 0.0 <= self.min_seconds
            && self.min_seconds <= self.max_seconds;
        if !ok {
            return Err(DisturbanceError::BadStopDuration {
                min: self.min_seconds,
                max: self.max_seconds,
            });
        }
        Ok(())
    }
}
