//! Things on a floor that are not robots, such as a chair or a standing person: a
//! circle that appears and is removed at set times. A robot's protective field stops
//! for it (with the safety stop on, S54), while the robot drives or turns on the spot.
//! The controller does not know of obstacles.
//!
//! An obstacle that is due appears only when no robot stands on its spot or has it
//! in its protective field, so that no robot meets it closer than it can stop.
//! The field points straight ahead, so on a curve a robot may still run into an
//! obstacle; [`ObstacleReport::contacts`] counts that.

use botsim_model::collision::Body;
use togo::prelude::{Circle, point};

/// An obstacle as it is asked for: see [`crate::world::World::add_obstacle`].
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleSpec {
    pub id: String,
    /// The map id (floor) of the layout.
    pub map: String,
    pub x: f64,
    pub y: f64,
    /// Metres.
    pub diameter: f64,
    /// Seconds from the start of the run at which it is due.
    pub from: f64,
    /// Seconds from the start at which it is removed; `None`: it stays.
    pub until: Option<f64>,
}

/// An obstacle that is there now.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleStatus {
    pub id: String,
    /// The position of the map in the layout's maps.
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
}

/// What the obstacles of a run did to the robots.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ObstacleReport {
    /// Times a robot was stopped by an obstacle (stops of one robot less than 1 s
    /// apart count once).
    pub stops: usize,
    /// Simulated seconds robots braked or stood for an obstacle, all robots added up.
    pub stopped_seconds: f64,
    /// Times a robot's body ran into an obstacle.
    pub contacts: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct Obstacle {
    pub(crate) status: ObstacleStatus,
    pub(crate) from_tick: u64,
    pub(crate) until_tick: Option<u64>,
    pub(crate) present: bool,
}

impl Obstacle {
    pub(crate) fn body(&self) -> Body {
        let s = &self.status;
        Body::Circle(Circle::new(point(s.x, s.y), s.radius))
    }

    /// Is `tick` in the time the obstacle is asked for?
    pub(crate) fn due(&self, tick: u64) -> bool {
        tick >= self.from_tick && self.until_tick.is_none_or(|until| tick < until)
    }
}
