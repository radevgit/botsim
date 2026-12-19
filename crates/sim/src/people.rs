//! People who walk set routes on a floor. A walk is a line of points; people arrive
//! at its first point at random times (exponential gaps, at the walk's rate per
//! hour), follow the line at the walk's speed, stand at its last point for the
//! walk's standing time, and are gone.
//!
//! Each walk has its own random stream, from the seed and the walk's id, so that
//! adding people changes nothing else that is drawn from the seed.
//!
//! Robots and people do not see each other yet: a person walks through a robot, and
//! no robot stops for a person. Doors and walls do not exist for them.

use crate::jobs::Rng;

/// The most people a walk may bring in an hour (one a second).
pub const MAX_PER_HOUR: f64 = 3600.0;

/// A walk as it is asked for: see [`crate::world::World::add_walk`].
#[derive(Debug, Clone, PartialEq)]
pub struct WalkSpec {
    pub id: String,
    /// The map id (floor) of the layout.
    pub map: String,
    /// The line walked, `(x, y)` in metres: at least two points, no two in a row
    /// the same.
    pub points: Vec<(f64, f64)>,
    /// People who start this walk per hour, on average.
    pub per_hour: f64,
    /// Metres per second.
    pub speed: f64,
    /// Seconds a person stands at the last point before they are gone.
    pub stand: f64,
    /// The size of a person, metres.
    pub diameter: f64,
}

/// A person who is there now.
#[derive(Debug, Clone, PartialEq)]
pub struct PersonStatus {
    /// The walk's id and the number of the person on it, from 1: `"ward-3"`.
    pub id: String,
    /// The position of the map in the layout's maps.
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
}

#[derive(Debug, Clone)]
struct Person {
    number: u64,
    /// Seconds of their walk and their stand that are behind them.
    done: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct Walk {
    id: String,
    map: usize,
    points: Vec<(f64, f64)>,
    /// The length of the line up to each point.
    along: Vec<f64>,
    speed: f64,
    stand: f64,
    radius: f64,
    /// Seconds between two arrivals, on average.
    mean_gap: f64,
    rng: Rng,
    /// Simulated time of the next arrival, seconds.
    next_arrival: f64,
    arrived: u64,
    people: Vec<Person>,
}

impl Walk {
    /// The walk of `spec` on the floor `map`, with its first arrival after `now`
    /// (seconds). `None` if a number of `spec` is wrong.
    pub(crate) fn new(seed: u64, spec: &WalkSpec, map: usize, now: f64) -> Option<Walk> {
        let mut along = vec![0.0];
        for pair in spec.points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let piece = (b.0 - a.0).hypot(b.1 - a.1);
            // (a point that is not finite gives a piece that is not)
            if !(piece.is_finite() && piece > 0.0) {
                return None;
            }
            along.push(along.last().copied().unwrap_or(0.0) + piece);
        }
        let length = along.last().copied().unwrap_or(0.0);
        let good = spec.points.len() >= 2
            && spec.per_hour > 0.0
            && spec.per_hour <= MAX_PER_HOUR
            && spec.speed.is_finite()
            && spec.speed > 0.0
            && (length / spec.speed).is_finite()
            && spec.stand.is_finite()
            && spec.stand >= 0.0
            && spec.diameter.is_finite()
            && spec.diameter > 0.0;
        if !good {
            return None;
        }
        let mut walk = Walk {
            id: spec.id.clone(),
            map,
            points: spec.points.clone(),
            along,
            speed: spec.speed,
            stand: spec.stand,
            radius: spec.diameter / 2.0,
            mean_gap: 3600.0 / spec.per_hour,
            rng: Rng::stream(seed, &format!("people-{}", spec.id)),
            next_arrival: now,
            arrived: 0,
            people: Vec::new(),
        };
        walk.next_arrival += walk.gap();
        Some(walk)
    }

    pub(crate) fn id(&self) -> &str {
        &self.id
    }

    /// Seconds until the arrival after this one.
    fn gap(&mut self) -> f64 {
        // `next_f64` is below 1, so the logarithm is of a number above 0
        -(1.0 - self.rng.next_f64()).ln() * self.mean_gap
    }

    fn length(&self) -> f64 {
        self.along.last().copied().unwrap_or(0.0)
    }

    /// One step of `dt` seconds that ends at `now`.
    pub(crate) fn step(&mut self, now: f64, dt: f64) {
        for p in &mut self.people {
            p.done += dt;
        }
        while self.next_arrival <= now {
            self.arrived += 1;
            self.people.push(Person {
                number: self.arrived,
                done: now - self.next_arrival,
            });
            self.next_arrival += self.gap();
        }
        let whole = self.length() / self.speed + self.stand;
        self.people.retain(|p| p.done < whole);
    }

    /// Where a person is who has walked `distance` metres.
    fn at(&self, distance: f64) -> (f64, f64) {
        let d = distance.clamp(0.0, self.length());
        // the piece that holds `d`: the first whose end is not before it
        let end = self
            .along
            .partition_point(|&a| a < d)
            .clamp(1, self.points.len() - 1);
        let (a, b) = (self.points[end - 1], self.points[end]);
        let share = (d - self.along[end - 1]) / (self.along[end] - self.along[end - 1]);
        (a.0 + (b.0 - a.0) * share, a.1 + (b.1 - a.1) * share)
    }

    /// The people of this walk who are there now.
    pub(crate) fn people(&self) -> impl Iterator<Item = PersonStatus> + '_ {
        self.people.iter().map(|p| {
            let (x, y) = self.at(p.done * self.speed);
            PersonStatus {
                id: format!("{}-{}", self.id, p.number),
                map: self.map,
                x,
                y,
                radius: self.radius,
            }
        })
    }
}
