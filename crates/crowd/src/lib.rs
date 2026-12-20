//! People who walk set routes on the floors of a site, among robots. See
//! [`WalkSpec`] for what a walk is and how people behave.
//!
//! The crate knows the robots only as [`RobotSeen`]: what a person sees of one.
//! [`Crowd`] holds the walks and, after each step, the people of each floor with
//! an index over them, so that "who is in this area" does not look at everyone.

mod index;
mod walk;

use std::collections::HashMap;

use botsim_model::collision::{Body, overlap};
use togo::prelude::{Circle, point};

use crate::index::Grid;
pub use crate::walk::{MAX_PER_HOUR, PeopleReport, PersonStatus, RobotSeen, WalkSpec};
use crate::walk::{Robots, Waited, Walk};

/// Why a walk is not taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WalkError {
    /// A wrong number or line.
    Bad,
    /// There is a walk with this id already.
    Duplicate,
}

/// A person who is on a floor.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Placed {
    /// The position of their walk among the walks, and their number on it.
    walk: usize,
    number: u64,
    x: f64,
    y: f64,
    radius: f64,
}

impl Placed {
    fn body(&self) -> Body {
        Body::Circle(Circle::new(point(self.x, self.y), self.radius))
    }
}

/// The people of one floor, in the order of the walks and of their arrival.
#[derive(Debug, Clone, Default)]
struct Floor {
    people: Vec<Placed>,
    grid: Grid,
    /// The largest radius among them.
    largest: f64,
}

impl Floor {
    fn found(&self, area: index::Area) -> impl Iterator<Item = &Placed> {
        self.grid
            .find(area)
            .into_iter()
            .filter_map(|k| self.people.get(k as usize))
    }
}

/// The walks of a site and their people.
#[derive(Debug, Clone, Default)]
pub struct Crowd {
    walks: Vec<Walk>,
    /// By the position of the floor's map.
    floors: HashMap<usize, Floor>,
    waited: Waited,
}

impl Crowd {
    /// Is there no walk?
    pub fn is_empty(&self) -> bool {
        self.walks.is_empty()
    }

    /// Is there a walk with this id?
    pub fn has_walk(&self, id: &str) -> bool {
        self.walks.iter().any(|w| w.id() == id)
    }

    /// Add the walk of `spec` on the floor `map`, with its first arrival after
    /// `now` (seconds). `seed` fixes its random values.
    pub fn add_walk(
        &mut self,
        seed: u64,
        spec: &WalkSpec,
        map: usize,
        now: f64,
    ) -> Result<(), WalkError> {
        if self.has_walk(&spec.id) {
            return Err(WalkError::Duplicate);
        }
        let walk = Walk::new(seed, spec, map, now).ok_or(WalkError::Bad)?;
        self.walks.push(walk);
        Ok(())
    }

    /// One step of `dt` seconds that ends at `now`, with the robots on the floors
    /// as they are now.
    pub fn step(&mut self, now: f64, dt: f64, robots: &[RobotSeen]) {
        let grids = robot_grids(robots);
        let none = Grid::default();
        for walk in &mut self.walks {
            let on_floor = Robots {
                list: robots,
                grid: grids.get(&walk.map()).unwrap_or(&none),
            };
            walk.step(now, dt, on_floor, &mut self.waited);
        }
        self.place();
    }

    /// Note where everyone is, floor by floor.
    fn place(&mut self) {
        for floor in self.floors.values_mut() {
            *floor = Floor::default();
        }
        for (k, walk) in self.walks.iter().enumerate() {
            let floor = self.floors.entry(walk.map()).or_default();
            for (number, x, y, radius) in walk.places() {
                if let Ok(i) = u32::try_from(floor.people.len()) {
                    let person = Placed {
                        walk: k,
                        number,
                        x,
                        y,
                        radius,
                    };
                    floor.grid.insert(i, person.body().bounds());
                    floor.people.push(person);
                    floor.largest = floor.largest.max(radius);
                }
            }
        }
    }

    /// Does anyone on the floor `map` overlap `area`?
    pub fn any_in(&self, map: usize, area: &Body) -> bool {
        self.floors.get(&map).is_some_and(|floor| {
            floor.grid.any(area.bounds(), |k| {
                floor
                    .people
                    .get(k as usize)
                    .is_some_and(|p| overlap(area, &p.body()))
            })
        })
    }

    /// The people on the floor `map` who overlap `body`, each as the position of
    /// their walk and their number on it.
    pub fn touching(&self, map: usize, body: &Body) -> Vec<(usize, u64)> {
        let Some(floor) = self.floors.get(&map) else {
            return Vec::new();
        };
        floor
            .found(body.bounds())
            .filter(|p| overlap(&p.body(), body))
            .map(|p| (p.walk, p.number))
            .collect()
    }

    /// The circles `(x, y, radius)` of the people on the floor `map` who may be
    /// within `reach` of `(x, y)`, everyone who is among them, in the order of
    /// the walks and of their arrival.
    pub fn around(&self, map: usize, x: f64, y: f64, reach: f64) -> Vec<(f64, f64, f64)> {
        let Some(floor) = self.floors.get(&map) else {
            return Vec::new();
        };
        floor
            .found((x - reach, y - reach, x + reach, y + reach))
            .map(|p| (p.x, p.y, p.radius))
            .collect()
    }

    /// Is there a person on the floor `map` with exactly this circle?
    pub fn is_at(&self, map: usize, x: f64, y: f64, radius: f64) -> bool {
        self.floors.get(&map).is_some_and(|floor| {
            floor.grid.any((x, y, x, y), |k| {
                floor
                    .people
                    .get(k as usize)
                    .is_some_and(|p| (p.x, p.y, p.radius) == (x, y, radius))
            })
        })
    }

    /// The largest radius of the people on the floor `map`; 0 if there are none.
    pub fn largest_radius(&self, map: usize) -> f64 {
        self.floors.get(&map).map_or(0.0, |floor| floor.largest)
    }

    /// The people who are on a floor, in the order of the walks and of their
    /// arrival.
    pub fn people(&self) -> impl Iterator<Item = PersonStatus> + '_ {
        self.walks.iter().flat_map(Walk::people)
    }

    /// Simulated steps people waited for robots, all people added up, and the
    /// most one person waited without a break.
    pub fn waited_ticks(&self) -> (u64, u64) {
        (self.waited.ticks, self.waited.longest)
    }
}

/// An index of the robots of each floor: each by its body and its field.
fn robot_grids(robots: &[RobotSeen]) -> HashMap<usize, Grid> {
    let mut grids: HashMap<usize, Grid> = HashMap::new();
    for (i, r) in robots.iter().enumerate() {
        if let Ok(i) = u32::try_from(i) {
            grids.entry(r.map).or_default().insert(i, r.area());
        }
    }
    grids
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_model::random::Rng;
    use togo::prelude::OrientedRect;

    /// Robots at random places, standing or with a field ahead.
    fn robots(rng: &mut Rng) -> Vec<RobotSeen> {
        (0..40)
            .map(|_| {
                let (x, y) = (rng.next_f64() * 40.0, rng.next_f64() * 20.0);
                let turn = rng.next_f64() * std::f64::consts::TAU;
                let ahead = point(turn.cos(), turn.sin());
                let moving = rng.below(3) == 0;
                let body = |d: f64, half: f64| {
                    let c = point(x + d * ahead.x, y + d * ahead.y);
                    Body::Rect(OrientedRect::new(c, ahead, half, 0.3))
                };
                RobotSeen {
                    map: rng.below(2),
                    x,
                    y,
                    body: body(0.0, 0.5),
                    moving,
                    field: moving.then(|| body(1.0, 1.0)),
                }
            })
            .collect()
    }

    fn crowd() -> Crowd {
        let mut crowd = Crowd::default();
        for k in 0..8 {
            let y = 2.0 * f64::from(k);
            let spec = WalkSpec {
                id: format!("w{k}"),
                map: "L".into(),
                points: vec![(0.0, y), (20.0, 20.0 - y), (40.0, y)],
                per_hour: 2000.0,
                speed: 1.2,
                stand: 5.0,
                diameter: 0.5,
                width: 2.5,
            };
            crowd.add_walk(7, &spec, k as usize % 2, 0.0).unwrap();
        }
        crowd
    }

    /// People among robots that change now and then walk the same way whether the
    /// index is asked or all robots are, and the questions about people give what
    /// a look at everyone gives.
    #[test]
    fn the_index_changes_nothing() {
        let (mut by_index, mut by_all) = (crowd(), crowd());
        let mut rng = Rng::new(3);
        let mut list = robots(&mut rng);
        for step in 1..3000 {
            if step % 200 == 0 {
                list = robots(&mut rng);
            }
            let now = f64::from(step) * 0.05;
            by_index.step(now, 0.05, &list);
            let mut grids = robot_grids(&list);
            for walk in &mut by_all.walks {
                let grid = grids.entry(walk.map()).or_default();
                grid.everything = true;
                walk.step(now, 0.05, Robots { list: &list, grid }, &mut by_all.waited);
            }
            by_all.place();
            let people: Vec<_> = by_index.people().collect();
            assert_eq!(people, by_all.people().collect::<Vec<_>>(), "step {step}");
            if step % 100 == 0 {
                let area = list[0].body;
                let map = list[0].map;
                let in_area: Vec<_> = people
                    .iter()
                    .filter(|p| p.map == map)
                    .filter(|p| {
                        let c = Circle::new(point(p.x, p.y), p.radius);
                        overlap(&Body::Circle(c), &area)
                    })
                    .collect();
                assert_eq!(by_index.touching(map, &area).len(), in_area.len());
                assert_eq!(by_index.any_in(map, &area), !in_area.is_empty());
                let near = by_index.around(map, 20.0, 10.0, 6.0);
                for p in people.iter().filter(|p| p.map == map) {
                    assert!(by_index.is_at(map, p.x, p.y, p.radius));
                    if (p.x - 20.0).hypot(p.y - 10.0) <= 6.0 {
                        assert!(near.contains(&(p.x, p.y, p.radius)));
                    }
                }
            }
        }
        assert!(by_index.people().count() > 50);
        assert_eq!(by_index.waited_ticks(), by_all.waited_ticks());
    }
}
