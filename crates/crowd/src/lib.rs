//! People who walk set routes on the floors of a site, among robots. See
//! [`WalkSpec`] for what a walk is and how people behave.
//!
//! The crate knows the robots only as [`RobotSeen`]: what a person sees of one.
//! [`Crowd`] holds the walks and, after each step, the people of each floor with
//! an index over them, so that "who is in this area" does not look at everyone.

mod cabin;
mod index;
mod route;
mod walk;
mod walls;

use std::collections::HashMap;
use std::sync::Arc;

use botsim_model::collision::{Body, overlap};
use botsim_model::safety::Field;
use togo::prelude::{Circle, point};

use crate::cabin::Cabin;
pub use crate::cabin::{LiftTally, LiftWants};
use crate::index::Grid;
pub use crate::walk::{MAX_PER_HOUR, PeopleReport, PersonStatus, RobotSeen, WalkSpec};
use crate::walk::{Site, Stage, WAY_LENGTH, Waited, Walk, is_route};
use crate::walls::Walls;

/// Why a walk is not taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WalkError {
    /// A wrong number or line.
    Bad,
    /// There is a walk with this id already.
    Duplicate,
    /// A piece of its line goes through a wall and there is no way round.
    NoWay,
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
    /// They walk through people until they are clear of them.
    squeezing: bool,
    /// They stand at the end of a walk that is no visit: people walk through
    /// them, robots do not.
    standing: bool,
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
    /// The chairs and standing places somebody has. Kept from step to step.
    taken: Vec<(f64, f64)>,
    /// Kept too.
    walls: Arc<Walls>,
    /// The pieces of the ways to and from lift doors, which nobody waits on.
    /// Kept too.
    ways: Vec<((f64, f64), (f64, f64))>,
}

impl Floor {
    fn found(&self, area: index::Area) -> impl Iterator<Item = &Placed> {
        self.grid
            .find(area)
            .into_iter()
            .filter_map(|k| self.people.get(k as usize))
    }

    /// Put a person on the floor; their place in `people`.
    fn add(&mut self, person: Placed) -> usize {
        let slot = self.people.len();
        if let Ok(i) = u32::try_from(slot) {
            self.grid.insert(i, person.body().bounds());
            self.largest = self.largest.max(person.radius);
            self.people.push(person);
        }
        slot
    }

    /// The person at `slot` is at `(x, y)` now, and walks through people or not.
    fn move_to(&mut self, slot: usize, (x, y): (f64, f64), squeezing: bool) {
        let (Ok(i), Some(person)) = (u32::try_from(slot), self.people.get_mut(slot)) else {
            return;
        };
        let from = person.body().bounds();
        (person.x, person.y, person.squeezing) = (x, y, squeezing);
        let to = person.body().bounds();
        self.grid.moved(i, from, to);
    }

    /// The person at `slot` stands for good: other people no longer see them.
    fn stands(&mut self, slot: usize) {
        if let Some(person) = self.people.get_mut(slot) {
            person.standing = true;
        }
    }

    /// The square of `reach` around a point.
    fn square((x, y): (f64, f64), reach: f64) -> index::Area {
        (x - reach, y - reach, x + reach, y + reach)
    }

    /// Is `is` true for a person, other than the one at `me` and those standing
    /// for good, who may be within `reach` of `at`?
    fn any_near(
        &self,
        at: (f64, f64),
        reach: f64,
        me: usize,
        is: impl Fn(&Placed) -> bool,
    ) -> bool {
        self.grid.any(Floor::square(at, reach), |k| {
            let k = k as usize;
            k != me && self.people.get(k).is_some_and(|p| !p.standing && is(p))
        })
    }

    /// The people, other than the one at `me` and those standing for good, who
    /// may be within `reach` of `at`, in the order of their places.
    fn near(&self, at: (f64, f64), reach: f64, me: usize) -> impl Iterator<Item = &Placed> {
        self.grid
            .find(Floor::square(at, reach))
            .into_iter()
            .map(|k| k as usize)
            .filter(move |&k| k != me)
            .filter_map(|k| self.people.get(k))
            .filter(|p| !p.standing)
    }
}

/// The walks of a site and their people.
#[derive(Debug, Clone, Default)]
pub struct Crowd {
    walks: Vec<Walk>,
    /// By the position of the floor's map.
    floors: HashMap<usize, Floor>,
    waited: Waited,
    /// The lifts people ride.
    cabins: Vec<Cabin>,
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
    /// `now` (seconds). `seed` fixes its random values. Where a piece of its
    /// line goes through a wall, its people take the way round instead.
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
        let spec = WalkSpec {
            points: self.round_walls(map, &spec.points, spec.diameter / 2.0)?,
            ..spec.clone()
        };
        let walk = Walk::new(seed, &spec, map, now).ok_or(WalkError::Bad)?;
        self.walks.push(walk);
        Ok(())
    }

    /// A piece of wall on the floor `map`, from `from` to `to`: nobody steps
    /// through it. To be set before the walks, which are checked against it.
    pub fn add_wall(&mut self, map: usize, from: (f64, f64), to: (f64, f64)) {
        let floor = self.floors.entry(map).or_default();
        Arc::make_mut(&mut floor.walls).add(from, to);
    }

    /// The line of `points` on the floor `map` for a person of `radius` metres,
    /// round the walls where a piece goes through one.
    fn round_walls(
        &self,
        map: usize,
        points: &[(f64, f64)],
        radius: f64,
    ) -> Result<Vec<(f64, f64)>, WalkError> {
        // (a way is only looked for between points that make a line)
        if !is_route(points) {
            return Err(WalkError::Bad);
        }
        match self.floors.get(&map) {
            Some(floor) => route::round(&floor.walls, points, radius).ok_or(WalkError::NoWay),
            None => Ok(points.to_vec()),
        }
    }

    /// A lift that people ride, with room for `places` of them; its number,
    /// counted from 0.
    pub fn add_lift(&mut self, places: u32) -> usize {
        self.cabins.push(Cabin::new(places));
        self.cabins.len() - 1
    }

    /// The floor whose door the lift `lift` has fully open now, to be told before
    /// each step.
    pub fn set_lift_door(&mut self, lift: usize, open: Option<usize>) {
        if let Some(cabin) = self.cabins.get_mut(lift) {
            cabin.open = open;
        }
    }

    /// Where the people want the lift `lift`, and whether they are done at its
    /// open door, as of the last step.
    pub fn lift_wants(&self, lift: usize) -> LiftWants {
        self.cabins
            .get(lift)
            .map_or_else(LiftWants::default, |c| c.wants)
    }

    /// What the lift `lift` has done for the people so far.
    pub fn lift_tally(&self, lift: usize) -> LiftTally {
        self.cabins
            .get(lift)
            .map_or_else(LiftTally::default, |c| c.tally)
    }

    /// The people in the cabin of the lift `lift`.
    pub fn in_lift(&self, lift: usize) -> usize {
        let walks = self.walks.iter().filter(|w| w.lift() == Some(lift));
        walks
            .flat_map(Walk::riders)
            .filter(|r| r.stage == Stage::Inside)
            .count()
    }

    /// The floor the walk `id` starts on.
    pub fn walk_map(&self, id: &str) -> Option<usize> {
        self.walks.iter().find(|w| w.id() == id).map(Walk::map)
    }

    /// Let the walk `id` go on by the lift `lift` ([`Crowd::add_lift`]): its
    /// route ends at the lift's door, and from it its people are at the first of
    /// `points` on the floor `map`, walk them, and do there what the walk says
    /// for the end of a route. On a visit they come back the same way. To be set
    /// before the walk's first arrival.
    pub fn set_ride(
        &mut self,
        id: &str,
        map: usize,
        points: &[(f64, f64)],
        lift: usize,
    ) -> Result<(), WalkError> {
        let walk = self.walks.iter().position(|w| w.id() == id);
        let k = walk.ok_or(WalkError::Bad)?;
        if lift >= self.cabins.len() {
            return Err(WalkError::Bad);
        }
        let points = self.round_walls(map, points, self.walks[k].radius())?;
        if !self.walks[k].set_ride(map, &points, lift) {
            return Err(WalkError::Bad);
        }
        // the ways from the door on both floors, which nobody is to wait on
        let below: Vec<_> = self.walks[k].route_points().iter().rev().copied().collect();
        let from = self.walks[k].map();
        self.keep_way(from, &below);
        self.keep_way(map, &points);
        Ok(())
    }

    /// Note the first [`WAY_LENGTH`] of `points`, which start at a lift door on
    /// the floor `map`.
    fn keep_way(&mut self, map: usize, points: &[(f64, f64)]) {
        let floor = self.floors.entry(map).or_default();
        let mut left = WAY_LENGTH;
        for piece in points.windows(2) {
            let (a, b) = (piece[0], piece[1]);
            let length = (b.0 - a.0).hypot(b.1 - a.1);
            let share = (left / length).min(1.0);
            let end = (a.0 + (b.0 - a.0) * share, a.1 + (b.1 - a.1) * share);
            floor.ways.push((a, end));
            left -= length;
            if left <= 0.0 {
                return;
            }
        }
    }

    /// One step of `dt` seconds that ends at `now`, with the robots on the floors
    /// as they are now.
    pub fn step(&mut self, now: f64, dt: f64, robots: &[RobotSeen]) {
        let grids = robot_grids(robots);
        let none = Grid::default();
        for (l, cabin) in self.cabins.iter_mut().enumerate() {
            cabin.serve(l, now, &mut self.walks, &mut self.floors);
        }
        let open: Vec<Option<usize>> = self.cabins.iter().map(|c| c.open).collect();
        let mut site = Site {
            robots,
            grids: &grids,
            none: &none,
            open: &open,
            floors: &mut self.floors,
        };
        for (k, walk) in self.walks.iter_mut().enumerate() {
            walk.step(now, dt, &mut site, k, &mut self.waited);
        }
        self.place();
    }

    /// Note where everyone is, floor by floor.
    fn place(&mut self) {
        for floor in self.floors.values_mut() {
            let taken = std::mem::take(&mut floor.taken);
            let walls = std::mem::take(&mut floor.walls);
            let ways = std::mem::take(&mut floor.ways);
            *floor = Floor {
                taken,
                walls,
                ways,
                ..Floor::default()
            };
        }
        for (k, walk) in self.walks.iter_mut().enumerate() {
            walk.place(k, &mut self.floors);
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

    /// Does anyone on the floor `map` stand in `field`?
    pub fn any_in_field(&self, map: usize, field: &Field) -> bool {
        self.floors.get(&map).is_some_and(|floor| {
            floor.grid.any(field.bounds(), |k| {
                floor
                    .people
                    .get(k as usize)
                    .is_some_and(|p| field.overlaps(&p.body()))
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
    /// most of one person's wait without a break.
    pub fn waited_ticks(&self) -> (u64, u64) {
        (self.waited.robots.ticks, self.waited.robots.longest)
    }

    /// Times a person held by people walked through them.
    pub fn squeezes(&self) -> u64 {
        self.waited.squeezes
    }

    /// Visits that got to a chair, to a standing place, or found neither free.
    pub fn visits(&self) -> (u64, u64, u64) {
        (self.waited.sat, self.waited.stood, self.waited.turned_back)
    }

    /// As [`Crowd::waited_ticks`], for other people.
    pub fn waited_for_people_ticks(&self) -> (u64, u64) {
        (self.waited.people.ticks, self.waited.people.longest)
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
                    field: moving.then(|| body(1.0, 1.0).into()),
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
                stand: (5.0, 5.0),
                diameter: 0.5,
                width: 2.5,
                seats: Vec::new(),
                standing_places: Vec::new(),
            };
            crowd.add_walk(7, &spec, k as usize % 2, 0.0).unwrap();
        }
        crowd
    }

    /// Between two walls with a standing robot that leaves no room, people wait
    /// before it on their side of the walls; with it gone they get to the end.
    #[test]
    fn walls_hold_people_on_their_way_round_a_robot() {
        let mut crowd = Crowd::default();
        for y in [-1.0, 1.0] {
            crowd.add_wall(0, (2.0, y), (8.0, y));
        }
        let mut spec = WalkSpec {
            id: "w".into(),
            map: "L".into(),
            points: vec![(0.0, 0.0), (5.0, 2.0)],
            per_hour: 600.0,
            speed: 1.2,
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 1.2,
            seats: Vec::new(),
            standing_places: Vec::new(),
        };
        // a closed room is beside the corridor: there is no way into it
        for (a, b) in [
            ((3.0, 3.0), (7.0, 3.0)),
            ((7.0, 3.0), (7.0, 6.0)),
            ((7.0, 6.0), (3.0, 6.0)),
            ((3.0, 6.0), (3.0, 3.0)),
        ] {
            crowd.add_wall(0, a, b);
        }
        spec.points = vec![(0.0, 0.0), (5.0, 4.0)];
        assert_eq!(crowd.add_walk(7, &spec, 0, 0.0), Err(WalkError::NoWay));
        spec.points = vec![(0.0, 0.0), (10.0, 0.0)];
        crowd.add_walk(7, &spec, 0, 0.0).unwrap();
        let across = OrientedRect::new(point(5.0, 0.0), point(1.0, 0.0), 0.5, 0.9);
        let robot = [RobotSeen {
            map: 0,
            x: 5.0,
            y: 0.0,
            body: Body::Rect(across),
            moving: false,
            field: None,
        }];
        let mut farthest = 0.0_f64;
        for step in 1..4000 {
            let robots: &[RobotSeen] = if step < 2000 { &robot } else { &[] };
            crowd.step(f64::from(step) * 0.05, 0.05, robots);
            for p in crowd.people() {
                assert!(
                    !(2.0..=8.0).contains(&p.x) || p.y.abs() < 1.0,
                    "{p:?} at step {step}"
                );
                assert!(step >= 2000 || p.x < 4.5, "{p:?} at step {step}");
                farthest = farthest.max(p.x);
            }
        }
        assert!(farthest > 9.5, "{farthest}");
    }

    /// A route that bends close round the end of a wall: the straight step over
    /// the bend would cut the wall, and nobody is held by it.
    #[test]
    fn a_bend_close_round_a_wall_holds_nobody() {
        let mut crowd = Crowd::default();
        crowd.add_wall(0, (0.005, -0.005), (0.005, -3.0));
        let mut spec = visit("w", 600.0, 0.0, 0, 0);
        spec.points = vec![(0.0, -3.0), (0.0, 0.0), (3.0, 0.0)];
        // nobody beside the line
        spec.width = spec.diameter;
        crowd.add_walk(7, &spec, 0, 0.0).unwrap();
        let mut since = HashMap::new();
        for step in 1..4000 {
            let now = f64::from(step) * 0.05;
            crowd.step(now, 0.05, &[]);
            for p in crowd.people() {
                let first = *since.entry(p.id.clone()).or_insert(now);
                assert!(now - first < 20.0, "{p:?} at step {step}");
            }
        }
        assert!(since.len() > 10);
    }

    /// A walk from one room to the other, given by its two ends only: people go
    /// by the doorway, both ways, on either floor of a ride.
    #[test]
    fn people_find_the_doorway_between_two_points() {
        let mut crowd = Crowd::default();
        // two rooms of 5 by 6 m with a doorway of 1.6 m, on two floors
        for map in 0..2 {
            for (a, b) in [
                ((0.0, 0.0), (10.0, 0.0)),
                ((10.0, 0.0), (10.0, 6.0)),
                ((10.0, 6.0), (0.0, 6.0)),
                ((0.0, 6.0), (0.0, 0.0)),
                ((5.0, 0.0), (5.0, 2.2)),
                ((5.0, 3.8), (5.0, 6.0)),
            ] {
                crowd.add_wall(map, a, b);
            }
        }
        let mut spec = visit("w", 600.0, 1.0, 0, 0);
        spec.points = vec![(1.0, 1.0), (9.0, 1.0)];
        spec.width = 1.2;
        // in the room where the walk ends, on the floor of the ride
        spec.seats = vec![(2.0, 4.0)];
        crowd.add_walk(7, &spec, 0, 0.0).unwrap();
        let lift = crowd.add_lift(8);
        crowd
            .set_ride("w", 1, &[(9.0, 1.0), (1.0, 5.0)], lift)
            .unwrap();
        let mut cab = Cab::new(4.0);
        let mut over = [false; 2];
        let mut last = HashMap::new();
        for step in 1..6000 {
            cab.step(&mut crowd, f64::from(step) * 0.05);
            for p in crowd.people() {
                // nobody steps through a wall
                if let Some((map, x, y)) = last.insert(p.id.clone(), (p.map, p.x, p.y))
                    && map == p.map
                {
                    let walls = &crowd.floors[&map].walls;
                    assert!(!walls.between((x, y), (p.x, p.y)), "{p:?} at step {step}");
                }
                over[p.map] |= (p.map == 0 && p.x > 6.0) || (p.map == 1 && p.x < 4.0);
            }
        }
        assert_eq!(over, [true, true]);
        assert!(crowd.visits().0 > 0);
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
            for (k, walk) in by_all.walks.iter_mut().enumerate() {
                grids.entry(walk.map()).or_default().everything = true;
                let floor = by_all.floors.entry(walk.map()).or_default();
                floor.grid.everything = true;
                let mut site = Site {
                    robots: &list,
                    grids: &grids,
                    none: &Grid::default(),
                    open: &[],
                    floors: &mut by_all.floors,
                };
                walk.step(now, 0.05, &mut site, k, &mut by_all.waited);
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
        assert_eq!(
            by_index.waited_for_people_ticks(),
            by_all.waited_for_people_ticks()
        );
    }

    /// Crossing walks with many people who stand at their ends, without robots:
    /// one is in another only while either walks through or stands at their end,
    /// and nobody is held for good.
    #[test]
    fn people_do_not_walk_through_each_other() {
        let mut crowd = crowd();
        let mut arrived = std::collections::HashSet::new();
        // pairs that were in each other through one who walked through
        let mut passing = std::collections::HashSet::new();
        for step in 1..3000 {
            crowd.step(f64::from(step) * 0.05, 0.05, &[]);
            for floor in crowd.floors.values() {
                for (i, a) in floor.people.iter().enumerate() {
                    for b in floor.people.iter().skip(i + 1) {
                        let pair = (a.walk, a.number, b.walk, b.number);
                        if (a.x - b.x).hypot(a.y - b.y) >= a.radius + b.radius - 1e-9 {
                            passing.remove(&pair);
                        } else if a.squeezing || b.squeezing {
                            passing.insert(pair);
                        } else if !(a.standing || b.standing) {
                            assert!(passing.contains(&pair), "step {step}: {a:?} {b:?}");
                        }
                    }
                }
            }
            arrived.extend(crowd.people().map(|p| p.id));
        }
        let (_, longest) = crowd.waited_for_people_ticks();
        let gone = arrived.len() - crowd.people().count();
        assert!(gone > arrived.len() / 2, "{gone} gone of {}", arrived.len());
        assert!(longest < 300, "longest wait {longest} steps");
        assert_eq!(crowd.waited_ticks(), (0, 0));
    }

    /// A walk 10 m east whose people visit: `seats` chairs north of its end, 1 m
    /// apart, and `standing` places south of it.
    fn visit(id: &str, per_hour: f64, stand: f64, seats: u32, standing: u32) -> WalkSpec {
        let places = |n: u32, y: f64| (0..n).map(|i| (10.0 + f64::from(i), y)).collect();
        WalkSpec {
            id: id.into(),
            map: "L".into(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            per_hour,
            speed: 1.0,
            stand: (stand, stand),
            diameter: 0.5,
            width: 2.5,
            seats: places(seats, 3.0),
            standing_places: places(standing, -3.0),
        }
    }

    #[test]
    fn those_standing_at_the_end_of_a_walk_share_the_spot() {
        let mut crowd = Crowd::default();
        // no room beside the line: everyone is on it
        let spec = WalkSpec {
            width: 0.5,
            ..visit("w", 3600.0, 10_000.0, 0, 0)
        };
        crowd.add_walk(1, &spec, 0, 0.0).unwrap();
        for step in 1..2400 {
            crowd.step(f64::from(step) * 0.05, 0.05, &[]);
        }
        let there = |p: &PersonStatus| (p.x - 10.0).hypot(p.y) < 0.01;
        let standing = crowd.people().filter(there).count();
        assert!(standing > 50, "{standing}");
    }

    /// The cabin of lift 0 as the World runs it: at a floor, with its door open,
    /// `travel` seconds after it is called there, until it is released.
    struct Cab {
        travel: f64,
        open: Option<usize>,
        going: Option<(usize, f64)>,
    }

    impl Cab {
        fn new(travel: f64) -> Cab {
            Cab {
                travel,
                open: None,
                going: None,
            }
        }

        fn step(&mut self, crowd: &mut Crowd, now: f64) {
            if let Some((map, at)) = self.going
                && now >= at
            {
                (self.open, self.going) = (Some(map), None);
            }
            crowd.set_lift_door(0, self.open);
            crowd.step(now, 0.05, &[]);
            let wants = crowd.lift_wants(0);
            if wants.release {
                self.open = None;
            } else if self.open.is_none() && self.going.is_none() {
                self.going = wants.call.map(|map| (map, now + self.travel));
            }
        }
    }

    /// A lift for 2 with more coming than it can take: never more in it, those
    /// who wait keep the door clear, and they all get up and down in the end.
    #[test]
    fn a_lift_takes_its_places_and_no_more() {
        let mut crowd = Crowd::default();
        let mut spec = visit("w", 600.0, 0.0, 0, 0);
        spec.seats = (0..20).map(|k| (f64::from(k), 12.0)).collect();
        crowd.add_walk(3, &spec, 0, 0.0).unwrap();
        let lift = crowd.add_lift(2);
        crowd
            .set_ride("w", 1, &[(0.0, 5.0), (10.0, 5.0)], lift)
            .unwrap();
        let door = (10.0, 0.0);
        let mut cab = Cab::new(6.0);
        let (mut most, mut spread) = (0, 0);
        let mut floors: HashMap<String, Vec<usize>> = HashMap::new();
        for step in 1..12_000 {
            cab.step(&mut crowd, f64::from(step) * 0.05);
            most = most.max(crowd.in_lift(0));
            let near = |p: &PersonStatus| (p.x - door.0).hypot(p.y - door.1);
            let around = crowd.people().filter(|p| p.map == 0 && near(p) < 4.0);
            spread = spread.max(around.filter(|p| near(p) > 0.9).count());
            for p in crowd.people() {
                let seen = floors.entry(p.id).or_default();
                if seen.last() != Some(&p.map) {
                    seen.push(p.map);
                }
            }
        }
        assert_eq!(most, 2);
        assert!(spread >= 3, "{spread} wait round the door");
        let down = floors.values().filter(|f| *f == &[0, 1, 0]).count();
        assert!(down >= 20, "{down} of {} came back down", floors.len());
        // (each of those rode twice; at most the 2 places are in the cabin now)
        let t = crowd.lift_tally(lift);
        assert!(t.rides >= 40, "{t:?}");
        assert!(t.boarded >= t.rides && t.boarded - t.rides <= 2, "{t:?}");
        assert!(
            t.waited_seconds > 0.0
                && t.longest_wait_seconds * (t.boarded as f64) >= t.waited_seconds
        );
        assert!(t.left_behind > 0, "{t:?}");
    }

    #[test]
    fn a_visit_by_lift_goes_up_and_comes_back_down() {
        let mut crowd = Crowd::default();
        let mut spec = visit("w", 60.0, 5.0, 0, 0);
        spec.seats = vec![(10.0, 8.0)];
        crowd.add_walk(1, &spec, 0, 0.0).unwrap();
        let lift = crowd.add_lift(8);
        crowd
            .set_ride("w", 1, &[(0.0, 5.0), (10.0, 5.0)], lift)
            .unwrap();
        let mut cab = Cab::new(16.0);
        // per person: the floors they were on in turn, when and where last seen
        let mut seen: HashMap<String, (Vec<usize>, f64, f64, f64)> = HashMap::new();
        for step in 1..12_000 {
            let now = f64::from(step) * 0.05;
            cab.step(&mut crowd, now);
            for p in crowd.people() {
                let s = seen.entry(p.id).or_insert((vec![p.map], now, p.x, p.y));
                if s.0.last() != Some(&p.map) {
                    assert!(now - s.1 >= 16.0, "{} s in the lift", now - s.1);
                    s.0.push(p.map);
                }
                (s.1, s.2, s.3) = (now, p.x, p.y);
            }
        }
        let here: std::collections::HashSet<_> = crowd.people().map(|p| p.id).collect();
        // (those in the lift are not among `here`)
        let gone: Vec<_> = seen
            .iter()
            .filter(|(id, s)| !here.contains(*id) && s.1 < 500.0)
            .collect();
        assert!(!gone.is_empty());
        for (id, (floors, _, x, y)) in gone {
            assert_eq!(floors, &[0, 1, 0], "{id}");
            // (the start of the route, beside it at most by the walk's width)
            assert!(x.hypot(*y) < 1.3, "{id} left at {x} {y}");
        }
        assert!(crowd.visits().0 > 0);
    }

    #[test]
    fn they_sit_while_there_are_chairs_then_stand_then_turn_back() {
        let mut crowd = Crowd::default();
        let spec = visit("w", 3600.0, 10_000.0, 2, 1);
        crowd.add_walk(1, &spec, 0, 0.0).unwrap();
        for step in 1..2400 {
            crowd.step(f64::from(step) * 0.05, 0.05, &[]);
        }
        let (sat, stood, turned_back) = crowd.visits();
        assert_eq!((sat, stood), (2, 1));
        assert!(turned_back > 10, "{turned_back}");
        for (x, y) in [(10.0, 3.0), (11.0, 3.0), (10.0, -3.0)] {
            let there = |p: PersonStatus| (p.x - x).hypot(p.y - y) < 0.01;
            assert!(crowd.people().any(there), "nobody at {x} {y}");
        }
    }

    /// Two walks to the same chair: it is one chair, it is free again when they
    /// leave it, and they are gone at the start of the route.
    #[test]
    fn a_chair_is_free_again_and_they_leave_at_the_start() {
        let mut crowd = Crowd::default();
        for id in ["a", "b"] {
            let spec = visit(id, 120.0, 5.0, 1, 0);
            crowd.add_walk(1, &spec, 0, 0.0).unwrap();
        }
        // where each was last seen, and who has been on the chair
        let mut last = HashMap::new();
        let mut sitters = std::collections::HashSet::new();
        for step in 1..24_000 {
            crowd.step(f64::from(step) * 0.05, 0.05, &[]);
            let mut on_chair = 0;
            for p in crowd.people() {
                if (p.x - 10.0).hypot(p.y - 3.0) < 0.01 {
                    on_chair += 1;
                    sitters.insert(p.id.clone());
                }
                last.insert(p.id, (p.x, p.y));
            }
            assert!(on_chair <= 1, "step {step}");
        }
        let (sat, stood, _) = crowd.visits();
        assert!(sat > 20 && stood == 0, "{sat} {stood}");
        let here: Vec<_> = crowd.people().map(|p| p.id).collect();
        let gone = sitters.iter().filter(|id| !here.contains(id));
        let mut count = 0;
        for id in gone {
            let (x, y) = last[id];
            assert!(x < 0.2 && y.abs() < 1.3, "{id} left at {x} {y}");
            count += 1;
        }
        assert!(count > 20, "{count}");
    }
}
