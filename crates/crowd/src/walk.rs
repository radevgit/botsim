//! People who walk set routes on a floor. A walk is a line of points, its route;
//! people arrive at its start at random times (exponential gaps, at the walk's
//! rate per hour), follow it at the walk's speed, stand at its end for the walk's
//! standing time, and are gone.
//!
//! No two keep to the same place: each person walks a line of their own, a bit to
//! the left or to the right of the route and inside the walk's width, and crosses
//! to the other side now and then.
//!
//! Each walk has its own random streams, from the seed and the walk's id, so that
//! adding people changes nothing else that is drawn from the seed.
//!
//! People give way to robots:
//!
//! - A person does not step into the body of a robot, nor into the protective
//!   field of a moving one (the one around its body while it turns). They wait.
//!   They do not look ahead at where the field will be. A person who is in a field
//!   already goes on only if that takes them away from the robot.
//! - A standing robot is only its body. The person steps around it, inside the
//!   walk's width if there is room there and farther out if there is not: a
//!   standing robot never keeps a person where they are for good. One who has
//!   got no farther for 3 s looks for any way round, and takes it.
//! - A person never steps back for a moving robot.
//! - A person appears at the start of their line, beside a robot that stands
//!   there, once no moving robot's field is there.
//!
//! The robots' side is in the simulator (`botsim-sim`): their protective field
//! stops for people, and they cannot tell a person from any other thing on their
//! line. Obstacles, doors and walls do not exist for people.

use std::collections::{HashMap, VecDeque};

use botsim_model::collision::{Body, overlap};
use botsim_model::random::Rng;
use togo::prelude::{Circle, OrientedRect, point};

use crate::index::{Area, Grid};

/// The most people a walk may bring in an hour (one a second).
pub const MAX_PER_HOUR: f64 = 3600.0;

/// How far ahead along the walk a person looks for a standing robot, metres.
const LOOK_AHEAD: f64 = 1.5;
/// The spacing of the places looked at ahead, metres.
const LOOK_SPACING: f64 = 0.1;
/// The spacing of the sideways distances tried to get past a robot, metres.
const SIDE_SPACING: f64 = 0.05;
/// The direction of "sideways" is that of the line from this far behind to this
/// far ahead, metres, so that it turns smoothly at a corner.
const CORNER: f64 = 0.5;
/// The farthest from their line a person looks for a way past a standing robot
/// when there is none inside the walk's width, metres.
const BEYOND: f64 = 10.0;
/// The mean length of route between two crossings to the other side, metres
/// (assumed).
const CROSS_EVERY: f64 = 10.0;
/// The length of route a crossing takes, metres (assumed).
const CROSS_OVER: f64 = 3.0;
/// The most crossings of one person, so that a very long route costs no more.
const MOST_CROSSINGS: usize = 1000;
/// A person who has got no farther for this long looks for a way round, seconds
/// (assumed).
const LOOK_ROUND_AFTER: f64 = 3.0;
/// The places of a way round are at least this far apart, metres.
const LEAST_APART: f64 = 0.04;
/// The places beside a place, ahead first: (ahead, to the left).
const NEIGHBOURS: [(i32, i32); 8] = [
    (1, 0),
    (1, 1),
    (1, -1),
    (0, 1),
    (0, -1),
    (-1, 1),
    (-1, -1),
    (-1, 0),
];

/// The sideways distances from their line that a person at `side` tries, between
/// `least` and `most`: where they are, then nearest first (at equal moves the
/// one on the `first` side, 1 or -1). The others are the same wherever they
/// stand: counted from the person, a narrow way past would be found from one
/// place and missed from the next, and they would flip between two ways for good.
fn places(side: f64, least: f64, most: f64, first: f64) -> impl Iterator<Item = f64> {
    let index = |s: f64| (s / SIDE_SPACING).floor() as i64;
    let (lowest, highest) = (index(least), index(most) + 1);
    let mut down = index(side).clamp(lowest - 1, highest);
    let mut up = down + 1;
    let at = move |i: i64| (i as f64 * SIDE_SPACING).clamp(least, most);
    let rest = std::iter::from_fn(move || {
        let below = (down >= lowest).then(|| at(down));
        let above = (up <= highest).then(|| at(up));
        let take_above = match (below, above) {
            (Some(b), Some(a)) => {
                let farther = (a - side).abs() - (side - b).abs();
                farther < -1e-9 || (farther <= 1e-9 && first > 0.0)
            }
            (below, _) => below.is_none(),
        };
        if take_above {
            up += 1;
            above
        } else {
            down -= 1;
            below
        }
    });
    // (the most there are inside `BEYOND`, for a very wide walk)
    std::iter::once(side.clamp(least, most))
        .chain(rest.take((4.0 * BEYOND / SIDE_SPACING) as usize))
}

/// A walk as it is asked for: see [`crate::Crowd::add_walk`].
#[derive(Debug, Clone, PartialEq)]
pub struct WalkSpec {
    pub id: String,
    /// The map id (floor) of the layout.
    pub map: String,
    /// The route, `(x, y)` in metres: at least two points, no two in a row the
    /// same.
    pub points: Vec<(f64, f64)>,
    /// People who start this walk per hour, on average.
    pub per_hour: f64,
    /// Metres per second.
    pub speed: f64,
    /// Seconds a person stands at the last point before they are gone.
    pub stand: f64,
    /// The size of a person, metres.
    pub diameter: f64,
    /// The width people keep inside, around the route, metres: at least
    /// `diameter`. A person leaves it only to get past a standing robot that
    /// leaves no room in it.
    pub width: f64,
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

/// A robot as people see it.
#[derive(Debug, Clone)]
pub struct RobotSeen {
    /// The position of its floor's map in the layout's maps.
    pub map: usize,
    /// Where its kinematic center is.
    pub x: f64,
    pub y: f64,
    pub body: Body,
    /// It drives or turns.
    pub moving: bool,
    /// Its protective field (the one around its body while it turns), if it moves.
    pub field: Option<Body>,
}

impl RobotSeen {
    /// The area of its body and its field together.
    pub(crate) fn area(&self) -> Area {
        let (mut x0, mut y0, mut x1, mut y1) = self.body.bounds();
        if let Some(field) = &self.field {
            let f = field.bounds();
            (x0, y0, x1, y1) = (x0.min(f.0), y0.min(f.1), x1.max(f.2), y1.max(f.3));
        }
        (x0, y0, x1, y1)
    }
}

/// The robots of one floor, with their index. Questions are about an area and
/// look only at robots near it: one that does not reach into the area cannot
/// change an answer.
#[derive(Clone, Copy)]
pub(crate) struct Robots<'a> {
    /// All robots; the grid holds those of this floor.
    pub(crate) list: &'a [RobotSeen],
    pub(crate) grid: &'a Grid,
}

impl<'a> Robots<'a> {
    /// Is `is` true for a robot that may reach into `area`?
    fn any(&self, area: Area, is: impl Fn(&RobotSeen) -> bool) -> bool {
        self.grid
            .any(area, |k| self.list.get(k as usize).is_some_and(&is))
    }

    /// The standing robots that may reach into the square of `reach` around a
    /// point.
    fn standing(&self, (x, y): (f64, f64), reach: f64) -> Vec<&'a RobotSeen> {
        self.grid
            .find((x - reach, y - reach, x + reach, y + reach))
            .into_iter()
            .filter_map(|k| self.list.get(k as usize))
            .filter(|r| !r.moving)
            .collect()
    }
}

/// How long people waited for robots.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Waited {
    /// Steps, all people added up.
    pub(crate) ticks: u64,
    /// The most steps one person waited without a break.
    pub(crate) longest: u64,
}

/// A line walked: the route of a walk, or one person's own beside it.
#[derive(Debug, Clone)]
struct Line {
    points: Vec<(f64, f64)>,
    /// The length of the line up to each point.
    along: Vec<f64>,
    /// How far to the left of the route each point is, metres.
    off: Vec<f64>,
}

impl Line {
    /// The line through `points` (at least two, no two in a row the same).
    fn new(points: Vec<(f64, f64)>, off: Vec<f64>) -> Line {
        let mut along = vec![0.0];
        let mut sum = 0.0;
        for pair in points.windows(2) {
            sum += (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
            along.push(sum);
        }
        Line { points, along, off }
    }

    fn length(&self) -> f64 {
        self.along.last().copied().unwrap_or(0.0)
    }

    /// The position in `points` of the end of the piece that holds `d`: the first
    /// whose end is not before it.
    fn end_of_piece(&self, d: f64) -> usize {
        self.along
            .partition_point(|&a| a < d)
            .clamp(1, self.points.len() - 1)
    }

    /// How far along the piece that ends at `end` the distance `d` is, 0 to 1.
    fn share(&self, d: f64, end: usize) -> f64 {
        (d - self.along[end - 1]) / (self.along[end] - self.along[end - 1])
    }

    /// The point of the line `distance` metres along it.
    fn at(&self, distance: f64) -> (f64, f64) {
        let d = distance.clamp(0.0, self.length());
        let end = self.end_of_piece(d);
        let (a, b) = (self.points[end - 1], self.points[end]);
        let share = self.share(d, end);
        (a.0 + (b.0 - a.0) * share, a.1 + (b.1 - a.1) * share)
    }

    /// How far to the left of the route the line is `distance` metres along it.
    fn off_at(&self, distance: f64) -> f64 {
        let d = distance.clamp(0.0, self.length());
        let end = self.end_of_piece(d);
        self.off[end - 1] + (self.off[end] - self.off[end - 1]) * self.share(d, end)
    }

    /// The direction of the piece that ends at `end`, of length 1.
    fn direction(&self, end: usize) -> (f64, f64) {
        let (a, b) = (self.points[end - 1], self.points[end]);
        let n = self.along[end] - self.along[end - 1];
        ((b.0 - a.0) / n, (b.1 - a.1) / n)
    }

    /// The point `side` metres to the left of [`Line::at`].
    fn beside(&self, distance: f64, side: f64) -> (f64, f64) {
        let (x, y) = self.at(distance);
        if side == 0.0 {
            return (x, y);
        }
        let d = distance.clamp(0.0, self.length());
        let (a, b) = (self.at(d - CORNER), self.at(d + CORNER));
        let (mut dx, mut dy) = (b.0 - a.0, b.1 - a.1);
        if dx.hypot(dy) < 1e-9 {
            // the line turns back here: the piece that holds `d`
            (dx, dy) = self.direction(self.end_of_piece(d));
        }
        let n = dx.hypot(dy);
        (x - dy / n * side, y + dx / n * side)
    }

    /// A line beside this route: `offsets` are (distance along the route, metres
    /// to the left there), in order, from the route's start to its end, and the
    /// offset changes evenly between two of them.
    fn shifted(&self, offsets: &[(f64, f64)]) -> Line {
        let length = self.length();
        // where the line has a point: the route's points and the changes
        let mut at: Vec<f64> = self.along.clone();
        at.extend(offsets.iter().map(|&(d, _)| d.clamp(0.0, length)));
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| *a - *b < 1e-6);
        let offset = |d: f64| {
            let k = offsets
                .partition_point(|&(e, _)| e < d)
                .clamp(1, offsets.len() - 1);
            let ((d0, o0), (d1, o1)) = (offsets[k - 1], offsets[k]);
            let share = if d1 > d0 { (d - d0) / (d1 - d0) } else { 1.0 };
            o0 + (o1 - o0) * share.clamp(0.0, 1.0)
        };
        let mut points = Vec::with_capacity(at.len());
        let mut off = Vec::with_capacity(at.len());
        for &d in &at {
            let o = offset(d);
            let (x, y) = self.at(d);
            // the pieces before and after `d`: the same one inside a piece
            let before = self.end_of_piece(d);
            let after = if d >= self.along[before] - 1e-6 {
                (before + 1).min(self.points.len() - 1)
            } else {
                before
            };
            let (a, b) = (self.direction(before), self.direction(after));
            // the corner where the lines `o` beside both pieces meet; at a very
            // sharp turn it is cut short
            let k = o / (1.0 + a.0 * b.0 + a.1 * b.1).max(0.5);
            points.push((x - (a.1 + b.1) * k, y + (a.0 + b.0) * k));
            off.push(o);
        }
        // on the inner side of a corner a short piece can turn out to run
        // backwards: its points are dropped, so that nobody walks back
        let mut ways: Vec<(f64, f64)> = at
            .windows(2)
            .map(|w| self.direction(self.end_of_piece((w[0] + w[1]) / 2.0)))
            .collect();
        let mut i = 0;
        while i + 1 < points.len() && points.len() > 2 {
            let (a, b) = (points[i], points[i + 1]);
            if (b.0 - a.0) * ways[i].0 + (b.1 - a.1) * ways[i].1 > 1e-6 {
                i += 1;
                continue;
            }
            // (never the last point)
            let last = i + 2 == points.len();
            let dropped = if last { i } else { i + 1 };
            points.remove(dropped);
            off.remove(dropped);
            ways.remove(i);
            i = i.saturating_sub(1);
        }
        let line = Line::new(points, off);
        if line.along.windows(2).all(|w| w[1] > w[0]) {
            line
        } else {
            self.clone()
        }
    }
}

#[derive(Debug, Clone)]
struct Person {
    number: u64,
    /// Not yet on the floor: a moving robot is at their start.
    outside: bool,
    /// The line they walk.
    line: Line,
    /// Metres of their line that are behind them.
    walked: f64,
    /// How far they are to the left of their line (to the right: below 0), metres.
    side: f64,
    /// Seconds they have stood at the last point.
    stood: f64,
    /// The farthest along their line they have been, metres.
    far: f64,
    /// Steps they have waited without a break: steps that did not take them
    /// farther than that.
    waiting: u64,
    /// The way round they are on, see [`Walk::way_round`]; empty if on none.
    way: Vec<(f64, f64)>,
}

#[derive(Debug, Clone)]
pub(crate) struct Walk {
    id: String,
    map: usize,
    route: Line,
    speed: f64,
    stand: f64,
    radius: f64,
    /// The farthest from the route to either side that the width lets a person's
    /// center be, metres.
    reach: f64,
    /// Seconds between two arrivals, on average.
    mean_gap: f64,
    /// For the arrivals.
    rng: Rng,
    /// For the lines of the people.
    line_rng: Rng,
    /// Simulated time of the next arrival, seconds.
    next_arrival: f64,
    arrived: u64,
    people: Vec<Person>,
}

impl Walk {
    /// The walk of `spec` on the floor `map`, with its first arrival after `now`
    /// (seconds). `None` if a number of `spec` is wrong.
    pub(crate) fn new(seed: u64, spec: &WalkSpec, map: usize, now: f64) -> Option<Walk> {
        for pair in spec.points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let piece = (b.0 - a.0).hypot(b.1 - a.1);
            // (a point that is not finite gives a piece that is not)
            if !(piece.is_finite() && piece > 0.0) {
                return None;
            }
        }
        let route = Line::new(spec.points.clone(), vec![0.0; spec.points.len()]);
        let length = route.length();
        let good = spec.points.len() >= 2
            && spec.per_hour > 0.0
            && spec.per_hour <= MAX_PER_HOUR
            && spec.speed.is_finite()
            && spec.speed > 0.0
            && (length / spec.speed).is_finite()
            && spec.stand.is_finite()
            && spec.stand >= 0.0
            && spec.diameter.is_finite()
            && spec.diameter > 0.0
            && spec.width.is_finite()
            && spec.width >= spec.diameter;
        if !good {
            return None;
        }
        let mut walk = Walk {
            id: spec.id.clone(),
            map,
            route,
            speed: spec.speed,
            stand: spec.stand,
            radius: spec.diameter / 2.0,
            reach: (spec.width - spec.diameter) / 2.0,
            mean_gap: 3600.0 / spec.per_hour,
            rng: Rng::stream(seed, &format!("people-{}", spec.id)),
            line_rng: Rng::stream(seed, &format!("lines-of-people-{}", spec.id)),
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

    pub(crate) fn map(&self) -> usize {
        self.map
    }

    /// Seconds until the arrival after this one.
    fn gap(&mut self) -> f64 {
        // `next_f64` is below 1, so the logarithm is of a number above 0
        -(1.0 - self.rng.next_f64()).ln() * self.mean_gap
    }

    /// The line of the next person: beside the route, on one side of it, with a
    /// crossing to the other side now and then.
    fn own_line(&mut self) -> Line {
        if self.reach <= 0.0 {
            return self.route.clone();
        }
        let length = self.route.length();
        let rng = &mut self.line_rng;
        let mut side = if rng.next_f64() < 0.5 { -1.0 } else { 1.0 };
        let mut off = side * rng.next_f64() * self.reach;
        let mut offsets = vec![(0.0, off)];
        let mut d = 0.0;
        for _ in 0..MOST_CROSSINGS {
            d += -(1.0 - rng.next_f64()).ln() * CROSS_EVERY;
            if d >= length {
                break;
            }
            offsets.push((d, off));
            side = -side;
            let next = side * rng.next_f64() * self.reach;
            // (the route may end in the middle of the crossing)
            let share = ((length - d) / CROSS_OVER).min(1.0);
            off += (next - off) * share;
            d += CROSS_OVER * share;
            offsets.push((d, off));
        }
        offsets.push((length, off));
        self.route.shifted(&offsets)
    }

    /// One step of `dt` seconds that ends at `now`, with the robots as they are
    /// now; the waiting for them is added to `waited`.
    pub(crate) fn step(&mut self, now: f64, dt: f64, robots: Robots, waited: &mut Waited) {
        // the people are taken out so that `self` can be asked about the line
        let mut people = std::mem::take(&mut self.people);
        for p in &mut people {
            if p.outside {
                if let Some(side) = self.may_appear(&p.line, robots) {
                    p.outside = false;
                    p.side = side;
                    p.waiting = 0;
                } else {
                    count_wait(p, waited);
                }
            } else {
                self.advance(p, dt, robots, waited);
            }
        }
        while self.next_arrival <= now {
            self.arrived += 1;
            let line = self.own_line();
            let free = self.may_appear(&line, robots);
            let mut p = Person {
                number: self.arrived,
                outside: free.is_none(),
                line,
                walked: 0.0,
                side: free.unwrap_or(0.0),
                stood: 0.0,
                far: 0.0,
                waiting: 0,
                way: Vec::new(),
            };
            if free.is_some() {
                // the part of the step after their arrival
                let since = (now - self.next_arrival) * self.speed;
                p.walked = since.min(p.line.length());
                p.far = p.walked;
            } else {
                count_wait(&mut p, waited);
            }
            people.push(p);
            self.next_arrival += self.gap();
        }
        people.retain(|p| p.walked < p.line.length() || p.stood < self.stand);
        self.people = people;
    }

    /// How far beside the start of their line a person can appear now: beside a
    /// robot that stands there, and not at all while a moving one's field is there.
    fn may_appear(&self, line: &Line, robots: Robots) -> Option<f64> {
        let side = self.side_for(line, 0.0, 0.0, 0.0, robots);
        let at = self.circle(line.beside(0.0, side));
        let taken = robots.any(at.bounds(), |r| {
            overlap(&at, &r.body) || r.field.as_ref().is_some_and(|f| overlap(&at, f))
        });
        (!taken).then_some(side)
    }

    fn circle(&self, (x, y): (f64, f64)) -> Body {
        Body::Circle(Circle::new(point(x, y), self.radius))
    }

    /// The ground a person covers going straight from `a` to `b`: where they are
    /// at both ends, and the strip between.
    fn swept(&self, a: (f64, f64), b: (f64, f64)) -> [Body; 3] {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let n = dx.hypot(dy);
        let strip = if n > 1e-9 {
            Body::Rect(OrientedRect::new(
                point((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0),
                point(dx / n, dy / n),
                n / 2.0,
                self.radius,
            ))
        } else {
            self.circle(a)
        };
        [self.circle(a), self.circle(b), strip]
    }

    /// May a person at `from` go to `to`? Not into a robot's body or a moving
    /// robot's field. One who is in either already may only go away from that
    /// robot: walking on towards one that brakes would take them into it.
    fn free(&self, from: (f64, f64), to: (f64, f64), robots: Robots) -> bool {
        let (here, there) = (self.circle(from), self.circle(to));
        // (only a robot that reaches to where they go can forbid it)
        !robots.any(there.bounds(), |r| {
            let away = || (to.0 - r.x).hypot(to.1 - r.y) > (from.0 - r.x).hypot(from.1 - r.y);
            let may = |area: &Body| !overlap(&there, area) || (overlap(&here, area) && away());
            !(may(&r.body) && r.field.as_ref().is_none_or(may))
        })
    }

    /// The room around a person at each of the places looked at ahead. These are
    /// `LOOK_SPACING` apart: half that is added, so that a corner of the line
    /// cannot come too near a robot between two of them (the person would see a
    /// clear way and never be able to take it).
    fn room(&self) -> f64 {
        self.radius + LOOK_SPACING / 2.0
    }

    /// Everything a person looks at lies within this of where they are on the
    /// line: this far ahead, and as far to the side as `aside`.
    fn sight(&self, aside: f64, step: f64) -> f64 {
        LOOK_AHEAD.max(step) + aside + self.room()
    }

    /// Is the way ahead from `walked`, `s` beside the line, clear of the
    /// `standing` robots?
    fn is_clear(
        &self,
        line: &Line,
        walked: f64,
        s: f64,
        step: f64,
        standing: &[&RobotSeen],
    ) -> bool {
        let free_at = |d: f64, room: f64| {
            let (x, y) = line.beside(d, s);
            let there = Body::Circle(Circle::new(point(x, y), room));
            standing.iter().all(|r| !overlap(&there, &r.body))
        };
        let looks = (LOOK_AHEAD / LOOK_SPACING).round() as usize;
        // (the next step itself too: beside a corner it can be longer than the
        // places looked at are apart)
        (0..=looks).all(|k| free_at(walked + k as f64 * LOOK_SPACING, self.room()))
            && (step == 0.0 || free_at(walked + step, self.radius))
    }

    /// Can a person at `walked`, `side` from the line, go sideways to `s` past the
    /// `standing` robots? (The whole way, not places along it: a corner that it
    /// grazes by very little would be missed from one place and met from the
    /// next, and they would flip between two ways past for good.)
    fn can_step_to(
        &self,
        line: &Line,
        walked: f64,
        side: f64,
        s: f64,
        standing: &[&RobotSeen],
    ) -> bool {
        let way = self.swept(line.beside(walked, side), line.beside(walked, s));
        standing
            .iter()
            .all(|r| way.iter().all(|w| !overlap(w, &r.body)))
    }

    /// A way round for a person who has got no farther for long: places
    /// (walked, side), each next to the one before, from where they are to
    /// [`LOOK_AHEAD`] past the farthest they have been, the next one last. Empty
    /// if there is none. ([`Self::side_for`] looks for one distance from the line
    /// to keep: beside a corner of the line, or between robots, there may be a
    /// way only by several, and they would try the same moves for good.)
    fn way_round(&self, p: &Person, step: f64, robots: Robots) -> Vec<(f64, f64)> {
        // a move to a place beside or cornerwise is no longer than a step
        let apart = (step * std::f64::consts::FRAC_1_SQRT_2).clamp(LEAST_APART, LOOK_SPACING);
        let goal = (p.far + LOOK_AHEAD).min(p.line.length());
        let farthest = BEYOND.max(2.0 * self.reach).max(p.side.abs());
        // (a cast keeps a number that is out of range at the nearest end)
        let count = |metres: f64| (metres / apart) as i32;
        let back = -count(p.walked.min(LOOK_AHEAD));
        let ahead = count(goal - p.walked).saturating_add(1);
        let right = -count(farthest + p.side);
        let left = count(farthest - p.side);
        let place = |(i, j): (i32, i32)| {
            let walked = p.walked + f64::from(i) * apart;
            (walked.min(p.line.length()), p.side + f64::from(j) * apart)
        };
        // each place found, with the one it was found from
        let start = (0, 0);
        let mut found = HashMap::from([(start, start)]);
        let mut next = VecDeque::from([start]);
        while let Some(at) = next.pop_front() {
            let (walked, side) = place(at);
            if walked >= goal {
                let mut way = Vec::new();
                let mut back_at = at;
                while back_at != start {
                    way.push(place(back_at));
                    let Some(&from) = found.get(&back_at) else {
                        break;
                    };
                    back_at = from;
                }
                return way;
            }
            let from = p.line.beside(walked, side);
            for (i, j) in NEIGHBOURS {
                let to = (at.0 + i, at.1 + j);
                if to.0 < back || to.0 > ahead || to.1 < right || to.1 > left {
                    continue;
                }
                let (walked, side) = place(to);
                if !found.contains_key(&to) && self.free(from, p.line.beside(walked, side), robots)
                {
                    found.insert(to, at);
                    next.push_back(to);
                }
            }
        }
        Vec::new()
    }

    /// One step along their way round. They give it up where it is no longer
    /// free (a robot has moved).
    fn go_round(&self, p: &mut Person, step: f64, robots: Robots) {
        let mut rest = step;
        while let Some(&(walked, side)) = p.way.last() {
            let (ahead, across) = (walked - p.walked, side - p.side);
            let far = ahead.hypot(across);
            // to the places of the way themselves, which were seen to be free;
            // part of the way only if one step does not reach the next
            let whole = far <= rest + 1e-9;
            if !whole && rest < step {
                return;
            }
            let to = if whole {
                (walked, side)
            } else {
                let share = rest / far;
                (p.walked + ahead * share, p.side + across * share)
            };
            let from = p.line.beside(p.walked, p.side);
            if !self.free(from, p.line.beside(to.0, to.1), robots) {
                p.way.clear();
                return;
            }
            (p.walked, p.side) = to;
            if !whole {
                return;
            }
            p.way.pop();
            rest -= far;
        }
    }

    /// How far to the side of their line a person at `walked`, now `side` from it,
    /// should be to get past the standing robots ahead: 0 if the line is clear,
    /// else the clear distance that is nearest to where they are (at equal moves
    /// the one farther from the route). One inside the walk's width that they can
    /// step sideways to, else one farther out that they can: never one with a
    /// robot between, which they would wait for, for good. `side` if there is
    /// none within [`BEYOND`]. `step` is how far they go in one step.
    fn side_for(&self, line: &Line, walked: f64, side: f64, step: f64, robots: Robots) -> f64 {
        let clear = |standing: &[&RobotSeen], s| self.is_clear(line, walked, s, step, standing);
        let can_step_to =
            |standing: &[&RobotSeen], s| self.can_step_to(line, walked, side, s, standing);
        let here = line.at(walked);
        // back to the line, unless there is a robot both ahead of them and between
        // them and the line
        let near = robots.standing(here, self.sight(side.abs(), step));
        if clear(&near, 0.0) && (clear(&near, side) || can_step_to(&near, 0.0)) {
            return 0.0;
        }
        // (`places` stays within `BEYOND`, or twice `reach` for a very wide walk)
        let farthest = BEYOND.max(2.0 * self.reach).max(side.abs());
        let standing = robots.standing(here, self.sight(farthest, step));
        if standing.is_empty() {
            return 0.0;
        }
        let own = line.off_at(walked);
        let first = if own + side > 0.0 { 1.0 } else { -1.0 };
        let inside = (-self.reach - own, self.reach - own);
        let beyond = (-BEYOND, BEYOND);
        // (the last: for one who has a robot on them already and can only get out)
        for ((least, most), stepped) in [(inside, true), (beyond, true), (beyond, false)] {
            for s in places(side, least, most, first) {
                if clear(&standing, s) && (!stepped || can_step_to(&standing, s)) {
                    return s;
                }
            }
        }
        side
    }

    /// One step of a person on the floor.
    fn advance(&self, p: &mut Person, dt: f64, robots: Robots, waited: &mut Waited) {
        let length = p.line.length();
        if p.walked >= length {
            p.stood += dt;
            return;
        }
        let step = self.speed * dt;
        // one who has got no farther for long looks for a way round (and again
        // that long after, if there was none or they gave it up): only where a
        // standing robot is, as nobody steps back for a moving one
        let long = (LOOK_ROUND_AFTER / dt).ceil() as u64;
        if p.way.is_empty() && p.waiting > 0 && p.waiting.is_multiple_of(long.max(1)) {
            let sight = self.sight(p.side.abs(), step);
            let (x, y) = p.line.at(p.walked);
            let near = Body::Circle(Circle::new(point(x, y), sight));
            // (the index gives those that may be near, not only those that are)
            let standing = robots.standing((x, y), sight);
            if standing.iter().any(|r| overlap(&near, &r.body)) {
                p.way = self.way_round(p, step, robots);
            }
        }
        if p.way.is_empty() {
            self.walk_on(p, step, robots);
        } else {
            self.go_round(p, step, robots);
        }
        // not only standing: going only sideways, back, or over the same way
        // again is waiting too (the small part is for rounding)
        if p.walked > p.far + 1e-6 {
            p.far = p.walked;
            p.waiting = 0;
        } else {
            count_wait(p, waited);
        }
    }

    /// One step of a person who is on their way: along their line, or past a
    /// standing robot.
    fn walk_on(&self, p: &mut Person, step: f64, robots: Robots) {
        let length = p.line.length();
        let from = p.line.beside(p.walked, p.side);
        let target = self.side_for(&p.line, p.walked, p.side, step, robots);
        let off = target - p.side;
        // sideways at most at 45 degrees, the rest of the step along the line
        let most = step * std::f64::consts::FRAC_1_SQRT_2;
        let across = off.clamp(-most, most);
        let ahead = if across == 0.0 {
            step
        } else {
            (step * step - across * across).max(0.0).sqrt()
        };
        // ahead on the line; on the way back to it, both, else straight on beside
        // it, else only sideways; on the way past a standing robot, both, else
        // only sideways, else back, to make room for the step aside at its corner
        let sideways = (0.0, off.clamp(-step, step));
        let tries: &[(f64, f64)] = if across == 0.0 {
            &[(step, 0.0)]
        } else if target == 0.0 {
            // never back here: a moving robot that is in the way of the line would
            // take them along with it
            &[(ahead, across), (step, 0.0), sideways]
        } else {
            &[(ahead, across), sideways, (-step, 0.0)]
        };
        // one a standing robot is on (it drove or turned into them) may have their
        // way past it on its other side: then out, whichever way leads away
        let body = self.circle(from);
        let on_them = robots.any(body.bounds(), |r| !r.moving && overlap(&body, &r.body));
        let out: &[(f64, f64)] = if on_them {
            &[(0.0, step), (0.0, -step), (-step, 0.0), (step, 0.0)]
        } else {
            &[]
        };
        for &(ahead, across) in tries.iter().chain(out) {
            let walked = (p.walked + ahead).clamp(0.0, length);
            let side = p.side + across;
            if (walked, side) != (p.walked, p.side)
                && self.free(from, p.line.beside(walked, side), robots)
            {
                (p.walked, p.side) = (walked, side);
                break;
            }
        }
    }

    /// Where the people of this walk who are on the floor are, `(number, x, y,
    /// radius)`.
    pub(crate) fn places(&self) -> impl Iterator<Item = (u64, f64, f64, f64)> + '_ {
        self.people.iter().filter(|p| !p.outside).map(|p| {
            let (x, y) = p.line.beside(p.walked, p.side);
            (p.number, x, y, self.radius)
        })
    }

    /// The people of this walk who are on the floor now.
    pub(crate) fn people(&self) -> impl Iterator<Item = PersonStatus> + '_ {
        self.people.iter().filter(|p| !p.outside).map(|p| {
            let (x, y) = p.line.beside(p.walked, p.side);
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

/// `p` waits this step.
fn count_wait(p: &mut Person, waited: &mut Waited) {
    p.waiting += 1;
    waited.ticks += 1;
    waited.longest = waited.longest.max(p.waiting);
}

/// What people and robots did to each other in a run.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PeopleReport {
    /// Times a robot was stopped by a person (stops of one robot less than 1 s
    /// apart count once).
    pub stops: usize,
    /// Simulated seconds robots braked or stood for a person, all robots added up.
    pub stopped_seconds: f64,
    /// Times a moving robot ran into a person.
    pub contacts_by_robot: usize,
    /// Times a person walked into a standing robot.
    pub contacts_by_person: usize,
    /// Simulated seconds people waited for robots, all people added up: they
    /// got no farther on their way than they had been, standing, or going to
    /// the side or back.
    pub waited_seconds: f64,
    /// The longest one person waited without a break, seconds.
    pub longest_wait_seconds: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One step of `person` among `robots`, all on their floor.
    fn advance(walk: &Walk, person: &mut Person, dt: f64, robots: &[RobotSeen], w: &mut Waited) {
        let mut grid = Grid::default();
        for (i, r) in (0..).zip(robots) {
            grid.insert(i, r.area());
        }
        let robots = Robots {
            list: robots,
            grid: &grid,
        };
        walk.advance(person, dt, robots, w);
    }

    /// A robot drove into a person who was passing it on one side, and another
    /// stands ahead on that side: the clear way is now across the first robot.
    #[test]
    fn one_a_standing_robot_is_on_gets_out_and_past() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(-3.0, -1.0), (3.0, -1.0)],
            per_hour: 1.0,
            speed: 1.2,
            stand: 0.0,
            diameter: 0.5,
            width: 0.5,
        };
        let mut walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        let robot = |x: f64, y: f64, radius: f64| RobotSeen {
            map: 0,
            x,
            y,
            body: Body::Circle(Circle::new(point(x, y), radius)),
            moving: false,
            field: None,
        };
        // (the first a little behind the person: backing off would be into it too)
        let robots = [robot(-0.15, 0.0, 0.3), robot(1.0, 0.9, 0.5)];
        let mut person = Person {
            number: 1,
            outside: false,
            line: walk.route.clone(),
            walked: 3.0,
            side: 1.3,
            stood: 0.0,
            far: 3.0,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..400 {
            advance(&walk, &mut person, 0.05, &robots, &mut waited);
        }
        walk.people.clear();
        assert_eq!(person.walked, person.line.length(), "side {}", person.side);
    }

    /// A way past on one side grazes a robot's corner by less than a
    /// millimetre: a person who looks at places along the way sideways misses the
    /// graze from one place and meets it from the next, and flips between two
    /// ways for good. (The line and the robot of a clinic run.)
    #[test]
    fn one_at_a_corner_does_not_flip_between_two_ways() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(40.0, 40.0), (33.0, 40.0)],
            per_hour: 1.0,
            speed: 1.2,
            stand: 0.0,
            diameter: 0.5,
            width: 2.5,
        };
        let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        let line = Line::new(
            vec![
                (40.20458419975212, 40.03610952437823),
                (38.68553518806914, 40.58210743732231),
                (35.23377666512942, 40.58210743732231),
                (34.09142890494927, 39.99142890494927),
                (33.257855873448406, 40.95385753327316),
            ],
            vec![
                -0.03610952437823589,
                -0.5821074373223055,
                -0.5821074373223055,
                0.008571095050734945,
                0.8421441265515967,
            ],
        );
        let robot = RobotSeen {
            map: 0,
            x: 34.79125,
            y: 40.0,
            body: Body::Rect(OrientedRect::new(
                point(34.79125, 40.0),
                point(1.0, 0.0),
                0.485,
                0.285,
            )),
            moving: false,
            field: None,
        };
        let mut person = Person {
            number: 1,
            outside: false,
            line,
            // (the steps fall as they did in the run)
            walked: 4.594_509_6,
            side: 0.0,
            stood: 0.0,
            far: 4.594_509_6,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..600 {
            let robots = std::slice::from_ref(&robot);
            advance(&walk, &mut person, 0.05, robots, &mut waited);
        }
        assert_eq!(person.walked, person.line.length(), "side {}", person.side);
    }

    /// The way past between two standing robots is narrow. A person who counts
    /// the places to step to from where they are finds it from one place and
    /// misses it from the next. (The line and the robots of a clinic run.)
    #[test]
    fn one_between_two_robots_does_not_flip_between_two_ways() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(30.0, 40.0), (46.0, 40.0)],
            per_hour: 1.0,
            speed: 1.2,
            stand: 0.0,
            diameter: 0.5,
            width: 2.5,
        };
        let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        let line = Line::new(
            vec![
                (29.61527981354538, 40.48472018645462),
                (40.26153651140119, 40.48472018645462),
                (46.467707459463746, 38.883127683728794),
            ],
            vec![0.48472018645461945; 3],
        );
        let robot = |x: f64, y: f64, dx: f64, dy: f64| RobotSeen {
            map: 0,
            x,
            y,
            body: Body::Rect(OrientedRect::new(point(x, y), point(dx, dy), 0.485, 0.285)),
            moving: false,
            field: None,
        };
        let robots = [robot(41.8, 41.2, 1.0, 0.0), robot(40.2, 40.0, 0.0, -1.0)];
        let mut person = Person {
            number: 1,
            outside: false,
            line,
            walked: 10.039_628_238_068_872,
            side: -0.12,
            stood: 0.0,
            far: 10.039_628_238_068_872,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..600 {
            advance(&walk, &mut person, 0.05, &robots, &mut waited);
        }
        assert_eq!(person.walked, person.line.length(), "side {}", person.side);
    }

    /// Between two robots, one of which stopped part way through a turn, a way
    /// past is open only from one place: going on along the line while stepping
    /// aside loses it. (The line and the robots of a clinic run.)
    #[test]
    fn one_beside_a_half_turned_robot_does_not_lose_the_way_past() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(9.4, 30.0), (19.0, 40.0)],
            per_hour: 1.0,
            speed: 1.2,
            stand: 0.0,
            diameter: 0.5,
            width: 2.5,
        };
        let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        let line = Line::new(
            vec![
                (9.413465993612325, 30.32928683286015),
                (9.413465993612325, 38.73532355972526),
                (12.197385395175452, 40.88653400638768),
                (17.620463752851876, 40.88653400638768),
            ],
            vec![0.8865340063876761; 4],
        );
        let robot = |x: f64, y: f64, heading: f64| RobotSeen {
            map: 0,
            x,
            y,
            body: Body::Rect(OrientedRect::new(
                point(x, y),
                point(heading.cos(), heading.sin()),
                0.485,
                0.285,
            )),
            moving: false,
            field: None,
        };
        let robots = [
            robot(12.5, 41.6, std::f64::consts::FRAC_PI_2),
            robot(12.5, 40.0, 0.658),
        ];
        // (the line of the run is cut short at its start)
        let walked = 27.443_626_624_910_557 - 15.610_671_530_453_155;
        let mut person = Person {
            number: 1,
            outside: false,
            line,
            walked,
            side: -0.356_984_848_098_35,
            stood: 0.0,
            far: walked,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..600 {
            advance(&walk, &mut person, 0.05, &robots, &mut waited);
        }
        assert_eq!(person.walked, person.line.length(), "side {}", person.side);
    }

    /// Against the corner of a robot no distance from the line leads past, and
    /// no move towards one is free: after a while they look for any way round.
    /// (The line and the robots of a clinic run.)
    #[test]
    fn one_against_a_corner_finds_a_way_round() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(5.3, 20.5), (19.9, 32.9)],
            per_hour: 1.0,
            speed: 1.2,
            stand: 0.0,
            diameter: 0.5,
            width: 2.5,
        };
        let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        let line = Line::new(
            vec![
                (9.640979145707, 37.143293787576),
                (9.640979145707, 38.623605526869),
                (12.275046040021, 40.659020854293),
                (13.280349718322, 40.659020854293),
                (16.280349718322, 39.711949656391),
            ],
            vec![0.659; 5],
        );
        let robot = |x: f64, y: f64, dx: f64, dy: f64| RobotSeen {
            map: 0,
            x,
            y,
            body: Body::Rect(OrientedRect::new(point(x, y), point(dx, dy), 0.485, 0.285)),
            moving: false,
            field: None,
        };
        let robots = [
            robot(12.5, 40.0, 0.791285001392, 0.611447501076),
            robot(12.5, 41.6, 0.0, 1.0),
        ];
        // (the line of the run is cut short at its start)
        let walked = 26.307418760208 - 21.601363066118;
        let mut person = Person {
            number: 1,
            outside: false,
            line,
            walked,
            side: -0.127279220614,
            stood: 0.0,
            far: 26.522565946466 - 21.601363066118,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..600 {
            advance(&walk, &mut person, 0.05, &robots, &mut waited);
        }
        assert_eq!(person.walked, person.line.length(), "side {}", person.side);
        // (not at once: only after they have waited)
        assert!(waited.longest >= 60, "waited {} steps", waited.longest);
    }

    /// One who goes over the same way again is waiting, though they move.
    #[test]
    fn the_way_gone_over_again_counts_as_waiting() {
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            per_hour: 1.0,
            speed: 1.0,
            stand: 0.0,
            diameter: 0.5,
            width: 0.5,
        };
        let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        // at 1 m, having been at 2 m: ten steps of 0.1 m to get there again
        let mut person = Person {
            number: 1,
            outside: false,
            line: walk.route.clone(),
            walked: 1.0,
            side: 0.0,
            stood: 0.0,
            far: 2.0,
            waiting: 0,
            way: Vec::new(),
        };
        let mut waited = Waited::default();
        for _ in 0..30 {
            advance(&walk, &mut person, 0.1, &[], &mut waited);
        }
        assert_eq!((waited.ticks, waited.longest, person.waiting), (10, 10, 0));
    }
}
