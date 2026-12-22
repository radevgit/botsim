//! People who walk set routes on a floor. A walk is a line of points, its route;
//! people arrive at its start at random times (exponential gaps, at the walk's
//! rate per hour), follow it at the walk's speed, stand at its end for their
//! standing time, and are gone. Each one draws their standing time when they
//! arrive, evenly between the walk's least and most (assumed); with both the
//! same, all stand as long.
//!
//! A walk with chairs or standing places is a visit: at the route's end each one
//! takes the nearest free chair, or with none the nearest free standing place,
//! goes straight to it, stays there for the standing time, goes back to the
//! route and walks it the other way. They are gone at its start. With no place
//! free they turn back at once. A place is taken from when it is chosen until
//! they leave it, for all walks of the floor. This is counted.
//!
//! A walk with a ride goes on by lift: its route ends at a lift, and after the
//! ride its people are on another floor, walk the ride's route and do there what
//! is said above for the end of a route; on a visit they come back down the same
//! way. Near the lift each one takes a free spot round its door, at least 1 m
//! from it, and waits there until it is their turn to get in (assumed; see
//! `cabin.rs`). One whom other people keep from the door or from their spot for
//! 2 s waits where they are. In the cabin they are on no floor.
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
//! And to each other (the rules are assumed):
//!
//! - A person does not step into another person. One who is in another already
//!   may only go away from them.
//! - They step around a person ahead, inside the walk's width. Where left and
//!   right are equally good, each goes to their own right.
//! - With no room inside the width they wait. One who has got no farther for 3 s
//!   takes any free way round, also outside the width.
//! - One held by people for 3 s with no way round walks through them until they
//!   are clear (and so does one still held 3 s later, whose way round got them
//!   nowhere). People walked through are not held by it. This is counted.
//! - One who stands at the end of a walk that is no visit is not in anyone's
//!   way: others walk through them and stand where they stand.
//! - A person appears beside those at the start of their line: inside the width,
//!   and after 3 s farther out.
//!
//! The robots' side is in the simulator (`botsim-sim`): their protective field
//! stops for people, and they cannot tell a person from any other thing on their
//! line. Obstacles and doors do not exist for people.
//!
//! Walls exist where the site names them ([`crate::Crowd::add_wall`]): nobody
//! steps through one, beside their line, on a way round or through people. Where
//! a piece of a route goes through a wall they take the shortest way round that
//! keeps clear of the walls, found when the walk is added; a route with no way
//! round is refused. A chair behind a wall is not taken, and one with a robot
//! and walls all around waits.

use std::collections::{HashMap, VecDeque};

use botsim_model::collision::{Body, overlap};
use botsim_model::random::Rng;
use botsim_model::safety::Field;
use togo::prelude::{Circle, OrientedRect, point};

use crate::index::{Area, Grid};
use crate::walls::{self, Walls};
use crate::{Floor, Placed, route};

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
/// Nobody waits for a lift nearer its door than this, metres (assumed).
const DOOR_CLEAR: f64 = 1.0;
/// Nobody waits for a lift nearer than this to the way people take to or from
/// its door, metres (assumed).
const WAY_CLEAR: f64 = 1.0;
/// That way is kept clear for this far from the door, metres (assumed).
pub(crate) const WAY_LENGTH: f64 = 6.0;
/// At this distance from the door a person looks for a spot to wait on, metres
/// (assumed).
const NEAR_LIFT: f64 = 3.0;
/// The farthest from the door a person whom others keep from it waits where they
/// are, metres (assumed).
const LIFT_QUEUE: f64 = 8.0;
/// A person kept from a lift by others for this long waits where they are,
/// seconds (assumed; shorter than [`LOOK_ROUND_AFTER`], so that they do not walk
/// through those who wait).
const WAIT_HERE_AFTER: f64 = 2.0;
/// The most rings of waiting spots round a door.
const SPOT_RINGS: u32 = 12;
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
    /// Seconds a person stands at the last point before they are gone, or sits
    /// or stands at their place on a visit: the least and the most. Each one
    /// draws their own, evenly between the two (assumed).
    pub stand: (f64, f64),
    /// The size of a person, metres.
    pub diameter: f64,
    /// The width people keep inside, around the route, metres: at least
    /// `diameter`. A person leaves it only to get past a standing robot that
    /// leaves no room in it.
    pub width: f64,
    /// Chairs, `(x, y)` in metres, for those who get to the end of the route.
    pub seats: Vec<(f64, f64)>,
    /// Where they stand when no chair is free. With no chair and no standing
    /// place, people stand at the end of the route and are gone from there.
    pub standing_places: Vec<(f64, f64)>,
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
    pub field: Option<Field>,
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

/// How long people waited, apart by what kept them.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Waited {
    pub(crate) robots: Tally,
    pub(crate) people: Tally,
    /// Times a person began to walk through others.
    pub(crate) squeezes: u64,
    /// Visits that got to a chair, to a standing place, or found neither free.
    pub(crate) sat: u64,
    pub(crate) stood: u64,
    pub(crate) turned_back: u64,
}

/// The part of a visit a person is on. A walk without places has only the first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Leg {
    /// Along the route to its end.
    Out,
    /// From the route's end to their place.
    ToPlace,
    /// Sitting or standing there.
    At,
    /// Back to the route.
    FromPlace,
    /// Along the route to its start.
    Back,
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Tally {
    /// Steps, all people added up.
    pub(crate) ticks: u64,
    /// The most steps of one person in one unbroken wait.
    pub(crate) longest: u64,
}

/// What keeps a person from going somewhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum By {
    Robot,
    Person,
    Wall,
}

/// No person's place on the floor.
const NOBODY: usize = usize::MAX;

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
    /// The straight line from `a` to `b`, a very short one if they are the same.
    fn straight(a: (f64, f64), b: (f64, f64)) -> Line {
        let same = (b.0 - a.0).hypot(b.1 - a.1) < 1e-3;
        let b = if same { (a.0 + 1e-3, a.1) } else { b };
        Line::new(vec![a, b], vec![0.0, 0.0])
    }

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

    /// The distance along the line of its first point beyond `distance`; the
    /// line's length if there is none.
    fn next_point(&self, distance: f64) -> f64 {
        let k = self.along.partition_point(|&a| a <= distance + 1e-9);
        self.along.get(k).copied().unwrap_or(self.length())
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

    /// The move from `at` to `to`, both (metres along, metres to the left), cut
    /// short where it would be longer than `most` on the floor: beside the line,
    /// at a bend of it, a move is longer than along it.
    fn cut(&self, at: (f64, f64), to: (f64, f64), most: f64) -> (f64, f64) {
        let from = self.beside(at.0, at.1);
        let short = |(walked, side): (f64, f64)| {
            let there = self.beside(walked, side);
            (there.0 - from.0).hypot(there.1 - from.1) <= most + 1e-12
        };
        if short(to) {
            return to;
        }
        let part = |share: f64| (at.0 + (to.0 - at.0) * share, at.1 + (to.1 - at.1) * share);
        // the longest share of the move that is short enough, by halving
        let (mut least, mut over) = (0.0, 1.0);
        for _ in 0..40 {
            let middle = (least + over) / 2.0;
            if short(part(middle)) {
                least = middle;
            } else {
                over = middle;
            }
        }
        part(least)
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
    /// Seconds they stand there, or at their place on a visit.
    stand: f64,
    /// The farthest along their line they have been, metres.
    far: f64,
    /// Steps they have waited without a break: steps that did not take them
    /// farther than that.
    waiting: u64,
    /// Of those steps, the ones for robots and the ones for people.
    of_robots: u64,
    of_people: u64,
    /// What last kept them from a move was a person, not a robot.
    by_people: bool,
    /// Their place among the people of their floor.
    slot: usize,
    /// They walk through people until they are clear of them.
    squeezing: bool,
    /// The way round they are on, see [`Walk::way_round`]; empty if on none.
    way: Vec<(f64, f64)>,
    leg: Leg,
    /// The line they walk back, on a visit.
    back: Option<Line>,
    /// The place they have taken, and whether it is a chair.
    place: Option<((f64, f64), bool)>,
    ride: Ride,
}

/// Where one who is to ride is with it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Stage {
    /// Not at a lift.
    #[default]
    Away,
    /// On their way to the spot they wait on.
    ToSpot,
    Waiting,
    /// On their way in through the open door.
    Entering,
    /// In the cabin, on no floor.
    Inside,
    /// At their floor, getting out.
    Leaving,
}

/// One whom a lift is to look at.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Rider {
    /// Their place among the people of their walk.
    pub(crate) index: usize,
    pub(crate) stage: Stage,
    /// The floor they are on; in the cabin, the one they go to.
    pub(crate) map: usize,
    /// When they began to wait, seconds.
    pub(crate) since: f64,
}

/// Where a person of a walk with a ride is, and what is ahead of them.
#[derive(Debug, Clone, Default)]
struct Ride {
    /// They are on the floor the ride goes to.
    upstairs: bool,
    stage: Stage,
    /// When they began to wait for this ride, seconds.
    since: Option<f64>,
    /// The waiting spot they have.
    spot: Option<(f64, f64)>,
    /// Their line on the other floor, until they have ridden there.
    up: Option<Line>,
    /// Their line back on the walk's own floor, until they have ridden down.
    down: Option<Line>,
}

/// The part of a walk on the floor its ride goes to.
#[derive(Debug, Clone)]
struct Upper {
    map: usize,
    route: Line,
    back_route: Option<Line>,
    /// The lift they ride, as the crowd numbers them.
    lift: usize,
}

/// The floors of the site and the robots on them.
pub(crate) struct Site<'a> {
    pub(crate) robots: &'a [RobotSeen],
    /// The robots' index of each floor that has one.
    pub(crate) grids: &'a HashMap<usize, Grid>,
    /// One with no robot.
    pub(crate) none: &'a Grid,
    /// The floor whose door is open, of each lift people ride.
    pub(crate) open: &'a [Option<usize>],
    pub(crate) floors: &'a mut HashMap<usize, Floor>,
}

impl Person {
    /// Walk `line` from its start.
    fn set_line(&mut self, line: Line) {
        self.line = line;
        (self.walked, self.side, self.far) = (0.0, 0.0, 0.0);
        (self.waiting, self.of_robots, self.of_people) = (0, 0, 0);
        self.way.clear();
    }
}

#[derive(Debug, Clone)]
pub(crate) struct Walk {
    id: String,
    map: usize,
    route: Line,
    speed: f64,
    /// The least and the most seconds a person stands.
    stand: (f64, f64),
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
    /// For how long each one stands (only drawn from when the least and the
    /// most differ, so a walk with one standing time draws as before).
    stand_rng: Rng,
    /// Simulated time of the next arrival, seconds.
    next_arrival: f64,
    arrived: u64,
    people: Vec<Person>,
    seats: Vec<(f64, f64)>,
    standing_places: Vec<(f64, f64)>,
    /// The route from its end to its start, for a walk with places.
    back_route: Option<Line>,
    /// With a ride: `route` ends at a lift, and this goes on from the other.
    upper: Option<Upper>,
}

/// Do `points` make a route: at least two, finite, no two in a row the same?
pub(crate) fn is_route(points: &[(f64, f64)]) -> bool {
    // (a point that is not finite gives a piece that is not)
    points.len() >= 2
        && points.windows(2).all(|pair| {
            let piece = (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
            piece.is_finite() && piece > 0.0
        })
}

/// The line of `points` as it is.
fn route_of(points: &[(f64, f64)]) -> Line {
    Line::new(points.to_vec(), vec![0.0; points.len()])
}

/// The line of `points` from the last to the first.
fn reversed(points: &[(f64, f64)]) -> Line {
    let points: Vec<_> = points.iter().rev().copied().collect();
    let off = vec![0.0; points.len()];
    Line::new(points, off)
}

impl Walk {
    /// The walk of `spec` on the floor `map`, with its first arrival after `now`
    /// (seconds). `None` if a number of `spec` is wrong.
    pub(crate) fn new(seed: u64, spec: &WalkSpec, map: usize, now: f64) -> Option<Walk> {
        if !is_route(&spec.points) {
            return None;
        }
        let route = route_of(&spec.points);
        let length = route.length();
        let good = spec.per_hour > 0.0
            && spec.per_hour <= MAX_PER_HOUR
            && spec.speed.is_finite()
            && spec.speed > 0.0
            && (length / spec.speed).is_finite()
            && spec.stand.0.is_finite()
            && spec.stand.1.is_finite()
            && spec.stand.0 >= 0.0
            && spec.stand.0 <= spec.stand.1
            && spec.diameter.is_finite()
            && spec.diameter > 0.0
            && spec.width.is_finite()
            && spec.width >= spec.diameter
            && spec
                .seats
                .iter()
                .chain(&spec.standing_places)
                .all(|p| p.0.is_finite() && p.1.is_finite());
        if !good {
            return None;
        }
        let visit = !(spec.seats.is_empty() && spec.standing_places.is_empty());
        let back_route = visit.then(|| reversed(&spec.points));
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
            stand_rng: Rng::stream(seed, &format!("stands-of-people-{}", spec.id)),
            next_arrival: now,
            arrived: 0,
            people: Vec::new(),
            seats: spec.seats.clone(),
            standing_places: spec.standing_places.clone(),
            back_route,
            upper: None,
        };
        walk.next_arrival += walk.gap();
        Some(walk)
    }

    /// Let the walk go on by the lift `lift`, along `points` on the floor `map`.
    /// `false` if a number is wrong or the walk has a ride already.
    pub(crate) fn set_ride(&mut self, map: usize, points: &[(f64, f64)], lift: usize) -> bool {
        let good = self.upper.is_none()
            && is_route(points)
            && (route_of(points).length() / self.speed).is_finite();
        if good {
            self.upper = Some(Upper {
                map,
                route: route_of(points),
                back_route: self.back_route.is_some().then(|| reversed(points)),
                lift,
            });
        }
        good
    }

    /// The floor `p` is on.
    fn map_of(&self, p: &Person) -> usize {
        match &self.upper {
            Some(upper) if p.ride.upstairs => upper.map,
            _ => self.map,
        }
    }

    pub(crate) fn id(&self) -> &str {
        &self.id
    }

    /// The radius of its people, metres.
    pub(crate) fn radius(&self) -> f64 {
        self.radius
    }

    /// The floor the walk starts on.
    pub(crate) fn map(&self) -> usize {
        self.map
    }

    /// The points of the walk's route on the floor it starts on.
    pub(crate) fn route_points(&self) -> &[(f64, f64)] {
        &self.route.points
    }

    /// The lift its people ride, as the crowd numbers them.
    pub(crate) fn lift(&self) -> Option<usize> {
        self.upper.as_ref().map(|u| u.lift)
    }

    /// Those who wait for the lift or are in it, and those on the way in or out.
    pub(crate) fn riders(&self) -> impl Iterator<Item = Rider> + '_ {
        let at_lift = |p: &Person| !matches!(p.ride.stage, Stage::Away | Stage::ToSpot);
        self.people
            .iter()
            .enumerate()
            .filter(move |(_, p)| at_lift(p))
            .map(|(index, p)| Rider {
                index,
                stage: p.ride.stage,
                map: self.map_of(p),
                since: p.ride.since.unwrap_or(0.0),
            })
    }

    /// The person at `index`, who waits on the floor `floor`, goes in through
    /// the open door.
    pub(crate) fn go_in(&mut self, index: usize, floor: &mut Floor) {
        let Some(door) = self.people.get(index).and_then(|p| self.door_of(p)) else {
            return;
        };
        let radius = self.radius;
        if let Some(p) = self.people.get_mut(index) {
            Walk::leave_spot(p, floor);
            let here = p.line.beside(p.walked, p.side);
            // (round a wall, if one is between them and the door from here)
            let way = route::round(&floor.walls, &[here, door], radius).filter(|w| is_route(w));
            p.set_line(way.map_or_else(|| Line::straight(here, door), |w| route_of(&w)));
            p.ride.stage = Stage::Entering;
        }
    }

    /// The person at `index`, in the cabin, gets out.
    pub(crate) fn go_out(&mut self, index: usize) {
        if let Some(p) = self.people.get_mut(index) {
            p.ride.stage = Stage::Leaving;
        }
    }

    /// The door of the lift that `p` is to ride next, on their floor.
    fn door_of(&self, p: &Person) -> Option<(f64, f64)> {
        let upper = self.upper.as_ref()?;
        let route = match p.leg {
            Leg::Out if p.ride.up.is_some() => &self.route,
            // (the start of the way back down is where they stood or sat)
            Leg::Back if p.ride.down.is_some() => upper.back_route.as_ref()?,
            _ => return None,
        };
        Some(route.at(route.length()))
    }

    fn leave_spot(p: &mut Person, floor: &mut Floor) {
        if let Some(at) = p.ride.spot.take()
            && let Some(k) = floor.taken.iter().position(|&t| t == at)
        {
            floor.taken.swap_remove(k);
        }
    }

    /// A free spot to wait on round the `door`, for one at `here`: on the nearest
    /// ring round the door that has one, the one nearest to them.
    fn waiting_spot(
        &self,
        door: (f64, f64),
        here: (f64, f64),
        floor: &Floor,
    ) -> Option<(f64, f64)> {
        // a person's width, and a little room between two
        let apart = 2.0 * self.radius + 0.1;
        let free = |s: (f64, f64)| {
            floor
                .taken
                .iter()
                .all(|&t| (t.0 - s.0).hypot(t.1 - s.1) >= 2.0 * self.radius)
                && !floor.walls.between(door, s)
                && !floor.walls.between(here, s)
                && floor.walls.clearance(s, s, self.radius) >= self.radius
                && floor
                    .ways
                    .iter()
                    .all(|&(a, b)| walls::off(s, a, b) >= WAY_CLEAR)
        };
        (0..SPOT_RINGS).find_map(|ring| {
            let r = DOOR_CLEAR + f64::from(ring) * apart;
            // (a cast keeps a number that is out of range at the nearest end)
            let n = (std::f64::consts::TAU * r / apart) as u32;
            (0..n)
                .map(|k| {
                    let angle = std::f64::consts::TAU * f64::from(k) / f64::from(n);
                    (door.0 + r * angle.cos(), door.1 + r * angle.sin())
                })
                .filter(|&s| free(s))
                .min_by(|a, b| {
                    let far = |s: &(f64, f64)| (s.0 - here.0).hypot(s.1 - here.1);
                    far(a).total_cmp(&far(b))
                })
        })
    }

    /// One who rides next and comes near the lift takes a spot to wait on; one
    /// whom people keep from it waits where they are.
    fn to_lift(&self, p: &mut Person, now: f64, dt: f64, floor: &mut Floor) {
        if !matches!(p.ride.stage, Stage::Away | Stage::ToSpot) {
            return;
        }
        let Some(door) = self.door_of(p) else {
            return;
        };
        let here = p.line.beside(p.walked, p.side);
        let kept = p.waiting as f64 * dt >= WAIT_HERE_AFTER;
        if p.ride.stage == Stage::ToSpot {
            if kept {
                Walk::leave_spot(p, floor);
                Walk::wait(p, now);
            }
            return;
        }
        let far = (here.0 - door.0).hypot(here.1 - door.1);
        let sight = far <= LIFT_QUEUE && !floor.walls.between(here, door);
        if sight
            && far <= NEAR_LIFT
            && let Some(spot) = self.waiting_spot(door, here, floor)
        {
            floor.taken.push(spot);
            p.ride.spot = Some(spot);
            p.ride.since.get_or_insert(now);
            p.set_line(Line::straight(here, spot));
            p.ride.stage = Stage::ToSpot;
        } else if p.walked >= p.line.length() || (sight && kept && p.by_people) {
            // at the door with no spot to be had, or kept from it
            Walk::wait(p, now);
        }
    }

    /// Stand and wait for the lift.
    fn wait(p: &mut Person, now: f64) {
        p.ride.stage = Stage::Waiting;
        p.ride.since.get_or_insert(now);
        (p.waiting, p.of_robots, p.of_people) = (0, 0, 0);
        p.squeezing = false;
        p.way.clear();
    }

    /// Seconds until the arrival after this one.
    fn gap(&mut self) -> f64 {
        // `next_f64` is below 1, so the logarithm is of a number above 0
        -(1.0 - self.rng.next_f64()).ln() * self.mean_gap
    }

    /// The standing time of one who arrives.
    fn stand_time(&mut self) -> f64 {
        let (least, most) = self.stand;
        if least < most {
            least + self.stand_rng.next_f64() * (most - least)
        } else {
            least
        }
    }

    /// The line of the next person: beside `route`, on one side of it, with a
    /// crossing to the other side now and then. The route itself where that
    /// would go through one of the `walls`.
    fn own_line(&mut self, route: &Line, walls: &Walls) -> Line {
        if self.reach <= 0.0 {
            return route.clone();
        }
        let length = route.length();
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
        let line = route.shifted(&offsets);
        if walls.across(&line.points) {
            route.clone()
        } else {
            line
        }
    }

    /// The nearest free chair to `here`, else the nearest free standing place,
    /// and whether it is a chair. `floor` has the places others have; one with a
    /// wall between it and `here`, or `back`, where the way back starts, is none
    /// for them.
    fn free_place(
        &self,
        here: (f64, f64),
        back: (f64, f64),
        floor: &Floor,
    ) -> Option<((f64, f64), bool)> {
        let apart = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        let nearest = |places: &[(f64, f64)]| {
            places
                .iter()
                .copied()
                .filter(|&c| {
                    floor
                        .taken
                        .iter()
                        .all(|&t| apart(t, c) >= 2.0 * self.radius)
                })
                .filter(|&c| !floor.walls.between(here, c) && !floor.walls.between(c, back))
                .min_by(|&a, &b| apart(a, here).total_cmp(&apart(b, here)))
        };
        let seat = nearest(&self.seats).map(|c| (c, true));
        seat.or_else(|| nearest(&self.standing_places).map(|c| (c, false)))
    }

    /// Where the way back of `p` starts.
    fn way_back_from(p: &Person) -> (f64, f64) {
        p.back.as_ref().map_or((0.0, 0.0), |back| back.at(0.0))
    }

    /// Go straight from where they are to the start of the way back.
    fn head_back(p: &mut Person, here: (f64, f64)) {
        p.set_line(Line::straight(here, Walk::way_back_from(p)));
        p.leg = Leg::FromPlace;
    }

    /// Into the cabin, to get out at the start of `line`.
    fn take_lift(p: &mut Person, line: Line) {
        p.set_line(line);
        p.ride.upstairs = !p.ride.upstairs;
        p.ride.stage = Stage::Inside;
        p.outside = true;
        p.squeezing = false;
        p.stood = 0.0;
    }

    /// One who is at the end of their line gets into the lift, or waits for it,
    /// or on a visit goes on to the next part. `open` is the floor whose door
    /// their lift has open.
    fn next_leg(
        &self,
        p: &mut Person,
        now: f64,
        open: Option<usize>,
        floor: &mut Floor,
        waited: &mut Waited,
    ) {
        if p.walked < p.line.length() {
            return;
        }
        if self.door_of(p).is_some() {
            match p.ride.stage {
                Stage::Entering if open == Some(self.map_of(p)) => {
                    let ahead = match p.leg {
                        Leg::Out => p.ride.up.take(),
                        _ => p.ride.down.take(),
                    };
                    if let Some(line) = ahead {
                        Walk::take_lift(p, line);
                    }
                }
                // the door has closed before them: to a spot again
                Stage::Entering => p.ride.stage = Stage::Away,
                Stage::ToSpot => Walk::wait(p, now),
                // (see `to_lift`, which gives one who is Away a spot first)
                Stage::Away | Stage::Waiting | Stage::Inside | Stage::Leaving => {}
            }
            return;
        }
        if self.back_route.is_none() {
            return;
        }
        let here = p.line.beside(p.walked, p.side);
        match p.leg {
            Leg::Out => {
                if let Some((at, chair)) = self.free_place(here, Walk::way_back_from(p), floor) {
                    floor.taken.push(at);
                    p.place = Some((at, chair));
                    p.set_line(Line::straight(here, at));
                    p.leg = Leg::ToPlace;
                } else {
                    waited.turned_back += 1;
                    Walk::head_back(p, here);
                }
            }
            Leg::ToPlace => {
                if let Some((_, chair)) = p.place {
                    waited.sat += u64::from(chair);
                    waited.stood += u64::from(!chair);
                }
                p.leg = Leg::At;
            }
            Leg::At if p.stood >= p.stand => {
                if let Some((at, _)) = p.place.take()
                    && let Some(k) = floor.taken.iter().position(|&t| t == at)
                {
                    floor.taken.swap_remove(k);
                }
                Walk::head_back(p, here);
            }
            // (only from the start of the way back itself, not from beside it)
            Leg::FromPlace if p.side == 0.0 => {
                if let Some(back) = p.back.take() {
                    p.set_line(back);
                }
                p.leg = Leg::Back;
            }
            Leg::At | Leg::FromPlace | Leg::Back => {}
        }
    }

    /// Has `p` left?
    fn gone(&self, p: &Person) -> bool {
        let done = p.walked >= p.line.length();
        match self.back_route {
            Some(_) => done && p.leg == Leg::Back && p.ride.down.is_none(),
            None => done && p.stood >= p.stand && p.ride.up.is_none(),
        }
    }

    /// One step of a visit at the end of a straight line, to the place or back
    /// from it: the rest of the way to its last point, for one who got there
    /// beside it, then sitting or standing if it is the place. With a robot in
    /// that rest of the way they stay where they are at the place, and come
    /// back to the route by a new line, which goes past robots.
    fn arrive(&self, p: &mut Person, dt: f64, step: f64, robots: Robots, floor: &Floor) {
        if p.side != 0.0 {
            let side = p.side - p.side.clamp(-step, step);
            let from = p.line.beside(p.walked, p.side);
            let to = p.line.beside(p.walked, side);
            if self.free_of_robots(from, to, robots) && !floor.walls.between(from, to) {
                p.side = side;
                return;
            }
            if p.leg == Leg::FromPlace {
                p.set_line(Line::straight(from, Walk::way_back_from(p)));
                return;
            }
        }
        if p.leg == Leg::At {
            p.squeezing = false;
            p.stood += dt;
        }
    }

    /// One step of `dt` seconds that ends at `now`, with the robots and the
    /// people on the floors of `site`, among whom this walk is the `index`th of
    /// the crowd; the waiting is added to `waited`.
    pub(crate) fn step(
        &mut self,
        now: f64,
        dt: f64,
        site: &mut Site,
        index: usize,
        waited: &mut Waited,
    ) {
        let long = (LOOK_ROUND_AFTER / dt).ceil() as u64;
        // the people are taken out so that `self` can be asked about the line
        let mut people = std::mem::take(&mut self.people);
        for p in &mut people {
            // (in the lift, or waiting for it: nothing to do)
            if matches!(p.ride.stage, Stage::Inside | Stage::Waiting) {
                continue;
            }
            let map = self.map_of(p);
            let robots = Robots {
                list: site.robots,
                grid: site.grids.get(&map).unwrap_or(site.none),
            };
            let floor = site.floors.entry(map).or_default();
            if p.outside {
                match self.may_appear(&p.line, p.waiting >= long, robots, floor) {
                    Ok((side, squeezing)) => {
                        p.outside = false;
                        // (out of the lift: done with this ride)
                        p.ride.stage = Stage::Away;
                        p.ride.since = None;
                        p.side = side;
                        p.squeezing = squeezing;
                        waited.squeezes += u64::from(squeezing);
                        (p.waiting, p.of_robots, p.of_people) = (0, 0, 0);
                        self.put(p, index, floor);
                    }
                    Err(by) => {
                        p.by_people = by == By::Person;
                        count_wait(p, waited);
                    }
                }
            } else {
                self.advance(p, dt, robots, floor, waited);
                let open = self.lift().and_then(|l| *site.open.get(l)?);
                self.next_leg(p, now, open, floor, waited);
                self.to_lift(p, now, dt, floor);
                // (not one who has just got into the lift)
                if !p.outside {
                    floor.move_to(p.slot, p.line.beside(p.walked, p.side), p.squeezing);
                    if self.stands_at_end(p) {
                        floor.stands(p.slot);
                    }
                }
            }
        }
        while self.next_arrival <= now {
            self.arrived += 1;
            let robots = Robots {
                list: site.robots,
                grid: site.grids.get(&self.map).unwrap_or(site.none),
            };
            let walls = site.floors.entry(self.map).or_default().walls.clone();
            let route = self.route.clone();
            let line = self.own_line(&route, &walls);
            let mut back = self.back_route.clone().map(|r| self.own_line(&r, &walls));
            let mut ride = Ride::default();
            if let Some(upper) = self.upper.clone() {
                let walls = site.floors.entry(upper.map).or_default().walls.clone();
                ride.up = Some(self.own_line(&upper.route, &walls));
                ride.down = back;
                back = upper.back_route.map(|r| self.own_line(&r, &walls));
            }
            let floor = site.floors.entry(self.map).or_default();
            let free = self.may_appear(&line, false, robots, floor);
            let stand = self.stand_time();
            let mut p = Person {
                number: self.arrived,
                outside: free.is_err(),
                line,
                walked: 0.0,
                side: free.map_or(0.0, |(side, _)| side),
                stood: 0.0,
                stand,
                far: 0.0,
                waiting: 0,
                of_robots: 0,
                of_people: 0,
                by_people: free == Err(By::Person),
                slot: NOBODY,
                squeezing: false,
                way: Vec::new(),
                leg: Leg::Out,
                back,
                place: None,
                ride,
            };
            if free.is_ok() {
                // the part of the step after their arrival, if nobody is there
                let since = (now - self.next_arrival) * self.speed;
                let on = since.min(p.line.length());
                let (from, to) = (p.line.beside(0.0, p.side), p.line.beside(on, p.side));
                if self.free_of_people(from, to, floor, NOBODY) {
                    p.walked = on;
                    p.far = on;
                }
                self.put(&mut p, index, floor);
            } else {
                count_wait(&mut p, waited);
            }
            people.push(p);
            self.next_arrival += self.gap();
        }
        people.retain(|p| !self.gone(p));
        self.people = people;
    }

    /// Put `p` among the people of the floor, where they are now.
    fn put(&self, p: &mut Person, index: usize, floor: &mut Floor) {
        let (x, y) = p.line.beside(p.walked, p.side);
        p.slot = floor.add(Placed {
            walk: index,
            number: p.number,
            x,
            y,
            radius: self.radius,
            squeezing: p.squeezing,
            standing: self.stands_at_end(p),
        });
    }

    /// Would a person of this walk at `at`, whose place on the floor is `me`, be
    /// in another person?
    fn touches(&self, (x, y): (f64, f64), floor: &Floor, me: usize) -> bool {
        floor.any_near((x, y), self.radius, me, |o| {
            (x - o.x).hypot(y - o.y) < self.radius + o.radius
        })
    }

    /// Note where the people of this walk, the `index`th of the crowd, are.
    pub(crate) fn place(&mut self, index: usize, floors: &mut HashMap<usize, Floor>) {
        let mut people = std::mem::take(&mut self.people);
        for p in people.iter_mut().filter(|p| !p.outside) {
            self.put(p, index, floors.entry(self.map_of(p)).or_default());
        }
        self.people = people;
    }

    /// How far beside the start of their line a person can appear now, and
    /// whether they walk through people from there: beside a robot that stands
    /// there, and not at all while a moving one's field is there; beside the
    /// people there, inside the walk's width or, for one who has waited `long`,
    /// farther out, and with no spot at all among them. If they cannot appear,
    /// what keeps them.
    fn may_appear(
        &self,
        line: &Line,
        long: bool,
        robots: Robots,
        floor: &Floor,
    ) -> Result<(f64, bool), By> {
        let side = self.side_for(line, 0.0, 0.0, 0.0, robots, floor, NOBODY);
        // (never on the other side of a wall from their line)
        let walled = |s: f64| self.behind_wall(line, 0.0, s, floor);
        let side = if walled(side) { 0.0 } else { side };
        let of_robot = |s: f64| {
            let at = self.circle(line.beside(0.0, s));
            robots.any(at.bounds(), |r| {
                overlap(&at, &r.body) || r.field.as_ref().is_some_and(|f| f.overlaps(&at))
            })
        };
        if of_robot(side) {
            return Err(By::Robot);
        }
        let of_person = |s: f64| self.touches(line.beside(0.0, s), floor, NOBODY);
        if !of_person(side) {
            return Ok((side, false));
        }
        let own = line.off_at(0.0);
        let (least, most) = if long {
            (-BEYOND, BEYOND)
        } else {
            (-self.reach - own, self.reach - own)
        };
        match places(side, least, most, -1.0).find(|&s| !walled(s) && !of_robot(s) && !of_person(s))
        {
            Some(s) => Ok((s, false)),
            None if long => Ok((side, true)),
            None => Err(By::Person),
        }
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

    /// Is there a wall between a person at `walked`, `side` from their line, and
    /// the line there? There they would go on along it on the far side of the
    /// wall, and never get to its end.
    fn behind_wall(&self, line: &Line, walked: f64, side: f64, floor: &Floor) -> bool {
        side != 0.0
            && floor
                .walls
                .between(line.beside(walked, 0.0), line.beside(walked, side))
    }

    /// What keeps a person at `from`, whose place on the floor is `me`, from
    /// going to `to`, if anything does.
    fn kept_by(
        &self,
        from: (f64, f64),
        to: (f64, f64),
        robots: Robots,
        floor: &Floor,
        me: usize,
    ) -> Option<By> {
        if !self.free_of_robots(from, to, robots) {
            Some(By::Robot)
        } else if !self.free_of_people(from, to, floor, me) {
            Some(By::Person)
        } else if floor.walls.between(from, to) {
            Some(By::Wall)
        } else {
            None
        }
    }

    /// Not into another person; one who is in one already may only go away, and
    /// is not held at all by one who walks through them.
    fn free_of_people(&self, from: (f64, f64), to: (f64, f64), floor: &Floor, me: usize) -> bool {
        !floor.any_near(to, self.radius, me, |o| {
            let apart = |a: (f64, f64)| (a.0 - o.x).hypot(a.1 - o.y);
            let near = self.radius + o.radius;
            let within = apart(from) < near;
            apart(to) < near && !(within && (o.squeezing || apart(to) > apart(from)))
        })
    }

    /// May a person at `from` go to `to`, as far as the robots are concerned? Not
    /// into a robot's body or a moving robot's field. One who is in either
    /// already may only go away from that robot: walking on towards one that
    /// brakes would take them into it.
    fn free_of_robots(&self, from: (f64, f64), to: (f64, f64), robots: Robots) -> bool {
        let (here, there) = (self.circle(from), self.circle(to));
        // (only a robot that reaches to where they go can forbid it)
        !robots.any(there.bounds(), |r| {
            let away = || (to.0 - r.x).hypot(to.1 - r.y) > (from.0 - r.x).hypot(from.1 - r.y);
            // (the field as a whole: not out of one part of it and into the next)
            let may = |into: bool, here: bool| !into || (here && away());
            !(may(overlap(&there, &r.body), overlap(&here, &r.body))
                && r.field
                    .as_ref()
                    .is_none_or(|f| may(f.overlaps(&there), f.overlaps(&here))))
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
    /// `bodies` (standing robots, people)?
    fn is_clear(&self, line: &Line, walked: f64, s: f64, step: f64, bodies: &[Body]) -> bool {
        let free_at = |d: f64, room: f64| {
            let (x, y) = line.beside(d, s);
            let there = Body::Circle(Circle::new(point(x, y), room));
            bodies.iter().all(|b| !overlap(&there, b))
        };
        let looks = (LOOK_AHEAD / LOOK_SPACING).round() as usize;
        // (the next step itself too: beside a corner it can be longer than the
        // places looked at are apart)
        (0..=looks).all(|k| free_at(walked + k as f64 * LOOK_SPACING, self.room()))
            && (step == 0.0 || free_at(walked + step, self.radius))
    }

    /// Can a person at `walked`, `side` from the line, go sideways to `s` past the
    /// `bodies`? (The whole way, not places along it: a corner that it grazes by
    /// very little would be missed from one place and met from the next, and they
    /// would flip between two ways past for good.)
    fn can_step_to(&self, line: &Line, walked: f64, side: f64, s: f64, bodies: &[Body]) -> bool {
        let way = self.swept(line.beside(walked, side), line.beside(walked, s));
        bodies.iter().all(|b| way.iter().all(|w| !overlap(w, b)))
    }

    /// A way round for a person who has got no farther for long: places
    /// (walked, side), each next to the one before, from where they are to
    /// [`LOOK_AHEAD`] past the farthest they have been, the next one last. Empty
    /// if there is none. ([`Self::side_for`] looks for one distance from the line
    /// to keep: beside a corner of the line, or between robots, there may be a
    /// way only by several, and they would try the same moves for good.)
    fn way_round(&self, p: &Person, step: f64, robots: Robots, floor: &Floor) -> Vec<(f64, f64)> {
        // (of two ways as short: to the left of a robot, to their right of a person)
        let turn = if p.by_people { -1 } else { 1 };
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
                let to = (at.0 + i, at.1 + j * turn);
                if to.0 < back || to.0 > ahead || to.1 < right || to.1 > left {
                    continue;
                }
                let (walked, side) = place(to);
                if !found.contains_key(&to)
                    && !self.behind_wall(&p.line, walked, side, floor)
                    && self
                        .kept_by(from, p.line.beside(walked, side), robots, floor, p.slot)
                        .is_none()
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
    fn go_round(&self, p: &mut Person, step: f64, robots: Robots, floor: &Floor) {
        let mut rest = step;
        while let Some(&(walked, side)) = p.way.last() {
            let (ahead, across) = (walked - p.walked, side - p.side);
            // (beside their line, at a bend of it, a move is longer on the floor)
            let (a, b) = (p.line.beside(p.walked, p.side), p.line.beside(walked, side));
            let far = ahead.hypot(across).max((b.0 - a.0).hypot(b.1 - a.1));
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
            let kept = self.kept_by(from, p.line.beside(to.0, to.1), robots, floor, p.slot);
            let behind = self.behind_wall(&p.line, to.0, to.1, floor);
            if let Some(by) = kept.or(behind.then_some(By::Wall)) {
                p.by_people = by == By::Person;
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
    /// should be: past the standing robots ([`Self::side_past_robots`]), and if a
    /// person ahead is in that way, at a distance inside the walk's width that is
    /// clear of both. With no such room it is as if the person were not there:
    /// they then wait behind them.
    #[allow(clippy::too_many_arguments)]
    fn side_for(
        &self,
        line: &Line,
        walked: f64,
        side: f64,
        step: f64,
        robots: Robots,
        floor: &Floor,
        me: usize,
    ) -> f64 {
        let past_robots = self.side_past_robots(line, walked, side, step, robots, floor);
        let (x, y) = line.beside(walked, side);
        let at = walked.clamp(0.0, line.length());
        let (dx, dy) = line.direction(line.end_of_piece(at));
        let aside = side.abs().max(past_robots.abs()).max(2.0 * self.reach);
        let sight = self.sight(aside, step);
        let here = line.at(walked);
        // the people ahead of them
        let people: Vec<Body> = floor
            .near(here, sight, me)
            .filter(|o| (o.x - x) * dx + (o.y - y) * dy > 0.0)
            .map(Placed::body)
            .collect();
        let clear = |bodies: &[Body], s| self.is_clear(line, walked, s, step, bodies);
        let can_step_to = |bodies: &[Body], s| self.can_step_to(line, walked, side, s, bodies);
        if people.is_empty()
            || (clear(&people, past_robots)
                && (past_robots == side || can_step_to(&people, past_robots)))
        {
            return past_robots;
        }
        let mut all = people;
        all.extend(robots.standing(here, sight).into_iter().map(|r| r.body));
        let own = line.off_at(walked);
        // (of two as near, the one to their right)
        places(side, -self.reach - own, self.reach - own, -1.0)
            .find(|&s| {
                !self.behind_wall(line, walked, s, floor) && clear(&all, s) && can_step_to(&all, s)
            })
            .unwrap_or(past_robots)
    }

    /// How far to the side of their line a person at `walked`, now `side` from it,
    /// should be to get past the standing robots ahead: 0 if the line is clear,
    /// else the clear distance that is nearest to where they are (at equal moves
    /// the one farther from the route). One inside the walk's width that they can
    /// step sideways to, else one farther out that they can: never one with a
    /// robot between, which they would wait for, for good. `side` if there is
    /// none within [`BEYOND`]. `step` is how far they go in one step.
    fn side_past_robots(
        &self,
        line: &Line,
        walked: f64,
        side: f64,
        step: f64,
        robots: Robots,
        floor: &Floor,
    ) -> f64 {
        let clear = |standing: &[Body], s| self.is_clear(line, walked, s, step, standing);
        let can_step_to = |standing: &[Body], s| self.can_step_to(line, walked, side, s, standing);
        let here = line.at(walked);
        let bodies = |sight: f64| -> Vec<Body> {
            let standing = robots.standing(here, sight);
            standing.into_iter().map(|r| r.body).collect()
        };
        // back to the line, unless there is a robot both ahead of them and between
        // them and the line
        let near = bodies(self.sight(side.abs(), step));
        if clear(&near, 0.0) && (clear(&near, side) || can_step_to(&near, 0.0)) {
            return 0.0;
        }
        // (`places` stays within `BEYOND`, or twice `reach` for a very wide walk)
        let farthest = BEYOND.max(2.0 * self.reach).max(side.abs());
        let standing = bodies(self.sight(farthest, step));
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
                let walled = self.behind_wall(line, walked, s, floor);
                if !walled && clear(&standing, s) && (!stepped || can_step_to(&standing, s)) {
                    return s;
                }
            }
        }
        side
    }

    /// One step of a person on the floor.
    fn advance(&self, p: &mut Person, dt: f64, robots: Robots, floor: &Floor, waited: &mut Waited) {
        let length = p.line.length();
        let step = self.speed * dt;
        if p.walked >= length {
            if matches!(p.leg, Leg::At | Leg::FromPlace) {
                self.arrive(p, dt, step, robots, floor);
            } else {
                p.squeezing = false;
                p.stood += dt;
            }
            return;
        }
        // one who has got no farther for long looks for a way round (and again
        // that long after, if there was none or they gave it up): only where a
        // standing robot or a person is, as nobody steps back for a moving robot
        let long = (LOOK_ROUND_AFTER / dt).ceil() as u64;
        // (one who walks through people does not look at them, but a robot can
        // hold them, so they look for a way round it)
        let nobody = Floor {
            walls: floor.walls.clone(),
            ..Floor::default()
        };
        if p.waiting > 0 && p.waiting.is_multiple_of(long.max(1)) {
            let among = if p.squeezing { &nobody } else { floor };
            if p.way.is_empty() {
                let sight = self.sight(p.side.abs(), step);
                let (x, y) = p.line.at(p.walked);
                let near = Body::Circle(Circle::new(point(x, y), sight));
                // (the index gives those that may be near, not only those that are)
                let standing = robots.standing((x, y), sight);
                let person = among.any_near((x, y), sight, p.slot, |o| {
                    (o.x - x).hypot(o.y - y) < sight + o.radius
                });
                if person || standing.iter().any(|r| overlap(&near, &r.body)) {
                    p.way = self.way_round(p, step, robots, among);
                }
            }
            // held by people with no way round, or still after one that did not
            // get them on
            if !p.squeezing && p.by_people && (p.way.is_empty() || p.waiting >= 2 * long) {
                p.squeezing = true;
                p.way.clear();
                waited.squeezes += 1;
            }
        }
        // (one on the way into the lift goes past those who wait)
        let through = p.squeezing || p.ride.stage == Stage::Entering;
        let among = if through { &nobody } else { floor };
        if p.way.is_empty() {
            self.walk_on(p, step, robots, among);
        } else {
            self.go_round(p, step, robots, among);
        }
        // not only standing: going only sideways, back, or over the same way
        // again is waiting too (the small part is for rounding)
        if p.walked > p.far + 1e-6 {
            p.far = p.walked;
            (p.waiting, p.of_robots, p.of_people) = (0, 0, 0);
            if p.squeezing && self.is_through(p, floor) {
                p.squeezing = false;
            }
        } else {
            count_wait(p, waited);
        }
    }

    /// Is one who walked through people clear of them: where they are, and for
    /// the length of a person ahead?
    fn is_through(&self, p: &Person, floor: &Floor) -> bool {
        [0.0, self.radius, 2.0 * self.radius].iter().all(|ahead| {
            let at = p.line.beside(p.walked + ahead, p.side);
            !self.touches(at, floor, p.slot)
        })
    }

    /// Does `p` stand at the end of a walk that is no visit? Others walk through
    /// them there.
    fn stands_at_end(&self, p: &Person) -> bool {
        self.back_route.is_none() && p.ride.up.is_none() && p.walked >= p.line.length()
    }

    /// One step of a person who is on their way: along their line, or past a
    /// standing robot.
    fn walk_on(&self, p: &mut Person, step: f64, robots: Robots, floor: &Floor) {
        let length = p.line.length();
        let from = p.line.beside(p.walked, p.side);
        let target = self.side_for(&p.line, p.walked, p.side, step, robots, floor, p.slot);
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
        // one inside the width who is to stay inside it does: their line moves
        // sideways under them while they step, which would take them out by that
        let inside =
            |walked: f64, side: f64| (p.line.off_at(walked) + side).abs() <= self.reach + 1e-9;
        let stays = inside(p.walked, p.side) && inside(p.walked, target);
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
        let (mut of_robot, mut of_person, mut of_wall) = (false, false, false);
        let mut moved = false;
        for &(ahead, across) in tries.iter().chain(out) {
            let mut to = ((p.walked + ahead).clamp(0.0, length), p.side + across);
            if stays {
                let own = p.line.off_at(to.0);
                to.1 = to.1.clamp(-self.reach - own, self.reach - own);
            }
            let (walked, side) = p.line.cut((p.walked, p.side), to, step);
            if (walked, side) == (p.walked, p.side) {
                continue;
            }
            let kept = self.kept_by(from, p.line.beside(walked, side), robots, floor, p.slot);
            let behind = self.behind_wall(&p.line, walked, side, floor);
            match kept.or(behind.then_some(By::Wall)) {
                None => {
                    (p.walked, p.side) = (walked, side);
                    moved = true;
                    break;
                }
                Some(By::Robot) => of_robot = true,
                Some(By::Person) => of_person = true,
                Some(By::Wall) => of_wall = true,
            }
        }
        // Held by a wall too: at a bend the straight step can cut the corner of
        // one that the line goes close by. Then back onto the line, or on it
        // only as far as its next point, so that nothing is cut.
        if !moved && of_wall {
            let to = if p.side != 0.0 {
                (p.walked, p.side - p.side.clamp(-step, step))
            } else {
                (p.line.next_point(p.walked).min(p.walked + step), 0.0)
            };
            if self
                .kept_by(from, p.line.beside(to.0, to.1), robots, floor, p.slot)
                .is_none()
            {
                (p.walked, p.side) = to;
            }
        }
        if of_robot || of_person {
            p.by_people = !of_robot;
        }
    }

    /// The people of this walk who are on the floor now.
    pub(crate) fn people(&self) -> impl Iterator<Item = PersonStatus> + '_ {
        self.people.iter().filter(|p| !p.outside).map(|p| {
            let (x, y) = p.line.beside(p.walked, p.side);
            PersonStatus {
                id: format!("{}-{}", self.id, p.number),
                map: self.map_of(p),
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
    let (of_wait, tally) = if p.by_people {
        (&mut p.of_people, &mut waited.people)
    } else {
        (&mut p.of_robots, &mut waited.robots)
    };
    *of_wait += 1;
    tally.ticks += 1;
    tally.longest = tally.longest.max(*of_wait);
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
    /// The most seconds of one person's wait without a break that were for
    /// robots.
    pub longest_wait_seconds: f64,
    /// As `waited_seconds`, for other people.
    pub waited_for_people_seconds: f64,
    /// As `longest_wait_seconds`, for other people.
    pub longest_wait_for_people_seconds: f64,
    /// Times a person held by people walked through them.
    pub squeezes: usize,
    /// People on a visit who got to a chair.
    pub sat: usize,
    /// Those who got to a standing place, with no chair free.
    pub stood: usize,
    /// Those who turned back with no place free.
    pub turned_back: usize,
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
        walk.advance(person, dt, robots, &Floor::default(), w);
    }

    /// One who waits where a wall is between them and the lift's door goes in
    /// round it.
    #[test]
    fn one_who_goes_in_goes_round_a_wall() {
        let mut floor = Floor::default();
        std::sync::Arc::make_mut(&mut floor.walls).add((2.0, -1.0), (2.0, 1.0));
        let spec = WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(0.0, 3.0), (4.0, 0.0)],
            per_hour: 1.0,
            speed: 1.2,
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 0.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
        };
        let mut walk = Walk::new(1, &spec, 0, 0.0).unwrap();
        assert!(walk.set_ride(1, &[(4.0, 0.0), (8.0, 0.0)], 0));
        walk.people.push(Person {
            number: 1,
            outside: false,
            line: route_of(&[(0.0, 0.0), (1.0, 0.0)]),
            walked: 0.0,
            side: 0.0,
            stood: 0.0,
            stand: 0.0,
            far: 0.0,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride {
                stage: Stage::Waiting,
                up: Some(route_of(&[(4.0, 0.0), (8.0, 0.0)])),
                ..Ride::default()
            },
        });
        walk.go_in(0, &mut floor);
        let line = &walk.people[0].line;
        assert!(!floor.walls.across(&line.points), "{:?}", line.points);
        assert_eq!(line.at(line.length()), (4.0, 0.0));
    }

    /// Walks along `lines`, each with one person at its start, all on one floor
    /// with the standing `robots`; `steps` steps of 0.05 s. The closest two
    /// came, and where the first one was then.
    fn meet(
        lines: &[[(f64, f64); 2]],
        width: f64,
        robots: &[RobotSeen],
        steps: usize,
    ) -> (Vec<Person>, f64, (f64, f64), Waited) {
        let mut floor = Floor::default();
        let mut walks: Vec<(Walk, Person)> = Vec::new();
        for (k, line) in lines.iter().enumerate() {
            let spec = WalkSpec {
                id: format!("w{k}"),
                map: "L1".into(),
                points: line.to_vec(),
                per_hour: 1.0,
                speed: 1.2,
                stand: (0.0, 0.0),
                diameter: 0.5,
                width,
                seats: Vec::new(),
                standing_places: Vec::new(),
            };
            let walk = Walk::new(1, &spec, 0, 0.0).unwrap();
            let mut person = Person {
                number: 1,
                outside: false,
                line: walk.route.clone(),
                walked: 0.0,
                side: 0.0,
                stood: 0.0,
                stand: 0.0,
                far: 0.0,
                waiting: 0,
                of_robots: 0,
                of_people: 0,
                by_people: false,
                slot: NOBODY,
                squeezing: false,
                way: Vec::new(),
                leg: Leg::Out,
                back: None,
                place: None,
                ride: Ride::default(),
            };
            walk.put(&mut person, k, &mut floor);
            walks.push((walk, person));
        }
        let mut grid = Grid::default();
        for (i, r) in (0..).zip(robots) {
            grid.insert(i, r.area());
        }
        let robots = Robots {
            list: robots,
            grid: &grid,
        };
        let (mut closest, mut first) = (f64::INFINITY, (0.0, 0.0));
        let mut waited = Waited::default();
        for _ in 0..steps {
            for (walk, person) in &mut walks {
                walk.advance(person, 0.05, robots, &floor, &mut waited);
                let at = person.line.beside(person.walked, person.side);
                floor.move_to(person.slot, at, person.squeezing);
            }
            let at: Vec<(f64, f64)> = floor.people.iter().map(|p| (p.x, p.y)).collect();
            for (i, a) in at.iter().enumerate() {
                for b in at.iter().skip(i + 1) {
                    let apart = (a.0 - b.0).hypot(a.1 - b.1);
                    if apart < closest {
                        (closest, first) = (apart, at[0]);
                    }
                }
            }
        }
        let people = walks.into_iter().map(|(_, p)| p).collect();
        (people, closest, first, waited)
    }

    #[test]
    fn two_who_meet_head_on_pass_each_to_their_right() {
        let lines = [[(0.0, 0.0), (10.0, 0.0)], [(10.0, 0.0), (0.0, 0.0)]];
        let (people, closest, first, waited) = meet(&lines, 2.5, &[], 400);
        assert!(closest >= 0.5 - 1e-9, "closest {closest}");
        // (the first walks towards +x: their right is -y)
        assert!(first.1 < 0.0, "{first:?}");
        for p in &people {
            assert_eq!(p.walked, p.line.length(), "side {}", p.side);
        }
        assert_eq!(waited.robots.ticks, 0);
    }

    #[test]
    fn with_no_room_they_wait_and_then_go_round() {
        let lines = [[(0.0, 0.0), (10.0, 0.0)], [(10.0, 0.0), (0.0, 0.0)]];
        let (people, closest, _, waited) = meet(&lines, 0.5, &[], 600);
        assert!(closest >= 0.5 - 1e-9, "closest {closest}");
        for p in &people {
            assert_eq!(p.walked, p.line.length(), "side {}", p.side);
        }
        // (3 s of waiting before the way round)
        assert!(waited.people.longest >= 60, "{waited:?}");
        assert_eq!(waited.robots.ticks, 0, "{waited:?}");
    }

    /// Between two long standing robots there is room for one only: two who meet
    /// there have no way round.
    #[test]
    fn two_who_cannot_get_past_each_other_walk_through() {
        let lines = [[(0.0, 0.0), (10.0, 0.0)], [(10.0, 0.0), (0.0, 0.0)]];
        let wall = |y: f64| RobotSeen {
            map: 0,
            x: 5.0,
            y,
            body: Body::Rect(OrientedRect::new(point(5.0, y), point(1.0, 0.0), 8.0, 0.3)),
            moving: false,
            field: None,
        };
        let walls = [wall(0.65), wall(-0.65)];
        let (people, closest, _, waited) = meet(&lines, 0.5, &walls, 600);
        assert!(closest < 0.5, "closest {closest}");
        assert!(waited.squeezes >= 1, "{waited:?}");
        // (after 3 s of waiting, not much longer)
        let longest = waited.people.longest;
        assert!((55..=130).contains(&longest), "{waited:?}");
        for p in &people {
            assert_eq!(p.walked, p.line.length(), "side {}", p.side);
            assert!(!p.squeezing);
        }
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 0.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
            stand: 0.0,
            far: 3.0,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride::default(),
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 2.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
            stand: 0.0,
            far: 4.594_509_6,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride::default(),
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 2.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
            stand: 0.0,
            far: 10.039_628_238_068_872,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride::default(),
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 2.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
            stand: 0.0,
            far: walked,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride::default(),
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 2.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
        // (one who walks through people is held by a robot like anyone)
        for squeezing in [false, true] {
            let mut person = Person {
                number: 1,
                outside: false,
                line: line.clone(),
                walked,
                side: -0.127279220614,
                stood: 0.0,
                stand: 0.0,
                far: 26.522565946466 - 21.601363066118,
                waiting: 0,
                of_robots: 0,
                of_people: 0,
                by_people: false,
                slot: NOBODY,
                squeezing,
                way: Vec::new(),
                leg: Leg::Out,
                back: None,
                place: None,
                ride: Ride::default(),
            };
            let mut waited = Waited::default();
            for _ in 0..600 {
                advance(&walk, &mut person, 0.05, &robots, &mut waited);
            }
            assert_eq!(person.walked, person.line.length(), "side {}", person.side);
            // (not at once: only after they have waited)
            let longest = waited.robots.longest;
            assert!(longest >= 60, "waited {longest} steps");
        }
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
            stand: (0.0, 0.0),
            diameter: 0.5,
            width: 0.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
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
            stand: 0.0,
            far: 2.0,
            waiting: 0,
            of_robots: 0,
            of_people: 0,
            by_people: false,
            slot: NOBODY,
            squeezing: false,
            way: Vec::new(),
            leg: Leg::Out,
            back: None,
            place: None,
            ride: Ride::default(),
        };
        let mut waited = Waited::default();
        for _ in 0..30 {
            advance(&walk, &mut person, 0.1, &[], &mut waited);
        }
        let Tally { ticks, longest } = waited.robots;
        assert_eq!((ticks, longest, person.waiting), (10, 10, 0));
    }

    /// Each one draws their own standing time, between the least and the most
    /// and spread over them; with both the same all stand as long.
    #[test]
    fn each_one_stands_their_own_time() {
        let spec = |stand| WalkSpec {
            id: "w".into(),
            map: "L1".into(),
            points: vec![(0.0, 0.0), (4.0, 0.0)],
            per_hour: 60.0,
            speed: 1.2,
            stand,
            diameter: 0.5,
            width: 0.5,
            seats: Vec::new(),
            standing_places: Vec::new(),
        };
        let mut walk = Walk::new(1, &spec((300.0, 900.0)), 0, 0.0).unwrap();
        let times: Vec<f64> = (0..1000).map(|_| walk.stand_time()).collect();
        assert!(times.iter().all(|t| (300.0..900.0).contains(t)));
        // (each third of the range gets about a third of them)
        for k in 0..3 {
            let from = 300.0 + 200.0 * f64::from(k);
            let n = times
                .iter()
                .filter(|t| (from..from + 200.0).contains(*t))
                .count();
            assert!((280..390).contains(&n), "{n} from {from} s");
        }
        let mut fixed = Walk::new(1, &spec((60.0, 60.0)), 0, 0.0).unwrap();
        assert!((0..10).all(|_| fixed.stand_time() == 60.0));
        for bad in [(-1.0, 1.0), (2.0, 1.0), (0.0, f64::NAN)] {
            assert!(Walk::new(1, &spec(bad), 0, 0.0).is_none(), "{bad:?}");
        }
    }
}
