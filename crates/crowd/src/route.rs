//! The way round the walls of a floor, for a route that goes through one: the
//! shortest over a grid of places, kept clear of the walls where there is room,
//! then straightened.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use crate::walls::Walls;

type Point = (f64, f64);
/// A place of the grid: its column and row.
type Cell = (i32, i32);

/// The spacing of the places, metres.
const CELL: f64 = 0.2;
/// A way keeps this far from walls where there is room, metres (assumed). With
/// it a narrow doorway counts as longer than it is, so that a way goes by a
/// corridor rather than in and out of a room beside it.
const KEEP_CLEAR: f64 = 1.0;
/// Right at a wall a metre of way counts as this many more, so that in a narrow
/// passage the middle is taken (assumed).
const NEAR_COST: f64 = 4.0;
/// The largest radius a way is found for, metres.
const MOST_RADIUS: f64 = 1.0;
/// Ways go this far outside the box around the walls and the two points, metres.
const MARGIN: f64 = 2.0;
/// The most places one search looks at, so that a huge floor cannot hold it up.
const MOST_PLACES: usize = 4_000_000;

fn apart(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The place nearest to `p`.
fn cell_of(p: Point) -> Cell {
    // (a number too large for a cell saturates)
    ((p.0 / CELL).round() as i32, (p.1 / CELL).round() as i32)
}

fn point_of(c: Cell) -> Point {
    (f64::from(c.0) * CELL, f64::from(c.1) * CELL)
}

/// What a search knows of one place.
struct Place {
    /// The cost of the best way to it, and the place before it on that way.
    cost: u64,
    before: Option<Cell>,
    /// Its distance to the nearest wall, up to the distance kept.
    clear: f64,
}

/// One search for a way from `from` to `to`.
struct Search<'a> {
    walls: &'a Walls,
    from: Point,
    to: Point,
    radius: f64,
    /// The distance from walls beyond which a place is no better.
    keep: f64,
    /// How near to `from` or `to` a place is joined to it, also close to a wall.
    reach: f64,
}

impl Search<'_> {
    fn clear(&self, p: Point) -> f64 {
        self.walls.clearance(p, p, self.keep)
    }

    /// The cost of `length` metres that end `clear` metres from a wall, in mm.
    fn cost(&self, length: f64, clear: f64) -> u64 {
        let near = 1.0 - clear / self.keep;
        (length * (1.0 + NEAR_COST * near) * 1000.0).round() as u64
    }

    /// The places a way goes through, from the first to the last.
    fn places(&self) -> Option<Vec<Cell>> {
        let (x0, y0, x1, y1) = self.walls.bounds()?;
        let low = cell_of((
            x0.min(self.from.0).min(self.to.0) - MARGIN,
            y0.min(self.from.1).min(self.to.1) - MARGIN,
        ));
        let high = cell_of((
            x1.max(self.from.0).max(self.to.0) + MARGIN,
            y1.max(self.from.1).max(self.to.1) + MARGIN,
        ));
        let mut places: HashMap<Cell, Place> = HashMap::new();
        // the cheapest first, by the cost so far and the straight way still to go
        let mut open = BinaryHeap::new();
        let ahead = |p: Point| (apart(p, self.to) * 1000.0).floor() as u64;

        let start = cell_of(self.from);
        let near = (self.reach / CELL).ceil() as i32;
        for dx in -near..=near {
            for dy in -near..=near {
                let c = (start.0.saturating_add(dx), start.1.saturating_add(dy));
                let p = point_of(c);
                if apart(p, self.from) > self.reach || self.walls.between(self.from, p) {
                    continue;
                }
                let clear = self.clear(p);
                let cost = self.cost(apart(p, self.from), clear);
                places.insert(
                    c,
                    Place {
                        cost,
                        before: None,
                        clear,
                    },
                );
                open.push(Reverse((cost.saturating_add(ahead(p)), cost, c)));
            }
        }

        while let Some(Reverse((_, cost, c))) = open.pop() {
            let here = places.get(&c)?;
            if cost > here.cost {
                continue;
            }
            let (p, clear) = (point_of(c), here.clear);
            if apart(p, self.to) <= self.reach && !self.walls.between(p, self.to) {
                let mut way = vec![c];
                while let Some(before) = way.last().and_then(|c| places.get(c)?.before) {
                    way.push(before);
                }
                way.reverse();
                return Some(way);
            }
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let n = (c.0.saturating_add(dx), c.1.saturating_add(dy));
                    let outside = n.0 < low.0 || n.0 > high.0 || n.1 < low.1 || n.1 > high.1;
                    if n == c || outside {
                        continue;
                    }
                    let q = point_of(n);
                    let there = places.get(&n);
                    let q_clear = there.map_or_else(|| self.clear(q), |t| t.clear);
                    let at_an_end =
                        apart(q, self.from) <= self.reach || apart(q, self.to) <= self.reach;
                    if q_clear < self.radius && !at_an_end {
                        continue;
                    }
                    let total = cost.saturating_add(self.cost(apart(p, q), q_clear));
                    if there.is_some_and(|t| t.cost <= total) {
                        continue;
                    }
                    // (two places well clear of the walls have none between them)
                    if clear.min(q_clear) < CELL * 1.5 && self.walls.between(p, q) {
                        continue;
                    }
                    places.insert(
                        n,
                        Place {
                            cost: total,
                            before: Some(c),
                            clear: q_clear,
                        },
                    );
                    open.push(Reverse((total.saturating_add(ahead(q)), total, n)));
                }
            }
            if places.len() > MOST_PLACES {
                return None;
            }
        }
        None
    }

    /// `points` with as few of them as go no closer to a wall than they do: the
    /// ones to walk through after the first.
    fn straightened(&self, points: &[Point]) -> Vec<Point> {
        let clear: Vec<f64> = points.iter().map(|&p| self.clear(p)).collect();
        let mut kept = Vec::new();
        let mut i = 0;
        while i + 1 < points.len() {
            let mut j = i + 1;
            let mut least = clear[i].min(clear[j]);
            while j + 1 < points.len() {
                let next = least.min(clear[j + 1]);
                let (a, b) = (points[i], points[j + 1]);
                let need = next.max(self.radius) - 1e-9;
                if self.walls.between(a, b) || self.walls.clearance(a, b, self.keep) < need {
                    break;
                }
                (j, least) = (j + 1, next);
            }
            kept.push(points[j]);
            i = j;
        }
        kept
    }
}

/// The way from `from` to `to` round the walls, for a person of `radius` metres:
/// the points to walk through after `from`, the last of them `to`. `None` if
/// there is none.
fn way(walls: &Walls, from: Point, to: Point, radius: f64) -> Option<Vec<Point>> {
    // (a radius that is wrong is refused where the walk is made)
    let radius = if radius > 0.0 {
        radius.min(MOST_RADIUS)
    } else {
        0.0
    };
    let search = Search {
        walls,
        from,
        to,
        radius,
        keep: KEEP_CLEAR.max(radius),
        reach: radius + 2.0 * CELL,
    };
    let mut points = vec![from];
    points.extend(search.places()?.into_iter().map(point_of));
    points.push(to);
    // (a place may be where `from` or `to` is)
    points.dedup_by(|a, b| apart(*a, *b) < 1e-6);
    Some(search.straightened(&points))
}

/// The route through `points` for a person of `radius` metres, with every piece
/// that goes through a wall replaced by the way round; `None` if one has none.
pub(crate) fn round(walls: &Walls, points: &[Point], radius: f64) -> Option<Vec<Point>> {
    let mut whole: Vec<Point> = points.first().copied().into_iter().collect();
    for leg in points.windows(2) {
        if walls.between(leg[0], leg[1]) {
            whole.extend(way(walls, leg[0], leg[1], radius)?);
        } else {
            whole.push(leg[1]);
        }
    }
    Some(whole)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn walls(pieces: &[(Point, Point)]) -> Walls {
        let mut walls = Walls::default();
        for &(a, b) in pieces {
            walls.add(a, b);
        }
        walls
    }

    /// Two rooms of 5 by 6 m side by side, with a doorway `door` metres wide in
    /// the middle of the wall between them.
    fn rooms(door: f64) -> Walls {
        let half = door / 2.0;
        walls(&[
            ((0.0, 0.0), (10.0, 0.0)),
            ((10.0, 0.0), (10.0, 6.0)),
            ((10.0, 6.0), (0.0, 6.0)),
            ((0.0, 6.0), (0.0, 0.0)),
            ((5.0, 0.0), (5.0, 3.0 - half)),
            ((5.0, 3.0 + half), (5.0, 6.0)),
        ])
    }

    /// The least distance of the route from a wall.
    fn clearance(walls: &Walls, route: &[Point]) -> f64 {
        route
            .windows(2)
            .map(|leg| walls.clearance(leg[0], leg[1], 10.0))
            .fold(10.0, f64::min)
    }

    #[test]
    fn a_way_goes_through_the_doorway_clear_of_the_walls() {
        let walls = rooms(1.6);
        let ends = [(1.0, 1.0), (9.0, 1.0)];
        let route = round(&walls, &ends, 0.25).unwrap();
        assert_eq!(route.first(), Some(&ends[0]));
        assert_eq!(route.last(), Some(&ends[1]));
        assert!(!walls.across(&route));
        // (the doorway leaves 0.8 m at most)
        assert!(clearance(&walls, &route) >= 0.7, "{route:?}");
        // up to the doorway and down again, with few points
        let length: f64 = route.windows(2).map(|l| apart(l[0], l[1])).sum();
        assert!(length < 10.0 && route.len() < 8, "{length} {route:?}");
        assert_eq!(route, round(&walls, &ends, 0.25).unwrap());
    }

    /// A room with a door on each side is the shortest way from one to the
    /// other; the corridor past it is taken.
    #[test]
    fn a_way_goes_past_a_room_and_not_through_it() {
        let mut pieces = vec![
            ((-1.0, -1.0), (11.0, -1.0)),
            ((11.0, -1.0), (11.0, 5.0)),
            ((11.0, 5.0), (-1.0, 5.0)),
            ((-1.0, 5.0), (-1.0, -1.0)),
            ((4.0, 2.0), (6.0, 2.0)),
        ];
        // the room's sides, each with a door of 0.9 m
        for x in [4.0, 6.0] {
            pieces.push(((x, -1.0), (x, -0.45)));
            pieces.push(((x, 0.45), (x, 2.0)));
        }
        let walls = walls(&pieces);
        // (the straight way meets no wall: it is the way round that is asked)
        let route = way(&walls, (0.0, 0.0), (10.0, 0.0), 0.25).unwrap();
        assert!(route.iter().any(|p| p.1 > 2.0), "{route:?}");
    }

    #[test]
    fn a_way_needs_room_for_the_person() {
        let ends = [(1.0, 1.0), (9.0, 1.0)];
        let narrow = rooms(0.8);
        let route = round(&narrow, &ends, 0.25).unwrap();
        assert!(clearance(&narrow, &route) >= 0.25, "{route:?}");
        assert_eq!(round(&rooms(0.4), &ends, 0.25), None);
        assert_eq!(round(&rooms(0.8), &ends, 0.5), None);
    }

    #[test]
    fn there_is_no_way_out_of_a_closed_room() {
        let closed = walls(&[
            ((0.0, 0.0), (4.0, 0.0)),
            ((4.0, 0.0), (4.0, 4.0)),
            ((4.0, 4.0), (0.0, 4.0)),
            ((0.0, 4.0), (0.0, 0.0)),
        ]);
        assert_eq!(round(&closed, &[(2.0, 2.0), (6.0, 2.0)], 0.25), None);
    }

    #[test]
    fn ends_close_to_a_wall_are_reached() {
        let walls = rooms(1.6);
        let ends = [(0.1, 0.1), (9.95, 5.9)];
        let route = round(&walls, &ends, 0.25).unwrap();
        assert!(!walls.across(&route), "{route:?}");
        assert_eq!(route.last(), Some(&ends[1]));
    }

    #[test]
    fn a_route_that_crosses_no_wall_is_kept() {
        let walls = rooms(1.6);
        let points = [(1.0, 1.0), (4.9, 1.0), (4.0, 3.0), (6.0, 3.0)];
        assert_eq!(round(&walls, &points, 0.25).unwrap(), points);
        assert_eq!(round(&Walls::default(), &points, 0.25).unwrap(), points);
    }
}
