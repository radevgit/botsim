//! The walls of one floor: nobody steps through one.

use crate::index::{Area, Grid};

type Point = (f64, f64);

/// The straight pieces of wall of one floor, and where they are.
#[derive(Debug, Clone, Default)]
pub(crate) struct Walls {
    pieces: Vec<(Point, Point)>,
    grid: Grid,
}

/// The box around the straight way from `a` to `b`.
fn area(a: Point, b: Point) -> Area {
    (a.0.min(b.0), a.1.min(b.1), a.0.max(b.0), a.1.max(b.1))
}

/// Above 0 with `r` to the left of the line from `p` to `q`, below 0 to its
/// right, 0 on it.
fn side(p: Point, q: Point, r: Point) -> f64 {
    (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
}

/// Do the straight ways `a`-`b` and `c`-`d` meet? Touching counts, going along
/// each other does not.
fn meet(a: Point, b: Point, c: Point, d: Point) -> bool {
    let (ka, kb) = (side(c, d, a), side(c, d, b));
    let apart =
        |(u0, v0, u1, v1): Area, (x0, y0, x1, y1): Area| u1 < x0 || x1 < u0 || v1 < y0 || y1 < v0;
    !apart(area(a, b), area(c, d))
        && ka * kb <= 0.0
        && side(a, b, c) * side(a, b, d) <= 0.0
        && !(ka == 0.0 && kb == 0.0)
}

impl Walls {
    pub(crate) fn add(&mut self, from: Point, to: Point) {
        if let Ok(i) = u32::try_from(self.pieces.len()) {
            self.grid.insert(i, area(from, to));
            self.pieces.push((from, to));
        }
    }

    /// Is there a wall in the straight way from `a` to `b`?
    pub(crate) fn between(&self, a: Point, b: Point) -> bool {
        !self.pieces.is_empty()
            && self.grid.any(area(a, b), |k| {
                self.pieces
                    .get(k as usize)
                    .is_some_and(|&(c, d)| meet(a, b, c, d))
            })
    }

    /// Is there a wall in the way along `points`?
    pub(crate) fn across(&self, points: &[Point]) -> bool {
        points.windows(2).any(|w| self.between(w[0], w[1]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wall_is_in_the_way_through_it_and_against_it_only() {
        let mut walls = Walls::default();
        walls.add((0.0, 0.0), (4.0, 0.0));
        assert!(walls.between((1.0, -1.0), (1.0, 1.0)));
        // up to it, and past its end
        assert!(walls.between((1.0, -1.0), (1.0, 0.0)));
        assert!(walls.between((4.0, -1.0), (4.0, 1.0)));
        assert!(!walls.between((4.1, -1.0), (4.1, 1.0)));
        // beside it, and not moving
        assert!(!walls.between((1.0, 0.5), (3.0, 0.5)));
        assert!(!walls.between((1.0, 0.5), (1.0, 0.5)));
        assert!(walls.across(&[(1.0, 1.0), (2.0, 1.0), (2.0, -1.0)]));
    }
}
