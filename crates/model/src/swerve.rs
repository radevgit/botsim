//! The shape of a way round an object, inside the corridor of an edge (level 2).
//!
//! Geometry only: robots do not drive it yet. The robot leaves the edge line in an
//! S-bend of two arcs, passes the object beside the line, and comes back in the same
//! way, all on one straight edge. Its whole body is checked against the object and
//! the corridor, also while it is turned away from the edge.

use std::f64::consts::FRAC_PI_2;
use std::fmt;

use togo::prelude::{Circle, point};

use crate::collision::{self, Body};
use crate::graph::{Corridor, CorridorReference};
use crate::path::Path;
use crate::safety::LATERAL_MARGIN;
use crate::spec::Shape;

/// The tightest arc (m) a swerve may have (assumed).
pub const MIN_SWERVE_RADIUS: f64 = 0.5;

/// Step (m) in which ramp lengths and the length beside the object are tried.
const SEARCH_STEP: f64 = 0.05;
/// Distance (m) between the places at which the body is checked.
const CHECK_STEP: f64 = 0.02;
const EPS: f64 = 1e-6;

/// A way round an object.
#[derive(Debug, Clone, PartialEq)]
pub struct Swerve {
    /// The whole edge as the robot drives it, from where the search started.
    pub path: Path,
    /// How far (m) the kinematic center goes from the edge line; positive: left.
    pub offset: f64,
    /// Where on the edge (m from its start) the robot leaves the line.
    pub leaves_at: f64,
    /// Where on the edge it is back on the line.
    pub back_at: f64,
    /// The radius (m) of the arcs.
    pub radius: f64,
}

/// Why there is no way round.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NoSwerve {
    /// The object is far enough from the line: the robot can drive past.
    NotNeeded,
    /// Only straight edges are done.
    CurvedEdge,
    /// On neither side is the corridor wide enough, even with the body parallel to
    /// the edge. `left` and `right` are the widths needed (m).
    Narrow { left: f64, right: f64 },
    /// Wide enough, but no S-bend stays clear of the object and inside the
    /// corridor in the length of the edge.
    NoShape,
}

impl fmt::Display for NoSwerve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NoSwerve::NotNeeded => write!(f, "not needed: the robot can drive past"),
            NoSwerve::CurvedEdge => write!(f, "the edge is curved"),
            NoSwerve::Narrow { left, right } => write!(
                f,
                "too narrow: needs {left:.2} m to the left or {right:.2} m to the right"
            ),
            NoSwerve::NoShape => write!(f, "no S-bend fits between the walls and the object"),
        }
    }
}

impl std::error::Error for NoSwerve {}

/// An object on the floor: a circle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Object {
    pub x: f64,
    pub y: f64,
    pub radius: f64,
}

/// The edge seen as a line: where it starts and which way it goes.
struct Line {
    origin: (f64, f64),
    heading: f64,
    length: f64,
}

impl Line {
    /// (distance along the line, distance to its left) → world.
    fn world(&self, along: f64, left: f64) -> (f64, f64) {
        let (s, c) = self.heading.sin_cos();
        (
            self.origin.0 + c * along - s * left,
            self.origin.1 + s * along + c * left,
        )
    }

    /// World → (distance along the line, distance to its left).
    fn local(&self, x: f64, y: f64) -> (f64, f64) {
        let (s, c) = self.heading.sin_cos();
        let (dx, dy) = (x - self.origin.0, y - self.origin.1);
        (c * dx + s * dy, c * dy - s * dx)
    }
}

/// How far the body reaches to the left and to the right of its kinematic center,
/// measured across the edge, when it is turned by `turn` from the edge direction.
fn reach(shape: &Shape, turn: f64) -> (f64, f64) {
    let (s, c) = turn.sin_cos();
    let (middle, half) = match *shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => (
            cx * s + cy * c,
            half_length * s.abs() + half_width * c.abs(),
        ),
        Shape::Circle { cx, cy, radius } => (cx * s + cy * c, radius),
    };
    (half + middle, half - middle)
}

/// The S-bend and back: the place of the kinematic center `along` the edge, and the
/// angle it drives at there. `ramp` is the length of each S-bend along the edge,
/// `beside` half the length driven beside the line, `middle` where the object is.
struct Shift {
    offset: f64,
    ramp: f64,
    beside: f64,
    middle: f64,
}

impl Shift {
    fn leaves_at(&self) -> f64 {
        self.middle - self.beside - self.ramp
    }

    fn back_at(&self) -> f64 {
        self.middle + self.beside + self.ramp
    }

    /// Radius and angle of the two arcs of an S-bend.
    fn arc(&self) -> (f64, f64) {
        let d = self.offset.abs();
        let radius = (self.ramp * self.ramp + d * d) / (4.0 * d);
        let angle = 2.0 * d.atan2(self.ramp);
        (radius, angle)
    }

    /// (distance to the left of the line, turn from the edge direction) at `along`.
    fn at(&self, along: f64) -> (f64, f64) {
        // Distance into an S-bend; the way back is the way out, mirrored.
        let from_middle = (along - self.middle).abs();
        let x = self.beside + self.ramp - from_middle;
        let (radius, angle) = self.arc();
        let (d, side) = (self.offset.abs(), self.offset.signum());
        let (y, turn) = if x <= 0.0 {
            (0.0, 0.0)
        } else if x >= self.ramp {
            (d, 0.0)
        } else if x <= radius * angle.sin() {
            let t = (x / radius).asin();
            (radius * (1.0 - t.cos()), t)
        } else {
            let t = ((self.ramp - x) / radius).asin();
            (d - radius * (1.0 - t.cos()), t)
        };
        let outwards = if along <= self.middle { 1.0 } else { -1.0 };
        (side * y, side * outwards * turn)
    }
}

/// Is the body clear of the object and inside the corridor when its kinematic
/// center is `left` of the line at `along`, turned by `turn`?
fn fits(
    line: &Line,
    corridor: &Corridor,
    shape: &Shape,
    object: &Body,
    (along, left, turn): (f64, f64, f64),
) -> bool {
    let (x, y) = line.world(along, left);
    let body = collision::place(shape, x, y, line.heading + turn);
    let (to_left, to_right) = match corridor.reference {
        CorridorReference::Contour => reach(shape, turn),
        CorridorReference::KinematicCenter => (0.0, 0.0),
    };
    left + to_left <= corridor.left + EPS
        && to_right - left <= corridor.right + EPS
        && collision::gap(&body, object) >= LATERAL_MARGIN - EPS
}

/// The places from `from` to `to`, [`CHECK_STEP`] apart or closer.
fn places(from: f64, to: f64) -> impl Iterator<Item = f64> {
    let steps = ((to - from) / CHECK_STEP).ceil().max(1.0) as usize;
    (0..=steps).map(move |i| from + (to - from) * i as f64 / steps as f64)
}

/// The way round `object` on the straight `edge`, for a robot with `shape` that is
/// `from` metres along it. It is back on the line before the edge ends. Of the two
/// sides, the one with the gentler S-bends is taken, then the shorter shift.
pub fn swerve(
    edge: &Path,
    corridor: &Corridor,
    shape: &Shape,
    object: Object,
    from: f64,
) -> Result<Swerve, NoSwerve> {
    let (Some(&a), Some(&b), true) = (
        edge.points().first(),
        edge.points().last(),
        edge.is_straight(),
    ) else {
        return Err(NoSwerve::CurvedEdge);
    };
    let line = Line {
        origin: a,
        heading: (b.1 - a.1).atan2(b.0 - a.0),
        length: edge.length(),
    };
    let body = Body::Circle(Circle::new(point(object.x, object.y), object.radius));
    let from = from.clamp(0.0, line.length);

    let straight_is_clear = places(from, line.length).all(|along| {
        let (x, y) = line.world(along, 0.0);
        let robot = collision::place(shape, x, y, line.heading);
        collision::gap(&robot, &body) >= LATERAL_MARGIN - EPS
    });
    if straight_is_clear {
        return Err(NoSwerve::NotNeeded);
    }

    let (middle, aside) = line.local(object.x, object.y);
    let (body_left, body_right) = reach(shape, 0.0);
    let clear = object.radius + LATERAL_MARGIN;
    // The shift of the kinematic center to pass on the left and on the right.
    let shifts = [aside + clear + body_right, aside - clear - body_left];
    let (outer_left, outer_right) = match corridor.reference {
        CorridorReference::Contour => (body_left, body_right),
        CorridorReference::KinematicCenter => (0.0, 0.0),
    };
    let need_left = shifts[0] + outer_left;
    let need_right = -shifts[1] + outer_right;
    let wide = [
        need_left <= corridor.left + EPS,
        need_right <= corridor.right + EPS,
    ];
    if !wide[0] && !wide[1] {
        return Err(NoSwerve::Narrow {
            left: need_left,
            right: need_right,
        });
    }

    let mut best: Option<Shift> = None;
    for (offset, _) in shifts.into_iter().zip(wide).filter(|&(_, wide)| wide) {
        let Some(found) = search(&line, corridor, shape, &body, (offset, middle, from)) else {
            continue;
        };
        let better = best.as_ref().is_none_or(|best| {
            found.ramp > best.ramp + EPS
                || (found.ramp > best.ramp - EPS && found.offset.abs() < best.offset.abs())
        });
        if better {
            best = Some(found);
        }
    }
    let shift = best.ok_or(NoSwerve::NoShape)?;

    let points = places(from, line.length)
        .map(|along| line.world(along, shift.at(along).0))
        .collect();
    Ok(Swerve {
        path: Path::from_points(points, Some((line.heading, line.heading))),
        offset: shift.offset,
        leaves_at: shift.leaves_at(),
        back_at: shift.back_at(),
        radius: shift.arc().0,
    })
}

/// The gentlest shift by `offset` that fits: the longest S-bends, and for them the
/// shortest length beside the line.
fn search(
    line: &Line,
    corridor: &Corridor,
    shape: &Shape,
    object: &Body,
    (offset, middle, from): (f64, f64, f64),
) -> Option<Shift> {
    let d = offset.abs();
    if d < EPS {
        return None;
    }
    // Arcs of at least the tightest radius, turning at most a quarter circle.
    let shortest = (4.0 * d * MIN_SWERVE_RADIUS - d * d).max(d * d).sqrt();
    // Half the length of the edge that is left, on the shorter side of the object.
    let room = (middle - from).min(line.length - middle);
    let ramps = ((room - shortest) / SEARCH_STEP).floor();
    if ramps.is_nan() || ramps < 0.0 {
        return None;
    }
    for i in (0..=ramps as usize).rev() {
        let ramp = shortest + i as f64 * SEARCH_STEP;
        let mut beside = 0.0;
        while ramp + beside <= room + EPS {
            let shift = Shift {
                offset,
                ramp,
                beside,
                middle,
            };
            if shift.arc().1 <= FRAC_PI_2 + EPS
                && places(from, line.length).all(|along| {
                    let (left, turn) = shift.at(along);
                    fits(line, corridor, shape, object, (along, left, turn))
                })
            {
                return Some(shift);
            }
            beside += SEARCH_STEP;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The clinic's delivery robot: a square of 0.85 m.
    const SQUARE: Shape = Shape::Rect {
        cx: 0.0,
        cy: 0.0,
        half_length: 0.425,
        half_width: 0.425,
    };

    const CHAIR: Object = Object {
        x: 2.0,
        y: 0.0,
        radius: 0.25,
    };

    fn corridor(left: f64, right: f64) -> Corridor {
        Corridor {
            left,
            right,
            reference: CorridorReference::Contour,
        }
    }

    fn edge() -> Path {
        Path::straight((0.0, 0.0), (4.0, 0.0))
    }

    #[test]
    fn a_wide_side_is_taken_and_the_body_stays_clear() {
        let c = corridor(2.0, 1.15);
        let s = swerve(&edge(), &c, &SQUARE, CHAIR, 0.0).expect("there is room on the left");
        assert!((s.offset - 0.775).abs() < 1e-9, "{}", s.offset);
        assert!(s.leaves_at >= 0.0 && s.back_at <= 4.0);
        assert!(s.radius >= MIN_SWERVE_RADIUS);
        let chair = Body::Circle(Circle::new(point(CHAIR.x, CHAIR.y), CHAIR.radius));
        let length = s.path.length();
        for i in 0..=1000 {
            let at = length * f64::from(i) / 1000.0;
            let (x, y) = s.path.point_at(at);
            let body = collision::place(&SQUARE, x, y, s.path.tangent_at(at));
            assert!(collision::gap(&body, &chair) > LATERAL_MARGIN - 0.01);
            assert!(y + reach(&SQUARE, s.path.tangent_at(at)).0 < c.left + 0.01);
        }
        assert!(s.path.point_at(length).1.abs() < 1e-9);
    }

    #[test]
    fn too_narrow_on_both_sides() {
        let got = swerve(&edge(), &corridor(0.84, 1.15), &SQUARE, CHAIR, 0.0);
        let Err(NoSwerve::Narrow { left, right }) = got else {
            panic!("{got:?}");
        };
        assert!((left - 1.2).abs() < 1e-9 && (right - 1.2).abs() < 1e-9);
    }

    #[test]
    fn a_turned_body_needs_more_than_a_parallel_one() {
        // 1.21 m and 1.23 m are enough beside the chair, not on the way there.
        let got = swerve(&edge(), &corridor(1.21, 1.23), &SQUARE, CHAIR, 0.0);
        assert_eq!(got, Err(NoSwerve::NoShape));
        // A round robot of the same width reaches no further when turned.
        let round = Shape::Circle {
            cx: 0.0,
            cy: 0.0,
            radius: 0.425,
        };
        assert!(swerve(&edge(), &corridor(1.21, 1.23), &round, CHAIR, 0.0).is_ok());
    }

    #[test]
    fn an_object_off_the_line_needs_no_swerve() {
        let aside = Object { y: 1.0, ..CHAIR };
        let got = swerve(&edge(), &corridor(2.0, 2.0), &SQUARE, aside, 0.0);
        assert_eq!(got, Err(NoSwerve::NotNeeded));
    }

    #[test]
    fn an_object_near_the_end_of_the_edge_leaves_no_length() {
        let late = Object { x: 3.6, ..CHAIR };
        let got = swerve(&edge(), &corridor(2.0, 2.0), &SQUARE, late, 0.0);
        assert_eq!(got, Err(NoSwerve::NoShape));
    }
}
