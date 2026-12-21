//! The shape of a way round an object, inside the corridor (level 2).
//!
//! Geometry only. The robot leaves the line it drives on in an S-bend of two arcs,
//! passes the object beside the line, and comes back in the same way. It may do this
//! over several edges, if they continue in one straight line, passing beside the
//! nodes between them. Its whole body is checked against the object and the corridor, also while it
//! is turned away from the line; a body over two edges must stay inside both
//! corridors. Where it drives on the line, the corridor is not looked at.
//!
//! The protective field stays on: along the whole way it must not reach the object,
//! or the robot would stop beside it. The corridor is not looked at for the field.

use std::f64::consts::FRAC_PI_2;
use std::fmt;

use togo::prelude::{Circle, point};

use crate::collision::{self, Body};
use crate::graph::{Corridor, CorridorReference};
use crate::path::Path;
use crate::safety::{LATERAL_MARGIN, field_along};
use crate::spec::Shape;

/// The tightest arc (m) a swerve may have (assumed).
pub const MIN_SWERVE_RADIUS: f64 = 0.5;
/// The longest S-bend (m, along the line): without a limit a long line would give a
/// swerve that starts far from the object and holds that much floor (assumed).
pub const MAX_SWERVE_RAMP: f64 = 2.0;

/// The longest length (m) beside the line, to each side of the object, that is tried.
const MAX_BESIDE: f64 = 1.5;
/// Step (m) in which ramp lengths and the length beside the object are tried.
const SEARCH_STEP: f64 = 0.05;
/// Distance (m) between the places at which the body is checked.
const CHECK_STEP: f64 = 0.02;
/// Room (m) left between the protective field and the object: the robot drives the
/// way as short straight parts, so its field points a little differently (assumed).
const FIELD_SPARE: f64 = 0.03;
/// How far (m) a node may be from the straight line through the first and the last.
const OFF_LINE: f64 = 0.02;
const EPS: f64 = 1e-6;

/// One edge of the line the robot drives, with the corridor it has there.
#[derive(Debug, Clone, PartialEq)]
pub struct Piece {
    pub path: Path,
    pub corridor: Corridor,
}

/// A way round an object.
#[derive(Debug, Clone, PartialEq)]
pub struct Swerve {
    /// The whole line as the robot drives it, from where the search started.
    pub path: Path,
    /// How far (m) the kinematic center goes from the line; positive: left.
    pub offset: f64,
    /// Where (m from the start of the first piece) the robot leaves the line.
    pub leaves_at: f64,
    /// Where it is back on the line.
    pub back_at: f64,
    /// The radius (m) of the arcs.
    pub radius: f64,
    /// The part of `path` between `leaves_at` and `back_at`: the floor the swerve
    /// takes beside the line.
    pub aside: Path,
}

/// Why there is no way round.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NoSwerve {
    /// The object is far enough from the line: the robot can drive past.
    NotNeeded,
    /// The pieces are not one straight line.
    NotStraight,
    /// On neither side is the corridor wide enough, even with the body parallel to
    /// the line. `left` and `right` are the widths needed (m).
    Narrow { left: f64, right: f64 },
    /// Wide enough, but no S-bend stays clear of the object and inside the
    /// corridor in the length of the line.
    NoShape,
}

impl fmt::Display for NoSwerve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NoSwerve::NotNeeded => write!(f, "not needed: the robot can drive past"),
            NoSwerve::NotStraight => write!(f, "not one straight line"),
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

/// The pieces seen as one line: where it starts, which way it goes, and which
/// corridor it has from where to where.
struct Line {
    origin: (f64, f64),
    heading: f64,
    length: f64,
    corridors: Vec<(f64, f64, Corridor)>,
}

impl Line {
    fn new(pieces: &[Piece]) -> Option<Line> {
        let &origin = pieces.first()?.path.points().first()?;
        let &end = pieces.last()?.path.points().last()?;
        let mut line = Line {
            origin,
            heading: (end.1 - origin.1).atan2(end.0 - origin.0),
            length: (end.0 - origin.0).hypot(end.1 - origin.1),
            corridors: Vec::with_capacity(pieces.len()),
        };
        let mut reached = 0.0;
        for piece in pieces {
            let (true, Some(&a), Some(&b)) = (
                piece.path.is_straight(),
                piece.path.points().first(),
                piece.path.points().last(),
            ) else {
                return None;
            };
            let (from, from_off) = line.local(a.0, a.1);
            let (to, to_off) = line.local(b.0, b.1);
            // On the line, and going on where the piece before ended.
            if from_off.abs() > OFF_LINE
                || to_off.abs() > OFF_LINE
                || (from - reached).abs() > OFF_LINE
                || to <= from
            {
                return None;
            }
            line.corridors.push((from, to, piece.corridor));
            reached = to;
        }
        Some(line)
    }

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

    /// Is a robot whose kinematic center is `left` of the line at `along`, turned by
    /// `turn`, inside the corridor of every piece it is over?
    fn inside(&self, shape: &Shape, along: f64, left: f64, turn: f64) -> bool {
        let body = reach(shape, turn);
        let last = self.corridors.len() - 1;
        self.corridors
            .iter()
            .enumerate()
            .all(|(i, &(from, to, corridor))| {
                // Before the first piece and after the last, theirs go on.
                let from = if i == 0 { f64::NEG_INFINITY } else { from };
                let to = if i == last { f64::INFINITY } else { to };
                match corridor.reference {
                    CorridorReference::Contour => {
                        along + body.front <= from + EPS
                            || along - body.back >= to - EPS
                            || (left + body.left <= corridor.left + EPS
                                && body.right - left <= corridor.right + EPS)
                    }
                    CorridorReference::KinematicCenter => {
                        along < from
                            || along > to
                            || (left <= corridor.left + EPS && -left <= corridor.right + EPS)
                    }
                }
            })
    }
}

/// How far the body reaches from its kinematic center, along the line and across it.
struct Reach {
    left: f64,
    right: f64,
    front: f64,
    back: f64,
}

/// The [`Reach`] of a body turned by `turn` from the line.
fn reach(shape: &Shape, turn: f64) -> Reach {
    let (s, c) = turn.sin_cos();
    let (cx, cy, half_along, half_across) = match *shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => (
            cx,
            cy,
            half_length * c.abs() + half_width * s.abs(),
            half_length * s.abs() + half_width * c.abs(),
        ),
        Shape::Circle { cx, cy, radius } => (cx, cy, radius, radius),
    };
    let (ahead, aside) = (cx * c - cy * s, cx * s + cy * c);
    Reach {
        left: half_across + aside,
        right: half_across - aside,
        front: half_along + ahead,
        back: half_along - ahead,
    }
}

/// The S-bend and back: the place of the kinematic center `along` the line, and the
/// angle it drives at there. `ramp` is the length of each S-bend along the line,
/// `beside` half the length driven beside it, `middle` where the object is.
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

    /// (distance to the left of the line, turn from its direction) at `along`.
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

/// The places from `from` to `to`, [`CHECK_STEP`] apart or closer.
fn places(from: f64, to: f64) -> impl Iterator<Item = f64> {
    let steps = ((to - from) / CHECK_STEP).ceil().max(1.0) as usize;
    (0..=steps).map(move |i| from + (to - from) * i as f64 / steps as f64)
}

/// The way round `object` on `pieces`, the straight edges the robot drives one after
/// the other, for a robot with `shape` that is `from` metres from the start of the
/// first. Its protective field reaches `field` m ahead on the way. It is back on the
/// line before the last one ends. Of the two sides, the one with the gentler S-bends
/// is taken, then the shorter shift.
pub fn swerve(
    pieces: &[Piece],
    shape: &Shape,
    object: Object,
    from: f64,
    field: f64,
) -> Result<Swerve, NoSwerve> {
    let line = Line::new(pieces).ok_or(NoSwerve::NotStraight)?;
    let body = Body::Circle(Circle::new(point(object.x, object.y), object.radius));
    let from = from.clamp(0.0, line.length);
    let clear_of_object = |along: f64, left: f64, turn: f64| {
        let (x, y) = line.world(along, left);
        let robot = collision::place(shape, x, y, line.heading + turn);
        collision::gap(&robot, &body) >= LATERAL_MARGIN - EPS
    };

    if places(from, line.length).all(|along| clear_of_object(along, 0.0, 0.0)) {
        return Err(NoSwerve::NotNeeded);
    }

    // the field of the robot on the way `shift`, which bends where the way does
    let outermost = match *shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => (cx.abs() + half_length).hypot(cy.abs() + half_width),
        Shape::Circle { cx, cy, radius } => cx.hypot(cy) + radius,
    };
    let field_clear = |shift: &Shift, along: f64| {
        // from farther than this the field cannot reach the object (and it
        // need not be built)
        let reach =
            field + shift.offset.abs() + outermost + object.radius + LATERAL_MARGIN + FIELD_SPARE;
        let (x, y) = line.world(along, shift.at(along).0);
        if (x - object.x).hypot(y - object.y) > reach {
            return true;
        }
        let ahead = field_along(shape, field, |further| {
            let (left, turn) = shift.at(along + further);
            let (x, y) = line.world(along + further, left);
            let (sin, cos) = (line.heading + turn).sin_cos();
            ((x, y, line.heading + turn), (cos, sin))
        });
        ahead.gap(&body) >= FIELD_SPARE - EPS
    };

    let (middle, aside) = line.local(object.x, object.y);
    let parallel = reach(shape, 0.0);
    // beside the object, the field's side has to pass it too
    let clear = object.radius + LATERAL_MARGIN + FIELD_SPARE;
    // The shift of the kinematic center to pass on the left and on the right.
    let shifts = [
        aside + clear + parallel.right,
        aside - clear - parallel.left,
    ];
    let wide = shifts.map(|offset| line.inside(shape, middle, offset, 0.0));
    if !wide[0] && !wide[1] {
        let center = line
            .corridors
            .iter()
            .any(|c| c.2.reference == CorridorReference::KinematicCenter);
        let (left, right) = if center {
            (0.0, 0.0)
        } else {
            (parallel.left, parallel.right)
        };
        return Err(NoSwerve::Narrow {
            left: shifts[0] + left,
            right: right - shifts[1],
        });
    }

    // The length of the line that is left, on the shorter side of the object.
    let room = (middle - from).min(line.length - middle);
    let fits = |shift: &Shift| {
        places(shift.leaves_at(), shift.back_at()).all(|along| {
            let (left, turn) = shift.at(along);
            clear_of_object(along, left, turn) && line.inside(shape, along, left, turn)
        })
        // (the field, the dearest to ask about, only of a way the body can take)
        && places(shift.leaves_at(), shift.back_at()).all(|along| field_clear(shift, along))
    };
    let mut best: Option<Shift> = None;
    for (offset, _) in shifts.into_iter().zip(wide).filter(|&(_, wide)| wide) {
        let Some(found) = search(offset, middle, room, &fits) else {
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

    let path = |from: f64, to: f64| {
        let points = places(from, to)
            .map(|along| line.world(along, shift.at(along).0))
            .collect();
        Path::from_points(points, Some((line.heading, line.heading)))
    };
    Ok(Swerve {
        path: path(from, line.length),
        aside: path(shift.leaves_at(), shift.back_at()),
        offset: shift.offset,
        leaves_at: shift.leaves_at(),
        back_at: shift.back_at(),
        radius: shift.arc().0,
    })
}

/// The gentlest shift by `offset` that `fits`: the longest S-bends, and for them the
/// shortest length beside the line. `room` is what the line has on each side of
/// `middle`, where the object is.
fn search(offset: f64, middle: f64, room: f64, fits: &impl Fn(&Shift) -> bool) -> Option<Shift> {
    let d = offset.abs();
    if d < EPS {
        return None;
    }
    // Arcs of at least the tightest radius, turning at most a quarter circle.
    let shortest = (4.0 * d * MIN_SWERVE_RADIUS - d * d).max(d * d).sqrt();
    let ramps = ((room.min(MAX_SWERVE_RAMP) - shortest) / SEARCH_STEP).floor();
    if ramps.is_nan() || ramps < 0.0 {
        return None;
    }
    for i in (0..=ramps as usize).rev() {
        let ramp = shortest + i as f64 * SEARCH_STEP;
        let mut beside = 0.0;
        while ramp + beside <= room + EPS && beside <= MAX_BESIDE {
            let shift = Shift {
                offset,
                ramp,
                beside,
                middle,
            };
            if shift.arc().1 <= FRAC_PI_2 + EPS && fits(&shift) {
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

    /// The field at the passing speed: 0.3 m/s, braking 0.75 m/s², steps of 0.05 s.
    const FIELD: f64 = 0.375;

    #[test]
    fn the_field_stays_clear_on_the_whole_way() {
        for field in [0.0, FIELD, 0.66] {
            let s = swerve(&edge(2.0, 2.0), &SQUARE, CHAIR, 0.0, field).expect("room");
            let chair = Body::Circle(Circle::new(point(CHAIR.x, CHAIR.y), CHAIR.radius));
            let length = s.path.length();
            for i in 0..=1000 {
                let at = length * f64::from(i) / 1000.0;
                let ahead = field_along(&SQUARE, field, |further| {
                    let (x, y) = s.path.point_at(at + further);
                    let heading = s.path.tangent_at(at + further);
                    let (sin, cos) = heading.sin_cos();
                    ((x, y, heading), (cos, sin))
                });
                assert!(ahead.gap(&chair) > 0.0, "{field} at {at}");
            }
        }
    }

    fn piece(from: (f64, f64), to: (f64, f64), left: f64, right: f64) -> Piece {
        Piece {
            path: Path::straight(from, to),
            corridor: Corridor {
                left,
                right,
                reference: CorridorReference::Contour,
            },
        }
    }

    /// One edge of 4 m.
    fn edge(left: f64, right: f64) -> [Piece; 1] {
        [piece((0.0, 0.0), (4.0, 0.0), left, right)]
    }

    #[test]
    fn a_wide_side_is_taken_and_the_body_stays_clear() {
        let s = swerve(&edge(2.0, 1.15), &SQUARE, CHAIR, 0.0, FIELD)
            .expect("there is room on the left");
        assert!((s.offset - 0.805).abs() < 1e-9, "{}", s.offset);
        assert!(s.leaves_at >= 0.0 && s.back_at <= 4.0);
        assert!(s.radius >= MIN_SWERVE_RADIUS);
        let chair = Body::Circle(Circle::new(point(CHAIR.x, CHAIR.y), CHAIR.radius));
        let length = s.path.length();
        for i in 0..=1000 {
            let at = length * f64::from(i) / 1000.0;
            let (x, y) = s.path.point_at(at);
            let body = collision::place(&SQUARE, x, y, s.path.tangent_at(at));
            assert!(collision::gap(&body, &chair) > LATERAL_MARGIN - 0.01);
            assert!(y + reach(&SQUARE, s.path.tangent_at(at)).left < 2.01);
        }
        assert!(s.path.point_at(length).1.abs() < 1e-9);
    }

    #[test]
    fn too_narrow_on_both_sides() {
        let got = swerve(&edge(0.84, 1.15), &SQUARE, CHAIR, 0.0, FIELD);
        let Err(NoSwerve::Narrow { left, right }) = got else {
            panic!("{got:?}");
        };
        assert!((left - 1.23).abs() < 1e-9 && (right - 1.23).abs() < 1e-9);
    }

    #[test]
    fn a_turned_body_needs_more_than_a_parallel_one() {
        // 1.24 m and 1.26 m are enough beside the chair, not on the way there.
        let got = swerve(&edge(1.24, 1.26), &SQUARE, CHAIR, 0.0, FIELD);
        assert_eq!(got, Err(NoSwerve::NoShape));
        // A round robot of the same width reaches no further when turned.
        let round = Shape::Circle {
            cx: 0.0,
            cy: 0.0,
            radius: 0.425,
        };
        assert!(swerve(&edge(1.24, 1.26), &round, CHAIR, 0.0, FIELD).is_ok());
    }

    #[test]
    fn an_object_off_the_line_needs_no_swerve() {
        let aside = Object { y: 1.0, ..CHAIR };
        let got = swerve(&edge(2.0, 2.0), &SQUARE, aside, 0.0, FIELD);
        assert_eq!(got, Err(NoSwerve::NotNeeded));
    }

    #[test]
    fn an_object_near_the_end_of_the_line_leaves_no_length() {
        let late = Object { x: 3.6, ..CHAIR };
        let got = swerve(&edge(2.0, 2.0), &SQUARE, late, 0.0, FIELD);
        assert_eq!(got, Err(NoSwerve::NoShape));
    }

    #[test]
    fn an_object_at_a_node_is_passed_over_both_edges() {
        let first = piece((0.0, 0.0), (3.0, 0.0), 2.0, 1.0);
        let second = piece((3.0, 0.0), (6.0, 0.0), 2.0, 1.0);
        let chair = Object { x: 3.0, ..CHAIR };
        let one = swerve(std::slice::from_ref(&first), &SQUARE, chair, 0.0, FIELD);
        assert_eq!(one, Err(NoSwerve::NoShape));
        let both =
            swerve(&[first, second], &SQUARE, chair, 0.0, FIELD).expect("room over the node");
        assert!(both.leaves_at < 3.0 && both.back_at > 3.0);
    }

    #[test]
    fn a_narrow_next_edge_stops_the_way_back() {
        let first = piece((0.0, 0.0), (3.0, 0.0), 2.0, 1.0);
        let narrow = piece((3.0, 0.0), (6.0, 0.0), 0.5, 0.5);
        let chair = Object { x: 2.5, ..CHAIR };
        let wide = piece((3.0, 0.0), (6.0, 0.0), 2.0, 1.0);
        assert!(swerve(&[first.clone(), wide], &SQUARE, chair, 0.0, FIELD).is_ok());
        let got = swerve(&[first, narrow], &SQUARE, chair, 0.0, FIELD);
        assert_eq!(got, Err(NoSwerve::NoShape));
    }

    #[test]
    fn a_long_line_does_not_give_a_long_swerve() {
        let long = [piece((0.0, 0.0), (20.0, 0.0), 2.0, 2.0)];
        let chair = Object { x: 10.0, ..CHAIR };
        let s = swerve(&long, &SQUARE, chair, 0.0, FIELD).expect("room");
        assert!(s.back_at - s.leaves_at <= 2.0 * (MAX_SWERVE_RAMP + MAX_BESIDE));
        assert!(s.leaves_at > 5.0);
    }

    #[test]
    fn a_bend_is_not_a_straight_line() {
        let first = piece((0.0, 0.0), (3.0, 0.0), 2.0, 2.0);
        let turning = piece((3.0, 0.0), (5.0, 2.0), 2.0, 2.0);
        let got = swerve(&[first, turning], &SQUARE, CHAIR, 0.0, FIELD);
        assert_eq!(got, Err(NoSwerve::NotStraight));
    }
}
