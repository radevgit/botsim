//! The robot's onboard safety stop (S54): a **protective field** ahead of the
//! robot, in the direction of travel (not the heading: a robot driving
//! backwards looks backwards). When another robot's body enters the field the
//! robot brakes and stands still until the field is clear again. It reports a
//! protective field violation in its state while it does.
//!
//! The field is a rectangle that starts at the front of the robot's body and
//! reaches `v² / (2 d) + v · dt + FIELD_MARGIN` ahead (braking distance at the
//! speed `v` and deceleration `d`, the distance covered in one step, and a
//! fixed margin); it is as wide as the body plus [`LATERAL_MARGIN`] on each side.
//! The numbers of the margins are our choice, not from a standard.
//!
//! Where the path ahead bends within that length, the field bends along it
//! ([`field_along`]): what is ahead of the front at each place on the way, with
//! the same margin at the sides, and what the body itself will pass over. Some
//! scanners of driverless trucks switch their fields when they corner; an Omron
//! OL keeps the straight ones on an arc.
//!
//! A robot that turns on the spot has another field: its body with a margin all
//! around, which turns with it ([`turning_field`]). Real robots do the same: a
//! MiR250 looks 80 mm around itself when it pivots, an Omron OL 0.23 m. The
//! simulator looks there for the obstacles and people of a scenario, not for
//! robots. A robot standing at a node has no field, and there are no walls yet.

use togo::prelude::{OrientedRect, point};

use crate::angle::angle_diff;
use crate::collision::{Body, gap, overlap, place};
use crate::spec::Shape;

/// Extra length of the field beyond the braking distance (m).
pub const FIELD_MARGIN: f64 = 0.3;
/// Extra width of the field on each side of the body (m).
pub const LATERAL_MARGIN: f64 = 0.1;
/// Distance (m) along the way between the places a bent field is built from
/// (assumed).
const BEND_STEP: f64 = 0.05;
/// How far (radians) a direction may differ and still count as straight on.
const STRAIGHT: f64 = 1e-6;

/// Where a robot is at a place on its way: its pose `(x, y, heading)` and the
/// unit vector of the direction it travels in.
pub type Place = ((f64, f64, f64), (f64, f64));

/// The area a robot looks in: one rectangle on a straight path, several parts
/// where the path bends.
#[derive(Debug, Clone)]
pub struct Field {
    parts: Vec<Body>,
    /// Around all the parts: what lies outside is not asked about one by one.
    bounds: (f64, f64, f64, f64),
}

impl Field {
    /// The parts; together they are the field.
    pub fn parts(&self) -> &[Body] {
        &self.parts
    }

    /// (min x, min y, max x, max y) of the field.
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        self.bounds
    }

    /// Does `body` reach into the field (or touch it)?
    pub fn overlaps(&self, body: &Body) -> bool {
        // (one part is its own bounds: no use asking them first)
        if self.parts.len() > 1 {
            let (a, b) = (self.bounds, body.bounds());
            if a.0 > b.2 || b.0 > a.2 || a.1 > b.3 || b.1 > a.3 {
                return false;
            }
        }
        self.parts.iter().any(|part| overlap(part, body))
    }

    fn new(parts: Vec<Body>) -> Field {
        let empty = (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        );
        let bounds = parts.iter().map(Body::bounds).fold(empty, |a, b| {
            (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3))
        });
        Field { parts, bounds }
    }

    /// The shortest distance between the field and `body`; 0 if they overlap.
    pub fn gap(&self, body: &Body) -> f64 {
        self.parts
            .iter()
            .map(|part| gap(part, body))
            .fold(f64::INFINITY, f64::min)
    }
}

impl From<Body> for Field {
    fn from(body: Body) -> Field {
        Field::new(vec![body])
    }
}

/// The field of a robot with `shape` that reaches `length` m ahead along its way;
/// `way(d)` is where it is `d` metres further on, `way(0.0)` where it is now.
/// While the robot goes straight on for all of `length`, this is [`field_ahead`].
pub fn field_along(shape: &Shape, length: f64, way: impl Fn(f64) -> Place) -> Field {
    let count = (length / BEND_STEP).ceil().max(1.0) as usize;
    let step = length / count as f64;
    let (now, dir) = way(0.0);
    let heading = |d: (f64, f64)| d.1.atan2(d.0);
    let straight = (1..=count).all(|i| {
        let (pose, ahead) = way(step * i as f64);
        angle_diff(heading(dir), heading(ahead)).abs() <= STRAIGHT
            && angle_diff(now.2, pose.2).abs() <= STRAIGHT
    });
    if straight {
        return Body::Rect(field_ahead(shape, now, dir, length)).into();
    }
    let parts = (0..count)
        .flat_map(|i| {
            let from = step * i as f64;
            let (pose, dir) = way(from);
            // ahead of the front there; two steps long, so that the parts overlap
            // on the outside of the bend
            let ahead = field_ahead(shape, pose, dir, (2.0 * step).min(length - from));
            // and the body itself a step further on
            let ((x, y, heading), _) = way(from + step);
            [Body::Rect(ahead), place(shape, x, y, heading)]
        })
        .collect();
    Field::new(parts)
}

/// The protective field of a robot with `shape` at (`x`, `y`) with `heading`,
/// travelling along the unit vector `dir` at `speed` (m/s) with braking
/// deceleration `decel` (m/s²), in time steps of `dt` seconds.
pub fn protective_field(
    shape: &Shape,
    (x, y, heading): (f64, f64, f64),
    dir: (f64, f64),
    speed: f64,
    decel: f64,
    dt: f64,
) -> OrientedRect {
    field_ahead(shape, (x, y, heading), dir, field_length(speed, decel, dt))
}

/// The field of a robot with `shape` at (`x`, `y`) with `heading` that turns on
/// the spot at `rate` (rad/s): its body, wider on every side by
/// [`LATERAL_MARGIN`] and by how far its outermost point goes in a time step of
/// `dt` seconds. (The robot stops turning at once: there is no braking distance.)
pub fn turning_field(shape: &Shape, (x, y, heading): (f64, f64, f64), rate: f64, dt: f64) -> Body {
    let margin = |outermost: f64| LATERAL_MARGIN + outermost * rate.abs() * dt;
    let wider = match *shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => {
            let m = margin((cx.abs() + half_length).hypot(cy.abs() + half_width));
            Shape::Rect {
                cx,
                cy,
                half_length: half_length + m,
                half_width: half_width + m,
            }
        }
        Shape::Circle { cx, cy, radius } => Shape::Circle {
            cx,
            cy,
            radius: radius + margin(cx.hypot(cy) + radius),
        },
    };
    place(&wider, x, y, heading)
}

/// How far (m) the protective field reaches ahead of the body at `speed`.
pub fn field_length(speed: f64, decel: f64, dt: f64) -> f64 {
    speed * speed / (2.0 * decel) + speed * dt + FIELD_MARGIN
}

/// The protective field of the given `length` ahead of the body; the rest as
/// [`protective_field`].
pub fn field_ahead(
    shape: &Shape,
    (x, y, heading): (f64, f64, f64),
    dir: (f64, f64),
    length: f64,
) -> OrientedRect {
    let (s, c) = heading.sin_cos();
    let (fwd, left) = ((c, s), (-s, c));
    let across = (-dir.1, dir.0);
    let dot = |a: (f64, f64), b: (f64, f64)| a.0 * b.0 + a.1 * b.1;

    // centre of the body, and its half extent along and across the travel direction
    let (bx, by, ahead, side) = match *shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => (
            x + c * cx - s * cy,
            y + s * cx + c * cy,
            dot(dir, fwd).abs() * half_length + dot(dir, left).abs() * half_width,
            dot(across, fwd).abs() * half_length + dot(across, left).abs() * half_width,
        ),
        Shape::Circle { cx, cy, radius } => {
            (x + c * cx - s * cy, y + s * cx + c * cy, radius, radius)
        }
    };

    let reach = ahead + length / 2.0;
    OrientedRect::new(
        point(bx + dir.0 * reach, by + dir.1 * reach),
        point(dir.0, dir.1),
        length / 2.0,
        side + LATERAL_MARGIN,
    )
}
