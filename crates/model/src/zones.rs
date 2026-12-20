//! Zones of a map (VDA 5050 `zoneSet`): the checks and the geometry.
//!
//! They work on plain corner points ([`check_zone`], [`contains_point`],
//! [`enters`]), and [`Area`] is what a robot or the traffic rules use of a zone.
//! A whole zone set is `botsim_link::zone_set::ZoneSet`; its `check` makes these
//! checks:
//! - its map is a map of the layout;
//! - zone ids are unique;
//! - every polygon has at least 3 vertices, all finite, no zero-length side,
//!   a non-zero area, and does not cross itself;
//! - type parameters make sense: `SPEED_LIMIT` speed finite and > 0, `PRIORITY`
//!   and `PENALTY` factors from 0 to 1, directions finite.
//!
//! A zone is a filled shape; **a point on its border is inside**.
//!
//! One zone set is for one map.

use std::fmt;

/// VDA 5050 `releaseLossBehavior` of a release zone.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LossBehavior {
    Stop,
    Continue,
    Evacuate,
}

/// A parameter of a zone type that is checked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Parameter {
    /// `maximumSpeed` of a `SPEED_LIMIT` zone, m/s.
    MaximumSpeed(f64),
    /// `priorityFactor` of a `PRIORITY` zone.
    PriorityFactor(f64),
    /// `penaltyFactor` of a `PENALTY` zone.
    PenaltyFactor(f64),
    /// `direction` of a `DIRECTED` or `BIDIRECTED` zone, rad.
    Direction(f64),
}

/// A zone in plain data: what a robot uses of one.
#[derive(Debug, Clone, PartialEq)]
pub struct Area {
    /// `zoneId`.
    pub id: String,
    /// The corners of the polygon, `(x, y)` in metres on the map.
    pub corners: Vec<(f64, f64)>,
    pub kind: AreaKind,
}

/// What a robot makes of a zone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AreaKind {
    /// A `RELEASE` zone, with what a robot does when it loses the release, if the
    /// zone says it.
    Release { loss: Option<LossBehavior> },
    /// Any other zone type.
    Other,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ZoneError {
    /// The zone set is for a map the layout does not have.
    UnknownMap(String),
    DuplicateZone(String),
    /// Fewer than 3 vertices.
    TooFewVertices(String),
    /// A coordinate is not a finite number.
    BadVertex(String),
    /// Two vertices in a row are the same point.
    RepeatedVertex(String),
    /// The polygon has no area (all vertices on a line).
    NoArea(String),
    /// Two sides of the polygon cross or touch.
    SelfIntersecting(String),
    /// A type parameter is out of range; the text says which.
    BadParameter {
        zone: String,
        what: &'static str,
    },
}

impl fmt::Display for ZoneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ZoneError::UnknownMap(m) => write!(
                f,
                "the zone set is for map \"{m}\", which the layout does not have"
            ),
            ZoneError::DuplicateZone(z) => write!(f, "zone \"{z}\" appears twice"),
            ZoneError::TooFewVertices(z) => write!(f, "zone \"{z}\" needs at least 3 vertices"),
            ZoneError::BadVertex(z) => {
                write!(f, "zone \"{z}\" has a vertex that is not a finite number")
            }
            ZoneError::RepeatedVertex(z) => {
                write!(f, "zone \"{z}\" has the same vertex twice in a row")
            }
            ZoneError::NoArea(z) => {
                write!(f, "zone \"{z}\" has no area (its vertices lie on a line)")
            }
            ZoneError::SelfIntersecting(z) => write!(f, "zone \"{z}\" crosses itself"),
            ZoneError::BadParameter { zone, what } => write!(f, "zone \"{zone}\": {what}"),
        }
    }
}

impl std::error::Error for ZoneError {}

/// The checks of one zone: its polygon, then the parameter of its type. That the
/// ids of a zone set differ is for the caller.
pub fn check_zone(
    id: &str,
    corners: &[(f64, f64)],
    parameter: Option<Parameter>,
) -> Result<(), ZoneError> {
    check_polygon(id, corners)?;
    match parameter {
        Some(p) => check_parameter(id, p),
        None => Ok(()),
    }
}

/// Does a straight move from `a` to `b` enter the polygon: it starts outside and
/// reaches its inside or border?
pub fn enters(corners: &[(f64, f64)], a: (f64, f64), b: (f64, f64)) -> bool {
    if contains_point(corners, a.0, a.1) {
        return false; // already inside: not an entry
    }
    let n = corners.len();
    contains_point(corners, b.0, b.1)
        || (0..n).any(|k| segments_meet(a, b, corners[k], corners[(k + 1) % n]))
}

/// Does a path, given by its corner points in order, enter the polygon: its first
/// point is outside, and some piece of the path reaches the inside or the border?
/// For a straight path (two points) the same as [`enters`].
pub fn enters_path(corners: &[(f64, f64)], points: &[(f64, f64)]) -> bool {
    match points.first() {
        Some(&first) => {
            !contains_point(corners, first.0, first.1)
                && points.windows(2).any(|w| touches(corners, w[0], w[1]))
        }
        None => false,
    }
}

fn check_polygon(id: &str, v: &[(f64, f64)]) -> Result<(), ZoneError> {
    let id = || id.to_string();
    if v.len() < 3 {
        return Err(ZoneError::TooFewVertices(id()));
    }
    if v.iter().any(|p| !(p.0.is_finite() && p.1.is_finite())) {
        return Err(ZoneError::BadVertex(id()));
    }
    let n = v.len();
    // a closing repeat (last = first) is a repeat too
    if (0..n).any(|i| same(v[i], v[(i + 1) % n])) {
        return Err(ZoneError::RepeatedVertex(id()));
    }
    for i in 0..n {
        for j in i + 1..n {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if adjacent {
                continue;
            }
            let (a, b) = (v[i], v[(i + 1) % n]);
            let (c, d) = (v[j], v[(j + 1) % n]);
            if segments_meet(a, b, c, d) {
                return Err(ZoneError::SelfIntersecting(id()));
            }
        }
    }
    // after the crossing test: a bow tie has a signed area of 0 as well
    if area2(v) == 0.0 {
        return Err(ZoneError::NoArea(id()));
    }
    Ok(())
}

fn check_parameter(id: &str, parameter: Parameter) -> Result<(), ZoneError> {
    let bad = |what| {
        Err(ZoneError::BadParameter {
            zone: id.to_string(),
            what,
        })
    };
    match parameter {
        Parameter::MaximumSpeed(v) if !(v.is_finite() && v > 0.0) => {
            bad("maximumSpeed must be a number > 0")
        }
        Parameter::PriorityFactor(f) if !(0.0..=1.0).contains(&f) => {
            bad("priorityFactor must be from 0 to 1")
        }
        Parameter::PenaltyFactor(f) if !(0.0..=1.0).contains(&f) => {
            bad("penaltyFactor must be from 0 to 1")
        }
        Parameter::Direction(d) if !d.is_finite() => bad("direction must be a finite number"),
        _ => Ok(()),
    }
}

fn same(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9
}

/// Twice the signed area (shoelace); 0 for a polygon on a line.
fn area2(v: &[(f64, f64)]) -> f64 {
    let n = v.len();
    (0..n)
        .map(|i| v[i].0 * v[(i + 1) % n].1 - v[(i + 1) % n].0 * v[i].1)
        .sum()
}

/// Cross product of (b - a) and (c - a): > 0 if c is left of a→b.
fn cross(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// Is `p` on the segment a–b (it is known to be on the line)?
fn within(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> bool {
    p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0) && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
}

/// Do the segments a–b and c–d share a point (crossing, touching or overlapping)?
fn segments_meet(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let (d1, d2) = (cross(a, b, c), cross(a, b, d));
    let (d3, d4) = (cross(c, d, a), cross(c, d, b));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    (d1 == 0.0 && within(a, b, c))
        || (d2 == 0.0 && within(a, b, d))
        || (d3 == 0.0 && within(c, d, a))
        || (d4 == 0.0 && within(c, d, b))
}

/// Does the straight piece from `a` to `b` have a point inside the polygon (or on
/// its border)? The same rule as [`contains_point`]: a piece that only touches the
/// border counts.
pub fn touches(corners: &[(f64, f64)], a: (f64, f64), b: (f64, f64)) -> bool {
    contains_point(corners, a.0, a.1) || contains_point(corners, b.0, b.1) || {
        let n = corners.len();
        (0..n).any(|k| segments_meet(a, b, corners[k], corners[(k + 1) % n]))
    }
}

/// Is the point inside the polygon (or on its border)? By ray casting.
pub fn contains_point(corners: &[(f64, f64)], x: f64, y: f64) -> bool {
    let p = (x, y);
    let n = corners.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (corners[i], corners[(i + 1) % n]);
        if cross(a, b, p) == 0.0 && within(a, b, p) {
            return true; // on the border
        }
        if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
            inside = !inside;
        }
    }
    inside
}
