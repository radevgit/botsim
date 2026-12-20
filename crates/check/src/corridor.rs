//! The LIF `corridor` of the edges, per robot type: how far it lets the robot
//! leave the edge.
//!
//! - **Narrow** ([`widths`]): a corridor that bounds the outline (`CONTOUR`) and is
//!   narrower, on one side, than the robot: it is out of its corridor on the edge
//!   itself. A corridor that bounds the kinematic center cannot be too narrow.
//! - **Wall** ([`walls`], needs the geometry file): the area the corridor lets the
//!   body into reaches into a wall, rack or shelf. Its depth is how far the obstacle
//!   is inside that area, measured across the edge. Curves are cut into short
//!   straight pieces.

use botsim_model::graph::{CorridorReference, Graph};
use botsim_model::path::Path;
use botsim_model::spec::{Kinematics, Shape};
use botsim_record::GeometryFile;
use vdma_lif::Lif;

use crate::clearance::{EPS, Grid, Obstacle, inside, obstacles, segments};
use crate::finding::{Finding, Level};
use crate::places::LayoutIndex;
use crate::reach::TypeRef;

const CHECK: &str = "corridor";

/// Longest straight piece a curve is cut into (m).
const CURVE_PIECE: f64 = 0.05;

/// How far a piece of a curve reaches past a joint with the next one (m): on the
/// outer side of the curve the pieces alone leave a thin wedge between them.
const JOINT: f64 = 0.1;

type P = (f64, f64);

/// How far the outline reaches to the left and to the right of the kinematic
/// center (m), as the swept outline has it: an omnidirectional robot can have any
/// heading.
fn sides(t: &TypeRef) -> (f64, f64) {
    let any_heading = t.kinematics == Kinematics::Omnidirectional;
    match t.shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => {
            if any_heading {
                let r = (cx.abs() + half_length).hypot(cy.abs() + half_width);
                (r, r)
            } else {
                (half_width + cy, half_width - cy)
            }
        }
        Shape::Circle { cx, cy, radius } => {
            if any_heading {
                let r = cx.hypot(cy) + radius;
                (r, r)
            } else {
                (radius + cy, radius - cy)
            }
        }
    }
}

/// Corridors narrower than the robot.
pub fn widths(lif: &Lif, types: &[TypeRef]) -> Vec<Finding> {
    // A layout that cannot be turned into a graph is reported by the reachability check.
    let Ok(graph) = Graph::from_lif(lif) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for t in types {
        let (left, right) = sides(t);
        let robot_type = graph.type_idx(&t.manufacturer, &t.series);
        let mut short = Vec::new();
        for e in 0..graph.edges.len() {
            if !graph.edge_allows(e, robot_type) {
                continue;
            }
            let Some(c) = graph.edges[e]
                .props_for(robot_type)
                .and_then(|p| p.corridor)
            else {
                continue;
            };
            let by = (left - c.left).max(right - c.right);
            if c.reference == CorridorReference::Contour && by > EPS {
                short.push((e, by, String::new()));
            }
        }
        report(lif, &graph, t, &short, &mut out, |n, edge, _, by| {
            format!(
                "{n} edge(s): the corridor bounds the robot's outline and is narrower than this robot type, which is out of it on the edge itself; worst: {edge} by {by:.2} m"
            )
        });
    }
    out
}

/// Corridors that reach into a wall, rack or shelf. `step` (m) is the longest
/// piece of a curve, capped at [`CURVE_PIECE`]; hits less deep than `min_overlap`
/// (m) are not reported.
pub fn walls(
    lif: &Lif,
    types: &[TypeRef],
    geometry: &GeometryFile,
    step: f64,
    min_overlap: f64,
) -> Vec<Finding> {
    let Ok(graph) = Graph::from_lif(lif) else {
        return Vec::new();
    };
    // (shapes on maps the layout does not have are reported by the clearance check)
    let obstacles = obstacles(geometry, &graph, &mut Vec::new());
    let grid = Grid::new(&obstacles);
    let piece = if step > 0.0 {
        step.min(CURVE_PIECE)
    } else {
        CURVE_PIECE
    };
    let mut out = Vec::new();
    for t in types {
        let (body_left, body_right) = sides(t);
        let robot_type = graph.type_idx(&t.manufacturer, &t.series);
        let mut hits = Vec::new();
        for e in 0..graph.edges.len() {
            if !graph.edge_allows(e, robot_type) {
                continue;
            }
            let Some(c) = graph.edges[e]
                .props_for(robot_type)
                .and_then(|p| p.corridor)
            else {
                continue;
            };
            // the area the body may be in: to the left and right of the edge
            let (left, right) = match c.reference {
                CorridorReference::Contour => (c.left, c.right),
                CorridorReference::KinematicCenter => (c.left + body_left, c.right + body_right),
            };
            let map = graph.nodes[graph.edges[e].start].map;
            let path = graph.shared_edge_path(e, robot_type);
            let mut deepest: Option<(f64, usize)> = None;
            let pieces = pieces(&path, piece);
            for (i, &(a, b)) in pieces.iter().enumerate() {
                let spare = (
                    if i > 0 { JOINT } else { 0.0 },
                    if i + 1 < pieces.len() { JOINT } else { 0.0 },
                );
                let reach = left.max(right) + JOINT;
                let area = (
                    a.0.min(b.0) - reach,
                    a.1.min(b.1) - reach,
                    a.0.max(b.0) + reach,
                    a.1.max(b.1) + reach,
                );
                for o in grid.candidates(map, area) {
                    if let Some(d) = depth(a, b, spare, left, right, &obstacles[o])
                        && deepest.is_none_or(|(m, _)| d > m)
                    {
                        deepest = Some((d, o));
                    }
                }
            }
            if let Some((d, o)) = deepest
                && d > EPS
                && d >= min_overlap
            {
                hits.push((e, d, obstacles[o].id.clone()));
            }
        }
        report(lif, &graph, t, &hits, &mut out, |n, edge, wall, by| {
            format!(
                "{n} edge(s): the corridor of this robot type reaches into a wall, rack or shelf; deepest: {edge} into {wall} by {by:.2} m"
            )
        });
    }
    out
}

/// The straight pieces of a path: a straight edge is one, a curve is cut.
fn pieces(path: &Path, longest: f64) -> Vec<(P, P)> {
    let length = path.length();
    let n = if path.is_straight() {
        1
    } else {
        (length / longest).ceil().max(1.0) as usize
    };
    let at = |i: usize| path.point_at(length * i as f64 / n as f64);
    (0..n).map(|i| (at(i), at(i + 1))).collect()
}

/// How far the obstacle is inside the area from `right` to `left` of the piece
/// `a`-`b` (m), measured across the piece; `None` if it is not inside. `spare`
/// is how much the area reaches before `a` and after `b`.
fn depth(a: P, b: P, spare: (f64, f64), left: f64, right: f64, o: &Obstacle) -> Option<f64> {
    let length = (b.0 - a.0).hypot(b.1 - a.1);
    if length <= 0.0 {
        return None;
    }
    let (ux, uy) = ((b.0 - a.0) / length, (b.1 - a.1) / length);
    // u along the piece, v to the left of it
    let local = |p: P| {
        let (x, y) = (p.0 - a.0, p.1 - a.1);
        (x * ux + y * uy, y * ux - x * uy)
    };
    let half = (left + right) / 2.0;
    // a filled shape round the whole piece
    let middle = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
    if o.closed && inside(&o.verts, middle) {
        return Some(half);
    }
    let mut deepest: Option<f64> = None;
    for (p, q) in segments(&o.verts, o.closed) {
        let ((pu, pv), (qu, qv)) = (local(p), local(q));
        // the part of p-q beside the piece: t from `lo` to `hi`
        let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
        let (start, end) = (-spare.0, length + spare.1);
        if (qu - pu).abs() < 1e-12 {
            if !(start..=end).contains(&pu) {
                continue;
            }
        } else {
            let (t0, t1) = ((start - pu) / (qu - pu), (end - pu) / (qu - pu));
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
            if lo > hi {
                continue;
            }
        }
        let (v0, v1) = (pv + lo * (qv - pv), pv + hi * (qv - pv));
        let (from, to) = (v0.min(v1).max(-right), v0.max(v1).min(left));
        if from > to {
            continue;
        }
        // the point of that range farthest from both borders
        let v = ((left - right) / 2.0).clamp(from, to);
        let d = (left - v).min(v + right);
        if deepest.is_none_or(|m| d > m) {
            deepest = Some(d);
        }
    }
    deepest
}

/// One finding per layout for the edges of `hits` (edge, amount, obstacle id),
/// with the text of `text` (count, worst edge, its obstacle, its amount).
fn report(
    lif: &Lif,
    graph: &Graph,
    t: &TypeRef,
    hits: &[(usize, f64, String)],
    out: &mut Vec<Finding>,
    text: impl Fn(usize, &str, &str, f64) -> String,
) {
    for layout in lif.origins.iter().flat_map(|o| &o.layouts) {
        let mine: Vec<&(usize, f64, String)> = hits
            .iter()
            .filter(|h| {
                layout
                    .edges
                    .iter()
                    .any(|e| e.edge_id == graph.edges[h.0].id)
            })
            .collect();
        let Some(worst) = mine.iter().max_by(|a, b| a.1.total_cmp(&b.1)) else {
            continue;
        };
        let ids: Vec<&str> = mine.iter().map(|h| graph.edges[h.0].id.as_str()).collect();
        let idx = LayoutIndex::new(layout);
        out.push(
            Finding::new(
                Level::Warning,
                CHECK,
                text(mine.len(), &graph.edges[worst.0].id, &worst.2, worst.1),
            )
            .layout(&layout.layout_id)
            .robot(&t.name)
            .with_places(idx.edges(ids.iter().copied()))
            .with_ids(ids),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One edge `E1` from (0, 0) to `end`, with `corridor` for the type ACME/X1.
    fn lif(end: P, corridor: &str, trajectory: &str) -> Lif {
        let ty = r#""mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
        serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"x","creator":"t","exportTimestamp":"2026-01-01T00:00:00Z","lifVersion":"1.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
            "nodes":[{{"nodeId":"A","mapId":"M","nodePosition":{{"x":0,"y":0}},"mobileRobotTypeNodeProperties":[{{{ty}}}]}},
                     {{"nodeId":"B","mapId":"M","nodePosition":{{"x":{},"y":{}}},"mobileRobotTypeNodeProperties":[{{{ty}}}]}}],
            "edges":[{{"edgeId":"E1","startNodeId":"A","endNodeId":"B","mobileRobotTypeEdgeProperties":[{{{ty},"corridor":{corridor}{trajectory}}}]}}]}}]}}]}}"#,
            end.0, end.1
        ))
        .expect("test LIF parses")
    }

    fn corridor(left: f64, right: f64, reference: &str) -> String {
        format!(
            r#"{{"maximumLeftWidth":{left},"maximumRightWidth":{right},"corridorReferencePoint":"{reference}"}}"#
        )
    }

    fn wall(from: P, to: P) -> GeometryFile {
        GeometryFile::from_json_str(&format!(
            r#"{{"version":1,"shapes":[{{"id":"W","mapId":"M","kind":"wall","shape":"polyline","vertices":[{{"x":{},"y":{}}},{{"x":{},"y":{}}}]}}]}}"#,
            from.0, from.1, to.0, to.1
        ))
        .expect("test geometry parses")
    }

    fn x1() -> Vec<TypeRef> {
        // body 1.0 x 0.6: half width 0.3
        vec![TypeRef::test_rect(
            "ACME/X1",
            Kinematics::Differential,
            1.0,
            0.6,
        )]
    }

    fn texts(f: &[Finding]) -> Vec<&str> {
        f.iter().map(|f| f.text.as_str()).collect()
    }

    #[test]
    fn narrow_only_where_the_corridor_bounds_the_outline() {
        let narrow = lif((10.0, 0.0), &corridor(1.0, 0.2, "CONTOUR"), "");
        let f = widths(&narrow, &x1());
        assert_eq!(f.len(), 1, "{:?}", texts(&f));
        assert_eq!(f[0].check, "corridor");
        assert_eq!(f[0].ids, ["E1"]);
        assert!(f[0].text.contains("E1 by 0.10 m"), "{}", f[0].text);
        let wide = lif((10.0, 0.0), &corridor(0.3, 0.3, "CONTOUR"), "");
        assert!(widths(&wide, &x1()).is_empty());
        let centre = lif((10.0, 0.0), &corridor(0.0, 0.0, "KINEMATIC_CENTER"), "");
        assert!(widths(&centre, &x1()).is_empty());
    }

    #[test]
    fn a_wall_inside_the_corridor_is_found_on_its_side() {
        // a wall 0.8 m to the left
        let w = wall((2.0, 0.8), (8.0, 0.8));
        let left = lif((10.0, 0.0), &corridor(1.0, 0.4, "CONTOUR"), "");
        let f = walls(&left, &x1(), &w, 0.25, 0.05);
        assert_eq!(f.len(), 1, "{:?}", texts(&f));
        assert!(
            f[0].text.contains("E1 into W[0] by 0.20 m"),
            "{}",
            f[0].text
        );
        let right = lif((10.0, 0.0), &corridor(0.4, 1.0, "CONTOUR"), "");
        assert!(walls(&right, &x1(), &w, 0.25, 0.05).is_empty());
        // the center may go 0.6 to the left, the body 0.3 further
        let centre = lif((10.0, 0.0), &corridor(0.6, 0.0, "KINEMATIC_CENTER"), "");
        let f = walls(&centre, &x1(), &w, 0.25, 0.05);
        assert!(f[0].text.contains("by 0.10 m"), "{:?}", texts(&f));
        // a wall across the edge: inside as far as the nearer border is away
        let across = wall((5.0, -3.0), (5.0, 3.0));
        let f = walls(&left, &x1(), &across, 0.25, 0.05);
        assert!(f[0].text.contains("by 0.70 m"), "{:?}", texts(&f));
    }

    #[test]
    fn a_curve_is_followed() {
        // a quarter circle of radius 5 round (0, 5), from (0, 0) to (5, 5)
        let arc = r#","trajectory":{"degree":2,"knotVector":[0,0,0,1,1,1],"controlPoints":[{"x":0,"y":0},{"x":5,"y":0,"weight":0.7071067811865476},{"x":5,"y":5}]}"#;
        let l = lif((5.0, 5.0), &corridor(1.0, 1.0, "CONTOUR"), arc);
        // a wall along the radius at 45 degrees, from `from` to `to` m off the center
        let radial = |from: f64, to: f64| {
            let c = std::f64::consts::FRAC_1_SQRT_2;
            wall((from * c, 5.0 - from * c), (to * c, 5.0 - to * c))
        };
        // outside the curve (the robot's right): from 5.6 m on, 0.4 m inside
        let f = walls(&l, &x1(), &radial(5.6, 8.0), 0.25, 0.05);
        assert!(f[0].text.contains("by 0.40 m"), "{:?}", texts(&f));
        // inside the curve (its left)
        let f = walls(&l, &x1(), &radial(2.0, 4.3), 0.25, 0.05);
        assert!(f[0].text.contains("by 0.30 m"), "{:?}", texts(&f));
        assert!(walls(&l, &x1(), &radial(6.1, 8.0), 0.25, 0.05).is_empty());
        assert!(walls(&l, &x1(), &radial(2.0, 3.9), 0.25, 0.05).is_empty());
    }
}
