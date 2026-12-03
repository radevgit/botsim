//! The world at any moment, from the snapshots of a recording: robot poses are
//! interpolated between the two snapshots around the moment, so a video at 30
//! frames per second is smooth although the recording has fewer snapshots.
//!
//! [`sample`] moves each robot in a straight line between the two snapshots.
//! [`sample_on_roads`] moves it along its road instead: the curve of its edges, as
//! the robot drives it.

use std::f64::consts::{PI, TAU};

use botsim_record::{EdgeRecord, LayoutLine, RobotRecord, RouteRecord, SnapshotLine, StatusRecord};

/// The world at simulated time `t` (seconds).
///
/// Between two snapshots, the x and y of each robot move linearly and the
/// heading turns the short way; everything else (status, routes, blocking, lifts,
/// ...) is that of the earlier snapshot. A robot is interpolated only if both
/// snapshots list the same robots in the same order and the robot is on the same
/// map in both; otherwise it stays as it was in the earlier snapshot, because it
/// did not move continuously. Before the first and after the last snapshot, that
/// snapshot is returned. `snapshots` must be ordered by time (a recording is).
/// `None` if there are no snapshots. The result's `time` is `t`, clamped to the
/// recording.
pub fn sample(snapshots: &[SnapshotLine], t: f64) -> Option<SnapshotLine> {
    sample_with(snapshots, t, None)
}

/// Like [`sample`], but a robot that drives between two snapshots follows its road.
/// Its position is the point of its route (the planned edges of the earlier
/// snapshot, with their curves from `layout`) that lies the same fraction of the way
/// along the route as the interval, and its heading is the direction of the route
/// there. A robot that is not on its route at both snapshots, that turns on the spot
/// (status `Turning` or `Acting`), whose route does not fit the layout, or whose end is
/// on its route only after a way round far longer than the straight line (its plan
/// changed) is interpolated as in [`sample`].
pub fn sample_on_roads(
    layout: &LayoutLine,
    snapshots: &[SnapshotLine],
    t: f64,
) -> Option<SnapshotLine> {
    sample_with(snapshots, t, Some(layout))
}

fn sample_with(
    snapshots: &[SnapshotLine],
    t: f64,
    layout: Option<&LayoutLine>,
) -> Option<SnapshotLine> {
    let first = snapshots.first()?;
    let last = snapshots.last()?;
    if t <= first.time {
        return Some(first.clone());
    }
    if t >= last.time {
        return Some(last.clone());
    }
    // the first snapshot after t; the one before it is at or before t
    let next = snapshots.partition_point(|s| s.time <= t);
    let (a, b) = (&snapshots[next - 1], &snapshots[next]);
    let span = b.time - a.time;
    let u = if span > 0.0 { (t - a.time) / span } else { 0.0 };

    let mut out = a.clone();
    out.time = t;
    let same_robots = a.robots.len() == b.robots.len()
        && a.robots.iter().zip(&b.robots).all(|(p, q)| p.id == q.id);
    if same_robots {
        for (i, (robot, target)) in out.robots.iter_mut().zip(&b.robots).enumerate() {
            if robot.map != target.map {
                continue;
            }
            if let (Some(layout), Some(start)) = (layout, a.robots.get(i)) {
                if let Some((x, y, heading)) = along_road(layout, start, target, u) {
                    robot.x = x;
                    robot.y = y;
                    robot.heading = heading;
                    continue;
                }
            }
            robot.x += (target.x - robot.x) * u;
            robot.y += (target.y - robot.y) * u;
            robot.heading = turn(robot.heading, target.heading, u);
        }
    }
    Some(out)
}

/// How far (metres) a snapshot position may be from its route and still count as on it.
const ON_ROUTE: f64 = 0.25;

/// The pose at fraction `u` of the way from `start` to `end` along the route of
/// `start`; `None` if the robot does not move along that route between the two.
fn along_road(
    layout: &LayoutLine,
    start: &RobotRecord,
    end: &RobotRecord,
    u: f64,
) -> Option<(f64, f64, f64)> {
    if turns_in_place(start) || turns_in_place(end) {
        return None;
    }
    let route = Route::of(layout, start)?;
    let (s0, d0) = route.project([start.x, start.y]);
    let (s1, d1) = route.project([end.x, end.y]);
    if d0 > ON_ROUTE || d1 > ON_ROUTE || s1 <= s0 {
        return None;
    }
    // A route far longer than the straight line between the two positions: the plan
    // changed between the snapshots, and the end is on the old route only after a
    // long way round. The robot did not drive that way; interpolate it straight.
    let straight = (end.x - start.x).hypot(end.y - start.y);
    if s1 - s0 > 2.0 * straight + 1.0 {
        return None;
    }
    let (p, heading) = route.at(s0 + (s1 - s0) * u)?;
    Some((p[0], p[1], heading))
}

fn turns_in_place(robot: &RobotRecord) -> bool {
    matches!(robot.status, StatusRecord::Turning | StatusRecord::Acting)
}

/// A route as one polyline, with the distance along it at each point.
struct Route {
    pts: Vec<[f64; 2]>,
    cum: Vec<f64>,
}

impl Route {
    /// The route of `robot` in the layout: the curves of its released edges (the one it
    /// is on, and those it still holds ahead), then of its planned edges, in order.
    /// `None` if the lists do not fit the layout (missing edge or node, edges not joined
    /// as the lists say).
    fn of(layout: &LayoutLine, robot: &RobotRecord) -> Option<Route> {
        let letter = series_letter(&robot.id)?;
        let mut pts: Vec<[f64; 2]> = Vec::new();
        append_plan(layout, &robot.released, letter, &mut pts)?;
        append_plan(layout, &robot.planned, letter, &mut pts)?;
        if pts.len() < 2 {
            return None;
        }
        let mut cum = Vec::with_capacity(pts.len());
        let mut total = 0.0;
        cum.push(0.0);
        for w in pts.windows(2) {
            total += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            cum.push(total);
        }
        Some(Route { pts, cum })
    }

    /// The distance along the route of the point nearest to `p`, and that distance.
    fn project(&self, p: [f64; 2]) -> (f64, f64) {
        let mut best = (0.0, f64::INFINITY);
        for k in 0..self.pts.len().saturating_sub(1) {
            let (a, b) = (self.pts[k], self.pts[k + 1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dy * dy;
            let f = if len2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (p[0] - (a[0] + dx * f)).hypot(p[1] - (a[1] + dy * f));
            if d < best.1 {
                best = (self.cum[k] + f * (self.cum[k + 1] - self.cum[k]), d);
            }
        }
        best
    }

    /// The point at distance `s` along the route, and the direction of the route there
    /// (radians). `None` for a route with fewer than two points.
    fn at(&self, s: f64) -> Option<([f64; 2], f64)> {
        let n = self.pts.len();
        if n < 2 {
            return None;
        }
        let k = (0..n - 1).find(|&k| s <= self.cum[k + 1]).unwrap_or(n - 2);
        let (a, b) = (self.pts[k], self.pts[k + 1]);
        let len = self.cum[k + 1] - self.cum[k];
        let f = if len > 0.0 {
            ((s - self.cum[k]) / len).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some((
            [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f],
            (b[1] - a[1]).atan2(b[0] - a[0]),
        ))
    }
}

/// Append the curves of the edges of `plan` to `pts`, each walked from the node it does
/// not share with the next. Edge `k` joins node `k - 1` and node `k`; for `k = 0` the
/// node before is not in the plan. `None` if the plan does not fit the layout.
fn append_plan(
    layout: &LayoutLine,
    plan: &RouteRecord,
    letter: char,
    pts: &mut Vec<[f64; 2]>,
) -> Option<()> {
    let (nodes, edges) = (&plan.nodes, &plan.edges);
    if edges.is_empty() {
        return Some(());
    }
    if nodes.len() != edges.len() {
        return None;
    }
    for (k, &e) in edges.iter().enumerate() {
        let edge = layout.edges.get(e)?;
        let to = nodes[k];
        let from = if edge.end == to {
            edge.start
        } else if edge.start == to {
            edge.end
        } else {
            return None;
        };
        if k > 0 && from != nodes[k - 1] {
            return None;
        }
        let mut piece = edge_curve(layout, edge, letter)?;
        if from != edge.start {
            piece.reverse();
        }
        for p in piece {
            if pts.last() != Some(&p) {
                pts.push(p);
            }
        }
    }
    Some(())
}

/// The curve of `edge` for robots of series `letter` (the first letter of the series
/// name, as in `ACME/Y-001`), from its start node to its end node. A path lists the
/// types that follow it; a type no path lists drives the straight line.
fn edge_curve(layout: &LayoutLine, edge: &EdgeRecord, letter: char) -> Option<Vec<[f64; 2]>> {
    if edge.map_transition {
        return None;
    }
    let curve = edge.paths.iter().find(|p| {
        p.types
            .iter()
            .any(|t| t.split('/').nth(1).and_then(|s| s.chars().next()) == Some(letter))
    });
    if let Some(p) = curve.filter(|p| p.points.len() >= 2) {
        return Some(p.points.clone());
    }
    let a = layout.nodes.get(edge.start)?;
    let b = layout.nodes.get(edge.end)?;
    Some(vec![[a.x, a.y], [b.x, b.y]])
}

/// The series letter of a robot id such as `ACME/Y-001`: `Y`.
fn series_letter(id: &str) -> Option<char> {
    id.split('/').nth(1)?.chars().next()
}

/// From heading `from` towards `to` (radians), the short way, `u` of the way.
fn turn(from: f64, to: f64, u: f64) -> f64 {
    let mut delta = (to - from) % TAU;
    if delta > PI {
        delta -= TAU;
    } else if delta < -PI {
        delta += TAU;
    }
    from + delta * u
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_record::{EdgePath, NodeRecord, RouteRecord, ShapeRecord};

    /// A forklift (`Y`) on a quarter bow of radius 10 m, centred on the origin, from
    /// node 0 at (10, 0) to node 1 at (0, 10); the layout has one edge, 0 -> 1.
    fn bow_layout() -> LayoutLine {
        let points = (0..=90)
            .map(|d| {
                let t = (d as f64).to_radians();
                [10.0 * t.cos(), 10.0 * t.sin()]
            })
            .collect();
        LayoutLine {
            version: 1,
            maps: vec!["M".into()],
            nodes: vec![
                NodeRecord {
                    id: "N0".into(),
                    map: 0,
                    x: 10.0,
                    y: 0.0,
                },
                NodeRecord {
                    id: "N1".into(),
                    map: 0,
                    x: 0.0,
                    y: 10.0,
                },
            ],
            edges: vec![EdgeRecord {
                id: "N0-N1".into(),
                start: 0,
                end: 1,
                length: 0.0,
                map_transition: false,
                paths: vec![EdgePath {
                    types: vec!["ACME/Y2".into()],
                    points,
                }],
            }],
            geometry: vec![],
            robots: vec![],
        }
    }

    /// A straight layout: node 0 at (0, 0), node 1 at (10, 0), no curve.
    fn straight_layout() -> LayoutLine {
        let mut l = bow_layout();
        l.nodes = vec![
            NodeRecord {
                id: "N0".into(),
                map: 0,
                x: 0.0,
                y: 0.0,
            },
            NodeRecord {
                id: "N1".into(),
                map: 0,
                x: 10.0,
                y: 0.0,
            },
        ];
        l.edges[0].paths.clear();
        l
    }

    fn robot(id: &str, x: f64, y: f64, heading: f64, status: StatusRecord) -> RobotRecord {
        RobotRecord {
            id: id.into(),
            map: 0,
            x,
            y,
            heading,
            shape: ShapeRecord::Circle([0.0, 0.0, 0.4]),
            status,
            speed: 1.0,
            order: String::new(),
            last_node: Some(0),
            released: RouteRecord::default(),
            planned: RouteRecord {
                nodes: vec![1],
                edges: vec![0],
            },
            charge: None,
            charging: false,
            waiting: None,
        }
    }

    fn snap(time: f64, robots: Vec<RobotRecord>) -> SnapshotLine {
        SnapshotLine {
            tick: (time * 20.0).round() as u64,
            time,
            robots,
            reservations: vec![],
            blocking: vec![],
            overlapping: vec![],
            deadlocks: vec![],
            lifts: vec![],
            doors: vec![],
        }
    }

    /// The point at `deg` degrees on the bow of radius 10.
    fn on_bow(deg: f64) -> (f64, f64) {
        let t = deg.to_radians();
        (10.0 * t.cos(), 10.0 * t.sin())
    }

    #[test]
    fn a_robot_follows_the_bow_not_the_chord() {
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            100f64.to_radians(),
            StatusRecord::Driving,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            140f64.to_radians(),
            StatusRecord::Driving,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&bow_layout(), &snaps, 1.5).unwrap();
        let r = &s.robots[0];
        let (ex, ey) = on_bow(30.0);
        assert!(
            (r.x - ex).abs() < 1e-6 && (r.y - ey).abs() < 1e-6,
            "{} {}",
            r.x,
            r.y
        );
        // the chord midpoint lies 0.6 m inside the bow; the road point is on it
        assert!((r.x.hypot(r.y) - 10.0).abs() < 1e-6);
        // the heading is the direction of the bow at 30 degrees (120 degrees)
        assert!(
            (r.heading - 120f64.to_radians()).abs() < 0.02,
            "{}",
            r.heading
        );
    }

    #[test]
    fn the_released_edges_are_part_of_the_route() {
        // the robot is on the bow edge it still holds; its plan starts after that edge
        let mut a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            100f64.to_radians(),
            StatusRecord::Driving,
        );
        a.released = RouteRecord {
            nodes: vec![1],
            edges: vec![0],
        };
        a.planned = RouteRecord::default();
        let mut b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            140f64.to_radians(),
            StatusRecord::Driving,
        );
        b.planned = RouteRecord::default();
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&bow_layout(), &snaps, 1.5).unwrap();
        let (ex, ey) = on_bow(30.0);
        let r = &s.robots[0];
        assert!(
            (r.x - ex).abs() < 1e-6 && (r.y - ey).abs() < 1e-6,
            "{} {}",
            r.x,
            r.y
        );
    }

    #[test]
    fn on_a_straight_road_it_is_the_same_line() {
        let a = robot("ACME/Y-001", 0.0, 0.0, 0.0, StatusRecord::Driving);
        let b = robot("ACME/Y-001", 10.0, 0.0, 0.0, StatusRecord::Driving);
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&straight_layout(), &snaps, 1.25).unwrap();
        assert!((s.robots[0].x - 2.5).abs() < 1e-9 && s.robots[0].y.abs() < 1e-9);
        assert!(s.robots[0].heading.abs() < 1e-9);
    }

    #[test]
    fn at_the_snapshot_times_the_recorded_poses_are_returned() {
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Driving,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            0.0,
            StatusRecord::Driving,
        );
        let snaps = vec![snap(1.0, vec![a.clone()]), snap(2.0, vec![b.clone()])];
        let l = bow_layout();
        assert_eq!(sample_on_roads(&l, &snaps, 1.0).unwrap().robots[0], a);
        assert_eq!(sample_on_roads(&l, &snaps, 2.0).unwrap().robots[0], b);
    }

    #[test]
    fn a_robot_off_its_route_gets_the_chord() {
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Driving,
        );
        // 5 m off the bow at the end: not on the route
        let b = robot("ACME/Y-001", 0.0, 0.0, 0.0, StatusRecord::Driving);
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let l = bow_layout();
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
    }

    #[test]
    fn a_robot_turning_on_the_spot_gets_the_chord() {
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Turning,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            1.0,
            StatusRecord::Turning,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let l = bow_layout();
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
    }

    #[test]
    fn a_route_that_does_not_fit_the_layout_gets_the_chord_without_a_panic() {
        let mut a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Driving,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            0.0,
            StatusRecord::Driving,
        );
        let l = bow_layout();
        let snaps_of = |a: RobotRecord| vec![snap(1.0, vec![a]), snap(2.0, vec![b.clone()])];
        // an edge that is not in the layout
        a.planned.edges = vec![7];
        let snaps = snaps_of(a.clone());
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
        // a plan with the wrong number of nodes
        a.planned = RouteRecord {
            nodes: vec![1, 0],
            edges: vec![0],
        };
        let snaps = snaps_of(a.clone());
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
        // an empty plan
        a.planned = RouteRecord::default();
        let snaps = snaps_of(a);
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
    }

    #[test]
    fn a_route_far_longer_than_the_straight_line_is_interpolated_straight() {
        // The route runs 100 m east, 10 m north and 100 m back west, so its end, (0, 10),
        // is on it 210 m from the start, though only 10 m away in a straight line (the
        // plan changed between the snapshots). The robot cannot have driven that way in
        // 1 s: it moves straight, as in `sample`, not 100 m along the route.
        let layout = LayoutLine {
            version: 1,
            maps: vec!["M".into()],
            nodes: [(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (0.0, 10.0)]
                .iter()
                .enumerate()
                .map(|(i, &(x, y))| NodeRecord {
                    id: format!("N{i}"),
                    map: 0,
                    x,
                    y,
                })
                .collect(),
            edges: (0..3)
                .map(|k| EdgeRecord {
                    id: format!("N{k}-N{}", k + 1),
                    start: k,
                    end: k + 1,
                    length: 0.0,
                    map_transition: false,
                    paths: vec![],
                })
                .collect(),
            geometry: vec![],
            robots: vec![],
        };
        let mut a = robot("ACME/Y-001", 0.0, 0.0, 0.0, StatusRecord::Driving);
        a.planned = RouteRecord {
            nodes: vec![1, 2, 3],
            edges: vec![0, 1, 2],
        };
        let b = robot("ACME/Y-001", 0.0, 10.0, 0.0, StatusRecord::Driving);
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&layout, &snaps, 1.5).unwrap();
        assert_eq!(s, sample(&snaps, 1.5).unwrap());
        assert!(s.robots[0].x.abs() < 1e-9 && (s.robots[0].y - 5.0).abs() < 1e-9);
    }

    #[test]
    fn no_snapshots_no_sample_on_roads() {
        assert_eq!(sample_on_roads(&bow_layout(), &[], 1.0), None);
    }
}
