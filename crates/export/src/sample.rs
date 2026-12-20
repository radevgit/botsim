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
/// snapshot is returned. `snapshots` must be ordered by time (a recording is). A robot
/// that starts `Turning` stays on its node while it turns (see [`TURN_RATE`]).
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
/// (status `Acting`, see below), whose route does not fit the layout, or whose end is
/// on its route only after a way round far longer than the straight line (its plan
/// changed) is interpolated as in [`sample`].
///
/// A robot that drives in a step and is turning on the spot at its node at the end (status
/// `Turning` in the end record) drives along its road to the node, its heading the road's,
/// and turns on the node over the last turn time (see [`drive_then_turn`]).
///
/// A robot that starts a step turning on the spot (status `Turning`) stays at its node for
/// the time its turn takes at [`TURN_RATE`], turning its heading, and then drives on (see
/// [`turn_then_drive`]). This applies to [`sample`] too.
///
/// A robot that acts at the start of a step (status `Acting`) stays at its action node
/// for the first [`ACT_HOLD`] of the step, then drives on with the end record's status
/// and speed. The hold is an assumption: the recording does not say when an action
/// ends. A start record with no route follows the road from its last node (see
/// [`along_road`]).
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
            if let Some(start) = a
                .robots
                .get(i)
                .filter(|s| s.status == StatusRecord::Turning)
            {
                turn_then_drive(layout, start, target, span, u, robot);
                continue;
            }
            if let Some(start) = a.robots.get(i).filter(|s| {
                s.status != StatusRecord::Acting && target.status == StatusRecord::Turning
            }) {
                drive_then_turn(layout, start, target, span, u, robot);
                continue;
            }
            if let (Some(layout), Some(start)) = (layout, a.robots.get(i)) {
                if start.status == StatusRecord::Acting {
                    hold_then_drive(layout, start, target, u, robot);
                    continue;
                }
                if let Some((x, y, heading)) = along_road(layout, start, target, u) {
                    robot.x = x;
                    robot.y = y;
                    robot.heading = heading;
                    // an idle start that is drawn driving shows the status of its end
                    if start.status == StatusRecord::Idle {
                        robot.status = target.status;
                    }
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

/// The turning speed (radians a second) of a robot that starts `Turning`: the recording
/// does not say how fast it turns. 0.6 is the `maximumAngularSpeed` of the forklift
/// factsheet of the warehouse6 runs; the other robot types may turn faster.
const TURN_RATE: f64 = 0.6;

/// A robot that starts `Turning` (on the spot, at its node) stays there while it turns to
/// the heading of the end record, at [`TURN_RATE`]: its heading turns over that time, its
/// position does not move. Then it drives on to the end record along its road (see
/// [`along_road`]), or on the straight line when there is no layout (as [`sample`]), with
/// the end record's status and speed.
fn turn_then_drive(
    layout: Option<&LayoutLine>,
    start: &RobotRecord,
    target: &RobotRecord,
    span: f64,
    u: f64,
    robot: &mut RobotRecord,
) {
    let turn_seconds = (turn(start.heading, target.heading, 1.0) - start.heading).abs() / TURN_RATE;
    let hold = if span > 0.0 {
        (turn_seconds / span).min(1.0)
    } else {
        0.0
    };
    if u < hold {
        robot.x = start.x;
        robot.y = start.y;
        robot.status = StatusRecord::Turning;
        robot.speed = start.speed;
        robot.heading = turn(start.heading, target.heading, u / hold);
        return;
    }
    let v = (u - hold) / (1.0 - hold);
    robot.status = target.status;
    robot.speed = target.speed;
    // the turn is over: the robot drives on from its node, as one that does not turn
    let mut driving = start.clone();
    driving.status = StatusRecord::Driving;
    match layout.and_then(|l| along_road(l, &driving, target, v)) {
        Some((x, y, heading)) => {
            robot.x = x;
            robot.y = y;
            robot.heading = heading;
        }
        None => {
            robot.x = start.x + (target.x - start.x) * v;
            robot.y = start.y + (target.y - start.y) * v;
            robot.heading = target.heading;
        }
    }
}

/// A robot that is not turning or acting at the start of a step, and is `Turning` at the end
/// (on the spot, at its node): it drives along its road to the node over the first part of
/// the step, its heading the road's direction there, then turns on the node over the last
/// turn time, at [`TURN_RATE`], from the direction it arrives with to the end's heading. The
/// turn time is the assumption: the recording does not say when the turn starts. Without a
/// layout the road is the straight line, and the heading is the start's until the turn.
fn drive_then_turn(
    layout: Option<&LayoutLine>,
    start: &RobotRecord,
    target: &RobotRecord,
    span: f64,
    u: f64,
    robot: &mut RobotRecord,
) {
    // the end record is `Turning`, so the road is followed to it as a driving robot's
    let mut arrive = target.clone();
    arrive.status = StatusRecord::Driving;
    let arrival = layout
        .and_then(|l| along_road(l, start, &arrive, 1.0))
        .map_or(start.heading, |(_, _, heading)| heading);
    let turn_seconds = (turn(arrival, target.heading, 1.0) - arrival).abs() / TURN_RATE;
    // a turn longer than the step is not shown: the robot drives the whole step
    let hold = if span > 0.0 && turn_seconds < span {
        turn_seconds / span
    } else {
        0.0
    };
    let drive_end = 1.0 - hold;
    if u < drive_end {
        let v = u / drive_end;
        robot.status = start.status;
        robot.speed = start.speed;
        match layout.and_then(|l| along_road(l, start, &arrive, v)) {
            Some((x, y, heading)) => {
                robot.x = x;
                robot.y = y;
                robot.heading = heading;
            }
            None => {
                robot.x = start.x + (target.x - start.x) * v;
                robot.y = start.y + (target.y - start.y) * v;
                robot.heading = start.heading;
            }
        }
        return;
    }
    // the turn on the node
    let w = (u - drive_end) / hold;
    robot.x = target.x;
    robot.y = target.y;
    robot.status = StatusRecord::Turning;
    robot.speed = target.speed;
    robot.heading = turn(arrival, target.heading, w);
}

/// The share of a step that starts with an `Acting` robot during which it stays at its
/// action node. The recording does not say when the action ends, so this half of the
/// step is an assumption.
const ACT_HOLD: f64 = 0.5;

/// A robot that acts at the start of a step stays at its action node, status `Acting`
/// and speed of the start, for the first [`ACT_HOLD`] of the step. Then it drives on
/// along its road (see [`along_road`], or the straight line) with the end record's
/// status and speed. The hold length is an assumption: the recording does not say when
/// the action ends.
fn hold_then_drive(
    layout: &LayoutLine,
    start: &RobotRecord,
    target: &RobotRecord,
    u: f64,
    robot: &mut RobotRecord,
) {
    if u < ACT_HOLD {
        robot.x = start.x;
        robot.y = start.y;
        robot.heading = start.heading;
        robot.status = StatusRecord::Acting;
        robot.speed = start.speed;
        return;
    }
    let v = (u - ACT_HOLD) / (1.0 - ACT_HOLD);
    robot.status = target.status;
    robot.speed = target.speed;
    match along_road(layout, start, target, v) {
        Some((x, y, heading)) => {
            robot.x = x;
            robot.y = y;
            robot.heading = heading;
        }
        None => {
            robot.x = start.x + (target.x - start.x) * v;
            robot.y = start.y + (target.y - start.y) * v;
            robot.heading = turn(start.heading, target.heading, v);
        }
    }
}

/// The pose at fraction `u` of the way from `start` to `end` along the route of
/// `start` (or, if `start` has no route, along the road from its last node to the first
/// node of the route of `end`); `None` if the robot does not move along that route
/// between the two.
fn along_road(
    layout: &LayoutLine,
    start: &RobotRecord,
    end: &RobotRecord,
    u: f64,
) -> Option<(f64, f64, f64)> {
    if turns_in_place(start) || turns_in_place(end) {
        return None;
    }
    // A start with no route at all follows the road between its nodes; a route that does
    // not fit the layout gives the chord.
    let route = match Route::of(layout, start) {
        Some(route) => route,
        None if no_route(start) => Route::between(layout, start, end)?,
        None => return None,
    };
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
    matches!(robot.status, StatusRecord::Turning)
}

/// The node of the robot's map that its position is on (within [`ON_ROUTE`]), the nearest
/// one if there are several.
fn node_at(layout: &LayoutLine, robot: &RobotRecord) -> Option<usize> {
    layout
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| n.map == robot.map)
        .map(|(i, n)| (i, (n.x - robot.x).hypot(n.y - robot.y)))
        .filter(|&(_, d)| d <= ON_ROUTE)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// Whether the record holds no route at all: no released or planned nodes or edges.
fn no_route(robot: &RobotRecord) -> bool {
    [&robot.released, &robot.planned]
        .iter()
        .all(|r| r.nodes.is_empty() && r.edges.is_empty())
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
        let who = Follower::of(layout, &robot.id)?;
        let mut pts: Vec<[f64; 2]> = Vec::new();
        append_plan(layout, &robot.released, who, &mut pts)?;
        append_plan(layout, &robot.planned, who, &mut pts)?;
        Route::from_points(pts)
    }

    /// The road for a `start` record that has no route: from its last node to the first
    /// node of the route of `end` (its released edges, else its planned ones, else its
    /// last node), over the layout edges by the shortest way. `None` if there is no such
    /// road.
    fn between(layout: &LayoutLine, start: &RobotRecord, end: &RobotRecord) -> Option<Route> {
        let who = Follower::of(layout, &start.id)?;
        // a start at tick 0 has no last node: the node it stands on serves
        let from = match start.last_node {
            Some(n) => n,
            None => node_at(layout, start)?,
        };
        let to = end
            .released
            .nodes
            .first()
            .or(end.planned.nodes.first())
            .copied()
            .or(end.last_node)?;
        let (nodes, edges) = shortest_path(layout, from, to)?;
        let mut pts: Vec<[f64; 2]> = Vec::new();
        append_plan(layout, &RouteRecord { nodes, edges }, who, &mut pts)?;
        Route::from_points(pts)
    }

    /// The route along the points `pts`, `None` if there are fewer than two.
    fn from_points(pts: Vec<[f64; 2]>) -> Option<Route> {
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
    who: Follower,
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
        let mut piece = edge_curve(layout, edge, who)?;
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

/// The shortest road from node `from` to node `to` over the layout edges (not the map
/// transitions), each driven from its start node to its end node, as the node reached
/// after each edge and the edges (the form of a [`RouteRecord`]). Edge length is its
/// `length`, or the straight distance of its nodes when that is zero. `None` if the
/// nodes are unknown, equal or no such road joins them.
fn shortest_path(layout: &LayoutLine, from: usize, to: usize) -> Option<(Vec<usize>, Vec<usize>)> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    let n = layout.nodes.len();
    if from >= n || to >= n || from == to {
        return None;
    }
    let mut adj: Vec<Vec<(usize, usize, u64)>> = vec![Vec::new(); n];
    for (k, e) in layout.edges.iter().enumerate() {
        if e.map_transition || e.start >= n || e.end >= n || e.start == e.end {
            continue;
        }
        let (a, b) = (&layout.nodes[e.start], &layout.nodes[e.end]);
        let len = if e.length > 0.0 {
            e.length
        } else {
            (b.x - a.x).hypot(b.y - a.y)
        };
        let cost = (len * 1000.0).round() as u64;
        // one-way: an edge is driven from its start to its end only
        adj[e.start].push((e.end, k, cost));
    }
    let mut dist = vec![u64::MAX; n];
    let mut via: Vec<Option<usize>> = vec![None; n];
    dist[from] = 0;
    let mut heap = BinaryHeap::new();
    heap.push(Reverse((0u64, from)));
    while let Some(Reverse((d, u))) = heap.pop() {
        if d > dist[u] {
            continue;
        }
        for &(v, k, cost) in &adj[u] {
            let nd = d + cost;
            if nd < dist[v] {
                dist[v] = nd;
                via[v] = Some(k);
                heap.push(Reverse((nd, v)));
            }
        }
    }
    if dist[to] == u64::MAX {
        return None;
    }
    let (mut nodes, mut edges) = (Vec::new(), Vec::new());
    let mut at = to;
    while at != from {
        let k = via[at]?;
        nodes.push(at);
        edges.push(k);
        at = layout.edges[k].start;
    }
    nodes.reverse();
    edges.reverse();
    Some((nodes, edges))
}

/// What picks the curve a robot follows on an edge.
#[derive(Clone, Copy)]
enum Follower<'a> {
    /// The robot's type, `manufacturer/seriesName`, as the layout line records it.
    Type(&'a str),
    /// For a robot the layout line gives no type (older recordings): the first letter of
    /// its serial number, taken to be the first letter of its series name (`ACME/Y-001`
    /// follows `ACME/Y2`).
    Letter(char),
}

impl<'a> Follower<'a> {
    /// The follower for the robot `id`; `None` if it has neither a type nor a letter.
    fn of(layout: &'a LayoutLine, id: &str) -> Option<Follower<'a>> {
        match layout.robots.iter().find(|r| r.id == id) {
            Some(robot) => Some(Follower::Type(&robot.robot_type)),
            None => series_letter(id).map(Follower::Letter),
        }
    }

    /// Whether this robot follows a path that lists the type `listed`.
    fn follows(self, listed: &str) -> bool {
        match self {
            Follower::Type(t) => listed == t,
            Follower::Letter(c) => {
                listed.split('/').nth(1).and_then(|s| s.chars().next()) == Some(c)
            }
        }
    }
}

/// The curve of `edge` for the robot `who`, from its start node to its end node. A path
/// lists the types that follow it; a type no path lists drives the straight line.
fn edge_curve(layout: &LayoutLine, edge: &EdgeRecord, who: Follower) -> Option<Vec<[f64; 2]>> {
    if edge.map_transition {
        return None;
    }
    let curve = edge
        .paths
        .iter()
        .find(|p| p.types.iter().any(|t| who.follows(t)));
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
    use botsim_record::{EdgePath, LayoutRobot, NodeRecord, RouteRecord, ShapeRecord};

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
                corridors: vec![],
            }],
            geometry: vec![],
            robots: vec![],
            areas: Vec::new(),
            start_unix_ms: None,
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
            job: false,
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
    fn the_curve_is_picked_by_the_robot_type_not_by_the_serial_number() {
        let snaps_of = |id: &str| {
            let at = |deg: f64| {
                let (x, y) = on_bow(deg);
                robot(id, x, y, 0.0, StatusRecord::Driving)
            };
            vec![snap(1.0, vec![at(10.0)]), snap(2.0, vec![at(50.0)])]
        };
        let typed = |id: &str, robot_type: &str| LayoutRobot {
            id: id.into(),
            robot_type: robot_type.into(),
        };
        // serial `C-001` of series `DR`: the bow, listed for `DR`, is its road
        let mut l = bow_layout();
        l.edges[0].paths[0].types = vec!["ACME/DR".into()];
        l.robots = vec![typed("ACME/C-001", "ACME/DR")];
        let s = sample_on_roads(&l, &snaps_of("ACME/C-001"), 1.5).unwrap();
        assert!((s.robots[0].x.hypot(s.robots[0].y) - 10.0).abs() < 1e-6);
        // serial `Y-001` of series `Y3`: the bow of `Y2` is not its road, so it gets
        // the chord
        let mut l = bow_layout();
        l.robots = vec![typed("ACME/Y-001", "ACME/Y3")];
        let snaps = snaps_of("ACME/Y-001");
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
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
    fn a_start_without_a_last_node_follows_the_road_from_its_node() {
        // tick 0: the robot stands on node 0 with no last node and no route; it drives
        // to node 1 along the bow, so it is drawn on the bow and shows the driving status
        let mut a = robot(
            "ACME/Y-001",
            10.0,
            0.0,
            90f64.to_radians(),
            StatusRecord::Idle,
        );
        a.last_node = None;
        a.planned = RouteRecord::default();
        let mut b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            140f64.to_radians(),
            StatusRecord::Driving,
        );
        b.planned = RouteRecord {
            nodes: vec![1],
            edges: vec![0],
        };
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&bow_layout(), &snaps, 1.5).unwrap();
        // halfway in time: halfway along the road from 0 to 50 degrees, i.e. 25 degrees
        let (ex, ey) = on_bow(25.0);
        let r = &s.robots[0];
        assert!(
            (r.x - ex).abs() < 1e-6 && (r.y - ey).abs() < 1e-6,
            "{} {}",
            r.x,
            r.y
        );
        assert_eq!(r.status, StatusRecord::Driving);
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
    fn a_turn_on_the_spot_turns_the_short_way_round() {
        // from 170 to -170 degrees the short way is through 180 degrees, not back through 0
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            170f64.to_radians(),
            StatusRecord::Turning,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            (-170f64).to_radians(),
            StatusRecord::Turning,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        // the turn takes 20 degrees at TURN_RATE; half way through it the heading is at 180
        let half = 20f64.to_radians() / TURN_RATE / 2.0;
        let s = sample_on_roads(&bow_layout(), &snaps, 1.0 + half).unwrap();
        assert!(
            (s.robots[0].heading.abs() - PI).abs() < 1e-9,
            "{}",
            s.robots[0].heading
        );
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
        // an empty plan: the start has no route, so the robot follows the road between its
        // last node (0) and the end's first node (1), the bow, not the chord. This case's
        // expectation changed for step (b) of the viewer step (approved by the user); the
        // two cases above still give the chord.
        a.planned = RouteRecord::default();
        let snaps = snaps_of(a);
        let s = sample_on_roads(&l, &snaps, 1.5).unwrap();
        let (ex, ey) = on_bow(30.0);
        assert!((s.robots[0].x - ex).abs() < 1e-6 && (s.robots[0].y - ey).abs() < 1e-6);
    }

    #[test]
    fn a_start_with_no_road_between_its_nodes_gets_the_chord_without_a_panic() {
        // With no plan, the robot follows the road between its last node and the end's
        // first node. This layout has no edges, so there is no road path and the chord
        // is used.
        let mut l = bow_layout();
        l.edges.clear();
        let mut a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Driving,
        );
        a.planned = RouteRecord::default();
        let mut b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            0.0,
            StatusRecord::Driving,
        );
        b.last_node = Some(1);
        b.planned = RouteRecord::default();
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        assert_eq!(sample_on_roads(&l, &snaps, 1.5), sample(&snaps, 1.5));
    }

    /// Nodes 0 (0, 0), 1 (10, 0) and 2 (10, 2), with one-way edges 0 -> 1, 1 -> 2 and 2 -> 0.
    fn one_way_triangle_layout() -> LayoutLine {
        let mut l = straight_layout();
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
            NodeRecord {
                id: "N2".into(),
                map: 0,
                x: 10.0,
                y: 2.0,
            },
        ];
        let edge = |k: usize, start: usize, end: usize| EdgeRecord {
            id: format!("E{k}"),
            start,
            end,
            length: 0.0,
            map_transition: false,
            paths: vec![],
            corridors: vec![],
        };
        l.edges = vec![edge(0, 0, 1), edge(1, 1, 2), edge(2, 2, 0)];
        l
    }

    #[test]
    fn a_route_without_a_plan_follows_one_way_edges_in_their_direction() {
        // From node 1 to node 0 the edge 0 -> 1 cannot be driven backwards. The road is
        // 1 -> 2 -> 0, about 12.2 m long, so half way (u = 0.5) is 6.1 m along: on the
        // edge 2 -> 0, at (10 - 10 f, 2 - 2 f) with f = 4.1 / sqrt(104).
        let l = one_way_triangle_layout();
        let mut a = robot("ACME/Y-001", 10.0, 0.0, 0.0, StatusRecord::Driving);
        a.last_node = Some(1);
        a.planned = RouteRecord::default();
        let mut b = robot("ACME/Y-001", 0.0, 0.0, 0.0, StatusRecord::Driving);
        b.last_node = Some(0);
        b.planned = RouteRecord::default();
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let s = sample_on_roads(&l, &snaps, 1.5).unwrap();
        let half = 0.5 * (2.0 + 104f64.sqrt());
        let f = (half - 2.0) / 104f64.sqrt();
        let (ex, ey) = (10.0 - 10.0 * f, 2.0 - 2.0 * f);
        let r = &s.robots[0];
        assert!(
            (r.x - ex).abs() < 1e-6 && (r.y - ey).abs() < 1e-6,
            "at ({}, {})",
            r.x,
            r.y
        );
    }

    #[test]
    fn a_one_way_edge_is_not_driven_backwards() {
        // Only the edge 0 -> 1 of the bow exists: there is no road from node 1 back to
        // node 0, so the robot gets the chord, and nothing panics.
        let mut a = robot(
            "ACME/Y-001",
            on_bow(90.0).0,
            on_bow(90.0).1,
            0.0,
            StatusRecord::Driving,
        );
        a.last_node = Some(1);
        a.planned = RouteRecord::default();
        let mut b = robot(
            "ACME/Y-001",
            on_bow(0.0).0,
            on_bow(0.0).1,
            0.0,
            StatusRecord::Driving,
        );
        b.last_node = Some(0);
        b.planned = RouteRecord::default();
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        assert_eq!(
            sample_on_roads(&bow_layout(), &snaps, 1.5),
            sample(&snaps, 1.5)
        );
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
                    corridors: vec![],
                })
                .collect(),
            geometry: vec![],
            robots: vec![],
            areas: Vec::new(),
            start_unix_ms: None,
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

    #[test]
    fn a_robot_that_starts_turning_stays_on_its_node_for_the_turn_time() {
        // A 90 degree turn at 0.6 rad/s (the forklift's maximum angular speed) takes about
        // 2.6 s. The snapshots are 10 s apart, so the robot stays on its node, turning, for
        // the first 26 % of the step, then drives on along the bow.
        let a = robot(
            "ACME/Y-008",
            on_bow(0.0).0,
            on_bow(0.0).1,
            0.0,
            StatusRecord::Turning,
        );
        let b = robot(
            "ACME/Y-008",
            on_bow(50.0).0,
            on_bow(50.0).1,
            90f64.to_radians(),
            StatusRecord::Driving,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(11.0, vec![b])];
        let l = bow_layout();
        let (nx, ny) = on_bow(0.0);

        // 25 %: still turning on the node, the heading part of the way round
        let turning = sample_on_roads(&l, &snaps, 3.5).unwrap().robots[0].clone();
        assert_eq!(turning.status, StatusRecord::Turning);
        assert!(
            (turning.x - nx).abs() < 1e-9 && (turning.y - ny).abs() < 1e-9,
            "{} {}",
            turning.x,
            turning.y
        );
        assert!(
            turning.heading > 0.0 && turning.heading < 90f64.to_radians(),
            "{}",
            turning.heading
        );

        // 28 %: the turn is over, the robot has left the node along the bow
        let driving = sample_on_roads(&l, &snaps, 3.8).unwrap().robots[0].clone();
        assert_eq!(driving.status, StatusRecord::Driving);
        assert!(
            ((driving.x - nx).powi(2) + (driving.y - ny).powi(2)).sqrt() > 0.05,
            "{} {}",
            driving.x,
            driving.y
        );

        // without a layout (the exporter's sample) the same hold
        let plain = sample(&snaps, 3.5).unwrap().robots[0].clone();
        assert!(
            (plain.x - nx).abs() < 1e-9 && (plain.y - ny).abs() < 1e-9,
            "{} {}",
            plain.x,
            plain.y
        );
    }

    #[test]
    fn a_robot_that_drives_to_a_node_where_it_turns_keeps_the_road_heading_until_the_node() {
        // It drives on the bow from 10 degrees to node 1 (0, 10), where it turns from the
        // road's direction (about 180) to 270 degrees: 90 degrees at TURN_RATE, 2.6 s. The
        // snapshots are 10 s apart, so the turn is the last 26 % of the step.
        let a = robot(
            "ACME/Y-008",
            on_bow(10.0).0,
            on_bow(10.0).1,
            100f64.to_radians(),
            StatusRecord::Driving,
        );
        let b = robot(
            "ACME/Y-008",
            on_bow(90.0).0,
            on_bow(90.0).1,
            270f64.to_radians(),
            StatusRecord::Turning,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(11.0, vec![b])];
        let l = bow_layout();
        let hold = (90f64.to_radians() / TURN_RATE) / 10.0;
        let drive_end = 1.0 - hold;

        // 50 %: still driving along the road; the heading is the road's direction there
        let driving = sample_on_roads(&l, &snaps, 6.0).unwrap().robots[0].clone();
        assert_eq!(driving.status, StatusRecord::Driving);
        let deg = 10.0 + 80.0 * (0.5 / drive_end);
        let (ex, ey) = on_bow(deg);
        assert!(
            (driving.x - ex).abs() < 0.05 && (driving.y - ey).abs() < 0.05,
            "{} {}",
            driving.x,
            driving.y
        );
        assert!(
            (driving.heading - (deg + 90.0).to_radians()).abs() < 0.02,
            "the road's direction, not the turn: {} degrees",
            driving.heading.to_degrees()
        );

        // 90 %: turning on the node, the heading part of the way round
        let turning = sample_on_roads(&l, &snaps, 10.0).unwrap().robots[0].clone();
        assert_eq!(turning.status, StatusRecord::Turning);
        let (nx, ny) = on_bow(90.0);
        assert!(
            (turning.x - nx).abs() < 1e-6 && (turning.y - ny).abs() < 1e-6,
            "{} {}",
            turning.x,
            turning.y
        );
        assert!(
            turning.heading > PI && turning.heading < 1.5 * PI,
            "{} degrees",
            turning.heading.to_degrees()
        );
    }

    #[test]
    fn a_road_is_followed_from_an_acting_start() {
        // Acting is not a turn on the spot: the start is at the node and the robot
        // drives on from it along the bow
        let a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Acting,
        );
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            1.0,
            StatusRecord::Driving,
        );
        let (x, y, _) = along_road(&bow_layout(), &a, &b, 0.5).expect("the bow is followed");
        let (ex, ey) = on_bow(30.0);
        assert!((x - ex).abs() < 1e-6 && (y - ey).abs() < 1e-6, "{x} {y}");
    }

    #[test]
    fn a_start_without_a_route_follows_the_road_to_the_end_route() {
        // the start record has no route: the road from its last node (0) to the first
        // node of the end's route (1) is followed, not the chord
        let mut a = robot(
            "ACME/Y-001",
            on_bow(10.0).0,
            on_bow(10.0).1,
            0.0,
            StatusRecord::Driving,
        );
        a.released = RouteRecord::default();
        a.planned = RouteRecord::default();
        let b = robot(
            "ACME/Y-001",
            on_bow(50.0).0,
            on_bow(50.0).1,
            1.0,
            StatusRecord::Driving,
        );
        let (x, y, _) = along_road(&bow_layout(), &a, &b, 0.5).expect("the bow is followed");
        let (ex, ey) = on_bow(30.0);
        assert!((x - ex).abs() < 1e-6 && (y - ey).abs() < 1e-6, "{x} {y}");
    }

    #[test]
    fn an_acting_robot_holds_at_its_node_until_halfway_then_drives_with_the_end_state() {
        // The sim does not record when an action ends, so the hold until the middle of the
        // step is an assumption: the robot is at its node, Acting and not moving, for the
        // first half; then it drives the bow with the end record's status and speed.
        let mut a = robot(
            "ACME/Y-001",
            on_bow(0.0).0,
            on_bow(0.0).1,
            90f64.to_radians(),
            StatusRecord::Acting,
        );
        a.speed = 0.0;
        let b = robot(
            "ACME/Y-001",
            on_bow(90.0).0,
            on_bow(90.0).1,
            180f64.to_radians(),
            StatusRecord::Driving,
        );
        let snaps = vec![snap(1.0, vec![a]), snap(2.0, vec![b])];
        let l = bow_layout();

        let held = sample_on_roads(&l, &snaps, 1.25).unwrap().robots[0].clone();
        assert_eq!(held.status, StatusRecord::Acting);
        assert_eq!(held.speed, 0.0);
        assert!(
            (held.x - 10.0).abs() < 1e-9 && held.y.abs() < 1e-9,
            "{} {}",
            held.x,
            held.y
        );

        let driving = sample_on_roads(&l, &snaps, 1.75).unwrap().robots[0].clone();
        assert_eq!(driving.status, StatusRecord::Driving);
        assert_eq!(driving.speed, 1.0);
        let (ex, ey) = on_bow(45.0);
        assert!(
            (driving.x - ex).abs() < 1e-6 && (driving.y - ey).abs() < 1e-6,
            "{} {}",
            driving.x,
            driving.y
        );
    }
}
