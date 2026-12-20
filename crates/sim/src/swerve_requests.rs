//! A robot that sees something on its line and can go round it inside the
//! corridor asks first (VDA 5050 `edgeRequest`).
//!
//! When the thing is within [`LOOK_AHEAD`] of the robot's front, on the straight
//! released line ahead, the robot works out the way round
//! ([`botsim_model::swerve`]). If there is one, it stands where that way begins.
//! If the thing is still on the same spot after [`WAIT_BEFORE_ROUND`], it states a
//! request for each edge the way runs along, and with them the way as its
//! `intermediatePath`; if the thing has gone or moved, it drives on. It does not
//! know what the thing is: a chair and a person are the same to it. Refused, it
//! removes the requests, does not ask again for that thing, and stays.
//!
//! All granted, it drives round: it keeps the requests until it is back on the
//! line, also if the thing goes, the order is cancelled or it breaks down
//! meanwhile.
//!
//! It drives round slowly ([`DRIVE_ROUND_SPEED`] unless the run says otherwise),
//! with its protective field on, so that the thing and anyone else in the field
//! stops it. The way is planned so that the field does not reach the thing.
//!
//! A way over a node passes beside it. A node is traversed only within its
//! `allowedDeviationXY`, so the order must give the node one that reaches the
//! place where the way crosses it, the robot must have nothing to do there, and
//! it must be one that drives through nodes.
//!
//! If a way round fits only with edges that are not released yet (the order's
//! horizon goes straight on), the robot stands where that way would begin and
//! looks again when more is released: driving on until its field stops it would
//! leave no room. It does so only if that place is not before the last node in
//! front of the thing. Short of that node, the controller may be waiting for the
//! robot to reach it before it releases more.
//!
//! If there is no way round, none it could still stop for, or none it may drive,
//! the robot does nothing here: its protective field stops it short of the thing.

use botsim_link::ids::{OrderId, RequestId};
use botsim_link::message::Millis;
use botsim_link::response::Grant;
use botsim_link::state::{EdgeRequest, RequestStatus, Waypoint};
use botsim_model::path::Path;
use botsim_model::safety::{FIELD_MARGIN, LATERAL_MARGIN, field_length};
use botsim_model::spec::{RobotSpec, Shape};
use botsim_model::swerve::{Object, swerve};

use crate::drive::{Driver, Pose, WayAhead};

/// How far ahead of its front (m) the robot sees a thing on its line (assumed).
pub const LOOK_AHEAD: f64 = 2.0;

/// How long (s) a robot stands where a way round begins before it asks for it.
pub const WAIT_BEFORE_ROUND: f64 = 3.0;

/// The fastest (m/s) a robot drives round a thing, unless the run says otherwise:
/// the speed a MiR250 keeps with reduced fields (its user guide, 7.19).
pub const DRIVE_ROUND_SPEED: f64 = 0.3;

/// The way round a robot is stopping for, standing at or driving.
#[derive(Debug, Clone)]
struct Open {
    object: Object,
    order_id: Option<OrderId>,
    /// The edges the way runs along, with their `sequenceId`s.
    edges: Vec<(usize, u32)>,
    /// The way off the line, from where the robot stands.
    way: Path,
    /// The radius (m) of its arcs.
    radius: f64,
    /// The `sequenceId` of the last of the edges and where on it (m) the way is
    /// back on the line.
    back: (u32, f64),
    /// Set while the robot drives round: the last edge's `sequenceId` and where on
    /// its new path (m) the robot is back on the line.
    round: Option<(u32, f64)>,
    /// Stated once the robot stands.
    requests: Vec<EdgeRequest>,
    path: Vec<Waypoint>,
    refused: bool,
}

/// A thing that was looked at and has no way round, with the line as it was
/// released then: more of it released, it is looked at again.
#[derive(Debug, Clone, PartialEq)]
struct Seen {
    object: Object,
    order_id: Option<OrderId>,
    last: u32,
}

/// A thing the robot stands back from until more of the line is released.
#[derive(Debug, Clone)]
struct Awaiting {
    seen: Seen,
    /// Where it stands: the edge's `sequenceId` and where on it (m).
    stop: (u32, f64),
}

#[derive(Debug, Clone, Default)]
pub(crate) struct SwerveRequester {
    open: Option<Open>,
    /// Set while no way is open.
    awaiting: Option<Awaiting>,
    no_way: Vec<Seen>,
    /// Seconds the robot has stood where a way round begins.
    stood: f64,
    /// The number of the last request.
    last_id: u32,
    /// The run's speed for driving round; `None`: [`DRIVE_ROUND_SPEED`].
    speed: Option<f64>,
}

impl SwerveRequester {
    /// Drive round things at most this fast (m/s).
    pub(crate) fn set_speed(&mut self, speed: f64) {
        self.speed = Some(speed);
    }

    /// How fast a robot with `spec` drives round.
    fn speed(&self, spec: &RobotSpec) -> f64 {
        self.speed
            .unwrap_or(DRIVE_ROUND_SPEED)
            .max(spec.min_speed)
            .min(spec.limits.max_speed)
    }

    /// Look at the things that are on the robot's floor now; `dt` is the length of
    /// a time step.
    pub(crate) fn look(
        &mut self,
        driver: &mut Driver,
        spec: &RobotSpec,
        things: &Things,
        now: Millis,
        dt: f64,
    ) {
        let there = things.there;
        let order_id = driver.order().map(|(id, _)| OrderId::new(id));
        let speed = self.speed(spec);
        self.stood = if driver.stands_at_stop() {
            self.stood + dt
        } else {
            0.0
        };
        // (half a step less: the times are sums of steps)
        let waited_enough = self.stood >= WAIT_BEFORE_ROUND - dt / 2.0;
        // a thing that is gone, or has moved, is another thing from now on
        self.no_way.retain(|seen| there(seen.object));
        if let Some(open) = &mut self.open {
            // once off the line it finishes the way, whatever happens
            if let Some((sequence_id, back)) = open.round {
                if driver.is_past(sequence_id, back) {
                    self.open = None;
                } else {
                    open.path_from(driver.pose(), now);
                }
                return;
            }
            let over = driver.is_canceled() || open.order_id != order_id || !there(open.object);
            if over {
                self.open = None;
                driver.set_stop_at(None);
            } else if driver.stands_at_stop() {
                if open.requests.is_empty() && !open.refused {
                    if waited_enough {
                        open.state_requests(&mut self.last_id, speed, now);
                    }
                } else if open.is_granted() {
                    open.start(driver, speed);
                }
            }
            return;
        }
        let mut waited = None;
        if let Some(wait) = &self.awaiting {
            let way = driver
                .way_ahead()
                .filter(|_| wait.seen.order_id == order_id && there(wait.seen.object));
            if way.as_ref().and_then(last_released) == Some(wait.seen.last) {
                return;
            }
            // more is released, or there is nothing to wait for: look afresh
            waited = Some(wait.stop);
            self.awaiting = None;
            driver.set_stop_at(None);
        }
        let Some(mut way) = driver.way_ahead() else {
            return;
        };
        // a robot braking for the place it waited at can still stop there
        if let Some(stop) = waited.and_then(|stop| along_the_way(&way, stop)) {
            way.can_stop = way.can_stop.min(stop);
        }
        let Some(((x, y), reach)) = sight(&way, spec, things.largest) else {
            return;
        };
        let objects = (things.around)(x, y, reach);
        let Some(object) = nearest_ahead(&way, spec, &objects) else {
            return;
        };
        let Some(last) = last_released(&way) else {
            return;
        };
        let seen = Seen {
            object,
            order_id: order_id.clone(),
            last,
        };
        if self.no_way.contains(&seen) {
            return;
        }
        // how far the field reaches on the way, and at least as far as it does when
        // the robot comes to where the way begins
        let field = field_length(speed, spec.limits.max_deceleration, dt)
            .max(FIELD_MARGIN + spec.limits.max_speed * dt);
        let released = way.pieces.get(..way.released).unwrap_or_default();
        let Ok(found) = swerve(released, &spec.shape, object, way.can_stop, field) else {
            match stop_for_more(&way, &spec.shape, object, field, driver.passes_through()) {
                Some(stop) => {
                    driver.set_stop_at(Some(stop));
                    self.awaiting = Some(Awaiting { seen, stop });
                }
                None => self.no_way.push(seen),
            }
            return;
        };
        // where the way begins and which edges it runs along
        let mut start = 0.0;
        let mut stop = None;
        let mut edges = Vec::new();
        let mut back = None;
        for (piece, &(edge, sequence_id)) in way.pieces.iter().zip(&way.edges) {
            let end = start + piece.path.length();
            if stop.is_none() && found.leaves_at < end {
                stop = Some((sequence_id, (found.leaves_at - start).max(0.0)));
            }
            if end > found.leaves_at + 1e-9 && start < found.back_at - 1e-9 {
                edges.push((edge, sequence_id));
                back = Some((sequence_id, found.back_at - start));
            }
            start = end;
        }
        let (Some(stop), Some(back)) = (stop, back) else {
            return;
        };
        // a way the robot may not drive is none: it does not ask for it
        let sequence_ids: Vec<u32> = edges.iter().map(|&(_, s)| s).collect();
        if driver.way_round(&sequence_ids, &found.aside).is_none() {
            self.no_way.push(seen);
            return;
        }
        driver.set_stop_at(Some(stop));
        self.open = Some(Open {
            object,
            order_id,
            back,
            edges,
            way: found.aside,
            radius: found.radius,
            round: None,
            requests: Vec::new(),
            path: Vec::new(),
            refused: false,
        });
    }

    /// The controller's answer to a request.
    pub(crate) fn respond(&mut self, request_id: &str, grant: Grant) {
        // (a grant is not taken back once the robot drives: no `releaseLossBehavior` yet)
        let Some(open) = self.open.as_mut().filter(|open| open.round.is_none()) else {
            return;
        };
        let Some(i) = open
            .requests
            .iter()
            .position(|r| r.id.as_str() == request_id)
        else {
            return;
        };
        match grant {
            Grant::Granted => open.requests[i].status = RequestStatus::Granted,
            Grant::Queued => open.requests[i].status = RequestStatus::Queued,
            // the requests are one way round: without one of them there is none
            Grant::Rejected | Grant::Revoked => {
                open.requests.clear();
                open.path.clear();
                open.refused = true;
            }
        }
    }

    /// Drop what is asked for: the order is cancelled or replaced. A robot that
    /// drives round keeps its requests: it is off the line.
    pub(crate) fn clear(&mut self) {
        self.open = self.open.take().filter(|open| open.round.is_some());
        self.awaiting = None;
    }

    /// The `edgeRequests` and `intermediatePath` the robot states; `None` while
    /// it asks for nothing.
    pub(crate) fn report(&self) -> (Option<Vec<EdgeRequest>>, Option<Vec<Waypoint>>) {
        match &self.open {
            Some(open) if !open.requests.is_empty() => {
                (Some(open.requests.clone()), Some(open.path.clone()))
            }
            _ => (None, None),
        }
    }

    /// Does the robot stand where a way round begins?
    pub(crate) fn is_waiting(&self, driver: &Driver) -> bool {
        (self.open.is_some() || self.awaiting.is_some()) && driver.stands_at_stop()
    }

    /// The thing the robot stands for, where a way round it begins.
    pub(crate) fn waited_for(&self, driver: &Driver) -> Option<Object> {
        if !driver.stands_at_stop() {
            return None;
        }
        let asked = self.open.as_ref().map(|open| open.object);
        asked.or_else(|| self.awaiting.as_ref().map(|wait| wait.seen.object))
    }
}

impl Open {
    fn is_granted(&self) -> bool {
        !self.requests.is_empty()
            && self
                .requests
                .iter()
                .all(|r| r.status == RequestStatus::Granted)
    }

    /// Leave the line.
    fn start(&mut self, driver: &mut Driver, speed: f64) {
        let (sequence_id, back_at) = self.back;
        let sequence_ids: Vec<u32> = self.edges.iter().map(|&(_, s)| s).collect();
        if let Some(back) =
            driver.drive_round(&sequence_ids, &self.way, back_at, self.radius, speed)
        {
            driver.set_stop_at(None);
            self.round = Some((sequence_id, back));
        }
    }

    /// The `intermediatePath` begins where the robot is: drop what is behind it.
    fn path_from(&mut self, pose: Pose, now: Millis) {
        let (sin, cos) = pose.heading.sin_cos();
        self.path
            .retain(|w| (w.x - pose.x) * cos + (w.y - pose.y) * sin > 1e-3);
        self.path.insert(
            0,
            Waypoint {
                x: pose.x,
                y: pose.y,
                theta: None,
                eta: now,
            },
        );
    }

    fn state_requests(&mut self, last_id: &mut u32, speed: f64, now: Millis) {
        for &(edge, sequence_id) in &self.edges {
            *last_id = last_id.wrapping_add(1);
            self.requests.push(EdgeRequest {
                id: RequestId::new(format!("c-{last_id}")),
                edge,
                sequence_id,
                status: RequestStatus::Requested,
            });
        }
        // the times are those of a robot that drives it all at that speed (assumed)
        let mut distance = 0.0;
        let mut before: Option<(f64, f64)> = None;
        for &(x, y) in self.way.points() {
            if let Some((a, b)) = before {
                distance += (x - a).hypot(y - b);
            }
            before = Some((x, y));
            let seconds = distance / speed;
            self.path.push(Waypoint {
                x,
                y,
                theta: None,
                eta: Millis(now.0.saturating_add((seconds * 1000.0) as i64)),
            });
        }
    }
}

/// The `sequenceId` of the last released edge of the line.
fn last_released(way: &WayAhead) -> Option<u32> {
    let i = way.released.checked_sub(1)?;
    way.edges.get(i).map(|&(_, sequence_id)| sequence_id)
}

/// Where `object` is: (m along the line from its start, m to the left of it).
fn on_the_way(way: &WayAhead, object: Object) -> Option<(f64, f64)> {
    let line = &way.pieces.first()?.path;
    let &(x0, y0) = line.points().first()?;
    let (sin, cos) = line.end_directions().0.sin_cos();
    let (dx, dy) = (object.x - x0, object.y - y0);
    Some((cos * dx + sin * dy, cos * dy - sin * dx))
}

/// How far (m) along the line the place `s` m along the edge `sequence_id` is.
fn along_the_way(way: &WayAhead, (sequence_id, s): (u32, f64)) -> Option<f64> {
    let i = way.edges.iter().position(|&(_, q)| q == sequence_id)?;
    let before: f64 = way.pieces.iter().take(i).map(|p| p.path.length()).sum();
    Some(before + s)
}

/// Where to stand and wait for more of the line to be released: the `sequenceId`
/// of an edge and where on it (m), the beginning of the way round `object` that
/// the line as planned has room for. `None` if it has none, if a robot that stops
/// at nodes could not drive it, or if it begins on an edge not released or before
/// the last node in front of the thing.
fn stop_for_more(
    way: &WayAhead,
    shape: &Shape,
    object: Object,
    field: f64,
    passes_through: bool,
) -> Option<(u32, f64)> {
    if way.released == way.pieces.len() {
        return None;
    }
    let found = swerve(&way.pieces, shape, object, way.can_stop, field).ok()?;
    let (middle, _) = on_the_way(way, object)?;
    let mut start = 0.0;
    // the last node (m along the line) that the thing does not reach
    let mut node = 0.0;
    let mut stop = None;
    let mut edges = 0;
    for (i, (piece, &(_, sequence_id))) in way.pieces.iter().zip(&way.edges).enumerate() {
        let end = start + piece.path.length();
        if end < middle - object.radius {
            node = end;
        }
        if stop.is_none() && found.leaves_at < end {
            if i >= way.released {
                return None;
            }
            stop = Some((sequence_id, (found.leaves_at - start).max(0.0)));
        }
        if end > found.leaves_at + 1e-9 && start < found.back_at - 1e-9 {
            edges += 1;
        }
        start = end;
    }
    if edges > 1 && !passes_through {
        return None;
    }
    stop.filter(|_| found.leaves_at >= node - 1e-9)
}

/// How far the body reaches ahead of the kinematic center, and half its width.
fn front_and_half_width(spec: &RobotSpec) -> (f64, f64) {
    match spec.shape {
        Shape::Rect {
            cx,
            half_length,
            half_width,
            ..
        } => (cx + half_length, half_width),
        Shape::Circle { cx, radius, .. } => (cx + radius, radius),
    }
}

/// Where [`nearest_ahead`] can see a thing of at most `largest` radius: within
/// the returned distance of the returned point.
fn sight(way: &WayAhead, spec: &RobotSpec, largest: f64) -> Option<((f64, f64), f64)> {
    let (front, half_width) = front_and_half_width(spec);
    // the point of the straight line the thing is measured on, at the robot: on a
    // curve the robot itself is not on that line
    let line = &way.pieces.first()?.path;
    let &(x0, y0) = line.points().first()?;
    let (sin, cos) = line.end_directions().0.sin_cos();
    // ahead and aside of that point added, as more than the distance
    let ahead = front.abs() + LOOK_AHEAD + largest;
    let aside = largest + half_width + LATERAL_MARGIN;
    Some(((x0 + cos * way.at, y0 + sin * way.at), ahead + aside))
}

/// The things on a robot's floor that are not robots, as it asks for them.
pub struct Things<'a> {
    /// `(x, y, reach)`: at least all things within `reach` metres of the point.
    pub around: &'a dyn Fn(f64, f64, f64) -> Vec<Object>,
    /// Is a thing, seen before, still on the floor?
    pub there: &'a dyn Fn(Object) -> bool,
    /// No thing has a larger radius than this among those that `around` leaves
    /// out when they are far.
    pub largest: f64,
}

/// The nearest thing on the line that the robot sees ahead of it.
fn nearest_ahead(way: &WayAhead, spec: &RobotSpec, objects: &[Object]) -> Option<Object> {
    let (front, half_width) = front_and_half_width(spec);
    let length: f64 = way.pieces.iter().map(|p| p.path.length()).sum();
    objects
        .iter()
        .filter_map(|&object| {
            let (along, aside) = on_the_way(way, object)?;
            let gap = along - object.radius - front - way.at;
            let on_the_line = aside.abs() <= object.radius + half_width + LATERAL_MARGIN;
            (on_the_line && along <= length && (0.0..=LOOK_AHEAD).contains(&gap))
                .then_some((along, object))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, object)| object)
}
