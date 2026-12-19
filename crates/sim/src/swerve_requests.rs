//! A robot that sees something on its line and can go round it inside the
//! corridor asks first (VDA 5050 `edgeRequest`).
//!
//! When the thing is within [`LOOK_AHEAD`] of the robot's front, on the straight
//! released line ahead, the robot works out the way round
//! ([`botsim_model::swerve`]). If there is one, it stands where that way begins,
//! states a request for each edge the way runs along, and with them the way as its
//! `intermediatePath`. Refused, it removes the requests, does not ask again for
//! that thing, and stays.
//!
//! All granted, it drives round: it keeps the requests until it is back on the
//! line, also if the thing goes, the order is cancelled or it breaks down
//! meanwhile.
//!
//! A way over a node passes beside it. A node is traversed only within its
//! `allowedDeviationXY`, so the order must give the node one that reaches the
//! place where the way crosses it, the robot must have nothing to do there, and
//! it must be one that drives through nodes.
//!
//! If there is no way round, none it could still stop for, or none it may drive,
//! the robot does nothing here: its protective field stops it short of the thing.

use botsim_link::ids::{OrderId, RequestId};
use botsim_link::message::Millis;
use botsim_link::response::Grant;
use botsim_link::state::{EdgeRequest, RequestStatus, Waypoint};
use botsim_model::path::Path;
use botsim_model::safety::LATERAL_MARGIN;
use botsim_model::spec::{RobotSpec, Shape};
use botsim_model::swerve::{Object, swerve};

use crate::drive::{Driver, Pose, WayAhead};

/// How far ahead of its front (m) the robot sees a thing on its line (assumed).
pub const LOOK_AHEAD: f64 = 2.0;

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

#[derive(Debug, Clone, Default)]
pub(crate) struct SwerveRequester {
    open: Option<Open>,
    no_way: Vec<Seen>,
    /// The number of the last request.
    last_id: u32,
}

impl SwerveRequester {
    /// Look at the things that are on the robot's floor now.
    pub(crate) fn look(
        &mut self,
        driver: &mut Driver,
        spec: &RobotSpec,
        objects: &[Object],
        now: Millis,
    ) {
        let order_id = driver.order().map(|(id, _)| OrderId::new(id));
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
            let over = driver.is_canceled()
                || open.order_id != order_id
                || !objects.contains(&open.object);
            if over {
                self.open = None;
                driver.set_stop_at(None);
            } else if driver.stands_at_stop() {
                if open.requests.is_empty() && !open.refused {
                    open.state_requests(&mut self.last_id, spec, now);
                } else if open.is_granted() {
                    open.start(driver);
                }
            }
            return;
        }
        if objects.is_empty() {
            self.no_way.clear();
            return;
        }
        let Some(way) = driver.way_ahead() else {
            return;
        };
        let Some(object) = nearest_ahead(&way, spec, objects) else {
            return;
        };
        let Some(&(_, last)) = way.edges.last() else {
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
        let Ok(found) = swerve(&way.pieces, &spec.shape, object, way.can_stop) else {
            self.no_way.push(seen);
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
    }

    /// The thing the robot is driving round.
    pub(crate) fn passing(&self) -> Option<Object> {
        let open = self.open.as_ref()?;
        open.round.map(|_| open.object)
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
        self.open.is_some() && driver.stands_at_stop()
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
    fn start(&mut self, driver: &mut Driver) {
        let (sequence_id, back_at) = self.back;
        let sequence_ids: Vec<u32> = self.edges.iter().map(|&(_, s)| s).collect();
        if let Some(back) = driver.drive_round(&sequence_ids, &self.way, back_at, self.radius) {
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

    fn state_requests(&mut self, last_id: &mut u32, spec: &RobotSpec, now: Millis) {
        for &(edge, sequence_id) in &self.edges {
            *last_id = last_id.wrapping_add(1);
            self.requests.push(EdgeRequest {
                id: RequestId::new(format!("c-{last_id}")),
                edge,
                sequence_id,
                status: RequestStatus::Requested,
            });
        }
        // the times are those of a robot that drives it at its top speed (assumed)
        let mut distance = 0.0;
        let mut before: Option<(f64, f64)> = None;
        for &(x, y) in self.way.points() {
            if let Some((a, b)) = before {
                distance += (x - a).hypot(y - b);
            }
            before = Some((x, y));
            let seconds = distance / spec.limits.max_speed;
            self.path.push(Waypoint {
                x,
                y,
                theta: None,
                eta: Millis(now.0.saturating_add((seconds * 1000.0) as i64)),
            });
        }
    }
}

/// The nearest thing on the line that the robot sees ahead of it.
fn nearest_ahead(way: &WayAhead, spec: &RobotSpec, objects: &[Object]) -> Option<Object> {
    let (front, half_width) = match spec.shape {
        Shape::Rect {
            cx,
            half_length,
            half_width,
            ..
        } => (cx + half_length, half_width),
        Shape::Circle { cx, radius, .. } => (cx + radius, radius),
    };
    let line = &way.pieces.first()?.path;
    let &(x0, y0) = line.points().first()?;
    let (sin, cos) = line.end_directions().0.sin_cos();
    let length: f64 = way.pieces.iter().map(|p| p.path.length()).sum();
    objects
        .iter()
        .filter_map(|&object| {
            let (dx, dy) = (object.x - x0, object.y - y0);
            let (along, aside) = (cos * dx + sin * dy, cos * dy - sin * dx);
            let gap = along - object.radius - front - way.at;
            let on_the_line = aside.abs() <= object.radius + half_width + LATERAL_MARGIN;
            (on_the_line && along <= length && (0.0..=LOOK_AHEAD).contains(&gap))
                .then_some((along, object))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, object)| object)
}
