//! Answers to the corridor requests robots state (VDA 5050 `edgeRequest`).
//!
//! A robot that wants to go round something states a request for each edge whose
//! line it will leave, and the path it has planned (`intermediatePath`). All its
//! requests are one swerve and get one answer, from the traffic rules
//! ([`TrafficPolicy::swerve_take`]), which keep the floor the path takes:
//! - free: GRANTED;
//! - blocked: QUEUED, and asked again with each new report;
//! - REJECTED if the rules refuse, if an edge is not one released to the robot, or
//!   if there is no usable path (the whole corridor is never kept).
//!
//! An answer is sent when it changes. When a report no longer states any request
//! that was granted, the swerve is over and its floor is free again.

use std::collections::BTreeMap;
use std::hash::{Hash, Hasher};

use botsim_link::ids::RequestId;
use botsim_link::response::{Grant, Response};
use botsim_link::state::{EdgeRequest, RequestStatus, State};
use botsim_model::graph::{EdgeIdx, Graph, MapIdx};
use botsim_model::path::Path;

use crate::fleet::{Reports, Tasks};
use crate::policy::{SwerveAnswer, SwerveAsk, TrafficPolicy};

/// The longest path (m) and the most points a robot may ask with (assumed): a
/// swerve is a few metres, and checking a path costs by its length.
const MAX_PATH_LENGTH: f64 = 100.0;
const MAX_PATH_POINTS: usize = 1000;

/// A request: its id and the `sequenceId` of its edge, so that an id used again
/// for another edge is another request.
type Key = (RequestId, u32);

fn key(request: &EdgeRequest) -> Key {
    (request.id.clone(), request.sequence_id)
}

#[derive(Debug, Default)]
pub(crate) struct SwerveDesk {
    /// What each robot has been answered on the requests it states.
    answered: BTreeMap<usize, BTreeMap<Key, Grant>>,
}

impl SwerveDesk {
    /// The answers to send, as (robot, answer); none for a robot without a new
    /// report.
    pub(crate) fn answers<P: TrafficPolicy>(
        &mut self,
        graph: &Graph,
        reports: &Reports,
        tasks: &Tasks,
        policy: &mut P,
    ) -> Vec<(usize, Response)> {
        let mut answers = Vec::new();
        for (robot, known) in reports.known.iter().enumerate() {
            if !known.new {
                continue;
            }
            let state = &known.report.state;
            let requests = state.edge_requests.as_deref().unwrap_or_default();
            if requests.is_empty() && !self.answered.contains_key(&robot) {
                continue;
            }
            let sent = self.answered.entry(robot).or_default();
            let granted = |sent: &BTreeMap<Key, Grant>| sent.values().any(|&g| g == Grant::Granted);
            let held = granted(sent);
            sent.retain(|k, _| requests.iter().any(|q| key(q) == *k));
            if held && !granted(sent) {
                policy.swerve_over(robot);
            }
            // those that still wait for a yes or a no
            let open: Vec<&EdgeRequest> = requests
                .iter()
                .filter(|q| {
                    matches!(q.status, RequestStatus::Requested | RequestStatus::Queued)
                        && matches!(sent.get(&key(q)), None | Some(Grant::Queued))
                })
                .collect();
            if !open.is_empty() {
                let had: Vec<&EdgeRequest> = requests
                    .iter()
                    .filter(|q| sent.get(&key(q)) == Some(&Grant::Granted))
                    .collect();
                let answer = match swerve_of(robot, state, tasks, &open, &had) {
                    Some((map, aside, edges)) => policy.swerve_take(&SwerveAsk {
                        graph,
                        robot,
                        map,
                        aside: &aside,
                        edges: &edges,
                    }),
                    None => SwerveAnswer::Refused,
                };
                let grant = match answer {
                    SwerveAnswer::Free => Grant::Granted,
                    SwerveAnswer::Blocked(_) => Grant::Queued,
                    SwerveAnswer::Refused => Grant::Rejected,
                };
                for q in open {
                    if sent.insert(key(q), grant) != Some(grant) {
                        let response = Response {
                            request: q.id.clone(),
                            grant,
                            lease_expiry: None,
                        };
                        answers.push((robot, response));
                    }
                }
            }
            if sent.is_empty() {
                self.answered.remove(&robot);
            }
        }
        answers
    }

    /// Nothing is written while no robot has a request.
    pub(crate) fn hash_state(&self, h: &mut impl Hasher) {
        if !self.answered.is_empty() {
            self.answered.hash(h);
        }
    }
}

/// The swerve that the `open` requests of a robot ask for, together with those it
/// `had` granted: the map, the path and the edges. `None` if an open request is not
/// for an edge released to the robot, or the path cannot be used.
fn swerve_of(
    robot: usize,
    state: &State,
    tasks: &Tasks,
    open: &[&EdgeRequest],
    had: &[&EdgeRequest],
) -> Option<(MapIdx, Path, Vec<EdgeIdx>)> {
    let (route, order) = tasks.get(robot)?;
    if route.cancelling || state.order_id.as_ref() != Some(&order.order_id) {
        return None;
    }
    let at = state.last_step() as usize;
    // is the request for an edge ahead that the robot has been released?
    let released = |q: &EdgeRequest| {
        let step = (q.sequence_id / 2) as usize;
        q.sequence_id % 2 == 1
            && (at..route.released_through).contains(&step)
            && route.route.edges.get(step) == Some(&q.edge)
    };
    if !open.iter().all(|q| released(q)) {
        return None;
    }
    let edges = open
        .iter()
        .chain(had.iter().filter(|q| released(q)))
        .map(|q| q.edge)
        .collect();
    let map = state.position.as_ref()?.map;
    let points = state.intermediate_path.as_deref()?;
    if points.len() > MAX_PATH_POINTS {
        return None;
    }
    let points: Vec<(f64, f64)> = points.iter().map(|p| (p.x, p.y)).collect();
    let path = Path::polyline(&points).filter(|p| p.length() <= MAX_PATH_LENGTH)?;
    Some((map, path, edges))
}
