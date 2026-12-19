//! Turn a route into order messages ([`botsim_link::order`], VDA 5050 `order`)
//! with a release window.
//!
//! A [`Plan`] is the whole route: node `i` has `sequenceId` 2·i and edge `i`
//! (from node `i` to node `i + 1`) has 2·i + 1, so the numbering stays the same
//! in every update of the order (VDA 5050 §6.1). An order that starts at plan node
//! `from` therefore has the first step `from`.
//!
//! **Release window** ([`RELEASE_WINDOW`] = 2; S29 chose 3, then the user changed
//! it to 2 after seeing it): the robot's node and the next 2 nodes are released
//! (base); everything after is the
//! horizon, sent unreleased. An update, sent from the decision node (the last
//! released node), moves the window on.
//!
//! **Jobs** ([`Plan::for_job`]): `pick` at the pickup node and `drop` at the drop
//! node, both HARD; their duration is the simulator's per-type action time.
//! Action ids are `<type>-<plan node index>`, e.g. `pick-2`. An update re-sends
//! the decision node with its actions, as the standard describes; the robot
//! does not run them again.
//!
//! **Trips with several totes** ([`Plan::for_stops`]): a `pick` and a `drop` for
//! each job, several of them on one node if the jobs share it. Their ids also
//! name the job, `<type>-<plan node index>-<job id>`, e.g. `drop-7-12`: so they
//! differ, and the job is known from the action states.
//!
//! **Edge orientation** ([`build_order_with`]): for omnidirectional robots each edge
//! carries the LIF's orientation for the type. Not yet: `maximumSpeed`.
//!
//! **Corridor** ([`build_order_with`]): each edge carries the LIF's corridor for the
//! type, with `releaseRequired`: the robot must ask before it leaves the edge. A node
//! where the plan goes straight on between two such edges carries an
//! `allowedDeviationXY` across the line, so that a way round may pass beside it.

use std::f64::consts::FRAC_PI_2;

use botsim_link::ids::{ActionId, ActionType, OrderId};
use botsim_link::message::{Header, Millis, ToRobot, ToRobotBody};
use botsim_link::order::{
    Action, Blocking, Deviation, Leg, NodeAction, NodeDeviation, Order, OrderCorridor,
    OrientationType,
};
use botsim_model::angle::{angle_diff, normalize_angle};
use botsim_model::graph::{EdgeIdx, EdgeOrientation, Graph, NodeIdx};
use botsim_model::job::Job;
use botsim_model::robot::RobotNo;
use botsim_router::route::shortest_path;

/// How many nodes ahead of the robot are released.
pub const RELEASE_WINDOW: usize = 2;

/// How far along the line (m) the deviation at a node passed on a way round
/// reaches (assumed).
const DEVIATION_ALONG: f64 = 0.1;
/// Two edges go on in one straight line if their directions differ by no more
/// (rad): what a robot asks of a line it goes round on.
const SAME_DIRECTION: f64 = 1e-6;

/// Action type at the pickup node.
pub const PICK: &str = "pick";
/// Action type at the drop node.
pub const DROP: &str = "drop";

/// An action the plan has at a node.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct PlanAction {
    /// The action type, e.g. [`PICK`].
    pub kind: String,
    /// On a trip with several totes: the job whose tote it is.
    pub job: Option<u64>,
}

impl PlanAction {
    /// The action of a plan with one job.
    pub fn new(kind: &str) -> PlanAction {
        PlanAction {
            kind: kind.to_string(),
            job: None,
        }
    }
}

/// A whole route: `nodes.len() == edges.len() + 1`.
#[derive(Debug, Clone, PartialEq, Hash)]
pub struct Plan {
    pub nodes: Vec<NodeIdx>,
    pub edges: Vec<EdgeIdx>,
    /// Actions per node (same length as `nodes`); each runs as a HARD action
    /// (the robot stands still).
    pub actions: Vec<Vec<PlanAction>>,
}

impl Plan {
    /// The plan for `edges` (a route from `start`, e.g. from `shortest_path`).
    pub fn new(graph: &Graph, start: NodeIdx, edges: Vec<EdgeIdx>) -> Plan {
        let mut nodes = vec![start];
        nodes.extend(edges.iter().map(|&e| graph.edges[e].end));
        let actions = vec![Vec::new(); nodes.len()];
        Plan {
            nodes,
            edges,
            actions,
        }
    }

    /// The plan of a transport job for a robot standing on `at`: drive to the
    /// pickup node and `pick`, drive to the drop node and `drop`. `None` if a
    /// node cannot be reached.
    pub fn for_job(graph: &Graph, at: NodeIdx, job: &Job) -> Option<Plan> {
        let mut edges = shortest_path(graph, at, job.pickup)?;
        let pickup_at = edges.len();
        edges.extend(shortest_path(graph, job.pickup, job.drop)?);
        Plan::for_edges(graph, at, edges, pickup_at)
    }

    /// The plan of a transport job along a route that is already found: `edges`
    /// from `start`, the first `pickup_at` of them to the pickup node, where the
    /// robot does `pick`, the rest to the drop node, the last one, where it does
    /// `drop`. `None` if `pickup_at` is beyond the route or an edge is not in the
    /// graph.
    pub fn for_edges(
        graph: &Graph,
        start: NodeIdx,
        edges: Vec<EdgeIdx>,
        pickup_at: usize,
    ) -> Option<Plan> {
        if pickup_at > edges.len() || edges.iter().any(|&e| e >= graph.edges.len()) {
            return None;
        }
        let mut plan = Plan::new(graph, start, edges);
        let drop_at = plan.last();
        plan.actions[pickup_at].push(PlanAction::new(PICK));
        plan.actions[drop_at].push(PlanAction::new(DROP));
        Some(plan)
    }

    /// The plan of a trip with several totes along `edges` from `start`: at each
    /// stop (in route order) after `at` edges, the action of type `kind` for the
    /// job `job`. `None` if a stop is beyond the route or before the one before it,
    /// or an edge is not in the graph.
    pub fn for_stops(
        graph: &Graph,
        start: NodeIdx,
        edges: Vec<EdgeIdx>,
        stops: &[(usize, &str, u64)],
    ) -> Option<Plan> {
        if edges.iter().any(|&e| e >= graph.edges.len()) {
            return None;
        }
        let mut plan = Plan::new(graph, start, edges);
        let mut before = 0;
        for &(at, kind, job) in stops {
            if at < before {
                return None;
            }
            before = at;
            plan.actions.get_mut(at)?.push(PlanAction {
                kind: kind.to_string(),
                job: Some(job),
            });
        }
        Some(plan)
    }

    /// This route up to node `at`, then the route `then`, which starts there. The
    /// actions `then` has on its first node are dropped: a robot does not run the
    /// actions of the node an order update starts at.
    pub fn continued(&self, at: usize, then: Plan) -> Plan {
        let at = at.min(self.last());
        let mut plan = Plan {
            nodes: self.nodes[..=at].to_vec(),
            edges: self.edges[..at].to_vec(),
            actions: self.actions[..=at].to_vec(),
        };
        plan.nodes.extend(then.nodes.into_iter().skip(1));
        plan.edges.extend(then.edges);
        plan.actions.extend(then.actions.into_iter().skip(1));
        plan
    }

    /// Index of the last node.
    pub fn last(&self) -> usize {
        self.edges.len()
    }

    /// The last released node index when the robot is at node `at`.
    pub fn released_through(&self, at: usize, window: usize) -> usize {
        (at + window).min(self.last())
    }
}

/// What identifies and numbers one message.
#[derive(Debug, Clone)]
pub struct OrderHeader<'a> {
    /// The robot the order goes to.
    pub robot: RobotNo,
    /// The message's sequence number ([`Header::seq`]).
    pub seq: u32,
    pub time: Millis,
    pub order_id: &'a OrderId,
    pub order_update_id: u32,
}

/// The order (or update) message that starts at plan node `from` and releases
/// the plan up to node `released_through`.
///
/// `from` is 0 for a new order, or the decision node for an update; the first
/// node of an order is always released, so `from <= released_through` is
/// required. `None` if it is not (a caller bug), or if the message cannot be built.
pub fn build_order(
    graph: &Graph,
    h: &OrderHeader,
    plan: &Plan,
    from: usize,
    released_through: usize,
) -> Option<ToRobot> {
    build_order_with(graph, h, plan, from, released_through, None, None)
}

/// The deviation allowed at plan node `i` to the type `(manufacturer, series)`, so
/// that a way round may pass beside the node: an ellipse across the line, as wide as
/// a swerve can use. `None` unless the plan goes straight on there, on two edges with
/// a corridor, and has nothing to do at the node.
///
/// It is worked out from the plan, not from what is released, so that the node is
/// sent the same in every update.
fn straight_on(
    graph: &Graph,
    plan: &Plan,
    i: usize,
    (manufacturer, series): (&str, &str),
) -> Option<Deviation> {
    if i >= plan.last() || !plan.actions.get(i)?.is_empty() {
        return None;
    }
    let edge = |idx: usize| {
        let id = *plan.edges.get(idx)?;
        let edge = graph.edges.get(id)?;
        let corridor = edge.props_for(manufacturer, series)?.corridor?;
        let path = graph.edge_path(id, manufacturer, series);
        (!edge.map_transition && path.is_straight()).then(|| (path.end_directions(), corridor))
    };
    let ((_, arriving), before) = edge(i.checked_sub(1)?)?;
    let ((leaving, _), after) = edge(i)?;
    if angle_diff(arriving, leaving).abs() > SAME_DIRECTION {
        return None;
    }
    // (a swerve over the node stays inside both corridors, on one side of the line)
    let across = before
        .left
        .min(after.left)
        .max(before.right.min(after.right));
    // (the standard's `a` is the larger axis)
    (across > DEVIATION_ALONG).then(|| Deviation {
        a: across,
        b: DEVIATION_ALONG,
        theta: normalize_angle(leaving + FRAC_PI_2),
    })
}

/// Like [`build_order`]; with `orient` (manufacturer and series of the robot) every
/// edge carries the orientation the LIF gives that type on it (`orientationType`,
/// `orientation`), so that an omnidirectional robot faces as the layout says (along
/// the road for `TANGENTIAL` 0) instead of keeping its heading. An edge for which
/// the LIF gives none is sent without.
///
/// With `corridor_of` (manufacturer and series of the robot) every edge carries the
/// corridor the LIF gives that type on it, with `releaseRequired`.
pub fn build_order_with(
    graph: &Graph,
    h: &OrderHeader,
    plan: &Plan,
    from: usize,
    released_through: usize,
    orient: Option<(&str, &str)>,
    corridor_of: Option<(&str, &str)>,
) -> Option<ToRobot> {
    let released_through = released_through.min(plan.last());
    if from > released_through {
        return None; // the first node must be released
    }

    let legs = (from..plan.last())
        .map(|i| {
            let edge = *plan.edges.get(i)?;
            let props = corridor_of.and_then(|(m, s)| graph.edges.get(edge)?.props_for(m, s));
            let corridor = props.and_then(|p| p.corridor).map(|c| OrderCorridor {
                left: c.left,
                right: c.right,
                reference: c.reference,
                release_required: true,
            });
            graph.edges.get(edge)?;
            let given = orient.and_then(|(m, s)| graph.edge_orientation(edge, m, s));
            let (orientation_type, orientation) = match given {
                Some(EdgeOrientation::Tangential(a)) => {
                    (Some(OrientationType::Tangential), Some(a))
                }
                Some(EdgeOrientation::Global(a)) => (Some(OrientationType::Global), Some(a)),
                None => (None, None),
            };
            Some(Leg {
                edge,
                end: *plan.nodes.get(i + 1)?,
                // (an angle that is not finite is not sent)
                orientation: orientation.filter(|a| a.is_finite()),
                orientation_type,
                corridor,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let mut actions = Vec::new();
    for i in from..=plan.last() {
        for t in plan.actions.get(i)? {
            actions.push(NodeAction {
                node: u32::try_from(i - from).ok()?,
                action: Action {
                    id: ActionId::new(match t.job {
                        Some(job) => format!("{}-{i}-{job}", t.kind),
                        None => format!("{}-{i}", t.kind),
                    }),
                    kind: ActionType::new(t.kind.as_str()),
                    blocking: Blocking::Hard,
                },
            });
        }
    }
    // (an order checks that every sequence number fits the message's 32 bits)
    let order = Order::new(
        h.order_id.clone(),
        h.order_update_id,
        u32::try_from(from).ok()?,
        *plan.nodes.get(from)?,
        legs,
        // (an edge is released together with the node it leads to)
        u32::try_from(released_through - from).ok()?,
        actions,
    )
    .ok()?;
    let deviations = match corridor_of {
        Some(robot_type) => (from..=plan.last())
            .filter_map(|i| {
                Some(NodeDeviation {
                    node: u32::try_from(i - from).ok()?,
                    deviation: straight_on(graph, plan, i, robot_type)?,
                })
            })
            .collect(),
        None => Vec::new(),
    };
    let order = order.with_deviations(deviations).ok()?;

    Some(ToRobot {
        header: Header {
            robot: h.robot,
            seq: h.seq,
            time: h.time,
        },
        body: ToRobotBody::Order(order),
    })
}
