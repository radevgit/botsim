//! The traffic module (`botsim-traffic`) behind the server's slot for the traffic
//! rules ([`crate::policy`]); `botsim` uses it for a scenario with
//! `policy = "traffic"`. This adapter only translates: who may go now is decided by
//! the module.
//!
//! **Robots.** The controller numbers them in the order of its fleet; the module in
//! the order it gets them. A robot goes into the module standing on its node, the
//! first time the controller says it has no job.
//!
//! **Conflicts.** The module orders every conflict of the map, so the adapter
//! computes the whole map itself, from the layout and the robot types it is given,
//! and leaves aside the lists given to the policy
//! ([`TrafficPolicy::conflicts`]). A robot whose safety stop is on also waits for
//! one its protective field reaches; with [`MapOptions::protective_field`] the map
//! counts what the field of a standing robot reaches along an edge, so that the
//! order covers that wait.
//!
//! **Progress.** The controller's calls carry no order id. When a robot gets a
//! route, its state still names the order before; such states are not about the new
//! route and are skipped.
//!
//! **Routes.** The module takes as much of a route as it can order and, in every
//! release, more when it can. While it can take nothing, it asks for another way,
//! as it does for a robot on a ring of waiting robots. The controller can only be
//! told nodes to keep clear of, so an edge to avoid is given as the node it ends
//! at.
//!
//! **A job for a robot on a parking trip** ([`TrafficPolicy::extend_route`]) is
//! taken whole or not at all ([`Traffic::change_whole`]): if the first part of the
//! new route cannot be placed, nothing changes and the robot keeps its trip. Every
//! other change of a route is said to the module after the fact
//! ([`Traffic::change`]).
//!
//! **Who holds a robot back** is what the module says. At the end of what is taken
//! of its route, it is who holds its next node, where somebody does. Else it is
//! who is ordered before it at its next node, or who keeps the rest from being
//! taken; of several, the one with the lowest module number is named.
//!
//! **How far ahead** the module takes routes is its own setting ([`Claims`],
//! [`TrafficAdapter::with_claims`]); without it there is no limit.
//!
//! **Who holds a node or an edge** (`node_holder`, `edge_holder`, asked for the
//! route load and by the dispatcher for free chargers and parking places) is the
//! module's holder query: the piece is released to the robot and it has not left
//! it. A robot without a route holds the node it stands on, once it is in the
//! module. What the module only has in a robot's part of a route, and has not
//! released, has no holder, and neither has a piece that only conflicts with a held
//! one. What was released of a refused or cancelled order stays held until the robot
//! is proven not to drive it any more (see below). The adapter asks the module for all
//! holders at the first query after a change of the module and keeps the answer until
//! the next change, so a route is planned without asking the module for every piece of
//! the layout.
//!
//! **Refused and cancelled orders** ([`TrafficPolicy::route_dropped`]). The
//! controller gives up a route that the robot refused, that could not be sent, or
//! whose cancelling is over. The module cuts the route at the last node released
//! to the robot (its orders beyond go), and what is released and not left stays
//! held. It is freed beyond the node the robot stands on once the robot is proven
//! not to drive it: (a) for a route whose `cancelOrder` was sent, the cancel is
//! `FINISHED`, or `FAILED` with `NO_ORDER_TO_CANCEL` (the robot has no order), the
//! robot is not driving, has no node or edge left and stands on a node; (b) for a
//! new order the robot refused and never took, the robot is not driving, has
//! nothing left of the order it has, stands on the order's first node, and its
//! state does not name the refused order. A route never sent was never driven: its
//! pieces are freed at once. (a) is the module's confirmation; (b) goes beyond the
//! module's wording, and a robot that drops its action states keeps the road held.
//!
//! **What a watcher is shown** (`reservations`, asked only of a watched run) is the
//! same table: for each robot the nodes and edges it holds, in index order. Robots
//! that hold nothing are left out, as for the baseline. Nothing is changed by asking.
//!
//! **RELEASE zones.** The site's RELEASE zones are given to the module at the start,
//! as the pieces (nodes and edges) on which a robot of each type is inside a zone:
//! a node whose point is inside, an edge whose driven path has a point inside
//! (border included), the path being the one the simulated robot follows for its
//! type. A zone request is answered by the module ([`Traffic::zone_request`]):
//! GRANTED once while a piece of the zone is released to the robot and not left,
//! else QUEUED once. Nothing is rejected or revoked. A robot that waits for a zone
//! is shown the robots that hold a piece inside it ([`TrafficPolicy::zone_blockers`]).
//!
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use botsim_layout::junctions::{junctions, merges};
use botsim_link::ids::{OrderId, RequestId};
use botsim_link::response::Grant;
use botsim_link::state::{ActionStatus, ErrorKind, RequestStatus, State, ZoneRequestType};
use botsim_link::zone_set::ZoneSet;
use botsim_model::errors::ErrorType;
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx, TypeIdx};
use botsim_model::reservation::Reservation;
use botsim_model::zones::{AreaKind, contains_point, touches};
use botsim_space::{MapOptions, TypeRef};
use botsim_traffic::{
    Cancel, NotAdded, Piece, Report, Route, Spots, Traffic, ZoneAnswer as Answer,
};
use vdma_lif::Lif;

/// How far ahead the module takes routes.
pub use botsim_traffic::Claims;

use crate::order_builder::Plan;
use crate::policy::{
    Ask, Fleet, Release, Reroute, Setup, SwerveAnswer, SwerveAsk, TrafficPolicy, ZoneAnswer,
    ZoneWait,
};
use crate::standing::Standing;
use crate::swerve_check::{Closed, Floor, Holding, Outlines};

/// The module and what is kept of its holders: the two are apart from the rest so
/// that the module can be changed only through [`Module::change`](module::Module::change),
/// which drops the holders.
mod module {
    use std::collections::BTreeMap;
    use std::sync::OnceLock;

    use botsim_model::graph::{EdgeIdx, NodeIdx};
    use botsim_traffic::Traffic;

    /// Who holds which node and edge, by the controller's numbers; what it does
    /// not name is not held.
    #[derive(Debug, Default)]
    pub(super) struct Held {
        pub nodes: BTreeMap<NodeIdx, usize>,
        pub edges: BTreeMap<EdgeIdx, usize>,
    }

    #[derive(Debug)]
    pub(super) struct Module {
        traffic: Traffic,
        /// Set by the first holder query after a change.
        held: OnceLock<Held>,
    }

    impl Module {
        pub fn new(traffic: Traffic) -> Module {
            Module {
                traffic,
                held: OnceLock::new(),
            }
        }

        /// To ask the module.
        pub fn get(&self) -> &Traffic {
            &self.traffic
        }

        /// To change the module: who holds what is asked anew after it.
        pub fn change(&mut self) -> &mut Traffic {
            self.held.take();
            &mut self.traffic
        }

        /// Who holds what now; `ask` finds it out if the module has changed since
        /// it was asked last.
        pub fn held(&self, ask: impl FnOnce(&Traffic) -> Held) -> &Held {
            self.held.get_or_init(|| ask(&self.traffic))
        }
    }
}

use module::{Held, Module};

/// The traffic module as a traffic policy.
#[derive(Debug)]
pub struct TrafficAdapter {
    module: Module,
    /// How many nodes the layout has.
    node_count: usize,
    /// By edge index: the node the edge ends at.
    edge_ends: Vec<NodeIdx>,
    /// By controller number: the type, `manufacturer/seriesName`.
    types: Vec<String>,
    /// By controller number: the type's number in the module (`usize::MAX` for a
    /// type the conflict map does not have).
    type_numbers: Vec<usize>,
    /// By controller number; `None` for a robot the module does not have.
    robots: Vec<Option<Robot>>,
    /// By module number: the controller's number of that robot.
    by_number: BTreeMap<usize, usize>,
    /// The controller's time at the last cycle, in seconds.
    now: f64,
    /// How long each robot has stood on its node, and how often it was asked for a
    /// new route behind a standing robot (R1, see `standing`).
    standing: Standing,
    /// By node index: a charger interaction node (a charger bow), as the router names
    /// them (R2, see `charger_bows`).
    bows: Vec<bool>,
    /// The robot types of the conflict map: name, manufacturer and series (the
    /// path a robot of the type drives on an edge comes from these).
    specs: Vec<(String, String, String)>,
    /// The ids of the site's zone sets.
    zone_sets: Vec<String>,
    /// The answers sent last, by robot and request: GRANTED or QUEUED.
    answered: BTreeMap<(usize, RequestId), Grant>,
    /// By controller number: the robots that keep the zone of a waiting robot out,
    /// at the last answer.
    zone_kept: BTreeMap<usize, Vec<usize>>,
    /// The RELEASE zones given to the module, by zone set id and zone id: the
    /// pieces inside each, by the robot type's number in the module.
    zone_inside: Vec<(String, String, BTreeMap<usize, BTreeSet<Piece>>)>,
    /// By controller number: the route the controller gave up whose pieces the module
    /// still holds, until the robot is proven not to drive them (see
    /// `settle` below).
    given_up: BTreeMap<usize, GivenUp>,
    /// The stubs given to the module as zones: the zone id (the place) and its pieces.
    stub_zones: Vec<(String, BTreeSet<Piece>)>,
    /// Outlines for [`TrafficPolicy::swerve_take`], filled as it is asked.
    outlines: Outlines,
    /// By controller number: the swerve the robot has been allowed, until
    /// [`TrafficPolicy::swerve_over`] or its route is given up.
    swerves: BTreeMap<usize, Allowed>,
    /// The node-edge conflicts of the map: a robot on the node is in the way of one
    /// that drives the edge ([`TrafficPolicy::in_the_way`]).
    node_edge: BTreeSet<(NodeIdx, EdgeIdx)>,
    /// By controller number: the robots asked to step aside (yield) for a robot that
    /// waits behind them, and the nodes the step must keep off (the waiting robot's
    /// route and the nodes it needs). Kept until the robot is on its node and asked.
    yield_asks: BTreeMap<usize, BTreeSet<NodeIdx>>,
    /// By controller number: the last node of its route the module may be given,
    /// for a robot that waits for a lift ([`TrafficPolicy::claim_limit`]).
    claims: BTreeMap<usize, usize>,
    /// By controller number: where the route the module has was cut (see
    /// [`TrafficAdapter::cut`]).
    claimed: BTreeMap<usize, usize>,
}

/// A swerve a robot has been allowed and not yet finished.
#[derive(Debug)]
struct Allowed {
    floor: Floor,
    /// By robot type name: what other robots of the type may not be released onto.
    closed: BTreeMap<String, Closed>,
    /// Its route was given up: it goes once the robot is proven not to drive that.
    given_up: bool,
}

/// A route the controller gave up, of which the module holds what was released.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct GivenUp {
    /// Its order. The robot's cancel action for it is `cancel-<order>`, as the
    /// controller names it.
    order: OrderId,
    /// The node the order starts on.
    start: NodeIdx,
}

/// What the adapter knows of a robot of the module.
#[derive(Debug, Hash)]
struct Robot {
    /// Its number in the module.
    number: usize,
    /// The order id its state showed when it got its route (`Some(None)`: it
    /// showed none); `None` before it has one. States that show it are not about
    /// the route.
    order_before: Option<Option<OrderId>>,
    /// A new order the module has not started: it does not have the robot at the
    /// end of the order before.
    pending: Option<Route>,
}

/// The zone set the stubs of the layout are given in ([`add_stub_zones`]). The site's own
/// zone sets are named by the site and answered to the robots; this one is not.
const STUB_ZONE_SET: &str = "botsim-stubs";

/// How many nodes of its route a robot that yields keeps the other robot off.
const YIELD_HORIZON: usize = 2;

/// Give the module each stub of the layout ([`botsim_layout::exit_block::stubs`]) as a
/// zone: while a robot holds a piece of it, no other robot is released onto one. A robot
/// that drives into a dead-end stop (a station on a spur) and the robot that must
/// leave it through the same junction cannot swap places there, whatever the
/// clearance. The zone is the same for every robot type. Before any route is taken.
fn add_stub_zones(
    module: &mut Module,
    lif: &Lif,
    graph: &Graph,
    types: &[TypeRef],
    map: &botsim_space::ConflictMap,
) -> Result<Vec<(String, BTreeSet<Piece>)>, String> {
    let mut zones = Vec::new();
    for stub in botsim_layout::exit_block::stubs(lif, types, map) {
        // (only the spur itself: the conflicts the checker adds are kept off by the normal
        // rules, so a robot that passes them is not held by the zone)
        let Some((nodes, edges)) = botsim_layout::exit_block::spur(graph, &stub.place) else {
            continue;
        };
        let pieces: BTreeSet<Piece> = nodes
            .iter()
            .filter_map(|id| graph.node_idx(id))
            .map(Piece::Node)
            .chain(
                edges
                    .iter()
                    .filter_map(|id| graph.edge_idx(id))
                    .map(Piece::Edge),
            )
            .collect();
        let inside = for_all_types(types, &pieces.iter().cloned().collect::<Vec<_>>());
        module
            .change()
            .add_zone(STUB_ZONE_SET, &stub.place, &inside)
            .map_err(|e| format!("stub {}: {e}", stub.place))?;
        zones.push((stub.place, pieces));
    }
    Ok(zones)
}

/// The same pieces inside for every one of these robot types (by its number in the
/// module: its place in the list).
fn for_all_types(types: &[TypeRef], pieces: &[Piece]) -> BTreeMap<usize, Vec<Piece>> {
    (0..types.len()).map(|t| (t, pieces.to_vec())).collect()
}

/// The node of this id as a piece of the module.
fn node_piece(graph: &Graph, id: &str) -> Result<Piece, String> {
    graph
        .node_idx(id)
        .map(Piece::Node)
        .ok_or_else(|| format!("the layout has no node {id}"))
}

/// The zone set the junctions of the layout are given in ([`add_junction_zones`]).
const JUNCTION_ZONE_SET: &str = "botsim-junctions";

/// Give the module each junction of the layout ([`junctions`]) as a zone: while one robot
/// holds a piece of it no other robot is released onto one. Returns how many junctions
/// there are.
fn add_junction_zones(
    module: &mut Module,
    lif: &Lif,
    graph: &Graph,
    types: &[TypeRef],
    map: &botsim_space::ConflictMap,
) -> Result<usize, String> {
    let groups = junctions(lif, types, map)?;
    for group in &groups {
        let pieces = group
            .iter()
            .map(|id| node_piece(graph, id))
            .collect::<Result<Vec<_>, _>>()?;
        let zone_id = group.join("+");
        let inside = for_all_types(types, &pieces);
        module
            .change()
            .add_zone(JUNCTION_ZONE_SET, &zone_id, &inside)
            .map_err(|e| format!("junction {zone_id}: {e}"))?;
    }
    Ok(groups.len())
}

/// The zone set the merges of the layout are given in ([`add_merge_zones`]).
const MERGE_ZONE_SET: &str = "botsim-merges";

/// Give the module each merge of the layout ([`merges`]) as a zone of its three nodes: the
/// two entries and the merge node. One robot at a time holds the zone, so a robot cannot
/// step onto an entry while the other robot is in the merge. Returns how many merges there
/// are.
fn add_merge_zones(
    module: &mut Module,
    lif: &Lif,
    graph: &Graph,
    types: &[TypeRef],
    map: &botsim_space::ConflictMap,
) -> Result<usize, String> {
    let found = merges(lif, map)?;
    for (a, b, c) in &found {
        let pieces = [
            node_piece(graph, a)?,
            node_piece(graph, b)?,
            node_piece(graph, c)?,
        ];
        let zone_id = format!("{a}+{b}+{c}");
        let inside = for_all_types(types, &pieces);
        module
            .change()
            .add_zone(MERGE_ZONE_SET, &zone_id, &inside)
            .map_err(|e| format!("merge {zone_id}: {e}"))?;
    }
    Ok(found.len())
}

impl TrafficAdapter {
    /// For the layout `lif` and the robot types of the fleet: computes their
    /// conflict map as `options` says. Of several types of one name the first
    /// counts. The error says why no map can be made.
    pub fn new(
        lif: &Lif,
        types: &[TypeRef],
        options: &MapOptions,
    ) -> Result<TrafficAdapter, String> {
        let mut named: Vec<TypeRef> = Vec::new();
        for t in types {
            if !named.iter().any(|x| x.name == t.name) {
                named.push(t.clone());
            }
        }
        let map = botsim_space::compute(lif, &named, options)
            .ok_or("no conflict map: the layout cannot be turned into a graph")?;
        let spots = Spots::new(lif, &map).map_err(|e| e.to_string())?;
        let mut module = Module::new(Traffic::new(spots));
        // (the same numbers of nodes and edges as the graph the server hands over)
        let graph = Graph::from_lif(lif).map_err(|e| format!("{e:?}"))?;
        let stub_zones = add_stub_zones(&mut module, lif, &graph, &named, &map)?;
        add_junction_zones(&mut module, lif, &graph, &named, &map)?;
        add_merge_zones(&mut module, lif, &graph, &named, &map)?;
        let specs = named
            .iter()
            .map(|t| (t.name.clone(), t.manufacturer.clone(), t.series.clone()))
            .collect();
        Ok(TrafficAdapter {
            module,
            node_count: 0,
            edge_ends: Vec::new(),
            types: Vec::new(),
            type_numbers: Vec::new(),
            robots: Vec::new(),
            by_number: BTreeMap::new(),
            now: 0.0,
            standing: Standing::default(),
            bows: Vec::new(),
            specs,
            zone_sets: Vec::new(),
            answered: BTreeMap::new(),
            zone_kept: BTreeMap::new(),
            zone_inside: Vec::new(),
            given_up: BTreeMap::new(),
            stub_zones,
            outlines: Outlines::new(named, options.clearance),
            swerves: BTreeMap::new(),
            node_edge: map
                .node_pairs
                .iter()
                .flat_map(|p| p.conflicts.iter())
                .filter_map(|c| Some((graph.node_idx(&c.node)?, graph.edge_idx(&c.edge)?)))
                .collect(),
            yield_asks: BTreeMap::new(),
            claims: BTreeMap::new(),
            claimed: BTreeMap::new(),
        })
    }

    /// Take routes only so far ahead as `claims` says; to be said before the
    /// first cycle.
    #[must_use]
    pub fn with_claims(mut self, claims: Claims) -> TrafficAdapter {
        self.module.change().set_claims(claims);
        self
    }

    /// Where the route of a robot is cut for the module, beyond node `floor` of it: at
    /// the limit of its claim, or before the mouth of a stub another robot holds. A
    /// robot kept short of the mouth ([`TrafficAdapter::short_of_held_stub`]) must not
    /// keep its turn there either: the robot inside would be ordered behind it and
    /// could not come out. `None`: the whole route.
    fn cut(&self, robot: usize, plan: &Plan, floor: usize) -> Option<usize> {
        let claim = self.claims.get(&robot).copied();
        let upto = claim.map_or(plan.edges.len(), |l| l.min(plan.edges.len()));
        let number = self
            .robots
            .get(robot)
            .and_then(Option::as_ref)
            .map_or(usize::MAX, |known| known.number);
        (floor + 1..=upto)
            .find(|&node| !self.mouth_holders(number, plan, node).is_empty())
            .map(|mouth| self.before_mouth(plan, mouth, floor))
            .or(claim.filter(|&l| l < plan.edges.len()))
    }

    /// Where a robot waits before the mouth at node `mouth` of `route`: the node
    /// before it, or further back, not behind `floor`, while a robot standing there
    /// would be in the way of one that drives the stub.
    fn before_mouth(&self, route: &Plan, mouth: usize, floor: usize) -> usize {
        let Some(&entry) = route.edges.get(mouth) else {
            return mouth - 1;
        };
        let entry = Piece::Edge(entry);
        let in_the_way = |node: usize| {
            let Some(&standing) = route.nodes.get(node) else {
                return false;
            };
            self.stub_zones
                .iter()
                .filter(|(_, pieces)| pieces.contains(&entry))
                .flat_map(|(_, pieces)| pieces)
                .any(|piece| match piece {
                    Piece::Edge(edge) => self.node_edge.contains(&(standing, *edge)),
                    Piece::Node(_) => false,
                })
        };
        let mut at = mouth - 1;
        while at > floor && in_the_way(at) {
            at -= 1;
        }
        at
    }

    /// How far along its route a robot has been released: nothing of it is cut off
    /// there. 0 for a route the module has not started.
    fn floor(&self, robot: usize) -> usize {
        self.robots
            .get(robot)
            .and_then(Option::as_ref)
            .filter(|known| known.pending.is_none())
            .and_then(|known| self.module.get().graph().released(known.number))
            .unwrap_or(0)
    }

    /// The route of a robot in the module's terms, up to where it is cut (`cut`);
    /// `None` if the plan names what the layout does not have.
    fn route(&self, robot: usize, plan: &Plan, cut: Option<usize>) -> Option<Route> {
        let last = cut.unwrap_or(plan.edges.len()).min(plan.edges.len());
        let nodes = &plan.nodes[..plan.nodes.len().min(last + 1)];
        let edges = &plan.edges[..last];
        if nodes.iter().any(|&n| n >= self.node_count)
            || edges.iter().any(|&e| e >= self.edge_ends.len())
        {
            return None;
        }
        Route::new(*self.type_numbers.get(robot)?, nodes, edges)
    }

    /// The nodes the controller shall keep clear of; `None` if there is none to
    /// name.
    fn avoid(&self, wish: &botsim_traffic::Reroute) -> Option<Reroute> {
        let avoid: HashSet<NodeIdx> = wish
            .avoid
            .iter()
            .filter_map(|piece| match *piece {
                Piece::Node(node) => (node < self.node_count).then_some(node),
                // (an edge: keep clear of the node it ends at)
                Piece::Edge(edge) => self.edge_ends.get(edge).copied(),
            })
            .collect();
        (!avoid.is_empty()).then_some(Reroute {
            avoid,
            aside: false,
        })
    }

    /// Put a robot into the module with this route.
    fn enter(&mut self, robot: usize, route: Route, order_before: Option<Option<OrderId>>) {
        let number = match self.module.change().add(route) {
            Ok(number) => number,
            // nothing beyond its first node can be taken yet
            Err(NotAdded::Standing { robot, .. }) => robot,
            // its type or first node is unknown: it gets nothing released
            Err(_) => return,
        };
        if let Some(slot) = self.robots.get_mut(robot) {
            *slot = Some(Robot {
                number,
                order_before,
                pending: None,
            });
            self.by_number.insert(number, robot);
        }
    }

    /// Give the module the new order it has not started, if there is one.
    fn offer(&mut self, robot: usize) {
        let Some(Some(known)) = self.robots.get_mut(robot) else {
            return;
        };
        let Some(route) = known.pending.clone() else {
            return;
        };
        // with a "re-route" it is on the new order too, holding its node
        if let Ok(()) | Err(NotAdded::Reroute(_)) =
            self.module.change().new_order(known.number, route)
        {
            known.pending = None;
            // the module has started the new order: the route given up before has
            // nothing beyond the robot held any more, so nothing waits for it
            self.given_up.remove(&robot);
            self.drop_given_up_swerve(robot);
        }
    }

    /// The robot's given-up route is over: so is a swerve along it.
    fn drop_given_up_swerve(&mut self, robot: usize) {
        if self.swerves.get(&robot).is_some_and(|s| s.given_up) {
            self.swerves.remove(&robot);
        }
    }

    /// The robot other than `robot` whose swerve closes node `node` of `route`, or
    /// the edge into it.
    fn swerve_holder(&self, robot: usize, route: &Plan, node: usize) -> Option<usize> {
        let type_name = self.types.get(robot)?;
        let end = route.nodes.get(node)?;
        let edge = node.checked_sub(1).and_then(|i| route.edges.get(i));
        self.swerves
            .iter()
            .filter(|&(&other, _)| other != robot)
            .find(|(_, swerve)| {
                swerve.closed.get(type_name).is_some_and(|closed| {
                    closed.nodes.contains(end) || edge.is_some_and(|e| closed.edges.contains(e))
                })
            })
            .map(|(&other, _)| other)
    }

    /// The furthest node of `route` that `robot` may be given: `limit`, or the node
    /// before the first one that another robot's swerve closes.
    fn short_of_swerve(
        &self,
        robot: usize,
        route: &Plan,
        released_through: usize,
        limit: usize,
    ) -> usize {
        (released_through + 1..=limit.min(route.edges.len()))
            .find(|&node| self.swerve_holder(robot, route, node).is_some())
            .map_or(limit, |node| node - 1)
    }

    /// Note where the route the module has of a robot was cut.
    fn note_claim(&mut self, robot: usize, cut: Option<usize>) {
        match cut {
            Some(limit) => self.claimed.insert(robot, limit),
            None => self.claimed.remove(&robot),
        };
    }

    /// Give the module the route again if it is to be cut elsewhere now: a lift the
    /// robot waited for is its own, it has a lay-by, or a stub it wants into was
    /// taken or left.
    fn reclaim(&mut self, ask: &Ask) {
        let cut = self.cut(ask.robot, ask.route, self.floor(ask.robot));
        if cut == self.claimed.get(&ask.robot).copied() {
            return;
        }
        let Some(route) = self.route(ask.robot, ask.route, cut) else {
            return;
        };
        let Some(Some(known)) = self.robots.get_mut(ask.robot) else {
            return;
        };
        if known.pending.is_some() {
            known.pending = Some(route);
        } else {
            // what the module cannot take now it keeps, and says in the releases
            let _ = self.module.change().change(known.number, route);
        }
        self.note_claim(ask.robot, cut);
    }

    /// Offer what is pending, then ask the module how far the robot may go.
    fn answer(&mut self, ask: &Ask) -> Release {
        self.reclaim(ask);
        self.offer(ask.robot);
        let wait = Release {
            through: ask.released_through,
            reroute: None,
        };
        let Some(Some(robot)) = self.robots.get(ask.robot) else {
            return wait;
        };
        if robot.pending.is_some() {
            return wait;
        }
        let number = robot.number;
        self.ask_stub_yield(number, ask);
        let limit = self.short_of_held_stub(number, ask.route, ask.released_through, ask.limit);
        let limit = self.short_of_swerve(ask.robot, ask.route, ask.released_through, limit);
        match self.module.change().release(number, limit) {
            Some(release) => {
                // R4: the module's own re-route at most once a minute per robot; the
                // first request for a robot always passes (no hourly cap)
                let module = match release.reroute {
                    Some(wish) if self.standing.ask_release(number, self.now) => Some(wish),
                    _ => None,
                };
                // the module keeps this robot clear of a node: if no route does, the robot
                // may step aside (a yield) rather than wait
                let aside = module.is_some();
                let wish = module
                    .or_else(|| self.behind_standing(number))
                    .or_else(|| self.behind_charger(number));
                let mut reroute = wish
                    .and_then(|wish| self.avoid(&wish))
                    .map(|avoid| Reroute { aside, ..avoid });
                if let Some(yield_now) = self.take_yield(ask) {
                    reroute = Some(yield_now);
                }
                Release {
                    through: release.through,
                    reroute,
                }
            }
            // (a robot held back is asked to yield too)
            None => Release {
                through: ask.released_through,
                reroute: self.take_yield(ask),
            },
        }
    }

    /// The furthest node of `route` that robot `number` may be given: `limit`, or the node
    /// before the mouth of a stub that it is about to enter and another robot holds. It
    /// waits there, so the robot inside can leave through the mouth.
    fn short_of_held_stub(
        &self,
        number: usize,
        route: &Plan,
        released_through: usize,
        limit: usize,
    ) -> usize {
        // (a mouth a little beyond the limit counts: the place to wait may be short
        // of the limit)
        let upto = (limit + 2).min(route.edges.len());
        (released_through + 1..=upto)
            .find(|&node| !self.mouth_holders(number, route, node).is_empty())
            .map_or(limit, |mouth| {
                self.before_mouth(route, mouth, released_through).min(limit)
            })
    }

    /// The robots that hold a stub which robot `number` enters from node `node` of `route`,
    /// the stub's mouth (that node is outside the stub zone, the edge after it inside).
    /// Empty if the node is no such mouth, or no other robot holds the stub.
    fn mouth_holders(&self, number: usize, route: &Plan, node: usize) -> Vec<usize> {
        let (Some(&mouth), Some(&edge)) = (route.nodes.get(node), route.edges.get(node)) else {
            return Vec::new();
        };
        let (mouth, edge) = (Piece::Node(mouth), Piece::Edge(edge));
        let traffic = self.module.get();
        let mut holders = BTreeSet::new();
        for (zone, pieces) in &self.stub_zones {
            if pieces.contains(&edge)
                && !pieces.contains(&mouth)
                && let Some(others) = traffic.zone_holders(number, STUB_ZONE_SET, zone)
            {
                holders.extend(others);
            }
        }
        holders.into_iter().collect()
    }

    /// A robot `ask` stands on its node and a stub holds it back: the robots that hold the
    /// stub are asked to step aside (their node is the one it needs), and so is the robot
    /// itself, when both stand (a wait that is a cycle, not one that moves on). See `answer`.
    fn ask_stub_yield(&mut self, number: usize, ask: &Ask) {
        if ask.at != ask.released_through || !self.standing.is_standing(number, self.now) {
            return;
        }
        // (the next few nodes of its route: what it needs at once)
        let nodes: BTreeSet<NodeIdx> = ask
            .route
            .nodes
            .iter()
            .skip(ask.at)
            .take(YIELD_HORIZON)
            .copied()
            .collect();
        let mut asked = false;
        for holder in self.holders_ahead(number, ask.route, ask.at) {
            if !self.standing.is_standing(holder, self.now) {
                continue;
            }
            if let Some(controller) = self.controller_of(holder) {
                self.yield_asks.insert(controller, nodes.clone());
                asked = true;
            }
        }
        // the waiting robot may step aside too: a holder inside a dead end may have no free
        // node to go to, the waiting one may; it keeps off the stub's nodes
        if asked {
            let stub = self.stub_nodes(ask.route, ask.at);
            self.yield_asks.entry(ask.robot).or_insert(stub);
        }
    }

    /// Who keeps the robot `number`, which stands at `at` in `route`, from going on:
    /// the holders of the stubs ahead ([`TrafficAdapter::stub_holders`]) and the
    /// holder of the node it needs next, if that one does not move on by itself
    /// ([`TrafficAdapter::stays`]).
    fn holders_ahead(&self, number: usize, route: &Plan, at: usize) -> Vec<usize> {
        let mut holders = self.stub_holders(number, route, at);
        if let Some(&next) = route.nodes.get(at + 1)
            && let Some(holder) = self.module.get().holder(&Piece::Node(next))
            && holder != number
            && !holders.contains(&holder)
            && self.stays(number, holder)
        {
            holders.push(holder);
        }
        holders
    }

    /// Does the robot `holder` stay in the way of robot `number`: it waits for a lift
    /// or a held stub (its route is cut), or the two wait in a ring. Any other holder
    /// is in a queue that moves on; to ask those makes more jams than it solves.
    fn stays(&self, number: usize, holder: usize) -> bool {
        self.controller_of(holder)
            .is_some_and(|robot| self.claimed.contains_key(&robot))
            || self
                .module
                .get()
                .waiting_on_rings()
                .get(&number)
                .is_some_and(|ring| ring.contains(&holder))
    }

    /// The nodes of the stub zones of the next node and of the next edge of a robot that
    /// stands at `at` in `route` (see `stub_holders`).
    fn stub_nodes(&self, route: &Plan, at: usize) -> BTreeSet<NodeIdx> {
        let pieces = self.next_pieces(route, at);
        let mut nodes = BTreeSet::new();
        for (_, zone_pieces) in &self.stub_zones {
            if !pieces.iter().any(|p| zone_pieces.contains(p)) {
                continue;
            }
            for piece in zone_pieces {
                if let Piece::Node(node) = piece {
                    nodes.insert(*node);
                }
            }
        }
        nodes
    }

    /// The pieces a robot that stands at `at` in `route` needs at once: its next node and
    /// its next edge.
    fn next_pieces(&self, route: &Plan, at: usize) -> Vec<Piece> {
        let mut pieces = Vec::new();
        if let Some(&node) = route.nodes.get(at + 1) {
            pieces.push(Piece::Node(node));
        }
        if let Some(&edge) = route.edges.get(at) {
            pieces.push(Piece::Edge(edge));
        }
        pieces
    }

    /// The step aside asked of a robot that stands on its node (see `ask_stub_yield`), taken
    /// once: the robot steps aside to a free node away from the nodes the others need.
    fn take_yield(&mut self, ask: &Ask) -> Option<Reroute> {
        if ask.at != ask.released_through {
            return None;
        }
        let nodes = self.yield_asks.remove(&ask.robot)?;
        Some(Reroute {
            avoid: nodes.into_iter().collect(),
            aside: true,
        })
    }

    /// The module numbers of the robots that hold the stub zones of the next node and of
    /// the next edge of the robot `number`, which stands at `at` in `route`.
    fn stub_holders(&self, number: usize, route: &Plan, at: usize) -> Vec<usize> {
        let pieces = self.next_pieces(route, at);
        let traffic = self.module.get();
        let mut holders = BTreeSet::new();
        for (zone, zone_pieces) in &self.stub_zones {
            if pieces.iter().any(|p| zone_pieces.contains(p))
                && let Some(others) = traffic.zone_holders(number, STUB_ZONE_SET, zone)
            {
                holders.extend(others);
            }
        }
        holders.into_iter().collect()
    }

    /// R1: a robot that has stood for 60 s, and waits behind a robot that has stood as
    /// long, is asked for a new route around that robot's node. At most once per 60 s,
    /// and 10 times an hour (the constants are in `standing`); the request is counted
    /// when it is made.
    fn behind_standing(&mut self, number: usize) -> Option<botsim_traffic::Reroute> {
        let now = self.now;
        if !self.standing.is_standing(number, now) {
            return None;
        }
        let standing = &self.standing;
        let wish = self
            .module
            .get()
            .waiting_behind(number, |other| standing.is_standing(other, now))?;
        self.standing.ask(number, now).then_some(wish)
    }

    /// R2: a robot that has stood for 60 s, and whose next node is a charger bow that
    /// another robot holds (by what it holds, not by an order: an idle or charging
    /// robot has none), and which does not go to charge there (the bow is not its
    /// destination), is asked for a new route around the bow and the edge into it.
    /// The holder must have stood for 60 s too. Its own bound (`standing`): at most
    /// once per 60 s and 10 times an hour; the request is counted when it is made.
    fn behind_charger(&mut self, number: usize) -> Option<botsim_traffic::Reroute> {
        let now = self.now;
        if !self.standing.is_standing(number, now) {
            return None;
        }
        let module = self.module.get();
        let stop = module.next_stop(number)?;
        if stop.destination {
            return None;
        }
        let Piece::Node(bow) = stop.node else {
            return None;
        };
        if !self.bows.get(bow).copied().unwrap_or(false) {
            return None;
        }
        let holder = module.holder(&stop.node)?;
        if holder == number || !self.standing.is_standing(holder, now) {
            return None;
        }
        if !self.standing.ask_charger(number, now) {
            return None;
        }
        let mut avoid = vec![stop.node];
        avoid.extend(stop.edge);
        Some(botsim_traffic::Reroute { avoid })
    }

    /// Who holds what now, by the controller's numbers.
    fn held(&self) -> &Held {
        self.module.held(|traffic| {
            // by module number: the controller's
            let numbers: BTreeMap<usize, usize> = self
                .robots
                .iter()
                .enumerate()
                .filter_map(|(robot, known)| Some((known.as_ref()?.number, robot)))
                .collect();
            let mut held = Held::default();
            for (piece, number) in traffic.holders() {
                let Some(&robot) = numbers.get(&number) else {
                    continue;
                };
                match *piece {
                    Piece::Node(node) => {
                        held.nodes.insert(node, robot);
                    }
                    Piece::Edge(edge) => {
                        held.edges.insert(edge, robot);
                    }
                }
            }
            held
        })
    }
}

impl TrafficAdapter {
    /// Give the module the site's RELEASE zones: for each zone and robot type, the
    /// pieces on which a robot of that type is inside it ([`inside_pieces`]).
    fn add_zones(&mut self, graph: &Graph, zones: &[Arc<ZoneSet>]) {
        for set in zones {
            let set_id = set.id.as_str();
            self.zone_sets.push(set_id.to_string());
            for area in set.areas() {
                if !matches!(area.kind, AreaKind::Release { .. }) {
                    continue;
                }
                let inside: BTreeMap<usize, Vec<Piece>> = self
                    .specs
                    .iter()
                    .enumerate()
                    .map(|(number, (_, manufacturer, series))| {
                        let robot_type = graph.type_idx(manufacturer, series);
                        let pieces = inside_pieces(graph, set.map, &area.corners, robot_type);
                        (number, pieces)
                    })
                    .collect();
                // It cannot fail here: the numbers are the map's own robot types, the
                // pieces are the layout's (the same as the graph's), and
                // `ZoneSet::check` has checked the zone ids to be unique. The check is
                // kept for a change of those.
                let added = self.module.change().add_zone(set_id, &area.id, &inside);
                debug_assert!(added.is_ok(), "zone {}: {added:?}", area.id);
                let inside = inside
                    .into_iter()
                    .map(|(number, pieces)| (number, pieces.into_iter().collect()))
                    .collect();
                self.zone_inside
                    .push((set_id.to_string(), area.id.clone(), inside));
            }
        }
    }

    /// Free what the module holds of a route the controller gave up, once the robot is
    /// proven not to drive it any more; the rest stays held. Two proofs, from the
    /// robot's newest report `state`:
    ///
    /// - its `cancelOrder` is over ([`cancel_over`]): the robot is not driving, has
    ///   nothing ahead, and stands on the node its state names as the last one. Its
    ///   sign is that node, the module's own confirmation.
    /// - a new order it refused and never took: the robot is not driving, has nothing
    ///   ahead, stands on the order's first node, and its state names another order.
    ///   The module's route is the refused order from node 0, so its sign is node 0.
    ///
    /// The refusal itself is not read again: an error in the state can be stale (a
    /// repeated order id keeps the error of its earlier attempt). What is read is the
    /// robot's newest report, made after the refusal the controller acted on.
    fn settle(&mut self, controller: usize, state: &State) {
        let Some(given) = self.given_up.get(&controller) else {
            return;
        };
        let Some(Some(known)) = self.robots.get(controller) else {
            self.given_up.remove(&controller);
            return;
        };
        let number = known.number;
        let Some(last) = state.route.last_node() else {
            return;
        };
        // still driving, or with pieces ahead it is to drive: nothing is proven
        if state.driving || !state.route.ahead().is_empty() {
            return;
        }
        let cancel = format!("cancel-{}", given.order);
        let sign = if cancel_over(state, &cancel) {
            Some(last.step as usize)
        } else if state.order_id.as_ref() != Some(&given.order) && last.node == given.start {
            Some(0)
        } else {
            None
        };
        let Some(node) = sign else {
            return;
        };
        let confirmed = Cancel {
            finished: true,
            nothing_left: true,
            standing_on: Some(node),
        };
        // a sign the module cannot take (a node it is not between) holds on, as no
        // proof was made
        if let Ok(true) = self.module.change().cancelled(number, confirmed) {
            self.given_up.remove(&controller);
            self.drop_given_up_swerve(controller);
            // a new order waiting behind the cancel can start now
            self.offer(controller);
        }
    }

    /// The controller's number of the robot the module numbers `number`.
    fn controller_of(&self, number: usize) -> Option<usize> {
        self.by_number.get(&number).copied()
    }
}

/// Whether the robot's cancel action `cancel` is over, as its state shows: `FINISHED`,
/// or `FAILED` with `NO_ORDER_TO_CANCEL` naming it (the robot had no order to cancel).
fn cancel_over(state: &State, cancel: &str) -> bool {
    state.instant_actions.iter().any(|action| {
        action.id.as_str() == cancel
            && match action.status {
                ActionStatus::Finished => true,
                ActionStatus::Failed => state.errors.iter().any(|e| {
                    matches!(e.kind, ErrorKind::Predefined(ErrorType::NoOrderToCancel))
                        && e.references
                            .iter()
                            .any(|(key, value)| &**key == "actionId" && &**value == cancel)
                }),
                _ => false,
            }
    })
}

/// The pieces of the layout on which a robot of one type (`robot_type`)
/// is inside the zone with these corners on map `map`: a node whose point is inside
/// (border included), and an edge whose driven path has a point inside. The path is
/// the one the simulated robot follows on the edge, so this is the simulator's own
/// membership, not an estimate.
fn inside_pieces(
    graph: &Graph,
    map: usize,
    corners: &[(f64, f64)],
    robot_type: TypeIdx,
) -> Vec<Piece> {
    let mut pieces = Vec::new();
    for (index, node) in graph.nodes.iter().enumerate() {
        if node.map == map && contains_point(corners, node.x, node.y) {
            pieces.push(Piece::Node(index));
        }
    }
    for (index, edge) in graph.edges.iter().enumerate() {
        // (an edge with an end on another map is tested too: a superset)
        let (start, end) = (&graph.nodes[edge.start], &graph.nodes[edge.end]);
        if start.map != map && end.map != map {
            continue;
        }
        let path = graph.shared_edge_path(index, robot_type);
        if path
            .points()
            .windows(2)
            .any(|w| touches(corners, w[0], w[1]))
        {
            pieces.push(Piece::Edge(index));
        }
    }
    pieces
}

impl TrafficPolicy for TrafficAdapter {
    fn start(&mut self, setup: &Setup) {
        let graph = setup.graph;
        self.node_count = graph.nodes.len();
        self.edge_ends = graph.edges.iter().map(|e| e.end).collect();
        self.bows = botsim_router::types::charger_bows(graph);
        // (the numbers of the holders go by what is set here)
        self.module.change();
        self.types = setup
            .robots
            .iter()
            .map(|r| setup.types.get(r.type_idx).cloned().unwrap_or_default())
            .collect();
        self.type_numbers = self
            .types
            .iter()
            .map(|name| {
                self.specs
                    .iter()
                    .position(|(n, _, _)| n == name)
                    .unwrap_or(usize::MAX)
            })
            .collect();
        self.robots = setup.robots.iter().map(|_| None).collect();
        self.by_number.clear();
        self.add_zones(graph, setup.zones);
    }

    fn cycle_start(&mut self, fleet: &Fleet) {
        // the time, and the node each robot has reached (R1: how long it stands)
        let now = fleet.now.0 as f64 / 1000.0;
        self.now = now;
        let reached: Vec<(usize, usize)> = self
            .robots
            .iter()
            .zip(fleet.robots)
            .filter_map(|(robot, known)| {
                let number = robot.as_ref()?.number;
                Some((number, known.report.state.last_step() as usize))
            })
            .collect();
        for (number, node) in reached {
            self.standing.report(number, node, now);
        }
        // a route given up is freed as soon as its robot's newest report proves it
        for (robot, known) in fleet.robots.iter().enumerate() {
            if self.given_up.contains_key(&robot) {
                self.settle(robot, &known.report.state);
            }
        }
        let reports: Vec<Report> = self
            .robots
            .iter()
            .zip(fleet.robots)
            // (only a new report is progress)
            .filter(|(_, known)| known.new)
            .filter_map(|(robot, known)| {
                let state = &known.report.state;
                let robot = robot.as_ref()?;
                let before = robot.order_before.as_ref()?;
                // the module does not have the new order yet, or the state is not
                // about it
                if robot.pending.is_some() || state.order_id == *before {
                    return None;
                }
                Some(Report {
                    robot: robot.number,
                    reached: state.last_step() as usize,
                    released: self.module.get().graph().released(robot.number)?,
                })
            })
            .collect();
        // a report that cannot be is left out by the module
        self.module.change().cycle_start(&reports);
    }

    fn place(&mut self, ask: &Ask) -> Release {
        // a route given up before is proven over, if it is, before the new one waits
        // behind it
        self.settle(ask.robot, ask.state);
        let cut = self.cut(ask.robot, ask.route, 0);
        let Some(route) = self.route(ask.robot, ask.route, cut) else {
            return Release {
                through: ask.released_through,
                reroute: None,
            };
        };
        let before = ask.state.order_id.clone();
        match self.robots.get_mut(ask.robot) {
            Some(Some(robot)) => {
                robot.order_before = Some(before);
                robot.pending = Some(route);
            }
            _ => self.enter(ask.robot, route, Some(before)),
        }
        self.note_claim(ask.robot, cut);
        self.answer(ask)
    }

    fn release(&mut self, ask: &Ask) -> Release {
        self.answer(ask)
    }

    fn aside_refused(&mut self, robot: usize) {
        // the module's ask of this cycle is not used up: the free node a robot needs can
        // be taken for a moment only
        if let Some(Some(known)) = self.robots.get(robot) {
            let number = known.number;
            self.standing.give_back_release(number, self.now);
        }
    }

    fn may_step_back(&self, robot: usize, node: NodeIdx) -> bool {
        // a robot that stepped aside may not step back onto a node a stub holds for
        // another robot (the stub is where two robots would swap places)
        let Some(Some(known)) = self.robots.get(robot) else {
            return true;
        };
        let piece = Piece::Node(node);
        !self
            .stub_zones
            .iter()
            .filter(|(_, pieces)| pieces.contains(&piece))
            .any(|(zone, _)| {
                self.module
                    .get()
                    .zone_holders(known.number, STUB_ZONE_SET, zone)
                    .is_some_and(|others| !others.is_empty())
            })
    }

    fn in_the_way(&self, node: NodeIdx, edge: EdgeIdx) -> bool {
        self.node_edge.contains(&(node, edge))
    }

    fn claim_limit(&mut self, robot: usize, limit: Option<usize>) {
        match limit {
            Some(limit) => self.claims.insert(robot, limit),
            None => self.claims.remove(&robot),
        };
    }

    fn route_changed(&mut self, robot: usize, route: &Plan) {
        let cut = self.cut(robot, route, self.floor(robot));
        let Some(route) = self.route(robot, route, cut) else {
            return;
        };
        self.note_claim(robot, cut);
        let Some(Some(known)) = self.robots.get_mut(robot) else {
            return;
        };
        if known.pending.is_some() {
            known.pending = Some(route);
            self.offer(robot);
        } else {
            // what the module cannot take now it keeps, and says in the releases
            let _ = self.module.change().change(known.number, route);
        }
    }

    fn extend_route(&mut self, robot: usize, route: &Plan) -> bool {
        let cut = self.cut(robot, route, self.floor(robot));
        let Some(route) = self.route(robot, route, cut) else {
            return false;
        };
        let Some(Some(known)) = self.robots.get(robot) else {
            return false;
        };
        // while the module has not started the robot's order, it cannot be asked
        if known.pending.is_some() {
            return false;
        }
        let number = known.number;
        let taken = self.module.change().change_whole(number, route).is_ok();
        if taken {
            self.note_claim(robot, cut);
        }
        taken
    }

    fn route_dropped(
        &mut self,
        robot: usize,
        plan: &Plan,
        _released_through: usize,
        order: Option<&OrderId>,
    ) {
        // a swerve along the route: gone if the route was never sent, else kept until
        // the robot is proven not to drive it
        if let Some(swerve) = self.swerves.get_mut(&robot)
            && swerve.floor.runs_along(&plan.edges)
        {
            match order {
                None => {
                    self.swerves.remove(&robot);
                }
                Some(_) => swerve.given_up = true,
            }
        }
        let Some(Some(known)) = self.robots.get_mut(robot) else {
            return;
        };
        // the route was never placed in the module (a new order it did not start): it
        // holds nothing, and what the module keeps stays as it is
        if known.pending.take().is_some() {
            return;
        }
        let number = known.number;
        match order {
            // never sent, so the robot has not driven it: what was released of it is
            // free, from the node it starts on (where the module's route begins)
            None => {
                let never_sent = Cancel {
                    finished: true,
                    nothing_left: true,
                    standing_on: Some(0),
                };
                let _ = self.module.change().cancelled(number, never_sent);
            }
            // the module's route is the given-up one: cut it where the robot has been
            // released, and hold what was released until the robot is proven not to
            // drive it (see `settle`)
            Some(order) => {
                self.module.change().cut_short(number);
                if let Some(&start) = plan.nodes.first() {
                    self.given_up.insert(
                        robot,
                        GivenUp {
                            order: order.clone(),
                            start,
                        },
                    );
                }
            }
        }
    }

    fn idle(&mut self, robot: usize, node: NodeIdx) {
        if matches!(self.robots.get(robot), Some(Some(_))) {
            return;
        }
        let Some(&type_number) = self.type_numbers.get(robot) else {
            return;
        };
        if node >= self.node_count {
            return;
        }
        if let Some(stands) = Route::new(type_number, &[node], &[]) {
            self.enter(robot, stands, None);
        }
    }

    fn zone_answers(&mut self, fleet: &Fleet) -> Vec<ZoneAnswer> {
        if self.zone_sets.is_empty() {
            return Vec::new();
        }
        let mut answers = Vec::new();
        // the requests still stated, by robot and request id
        let mut live: BTreeSet<(usize, RequestId)> = BTreeSet::new();
        for (i, known) in fleet.robots.iter().enumerate() {
            if !known.new {
                // not answered, and what it was answered stays as it is
                live.extend(self.answered.keys().filter(|(r, _)| *r == i).cloned());
                continue;
            }
            self.zone_kept.remove(&i);
            let Some(Some(robot)) = self.robots.get(i) else {
                continue;
            };
            let number = robot.number;
            for q in known.report.state.zone_requests.iter().flatten() {
                let set = q.zone_set.as_str();
                if q.kind != ZoneRequestType::Access || !self.zone_sets.iter().any(|s| s == set) {
                    continue;
                }
                let key = (i, q.id.clone());
                live.insert(key.clone());
                if !matches!(q.status, RequestStatus::Requested | RequestStatus::Queued) {
                    continue;
                }
                let zone = q.zone.as_str();
                match self.module.get().zone_request(number, set, zone) {
                    Some(Answer::Granted) => {
                        if self.answered.get(&key) != Some(&Grant::Granted) {
                            self.answered.insert(key, Grant::Granted);
                            answers.push(ZoneAnswer {
                                robot: i,
                                request_id: q.id.clone(),
                                grant: Grant::Granted,
                            });
                        }
                    }
                    Some(Answer::Queued) => {
                        let kept = self
                            .module
                            .get()
                            .zone_holders(number, set, zone)
                            .unwrap_or_default();
                        let kept: Vec<usize> = kept
                            .into_iter()
                            .filter_map(|n| self.controller_of(n))
                            .collect();
                        self.zone_kept.insert(i, kept);
                        if q.status == RequestStatus::Requested && !self.answered.contains_key(&key)
                        {
                            self.answered.insert(key, Grant::Queued);
                            answers.push(ZoneAnswer {
                                robot: i,
                                request_id: q.id.clone(),
                                grant: Grant::Queued,
                            });
                        }
                    }
                    // a zone the module does not have: nothing is answered
                    None => {}
                }
            }
        }
        self.answered.retain(|key, _| live.contains(key));
        answers
    }

    fn zone_blockers(&self, robot: usize) -> Vec<usize> {
        self.zone_kept.get(&robot).cloned().unwrap_or_default()
    }

    fn zone_wait(
        &self,
        robot: usize,
        route: &Plan,
        at: usize,
        released_through: usize,
    ) -> ZoneWait {
        let Some(Some(known)) = self.robots.get(robot) else {
            return ZoneWait::Unknown;
        };
        let Some(type_number) = self.type_numbers.get(robot) else {
            return ZoneWait::Unknown;
        };
        if self.zone_sets.is_empty() {
            return ZoneWait::Unknown;
        }
        // the edge it drives next, if that is inside a zone
        let Some(&edge) = route.edges.get(at) else {
            return ZoneWait::Free;
        };
        let piece = Piece::Edge(edge);
        let traffic = self.module.get();
        // every zone the edge is inside: the robot may drive it only when each of
        // them is granted to it, so one that is queued holds it back
        let queued: Vec<(&String, &String)> = self
            .zone_inside
            .iter()
            .filter(|(_, _, inside)| {
                inside
                    .get(type_number)
                    .is_some_and(|pieces| pieces.contains(&piece))
            })
            .filter(|(set, zone, _)| {
                traffic.zone_request(known.number, set, zone)
                    == Some(botsim_traffic::ZoneAnswer::Queued)
            })
            .map(|(set, zone, _)| (set, zone))
            .collect();
        if queued.is_empty() {
            return ZoneWait::Free;
        }
        // the robots holding a piece inside any of them
        let holders: Vec<usize> = queued
            .iter()
            .flat_map(|(set, zone)| {
                traffic
                    .zone_holders(known.number, set, zone)
                    .unwrap_or_default()
            })
            .collect::<BTreeSet<usize>>()
            .into_iter()
            .filter_map(|n| self.controller_of(n))
            .collect();
        // the road holds it too: its reason is the road's (a robot that holds the next
        // node, or keeps the way, and is not a holder of the zone)
        if released_through == at
            && self
                .blocker(robot, route, released_through)
                .is_some_and(|road| !holders.contains(&road))
        {
            return ZoneWait::Unknown;
        }
        if holders.is_empty() {
            ZoneWait::Unknown
        } else {
            ZoneWait::Held(holders)
        }
    }

    fn checksum(&self, mut hasher: &mut dyn Hasher) {
        let TrafficAdapter {
            // (of this, only the module: its holders follow from it)
            module,
            // (fixed by the setup)
            node_count: _,
            edge_ends: _,
            types: _,
            type_numbers: _,
            robots,
            // (follows from `robots`)
            by_number: _,
            specs: _,
            zone_sets: _,
            answered,
            zone_kept,
            zone_inside: _,
            given_up,
            // (fixed by the setup)
            stub_zones: _,
            outlines: _,
            swerves,
            node_edge: _,
            yield_asks,
            claims,
            claimed,
            // (the clock is set from the fleet at each cycle)
            now: _,
            standing,
            // (fixed by the setup)
            bows: _,
        } = self;
        module.get().hash(&mut hasher);
        robots.hash(&mut hasher);
        // (only once a robot has been asked for a new route behind a standing one: a run
        // without any keeps its checksum)
        if standing.has_asks() {
            standing.hash_into(&mut hasher);
        }
        // (only what there is of zones: a run without zones keeps its checksum)
        if !answered.is_empty() || !zone_kept.is_empty() {
            answered.hash(&mut hasher);
            zone_kept.hash(&mut hasher);
        }
        // (only what there is of routes given up: a run without refusals keeps its
        // checksum)
        if !given_up.is_empty() {
            given_up.hash(&mut hasher);
        }
        // (only when there is a yield asked: a run without one keeps its checksum)
        if !yield_asks.is_empty() {
            yield_asks.hash(&mut hasher);
        }
        // (only while a swerve is allowed: a run without one keeps its checksum)
        for (robot, swerve) in swerves {
            robot.hash(&mut hasher);
            swerve.floor.map.hash(&mut hasher);
            swerve.closed.hash(&mut hasher);
            swerve.given_up.hash(&mut hasher);
        }
        // (only while a robot waits for a lift: a run without lifts keeps its checksum)
        if !claims.is_empty() || !claimed.is_empty() {
            claims.hash(&mut hasher);
            claimed.hash(&mut hasher);
        }
    }

    fn node_holder(&self, node: NodeIdx) -> Option<usize> {
        self.held().nodes.get(&node).copied()
    }

    fn edge_holder(&self, edge: EdgeIdx) -> Option<usize> {
        self.held().edges.get(&edge).copied()
    }

    fn swerve_over(&mut self, robot: usize) {
        self.swerves.remove(&robot);
    }

    fn swerve_take(&mut self, ask: &SwerveAsk) -> SwerveAnswer {
        // by module number: the controller's
        let numbers: BTreeMap<usize, usize> = self
            .robots
            .iter()
            .enumerate()
            .filter_map(|(robot, known)| Some((known.as_ref()?.number, robot)))
            .collect();
        // a robot the module does not have holds nothing the check could see
        if numbers.len() < self.robots.len() {
            return SwerveAnswer::Refused;
        }
        let held = self
            .module
            .get()
            .holders()
            .into_iter()
            .filter_map(|(piece, number)| {
                let holding = match *piece {
                    Piece::Node(node) => Holding::Node(node),
                    Piece::Edge(edge) => Holding::Edge(edge),
                };
                Some((*numbers.get(&number)?, holding))
            });
        let Some(floor) = self
            .types
            .get(ask.robot)
            .and_then(|name| self.outlines.floor(name, ask))
        else {
            return SwerveAnswer::Refused;
        };
        let granted = self.swerves.iter().map(|(&robot, s)| (robot, &s.floor));
        let answer = self
            .outlines
            .answer(ask.graph, &floor, ask.robot, &self.types, granted, held);
        if answer != SwerveAnswer::Free {
            return answer;
        }
        let mut closed = BTreeMap::new();
        for name in &self.types {
            closed
                .entry(name.clone())
                .or_insert_with(|| self.outlines.closed(ask.graph, &floor, name));
        }
        self.swerves.insert(
            ask.robot,
            Allowed {
                floor,
                closed,
                given_up: false,
            },
        );
        answer
    }

    fn reservations(&self) -> Vec<Reservation> {
        // (the same table as the holder queries; the maps are in index order)
        let held = self.held();
        let mut by_robot: BTreeMap<usize, Reservation> = BTreeMap::new();
        for (&node, &robot) in &held.nodes {
            by_robot
                .entry(robot)
                .or_insert_with(|| Reservation {
                    robot,
                    nodes: Vec::new(),
                    edges: Vec::new(),
                })
                .nodes
                .push(node);
        }
        for (&edge, &robot) in &held.edges {
            by_robot
                .entry(robot)
                .or_insert_with(|| Reservation {
                    robot,
                    nodes: Vec::new(),
                    edges: Vec::new(),
                })
                .edges
                .push(edge);
        }
        by_robot.into_values().collect()
    }

    fn blocker(&self, robot: usize, route: &Plan, released_through: usize) -> Option<usize> {
        let known = self.robots.get(robot)?.as_ref()?;
        let traffic = self.module.get();
        let held_back = traffic.blockers(known.number);
        // at the end of the part taken: who keeps the rest from being taken
        let others = if held_back.is_empty() {
            traffic.refused_by(known.number)
        } else {
            held_back
        };
        let holder = traffic.next_holder(known.number);
        let other = holder
            .or_else(|| others.into_iter().find(|&o| o != known.number))
            // kept short of a held stub (`short_of_held_stub`): the module holds nothing back
            .or_else(|| {
                self.mouth_holders(known.number, route, released_through + 1)
                    .first()
                    .copied()
            });
        let Some(other) = other else {
            // kept short of a swerve (`short_of_swerve`)
            return self.swerve_holder(robot, route, released_through + 1);
        };
        self.controller_of(other)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_model::robot::RobotId;
    use botsim_model::spec::{Kinematics, Shape};

    use crate::policy::PolicyRobot;
    use crate::standing::CHARGER_REROUTES_PER_HOUR;

    /// The layout: `A → B → D → F` and the other way `A → E → D`. `B` is a charger
    /// bow (a charger station on `B`) when `charger`.
    fn lif(charger: bool) -> Lif {
        let stations = if charger {
            r#"[{"stationId":"S","interactionNodeIds":["B"],"stationType":"charger"}]"#
        } else {
            "[]"
        };
        lif_of(
            &[
                ("A", 0.0, 0.0),
                ("B", 10.0, 0.0),
                ("D", 20.0, 0.0),
                ("F", 30.0, 0.0),
                ("E", 15.0, 10.0),
            ],
            &[("A", "B"), ("B", "D"), ("D", "F"), ("A", "E"), ("E", "D")],
            stations,
        )
    }

    /// The one-way road `A → B → M → F` with the dead-end stall `S` at `M`, driven both
    /// ways: `M` is the stall's mouth.
    fn spur_lif() -> Lif {
        lif_of(
            &[
                ("A", 0.0, 0.0),
                ("B", 10.0, 0.0),
                ("M", 20.0, 0.0),
                ("F", 30.0, 0.0),
                ("S", 20.0, 5.0),
            ],
            &[("A", "B"), ("B", "M"), ("M", "F"), ("M", "S"), ("S", "M")],
            "[]",
        )
    }

    fn lif_of(nodes: &[(&str, f64, f64)], edges: &[(&str, &str)], stations: &str) -> Lif {
        let ty = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
        let nodes: Vec<String> = nodes
            .iter()
            .map(|(id, x, y)| {
                format!(
                    r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},
                    "mobileRobotTypeNodeProperties":[{ty}}}]}}"#
                )
            })
            .collect();
        let edges: Vec<String> = edges
            .iter()
            .map(|(a, b)| {
                format!(
                    r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}",
                    "mobileRobotTypeEdgeProperties":[{ty},
                    "orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]}}]}}"#
                )
            })
            .collect();
        serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-20T10:00:00.000Z","lifVersion":"2.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
            "nodes":[{}],"edges":[{}],"stations":{stations}}}]}}]}}"#,
            nodes.join(","),
            edges.join(",")
        ))
        .unwrap()
    }

    fn x1() -> TypeRef {
        TypeRef {
            name: "ACME/X1".into(),
            manufacturer: "ACME".into(),
            series: "X1".into(),
            kinematics: Kinematics::Differential,
            length: 1.2,
            width: 0.8,
            field_margin: 0.3,
            field_from_factsheet: true,
            shape: Shape::Rect {
                cx: 0.0,
                cy: 0.0,
                half_length: 0.6,
                half_width: 0.4,
            },
        }
    }

    /// A started adapter with two robots: robot 0 (the waiter) and robot 1 (the holder).
    fn started(charger: bool) -> (Graph, TrafficAdapter) {
        started_on(lif(charger))
    }

    fn started_on(layout: Lif) -> (Graph, TrafficAdapter) {
        let graph = Graph::from_lif(&layout).unwrap();
        let mut adapter = TrafficAdapter::new(&layout, &[x1()], &MapOptions::default()).unwrap();
        let types = ["ACME/X1".to_string()];
        let shape = Shape::Rect {
            cx: 0.0,
            cy: 0.0,
            half_length: 0.6,
            half_width: 0.4,
        };
        let robots: Vec<PolicyRobot> = ["R-1", "R-2"]
            .iter()
            .map(|serial| PolicyRobot {
                id: RobotId::new("ACME", serial),
                series: "X1".into(),
                type_idx: 0,
                shape,
                omnidirectional: false,
            })
            .collect();
        adapter.start(&Setup {
            graph: &graph,
            types: &types,
            robots: &robots,
            zones: &[],
        });
        (graph, adapter)
    }

    fn node(graph: &Graph, id: &str) -> NodeIdx {
        graph.node_idx(id).unwrap()
    }

    fn number(adapter: &TrafficAdapter, robot: usize) -> usize {
        adapter.robots[robot].as_ref().unwrap().number
    }

    /// The plan along the nodes `ids`.
    fn plan(graph: &Graph, ids: &[&str]) -> Plan {
        let nodes: Vec<NodeIdx> = ids.iter().map(|id| node(graph, id)).collect();
        let edges = nodes
            .windows(2)
            .map(|w| {
                graph
                    .edges
                    .iter()
                    .position(|e| e.start == w[0] && e.end == w[1])
                    .unwrap()
            })
            .collect();
        Plan {
            actions: vec![Vec::new(); nodes.len()],
            nodes,
            edges,
        }
    }

    #[test]
    fn a_robot_waits_short_of_a_held_stubs_mouth_and_the_robot_inside_can_leave() {
        let (graph, mut a) = started_on(spur_lif());
        assert_eq!(a.stub_zones.len(), 1, "the stall is a stub");
        // robot 1 stands in the stall and leaves for F, robot 0 wants into the stall
        let out = plan(&graph, &["S", "M", "F"]);
        let into = plan(&graph, &["A", "B", "M", "S"]);
        let past = plan(&graph, &["A", "B", "M", "F"]);
        let route = a.route(1, &out, None).unwrap();
        a.enter(1, route, None);
        let route = a.route(0, &into, None).unwrap();
        a.enter(0, route, None);
        let (waiter, inside) = (number(&a, 0), number(&a, 1));

        // short of the mouth M (node 2 of its route), and it says who it waits for
        assert_eq!(a.short_of_held_stub(waiter, &into, 0, 3), 1);
        assert_eq!(a.module.change().release(waiter, 1).unwrap().through, 1);
        assert_eq!(a.blocker(0, &into, 1), Some(1));
        // a robot that only passes the mouth is not kept off it
        assert_eq!(a.short_of_held_stub(waiter, &past, 0, 3), 3);

        // the robot inside leaves past the waiting one, which may then go in
        assert_eq!(a.module.change().release(inside, 2).unwrap().through, 2);
        a.module.change().cycle_start(&[Report {
            robot: inside,
            reached: 2,
            released: 2,
        }]);
        assert_eq!(a.short_of_held_stub(waiter, &into, 1, 3), 3);
        assert_eq!(a.module.change().release(waiter, 3).unwrap().through, 3);
    }

    #[test]
    fn a_robot_waits_further_back_from_a_mouth_it_would_block() {
        // the node before the mouth M is 1 m from it: a robot there is in the way of
        // one that drives out of the stall
        let layout = lif_of(
            &[
                ("A", 0.0, 0.0),
                ("B", 19.0, 0.0),
                ("M", 20.0, 0.0),
                ("F", 30.0, 0.0),
                ("S", 20.0, 5.0),
            ],
            &[("A", "B"), ("B", "M"), ("M", "F"), ("M", "S"), ("S", "M")],
            "[]",
        );
        let (graph, mut a) = started_on(layout);
        let out = plan(&graph, &["S", "M", "F"]);
        let into = plan(&graph, &["A", "B", "M", "S"]);
        let route = a.route(1, &out, None).unwrap();
        a.enter(1, route, None);
        let route = a.route(0, &into, None).unwrap();
        a.enter(0, route, None);
        let waiter = number(&a, 0);

        assert_eq!(a.short_of_held_stub(waiter, &into, 0, 3), 0);
        // (the mouth counts when it is just beyond the limit)
        assert_eq!(a.short_of_held_stub(waiter, &into, 0, 1), 0);
        assert_eq!(a.cut(0, &into, 0), Some(0));
        // what is released is not taken back
        assert_eq!(a.short_of_held_stub(waiter, &into, 1, 3), 1);
    }

    #[test]
    fn the_holder_of_the_next_node_is_asked_only_if_it_stays_there() {
        let (graph, mut a) = started(false);
        a.idle(1, node(&graph, "D"));
        let along = plan(&graph, &["A", "B", "D", "F"]);
        let route = a.route(0, &along, None).unwrap();
        a.enter(0, route, None);
        let (waiter, holder) = (number(&a, 0), number(&a, 1));
        // it holds D, but waits for nothing
        assert_eq!(a.holders_ahead(waiter, &along, 1), Vec::<usize>::new());
        // it waits for a lift or a held stub: its route is cut
        a.note_claim(1, Some(0));
        assert_eq!(a.holders_ahead(waiter, &along, 0), Vec::<usize>::new());
        assert_eq!(a.holders_ahead(waiter, &along, 1), [holder]);
    }

    #[test]
    fn a_robot_before_a_held_stubs_mouth_has_no_turn_there() {
        let (graph, mut a) = started_on(spur_lif());
        // robot 1 stands in the stall; robot 0 is placed with a route into it
        a.idle(1, node(&graph, "S"));
        let into = plan(&graph, &["A", "B", "M", "S"]);
        let cut = a.cut(0, &into, 0);
        assert_eq!(cut, Some(1), "short of the mouth M");
        let route = a.route(0, &into, cut).unwrap();
        a.enter(0, route, None);
        a.note_claim(0, cut);
        let (waiter, inside) = (number(&a, 0), number(&a, 1));
        assert_eq!(a.module.get().route_end(waiter), Some(1));
        // the robot inside gets its way out only now, and is not behind the waiter
        let out = plan(&graph, &["S", "M", "F"]);
        let route = a.route(1, &out, None).unwrap();
        a.module.change().new_order(inside, route).unwrap();
        assert_eq!(a.module.change().release(inside, 2).unwrap().through, 2);
    }

    #[test]
    fn a_robot_that_waits_for_a_lift_has_no_road_beyond_its_claim() {
        let (graph, mut a) = started(false);
        let along = plan(&graph, &["A", "B", "D", "F"]);
        a.claim_limit(0, Some(1));
        let route = a.route(0, &along, a.cut(0, &along, 0)).unwrap();
        a.enter(0, route, None);
        let robot = number(&a, 0);
        assert_eq!(a.module.get().route_end(robot), Some(1));
        assert_eq!(a.module.change().release(robot, 3).unwrap().through, 1);
        // the lift is its own: the whole route is given to the module
        a.claim_limit(0, None);
        a.route_changed(0, &along);
        assert_eq!(a.module.get().route_end(robot), Some(3));
    }

    /// Robot 0 is on the route `nodes` (its order, no order sent: it is entered as
    /// the controller does at the start of a route); robot 1 stands on `B` if
    /// `holder`. Both have stood since 0 s, and it is 100 s now.
    fn scene(charger: bool, holder: bool, nodes: &[&str]) -> (Graph, TrafficAdapter) {
        scene_with(charger, holder, false, nodes)
    }

    /// [`scene`]; with `holder_first` the holder stands on `B` before the waiter is
    /// entered, so the waiter's order is taken only up to `A` and its wanted route goes
    /// on through `B`.
    fn scene_with(
        charger: bool,
        holder: bool,
        holder_first: bool,
        nodes: &[&str],
    ) -> (Graph, TrafficAdapter) {
        let (graph, mut adapter) = started(charger);
        if holder && holder_first {
            adapter.idle(1, node(&graph, "B"));
        }
        let plan = plan(&graph, nodes);
        let route = adapter.route(0, &plan, None).unwrap();
        adapter.enter(0, route, None);
        // the waiter is released to its first node, as the controller does at the start
        let waiter = number(&adapter, 0);
        assert!(adapter.module.change().release(waiter, 0).is_some());
        // the holder stands on B after the waiter's route was taken up to B
        if holder && !holder_first {
            adapter.idle(1, node(&graph, "B"));
        }
        adapter.now = 100.0;
        adapter
            .standing
            .report(number(&adapter, 0), node(&graph, "A"), 0.0);
        if holder {
            adapter
                .standing
                .report(number(&adapter, 1), node(&graph, "B"), 0.0);
        }
        (graph, adapter)
    }

    #[test]
    fn a_robot_not_going_to_charge_is_asked_round_a_bow_a_standing_robot_holds() {
        // R2 (a): the waiter's next node is the charger bow B, held by the standing robot 1
        // (idle, no job). It is asked at once for B and the edge into it. The request is
        // counted in the charger history and not in fix B's. In this harness fix B's wait
        // also names the holder (the order of its keep-standing), so this test shows the
        // request and its count, not that fix B is silent: see the report.
        let (graph, mut a) = scene(true, true, &["A", "B", "D", "F"]);
        let (waiter, holder) = (number(&a, 0), number(&a, 1));
        assert_eq!(
            a.module.get().holder(&Piece::Node(node(&graph, "B"))),
            Some(holder),
            "the holder holds the bow"
        );
        let wish = a.behind_charger(waiter).expect("asked at once");
        let avoid = a.avoid(&wish).expect("the bow is named");
        assert_eq!(avoid.avoid, HashSet::from([node(&graph, "B")]));
        let now = a.now;
        assert!(a.standing.ask(waiter, now), "fix B's count was not used");
        assert!(
            !a.standing.ask_charger(waiter, now),
            "the request is counted"
        );
    }

    #[test]
    fn a_holder_that_stood_before_the_waiter_came_is_asked_round_its_bow_too() {
        // R2 (a), holder first: robot 1 stands on B before robot 0 is entered. Robot 0's
        // taken route stops at A; the bow is on its wanted route only, and it is asked
        // round B all the same
        let (graph, mut a) = scene_with(true, true, true, &["A", "B", "D", "F"]);
        let (waiter, holder) = (number(&a, 0), number(&a, 1));
        assert_eq!(
            a.module.get().holder(&Piece::Node(node(&graph, "B"))),
            Some(holder),
            "the holder holds the bow"
        );
        let wish = a.behind_charger(waiter).expect("asked at once");
        let avoid = a.avoid(&wish).expect("the bow is named");
        assert_eq!(avoid.avoid, HashSet::from([node(&graph, "B")]));
    }

    #[test]
    fn a_robot_whose_destination_is_the_bow_is_not_asked() {
        // R2 (c): the robot goes to charge there, so it goes in
        let (_, mut a) = scene(true, true, &["A", "B"]);
        let waiter = number(&a, 0);
        assert!(a.behind_charger(waiter).is_none());
    }

    #[test]
    fn a_free_charger_bow_is_not_avoided() {
        // R2 (d): nobody holds the bow: the route is unchanged
        let (_, mut a) = scene(true, false, &["A", "B", "D", "F"]);
        let waiter = number(&a, 0);
        assert!(a.behind_charger(waiter).is_none());
    }

    #[test]
    fn without_a_charger_no_robot_is_asked_for_a_charger_bow() {
        // R2 (f): the same holder on B, but B is no charger: nothing changes
        let (_, mut a) = scene(false, true, &["A", "B", "D", "F"]);
        let waiter = number(&a, 0);
        assert!(a.behind_charger(waiter).is_none());
    }

    #[test]
    fn a_holder_that_has_not_stood_a_minute_is_not_asked_about() {
        // R2: the holder must have stood for 60 s too
        let (graph, mut a) = scene(true, true, &["A", "B", "D", "F"]);
        let (waiter, holder) = (number(&a, 0), number(&a, 1));
        a.standing = Standing::default();
        a.standing.report(waiter, node(&graph, "A"), 0.0);
        a.standing.report(holder, node(&graph, "B"), 50.0);
        assert!(a.behind_charger(waiter).is_none());
    }

    #[test]
    fn a_robot_is_asked_once_a_minute_and_at_most_ten_times_an_hour() {
        // R2 (e): cycles of 0.05 s over an hour; the requests are a minute apart and ten
        let (_, mut a) = scene(true, true, &["A", "B", "D", "F"]);
        let waiter = number(&a, 0);
        let mut asked = Vec::new();
        let mut t = 100.0;
        while t < 3700.0 {
            a.now = t;
            if a.behind_charger(waiter).is_some() {
                asked.push(t);
            }
            t += 0.05;
        }
        assert_eq!(asked.len(), CHARGER_REROUTES_PER_HOUR, "{asked:?}");
        assert!(asked.windows(2).all(|w| w[1] - w[0] >= 60.0), "{asked:?}");
    }
}
