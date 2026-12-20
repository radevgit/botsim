//! What each robot type may drive, prepared once for the searches.

use botsim_model::area::Area;
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx, TypeIdx};
use botsim_model::spec::Kinematics;

use crate::route::{Mover, Turns, in_edges, travel_lengths};

/// The metres a route is charged for each edge that drives into a charger
/// interaction node (a charger bow) (R1). The planner adds it to the cost of every
/// edge into such a node, so a route that drives through a bow to get elsewhere
/// pays it, and a bypass up to this much longer is taken. A route to the bow itself
/// pays it on its last edge only, and every route to that node pays the same, so
/// its choice does not change.
pub const CHARGER_BOW_PENALTY: f64 = 10.0;

/// `bows[n]`: node `n` is an interaction node of a station of type `charger` (a
/// charger bow). Nodes the graph does not have are not bows.
pub fn charger_bows(graph: &Graph) -> Vec<bool> {
    let mut bows = vec![false; graph.nodes.len()];
    for station in &graph.stations {
        let is_charger = station
            .station_type
            .as_deref()
            .is_some_and(|t| t.eq_ignore_ascii_case("charger"));
        if !is_charger {
            continue;
        }
        for &node in &station.interaction_nodes {
            if let Some(bow) = bows.get_mut(node) {
                *bow = true;
            }
        }
    }
    bows
}

/// The cost of a trip that does not need the areas (A1) for each edge, and which nodes are
/// in an area: each edge's `route_cost` times the factor of every area its start or its
/// end is in. A node the graph does not have is in no area.
fn area_costs(graph: &Graph, route_cost: &[f64], areas: &[Area]) -> (Vec<f64>, Vec<bool>) {
    let mut in_area = vec![false; graph.nodes.len()];
    let mut factor = vec![1.0; graph.edges.len()];
    for area in areas {
        let mut member = vec![false; graph.nodes.len()];
        for &n in &area.nodes {
            if let Some(m) = member.get_mut(n) {
                *m = true;
            }
        }
        for (n, &m) in member.iter().enumerate() {
            if m {
                in_area[n] = true;
            }
        }
        for (e, edge) in graph.edges.iter().enumerate() {
            let touches = member.get(edge.start).copied().unwrap_or(false)
                || member.get(edge.end).copied().unwrap_or(false);
            if touches {
                factor[e] *= area.factor;
            }
        }
    }
    let area_cost = route_cost
        .iter()
        .zip(&factor)
        .map(|(&c, &f)| c * f)
        .collect();
    (area_cost, in_area)
}

/// What a robot type may drive (S55): the layout lists the types that may use
/// each node and edge.
#[derive(Debug)]
pub struct TypeRouting {
    /// The type's number in the graph.
    pub robot_type: TypeIdx,
    /// An omnidirectional type drives off in any direction without turning.
    pub omnidirectional: bool,
    /// `ok[e]`: the type may drive edge `e` (the edge and both its nodes allow it).
    pub ok: Vec<bool>,
    /// The turns the type cannot make (S73); `None` if it can make them all.
    pub turns: Option<Turns>,
    /// The distance the type drives on each edge (S74): a curve is longer than the
    /// straight line between its nodes.
    pub cost: Vec<f64>,
    /// What the route search charges for each edge: `cost`, plus
    /// [`CHARGER_BOW_PENALTY`] on each edge into a charger interaction node. It is
    /// the base of the load-aware cost (the dispatcher's distances use `cost`).
    pub route_cost: Vec<f64>,
    /// The cost of a trip that does not need the areas (A1): `route_cost` times the
    /// factor of each area that the edge starts or ends in (the factors of several areas
    /// multiply). The same as `route_cost` where no area touches the edge.
    pub area_cost: Vec<f64>,
    /// `in_area[n]`: node `n` is in one of the areas.
    pub in_area: Vec<bool>,
    /// The allowed edges into each node.
    pub into: Vec<Vec<EdgeIdx>>,
}

impl TypeRouting {
    /// For the robot type `robot_type` ([`Graph::type_idx`]) with `kinematics` on
    /// `graph`, and the layout's `areas` (A1; none: the plain costs).
    pub fn new(
        graph: &Graph,
        kinematics: Kinematics,
        robot_type: TypeIdx,
        areas: &[Area],
    ) -> TypeRouting {
        let ok: Vec<bool> = (0..graph.edges.len())
            .map(|e| graph.edge_allows(e, robot_type))
            .collect();
        let cost = travel_lengths(graph, robot_type);
        let bows = charger_bows(graph);
        let route_cost: Vec<f64> = cost
            .iter()
            .enumerate()
            .map(|(e, &c)| {
                let into_bow = graph
                    .edges
                    .get(e)
                    .is_some_and(|edge| bows.get(edge.end).copied().unwrap_or(false));
                if into_bow { c + CHARGER_BOW_PENALTY } else { c }
            })
            .collect();
        let (area_cost, in_area) = area_costs(graph, &route_cost, areas);
        TypeRouting {
            robot_type,
            omnidirectional: kinematics == Kinematics::Omnidirectional,
            into: in_edges(graph, &ok),
            turns: Turns::for_type(graph, kinematics, robot_type),
            cost,
            route_cost,
            area_cost,
            in_area,
            ok,
        }
    }

    /// Whether the node is in one of the areas (A1).
    pub fn in_area(&self, node: NodeIdx) -> bool {
        self.in_area.get(node).copied().unwrap_or(false)
    }

    /// Like [`mover`](Self::mover), with the cost of a trip that does not need the areas
    /// ([`area_cost`](Self::area_cost)).
    pub fn mover_area(&self) -> Mover<'_> {
        Mover {
            ok: &self.ok,
            cost: &self.area_cost,
            turns: self.turns.as_ref(),
        }
    }

    /// What the type can drive, for the route search.
    pub fn mover(&self) -> Mover<'_> {
        Mover {
            ok: &self.ok,
            cost: &self.route_cost,
            turns: self.turns.as_ref(),
        }
    }

    /// Like [`mover`](Self::mover), with another cost per edge (the length plus the
    /// load penalty).
    pub fn mover_with<'a>(&'a self, cost: &'a [f64]) -> Mover<'a> {
        Mover {
            ok: &self.ok,
            cost,
            turns: self.turns.as_ref(),
        }
    }
}
