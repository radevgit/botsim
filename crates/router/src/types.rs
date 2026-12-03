//! What each robot type may drive, prepared once for the searches.

use botsim_model::graph::{EdgeIdx, Graph};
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

/// What a robot type may drive (S55): the layout lists the types that may use
/// each node and edge.
#[derive(Debug)]
pub struct TypeRouting {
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
    /// The allowed edges into each node.
    pub into: Vec<Vec<EdgeIdx>>,
}

impl TypeRouting {
    /// For the robot type `manufacturer` / `series` with `kinematics` on `graph`.
    pub fn new(
        graph: &Graph,
        kinematics: Kinematics,
        manufacturer: &str,
        series: &str,
    ) -> TypeRouting {
        let ok: Vec<bool> = (0..graph.edges.len())
            .map(|e| graph.edge_allows(e, manufacturer, series))
            .collect();
        let cost = travel_lengths(graph, manufacturer, series);
        let bows = charger_bows(graph);
        let route_cost = cost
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
        TypeRouting {
            omnidirectional: kinematics == Kinematics::Omnidirectional,
            into: in_edges(graph, &ok),
            turns: Turns::for_type(graph, kinematics, manufacturer, series),
            cost,
            route_cost,
            ok,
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
