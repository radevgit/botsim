//! Is the floor of a swerve free? Its outline against the outlines of what other
//! robots hold: the whole of each edge, a robot standing on each node, and the
//! swerves they have been allowed.
//!
//! The conflict map is not used: it lists pairs of edges near a junction, and a
//! swerve comes near edges beside it that are in no such pair.

use std::collections::{BTreeMap, BTreeSet};

use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_space::{SAMPLE_STEP, Sweep, TypeRef, node_bodies, path_sweep, sweep};

use crate::policy::{SwerveAnswer, SwerveAsk};

/// Something a robot holds.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Holding {
    Edge(EdgeIdx),
    Node(NodeIdx),
}

/// The outlines of the layout's edges and nodes for the robot types, each made when
/// it is first asked for.
#[derive(Debug)]
pub(crate) struct Outlines {
    types: Vec<TypeRef>,
    /// Outlines nearer than this (m) are in each other's way.
    clearance: f64,
    /// By type and edge; `None` for a lift ride.
    edges: BTreeMap<(usize, EdgeIdx), Option<Sweep>>,
    nodes: BTreeMap<(usize, NodeIdx), Sweep>,
}

impl Outlines {
    pub(crate) fn new(types: Vec<TypeRef>, clearance: f64) -> Outlines {
        Outlines {
            types,
            clearance,
            edges: BTreeMap::new(),
            nodes: BTreeMap::new(),
        }
    }

    /// The answer to `ask`, with `held` as (robot, what it holds) and the type of
    /// each robot by number (`manufacturer/seriesName`). Holdings of the asking
    /// robot do not count. A holder of a type that is not known is in the way.
    pub(crate) fn answer(
        &mut self,
        ask: &SwerveAsk,
        robot_types: &[String],
        held: impl IntoIterator<Item = (usize, Holding)>,
    ) -> SwerveAnswer {
        let graph = ask.graph;
        let type_of = |robot: usize| {
            let name = robot_types.get(robot)?;
            self.types.iter().position(|t| &t.name == name)
        };
        let outline_of = |area: &crate::policy::SwerveArea| {
            type_of(area.robot).map(|t| path_sweep(area.aside, &self.types[t], SAMPLE_STEP))
        };
        let Some(area) = outline_of(&ask.area) else {
            return SwerveAnswer::Refused;
        };
        let mut blockers: BTreeSet<usize> = ask
            .granted
            .iter()
            .filter(|other| other.robot != ask.area.robot && other.map == ask.area.map)
            .filter(|other| {
                outline_of(other).is_none_or(|other| area.contact(&other, self.clearance).is_some())
            })
            .map(|other| other.robot)
            .collect();
        let holders: Vec<(usize, Holding, Option<usize>)> = held
            .into_iter()
            .filter(|&(robot, _)| robot != ask.area.robot)
            .map(|(robot, holding)| (robot, holding, type_of(robot)))
            .collect();
        for (robot, holding, holder_type) in holders {
            let in_the_way = match holding {
                // The line of the swerve itself must not be held by anyone else.
                Holding::Edge(edge) if ask.edges.contains(&edge) => true,
                Holding::Edge(edge) => {
                    on_map(graph, graph.edges.get(edge).map(|e| e.start), ask)
                        && holder_type.is_none_or(|t| {
                            self.edge(graph, t, edge)
                                .is_some_and(|(o, clearance)| area.contact(o, clearance).is_some())
                        })
                }
                Holding::Node(node) => {
                    on_map(graph, Some(node), ask)
                        && holder_type.is_none_or(|t| {
                            let (o, clearance) = self.node(graph, t, node);
                            area.contact(o, clearance).is_some()
                        })
                }
            };
            if in_the_way {
                blockers.insert(robot);
            }
        }
        if blockers.is_empty() {
            SwerveAnswer::Free
        } else {
            SwerveAnswer::Blocked(blockers.into_iter().collect())
        }
    }

    fn edge(&mut self, graph: &Graph, t: usize, edge: EdgeIdx) -> Option<(&Sweep, f64)> {
        let types = &self.types;
        let clearance = self.clearance;
        self.edges
            .entry((t, edge))
            .or_insert_with(|| sweep(graph, edge, &types[t], SAMPLE_STEP))
            .as_ref()
            .map(|s| (s, clearance))
    }

    fn node(&mut self, graph: &Graph, t: usize, node: NodeIdx) -> (&Sweep, f64) {
        let types = &self.types;
        let outline = self
            .nodes
            .entry((t, node))
            .or_insert_with(|| Sweep::from_bodies(node_bodies(graph, node, &types[t])));
        (outline, self.clearance)
    }
}

/// Is `node` on the map of the swerve asked for?
fn on_map(graph: &Graph, node: Option<NodeIdx>, ask: &SwerveAsk) -> bool {
    node.and_then(|n| graph.nodes.get(n))
        .is_some_and(|n| n.map == ask.area.map)
}
