//! Is the floor of a swerve free, and which edges and nodes does an allowed one
//! close to other robots? Its outline against the outlines of what they hold: the
//! whole of each edge, a robot standing on each node, and the swerves they have been
//! allowed.
//!
//! The conflict map is not used: it lists pairs of edges near a junction, and a
//! swerve comes near edges beside it that are in no such pair.

use std::collections::{BTreeMap, BTreeSet};

use botsim_model::graph::{EdgeIdx, Graph, MapIdx, NodeIdx};
use botsim_space::{SAMPLE_STEP, Sweep, TypeRef, node_bodies, path_sweep, sweep};

use crate::policy::{SwerveAnswer, SwerveAsk};

/// Something a robot holds.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Holding {
    Edge(EdgeIdx),
    Node(NodeIdx),
}

/// The floor of one swerve.
#[derive(Debug)]
pub(crate) struct Floor {
    pub(crate) map: MapIdx,
    /// The edges of the route the swerve runs along.
    line: Vec<EdgeIdx>,
    /// What its part off the line covers.
    outline: Sweep,
}

impl Floor {
    /// Does the swerve run along one of `edges`?
    pub(crate) fn runs_along(&self, edges: &[EdgeIdx]) -> bool {
        self.line.iter().any(|edge| edges.contains(edge))
    }
}

/// What a swerve closes to the robots of one type.
#[derive(Debug, Default, Hash)]
pub(crate) struct Closed {
    pub(crate) edges: BTreeSet<EdgeIdx>,
    pub(crate) nodes: BTreeSet<NodeIdx>,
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

    /// The number of the type `name` (`manufacturer/seriesName`).
    fn type_of(&self, name: &str) -> Option<usize> {
        self.types.iter().position(|t| t.name == name)
    }

    /// The floor of the swerve asked for by a robot of the type `name`; `None` if the
    /// type is not known.
    pub(crate) fn floor(&self, name: &str, ask: &SwerveAsk) -> Option<Floor> {
        let robot_type = &self.types[self.type_of(name)?];
        Some(Floor {
            map: ask.map,
            line: ask.edges.to_vec(),
            outline: path_sweep(ask.aside, robot_type, SAMPLE_STEP),
        })
    }

    /// May robot `robot` have `floor`, with `granted` as (robot, floor it has been
    /// allowed), `held` as (robot, what it holds) and the type name of each robot by
    /// number? What the robot itself holds does not count. A holder of a type that
    /// is not known is in the way.
    pub(crate) fn answer<'a>(
        &mut self,
        graph: &Graph,
        floor: &Floor,
        robot: usize,
        robot_types: &[String],
        granted: impl IntoIterator<Item = (usize, &'a Floor)>,
        held: impl IntoIterator<Item = (usize, Holding)>,
    ) -> SwerveAnswer {
        let mut blockers: BTreeSet<usize> = granted
            .into_iter()
            .filter(|&(other, _)| other != robot)
            .filter(|(_, other)| {
                other.map == floor.map
                    && floor
                        .outline
                        .contact(&other.outline, self.clearance)
                        .is_some()
            })
            .map(|(other, _)| other)
            .collect();
        for (holder, holding) in held {
            if holder == robot {
                continue;
            }
            let holder_type = robot_types.get(holder).and_then(|n| self.type_of(n));
            if self.in_the_way(graph, floor, holder_type, holding) {
                blockers.insert(holder);
            }
        }
        if blockers.is_empty() {
            SwerveAnswer::Free
        } else {
            SwerveAnswer::Blocked(blockers.into_iter().collect())
        }
    }

    /// Every edge and node that a robot of the type `name` may not have while `floor`
    /// is another's.
    pub(crate) fn closed(&mut self, graph: &Graph, floor: &Floor, name: &str) -> Closed {
        let robot_type = self.type_of(name);
        let edges = (0..graph.edges.len())
            .filter(|&e| self.in_the_way(graph, floor, robot_type, Holding::Edge(e)))
            .collect();
        let nodes = (0..graph.nodes.len())
            .filter(|&n| self.in_the_way(graph, floor, robot_type, Holding::Node(n)))
            .collect();
        Closed { edges, nodes }
    }

    /// Is a robot of this type that has `holding` in the way of `floor`?
    fn in_the_way(
        &mut self,
        graph: &Graph,
        floor: &Floor,
        robot_type: Option<usize>,
        holding: Holding,
    ) -> bool {
        match holding {
            // the line of the swerve itself is the swerving robot's alone
            Holding::Edge(edge) if floor.line.contains(&edge) => true,
            Holding::Edge(edge) => {
                on_map(graph, graph.edges.get(edge).map(|e| e.start), floor.map)
                    && robot_type.is_none_or(|t| {
                        let clearance = self.clearance;
                        self.edge(graph, t, edge)
                            .is_some_and(|o| floor.outline.contact(o, clearance).is_some())
                    })
            }
            Holding::Node(node) => {
                on_map(graph, Some(node), floor.map)
                    && robot_type.is_none_or(|t| {
                        let clearance = self.clearance;
                        floor
                            .outline
                            .contact(self.node(graph, t, node), clearance)
                            .is_some()
                    })
            }
        }
    }

    fn edge(&mut self, graph: &Graph, t: usize, edge: EdgeIdx) -> Option<&Sweep> {
        let types = &self.types;
        self.edges
            .entry((t, edge))
            .or_insert_with(|| sweep(graph, edge, &types[t], SAMPLE_STEP))
            .as_ref()
    }

    fn node(&mut self, graph: &Graph, t: usize, node: NodeIdx) -> &Sweep {
        let types = &self.types;
        self.nodes
            .entry((t, node))
            .or_insert_with(|| Sweep::from_bodies(node_bodies(graph, node, &types[t])))
    }
}

/// Is `node` on the map `map`?
fn on_map(graph: &Graph, node: Option<NodeIdx>, map: MapIdx) -> bool {
    node.and_then(|n| graph.nodes.get(n))
        .is_some_and(|n| n.map == map)
}
