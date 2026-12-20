//! The conflicts of a layout for the fleet, as the traffic rules are given them
//! ([`TrafficPolicy::conflicts`](crate::policy::TrafficPolicy::conflicts) and the two
//! calls after it): per pair of robot types. They are made by `botsim-space` from
//! the layout and the factsheets.
//!
//! All are numbers: a robot type is its place in the controller's type list
//! ([`Setup::types`](crate::policy::Setup::types), [`Config::robot_types`]
//! (crate::cycle::Config::robot_types)), a node or an edge its place in the layout.
//! A number with no type, node or edge is left out by the rules.

use botsim_model::graph::{EdgeIdx, NodeIdx};

/// The conflicting edge pairs of one pair of robot types: the first edge is driven
/// by a robot of `type_a`, the second by one of `type_b`. Both orders of two
/// different types are listed by the checker; a type with itself once. Each pair
/// counts both ways.
#[derive(Debug, Clone, PartialEq)]
pub struct ConflictInput {
    pub type_a: usize,
    pub type_b: usize,
    pub edges: Vec<(EdgeIdx, EdgeIdx)>,
}

/// The node-edge conflicts of one pair of robot types: a robot of `type_node`
/// standing on a node against an edge (that does not touch the node) driven by a
/// robot of `type_edge`.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeConflictInput {
    pub type_node: usize,
    pub type_edge: usize,
    /// (node, edge)
    pub pairs: Vec<(NodeIdx, EdgeIdx)>,
}

/// The node-node conflicts of one pair of robot types: two different nodes too
/// close for a robot of `type_a` on the first and one of `type_b` on the second,
/// standing or turning there. Each pair counts both ways.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeNodeConflictInput {
    pub type_a: usize,
    pub type_b: usize,
    /// (node for `type_a`, node for `type_b`)
    pub pairs: Vec<(NodeIdx, NodeIdx)>,
}
