//! An area of the layout that routes avoid for trips that do not need it (A1): the
//! edges that start or end in it cost more, by a factor, for a robot that is not
//! charging (see `botsim_router::types::TypeRouting`). The area is a list of nodes.

use crate::graph::NodeIdx;

/// An area of nodes and the factor its edges cost, `1.0` for no change.
#[derive(Debug, Clone, PartialEq)]
pub struct Area {
    /// The nodes of the area, in the layout's numbering.
    pub nodes: Vec<NodeIdx>,
    /// The factor of the cost of an edge that starts or ends in the area: at least 1.
    pub factor: f64,
}

impl Area {
    /// Whether the node is in the area.
    pub fn contains(&self, node: NodeIdx) -> bool {
        self.nodes.contains(&node)
    }
}
