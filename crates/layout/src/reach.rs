//! Where a robot type can drive.
//!
//! The unit is "driving edge e", not the node: whether a robot may drive edge
//! `f` after edge `e` depends on how `e` ended (the turn rules of its
//! kinematics, `Graph::can_follow` of `botsim-model`, the rules the driver uses).
//! There is an arc e -> f if e ends where f starts, the type may drive both and
//! `can_follow` says yes. A robot that enters a place it cannot leave is lost, so
//! "reachable" is not enough: the analysis uses the biggest strongly connected set
//! of edges (`docs/graph_problems.md`, G1, G7). A node is in it if a robot can
//! arrive there on an edge of that set.

use std::collections::HashMap;

use botsim_model::graph::{Graph, GraphError, TypeIdx};
use vdma_lif::Lif;

/// A robot type of the fleet, as the analysis needs it (defined in `botsim-space`).
pub use botsim_space::TypeRef;

/// Where a node is for one robot type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Place {
    /// No edge the type may drive touches the node.
    Unused,
    /// A robot can arrive here and still get out and back (biggest connected set).
    Main,
    /// Touched by drivable edges but not in the main set: a robot may get lost
    /// here or can never get there.
    Outside,
}

/// The result of the analysis for one robot type: what the findings and the
/// start-node check are built from.
pub struct Analysis {
    pub graph: Graph,
    /// The type's number in `graph`.
    pub robot_type: TypeIdx,
    /// Per graph edge: may the type drive it (edge and both end nodes allow it).
    pub usable: Vec<bool>,
    /// Per graph node.
    place: Vec<Place>,
    /// Edges where the turn rule blocks every way on.
    blocked: Vec<usize>,
}

impl Analysis {
    /// Is the node in the biggest connected set of the type (graph node index)?
    pub fn node_in_main(&self, node: usize) -> bool {
        self.place.get(node) == Some(&Place::Main)
    }

    /// Where each graph node is for the type.
    pub fn places(&self) -> &[Place] {
        &self.place
    }

    /// The edges where the turn rule blocks every way on.
    pub fn blocked(&self) -> &[usize] {
        &self.blocked
    }
}

/// Build the edge graph of the type and find its biggest connected set. The
/// error: the layout cannot be turned into a graph.
pub fn analyze(lif: &Lif, t: &TypeRef) -> Result<Analysis, GraphError> {
    let graph = Graph::from_lif(lif)?;
    let robot_type = graph.type_idx(&t.manufacturer, &t.series);
    let ne = graph.edges.len();
    let usable: Vec<bool> = (0..ne).map(|e| graph.edge_allows(e, robot_type)).collect();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); ne];
    for (e, edge) in graph.edges.iter().enumerate() {
        if !usable[e] {
            continue;
        }
        for &f in graph.out_edges(edge.end) {
            if usable[f] && graph.can_follow(e, f, t.kinematics, robot_type) {
                adj[e].push(f);
            }
        }
    }

    // Edges where a robot arrives, the type may drive on, but none of them can
    // follow (G1): the turn rule blocks it. (No way on at all is a dead end, which
    // the connected-set findings below cover.)
    let blocked: Vec<usize> = (0..ne)
        .filter(|&e| {
            usable[e]
                && adj[e].is_empty()
                && graph
                    .out_edges(graph.edges[e].end)
                    .iter()
                    .any(|&f| usable[f])
        })
        .collect();

    let comp = strongly_connected(&adj);
    let mut size: HashMap<usize, usize> = HashMap::new();
    for e in 0..ne {
        if usable[e] {
            *size.entry(comp[e]).or_default() += 1;
        }
    }
    // Biggest set with a cycle (two edges at least); the smallest component
    // number breaks ties, so the result is stable.
    let main = size
        .iter()
        .filter(|(_, s)| **s >= 2)
        .max_by_key(|(c, s)| (**s, std::cmp::Reverse(**c)))
        .map(|(c, _)| *c);

    let nn = graph.nodes.len();
    let mut place = vec![Place::Unused; nn];
    for (e, edge) in graph.edges.iter().enumerate() {
        if !usable[e] {
            continue;
        }
        for n in [edge.start, edge.end] {
            if place[n] == Place::Unused {
                place[n] = Place::Outside;
            }
        }
        if Some(comp[e]) == main {
            place[edge.end] = Place::Main;
        }
    }

    Ok(Analysis {
        graph,
        robot_type,
        usable,
        place,
        blocked,
    })
}

/// Strongly connected components (iterative Tarjan): the component number of each vertex.
fn strongly_connected(adj: &[Vec<usize>]) -> Vec<usize> {
    const NONE: usize = usize::MAX;
    let n = adj.len();
    let mut index = vec![NONE; n];
    let mut low = vec![0; n];
    let mut on_stack = vec![false; n];
    let mut comp = vec![NONE; n];
    let mut stack: Vec<usize> = Vec::new();
    let mut next_index = 0;
    let mut next_comp = 0;
    for root in 0..n {
        if index[root] != NONE {
            continue;
        }
        // (vertex, position in its adjacency list)
        let mut work: Vec<(usize, usize)> = vec![(root, 0)];
        index[root] = next_index;
        low[root] = next_index;
        next_index += 1;
        stack.push(root);
        on_stack[root] = true;
        while let Some(&mut (v, ref mut pos)) = work.last_mut() {
            if let Some(&w) = adj[v].get(*pos) {
                *pos += 1;
                if index[w] == NONE {
                    index[w] = next_index;
                    low[w] = next_index;
                    next_index += 1;
                    stack.push(w);
                    on_stack[w] = true;
                    work.push((w, 0));
                } else if on_stack[w] {
                    low[v] = low[v].min(index[w]);
                }
            } else {
                work.pop();
                if let Some(&(parent, _)) = work.last() {
                    low[parent] = low[parent].min(low[v]);
                }
                if low[v] == index[v] {
                    while let Some(w) = stack.pop() {
                        on_stack[w] = false;
                        comp[w] = next_comp;
                        if w == v {
                            break;
                        }
                    }
                    next_comp += 1;
                }
            }
        }
    }
    comp
}
