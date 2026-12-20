//! Places of a layout where robots cannot pass each other, derived from the conflict
//! map and the graph: no layout is named.

use std::collections::BTreeSet;

use botsim_model::graph::{Graph, NodeIdx};
use botsim_space::TypeRef;
use botsim_space::conflict::ConflictMap;
use vdma_lif::Lif;

/// The junctions of the layout: groups of nodes where two of the nodes, a and b, share at
/// least two neighbours (the exits), and each of a and b conflicts with each exit. Robots
/// on such nodes cannot pass each other there, and a robot on any node of the group keeps
/// the others off the group. `map` must be the conflict map of the same file and types.
/// Returns the node ids of each junction, in the order of the layout's nodes.
pub fn junctions(
    lif: &Lif,
    types: &[TypeRef],
    map: &ConflictMap,
) -> Result<Vec<Vec<String>>, String> {
    let graph = Graph::from_lif(lif).map_err(|e| format!("{e:?}"))?;
    // two robots on two nodes that are not neighbours
    let node_node: BTreeSet<(String, String)> = map
        .node_node_pairs
        .iter()
        .flat_map(|p| p.conflicts.iter())
        .map(|c| ordered(c.node_a.clone(), c.node_b.clone()))
        .collect();
    // a robot standing on a node against an edge that does not touch it
    let node_edge: BTreeSet<(String, String)> = map
        .node_pairs
        .iter()
        .flat_map(|p| p.conflicts.iter())
        .map(|c| (c.node.clone(), c.edge.clone()))
        .collect();
    let mut neighbours = vec![BTreeSet::new(); graph.nodes.len()];
    for e in &graph.edges {
        neighbours[e.start].insert(e.end);
        neighbours[e.end].insert(e.start);
    }
    // the longest robot of the fleet: neighbours nearer than that overlap a robot on either
    let longest = types.iter().map(|t| t.length).fold(0.0, f64::max);
    // a robot standing on `a` conflicts with the exit `c` of `b`: a neighbour of `a` nearer
    // than a robot is long (the node list leaves neighbours out), another node, or an edge
    // between `b` and `c` (a robot standing on `a` against it)
    let conflict_exit = |a: NodeIdx, b: NodeIdx, c: NodeIdx| {
        let node = &graph.nodes[a].id;
        let near = graph.edges.iter().any(|e| {
            ((e.start, e.end) == (a, c) || (e.start, e.end) == (c, a)) && e.length < longest
        });
        near || node_node.contains(&ordered(node.clone(), graph.nodes[c].id.clone()))
            || graph
                .edges
                .iter()
                .filter(|e| (e.start, e.end) == (b, c) || (e.start, e.end) == (c, b))
                .any(|e| node_edge.contains(&(node.clone(), e.id.clone())))
    };
    let mut groups: BTreeSet<Vec<NodeIdx>> = BTreeSet::new();
    for a in 0..graph.nodes.len() {
        // the nodes two steps from a: the other end of a junction
        let two: BTreeSet<NodeIdx> = neighbours[a]
            .iter()
            .flat_map(|&m| neighbours[m].iter().copied())
            .filter(|&b| b != a)
            .collect();
        for b in two {
            let exits: Vec<NodeIdx> = neighbours[a]
                .intersection(&neighbours[b])
                .copied()
                .filter(|&c| c != a && c != b)
                .collect();
            if exits.len() < 2
                || !exits
                    .iter()
                    .all(|&c| conflict_exit(a, b, c) && conflict_exit(b, a, c))
            {
                continue;
            }
            let mut group = exits;
            group.extend([a, b]);
            group.sort_unstable();
            groups.insert(group);
        }
    }
    Ok(groups
        .iter()
        .map(|group| group.iter().map(|&n| graph.nodes[n].id.clone()).collect())
        .collect())
}

/// An unordered pair of node ids, smallest first.
fn ordered(a: String, b: String) -> (String, String) {
    if a <= b { (a, b) } else { (b, a) }
}

/// The merges of the layout: entry nodes `a` and `b` with a common next node `c` (edges
/// `a -> c` and `b -> c`), where `c` has at least two incoming edges, there is no edge
/// `c -> a` or `c -> b`, `a` and `b` are not joined by an edge, and a robot on `a` conflicts
/// with the edge `b -> c` and a robot on `b` with the edge `a -> c`. Returned as the ids of
/// `(a, b, c)`, `a` before `b`.
pub fn merges(lif: &Lif, map: &ConflictMap) -> Result<Vec<(String, String, String)>, String> {
    let graph = Graph::from_lif(lif).map_err(|e| format!("{e:?}"))?;
    // a robot standing on a node against an edge that does not touch it
    let node_edge: BTreeSet<(String, String)> = map
        .node_pairs
        .iter()
        .flat_map(|p| p.conflicts.iter())
        .map(|c| (c.node.clone(), c.edge.clone()))
        .collect();
    let mut next = vec![BTreeSet::new(); graph.nodes.len()];
    let mut incoming = vec![0usize; graph.nodes.len()];
    for e in &graph.edges {
        next[e.start].insert(e.end);
        incoming[e.end] += 1;
    }
    let edge_id = |from: NodeIdx, to: NodeIdx| {
        graph
            .edges
            .iter()
            .find(|e| e.start == from && e.end == to)
            .map(|e| e.id.clone())
    };
    let mut found: BTreeSet<(String, String, String)> = BTreeSet::new();
    for a in 0..graph.nodes.len() {
        for b in (a + 1)..graph.nodes.len() {
            // a and b must not be joined by an edge: a chain a - b - c is not a merge
            if next[a].contains(&b) || next[b].contains(&a) {
                continue;
            }
            for &c in next[a].intersection(&next[b]) {
                // no edge back from c to an entry: a two-way chain is not a merge
                if c == a
                    || c == b
                    || incoming[c] < 2
                    || next[c].contains(&a)
                    || next[c].contains(&b)
                {
                    continue;
                }
                let (Some(ac), Some(bc)) = (edge_id(a, c), edge_id(b, c)) else {
                    continue;
                };
                let (na, nb) = (&graph.nodes[a].id, &graph.nodes[b].id);
                if node_edge.contains(&(na.clone(), bc)) && node_edge.contains(&(nb.clone(), ac)) {
                    found.insert((na.clone(), nb.clone(), graph.nodes[c].id.clone()));
                }
            }
        }
    }
    Ok(found.into_iter().collect())
}
