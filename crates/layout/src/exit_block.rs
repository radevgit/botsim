//! The places of a layout whose only way out another robot can block (see the text
//! of the `exit-block` check in `botsim-check`, which reports them).

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet};

use botsim_model::graph::{Graph, NodeIdx};
use botsim_space::conflict::ConflictMap;
use botsim_space::{Sweep, standing_body, sweep};
use vdma_lif::Lif;

use crate::reach::{self, Analysis, TypeRef};

/// A node from which a robot can block the way out.
#[derive(Debug, Clone, PartialEq)]
pub struct Blocker {
    pub node: String,
    /// The robot there is waiting for the place (see the module text); only these
    /// are findings.
    pub waiting: bool,
}

/// A place, for a robot of one type on it and one of a type (maybe the same)
/// somewhere that can be there at once and blocks its way out.
#[derive(Debug, Clone, PartialEq)]
pub struct Case {
    /// Node id of the place.
    pub place: String,
    /// A station that has the place as an interaction node.
    pub station: Option<String>,
    /// The type on the place.
    pub type_place: String,
    /// The type on the blocking nodes.
    pub type_wait: String,
    /// Node ids of the way out, from the place on.
    pub way: Vec<String>,
    /// In layout order; never empty.
    pub blockers: Vec<Blocker>,
}

/// The conflicts of the map for one ordered pair (type that waits, type on the
/// place), by graph index.
#[derive(Default)]
struct Blocking {
    /// way edge -> nodes where a waiting robot conflicts with it
    by_edge: HashMap<usize, Vec<usize>>,
    /// way node -> nodes where a waiting robot conflicts with a robot on it
    by_node: HashMap<usize, Vec<usize>>,
}

fn blocking(g: &Graph, map: &ConflictMap, wait: &str, place: &str) -> Blocking {
    let mut b = Blocking::default();
    for p in &map.node_pairs {
        if p.type_node != wait || p.type_edge != place {
            continue;
        }
        for c in &p.conflicts {
            if let (Some(n), Some(e)) = (g.node_idx(&c.node), g.edge_idx(&c.edge)) {
                b.by_edge.entry(e).or_default().push(n);
            }
        }
    }
    for p in &map.node_node_pairs {
        for c in &p.conflicts {
            let (Some(x), Some(y)) = (g.node_idx(&c.node_a), g.node_idx(&c.node_b)) else {
                continue;
            };
            if p.type_a == wait && p.type_b == place {
                b.by_node.entry(y).or_default().push(x);
            }
            if p.type_b == wait && p.type_a == place {
                b.by_node.entry(x).or_default().push(y);
            }
        }
    }
    b
}

/// The only way out of `place`: its nodes (from the place on) and edges. `None`
/// if the type does not have exactly one edge out of it.
fn way_out(a: &Analysis, t: &TypeRef, place: usize) -> Option<(Vec<usize>, Vec<usize>)> {
    let g = &a.graph;
    let outs: Vec<usize> = g
        .out_edges(place)
        .iter()
        .copied()
        .filter(|&e| a.usable[e])
        .collect();
    let [mut e] = outs[..] else {
        return None;
    };
    let mut nodes = vec![place, g.edges[e].end];
    let mut edges = vec![e];
    loop {
        let back = g.edges[e].start;
        let next: Vec<usize> = g
            .out_edges(g.edges[e].end)
            .iter()
            .copied()
            .filter(|&f| {
                a.usable[f]
                    && g.edges[f].end != back
                    && g.can_follow(e, f, t.kinematics, &t.manufacturer, &t.series)
            })
            .collect();
        let [f] = next[..] else {
            break;
        };
        if nodes.contains(&g.edges[f].end) {
            break;
        }
        nodes.push(g.edges[f].end);
        edges.push(f);
        e = f;
    }
    Some((nodes, edges))
}

/// The places of a type: node index and a station that names it.
fn places<'a>(lif: &'a Lif, a: &Analysis) -> Vec<(usize, Option<&'a str>)> {
    let g = &a.graph;
    let mut stations: HashMap<usize, &str> = HashMap::new();
    for s in lif
        .origins
        .iter()
        .flat_map(|o| &o.layouts)
        .flat_map(|l| l.stations.iter().flatten())
    {
        for n in s.interaction_node_ids.iter().filter_map(|n| g.node_idx(n)) {
            stations.entry(n).or_insert(&s.station_id);
        }
    }
    let mut neighbours: Vec<HashSet<usize>> = vec![HashSet::new(); g.nodes.len()];
    for (e, edge) in g.edges.iter().enumerate() {
        if a.usable[e] {
            neighbours[edge.start].insert(edge.end);
            neighbours[edge.end].insert(edge.start);
        }
    }
    (0..g.nodes.len())
        .filter(|n| stations.contains_key(n) || neighbours[*n].len() == 1)
        .map(|n| (n, stations.get(&n).copied()))
        .collect()
}

/// For each edge a type may drive: how far it still is to `goal` once the edge has
/// been driven (turn rules apply); infinite if there is no way.
fn distances_to(g: &Graph, preds: &[Vec<usize>], lengths: &[f64], goal: usize) -> Vec<f64> {
    let mut dist = vec![f64::INFINITY; g.edges.len()];
    // (distance in micrometres, edge): an ordered key for the queue
    let key = |d: f64| (d * 1e6).round() as u64;
    let mut queue = BinaryHeap::new();
    for (e, edge) in g.edges.iter().enumerate() {
        if edge.end == goal {
            dist[e] = 0.0;
            queue.push(Reverse((0, e)));
        }
    }
    while let Some(Reverse((k, f))) = queue.pop() {
        if k > key(dist[f]) {
            continue;
        }
        let through = lengths[f] + dist[f];
        for &e in &preds[f] {
            if through < dist[e] {
                dist[e] = through;
                queue.push(Reverse((key(through), e)));
            }
        }
    }
    dist
}

/// What one type needs for the shortest ways and the swept outlines.
struct Typed<'a> {
    t: &'a TypeRef,
    a: Analysis,
    /// Per edge: the edges that it may follow on from.
    preds: Vec<Vec<usize>>,
    lengths: Vec<f64>,
    /// Edges into each node.
    into: Vec<Vec<usize>>,
    sweeps: HashMap<usize, Option<Sweep>>,
}

impl<'a> Typed<'a> {
    fn new(t: &'a TypeRef, a: Analysis) -> Self {
        let g = &a.graph;
        let mut preds = vec![Vec::new(); g.edges.len()];
        let mut into = vec![Vec::new(); g.nodes.len()];
        let lengths = (0..g.edges.len())
            .map(|e| {
                if a.usable[e] {
                    g.edge_travel_length(e, &t.manufacturer, &t.series)
                } else {
                    f64::INFINITY
                }
            })
            .collect();
        for (e, edge) in g.edges.iter().enumerate() {
            if !a.usable[e] {
                continue;
            }
            into[edge.end].push(e);
            for &f in g.out_edges(edge.end) {
                if a.usable[f] && g.can_follow(e, f, t.kinematics, &t.manufacturer, &t.series) {
                    preds[f].push(e);
                }
            }
        }
        Typed {
            t,
            a,
            preds,
            lengths,
            into,
            sweeps: HashMap::new(),
        }
    }

    /// The headings a robot can have when it has arrived over edge `e`: where `e`
    /// ends, or after a lift ride where the edges into the lift end.
    fn arrival_headings(&self, e: usize) -> Vec<f64> {
        let g = &self.a.graph;
        let end = |f: usize| g.edge_directions(f, &self.t.manufacturer, &self.t.series).1;
        if !g.edges[e].map_transition {
            return vec![end(e)];
        }
        self.into[g.edges[e].start]
            .iter()
            .filter(|&&f| !g.edges[f].map_transition)
            .map(|&f| end(f))
            .collect()
    }

    /// A robot standing on `node` as it arrived with `heading`.
    fn standing(&self, node: usize, heading: f64) -> Sweep {
        Sweep::from_bodies(
            standing_body(&self.a.graph, node, self.t, heading)
                .into_iter()
                .collect(),
        )
    }

    /// Does driving edge `e` conflict with `other`?
    fn edge_conflicts(&mut self, map: &ConflictMap, e: usize, other: &Sweep) -> bool {
        let (g, t) = (&self.a.graph, self.t);
        self.sweeps
            .entry(e)
            .or_insert_with(|| sweep(g, e, t, map.sample_step))
            .as_ref()
            .is_some_and(|s| map.conflicts(s, other))
    }
}

/// Can a robot of `wait` be on `node` while one of `place_type` stands on `place`
/// (`None`: no), and if so, is it waiting there for the place?
fn can_wait(
    map: &ConflictMap,
    wait: &mut Typed,
    node: usize,
    place: usize,
    on_place: &[Sweep],
    dist: &[f64],
) -> Option<bool> {
    let mut found = None;
    for e in wait.into[node].clone() {
        if wait.a.graph.edges[e].start == place {
            continue; // the way in leads through the occupied place
        }
        for heading in wait.arrival_headings(e) {
            let here = wait.standing(node, heading);
            for there in on_place {
                if map.conflicts(&here, there) || wait.edge_conflicts(map, e, there) {
                    continue;
                }
                found = Some(false);
                // the next edges on a shortest way to the place
                let g = &wait.a.graph;
                let next: Vec<usize> = g
                    .out_edges(node)
                    .iter()
                    .copied()
                    .filter(|&f| {
                        wait.preds[f].contains(&e)
                            && (wait.lengths[f] + dist[f] - dist[e]).abs() < 1e-6
                    })
                    .collect();
                for f in next {
                    let end = wait.a.graph.edges[f].end;
                    let waits = end == place
                        || wait.edge_conflicts(map, f, there)
                        || wait
                            .arrival_headings(f)
                            .into_iter()
                            .any(|h| map.conflicts(&wait.standing(end, h), there));
                    if waits {
                        return Some(true);
                    }
                }
            }
        }
    }
    found
}

/// All cases of a layout file for a fleet, with the waiting condition marked.
/// `map` must be the conflict map of the same file and types.
pub fn cases(lif: &Lif, types: &[TypeRef], map: &ConflictMap) -> Vec<Case> {
    // a layout that is no graph is reported by the reachability check
    let mut typed: Vec<Typed> = types
        .iter()
        .filter_map(|t| Some(Typed::new(t, reach::analyze(lif, t).ok()?)))
        .collect();
    let mut out = Vec::new();
    for i in 0..typed.len() {
        for j in 0..typed.len() {
            let t = typed[i].t;
            let u = typed[j].t;
            let conflicts = blocking(&typed[i].a.graph, map, &u.name, &t.name);
            for (place, station) in places(lif, &typed[i].a) {
                let Some((way, edges)) = way_out(&typed[i].a, t, place) else {
                    continue;
                };
                let nodes = way_conflicts(&conflicts, &way, &edges, place);
                // a robot standing on the place, as it arrived
                let on_place: Vec<Sweep> = typed[i].into[place]
                    .iter()
                    .flat_map(|&e| typed[i].arrival_headings(e))
                    .map(|h| typed[i].standing(place, h))
                    .collect();
                if on_place.is_empty() || nodes.is_empty() {
                    continue;
                }
                let wait = &mut typed[j];
                let dist = distances_to(&wait.a.graph, &wait.preds, &wait.lengths, place);
                let blockers: Vec<Blocker> = nodes
                    .into_iter()
                    .filter_map(|n| {
                        let waiting = can_wait(map, wait, n, place, &on_place, &dist)?;
                        Some(Blocker {
                            node: wait.a.graph.nodes[n].id.clone(),
                            waiting,
                        })
                    })
                    .collect();
                if blockers.is_empty() {
                    continue;
                }
                let g = &typed[i].a.graph;
                out.push(Case {
                    place: g.nodes[place].id.clone(),
                    station: station.map(str::to_string),
                    type_place: t.name.clone(),
                    type_wait: u.name.clone(),
                    way: way.iter().map(|&n| g.nodes[n].id.clone()).collect(),
                    blockers,
                });
            }
        }
    }
    out
}

/// The nodes where a robot standing on them conflicts with the way out of `place` (`way`
/// from the place on, `edges` its edges), other than the place itself.
fn way_conflicts(
    conflicts: &Blocking,
    way: &[usize],
    edges: &[usize],
    place: usize,
) -> BTreeSet<usize> {
    way.iter()
        .skip(1)
        .chain(
            edges
                .iter()
                .filter_map(|e| conflicts.by_edge.get(e))
                .flatten(),
        )
        .chain(
            way.iter()
                .filter_map(|n| conflicts.by_node.get(n))
                .flatten(),
        )
        .copied()
        .filter(|&n| n != place)
        .collect()
}

/// A stub of the layout: a place with the pieces that a robot on it and the way out of
/// it hold (see [`stubs`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Stub {
    /// Node id of the place.
    pub place: String,
    /// Node ids: the place, the way out from it, and every node where a robot standing
    /// on it conflicts with the way, for any robot type. Sorted.
    pub nodes: Vec<String>,
    /// Edge ids of the way out. Sorted.
    pub edges: Vec<String>,
}

/// The stubs of the layout: for each place (see the module text) the way out of it and
/// the nodes where a robot standing conflicts with that way, for every robot type of
/// `types`, as the conflict map `map` gives them. Unlike [`cases`] this does not ask
/// whether a robot can wait there: a robot standing on such a node takes part in the
/// stub too. Lowest place id first; empty if no type has a way out of a place.
pub fn stubs(lif: &Lif, types: &[TypeRef], map: &ConflictMap) -> Vec<Stub> {
    let typed: Vec<Typed> = types
        .iter()
        .filter_map(|t| Some(Typed::new(t, reach::analyze(lif, t).ok()?)))
        .collect();
    let mut by_place: BTreeMap<String, (BTreeSet<String>, BTreeSet<String>)> = BTreeMap::new();
    for i in &typed {
        let t = i.t;
        let g = &i.a.graph;
        for u in &typed {
            let conflicts = blocking(g, map, &u.t.name, &t.name);
            for (place, _) in places(lif, &i.a) {
                let Some((way, edges)) = way_out(&i.a, t, place) else {
                    continue;
                };
                // a spur that can be driven both ways: a robot that stands on the place
                // leaves by the way it came in. A place that is only left or only entered
                // cannot take part in a swap.
                let Some(&first) = way.get(1) else {
                    continue;
                };
                let back = |f: &usize| i.a.usable[*f] && g.edges[*f].end == place;
                if !g.out_edges(first).iter().any(back) {
                    continue;
                }
                let nodes = way_conflicts(&conflicts, &way, &edges, place);
                let (node_ids, edge_ids) = by_place.entry(g.nodes[place].id.clone()).or_default();
                node_ids.insert(g.nodes[place].id.clone());
                node_ids.extend(
                    way.iter()
                        .chain(nodes.iter())
                        .map(|&n| g.nodes[n].id.clone()),
                );
                edge_ids.extend(edges.iter().map(|&e| g.edges[e].id.clone()));
            }
        }
    }
    by_place
        .into_iter()
        .map(|(place, (nodes, edges))| Stub {
            place,
            nodes: nodes.into_iter().collect(),
            edges: edges.into_iter().collect(),
        })
        .collect()
}

/// The spur of a dead-end `place`: the nodes from it up to the first junction (a node with
/// more than two neighbours) that are not that junction, and the edges that touch them,
/// both ways. `None` for an unknown place. botsim's traffic rules hold one for the robot
/// that is on it.
pub fn spur(graph: &Graph, place: &str) -> Option<(Vec<String>, Vec<String>)> {
    let neighbours = |n: NodeIdx| -> BTreeSet<NodeIdx> {
        graph
            .edges
            .iter()
            .filter_map(|e| match (e.start == n, e.end == n) {
                (true, _) => Some(e.end),
                (_, true) => Some(e.start),
                _ => None,
            })
            .collect()
    };
    let start = graph.nodes.iter().position(|n| n.id == place)?;
    let mut spur = vec![start];
    let mut next = 0;
    while let Some(&n) = spur.get(next) {
        next += 1;
        for m in neighbours(n) {
            if !spur.contains(&m) && neighbours(m).len() <= 2 {
                spur.push(m);
            }
        }
    }
    let nodes = spur.iter().map(|&n| graph.nodes[n].id.clone()).collect();
    let edges = graph
        .edges
        .iter()
        .filter(|e| spur.contains(&e.start) || spur.contains(&e.end))
        .map(|e| e.id.clone())
        .collect();
    Some((nodes, edges))
}

/// The nodes the traffic rules keep other robots off while a robot is on the spur of
/// `place`: the spur, and the junction nodes in front of it.
pub fn held_nodes(graph: &Graph, place: &str) -> HashSet<String> {
    let Some((nodes, edges)) = spur(graph, place) else {
        return HashSet::new();
    };
    let edges: HashSet<String> = edges.into_iter().collect();
    graph
        .edges
        .iter()
        .filter(|e| edges.contains(&e.id))
        .flat_map(|e| [e.start, e.end])
        .map(|n| graph.nodes[n].id.clone())
        .chain(nodes)
        .collect()
}
