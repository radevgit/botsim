//! Spots (D2): which pieces of two routes two robots must not use at the same time.
//!
//! Two passes conflict if they use the same node, the same edge, or a pair the
//! conflict map lists for the two robot types (edge–edge, node–edge or
//! node–node), or two pieces of one RELEASE zone ([`Spots::add_zone`]).

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::fmt;

use botsim_space::ConflictMap;
use vdma_lif::Lif;

/// A node or an edge of the layout, by its number: the nodes and the edges are
/// each numbered from 0 in layout order, as `botsim-model`'s `Graph` numbers them.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Piece {
    Node(usize),
    Edge(usize),
}

impl fmt::Display for Piece {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Piece::Node(n) => write!(f, "node {n}"),
            Piece::Edge(n) => write!(f, "edge {n}"),
        }
    }
}

/// Why the layout, the conflict map or a zone cannot be used.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SetupError {
    /// The layout has two nodes or two edges with the same id (`node <id>` or
    /// `edge <id>`).
    DuplicatePiece(String),
    /// The conflict map or a zone names a piece the layout does not have: `node
    /// <id>` or `edge <id>` from the map, the piece's number from a zone.
    UnknownPiece(String),
    /// The conflict map or a zone lists something for a type that is not in the
    /// map's type list: its name from the map, its number from a zone.
    UnknownType(String),
    /// A zone was added before.
    DuplicateZone {
        zone_set_id: String,
        zone_id: String,
    },
}

impl fmt::Display for SetupError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SetupError::DuplicatePiece(p) => write!(f, "the layout has {p} twice"),
            SetupError::UnknownPiece(p) => {
                write!(
                    f,
                    "the conflict map or a zone names {p}, which the layout does not have"
                )
            }
            SetupError::UnknownType(t) => {
                write!(f, "the conflict map or a zone names the unknown type {t}")
            }
            SetupError::DuplicateZone {
                zone_set_id,
                zone_id,
            } => write!(f, "zone {zone_id} of zone set {zone_set_id} is there twice"),
        }
    }
}

impl Error for SetupError {}

/// The lookup "route piece → conflicting pieces" for every pair of robot types.
///
/// A robot type is named by its number: its place in the conflict map's type list.
#[derive(Debug, Clone)]
pub struct Spots {
    /// How many types the conflict map lists.
    types: usize,
    /// How many nodes the layout has.
    nodes: usize,
    /// All nodes, then all edges, in layout order.
    pieces: Vec<Piece>,
    /// (type, piece, other type) → the pieces of the other type listed against it.
    listed: BTreeMap<(usize, usize, usize), BTreeSet<usize>>,
    /// (zone set id, zone id) → by type, the pieces inside the zone.
    zones: BTreeMap<(String, String), Inside>,
    /// The nodes inside a two-way single-lane stretch.
    stretches: BTreeSet<Piece>,
}

/// By robot type, the pieces on which a robot of that type is inside a zone.
type Inside = BTreeMap<usize, BTreeSet<Piece>>;

/// The names of the layout and the conflict map with their numbers, while the
/// spots are built.
#[derive(Default)]
struct Names<'a> {
    types: BTreeMap<&'a str, usize>,
    nodes: BTreeMap<&'a str, usize>,
    edges: BTreeMap<&'a str, usize>,
}

impl Names<'_> {
    fn type_number(&self, name: &str) -> Result<usize, SetupError> {
        self.types
            .get(name)
            .copied()
            .ok_or_else(|| SetupError::UnknownType(name.to_string()))
    }

    fn node(&self, id: &str) -> Result<Piece, SetupError> {
        self.nodes
            .get(id)
            .map(|&n| Piece::Node(n))
            .ok_or_else(|| SetupError::UnknownPiece(format!("node {id}")))
    }

    fn edge(&self, id: &str) -> Result<Piece, SetupError> {
        self.edges
            .get(id)
            .map(|&n| Piece::Edge(n))
            .ok_or_else(|| SetupError::UnknownPiece(format!("edge {id}")))
    }
}

impl Spots {
    pub fn new(lif: &Lif, map: &ConflictMap) -> Result<Spots, SetupError> {
        let mut names = Names::default();
        for (i, name) in map.types.iter().enumerate() {
            names.types.insert(name.as_str(), i);
        }
        let layouts = || lif.origins.iter().flat_map(|o| &o.layouts);
        for (i, n) in layouts().flat_map(|l| &l.nodes).enumerate() {
            if names.nodes.insert(n.node_id.as_str(), i).is_some() {
                return Err(SetupError::DuplicatePiece(format!("node {}", n.node_id)));
            }
        }
        for (i, e) in layouts().flat_map(|l| &l.edges).enumerate() {
            if names.edges.insert(e.edge_id.as_str(), i).is_some() {
                return Err(SetupError::DuplicatePiece(format!("edge {}", e.edge_id)));
            }
        }
        let nodes = names.nodes.len();
        let mut spots = Spots {
            types: map.types.len(),
            nodes,
            pieces: (0..nodes)
                .map(Piece::Node)
                .chain((0..names.edges.len()).map(Piece::Edge))
                .collect(),
            listed: BTreeMap::new(),
            zones: BTreeMap::new(),
            stretches: inside_stretches(lif, &names),
        };

        for pair in &map.pairs {
            let a = names.type_number(&pair.type_a)?;
            let b = names.type_number(&pair.type_b)?;
            for c in &pair.conflicts {
                let p = spots.setup_piece(&names.edge(&c.edge_a)?)?;
                let q = spots.setup_piece(&names.edge(&c.edge_b)?)?;
                spots.list(a, p, b, q);
            }
        }
        for pair in &map.node_pairs {
            let a = names.type_number(&pair.type_node)?;
            let b = names.type_number(&pair.type_edge)?;
            for c in &pair.conflicts {
                let p = spots.setup_piece(&names.node(&c.node)?)?;
                let q = spots.setup_piece(&names.edge(&c.edge)?)?;
                spots.list(a, p, b, q);
            }
        }
        for pair in &map.node_node_pairs {
            let a = names.type_number(&pair.type_a)?;
            let b = names.type_number(&pair.type_b)?;
            for c in &pair.conflicts {
                let p = spots.setup_piece(&names.node(&c.node_a)?)?;
                let q = spots.setup_piece(&names.node(&c.node_b)?)?;
                spots.list(a, p, b, q);
            }
        }
        Ok(spots)
    }

    /// One more spot: a RELEASE zone, given as the pieces on which a robot of each
    /// type is inside it. The caller works them out; list every such piece, also
    /// the nodes between listed edges. From now on any two robots on pieces of this
    /// zone conflict. The two ids are those zone requests name it by. A zone with
    /// an unknown number, or one added before, changes nothing.
    pub fn add_zone(
        &mut self,
        zone_set_id: &str,
        zone_id: &str,
        inside: &BTreeMap<usize, Vec<Piece>>,
    ) -> Result<(), SetupError> {
        let id = (zone_set_id.to_string(), zone_id.to_string());
        if self.zones.contains_key(&id) {
            return Err(SetupError::DuplicateZone {
                zone_set_id: id.0,
                zone_id: id.1,
            });
        }
        let mut found = Vec::new();
        for (&t, pieces) in inside {
            if t >= self.types {
                return Err(SetupError::UnknownType(t.to_string()));
            }
            for piece in pieces {
                found.push((t, self.setup_piece(piece)?));
            }
        }
        for &(a, p) in &found {
            for &(b, q) in &found {
                self.list(a, p, b, q);
            }
        }
        let inside = inside
            .iter()
            .map(|(&t, pieces)| (t, pieces.iter().cloned().collect()))
            .collect();
        self.zones.insert(id, inside);
        Ok(())
    }

    /// Is this a node inside a two-way single-lane stretch of the layout: one with
    /// exactly two neighbouring nodes, joined to each of them by edges both ways
    /// (for whichever robot types)? Two robots that enter such a stretch from its
    /// two ends cannot pass each other. A stretch that is a single edge has no node
    /// inside. `false` for an edge or an unknown node.
    pub fn inside_stretch(&self, piece: &Piece) -> bool {
        self.stretches.contains(piece)
    }

    /// For random cases, whose layouts have no stretch of their own: take these as
    /// the nodes inside stretches.
    #[cfg(test)]
    pub(crate) fn set_stretches(&mut self, nodes: BTreeSet<Piece>) {
        self.stretches = nodes;
    }

    /// The pieces inside a zone, by type; `None` for an unknown zone.
    pub(crate) fn zone(&self, zone_set_id: &str, zone_id: &str) -> Option<&Inside> {
        self.zones
            .get(&(zone_set_id.to_string(), zone_id.to_string()))
    }

    /// The pieces a robot of `other_type` must not use while a robot of `robot_type`
    /// uses `piece`: the same piece first, then the listed ones in layout order.
    /// `None` if a type or the piece is unknown.
    pub fn conflicting(
        &self,
        robot_type: usize,
        piece: &Piece,
        other_type: usize,
    ) -> Option<Vec<&Piece>> {
        let a = self.known_type(robot_type)?;
        let b = self.known_type(other_type)?;
        let p = self.piece_number(piece)?;
        let listed = self.listed.get(&(a, p, b)).into_iter().flatten();
        Some(
            std::iter::once(p)
                .chain(listed.copied())
                .filter_map(|q| self.pieces.get(q))
                .collect(),
        )
    }

    /// Must two robots of these types not use `piece_a` and `piece_b` at the same
    /// time? `None` if a type or a piece is unknown.
    pub fn conflict(
        &self,
        type_a: usize,
        piece_a: &Piece,
        type_b: usize,
        piece_b: &Piece,
    ) -> Option<bool> {
        let a = self.known_type(type_a)?;
        let b = self.known_type(type_b)?;
        let p = self.piece_number(piece_a)?;
        let q = self.piece_number(piece_b)?;
        Some(self.numbers_conflict(a, p, b, q))
    }

    /// How many types the conflict map lists.
    pub(crate) fn types(&self) -> usize {
        self.types
    }

    /// The node or edge of this number.
    pub(crate) fn piece(&self, number: usize) -> Option<&Piece> {
        self.pieces.get(number)
    }

    /// Does the conflict map list a type of this number?
    pub fn has_type(&self, robot_type: usize) -> bool {
        robot_type < self.types
    }

    /// Is this node or edge in the layout?
    pub fn has_piece(&self, piece: &Piece) -> bool {
        self.piece_number(piece).is_some()
    }

    /// The type number, if the conflict map lists it.
    pub(crate) fn known_type(&self, robot_type: usize) -> Option<usize> {
        self.has_type(robot_type).then_some(robot_type)
    }

    /// The number a node or edge has here: all nodes, then all edges.
    pub(crate) fn piece_number(&self, piece: &Piece) -> Option<usize> {
        match *piece {
            Piece::Node(n) => (n < self.nodes).then_some(n),
            Piece::Edge(n) => {
                let number = self.nodes.checked_add(n)?;
                (number < self.pieces.len()).then_some(number)
            }
        }
    }

    /// By their numbers: the pieces listed against piece `p` of type `a` for a
    /// robot of type `b`. The piece itself, which conflicts too, is not among them.
    pub(crate) fn listed_against(
        &self,
        a: usize,
        p: usize,
        b: usize,
    ) -> impl Iterator<Item = usize> {
        self.listed.get(&(a, p, b)).into_iter().flatten().copied()
    }

    /// By their numbers: do piece `p` of type `a` and piece `q` of type `b`
    /// conflict, being the same or listed against each other?
    pub(crate) fn numbers_conflict(&self, a: usize, p: usize, b: usize, q: usize) -> bool {
        p == q
            || self
                .listed
                .get(&(a, p, b))
                .is_some_and(|listed| listed.contains(&q))
    }

    fn setup_piece(&self, piece: &Piece) -> Result<usize, SetupError> {
        self.piece_number(piece)
            .ok_or_else(|| SetupError::UnknownPiece(piece.to_string()))
    }

    /// A robot of type `a` on `p` and one of type `b` on `q` conflict, both ways round.
    fn list(&mut self, a: usize, p: usize, b: usize, q: usize) {
        if p != q {
            self.listed.entry((a, p, b)).or_default().insert(q);
            self.listed.entry((b, q, a)).or_default().insert(p);
        }
    }
}

/// The nodes [`Spots::inside_stretch`] names.
fn inside_stretches(lif: &Lif, names: &Names) -> BTreeSet<Piece> {
    let layouts = lif.origins.iter().flat_map(|o| &o.layouts);
    let edges: BTreeSet<(&str, &str)> = layouts
        .flat_map(|l| &l.edges)
        .map(|e| (e.start_node_id.as_str(), e.end_node_id.as_str()))
        .collect();
    let mut beside: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for &(a, b) in &edges {
        if a != b {
            beside.entry(a).or_default().insert(b);
            beside.entry(b).or_default().insert(a);
        }
    }
    beside
        .into_iter()
        .filter(|(node, others)| {
            others.len() == 2
                && others.iter().all(|&other| {
                    edges.contains(&(*node, other)) && edges.contains(&(other, *node))
                })
        })
        .filter_map(|(node, _)| names.node(node).ok())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{
        LARGE, LARGE_NAME, SMALL, SMALL_NAME, edge, edge_pair, empty_map, lif, node,
    };
    use botsim_space::{NodeConflict, NodeNodeConflict, NodeNodeTypePair, NodeTypePair};

    /// Two edges without a common node: E1 from A to B, E2 from C to D.
    fn layout() -> Lif {
        lif(&["A", "B", "C", "D"], &[("E1", "A", "B"), ("E2", "C", "D")])
    }

    #[test]
    fn only_nodes_between_two_two_way_links_are_inside_a_stretch() {
        // a two-way line A - B - C - D, one way from D to E; F is a crossing of
        // two-way links to D, G and H
        let layout = lif(
            &["A", "B", "C", "D", "E", "F", "G", "H"],
            &[
                ("AB", "A", "B"),
                ("BA", "B", "A"),
                ("BC", "B", "C"),
                ("CB", "C", "B"),
                ("CD", "C", "D"),
                ("DC", "D", "C"),
                ("DE", "D", "E"),
                ("DF", "D", "F"),
                ("FD", "F", "D"),
                ("FG", "F", "G"),
                ("GF", "G", "F"),
                ("FH", "F", "H"),
                ("HF", "H", "F"),
                // G has two neighbours, one of them one way only
                ("GE", "G", "E"),
            ],
        );
        let spots = Spots::new(&layout, &empty_map()).expect("setup");
        let inside: Vec<&str> = ["A", "B", "C", "D", "E", "F", "G", "H"]
            .into_iter()
            .filter(|id| spots.inside_stretch(&node(id)))
            .collect();
        assert_eq!(inside, ["B", "C"]);
        assert!(!spots.inside_stretch(&edge("BC")));
        assert!(!spots.inside_stretch(&node("Z")));
    }

    #[test]
    fn same_piece_always_conflicts() {
        let spots = Spots::new(&layout(), &empty_map()).expect("setup");
        for a in [SMALL, LARGE] {
            for b in [SMALL, LARGE] {
                for p in [node("A"), edge("E1")] {
                    assert_eq!(spots.conflict(a, &p, b, &p), Some(true));
                    assert_eq!(spots.conflicting(a, &p, b), Some(vec![&p]));
                }
                assert_eq!(spots.conflict(a, &edge("E1"), b, &edge("E2")), Some(false));
            }
        }
    }

    #[test]
    fn edge_pair_counts_only_for_its_types_in_both_directions() {
        let mut map = empty_map();
        map.pairs.push(edge_pair(SMALL, "E1", LARGE, "E2"));
        let spots = Spots::new(&layout(), &map).expect("setup");
        let (e1, e2) = (edge("E1"), edge("E2"));
        assert_eq!(spots.conflict(SMALL, &e1, LARGE, &e2), Some(true));
        assert_eq!(spots.conflict(LARGE, &e2, SMALL, &e1), Some(true));
        // the other way round: the large robot on E1, the small one on E2
        assert_eq!(spots.conflict(LARGE, &e1, SMALL, &e2), Some(false));
        assert_eq!(spots.conflict(SMALL, &e1, SMALL, &e2), Some(false));
        assert_eq!(spots.conflicting(SMALL, &e1, LARGE), Some(vec![&e1, &e2]));
        assert_eq!(spots.conflicting(LARGE, &e2, SMALL), Some(vec![&e2, &e1]));
    }

    #[test]
    fn pair_of_one_type_counts_both_ways_round() {
        // the map lists a type with itself only once per edge pair
        let mut map = empty_map();
        map.pairs.push(edge_pair(LARGE, "E1", LARGE, "E2"));
        let spots = Spots::new(&layout(), &map).expect("setup");
        let (e1, e2) = (edge("E1"), edge("E2"));
        assert_eq!(spots.conflict(LARGE, &e1, LARGE, &e2), Some(true));
        assert_eq!(spots.conflict(LARGE, &e2, LARGE, &e1), Some(true));
    }

    #[test]
    fn node_pair_is_standing_robot_against_driving_robot() {
        let mut map = empty_map();
        map.node_pairs.push(NodeTypePair {
            type_node: LARGE_NAME.into(),
            type_edge: SMALL_NAME.into(),
            conflicts: vec![NodeConflict {
                node: "C".into(),
                edge: "E1".into(),
                junction_nodes: None,
                depth: 0.2,
                distance: 0.0,
            }],
        });
        let spots = Spots::new(&layout(), &map).expect("setup");
        let (c, e1) = (node("C"), edge("E1"));
        assert_eq!(spots.conflict(LARGE, &c, SMALL, &e1), Some(true));
        assert_eq!(spots.conflict(SMALL, &e1, LARGE, &c), Some(true));
        assert_eq!(spots.conflict(SMALL, &c, LARGE, &e1), Some(false));
    }

    #[test]
    fn node_node_pair_counts_for_its_types_in_both_directions() {
        let mut map = empty_map();
        map.node_node_pairs.push(NodeNodeTypePair {
            type_a: SMALL_NAME.into(),
            type_b: LARGE_NAME.into(),
            conflicts: vec![NodeNodeConflict {
                node_a: "A".into(),
                node_b: "C".into(),
                depth: 0.2,
                distance: 0.0,
            }],
        });
        let spots = Spots::new(&layout(), &map).expect("setup");
        let (a, c) = (node("A"), node("C"));
        assert_eq!(spots.conflict(SMALL, &a, LARGE, &c), Some(true));
        assert_eq!(spots.conflict(LARGE, &c, SMALL, &a), Some(true));
        // the other way round: the large robot on A, the small one on C
        assert_eq!(spots.conflict(LARGE, &a, SMALL, &c), Some(false));
        assert_eq!(spots.conflict(SMALL, &a, SMALL, &c), Some(false));
        assert_eq!(spots.conflicting(SMALL, &a, LARGE), Some(vec![&a, &c]));
    }

    fn inside(types: &[(usize, &[Piece])]) -> BTreeMap<usize, Vec<Piece>> {
        types
            .iter()
            .map(|&(t, pieces)| (t, pieces.to_vec()))
            .collect()
    }

    #[test]
    fn pieces_of_one_zone_conflict() {
        let mut spots = Spots::new(&layout(), &empty_map()).expect("setup");
        let (a, e1, e2) = (node("A"), edge("E1"), edge("E2"));
        // a small robot is inside on A and E1, a large one on E2
        let zone = inside(&[
            (SMALL, &[a.clone(), e1.clone()]),
            (LARGE, std::slice::from_ref(&e2)),
        ]);
        assert_eq!(spots.add_zone("S", "Z", &zone), Ok(()));
        // the same ids once only; the same zone id in another set is another zone
        assert_eq!(
            spots.add_zone("S", "Z", &inside(&[(SMALL, std::slice::from_ref(&e2))])),
            Err(SetupError::DuplicateZone {
                zone_set_id: "S".into(),
                zone_id: "Z".into(),
            })
        );
        assert_eq!(spots.add_zone("T", "Z", &inside(&[])), Ok(()));
        assert_eq!(spots.conflict(SMALL, &e1, LARGE, &e2), Some(true));
        assert_eq!(spots.conflict(LARGE, &e2, SMALL, &a), Some(true));
        // two small robots, in both directions
        assert_eq!(spots.conflict(SMALL, &a, SMALL, &e1), Some(true));
        assert_eq!(spots.conflict(SMALL, &e1, SMALL, &a), Some(true));
        // the large robot on E1 is not inside
        assert_eq!(spots.conflict(LARGE, &e1, SMALL, &a), Some(false));
        assert_eq!(spots.conflict(SMALL, &e1, SMALL, &e2), Some(false));
    }

    #[test]
    fn a_zone_with_an_unknown_name_changes_nothing() {
        let mut spots = Spots::new(&layout(), &empty_map()).expect("setup");
        let (a, e1) = (node("A"), edge("E1"));
        let piece = inside(&[(SMALL, &[a.clone(), e1.clone(), edge("E9")])]);
        assert_eq!(
            spots.add_zone("S", "Z", &piece),
            Err(SetupError::UnknownPiece(edge("E9").to_string()))
        );
        let known: &[Piece] = &[a.clone(), e1.clone()];
        let other = inside(&[(SMALL, known), (2, known)]);
        assert_eq!(
            spots.add_zone("S", "Z", &other),
            Err(SetupError::UnknownType("2".into()))
        );
        assert_eq!(spots.conflict(SMALL, &a, SMALL, &e1), Some(false));
    }

    #[test]
    fn unknown_names_are_reported() {
        let mut map = empty_map();
        map.pairs.push(edge_pair(SMALL, "E1", LARGE, "E9"));
        assert_eq!(
            Spots::new(&layout(), &map).err(),
            Some(SetupError::UnknownPiece("edge E9".into()))
        );
        let mut map = empty_map();
        map.pairs.push(edge_pair(SMALL, "E1", 2, "E2"));
        assert_eq!(
            Spots::new(&layout(), &map).err(),
            Some(SetupError::UnknownType("ACME/Other".into()))
        );
        let spots = Spots::new(&layout(), &empty_map()).expect("setup");
        assert_eq!(spots.conflict(SMALL, &node("Z"), SMALL, &node("A")), None);
        assert_eq!(spots.conflicting(2, &node("A"), SMALL), None);
    }

    #[test]
    fn duplicate_id_is_reported() {
        let mut lif = layout();
        let twice = lif.origins[0].layouts[0].nodes[0].clone();
        lif.origins[0].layouts[0].nodes.push(twice);
        assert_eq!(
            Spots::new(&lif, &empty_map()).err(),
            Some(SetupError::DuplicatePiece("node A".into()))
        );
    }
}
