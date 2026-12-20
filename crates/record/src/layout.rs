//! Line 1 of a recording: the layout.

use botsim_model::area::Area;
use botsim_model::graph::{Graph, TypeIdx};
use serde::{Deserialize, Serialize};

use crate::{FORMAT_VERSION, GeometryError, GeometryFile, StaticShape};

/// Line 1: maps, nodes, edges (with their curves), the robots' types, the static
/// geometry (walls etc.) and the areas of the scenario (Z1).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename = "layout")]
pub struct LayoutLine {
    pub version: u32,
    /// Map ids (VDA 5050 `mapId`); a map is referred to by its position.
    pub maps: Vec<String>,
    pub nodes: Vec<NodeRecord>,
    pub edges: Vec<EdgeRecord>,
    /// Static geometry (walls, racks, ...), drawn under the track graph in
    /// this order; empty if there is none.
    #[serde(default)]
    pub geometry: Vec<StaticShape>,
    /// The type of each robot, to pick the curve a robot follows on an edge
    /// ([`EdgeRecord::paths`]); empty if not recorded.
    #[serde(default)]
    pub robots: Vec<LayoutRobot>,
    /// The areas of the scenario (Z1), for a viewer to draw: the name, whether the area is
    /// kept clear and its factor, and its nodes with their positions. Empty if none is
    /// recorded; a recording made before the field has none, so it shows no zones.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub areas: Vec<AreaRecord>,
    /// The time of tick 0 as milliseconds since the Unix epoch (the scenario's
    /// `start_time`), for a viewer to show the time of day; `None` for a recording made
    /// before the field, whose clock counts from zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_unix_ms: Option<i64>,
}

/// Seconds in a day.
const DAY_SECONDS: f64 = 86_400.0;

/// An area of the scenario (Z1, see `botsim_model::area::Area`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AreaRecord {
    /// The name of the `[[area]]` section.
    pub name: String,
    /// Kept clear (W1): an idle robot is sent away from the area.
    pub keep_clear: bool,
    /// The factor of the cost of the edges that start or end in the area (A1); 1.0 for no
    /// change.
    pub factor: f64,
    /// The nodes of the area, with their ids and positions (the nodes inside the polygons).
    pub nodes: Vec<AreaNodeRecord>,
    /// The polygons of the area's shape (A12); empty for a recording made before areas were
    /// polygons, whose areas are drawn from their nodes.
    #[serde(default)]
    pub polygons: Vec<AreaPolygonRecord>,
}

/// A polygon of an area: its map (an index into [`LayoutLine::maps`]) and its corners in
/// metres.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AreaPolygonRecord {
    pub map: usize,
    pub corners: Vec<[f64; 2]>,
}

/// A node of an area: its id, its map (an index into [`LayoutLine::maps`]) and position.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AreaNodeRecord {
    pub id: String,
    pub map: usize,
    pub x: f64,
    pub y: f64,
}

impl AreaRecord {
    /// The record of `area` (named `name`) in `graph`. An error, and no record, if a node of
    /// the area is not in the graph.
    pub fn new(name: &str, area: &Area, graph: &Graph) -> Result<AreaRecord, String> {
        let nodes =
            area.nodes
                .iter()
                .map(|&index| {
                    let node = graph.nodes.get(index).ok_or_else(|| {
                        format!("area '{name}': node {index} is not in the layout")
                    })?;
                    Ok(AreaNodeRecord {
                        id: node.id.clone(),
                        map: node.map,
                        x: node.x,
                        y: node.y,
                    })
                })
                .collect::<Result<Vec<_>, String>>()?;
        let polygons = area
            .polygons
            .iter()
            .map(|p| AreaPolygonRecord {
                map: p.map,
                corners: p.corners.iter().map(|&(x, y)| [x, y]).collect(),
            })
            .collect();
        Ok(AreaRecord {
            name: name.to_string(),
            keep_clear: area.keep_clear,
            factor: area.factor,
            nodes,
            polygons,
        })
    }
}

/// A robot and its type.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LayoutRobot {
    /// `"manufacturer/serialNumber"`, as in [`crate::RobotRecord::id`].
    pub id: String,
    /// `"manufacturer/seriesName"`, as in [`EdgePath::types`].
    #[serde(rename = "type")]
    pub robot_type: String,
}

/// The curve that robots of some types follow on an edge.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgePath {
    /// The robot types, each `"manufacturer/seriesName"`.
    pub types: Vec<String>,
    /// Points `[x, y]` (metres, in the map of the edge's nodes) from the start
    /// node to the end node, joined by straight pieces. Two points: a straight
    /// line.
    pub points: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeRecord {
    pub id: String,
    /// Index into [`LayoutLine::maps`].
    pub map: usize,
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeRecord {
    pub id: String,
    /// Index into [`LayoutLine::nodes`].
    pub start: usize,
    pub end: usize,
    pub length: f64,
    pub map_transition: bool,
    /// The curves of the edge, one per group of robot types that follow the same
    /// one. Empty: every type drives the straight line from the start node to the
    /// end node. If some type has a curve, all types of the edge are listed (those
    /// without a curve with their straight line).
    #[serde(default)]
    pub paths: Vec<EdgePath>,
    /// The corridors of the edge, one per group of robot types that the layout
    /// gives one; empty if none does.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub corridors: Vec<EdgeCorridor>,
}

/// The corridor of an edge for some robot types (LIF `corridor`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeCorridor {
    /// The robot types, each `"manufacturer/seriesName"`.
    pub types: Vec<String>,
    /// Width in metres to the left of the edge, seen from its start node.
    pub left: f64,
    /// Width in metres to the right of the edge.
    pub right: f64,
}

/// The corridors of one edge, as the recording keeps them.
fn edge_corridors(graph: &Graph, index: usize) -> Vec<EdgeCorridor> {
    let edge = &graph.edges[index];
    if edge.map_transition {
        return Vec::new();
    }
    edge.types
        .iter()
        .filter_map(|props| {
            let corridor = props.corridor?;
            Some(EdgeCorridor {
                types: type_names(graph, &props.robot_types),
                left: corridor.left,
                right: corridor.right,
            })
        })
        .collect()
}

/// The robot types as the recording names them: `manufacturer/seriesName`.
fn type_names(graph: &Graph, types: &[TypeIdx]) -> Vec<String> {
    types
        .iter()
        .filter_map(|&t| graph.type_key(t))
        .map(|(m, s)| format!("{m}/{s}"))
        .collect()
}

/// Points of a curve at most this far apart (metres).
const SAMPLE_STEP: f64 = 0.2;

/// The curves of one edge, as the recording keeps them.
fn edge_paths(graph: &Graph, index: usize) -> Vec<EdgePath> {
    let edge = &graph.edges[index];
    if edge.map_transition || edge.types.iter().all(|t| t.trajectory.is_none()) {
        return Vec::new();
    }
    edge.types
        .iter()
        .filter_map(|props| {
            let path = graph.edge_path(index, *props.robot_types.first()?);
            // a straight line needs its two ends only
            let steps = if path.is_straight() {
                1
            } else {
                (path.length() / SAMPLE_STEP).ceil().max(1.0) as usize
            };
            let points = (0..=steps)
                .map(|i| {
                    let (x, y) = path.point_at(path.length() * i as f64 / steps as f64);
                    [x, y]
                })
                .collect();
            let types = type_names(graph, &props.robot_types);
            Some(EdgePath { types, points })
        })
        .collect()
}

impl LayoutLine {
    /// The layout line for a graph (current format version).
    pub fn from_graph(graph: &Graph) -> LayoutLine {
        LayoutLine {
            version: FORMAT_VERSION,
            maps: graph.maps.clone(),
            nodes: graph
                .nodes
                .iter()
                .map(|n| NodeRecord {
                    id: n.id.clone(),
                    map: n.map,
                    x: n.x,
                    y: n.y,
                })
                .collect(),
            edges: graph
                .edges
                .iter()
                .enumerate()
                .map(|(i, e)| EdgeRecord {
                    id: e.id.clone(),
                    start: e.start,
                    end: e.end,
                    length: e.length,
                    map_transition: e.map_transition,
                    paths: edge_paths(graph, i),
                    corridors: edge_corridors(graph, i),
                })
                .collect(),
            geometry: Vec::new(),
            robots: Vec::new(),
            areas: Vec::new(),
            start_unix_ms: None,
        }
    }

    /// The same line with the time of tick 0.
    pub fn with_start(mut self, start_unix_ms: i64) -> LayoutLine {
        self.start_unix_ms = Some(start_unix_ms);
        self
    }

    /// The seconds since midnight (UTC) at which the run started, if the line says.
    fn start_of_day(&self) -> Option<f64> {
        self.start_unix_ms
            .map(|ms| ms.rem_euclid(86_400_000) as f64 / 1000.0)
    }

    /// What a clock shows `seconds` after the start of the run: the time of day (UTC, in
    /// seconds since midnight, starting again each midnight) if the line says when the run
    /// started, else `seconds`. A negative or non-finite time is returned as it is.
    pub fn clock_seconds(&self, seconds: f64) -> f64 {
        match self.start_of_day() {
            Some(start) if seconds.is_finite() && seconds >= 0.0 => {
                (start + seconds).rem_euclid(DAY_SECONDS)
            }
            _ => seconds,
        }
    }

    /// The seconds after the start of the run at which the clock first shows `clock`
    /// (the other way round from [`LayoutLine::clock_seconds`], within the first day).
    pub fn run_seconds(&self, clock: f64) -> f64 {
        match self.start_of_day() {
            Some(start) => (clock - start).rem_euclid(DAY_SECONDS),
            None => clock,
        }
    }

    /// The same line with the types of the robots.
    pub fn with_robots(mut self, robots: Vec<LayoutRobot>) -> LayoutLine {
        self.robots = robots;
        self
    }

    /// The same line with the areas of the scenario (Z1).
    pub fn with_areas(mut self, areas: Vec<AreaRecord>) -> LayoutLine {
        self.areas = areas;
        self
    }

    /// The same line with the static geometry of a file; fails if a shape is on
    /// a map that the layout does not have.
    pub fn with_geometry(mut self, file: &GeometryFile) -> Result<LayoutLine, GeometryError> {
        self.geometry = file.resolve(&self.maps)?;
        Ok(self)
    }
}
