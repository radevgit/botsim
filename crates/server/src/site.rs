//! What the controller keeps of the site and of the robot types: made once from
//! the setup, never changed. What robots of one type share is kept once.

use std::collections::HashMap;
use std::sync::Arc;

use botsim_dispatcher::KeepClear;
use botsim_link::ids::ZoneSetId;
use botsim_link::state::State;
use botsim_model::area::{Area, waiting_places};
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx};
use botsim_router::types::TypeRouting;

use crate::controller::NODE_TOLERANCE;
use crate::cycle::{Config, SiteZones};
use crate::node_grid::NodeGrid;

/// The names of a robot type.
#[derive(Debug)]
pub(crate) struct TypeName {
    pub manufacturer: String,
    pub series: String,
}

/// The site and the robot types.
#[derive(Debug)]
pub(crate) struct Site {
    pub graph: Graph,
    /// Which node a position is on (S52).
    pub node_grid: NodeGrid,
    /// By type number: what the type may drive and the edges into each node for it
    /// (S52, S55). The types are numbered in the order their first robot has in the
    /// fleet.
    pub types: Vec<TypeRouting>,
    /// By type number.
    pub type_names: Vec<TypeName>,
    /// Every lift ride with the waiting node of its entrance, for the dispatcher's
    /// routes (the lift desk's table, shared).
    pub rides: Arc<HashMap<EdgeIdx, Option<NodeIdx>>>,
    /// The zone sets of the site for maps of the layout, which the controller
    /// sends to every robot and enables (S62). A robot is ready for tasks only
    /// with all of them enabled.
    pub zones: Vec<SiteZones>,
    /// The keep-clear areas (W1) for the dispatcher; `None` if the run has none.
    pub keep_clear: Option<KeepClear>,
}

/// The keep-clear areas of `areas` (W1): which area each node is in, and the waiting
/// places of each. `None` if no area is kept clear.
fn keep_clear_of(graph: &Graph, areas: &[Area]) -> Option<KeepClear> {
    if !areas.iter().any(|a| a.keep_clear) {
        return None;
    }
    let places = waiting_places(graph, areas);
    let mut area_of = vec![None; graph.nodes.len()];
    let mut waiting = Vec::new();
    for (area, place) in areas.iter().zip(places) {
        if !area.keep_clear {
            continue;
        }
        let index = waiting.len();
        let nodes = graph.nodes.len();
        for &node in area.nodes.iter().filter(|&&node| node < nodes) {
            area_of[node] = Some(index);
        }
        waiting.push(place);
    }
    Some(KeepClear { area_of, waiting })
}

impl Site {
    /// The site of `config`, and the type number of each of its robots.
    pub(crate) fn new(
        config: &Config,
        rides: Arc<HashMap<EdgeIdx, Option<NodeIdx>>>,
    ) -> (Site, Vec<usize>) {
        // the robot types (manufacturer, series) in the order they first appear
        let graph = &config.graph;
        let mut type_names: Vec<TypeName> = Vec::new();
        let mut kinds = Vec::new();
        let type_of = config
            .robots
            .iter()
            .map(|robot| {
                let same = |t: &TypeName| {
                    t.manufacturer == robot.id.manufacturer && t.series == robot.series
                };
                type_names.iter().position(same).unwrap_or_else(|| {
                    type_names.push(TypeName {
                        manufacturer: robot.id.manufacturer.clone(),
                        series: robot.series.clone(),
                    });
                    kinds.push(robot.kinematics);
                    type_names.len() - 1
                })
            })
            .collect();
        let types = type_names
            .iter()
            .zip(&kinds)
            .map(|(t, &kinematics)| {
                let robot_type = graph.type_idx(&t.manufacturer, &t.series);
                TypeRouting::new(graph, kinematics, robot_type, &config.areas)
            })
            .collect();
        let site = Site {
            graph: graph.clone(),
            node_grid: NodeGrid::new(graph),
            types,
            type_names,
            rides,
            zones: config
                .zones
                .iter()
                .filter(|z| z.set.map < config.graph.maps.len())
                .cloned()
                .collect(),
            keep_clear: keep_clear_of(graph, &config.areas),
        };
        (site, type_of)
    }

    /// The layout node a robot stands on, from its reported position.
    pub(crate) fn node_of(&self, state: &State) -> Option<NodeIdx> {
        let p = state.position.as_ref()?;
        self.node_grid.node_near(p.map, p.x, p.y, NODE_TOLERANCE)
    }

    /// Whether the robot's copy of the zone set `id` is enabled, `None` if it has
    /// none (S62).
    pub(crate) fn zone_set_enabled(state: &State, id: &ZoneSetId) -> Option<bool> {
        state
            .zone_sets
            .iter()
            .find(|z| z.id == *id)
            .map(|z| z.enabled)
    }

    /// Is the robot ready for jobs as far as zones go: it reports every zone set
    /// of the site as enabled? A robot without its zones would drive into RELEASE
    /// zones without asking.
    pub(crate) fn zones_ready(&self, state: &State) -> bool {
        self.zones
            .iter()
            .all(|z| z.send && Site::zone_set_enabled(state, &z.set.id) == Some(true))
    }
}
