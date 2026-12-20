//! The files a scenario names, read once: what the simulated world and the
//! controller are made from.

use std::path::{Path, PathBuf};

use botsim_link::zone_set::ZoneSet;
use botsim_model::graph::Graph;
use botsim_vda::zone_set_of_setup;
use vda5050::factsheet::Factsheet;
use vdma_lif::Lif;

use crate::{Scenario, ScenarioError, parse_json};

/// The site and the fleet of a scenario as its files describe them, from
/// [`Scenario::load_files`].
#[derive(Debug)]
pub struct SiteFiles {
    /// The folder the scenario's paths are relative to.
    pub base_dir: PathBuf,
    /// The layout.
    pub lif: Lif,
    /// The layout as a graph.
    pub graph: Graph,
    /// The factsheet of each `[[robot]]` group, in the groups' order.
    pub factsheets: Vec<Factsheet>,
    /// The zone sets, checked against the layout.
    pub zone_sets: Vec<ZoneSet>,
}

impl Scenario {
    /// Read the layout, the zone sets and the factsheets (paths relative to
    /// `base_dir`, normally the scenario file's folder).
    pub fn load_files(&self, base_dir: &Path) -> Result<SiteFiles, ScenarioError> {
        let lif_path = base_dir.join(&self.site.lif);
        let lif: Lif = parse_json(&lif_path)?;
        let graph = Graph::from_lif(&lif).map_err(|e| ScenarioError::Input {
            path: lif_path.clone(),
            message: e.to_string(),
        })?;
        let zone_sets = self.load_zone_sets(&graph, base_dir)?;
        let factsheets = self
            .robots
            .iter()
            .map(|g| parse_json(&base_dir.join(&g.factsheet)))
            .collect::<Result<_, _>>()?;
        Ok(SiteFiles {
            base_dir: base_dir.to_path_buf(),
            lif,
            graph,
            factsheets,
            zone_sets,
        })
    }

    /// The zone sets of `[site] zone_sets`, checked against the layout: at most one
    /// for each map, each with its own `zoneSetId`.
    fn load_zone_sets(
        &self,
        graph: &Graph,
        base_dir: &Path,
    ) -> Result<Vec<ZoneSet>, ScenarioError> {
        let mut sets: Vec<ZoneSet> = Vec::new();
        for (i, file) in self.site.zone_sets.iter().enumerate() {
            let path = base_dir.join(file);
            let wrong = |message: String| ScenarioError::Input {
                path: path.clone(),
                message,
            };
            let set = load_zone_set(&path)?;
            let set = zone_set_of_setup(graph, &set).map_err(|e| wrong(e.to_string()))?;
            let other = |j: usize| self.site.zone_sets[..i][j].display();
            if let Some(j) = sets.iter().position(|s| s.map == set.map) {
                return Err(wrong(format!(
                    "a zone set for the map {}, which {} has already: one set for each map",
                    graph.maps[set.map],
                    other(j)
                )));
            }
            if let Some(j) = sets.iter().position(|s| s.id == set.id) {
                return Err(wrong(format!(
                    "the zoneSetId {} is that of {} too",
                    set.id,
                    other(j)
                )));
            }
            sets.push(set);
        }
        Ok(sets)
    }
}

/// A zone set file: the `zoneSet` object, or a whole `zoneSet` message (the
/// header is ignored; it names one robot, the zones are for the whole run).
fn load_zone_set(path: &Path) -> Result<vda5050::zone_set::ZoneSet, ScenarioError> {
    let value: serde_json::Value = parse_json(path)?;
    let object = match value.get("zoneSet") {
        Some(inner) => inner.clone(),
        None => value,
    };
    serde_json::from_value(object).map_err(|e| ScenarioError::Input {
        path: path.to_path_buf(),
        message: e.to_string(),
    })
}
