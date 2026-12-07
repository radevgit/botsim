//! The areas of the scenario (A12): each polygon of an area is a valid zone shape (the same
//! checks as a VDA 5050 zone), and the nodes inside the polygons are counted per area. An
//! area with no node inside is a warning: its shape does not reach the layout.

use std::collections::HashSet;

use botsim_model::zones::{check_zone, contains_point};

use crate::finding::{Finding, Level};
use crate::input::Inputs;

const CHECK: &str = "areas";

/// The findings of the areas of the scenario.
pub fn check(inputs: &Inputs) -> Vec<Finding> {
    let mut out = Vec::new();
    // the layout's nodes: map id, position
    let nodes: Vec<(&str, f64, f64)> = inputs
        .lif
        .origins
        .iter()
        .flat_map(|o| &o.layouts)
        .flat_map(|l| &l.nodes)
        .map(|n| (n.map_id.as_str(), n.node_position.x, n.node_position.y))
        .collect();
    let maps: HashSet<&str> = nodes.iter().map(|n| n.0).collect();
    for spec in &inputs.scenario.areas {
        if spec.nodes.is_some() {
            out.push(Finding::new(
                Level::Error,
                CHECK,
                format!(
                    "area '{}': areas are polygons now: the 'nodes' key is gone; give \
                     'polygons = [[[x, y], ...], ...]' in metres instead",
                    spec.name
                ),
            ));
            continue;
        }
        if spec.polygons.is_empty() {
            out.push(Finding::new(
                Level::Error,
                CHECK,
                format!("area '{}': it has no polygons", spec.name),
            ));
            continue;
        }
        // the map the polygons are on: its id in the layout
        let map: Option<&str> = match &spec.map {
            Some(name) => Some(name.as_str()),
            None if maps.len() == 1 => maps.iter().next().copied(),
            None => None,
        };
        let Some(map) = map else {
            out.push(Finding::new(
                Level::Error,
                CHECK,
                format!(
                    "area '{}': the layout has {} maps: give 'map' to say which one",
                    spec.name,
                    maps.len()
                ),
            ));
            continue;
        };
        let mut shapes: Vec<Vec<(f64, f64)>> = Vec::new();
        let mut valid = true;
        for (k, poly) in spec.polygons.iter().enumerate() {
            let corners: Vec<(f64, f64)> = poly.iter().map(|p| (p[0], p[1])).collect();
            let id = format!("{} polygon {}", spec.name, k + 1);
            if let Err(e) = check_zone(&id, &corners, None) {
                valid = false;
                out.push(Finding::new(
                    Level::Error,
                    CHECK,
                    format!("area '{}' polygon {}: {e}", spec.name, k + 1),
                ));
            }
            shapes.push(corners);
        }
        if !valid {
            continue;
        }
        let inside = nodes
            .iter()
            .filter(|(m, x, y)| *m == map && shapes.iter().any(|c| contains_point(c, *x, *y)))
            .count();
        if inside == 0 {
            out.push(Finding::new(
                Level::Warning,
                CHECK,
                format!(
                    "area '{}': no node of the layout is inside its polygons",
                    spec.name
                ),
            ));
        } else {
            out.push(Finding::new(
                Level::Info,
                CHECK,
                format!("area '{}': {inside} nodes inside its polygons", spec.name),
            ));
        }
    }
    out
}
