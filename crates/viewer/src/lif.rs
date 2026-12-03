//! The stations of the layout, read from the LIF file that sits next to a recording. The
//! recording itself holds no stations; the viewer only reads this file and changes nothing.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use serde_json::Value;

/// The station of each node in a LIF text: node id to `"<stationType>, <stationName>"`
/// (or just the type if the station has no name). A node in two stations keeps the first
/// one. `Err` if the text is not JSON.
pub fn station_kinds(text: &str) -> Result<HashMap<String, String>, String> {
    let value: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    let mut kinds = HashMap::new();
    let layouts = value
        .get("origins")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .flat_map(|origin| {
            origin
                .get("layouts")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
        });
    for layout in layouts {
        let stations = layout
            .get("stations")
            .and_then(Value::as_array)
            .into_iter()
            .flatten();
        for station in stations {
            let kind = station
                .get("stationType")
                .and_then(Value::as_str)
                .unwrap_or("station");
            let name = station
                .get("stationName")
                .and_then(Value::as_str)
                .unwrap_or("");
            let label = if name.is_empty() {
                kind.to_string()
            } else {
                format!("{kind}, {name}")
            };
            let nodes = station
                .get("interactionNodeIds")
                .and_then(Value::as_array)
                .into_iter()
                .flatten();
            for node in nodes.filter_map(Value::as_str) {
                kinds
                    .entry(node.to_string())
                    .or_insert_with(|| label.clone());
            }
        }
    }
    Ok(kinds)
}

/// The stations of the LIF file next to `recording`: the first file of its folder (by
/// name) whose name ends in `.lif.json`. The second value is a note if such a file could
/// not be read; without a file, or with one that is not usable, there are no stations.
pub fn read_station_kinds(recording: &Path) -> (HashMap<String, String>, Option<String>) {
    let folder = match recording.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let Ok(entries) = std::fs::read_dir(folder) else {
        return (HashMap::new(), None);
    };
    let mut files: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.ends_with(".lif.json"))
        })
        .collect();
    files.sort();
    let Some(file) = files.first() else {
        return (HashMap::new(), None);
    };
    match std::fs::read_to_string(file)
        .map_err(|e| e.to_string())
        .and_then(|text| station_kinds(&text))
    {
        Ok(kinds) => (kinds, None),
        Err(e) => (HashMap::new(), Some(format!("{}: {e}", file.display()))),
    }
}
