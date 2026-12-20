//! Where robots wait, and for how long.

use std::collections::{BTreeMap, BTreeSet};

use botsim_record::{LayoutLine, SnapshotLine, StatusRecord};

use crate::{Report, Table};

/// One row per node, the longest waited first: the seconds that robots waited with
/// it as their last node, and how many robots did. Waiting is for a release, a zone
/// or a lift, or before something ahead (`Obstructed`); a random stop or a breakdown
/// is not counted.
#[derive(Debug, Default)]
pub struct WaitPlaces {
    nodes: BTreeMap<usize, (f64, BTreeSet<String>)>,
}

impl Report for WaitPlaces {
    fn snapshot(&mut self, _: &LayoutLine, snapshot: &SnapshotLine, seconds: f64) {
        for robot in &snapshot.robots {
            let waits = matches!(
                robot.status,
                StatusRecord::WaitingForRelease
                    | StatusRecord::WaitingForZone
                    | StatusRecord::WaitingForLift
                    | StatusRecord::Obstructed
            );
            let Some(node) = robot.last_node.filter(|_| waits && seconds > 0.0) else {
                continue;
            };
            let place = self.nodes.entry(node).or_default();
            place.0 += seconds;
            if !place.1.contains(&robot.id) {
                place.1.insert(robot.id.clone());
            }
        }
    }

    fn finish(&mut self, layout: &LayoutLine) -> Table {
        let mut places: Vec<_> = self.nodes.iter().collect();
        places.sort_by(|a, b| b.1.0.total_cmp(&a.1.0).then(a.0.cmp(b.0)));
        let rows = places
            .into_iter()
            .filter_map(|(&node, (seconds, robots))| {
                // A node the layout does not have (a bad file) gives no row.
                let node = layout.nodes.get(node)?;
                let map = layout.maps.get(node.map)?;
                Some(vec![
                    node.id.clone(),
                    map.clone(),
                    format!("{:.2}", node.x),
                    format!("{:.2}", node.y),
                    format!("{seconds:.1}"),
                    robots.len().to_string(),
                ])
            })
            .collect();
        Table {
            title: "Waiting, per node".to_string(),
            columns: ["node", "map", "x", "y", "seconds", "robots"]
                .map(String::from)
                .to_vec(),
            rows,
        }
    }
}
