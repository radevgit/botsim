//! A zone set as a simulated robot keeps it: of each zone what the robot uses,
//! its id, its polygon and whether it must be released to enter.
//!
//! It is made from the zone set of a `zoneSet` message
//! ([`RobotZones::from_message`]), checked there as the zone set of a site's
//! configuration is ([`botsim_model::zones`]), or from that checked configuration
//! itself ([`RobotZones::from_setup`]).

use botsim_link::ids::{ZoneId, ZoneSetId};
use botsim_link::zone_set::ZoneSet;
use botsim_model::graph::{Graph, MapIdx};
use botsim_model::zones::{AreaKind, ZoneError, contains_point, enters, enters_path};

#[derive(Debug, Clone, PartialEq)]
pub struct RobotZones {
    pub id: ZoneSetId,
    pub map: MapIdx,
    pub zones: Vec<RobotZone>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RobotZone {
    pub id: ZoneId,
    /// The corners of the polygon, `(x, y)` in metres on the map.
    pub corners: Vec<(f64, f64)>,
    pub kind: AreaKind,
}

impl RobotZones {
    /// The zone set of a site's configuration, which has been checked.
    pub fn from_setup(set: &ZoneSet) -> RobotZones {
        RobotZones {
            id: set.id.clone(),
            map: set.map,
            zones: set
                .zones
                .iter()
                .map(|z| RobotZone {
                    id: z.id.clone(),
                    corners: z.vertices.clone(),
                    kind: z.kind.area_kind(),
                })
                .collect(),
        }
    }

    /// The zone set `set` of a message, checked against the layout.
    pub fn from_message(graph: &Graph, set: &ZoneSet) -> Result<RobotZones, ZoneError> {
        set.check(graph)?;
        Ok(RobotZones::from_setup(set))
    }

    /// Indices of the zones that contain the point (in this zone set's map).
    pub fn at(&self, x: f64, y: f64) -> Vec<usize> {
        (0..self.zones.len())
            .filter(|&i| contains_point(&self.zones[i].corners, x, y))
            .collect()
    }

    /// The `RELEASE` zones that a straight move from `a` to `b` **enters**: it
    /// starts outside the zone and reaches its inside or border.
    pub fn release_zones_entered(&self, a: (f64, f64), b: (f64, f64)) -> Vec<usize> {
        (0..self.zones.len())
            .filter(|&i| matches!(self.zones[i].kind, AreaKind::Release { .. }))
            .filter(|&i| enters(&self.zones[i].corners, a, b))
            .collect()
    }

    /// The `RELEASE` zones that a path **enters**, given by its corner points in
    /// order (the path the robot drives on an edge): see [`enters_path`]. For a
    /// straight edge the same as [`RobotZones::release_zones_entered`].
    pub fn release_zones_entered_path(&self, points: &[(f64, f64)]) -> Vec<usize> {
        (0..self.zones.len())
            .filter(|&i| matches!(self.zones[i].kind, AreaKind::Release { .. }))
            .filter(|&i| enters_path(&self.zones[i].corners, points))
            .collect()
    }
}
