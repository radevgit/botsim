//! A zone set: the areas of one map that have rules of their own (VDA 5050
//! `zoneSet`).
//!
//! A zone set may hold anything: whether its polygons and numbers make sense is
//! for the reader to check, with [`ZoneSet::check`].

use std::collections::HashSet;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use botsim_model::graph::{Graph, MapIdx};
use botsim_model::zones::{Area, AreaKind, Parameter, ZoneError, check_zone};
use serde_json::Value;

/// VDA 5050 `releaseLossBehavior` of a release zone.
pub use botsim_model::zones::LossBehavior;

use crate::ids::{ActionType, ZoneId, ZoneSetId};
use crate::order::Blocking;

#[derive(Debug, Clone, PartialEq, Hash)]
pub struct ZoneSet {
    pub id: ZoneSetId,
    pub map: MapIdx,
    pub descriptor: Option<Arc<str>>,
    pub zones: Vec<Zone>,
}

impl ZoneSet {
    /// Do the zones fit the layout: the map is one of its maps, the zone ids are
    /// unique, and every zone has a good polygon and parameter (as
    /// [`botsim_model::zones`] says)?
    pub fn check(&self, graph: &Graph) -> Result<(), ZoneError> {
        if self.map >= graph.maps.len() {
            return Err(ZoneError::UnknownMap(format!("number {}", self.map)));
        }
        let mut seen = HashSet::new();
        for z in &self.zones {
            if !seen.insert(z.id.as_str()) {
                return Err(ZoneError::DuplicateZone(z.id.as_str().to_string()));
            }
            check_zone(z.id.as_str(), &z.vertices, z.kind.parameter())?;
        }
        Ok(())
    }

    /// What a robot or the traffic rules use of the zones, in their order.
    pub fn areas(&self) -> impl Iterator<Item = Area> + '_ {
        self.zones.iter().map(Zone::area)
    }
}

impl Zone {
    /// What a robot or the traffic rules use of the zone.
    pub fn area(&self) -> Area {
        Area {
            id: self.id.as_str().to_string(),
            corners: self.vertices.clone(),
            kind: self.kind.area_kind(),
        }
    }
}

impl ZoneKind {
    /// VDA 5050 `zoneType`.
    pub fn name(&self) -> &'static str {
        match self {
            ZoneKind::Blocked => "BLOCKED",
            ZoneKind::LineGuided => "LINE_GUIDED",
            ZoneKind::Release { .. } => "RELEASE",
            ZoneKind::CoordinatedReplanning => "COORDINATED_REPLANNING",
            ZoneKind::SpeedLimit { .. } => "SPEED_LIMIT",
            ZoneKind::Action { .. } => "ACTION",
            ZoneKind::Priority { .. } => "PRIORITY",
            ZoneKind::Penalty { .. } => "PENALTY",
            ZoneKind::Directed { .. } => "DIRECTED",
            ZoneKind::Bidirected { .. } => "BIDIRECTED",
        }
    }

    /// What a robot makes of a zone of this type.
    pub fn area_kind(&self) -> AreaKind {
        match *self {
            ZoneKind::Release { loss } => AreaKind::Release { loss },
            _ => AreaKind::Other,
        }
    }

    /// The parameter of the type that is checked, if it has one.
    fn parameter(&self) -> Option<Parameter> {
        match *self {
            ZoneKind::SpeedLimit { maximum_speed } => Some(Parameter::MaximumSpeed(maximum_speed)),
            ZoneKind::Priority { factor } => Some(Parameter::PriorityFactor(factor)),
            ZoneKind::Penalty { factor } => Some(Parameter::PenaltyFactor(factor)),
            ZoneKind::Directed { direction, .. } | ZoneKind::Bidirected { direction, .. } => {
                Some(Parameter::Direction(direction))
            }
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Zone {
    pub id: ZoneId,
    pub descriptor: Option<Arc<str>>,
    /// The corners of the polygon, `(x, y)` in metres on the map.
    pub vertices: Vec<(f64, f64)>,
    pub kind: ZoneKind,
}

/// VDA 5050 `zoneType` with the parameters of that type.
#[derive(Debug, Clone, PartialEq)]
pub enum ZoneKind {
    Blocked,
    LineGuided,
    /// A robot needs a release to enter.
    Release {
        /// What the robot does when it loses the release, if the zone says it.
        loss: Option<LossBehavior>,
    },
    CoordinatedReplanning,
    SpeedLimit {
        /// m/s.
        maximum_speed: f64,
    },
    Action {
        entry: Vec<ZoneAction>,
        during: Vec<ZoneAction>,
        exit: Vec<ZoneAction>,
    },
    Priority {
        factor: f64,
    },
    Penalty {
        factor: f64,
    },
    Directed {
        /// rad.
        direction: f64,
        limitation: Directed,
    },
    Bidirected {
        /// rad.
        direction: f64,
        limitation: Bidirected,
    },
}

impl Hash for Zone {
    fn hash<H: Hasher>(&self, h: &mut H) {
        let Zone {
            id,
            descriptor,
            vertices,
            kind,
        } = self;
        id.hash(h);
        descriptor.hash(h);
        vertices.len().hash(h);
        for (x, y) in vertices {
            x.to_bits().hash(h);
            y.to_bits().hash(h);
        }
        kind.hash(h);
    }
}

impl Hash for ZoneKind {
    fn hash<H: Hasher>(&self, h: &mut H) {
        std::mem::discriminant(self).hash(h);
        match self {
            ZoneKind::Blocked | ZoneKind::LineGuided | ZoneKind::CoordinatedReplanning => {}
            ZoneKind::Release { loss } => loss.hash(h),
            ZoneKind::SpeedLimit { maximum_speed } => maximum_speed.to_bits().hash(h),
            ZoneKind::Action {
                entry,
                during,
                exit,
            } => {
                entry.hash(h);
                during.hash(h);
                exit.hash(h);
            }
            ZoneKind::Priority { factor } | ZoneKind::Penalty { factor } => {
                factor.to_bits().hash(h);
            }
            ZoneKind::Directed {
                direction,
                limitation,
            } => {
                direction.to_bits().hash(h);
                limitation.hash(h);
            }
            ZoneKind::Bidirected {
                direction,
                limitation,
            } => {
                direction.to_bits().hash(h);
                limitation.hash(h);
            }
        }
    }
}

/// VDA 5050 `directedLimitation`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Directed {
    Soft,
    Restricted,
    Strict,
}

/// VDA 5050 `bidirectedLimitation`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Bidirected {
    Soft,
    Restricted,
}

/// An action of an action zone. It has no id.
#[derive(Debug, Clone, PartialEq, Hash)]
pub struct ZoneAction {
    pub kind: ActionType,
    pub descriptor: Option<Arc<str>>,
    pub blocking: Blocking,
    /// `actionParameters` as key and value; a value can be any JSON value.
    pub parameters: Option<Vec<(Arc<str>, Value)>>,
    pub retriable: Option<bool>,
}
