//! Recording of a botsim run as JSON Lines: line 1 is the layout
//! ([`LayoutLine`]), then one snapshot per line. An obstacle that appears or is removed
//! has a line of its own ([`ObstacleLine`]) between the snapshots, and so do the people
//! who are there ([`PeopleLine`]).
//!
//! The line types here are plain serde data, separate from the types of
//! `botsim-sim` (the simulator knows no file format): this crate does not depend on
//! it, and the writer is in the `botsim` command's crate (`botsim::recorder`). Maps,
//! nodes and edges are numbered by their position in the lists, as in the observer port.

mod geometry;
mod layout;
mod obstacle;
mod people;
mod reader;
mod snapshot;

pub use geometry::{
    DEFAULT_LABEL_SIZE, GEOMETRY_VERSION, GeometryError, GeometryFile, GeometryKind, GeometryShape,
    Outline, StaticShape, Vertex,
};
pub use layout::{
    AreaNodeRecord, AreaPolygonRecord, AreaRecord, EdgeCorridor, EdgePath, EdgeRecord, LayoutLine,
    LayoutRobot, NodeRecord,
};
pub use obstacle::{ObstacleLine, ObstacleRecord};
pub use people::{PeopleLine, PersonRecord, people_at};
pub use reader::{ReadError, Reader, Recording, read_recording, read_recording_partial};
pub use snapshot::{
    CallRecord, DoorRecord, DoorStateRecord, LiftRecord, ReservationRecord, RobotRecord,
    RouteRecord, ShapeRecord, SnapshotLine, StatusRecord, WaitReasonRecord, WaitRecord,
};

/// The version written in the layout line. Raise it when the format changes in a
/// way an old reader cannot handle.
pub const FORMAT_VERSION: u32 = 1;
