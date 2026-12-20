//! Recording of a botsim run, a binary file: the layout ([`LayoutLine`]), then one
//! snapshot ([`SnapshotLine`]) after another. An obstacle that appears or is removed
//! ([`ObstacleLine`]) is written between the snapshots, and so are the people who are
//! there ([`PeopleLine`]). The bytes are described in the crate's README.
//!
//! The types here are plain data, separate from the types of `botsim-sim` (the
//! simulator knows no file format): this crate does not depend on it, and what turns a
//! run into them is in the `botsim` command's crate (`botsim::recorder`). Maps, nodes
//! and edges are numbered by their position in the lists, as in the observer port.

mod binary;
mod geometry;
mod layout;
mod obstacle;
mod people;
mod reader;
mod snapshot;

pub use binary::{MAGIC, Writer};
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

/// The version at the start of a file and in the layout. Raise it when the format
/// changes in a way an old reader cannot handle.
pub const FORMAT_VERSION: u32 = 2;
