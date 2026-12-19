//! The colours of botsim pictures. The viewer uses the same ones, so a frame
//! from the exporter looks like the viewer's window.

use botsim_record::{GeometryKind, StatusRecord, WaitReasonRecord};

/// Red, green, blue.
pub type Rgb = [u8; 3];

pub const BACKGROUND: Rgb = [0xFF, 0xFF, 0xFF];

/// Track graph: edges and the rim of the nodes.
pub const GRAPH: Rgb = [0x9C, 0xA3, 0xAF];
/// An edge that has several different curves (one per robot type), all drawn
/// dimmed.
pub const GRAPH_DIM: Rgb = [0xD1, 0xD5, 0xDB];
/// The curve of the selected robot's type on such an edge.
pub const GRAPH_SELECTED: Rgb = [0x37, 0x41, 0x51];
/// The centre of a node.
pub const NODE_CENTRE: Rgb = [0xFF, 0xFF, 0xFF];

/// The arrow from a waiting robot to the robot that blocks it.
pub const BLOCKING: Rgb = [0x9B, 0x1C, 0x1C];
/// The colour of a wait in the "waiting caused by others" overlay: the arrow to the
/// blocker, or the ring round a robot whose blocker is unknown.
pub fn wait(reason: WaitReasonRecord) -> Rgb {
    match reason {
        // (orange: not the dark red of the blocking arrow or of the deadlock ring)
        WaitReasonRecord::Release => [0xEA, 0x58, 0x0C],
        WaitReasonRecord::Zone => [0x1D, 0x4E, 0xD8],
        WaitReasonRecord::Lift => [0x7E, 0x22, 0xCE],
        WaitReasonRecord::Door => [0x8B, 0x5A, 0x2B],
        WaitReasonRecord::SafetyStop => [0x11, 0x11, 0x11],
    }
}
/// The ring around each robot of a deadlock.
pub const DEADLOCK: Rgb = [0xB9, 0x1C, 0x1C];
/// The ring around each robot of an overlap (collision).
pub const OVERLAP: Rgb = [0xC0, 0x26, 0xD3];

/// The border of a robot that is charging (V4): yellow-orange, steady.
pub const CHARGING_BORDER: Rgb = [0xF5, 0x9E, 0x0B];

/// The light fill of an area that is kept clear (Z1), and of its name.
pub const ZONE_KEEP_CLEAR: Rgb = [0x7D, 0xB4, 0xF0];
pub const ZONE_KEEP_CLEAR_TEXT: Rgb = [0x1F, 0x4E, 0x8C];
/// The light fill of an area whose edges cost more (Z1, factor above 1), and of its name.
pub const ZONE_ROUTE_COST: Rgb = [0xF4, 0xC4, 0x6A];
pub const ZONE_ROUTE_COST_TEXT: Rgb = [0x8A, 0x5A, 0x10];
/// The opacity of an area's fill (Z1): light and translucent, the floor shows through.
pub const ZONE_ALPHA: u8 = 90;

/// The corridors of the edges: a light band.
pub const CORRIDOR: Rgb = [0x3C, 0x78, 0xE6];
pub const CORRIDOR_ALPHA: u8 = 60;

/// An obstacle: a brown disc with a dark rim, unlike any robot status.
pub const OBSTACLE: Rgb = [0x92, 0x40, 0x0E];
pub const OBSTACLE_RIM: Rgb = [0x1F, 0x29, 0x37];

/// A person: a pink disc with a white rim, unlike any robot status.
pub const PERSON: Rgb = [0xDB, 0x27, 0x77];
pub const PERSON_RIM: Rgb = [0xFF, 0xFF, 0xFF];

/// The fill colour of a robot in a status. A charging robot has the fill of an idle one
/// (grey) and the [`CHARGING_BORDER`] instead of the darker edge of its fill.
pub fn status(s: StatusRecord) -> Rgb {
    match s {
        StatusRecord::Idle | StatusRecord::Charging => [0x9A, 0xA0, 0xA6],
        StatusRecord::Driving => [0x2E, 0x9E, 0x57],
        StatusRecord::Turning => [0x1B, 0x9A, 0xAA],
        StatusRecord::Acting => [0x3B, 0x6F, 0xD4],
        StatusRecord::WaitingForRelease => [0xF2, 0xB1, 0x34],
        StatusRecord::WaitingForZone => [0xE8, 0x80, 0x3A],
        StatusRecord::WaitingForLift => [0xA0, 0x5B, 0xD1],
        StatusRecord::RidingLift => [0x6B, 0x3F, 0xA0],
        StatusRecord::Held => [0x6D, 0x5A, 0x4A],
        StatusRecord::Obstructed => [0xD6, 0x45, 0x45],
        // a stronger red than `Obstructed`; the robot also has an X on it
        StatusRecord::Broken => [0xC4, 0x00, 0x00],
    }
}

/// How a geometry kind is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KindStyle {
    /// Inside of a polygon (a wall drawn as a polygon, such as a fire wall, is filled grey; a
    /// wall drawn as a polyline has no inside).
    pub fill: Option<Rgb>,
    /// The outline of a polygon, or the colour of a polyline.
    pub line: Rgb,
}

pub fn kind(k: GeometryKind) -> KindStyle {
    match k {
        GeometryKind::Wall => KindStyle {
            fill: Some([0x8A, 0x8F, 0x97]),
            line: [0x4A, 0x4F, 0x57],
        },
        GeometryKind::Rack => KindStyle {
            fill: Some([0xE3, 0xD5, 0xB8]),
            line: [0xA3, 0x8F, 0x68],
        },
        GeometryKind::Shelf => KindStyle {
            fill: Some([0xD3, 0xE0, 0xCE]),
            line: [0x8D, 0xA8, 0x86],
        },
        GeometryKind::Station => KindStyle {
            fill: Some([0xD6, 0xE4, 0xF5]),
            line: [0x7F, 0xA6, 0xD6],
        },
        GeometryKind::Other => KindStyle {
            fill: Some([0xE2, 0xE2, 0xE2]),
            line: [0xA0, 0xA0, 0xA0],
        },
        // a picture is drawn as it is
        GeometryKind::Image => KindStyle {
            fill: None,
            line: [0xA0, 0xA0, 0xA0],
        },
    }
}

/// A darker shade, for the outline of a robot.
pub fn darker(c: Rgb) -> Rgb {
    c.map(|v| (v as f32 * 0.65) as u8)
}
