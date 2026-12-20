//! The snapshots of a recording: the world after a step.

use serde::{Deserialize, Serialize};

/// The world after one step. Robots are referred to by their position in
/// [`SnapshotLine::robots`]; nodes, edges and floors by their position in the
/// layout line.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename = "snapshot")]
pub struct SnapshotLine {
    pub tick: u64,
    /// Simulated seconds since the start.
    pub time: f64,
    pub robots: Vec<RobotRecord>,
    pub reservations: Vec<ReservationRecord>,
    /// `[waiter, blocker]`.
    pub blocking: Vec<[usize; 2]>,
    pub overlapping: Vec<[usize; 2]>,
    pub deadlocks: Vec<Vec<usize>>,
    pub lifts: Vec<LiftRecord>,
    pub doors: Vec<DoorRecord>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotRecord {
    /// `"manufacturer/serialNumber"`.
    pub id: String,
    pub map: usize,
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    pub shape: ShapeRecord,
    pub status: StatusRecord,
    pub speed: f64,
    /// Empty if the robot never had an order.
    pub order: String,
    /// The order is a job: it picks or drops something. A parking trip that has
    /// taken a job on the way is one; a pure parking or charging trip is not.
    pub job: bool,
    pub last_node: Option<usize>,
    pub released: RouteRecord,
    pub planned: RouteRecord,
    /// The state of charge in percent; `None` if the simulator has no battery model (the
    /// recordings made before it have no such field).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub charge: Option<f64>,
    /// The robot is charging.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub charging: bool,
    /// Who the robot waits for in this step and why, as the "waiting caused by others"
    /// metric counts it; `None` if it does not wait or is in its own stop (and in the
    /// recordings made before the field).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub waiting: Option<WaitRecord>,
}

/// One robot's wait in one step (`botsim_sim::waiting::Wait`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct WaitRecord {
    /// The robot it waits for, by its position in [`SnapshotLine::robots`]; `null`
    /// (`None`) if unknown.
    pub waiting_for: Option<usize>,
    pub reason: WaitReasonRecord,
}

/// Same variants as `botsim_model::waiting::WaitReason`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WaitReasonRecord {
    Release,
    Zone,
    Lift,
    Door,
    SafetyStop,
}

/// The body outline relative to the kinematic center (turns with the heading).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ShapeRecord {
    /// `[cx, cy, half_length, half_width]`
    Rect([f64; 4]),
    /// `[cx, cy, radius]`
    Circle([f64; 3]),
}

/// Same variants as `botsim_sim::observer::RobotStatus`, and `Charging`: an idle robot that
/// is charging (V4). A snapshot writes `Charging` instead of `Idle` for such a robot, when
/// its `charging` flag is set (the flag is written too).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StatusRecord {
    Idle,
    Charging,
    Driving,
    Turning,
    Acting,
    WaitingForRelease,
    WaitingForZone,
    WaitingForLift,
    RidingLift,
    Held,
    Obstructed,
    Broken,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RouteRecord {
    pub nodes: Vec<usize>,
    pub edges: Vec<usize>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReservationRecord {
    pub robot: usize,
    pub nodes: Vec<usize>,
    pub edges: Vec<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DoorStateRecord {
    Closed,
    Opening,
    Open,
    Closing,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LiftRecord {
    pub id: String,
    pub floor: usize,
    /// In floors (1.5 = half way between floors 1 and 2).
    pub position: f64,
    pub door: DoorStateRecord,
    pub moving_to: Option<usize>,
    pub queue: Vec<CallRecord>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CallRecord {
    pub floor: usize,
    pub door: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DoorRecord {
    pub id: String,
    pub state: DoorStateRecord,
    pub wanted_open: bool,
    pub edges: Vec<usize>,
}
