//! The botsim replay viewer: the parts that need no window.

mod fleet;
mod grid;
mod info;
mod jams;
mod lif;
mod node;
mod playback;
mod select;
mod time;
mod usage;

pub use fleet::{CHARGE_LOW, FleetFigures, chargers_total, fleet_figures};
pub use grid::floor_grid;
pub use info::{RobotInfo, describe};
pub use jams::{
    ALL_STATUSES, N_STATUSES, StatusPoint, band_heights, point_at, status_colour, status_series,
};
pub use lif::{read_station_kinds, station_kinds};
pub use node::{NodeInfo, centre_on_node, find_node, node_info, node_number};
pub use playback::{Playback, SPEEDS};
pub use select::{NODE_PICK_PX, PICK_TOLERANCE_PX, on_floor, pick_node, pick_robot};
pub use time::{parse_clock, parse_time};
pub use usage::{
    Group, GroupRow, Usage, busiest_edges, group_table, groups_from_json, most_waited_nodes, usage,
    usage_between,
};
