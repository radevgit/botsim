//! Space on a layout: swept robot bodies along LIF edges, and the conflict map for a mixed fleet.
//!
//! For each robot type the outline of its body is swept along each edge it may drive
//! ([`sweep::sweep`]) and placed on each node it may stand on ([`sweep::node_bodies`]).
//! The [conflict map](conflict::ConflictMap) lists, per pair of robot types, which
//! pairs of edges (and which node against which edge) come nearer than the
//! [clearance](conflict::MapOptions::clearance) or overlap. It is plain data with
//! JSON output; the library knows nothing about findings or scenarios.
//!
//! ```no_run
//! use botsim_space::{MapOptions, TypeRef, compute};
//! # fn run(lif: &vdma_lif::Lif, types: &[TypeRef]) {
//! let map = compute(lif, types, &MapOptions::default());
//! # }
//! ```
//!
//! [`TypeRef::from_factsheet`] makes a [`TypeRef`] from a VDA 5050 factsheet.
//! Used by `botsim-check` (findings), the runner (makes the map for the baseline's
//! rules), `botsim-server` (makes the map for the traffic module) and `botsim-traffic`
//! (which pieces of two routes cannot be used at the same time).

pub mod conflict;
pub mod places;
pub mod sweep;
pub mod types;

pub use conflict::{
    CLEARANCE, Conflict, ConflictMap, MIN_OVERLAP, MapOptions, NodeConflict, NodeNodeConflict,
    NodeNodeTypePair, NodeTypePair, TypePair, compute, to_json,
};
pub use places::{LayoutIndex, Place, PlaceKind};
pub use sweep::{
    Body, CORNER_STEP, Contact, SAMPLE_STEP, Sweep, field_sweep, node_bodies, path_sweep,
    standing_body, sweep,
};
pub use types::TypeRef;
