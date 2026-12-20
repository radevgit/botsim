//! Analysis of a LIF layout for a robot fleet, used by the static checks
//! (`botsim-check`) and by the fleet server: where a robot type can drive
//! ([`reach`]), the dead-end stubs ([`exit_block`]) and the junctions and merges
//! ([`junctions`]).

pub mod exit_block;
pub mod junctions;
pub mod reach;
