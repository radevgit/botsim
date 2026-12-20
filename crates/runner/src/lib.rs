//! The command line of botsim: it connects the fleet server and the simulator
//! ([`connect`]; for tests also through VDA 5050, [`vda_route`]; through an MQTT
//! broker, [`mqtt_route`]), runs a scenario and writes the JSON summary. The scenario file types live in the
//! `botsim-scenario` crate (shared with the checker) and are re-exported here as
//! `scenario`. The server and the simulator know nothing about files.

pub use botsim_scenario as scenario;

pub mod build;
pub use build::{BuildWorld, Built};
pub mod connect;
pub mod mqtt_route;
pub mod periods;
pub mod recorder;
pub mod summary;
pub mod traffic_setup;
pub mod vda_route;
pub mod waiting_summary;
