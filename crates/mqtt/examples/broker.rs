//! An MQTT broker on this machine, to try a scenario with `[mqtt]` by hand:
//!
//! ```sh
//! cargo run --release -p botsim-mqtt --example broker
//! ```
//!
//! It listens on 127.0.0.1:1883, the default of `[mqtt]`, until it is stopped
//! (Ctrl+C). No TLS and no password: only this machine can reach it.

use std::collections::HashMap;
use std::net::{SocketAddr, TcpListener};
use std::process::ExitCode;

use rumqttd::{Broker, Config, ConnectionSettings, RouterConfig, ServerSettings};

fn main() -> ExitCode {
    let listen = SocketAddr::from(([127, 0, 0, 1], 1883));
    // (the broker only logs that it cannot listen, so it is looked at first)
    if let Err(error) = TcpListener::bind(listen) {
        eprintln!("error: cannot listen on {listen}: {error}");
        return ExitCode::from(1);
    }
    let server = ServerSettings {
        name: "local".into(),
        listen,
        tls: None,
        next_connection_delay_ms: 1,
        connections: ConnectionSettings {
            connection_timeout_ms: 5000,
            max_payload_size: 1 << 20,
            max_inflight_count: 100,
            auth: None,
            external_auth: None,
            dynamic_filters: true,
        },
    };
    let config = Config {
        router: RouterConfig {
            max_connections: 1000,
            max_outgoing_packet_count: 200,
            max_segment_size: 10 << 20,
            max_segment_count: 10,
            ..Default::default()
        },
        v4: Some(HashMap::from([("1".to_string(), server)])),
        ..Default::default()
    };
    println!("MQTT broker on {listen}; stop it with Ctrl+C");
    match Broker::new(config).start() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::from(1)
        }
    }
}
