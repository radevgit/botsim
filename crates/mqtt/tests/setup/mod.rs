//! A broker inside the test, and the fleet's side of it as a test needs it.

use std::collections::HashMap;
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::mpsc::{self, Receiver};
use std::thread;
use std::time::{Duration, Instant};

use rumqttc::{Client, Connection, Event, MqttOptions, Packet, QoS};
use rumqttd::{Broker, Config, ConnectionSettings, RouterConfig, ServerSettings};

pub const WAIT: Duration = Duration::from_secs(5);

/// A broker on a free port of this machine; it lives as long as the test process.
pub fn broker() -> u16 {
    let port = TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let listen: SocketAddr = ([127, 0, 0, 1], port).into();
    let server = ServerSettings {
        name: "test".into(),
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
            max_connections: 100,
            max_outgoing_packet_count: 200,
            max_segment_size: 10 << 20,
            max_segment_count: 10,
            ..Default::default()
        },
        v4: Some(HashMap::from([("1".to_string(), server)])),
        ..Default::default()
    };
    thread::spawn(move || Broker::new(config).start().unwrap());
    let end = Instant::now() + WAIT;
    while TcpStream::connect(listen).is_err() {
        assert!(Instant::now() < end, "the broker does not listen");
        thread::sleep(Duration::from_millis(10));
    }
    port
}

/// A way to the broker on `to` that the test can cut: its port, and what cuts it.
#[allow(dead_code)] // (not every test file uses it)
pub fn wire(to: u16) -> (u16, impl FnOnce()) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let (sender, ends) = mpsc::channel();
    thread::spawn(move || {
        let (near, _) = listener.accept().unwrap();
        let far = TcpStream::connect(("127.0.0.1", to)).unwrap();
        sender.send(near.try_clone().unwrap()).unwrap();
        sender.send(far.try_clone().unwrap()).unwrap();
        for (mut from, mut into) in [
            (near.try_clone().unwrap(), far.try_clone().unwrap()),
            (far, near),
        ] {
            thread::spawn(move || std::io::copy(&mut from, &mut into));
        }
    });
    let cut = move || {
        for end in ends.iter().take(2) {
            let _ = end.shutdown(Shutdown::Both);
        }
    };
    (port, cut)
}

pub fn options(id: &str, port: u16) -> MqttOptions {
    let mut options = MqttOptions::new(id, "127.0.0.1", port);
    options.set_max_packet_size(1 << 20, 1 << 20);
    options
}

/// The next packet from the broker that `wanted` takes.
pub fn next<T>(connection: &mut Connection, mut wanted: impl FnMut(Packet) -> Option<T>) -> T {
    let end = Instant::now() + WAIT;
    while let Ok(event) = connection.recv_timeout(end.saturating_duration_since(Instant::now())) {
        if let Event::Incoming(packet) = event.unwrap()
            && let Some(found) = wanted(packet)
        {
            return found;
        }
    }
    panic!("nothing from the broker");
}

pub fn subscribed(client: &Client, connection: &mut Connection, filter: &str) {
    client.subscribe(filter, QoS::AtLeastOnce).unwrap();
    next(connection, |packet| {
        matches!(packet, Packet::SubAck(_)).then_some(())
    });
}

/// The fleet's side: subscribed to every robot's `state` and `connection`; what
/// arrives comes as (topic, payload).
#[allow(dead_code)] // (not every test file uses it)
pub fn fleet(port: u16) -> (Client, Receiver<(String, Vec<u8>)>) {
    let (client, mut connection) = Client::new(options("fleet", port), 256);
    subscribed(&client, &mut connection, "vda5050/v3/+/+/state");
    subscribed(&client, &mut connection, "vda5050/v3/+/+/connection");
    let (sender, arrived) = mpsc::channel();
    thread::spawn(move || {
        for event in connection.iter() {
            let Ok(event) = event else { break };
            if let Event::Incoming(Packet::Publish(p)) = event
                && sender.send((p.topic, p.payload.to_vec())).is_err()
            {
                break;
            }
        }
    });
    (client, arrived)
}
