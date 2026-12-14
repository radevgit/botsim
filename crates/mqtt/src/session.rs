//! One connection to the broker: made, run in a thread of its own, and ended.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use rumqttc::{Client, Connection, Event, MqttOptions, Outgoing, Packet, QoS, RecvTimeoutError};

/// The largest message taken or sent (bytes).
const MAX_PACKET: usize = 1 << 20;
/// How long the broker has to answer while connecting or disconnecting.
const WAIT: Duration = Duration::from_secs(5);
/// How often a connection's thread looks whether it is to stop.
const LOOK: Duration = Duration::from_millis(50);

/// What a connection's thread hands on: a message as (topic, payload), or the
/// reason the connection is lost, after which nothing more comes.
pub(crate) type Arrived<'a> = Result<(&'a str, &'a [u8]), String>;

/// The options of a connection to `host`:`port`. The client id is `name` and a
/// part no other connection has, so that runs on one broker do not take each
/// other's connections.
pub(crate) fn options(name: &str, host: &str, port: u16) -> MqttOptions {
    let time = SystemTime::now().duration_since(UNIX_EPOCH);
    let time = time.map_or(0, |d| d.as_nanos());
    let id = format!("botsim-{name}-{:x}-{time:x}", std::process::id());
    let mut options = MqttOptions::new(id, host, port);
    options.set_max_packet_size(MAX_PACKET, MAX_PACKET);
    options
}

/// A connection that is made but not yet running: its caller drives it.
pub(crate) struct Opening {
    pub client: Client,
    connection: Connection,
}

impl Opening {
    /// Connect and subscribe to `topics`; `room` is how many requests may wait.
    pub fn new(options: MqttOptions, topics: &[String], room: usize) -> Result<Opening, String> {
        let (client, mut connection) = Client::new(options, room.max(topics.len() + 16));
        wait(&mut connection, 1, |p| matches!(p, Packet::ConnAck(_)))?;
        for topic in topics {
            client
                .subscribe(topic, QoS::AtMostOnce)
                .map_err(|e| e.to_string())?;
        }
        wait(&mut connection, topics.len(), |p| {
            matches!(p, Packet::SubAck(_))
        })?;
        Ok(Opening { client, connection })
    }

    /// Publish a retained message with QoS 1 and wait for the broker's answer.
    pub fn retain(&mut self, topic: String, payload: Vec<u8>) -> Result<(), String> {
        self.client
            .publish(topic, QoS::AtLeastOnce, true, payload)
            .map_err(|e| e.to_string())?;
        wait(&mut self.connection, 1, |p| matches!(p, Packet::PubAck(_)))
    }

    /// Run the connection in a thread, which gives what arrives to `hand`.
    pub fn run(self, hand: impl FnMut(Arrived<'_>) + Send + 'static) -> Session {
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let (connection, stop) = (self.connection, stop.clone());
            thread::spawn(move || run(connection, &stop, hand))
        };
        Session {
            client: self.client,
            stop,
            thread: Some(thread),
        }
    }
}

/// A running connection. Dropped, it is cut: no goodbye is said.
pub(crate) struct Session {
    pub client: Client,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Session {
    /// Say goodbye to the broker and wait until it has closed the connection.
    pub fn disconnect(&mut self) -> Result<(), String> {
        self.client.disconnect().map_err(|e| e.to_string())?;
        let end = Instant::now() + WAIT;
        while self.thread.as_ref().is_some_and(|t| !t.is_finished()) {
            if Instant::now() >= end {
                return Err("no end of the connection".to_string());
            }
            thread::sleep(Duration::from_millis(1));
        }
        self.end();
        Ok(())
    }

    /// Stop the thread; the connection closes with it.
    fn end(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            // (a thread that panicked has nothing left to close)
            let _ = thread.join();
        }
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.end();
    }
}

/// Run the connection until `count` packets that `wanted` takes have arrived.
fn wait(
    connection: &mut Connection,
    count: usize,
    wanted: impl Fn(&Packet) -> bool,
) -> Result<(), String> {
    let end = Instant::now() + WAIT;
    let mut left = count;
    while left > 0 {
        let rest = end.saturating_duration_since(Instant::now());
        match connection.recv_timeout(rest) {
            Ok(Ok(Event::Incoming(packet))) if wanted(&packet) => left -= 1,
            Ok(Ok(_)) => {}
            Ok(Err(error)) => return Err(error.to_string()),
            Err(_) => return Err("no answer".to_string()),
        }
    }
    Ok(())
}

/// A connection's thread.
fn run(mut connection: Connection, stop: &AtomicBool, mut hand: impl FnMut(Arrived<'_>)) {
    let mut leaving = false;
    while !stop.load(Ordering::Relaxed) {
        match connection.recv_timeout(LOOK) {
            Ok(Ok(Event::Incoming(Packet::Publish(p)))) => hand(Ok((&p.topic, &p.payload))),
            Ok(Ok(Event::Outgoing(Outgoing::Disconnect))) => leaving = true,
            Ok(Ok(_)) => {}
            Ok(Err(error)) => {
                if !leaving {
                    hand(Err(error.to_string()));
                }
                break;
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
}
