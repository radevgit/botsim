//! `botsim` with a scenario that has `[mqtt]`: the run goes through the broker
//! (here one inside the test).

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::time::{Duration, Instant};

use rumqttc::{Client, Event, Packet, QoS};
use serde_json::Value;

#[path = "../../mqtt/tests/setup/mod.rs"]
mod broker;

use broker::{broker, options, subscribed};

/// A file of the repository's `scenarios`, as a path for a scenario file.
fn shared(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    path.join(name).display().to_string()
}

/// The ring of `scenarios/ring_jobs.toml`, shorter and with more jobs: it has a
/// zone where robots must ask to enter. `extra` is put at the end.
fn scenario(file: &str, extra: &str) -> PathBuf {
    let (lif, zones) = (shared("ring.lif.json"), shared("ring_zones.json"));
    let factsheet = shared("diff_robot.factsheet.json");
    let text = format!(
        r#"
name = "ring-mqtt"
seed = 7
duration = 300.0
time_step = 0.05
start_time = 2026-11-20T10:00:00Z
lif = "{lif}"
zone_set = "{zones}"

[[robot]]
manufacturer = "ACME"
serial_prefix = "R"
factsheet = "{factsheet}"
start_nodes = ["N0", "N2"]
action_time = 1.0

{extra}
"#
    );
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(file);
    std::fs::write(&path, text).unwrap();
    path
}

const JOBS: &str = r#"
[jobs]
rate_per_hour = 600.0
nodes = ["N0", "N1", "N2", "N3"]
"#;

fn botsim(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_botsim"))
        .args(args)
        .output()
        .unwrap()
}

fn stderr(output: &Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}

#[test]
fn a_run_goes_through_the_broker() {
    let port = broker();
    // somebody else listens: what kinds of message pass
    let (spy, mut connection) = Client::new(options("spy", port), 16);
    subscribed(&spy, &mut connection, "test/v3/#");
    let listener = std::thread::spawn(move || {
        let mut kinds = BTreeSet::new();
        for event in connection.iter() {
            match event {
                Ok(Event::Incoming(Packet::Publish(p))) => {
                    let kind = p.topic.rsplit('/').next().unwrap_or_default().to_string();
                    kinds.insert(kind);
                }
                Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
                Ok(_) => {}
            }
        }
        kinds
    });

    let mqtt = format!("[mqtt]\nport = {port}\ninterface = \"test\"\nspeed = 20.0\n");
    let file = scenario("mqtt_run.toml", &format!("{JOBS}\n{mqtt}"));
    let output = botsim(&[file.to_str().unwrap()]);
    spy.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["collision_count"], 0, "{json}");
    assert_eq!(json["jobs"]["rejected"], 0, "{json}");
    assert!(json["jobs"]["done"].as_u64().unwrap() >= 3, "{json}");
    let kinds = listener.join().unwrap();
    let expected = ["connection", "order", "responses", "state", "zoneSet"];
    assert!(expected.iter().all(|k| kinds.contains(*k)), "{kinds:?}");
}

#[test]
fn somebody_else_drives_the_robots() {
    let port = broker();
    // the test is the other fleet controller: one order to R-001, when it is heard
    let (client, mut connection) = Client::new(options("other", port), 16);
    subscribed(&client, &mut connection, "other/v3/#");
    let controller = client.clone();
    let listener = std::thread::spawn(move || {
        let order = r#"{"headerId":0,"timestamp":"2026-11-20T10:00:00.000Z",
            "version":"3.0.1","manufacturer":"ACME","serialNumber":"R-001",
            "orderId":"theirs","orderUpdateId":0,
            "nodes":[{"nodeId":"N0","sequenceId":0,"released":true,"actions":[]},
                     {"nodeId":"N1","sequenceId":2,"released":true,"actions":[]}],
            "edges":[{"edgeId":"N0-N1","sequenceId":1,"released":true,
                      "startNodeId":"N0","endNodeId":"N1","actions":[]}]}"#;
        let (mut kinds, mut orders) = (BTreeSet::new(), Vec::new());
        let mut sent = 0;
        for event in connection.iter() {
            match event {
                Ok(Event::Incoming(Packet::Publish(p))) => {
                    let kind = p.topic.rsplit('/').next().unwrap_or_default().to_string();
                    if kind == "order" {
                        orders.push(p.topic.clone());
                    }
                    if p.topic == "other/v3/ACME/R-001/state" {
                        if sent == 0 {
                            let topic = "other/v3/ACME/R-001/order";
                            controller
                                .try_publish(topic, QoS::AtMostOnce, false, order)
                                .unwrap();
                            sent = 1;
                        }
                        let state: Value = serde_json::from_slice(&p.payload).unwrap();
                        if state["orderId"] == "theirs" {
                            sent = 2;
                        }
                    }
                    kinds.insert(kind);
                }
                Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
                Ok(_) => {}
            }
        }
        (kinds, orders.len(), sent)
    });

    let mqtt = format!(
        "[mqtt]\nport = {port}\ninterface = \"other\"\nspeed = 20.0\nfleet = \"external\"\n"
    );
    let file = scenario("mqtt_external.toml", &mqtt);
    // (without the zones: the robots would hear of them from the controller only)
    let text = std::fs::read_to_string(&file).unwrap();
    let text: String = text
        .lines()
        .filter(|l| !l.starts_with("zone_set"))
        .map(|l| format!("{l}\n"))
        .collect();
    std::fs::write(&file, text.replace("duration = 300.0", "duration = 100.0")).unwrap();
    let start = Instant::now();
    let output = botsim(&[file.to_str().unwrap()]);
    let took = start.elapsed();
    client.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    // 100 simulated seconds at 20 times real time
    assert!(took >= Duration::from_secs(4), "{took:?}");
    let (kinds, orders, sent) = listener.join().unwrap();
    // botsim sent no order or anything else a controller sends
    assert_eq!(orders, 1);
    let expected = ["connection", "order", "state"];
    assert_eq!(kinds, expected.map(String::from).into());
    assert_eq!(sent, 2, "no state with the order's id");
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["robots"][0]["last_node_id"], "N1", "{json}");
    assert_eq!(json["robots"][1]["last_node_id"], "", "{json}");
    assert_eq!(json["jobs"]["created"], 0, "{json}");
    assert!(json.get("waiting_for_others").is_none(), "{json}");
}

#[test]
fn what_cannot_run_through_a_broker_is_said() {
    let refused = |file: &str, extra: &str, args: &[&str], words: &str| {
        let file = scenario(file, extra);
        let mut all = args.to_vec();
        all.push(file.to_str().unwrap());
        let output = botsim(&all);
        assert_eq!(output.status.code(), Some(1), "{words}");
        assert!(output.stdout.is_empty(), "{words}");
        assert!(stderr(&output).contains(words), "{}", stderr(&output));
    };
    // (port 1 of this machine has no broker)
    let no_broker = format!("{JOBS}\n[mqtt]\nport = 1\n");
    refused("mqtt_none.toml", &no_broker, &[], "127.0.0.1:1:");
    refused("mqtt_timing.toml", &no_broker, &["--timing"], "--timing");
    refused(
        "mqtt_no_jobs.toml",
        "[mqtt]\n",
        &[],
        "needs a scenario with [jobs]",
    );
    let slow = format!("{JOBS}\n[mqtt]\nspeed = 0.0\n");
    refused("mqtt_speed.toml", &slow, &[], "[mqtt] speed");
    let both = format!("{JOBS}\n[mqtt]\nfleet = \"external\"\n");
    refused("mqtt_both.toml", &both, &[], "cannot have [jobs]");
    refused(
        "mqtt_whose.toml",
        "[mqtt]\nfleet = \"mine\"\n",
        &[],
        "unknown variant",
    );
}
