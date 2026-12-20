//! `botsim` with a scenario that has `[mqtt]`: the run goes through the broker
//! (here one inside the test).

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::time::{Duration, Instant};

use rumqttc::{Client, Connection, Event, Packet, QoS};
use serde_json::{Value, json};

#[path = "../../mqtt/tests/setup/mod.rs"]
mod broker;

use broker::{broker, options, subscribed};

/// A file of the repository's `scenarios`, as a path for a scenario file.
fn shared(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    path.join(name).display().to_string()
}

/// The ring of `scenarios/ring/ring_jobs.toml`, shorter and with more jobs: it has a
/// zone where robots must ask to enter. `extra` is put at the end.
fn scenario(file: &str, extra: &str) -> PathBuf {
    let (lif, zones) = (shared("ring/ring.lif.json"), shared("ring/ring_zones.json"));
    let factsheet = shared("robots/diff_robot.factsheet.json");
    let text = format!(
        r#"
version = 1

[run]
name = "ring-mqtt"
seed = 7
duration = 300.0
start_time = 2026-11-20T10:00:00Z

[site]
lif = "{lif}"
zone_sets = ["{zones}"]

[sim]
time_step = 0.05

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
    // (with a server cycle of several steps)
    let server = "[server]\ncycle = 0.2\n";
    let file = scenario("mqtt_run.toml", &format!("{JOBS}\n{mqtt}\n{server}"));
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
        // the last node each robot names first, before any order
        let mut first = BTreeMap::new();
        // how many states each robot sends
        let mut states = BTreeMap::new();
        // R-002 is asked for its factsheet and its state: what it sends
        let requests = r#"{"headerId":0,"timestamp":"2026-11-20T10:00:00.000Z",
            "version":"3.0.1","manufacturer":"ACME","serialNumber":"R-002",
            "actions":[{"actionType":"factsheetRequest","actionId":"f","blockingType":"NONE"},
                       {"actionType":"stateRequest","actionId":"s","blockingType":"NONE"}]}"#;
        let (mut factsheets, mut answers) = (Vec::new(), Value::Null);
        for event in connection.iter() {
            match event {
                Ok(Event::Incoming(Packet::Publish(p))) => {
                    let kind = p.topic.rsplit('/').next().unwrap_or_default().to_string();
                    if kind == "order" {
                        orders.push(p.topic.clone());
                    }
                    if kind == "state" {
                        let state: Value = serde_json::from_slice(&p.payload).unwrap();
                        let robot = state["serialNumber"].as_str().unwrap().to_string();
                        let node = state["lastNodeId"].as_str().unwrap().to_string();
                        first.entry(robot.clone()).or_insert(node);
                        let count = states.entry(robot).or_insert(0);
                        // (headerIds without a gap: the broker is here)
                        assert_eq!(state["headerId"], *count);
                        *count += 1;
                        if state["serialNumber"] == "R-002" {
                            if *count == 1 {
                                let topic = "other/v3/ACME/R-002/instantActions";
                                controller
                                    .try_publish(topic, QoS::AtMostOnce, false, requests)
                                    .unwrap();
                            }
                            answers = state["instantActionStates"].clone();
                        }
                    }
                    if kind == "factsheet" {
                        let sheet: Value = serde_json::from_slice(&p.payload).unwrap();
                        let robot = sheet["serialNumber"].as_str().unwrap().to_string();
                        factsheets.push((robot, sheet["headerId"].as_u64().unwrap()));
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
        (
            kinds,
            orders.len(),
            sent,
            first,
            states,
            factsheets,
            answers,
        )
    });

    let file = external("mqtt_external.toml", port, "other", 100);
    let start = Instant::now();
    let output = botsim(&[file.to_str().unwrap()]);
    let took = start.elapsed();
    client.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    // 100 simulated seconds at 20 times real time
    assert!(took >= Duration::from_secs(4), "{took:?}");
    let (kinds, orders, sent, first, states, mut asked, answers) = listener.join().unwrap();
    // 100 s in 2000 steps: a robot that stands sends every 30 s, and once more
    // for what it was asked; the one that drives one edge a few times more
    assert_eq!(states["R-002"], 5, "{states:?}");
    // one factsheet of each at the start, and the one R-002 was asked for
    asked.sort();
    let sheets = [("R-001", 0), ("R-002", 0), ("R-002", 1)];
    assert_eq!(asked, sheets.map(|(r, n)| (r.to_string(), n)));
    let finished: Vec<_> = answers.as_array().unwrap().iter().collect();
    assert_eq!(finished.len(), 2, "{answers}");
    assert!(
        finished.iter().all(|a| a["actionStatus"] == "FINISHED"),
        "{answers}"
    );
    assert!((5..20).contains(&states["R-001"]), "{states:?}");
    // the factsheets stay on the broker
    let (late, mut connection) = Client::new(options("late", port), 16);
    late.subscribe("other/v3/ACME/+/factsheet", QoS::AtMostOnce)
        .unwrap();
    let mut factsheets = BTreeSet::new();
    for event in connection.iter() {
        if let Ok(Event::Incoming(Packet::Publish(p))) = event {
            let factsheet: Value = serde_json::from_slice(&p.payload).unwrap();
            factsheets.insert(factsheet["serialNumber"].as_str().unwrap().to_string());
        }
        if factsheets.len() == 2 {
            break;
        }
    }
    late.disconnect().unwrap();
    let starts = [("R-001", "N0"), ("R-002", "N2")];
    assert_eq!(first, starts.map(|(r, n)| (r.into(), n.into())).into());
    // botsim sent no order or anything else a controller sends
    assert_eq!(orders, 1);
    // (the instantActions are the test's own requests)
    let expected = [
        "connection",
        "factsheet",
        "instantActions",
        "order",
        "state",
    ];
    assert_eq!(kinds, expected.map(String::from).into());
    assert_eq!(sent, 2, "no state with the order's id");
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["robots"][0]["last_node_id"], "N1", "{json}");
    assert_eq!(json["robots"][1]["last_node_id"], "", "{json}");
    assert_eq!(json["jobs"]["created"], 0, "{json}");
    assert!(json.get("waiting_for_others").is_none(), "{json}");
}

/// A scenario in which only the robots run, for `duration` seconds at 20 times
/// real time: the ring without its zones, which this mode refuses.
fn external(file: &str, port: u16, interface: &str, duration: u32) -> PathBuf {
    let mqtt = format!(
        "[mqtt]\nport = {port}\ninterface = \"{interface}\"\nspeed = 20.0\nfleet = \"external\"\n"
    );
    let path = scenario(file, &mqtt);
    let text: String = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .filter(|l| !l.starts_with("zone_set"))
        .map(|l| format!("{l}\n"))
        .collect();
    let text = text.replace("duration = 300.0", &format!("duration = {duration}.0"));
    std::fs::write(&path, text).unwrap();
    path
}

/// A node of an order, with its actions (id and type).
fn node(id: &str, sequence: u32, released: bool, actions: &[(&str, &str)]) -> Value {
    let actions: Vec<Value> = actions
        .iter()
        .map(|(id, kind)| json!({"actionId": id, "actionType": kind, "blockingType": "HARD"}))
        .collect();
    json!({"nodeId": id, "sequenceId": sequence, "released": released, "actions": actions})
}

/// The edge of the ring between two nodes of an order.
fn edge(from: &str, to: &str, sequence: u32, released: bool) -> Value {
    json!({"edgeId": format!("{from}-{to}"), "sequenceId": sequence, "released": released,
           "startNodeId": from, "endNodeId": to, "actions": []})
}

/// What the stand-in controller saw.
#[derive(Default)]
struct Seen {
    /// The ids of the actions reported `FINISHED`.
    finished: BTreeSet<String>,
    /// Errors the robots reported.
    errors: Vec<String>,
    /// R-001 stood still, paused, for a second of real time.
    stood: bool,
    /// R-001 drove on to the horizon that was released to it.
    extended: bool,
}

/// A controller of the two robots that does each thing when the states show that
/// its time has come.
fn lead(client: Client, mut connection: Connection) -> Seen {
    let send = |robot: &str, topic: &str, mut message: Value| {
        message["headerId"] = json!(0);
        message["timestamp"] = json!("2026-11-20T10:00:00.000Z");
        message["version"] = json!("3.0.1");
        message["manufacturer"] = json!("ACME");
        message["serialNumber"] = json!(robot);
        let topic = format!("lead/v3/ACME/{robot}/{topic}");
        client
            .try_publish(topic, QoS::AtMostOnce, false, message.to_string())
            .unwrap();
    };
    let order = |robot: &str, id: &str, update: u32, nodes: Value, edges: Value| {
        let order = json!({"orderId": id, "orderUpdateId": update,
                           "nodes": nodes, "edges": edges});
        send(robot, "order", order);
    };
    let instant = |robot: &str, id: &str, kind: &str| {
        let action = json!({"actionId": id, "actionType": kind, "blockingType": "NONE"});
        send(robot, "instantActions", json!({"actions": [action]}));
    };
    let mut seen = Seen::default();
    // what has been sent, and where and since when R-001 stands paused
    let mut sent = BTreeSet::new();
    let mut paused: Option<(f64, Instant)> = None;
    let mut asked = 0;
    for event in connection.iter() {
        let state: Value = match event {
            Ok(Event::Incoming(Packet::Publish(p))) => serde_json::from_slice(&p.payload).unwrap(),
            Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
            Ok(_) => continue,
        };
        for error in state["errors"].as_array().unwrap() {
            seen.errors.push(error.to_string());
        }
        let actions = ["actionStates", "instantActionStates"];
        for action in actions.iter().flat_map(|a| state[a].as_array().unwrap()) {
            let id = action["actionId"].as_str().unwrap();
            // (the stateRequests, s1, s2, …, are not listed)
            if action["actionStatus"] == "FINISHED" && !id.starts_with('s') {
                seen.finished.insert(id.to_string());
            }
        }
        let done = |id: &str| seen.finished.contains(id);
        let driving = state["driving"] == true;
        let last = state["lastNodeId"].as_str().unwrap();
        if state["serialNumber"] == "R-001" {
            // to N1, pick; N2 is shown but not released: R-002 stands there
            if sent.insert("a") {
                let nodes = [
                    node("N0", 0, true, &[]),
                    node("N1", 2, true, &[("pick", "pick")]),
                    node("N2", 4, false, &[("drop", "drop")]),
                ];
                let edges = [edge("N0", "N1", 1, true), edge("N1", "N2", 3, false)];
                order("R-001", "a", 0, json!(nodes), json!(edges));
            }
            // pause it on the way
            if driving && sent.insert("p") {
                instant("R-001", "p", "startPause");
            }
            if state["paused"] == true && done("p") {
                let x = state["mobileRobotPosition"]["x"].as_f64().unwrap();
                match paused {
                    None => paused = Some((x, Instant::now())),
                    Some((at, since)) if since.elapsed() >= Duration::from_secs(1) => {
                        assert!(!driving && x == at, "{state}");
                        if sent.insert("q") {
                            seen.stood = true;
                            instant("R-001", "q", "stopPause");
                        }
                    }
                    Some(_) => {}
                }
            }
            seen.extended |= last == "N2";
            // R-002 gets a second order, to be cancelled on the way
            if done("drop") && sent.insert("b2") {
                let nodes = [
                    node("N3", 0, true, &[]),
                    node("N0", 2, true, &[]),
                    node("N1", 4, true, &[]),
                ];
                let edges = [edge("N3", "N0", 1, true), edge("N0", "N1", 3, true)];
                order("R-002", "b2", 0, json!(nodes), json!(edges));
            }
        } else {
            // out of R-001's way
            if sent.insert("b1") {
                let nodes = [node("N2", 0, true, &[]), node("N3", 2, true, &[])];
                order(
                    "R-002",
                    "b1",
                    0,
                    json!(nodes),
                    json!([edge("N2", "N3", 1, true)]),
                );
            }
            // N2 is free: release it to R-001
            if last == "N3" && sent.insert("a1") {
                let nodes = [
                    node("N1", 2, true, &[("pick", "pick")]),
                    node("N2", 4, true, &[("drop", "drop")]),
                ];
                order(
                    "R-001",
                    "a",
                    1,
                    json!(nodes),
                    json!([edge("N1", "N2", 3, true)]),
                );
            }
            // cancel on the road from N3 to N0. `driving` is also the turn at N3,
            // and no state tells of setting off: ask until one shows it
            if state["orderId"] == "b2" && !sent.contains("c") {
                let y = state["mobileRobotPosition"]["y"].as_f64().unwrap();
                if y < 19.0 {
                    sent.insert("c");
                    instant("R-002", "c", "cancelOrder");
                } else {
                    asked += 1;
                    instant("R-002", &format!("s{asked}"), "stateRequest");
                }
            }
        }
    }
    seen
}

#[test]
fn another_controller_leads_both_robots_through_their_work() {
    let port = broker();
    let (client, mut connection) = Client::new(options("lead", port), 64);
    subscribed(&client, &mut connection, "lead/v3/ACME/+/state");
    let sender = client.clone();
    let listener = std::thread::spawn(move || lead(sender, connection));
    let file = external("mqtt_lead.toml", port, "lead", 200);
    let output = botsim(&[file.to_str().unwrap()]);
    client.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    let seen = listener.join().unwrap();
    assert_eq!(seen.errors, Vec::<String>::new());
    let all = ["c", "drop", "p", "pick", "q"];
    assert_eq!(seen.finished, all.map(String::from).into());
    assert!(seen.stood, "R-001 was not seen to stand while paused");
    assert!(seen.extended, "R-001 did not reach the released horizon");
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["collision_count"], 0, "{json}");
    assert_eq!(json["deadlock_count"], 0, "{json}");
    assert_eq!(json["robots"][0]["last_node_id"], "N2", "{json}");
    // the cancelled order ends at the next node, not at N1
    assert_eq!(json["robots"][1]["last_node_id"], "N0", "{json}");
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
    let ours = format!("{JOBS}\n[mqtt]\nversion = \"2.1\"\n");
    refused(
        "mqtt_ours_21.toml",
        &ours,
        &[],
        "needs fleet = \"external\"",
    );
    // (the test's scenario has a zone set)
    refused(
        "mqtt_zones.toml",
        "[mqtt]\nfleet = \"external\"\n",
        &[],
        "cannot have zone_set",
    );
    refused(
        "mqtt_whose.toml",
        "[mqtt]\nfleet = \"mine\"\n",
        &[],
        "unknown variant",
    );
}

/// What a controller of VDA 5050 2.1 sees and does: topics `v2`, names of 2.1.
#[test]
fn another_controller_speaks_2_1() {
    let port = broker();
    let (client, mut connection) = Client::new(options("two", port), 64);
    subscribed(&client, &mut connection, "two/+/ACME/#");
    let controller = client.clone();
    let listener = std::thread::spawn(move || {
        let order = |id: &str, end: &str| {
            json!({"headerId": 0, "timestamp": "2026-11-20T10:00:00.000Z", "version": "2.1.0",
                "manufacturer": "ACME", "serialNumber": "R-001",
                "orderId": id, "orderUpdateId": 0,
                "nodes": [node("N0", 0, true, &[]), node("N1", 2, true, &[])],
                "edges": [{"edgeId": "N0-N1", "sequenceId": 1, "released": true,
                    "startNodeId": "N0", "endNodeId": end, "actions": []}]})
            .to_string()
        };
        let send = |payload: String| {
            let topic = "two/v2/ACME/R-001/order";
            controller
                .try_publish(topic, QoS::AtMostOnce, false, payload)
                .unwrap();
        };
        let (mut states, mut kinds, mut versions) = (Vec::new(), BTreeSet::new(), BTreeSet::new());
        let (mut online, mut sheet) = (false, Value::Null);
        let (mut garbled, mut wrong, mut asked, mut right) = (false, false, false, false);
        let request = json!({"headerId": 0, "timestamp": "2026-11-20T10:00:00.000Z",
            "version": "2.1.0", "manufacturer": "ACME", "serialNumber": "R-001",
            "actions": [{"actionType": "stateRequest", "actionId": "s", "blockingType": "HARD"}]});
        for event in connection.iter() {
            let p = match event {
                Ok(Event::Incoming(Packet::Publish(p))) => p,
                Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
                Ok(_) => continue,
            };
            let kind = p.topic.rsplit('/').next().unwrap_or_default().to_string();
            // (what the test itself sends)
            if kind == "order" || kind == "instantActions" {
                continue;
            }
            assert!(p.topic.starts_with("two/v2/"), "{}", p.topic);
            let message: Value = serde_json::from_slice(&p.payload).unwrap();
            versions.insert(message["version"].as_str().unwrap().to_string());
            kinds.insert(kind.clone());
            online |= message["connectionState"] == "ONLINE";
            if kind == "factsheet" {
                sheet = message.clone();
            }
            if p.topic == "two/v2/ACME/R-001/state" {
                // first an order that contradicts itself, then an instant action,
                // and when that is over, a good order
                // (a message that is no order at all comes first)
                if !garbled {
                    garbled = true;
                    send("{not json".to_string());
                } else if !wrong
                    && message["errors"][0]["errorReferences"][0]["referenceKey"] == "topic"
                {
                    wrong = true;
                    send(order("bad", "N3"));
                } else if !asked && message["errors"][0]["errorType"] == "validationError" {
                    asked = true;
                    let topic = "two/v2/ACME/R-001/instantActions";
                    controller
                        .try_publish(topic, QoS::AtMostOnce, false, request.to_string())
                        .unwrap();
                } else if !right && message["actionStates"][0]["actionStatus"] == "FINISHED" {
                    right = true;
                    send(order("good", "N1"));
                }
                states.push(message);
            }
        }
        (states, kinds, versions, online, sheet)
    });

    let file = external("mqtt_two.toml", port, "two", 100);
    let text = std::fs::read_to_string(&file).unwrap();
    let text = text.replace(
        "fleet = \"external\"\n",
        "fleet = \"external\"\nversion = \"2.1\"\n",
    );
    std::fs::write(&file, text).unwrap();
    let output = botsim(&[file.to_str().unwrap()]);
    client.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    // (the message that is no order is counted, as with 3.0.1)
    assert!(
        stderr(&output).contains("1 messages from the broker could not be read"),
        "{}",
        stderr(&output)
    );
    let (states, kinds, versions, online, sheet) = listener.join().unwrap();
    assert!(online);
    assert_eq!(versions, ["2.1.0".to_string()].into());
    let expected = ["connection", "factsheet", "state"];
    assert_eq!(kinds, expected.map(String::from).into());
    assert!(
        sheet["physicalParameters"]["speedMax"].is_number(),
        "{sheet}"
    );
    let unread = states
        .iter()
        .find(|s| s["errors"][0].is_object())
        .expect("a warning");
    assert_eq!(unread["errors"][0]["errorLevel"], "WARNING");
    assert_eq!(
        unread["errors"][0]["errorReferences"][0]["referenceValue"],
        "order"
    );
    let warned = states
        .iter()
        .find(|s| s["errors"][0]["errorReferences"][0]["referenceValue"] == "bad")
        .expect("a warning");
    assert_eq!(warned["errors"][0]["errorLevel"], "WARNING");
    assert_eq!(
        warned["errors"][0]["errorReferences"][0]["referenceValue"],
        "bad"
    );
    // the warning goes with the order that is taken
    let last = states.last().unwrap();
    assert_eq!(last["orderId"], "good", "{last}");
    assert_eq!(last["errors"], json!([]), "{last}");
    // and so does the instant action that was over
    assert_eq!(last["actionStates"], json!([]), "{last}");
    assert_eq!(last["lastNodeId"], "N1", "{last}");
    assert!(last["batteryState"].is_object(), "{last}");
}

/// An `[[mqtt.outage]]` cuts one robot's connection and makes it again: the broker
/// sends its last will in between, and the run goes on to its end.
#[test]
fn a_robot_loses_its_connection_for_a_time_and_gets_it_back() {
    let port = broker();
    let (spy, mut connection) = Client::new(options("outage", port), 16);
    subscribed(&spy, &mut connection, "test/v3/ACME/R-001/connection");
    let listener = std::thread::spawn(move || {
        let mut said = Vec::new();
        for event in connection.iter() {
            match event {
                Ok(Event::Incoming(Packet::Publish(p))) => {
                    let m: Value = serde_json::from_slice(&p.payload).unwrap();
                    let state = m["connectionState"].as_str().unwrap().to_string();
                    said.push((Instant::now(), state));
                }
                Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
                Ok(_) => {}
            }
        }
        said
    });

    let mqtt = format!(
        "[mqtt]\nport = {port}\ninterface = \"test\"\nspeed = 20.0\n\n\
         [[mqtt.outage]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 60.0\nlength = 60.0\n"
    );
    let file = scenario("mqtt_outage.toml", &format!("{JOBS}\n{mqtt}"));
    let output = botsim(&[file.to_str().unwrap()]);
    spy.disconnect().unwrap();

    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["collision_count"], 0, "{json}");
    assert!(json["jobs"]["done"].as_u64().unwrap() >= 3, "{json}");
    let said = listener.join().unwrap();
    let states: Vec<&str> = said.iter().map(|(_, s)| s.as_str()).collect();
    assert_eq!(
        states,
        ["ONLINE", "CONNECTION_BROKEN", "ONLINE", "OFFLINE"],
        "{said:?}"
    );
    // (the outage is at 60 s and lasts 60 s of the world, which runs 20 times as
    // fast as real time: about 3 s each, not at the start of the run)
    let gap = |a: usize, b: usize| said[b].0.duration_since(said[a].0).as_secs_f64();
    assert!(gap(0, 1) > 2.0, "cut {} s after the start", gap(0, 1));
    assert!(gap(1, 2) > 2.0, "cut for {} s", gap(1, 2));
}

#[test]
fn a_wrong_outage_is_said() {
    let refused = |file: &str, outage: &str, words: &str| {
        let extra = format!("{JOBS}\n[mqtt]\nport = 1\n\n[[mqtt.outage]]\n{outage}\n");
        let file = scenario(file, &extra);
        let output = botsim(&[file.to_str().unwrap()]);
        assert_eq!(output.status.code(), Some(1), "{words}");
        assert!(stderr(&output).contains(words), "{}", stderr(&output));
    };
    let robot = "manufacturer = \"ACME\"\nserial = \"R-001\"\n";
    refused(
        "mqtt_outage_at.toml",
        &format!("{robot}at = -1.0\nlength = 5.0"),
        "outage",
    );
    refused(
        "mqtt_outage_length.toml",
        &format!("{robot}at = 1.0\nlength = 0.0"),
        "length",
    );
    refused(
        "mqtt_outage_typo.toml",
        &format!("{robot}at = 1.0\nlenght = 5.0"),
        "lenght",
    );
}

/// Another controller's robot that is cut and connected again sends its state at
/// once, not only at the next 30 s.
#[test]
fn a_robot_of_another_controller_sends_its_state_when_it_is_back() {
    let port = broker();
    let (spy, mut connection) = Client::new(options("back", port), 64);
    subscribed(&spy, &mut connection, "back/v3/ACME/R-001/+");
    let listener = std::thread::spawn(move || {
        let mut got = Vec::new();
        for event in connection.iter() {
            match event {
                Ok(Event::Incoming(Packet::Publish(p))) => {
                    let kind = p.topic.rsplit('/').next().unwrap_or_default().to_string();
                    let m: Value = serde_json::from_slice(&p.payload).unwrap();
                    let said = m["connectionState"].as_str().unwrap_or(&kind).to_string();
                    got.push((Instant::now(), said));
                }
                Ok(Event::Outgoing(rumqttc::Outgoing::Disconnect)) | Err(_) => break,
                Ok(_) => {}
            }
        }
        got
    });
    let file = external("mqtt_back.toml", port, "back", 60);
    let mut text = std::fs::read_to_string(&file).unwrap();
    text.push_str(
        "\n[[mqtt.outage]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nat = 20.0\nlength = 20.0\n",
    );
    std::fs::write(&file, text).unwrap();
    let output = botsim(&[file.to_str().unwrap()]);
    spy.disconnect().unwrap();
    assert!(output.status.success(), "{}", stderr(&output));
    let got = listener.join().unwrap();

    let back = got.iter().rposition(|(_, s)| s == "ONLINE").unwrap();
    assert!(back > 0, "{got:?}");
    let next = &got[back + 1];
    assert_eq!(next.1, "state", "{got:?}");
    // (20 s of the world is 1 s of real time; the next heartbeat is 30 s of it away)
    let wait = next.0.duration_since(got[back].0).as_secs_f64();
    assert!(wait < 0.5, "the state came {wait} s after ONLINE");
}

/// `[[mqtt.loss]]` loses single messages of one robot: the run goes on, and the
/// lost ones are counted in a note.
#[test]
fn single_messages_are_lost_and_counted() {
    let port = broker();
    let robot = "manufacturer = \"ACME\"\nserial = \"R-001\"\n";
    let mqtt = format!(
        "[mqtt]\nport = {port}\ninterface = \"loss\"\nspeed = 20.0\n\n\
         [[mqtt.loss]]\n{robot}message = \"state\"\nat = 30.0\ncount = 3\n\n\
         [[mqtt.loss]]\n{robot}message = \"order\"\nat = 100.0\n"
    );
    let file = scenario("mqtt_loss.toml", &format!("{JOBS}\n{mqtt}"));
    let output = botsim(&[file.to_str().unwrap()]);
    assert!(output.status.success(), "{}", stderr(&output));
    // (the three states are always lost; the order only if one is sent after 100 s)
    assert!(
        stderr(&output).contains("messages lost as [[mqtt.loss]] said"),
        "{}",
        stderr(&output)
    );
    let json: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(json["collision_count"], 0, "{json}");
}

#[test]
fn a_wrong_loss_is_said() {
    let refused = |file: &str, loss: &str, words: &str| {
        let extra = format!("{JOBS}\n[mqtt]\nport = 1\n\n[[mqtt.loss]]\n{loss}\n");
        let file = scenario(file, &extra);
        let output = botsim(&[file.to_str().unwrap()]);
        assert_eq!(output.status.code(), Some(1), "{words}");
        assert!(stderr(&output).contains(words), "{}", stderr(&output));
    };
    let robot = "manufacturer = \"ACME\"\nserial = \"R-001\"\n";
    refused(
        "mqtt_loss_at.toml",
        &format!("{robot}message = \"state\"\nat = -1.0"),
        "loss",
    );
    refused(
        "mqtt_loss_count.toml",
        &format!("{robot}message = \"state\"\nat = 1.0\ncount = 0"),
        "count",
    );
    refused(
        "mqtt_loss_kind.toml",
        &format!("{robot}message = \"factsheet\"\nat = 1.0"),
        "factsheet",
    );
}

/// A lost order is sent again when `resend_after` is set: without it the robot
/// never has the order, and the job stays on it.
#[test]
fn a_lost_order_is_sent_again() {
    let run = |resend: &str, file: &str| {
        let port = broker();
        let mqtt = format!(
            "[mqtt]\nport = {port}\ninterface = \"resend\"\nspeed = 20.0\n{resend}\n\
             [[mqtt.loss]]\nmanufacturer = \"ACME\"\nserial = \"R-001\"\nmessage = \"order\"\nat = 0.0\n"
        );
        let file = scenario(file, &format!("{JOBS}\n{mqtt}"));
        let output = botsim(&[file.to_str().unwrap()]);
        assert!(output.status.success(), "{}", stderr(&output));
        let json: Value = serde_json::from_slice(&output.stdout).unwrap();
        let first = json["robots"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["serial_number"] == "R-001")
            .unwrap()["jobs_done"]
            .as_u64()
            .unwrap();
        (first, json)
    };
    let (without, _) = run("", "mqtt_resend_off.toml");
    let (with, json) = run("resend_after = 5.0\n", "mqtt_resend_on.toml");
    assert_eq!(without, 0, "its order was lost and never sent again");
    assert!(with >= 1, "R-001 did {with} jobs {json}");
    assert_eq!(json["collision_count"], 0, "{json}");
}
