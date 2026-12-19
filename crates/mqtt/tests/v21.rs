//! What a robot sends, as VDA 5050 2.1.

use botsim_mqtt::v21;
use serde_json::{Value, json};

/// A 3.0.1 state with something in each part that 2.1 names or values differently.
fn state() -> vda5050::state::State {
    let action = |id: &str, status: &str| json!({"actionId": id, "actionStatus": status});
    let error = |name: &str, level: &str| json!({"errorType": name, "errorLevel": level});
    serde_json::from_value(json!({
        "headerId": 7, "timestamp": "2026-01-01T00:00:00.000Z", "version": "3.0.1",
        "manufacturer": "botsim", "serialNumber": "R-001",
        "orderId": "o", "orderUpdateId": 1, "lastNodeId": "N0", "lastNodeSequenceId": 0,
        "nodeStates": [{"nodeId": "N1", "sequenceId": 2, "released": true,
            "nodePosition": {"x": 1.0, "y": 2.0, "mapId": "m"}}],
        "edgeStates": [{"edgeId": "E0", "sequenceId": 1, "released": true}],
        "mobileRobotPosition": {"x": 1.0, "y": 2.0, "theta": 0.5, "mapId": "m",
            "localized": true},
        "driving": true, "paused": false,
        "actionStates": [action("a", "RETRIABLE")],
        "instantActionStates": [{"actionId": "i", "actionType": "initializePosition",
            "actionStatus": "FINISHED"}],
        "powerSupply": {"stateOfCharge": 80.0, "charging": false},
        "operatingMode": "INTERVENED",
        "errors": [error("UNSUPPORTED_PARAMETER", "CRITICAL"),
            error("BATTERY_EMPTY", "CRITICAL"), error("LOW_BATTERY", "URGENT")],
        "safetyState": {"activeEmergencyStop": "NONE", "fieldViolation": false}
    }))
    .expect("a 3.0.1 state")
}

#[test]
fn a_state_has_the_names_and_values_of_2_1() {
    let said = serde_json::to_value(v21::state(&state())).expect("JSON");
    assert_eq!(said["version"], "2.1.0");
    assert_eq!(said["headerId"], 7);
    assert_eq!(said["agvPosition"]["positionInitialized"], true);
    assert_eq!(said["batteryState"]["batteryCharge"], 80.0);
    assert_eq!(said["safetyState"]["eStop"], "NONE");
    assert_eq!(said["operatingMode"], "MANUAL");
    // instant actions are with the others
    let actions = json!([
        {"actionId": "a", "actionStatus": "FAILED"},
        {"actionId": "i", "actionType": "initPosition", "actionStatus": "FINISHED"}
    ]);
    assert_eq!(said["actionStates"], actions);
    let errors = json!([
        {"errorType": "orderError", "errorLevel": "WARNING"},
        {"errorType": "BATTERY_EMPTY", "errorLevel": "FATAL"},
        {"errorType": "LOW_BATTERY", "errorLevel": "WARNING"}
    ]);
    assert_eq!(said["errors"], errors);
    for gone in ["instantActionStates", "mobileRobotPosition", "powerSupply"] {
        assert_eq!(said.get(gone), None, "{gone}");
    }
    // and 2.1's own types read it
    let read: vda5050::v2::state::State = serde_json::from_value(said).expect("a 2.1 state");
    assert_eq!(read.node_states.len(), 1);
}

#[test]
fn a_connection_keeps_its_state() {
    let message: vda5050::connection::Connection = serde_json::from_value(json!({
        "headerId": 2, "timestamp": "2026-01-01T00:00:00.000Z", "version": "3.0.1",
        "manufacturer": "botsim", "serialNumber": "R-001",
        "connectionState": "CONNECTION_BROKEN"
    }))
    .expect("a 3.0.1 connection");
    let said = serde_json::to_value(v21::connection(&message)).expect("JSON");
    assert_eq!(said["version"], "2.1.0");
    assert_eq!(said["connectionState"], "CONNECTIONBROKEN");
}

/// The factsheets that come with the scenarios.
#[test]
fn the_factsheets_of_the_scenarios_convert() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/robots");
    let mut converted = 0;
    for entry in std::fs::read_dir(folder).expect("the scenarios") {
        let path = entry.expect("an entry").path();
        if !path.to_string_lossy().ends_with(".factsheet.json") {
            continue;
        }
        let text = std::fs::read_to_string(&path).expect("a file");
        let factsheet = serde_json::from_str(&text).expect("a 3.0.1 factsheet");
        let said = v21::factsheet(&factsheet).unwrap_or_else(|e| panic!("{path:?}: {e}"));
        let said: Value = serde_json::to_value(said).expect("JSON");
        assert_eq!(said["version"], "2.1.0");
        assert!(said["physicalParameters"]["speedMax"].is_number());
        assert!(said["protocolLimits"]["timing"]["minStateInterval"].is_number());
        converted += 1;
    }
    assert!(converted >= 5, "{converted}");
}

#[test]
fn a_kinematics_2_1_does_not_know_is_refused() {
    let text = include_str!("../../../scenarios/robots/diff_robot.factsheet.json");
    let mut factsheet: vda5050::factsheet::Factsheet =
        serde_json::from_str(text).expect("a 3.0.1 factsheet");
    factsheet.type_specification.mobile_robot_kinematics = "LEGS".to_string();
    let said = v21::factsheet(&factsheet).expect_err("refused");
    assert!(said.contains("LEGS"), "{said}");
}

/// A 2.1 order: two nodes and the edge between them.
fn order() -> Value {
    let pick = json!({"actionType": "pick", "actionId": "p", "blockingType": "HARD",
        "actionDescription": "take it", "actionParameters": [{"key": "stationType", "value": "rack"}]});
    json!({
        "headerId": 3, "timestamp": "2026-01-01T00:00:00.000Z", "version": "2.1.0",
        "manufacturer": "botsim", "serialNumber": "R-001",
        "orderId": "o", "orderUpdateId": 0,
        "nodes": [
            {"nodeId": "N0", "sequenceId": 0, "released": true, "actions": [],
                "nodePosition": {"x": 0.0, "y": 0.0, "mapId": "m", "allowedDeviationXY": 0.5}},
            {"nodeId": "N1", "sequenceId": 2, "released": true, "actions": [pick]}
        ],
        "edges": [{"edgeId": "E0", "sequenceId": 1, "released": true,
            "startNodeId": "N0", "endNodeId": "N1", "maxSpeed": 1.5,
            "rotationAllowed": false, "actions": []}]
    })
}

fn arrived<T: serde::de::DeserializeOwned>(message: Value) -> T {
    serde_json::from_value(message).expect("a 2.1 message")
}

#[test]
fn an_order_has_the_names_of_3_0_1() {
    let said = serde_json::to_value(v21::order(&arrived(order())).expect("taken")).expect("JSON");
    assert_eq!(said["version"], "3.0.1");
    let edge = &said["edges"][0];
    assert_eq!(edge["maximumSpeed"], 1.5);
    assert_eq!(edge["reachOrientationBeforeEntering"], true);
    assert_eq!(edge.get("startNodeId"), None);
    let deviation = json!({"a": 0.5, "b": 0.5, "theta": 0.0});
    assert_eq!(
        said["nodes"][0]["nodePosition"]["allowedDeviationXY"],
        deviation
    );
    let action = &said["nodes"][1]["actions"][0];
    assert_eq!(action["actionDescriptor"], "take it");
    assert_eq!(action["blockingType"], "HARD");
    assert_eq!(action["actionParameters"][0]["value"], "rack");
}

#[test]
fn an_order_that_contradicts_itself_or_is_not_2_x_is_refused() {
    let mut wrong_end = order();
    wrong_end["edges"][0]["endNodeId"] = json!("N7");
    let said = v21::order(&arrived(wrong_end)).expect_err("refused");
    assert!(said.contains("N7"), "{said}");
    for version in ["1.1.0", "3.0.1"] {
        let mut other = order();
        other["version"] = json!(version);
        let said = v21::order(&arrived(other)).expect_err("refused");
        assert!(said.contains(version), "{said}");
    }
}

#[test]
fn an_order_of_version_2_0_is_taken_too() {
    let mut old = order();
    old["version"] = json!("2.0.0");
    let said = v21::order(&arrived(old)).expect("taken");
    assert_eq!(
        serde_json::to_value(said).expect("JSON")["version"],
        "3.0.1"
    );
}

#[test]
fn instant_actions_get_the_names_and_blocking_type_of_3_0_1() {
    let message = json!({
        "headerId": 4, "timestamp": "2026-01-01T00:00:00.000Z", "version": "2.1.0",
        "manufacturer": "botsim", "serialNumber": "R-001",
        "actions": [
            {"actionType": "cancelOrder", "actionId": "c", "blockingType": "HARD"},
            {"actionType": "initPosition", "actionId": "i", "blockingType": "NONE"}
        ]
    });
    let said = v21::instant_actions(&arrived(message)).expect("taken");
    let said = serde_json::to_value(said).expect("JSON");
    let actions = json!([
        {"actionType": "cancelOrder", "actionId": "c", "blockingType": "NONE"},
        {"actionType": "initializePosition", "actionId": "i", "blockingType": "NONE"}
    ]);
    assert_eq!(said["actions"], actions);
}
