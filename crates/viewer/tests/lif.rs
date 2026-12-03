use botsim_viewer::{read_station_kinds, station_kinds};

const LIF: &str = r#"{
  "metaInformation": {"lifId": "test"},
  "origins": [{
    "layouts": [{
      "nodes": [],
      "edges": [],
      "stations": [
        {"stationId": "CH-1", "stationType": "charger", "stationName": "Charger 1",
         "interactionNodeIds": ["N001"]},
        {"stationId": "S-1", "stationType": "shelf", "stationName": "",
         "interactionNodeIds": ["N002", "N003"]},
        {"stationId": "CH-2", "stationType": "charger", "stationName": "Charger 2",
         "interactionNodeIds": ["N002"]}
      ]
    }]
  }]
}"#;

#[test]
fn each_node_of_a_station_is_given_the_station_type_and_name() {
    let kinds = station_kinds(LIF).expect("valid LIF text");
    assert_eq!(
        kinds.get("N001").map(String::as_str),
        Some("charger, Charger 1")
    );
    assert_eq!(kinds.get("N003").map(String::as_str), Some("shelf"));
    assert_eq!(kinds.get("N004"), None, "a node in no station has no kind");
}

#[test]
fn a_node_in_two_stations_keeps_the_first() {
    let kinds = station_kinds(LIF).expect("valid LIF text");
    assert_eq!(kinds.get("N002").map(String::as_str), Some("shelf"));
}

#[test]
fn text_that_is_not_json_is_an_error_and_a_file_without_stations_is_empty() {
    assert!(station_kinds("not json").is_err());
    assert_eq!(station_kinds("{}").expect("valid JSON"), Default::default());
}

#[test]
fn a_recording_without_a_lif_file_next_to_it_has_no_stations() {
    // a folder that does not exist: nothing is read and there is no note
    let (kinds, note) = read_station_kinds(std::path::Path::new(
        "/nonexistent-botsim-viewer-test/run.jsonl",
    ));
    assert!(kinds.is_empty());
    assert_eq!(note, None);
}
