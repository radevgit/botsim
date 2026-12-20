//! A RELEASE zone entered along a curved edge (S69): the robot asks for the zone
//! when the path it drives on enters it, not when the straight chord between the
//! two nodes does (the request is made by the path, as the robot drives it).

use std::sync::Arc;

use botsim_link::zone_set::ZoneSet as SiteZoneSet;
use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_sim::actions::ActionTimes;
use botsim_sim::robot::Reception::Accepted;
use botsim_sim::world::World;
use botsim_sim::zone_requests::ZoneRequestTiming::OnRelease;
use botsim_vda::zone_set_of_setup;
use vda5050::factsheet::Factsheet;
use vda5050::order::Order;
use vda5050::zone_set::ZoneSet;
use vdma_lif::Lif;

mod vda_port;
use vda_port::VdaWorld;

const DT: f64 = 0.05;

/// The quarter circle A (0,0) → B (5,5) of radius 5, centre (0,5). Its midpoint is
/// (3.5355, 1.4645); its chord is the line y = x.
const ARC: &str = r#""trajectory":{"degree":2,"controlPoints":[
    {"x":0.0,"y":0.0},{"x":5.0,"y":0.0,"weight":0.7071067811865476},{"x":5.0,"y":5.0}]}"#;

/// A → B along the arc, for robot type ACME X1 only.
fn graph() -> Graph {
    let x1 = r#"[{"manufacturer":"ACME","seriesName":"X1"}]"#;
    let json = format!(
        r#"{{"metaInformation":{{"lifId":"arc","creator":"radevgit","exportTimestamp":"2026-12-01T10:00:00.000Z","lifVersion":"2.0.0"}},
        "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
        "nodes":[
          {{"nodeId":"A","mapId":"M","nodePosition":{{"x":0.0,"y":0.0}},"mobileRobotTypeNodeProperties":[{{"mobileRobotTypes":{x1}}}]}},
          {{"nodeId":"B","mapId":"M","nodePosition":{{"x":5.0,"y":5.0}},"mobileRobotTypeNodeProperties":[{{"mobileRobotTypes":{x1}}}]}}],
        "edges":[
          {{"edgeId":"A-B","startNodeId":"A","endNodeId":"B","mobileRobotTypeEdgeProperties":[
            {{"mobileRobotTypes":{x1},{ARC}}}]}}]}}]}}]}}"#
    );
    let lif: Lif = serde_json::from_str(&json).unwrap();
    Graph::from_lif(&lif).unwrap()
}

fn spec() -> RobotSpec {
    let f: Factsheet =
        serde_json::from_str(include_str!("data/diff_robot.factsheet.json")).unwrap();
    RobotSpec::from_factsheet(&f).unwrap()
}

fn id() -> RobotId {
    RobotId::new("ACME", "R-1")
}

/// One RELEASE zone with these corners (x0, y0) – (x1, y1), in zone set zs1.
fn zone(x0: f64, y0: f64, x1: f64, y1: f64) -> Arc<SiteZoneSet> {
    let set: ZoneSet = serde_json::from_str(&format!(
        r#"{{"mapId":"M","zoneSetId":"zs1","zones":[{{"zoneId":"gate","zoneType":"RELEASE",
        "vertices":[{{"x":{x0},"y":{y0}}},{{"x":{x1},"y":{y0}}},{{"x":{x1},"y":{y1}}},{{"x":{x0},"y":{y1}}}]}}]}}"#
    ))
    .unwrap();
    Arc::new(zone_set_of_setup(&graph(), &set).unwrap())
}

/// R-1 on A, the zone set given, the order A → B with its edge released.
fn request_made(z: Arc<SiteZoneSet>) -> Vec<String> {
    let g = graph();
    let a = g.node_idx("A").unwrap();
    let mut w = World::new(g, DT, 0).unwrap();
    w.set_zones(z);
    w.add_robot(id(), spec(), ActionTimes::new(1.0), a, 0.0)
        .unwrap();
    w.set_zone_request_timing(&id(), OnRelease).unwrap();
    let order: Order = serde_json::from_value(serde_json::json!({
        "headerId": 1, "timestamp": "2026-12-01T10:00:00.000Z", "version": "3.0.1",
        "manufacturer": "ACME", "serialNumber": "R-1", "orderId": "o1", "orderUpdateId": 0,
        "nodes": [
            {"nodeId": "A", "sequenceId": 0, "released": true, "actions": []},
            {"nodeId": "B", "sequenceId": 2, "released": true, "actions": []}],
        "edges": [
            {"edgeId": "A-B", "sequenceId": 1, "released": true, "actions": []}]
    }))
    .unwrap();
    assert_eq!(w.send_order(&order), Ok(Accepted));
    w.zone_requests(&id())
        .unwrap()
        .iter()
        .map(|r| r.zone_id.clone())
        .collect()
}

#[test]
fn a_curved_edge_whose_path_enters_a_zone_its_chord_misses_is_requested() {
    // x 3.2 … 3.9, y 1.0 … 1.9: the arc passes through it (its midpoint is
    // (3.54, 1.46)); the chord y = x does not (it is at y 3.2 … 3.9 there)
    assert_eq!(request_made(zone(3.2, 1.0, 3.9, 1.9)), vec!["gate"]);
}

#[test]
fn a_zone_only_the_chord_reaches_is_not_requested() {
    // x 1.8 … 2.2, y 1.8 … 2.2: the chord passes through it (at (2, 2)); the arc
    // is at y 0.4 … 0.5 there and does not
    assert!(request_made(zone(1.8, 1.8, 2.2, 2.2)).is_empty());
}
