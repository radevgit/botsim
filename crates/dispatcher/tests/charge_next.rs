//! A low robot whose nearest charger cannot be reached from where it stands (a turn
//! it cannot make) still gets a charge trip to the next charger. The distance table
//! that ranks the chargers ignores turn rules, so the nearest one can be out of reach.
//! When every charger it can reach refuses it, it takes jobs (option B) instead.

use botsim_dispatcher::{ChargePolicy, Dispatcher, Purpose, Robot};
use botsim_model::graph::{Graph, GraphStation, NodeIdx};
use botsim_model::spec::Kinematics;
use std::f64::consts::FRAC_PI_2;

mod common;
use common::*;

const LIMITS: ChargePolicy = ChargePolicy {
    low: 25.0,
    high: 80.0,
    critical: 10.0,
};

const BAY: NodeIdx = 0;

/// The bay BAY (0, 10) with robots heading south. Up to four chargers NEAR1..NEAR4 lie
/// east of it, a straight edge each: a robot heading south cannot start east (a turn
/// on the spot), so their routes are refused while their distances are short. With
/// `far`, the charger FAR is down the road south (BAY, F, FAR), 20 m away; F is on the
/// road south of the bay, so a job BAY → F is reachable.
fn turn_graph(near: usize, far: bool) -> Graph {
    let names = ["NEAR1", "NEAR2", "NEAR3", "NEAR4"];
    let ys = [10.0, 11.0, 12.0, 13.0];
    let mut nodes: Vec<(&str, f64, f64)> = vec![("BAY", 0.0, 10.0)];
    for k in 0..near {
        nodes.push((names[k], 4.0, ys[k]));
    }
    nodes.push(("F", 0.0, 0.0));
    nodes.push(("FAR", 0.0, -10.0));
    let mut edges: Vec<(&str, &str)> = Vec::new();
    for &name in names.iter().take(near) {
        edges.push(("BAY", name));
    }
    edges.push(("BAY", "F"));
    edges.push(("F", "FAR"));
    let mut g = graph(&nodes, &edges);
    let mut chargers: Vec<NodeIdx> = (1..=near).collect();
    if far {
        chargers.push(g.node_idx("FAR").unwrap());
    }
    g.stations.push(GraphStation {
        id: "PARK".into(),
        name: None,
        station_type: Some("charger".into()),
        interaction_nodes: chargers,
    });
    g
}

/// A robot on the bay, low, heading south.
fn low_south() -> Robot {
    Robot {
        heading: Some(-FRAC_PI_2),
        ..low(BAY, 20.0)
    }
}

/// The nearest charger cannot be reached (the turn), the next one can: the robot is
/// sent to the next one.
#[test]
fn a_low_robot_whose_nearest_charger_is_out_of_reach_goes_to_the_next() {
    let g = turn_graph(1, true);
    let far = g.node_idx("FAR").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 2);
    rig.dispatch(&[low_south()]);
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(0, Purpose::Charge, far)],
        "no charge trip to the next charger"
    );
}

/// A robot whose three nearest chargers are out of reach gets no trip in the cycle
/// (the search stops after three refusals) and, with FAR still to try, no job.
#[test]
fn the_search_stops_after_three_refusals() {
    let g = turn_graph(4, true);
    let drop = g.node_idx("F").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    rig.dispatcher.set_charging(LIMITS);
    rig.jobs(&[job(1, BAY, drop)]);
    rig.dispatch(&[low_south()]);
    assert!(rig.script.summary(&rig.graph).is_empty());
    assert_eq!(rig.pending(), [1], "FAR is still to be tried: no job yet");
}

/// The refusals stay for the robot's place: the next cycle tries the charger not yet
/// tried, and goes to it.
#[test]
fn the_next_cycle_goes_on_with_the_chargers_not_yet_tried() {
    let g = turn_graph(4, true);
    let far = g.node_idx("FAR").unwrap();
    let drop = g.node_idx("F").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    rig.dispatcher.set_charging(LIMITS);
    rig.jobs(&[job(1, BAY, drop)]);
    rig.dispatch(&[low_south()]);
    assert!(rig.script.summary(&rig.graph).is_empty());
    rig.dispatch(&[low_south()]);
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(0, Purpose::Charge, far)],
        "the second cycle tries the fourth near charger, then FAR"
    );
    assert_eq!(rig.pending(), [1]);
}

/// Option B: every charger the robot can reach refuses it, so no charge trip can start,
/// and it takes the job.
#[test]
fn a_low_robot_with_every_charger_refused_takes_the_job() {
    let g = turn_graph(1, false);
    let drop = g.node_idx("F").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 1);
    rig.jobs(&[job(1, BAY, drop)]);
    rig.dispatch(&[low_south()]);
    assert!(
        rig.script
            .summary(&rig.graph)
            .contains(&(0, Purpose::Job, drop)),
        "the refused robot takes the job: {:?}",
        rig.script.summary(&rig.graph)
    );
    assert!(rig.pending().is_empty());
}

/// Option B, with a reachable charger: the robot goes to charge first and takes no job.
#[test]
fn a_low_robot_with_a_reachable_charger_goes_to_charge_first() {
    let g = turn_graph(1, true);
    let far = g.node_idx("FAR").unwrap();
    let drop = g.node_idx("F").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    rig.dispatcher.set_charging(LIMITS);
    rig.jobs(&[job(1, BAY, drop)]);
    rig.dispatch(&[low_south()]);
    assert_eq!(rig.script.summary(&rig.graph), [(0, Purpose::Charge, far)]);
    assert_eq!(rig.pending(), [1]);
}

/// F1 (zero percent off a charger): the robot takes no job, whether or not a charger
/// refuses it.
#[test]
fn a_robot_at_zero_percent_off_a_charger_takes_no_job() {
    let g = turn_graph(1, false);
    let drop = g.node_idx("F").unwrap();
    let mut rig = Rig::with_kinematics(g, 1, Kinematics::ThreeWheel);
    rig.dispatcher.set_charging(LIMITS);
    rig.jobs(&[job(1, BAY, drop)]);
    let empty = || Robot {
        charge: 0.0,
        ..low_south()
    };
    rig.dispatch(&[empty()]);
    rig.dispatch(&[empty()]);
    assert!(rig.script.summary(&rig.graph).is_empty());
    assert_eq!(rig.pending(), [1]);
}
