//! The energy rule (I1b): a robot takes a job only if its charge covers the way to the
//! pickup, pickup to drop, drop to the nearest charger, the work of the job and the
//! reserve. A robot that does not cover it goes to a charger; after 20 minutes of
//! waiting for one, or when no charger can be reached after the drop, it takes the job
//! anyway (the fallback).
//!
//! The line used here: robot R at 0 m, pickup P at 100 m, drop D at 200 m, charger C
//! at 300 m. The battery holds 1000 Wh and uses 1 Wh per metre, so 0.1 % a metre, with
//! no work. The job needs 100 m + 100 m + 100 m = 30 %, and the reserve is 10 %: the
//! robot needs 40 %.

use botsim_dispatcher::{ChargePolicy, Dispatcher, Purpose, TypeEnergy};
use botsim_model::graph::{Graph, GraphStation, NodeIdx};

mod common;
use common::*;

const LIMITS: ChargePolicy = ChargePolicy {
    low: 25.0,
    high: 80.0,
    critical: 10.0,
};

const BATTERY: TypeEnergy = TypeEnergy {
    capacity_wh: 1000.0,
    drive_wh_per_m: 1.0,
    work_w: 0.0,
    work_seconds: 0.0,
};

const ROBOT: usize = 0;

/// The line R – P – D – C, 100 m apart, with the charger at C. With `to_charger` the
/// edges run both ways. Without it the edges run one way only (R → P → D, and R → C),
/// so no charger can be reached from the drop.
fn energy_graph(to_charger: bool) -> Graph {
    let nodes = [
        ("R", 0.0, 0.0),
        ("P", 0.0, 100.0),
        ("D", 0.0, 200.0),
        ("C", 0.0, 300.0),
    ];
    let mut edges = vec![("R", "P"), ("P", "D")];
    if to_charger {
        edges.extend([("P", "R"), ("D", "P"), ("D", "C"), ("C", "D")]);
    } else {
        edges.push(("R", "C"));
    }
    let mut g = graph(&nodes, &edges);
    g.stations.push(GraphStation {
        id: "PARK".into(),
        name: None,
        station_type: Some("charger".into()),
        interaction_nodes: vec![g.node_idx("C").unwrap()],
    });
    g
}

/// A rig with the energy rule on for the robot type, and the job P → D.
fn rig(to_charger: bool) -> (Rig, NodeIdx, NodeIdx, NodeIdx) {
    let g = energy_graph(to_charger);
    let r = g.node_idx("R").unwrap();
    let p = g.node_idx("P").unwrap();
    let d = g.node_idx("D").unwrap();
    let mut rig = Rig::new(g, 1);
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 1);
    rig.dispatcher.set_energy(10.0, vec![Some(BATTERY)]);
    rig.jobs(&[job(1, p, d)]);
    (rig, r, p, d)
}

/// A robot at 26 % (above the low limit of 25 %) does not cover the job: it goes to the
/// charger and takes no job.
#[test]
fn a_robot_at_26_percent_is_refused_the_long_job_and_goes_to_charge() {
    let (mut rig, r, _, _) = rig(true);
    let c = rig.graph.node_idx("C").unwrap();
    rig.dispatch(&[low(r, 26.0)]);
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(ROBOT, Purpose::Charge, c)]
    );
    assert_eq!(rig.pending(), [1], "the job waits");
    assert_eq!(rig.dispatcher.counts().energy_charge_trips, 1);
    assert_eq!(rig.dispatcher.counts().energy_fallback_jobs, 0);
}

/// C-010: a robot at 25.4 % does not cover the job either, so it goes to charge.
#[test]
fn a_robot_at_25_4_percent_goes_to_charge_not_to_the_job() {
    let (mut rig, r, _, _) = rig(true);
    let c = rig.graph.node_idx("C").unwrap();
    rig.dispatch(&[low(r, 25.4)]);
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(ROBOT, Purpose::Charge, c)]
    );
    assert_eq!(rig.pending(), [1]);
}

/// A robot at 60 % covers the job (40 % needed), so it takes the job and does not
/// charge.
#[test]
fn a_robot_at_60_percent_takes_the_job() {
    let (mut rig, r, _, d) = rig(true);
    rig.dispatch(&[low(r, 60.0)]);
    assert_eq!(rig.script.summary(&rig.graph), [(ROBOT, Purpose::Job, d)]);
    assert!(rig.pending().is_empty());
    assert_eq!(rig.dispatcher.counts().energy_charge_trips, 0);
}

/// A robot at exactly the need (40 %) takes the job; the sum includes the reserve.
#[test]
fn the_reserve_is_counted_in_the_need() {
    let (mut rig, r, _, d) = rig(true);
    rig.dispatch(&[low(r, 40.0)]);
    assert_eq!(rig.script.summary(&rig.graph), [(ROBOT, Purpose::Job, d)]);
}

/// The charger is held by another robot: the robot waits for it, and takes no job in
/// the 20 minutes (1200 dispatches, a second each). At the 1201st it takes the job by
/// the fallback, and that is counted.
#[test]
fn after_20_minutes_of_waiting_the_robot_takes_the_job_by_the_fallback() {
    let (mut rig, r, _, d) = rig(true);
    let c = rig.graph.node_idx("C").unwrap();
    rig.script.held.insert(c, 7);
    for _ in 0..1200 {
        rig.dispatch(&[low(r, 26.0)]);
    }
    assert!(rig.script.summary(&rig.graph).is_empty(), "still waiting");
    assert_eq!(rig.pending(), [1]);
    assert_eq!(rig.dispatcher.counts().energy_fallback_jobs, 0);
    rig.dispatch(&[low(r, 26.0)]);
    assert_eq!(rig.script.summary(&rig.graph), [(ROBOT, Purpose::Job, d)]);
    assert!(rig.pending().is_empty());
    assert_eq!(rig.dispatcher.counts().energy_fallback_jobs, 1);
}

/// No charger can be reached after the drop: the robot at 26 % (short of the 30 % the
/// trip to the pickup and the drop need, with the reserve) takes the job at once by the
/// fallback.
#[test]
fn with_no_charger_after_the_drop_the_robot_takes_the_job_at_once() {
    let (mut rig, r, _, d) = rig(false);
    rig.dispatch(&[low(r, 26.0)]);
    assert_eq!(rig.script.summary(&rig.graph), [(ROBOT, Purpose::Job, d)]);
    assert_eq!(rig.dispatcher.counts().energy_fallback_jobs, 1);
    assert_eq!(rig.dispatcher.counts().energy_charge_trips, 0);
}

/// A type without a battery model keeps the old rules: the robot at 26 % takes the job.
#[test]
fn a_type_without_a_battery_keeps_the_old_rules() {
    let (mut rig, r, _, d) = rig(true);
    rig.dispatcher.set_energy(10.0, vec![None]);
    rig.dispatch(&[low(r, 26.0)]);
    assert_eq!(rig.script.summary(&rig.graph), [(ROBOT, Purpose::Job, d)]);
    assert_eq!(rig.dispatcher.counts().energy_charge_trips, 0);
}

/// Two jobs given in one dispatch: the need of the second is worked out with its own
/// drop, not with the first one's. The line A – B – C – D – E, 10 m apart, the charger
/// at C, 100 Wh, 1 % a metre and a reserve of 10 %. A → B needs 30 %, A → E 70 %.
#[test]
fn each_job_of_a_dispatch_is_checked_with_its_own_drop() {
    let mut rig = Rig::new(line(&[("charger", C)]), 2);
    rig.dispatcher.set_charging(LIMITS);
    let battery = TypeEnergy {
        capacity_wh: 100.0,
        ..BATTERY
    };
    rig.dispatcher.set_energy(10.0, vec![Some(battery)]);
    rig.jobs(&[job(1, A, B), job(2, A, E)]);
    rig.dispatch(&[low(A, 50.0), low(A, 50.0)]);
    assert_eq!(rig.pending(), [2], "50 % does not cover the far job");
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(0, Purpose::Job, B), (1, Purpose::Charge, C)]
    );
}
