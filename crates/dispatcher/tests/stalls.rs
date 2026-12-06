//! A stall that a robot with no task stands on is closed for the routes of the other
//! robots (P1): a trip does not pass it, and a robot that finds no way round gets no
//! place (the parking count goes up, as for a place that is not free).

use botsim_dispatcher::{ChargePolicy, Dispatcher, Purpose};

mod common;
use common::*;

const LIMITS: ChargePolicy = ChargePolicy {
    low: 25.0,
    high: 80.0,
    critical: 10.0,
};

#[test]
fn a_parking_trip_does_not_pass_a_stall_with_a_parked_robot() {
    // robot 1 is parked on D, the stall in front of the free stall E: robot 0 at A
    // cannot get to E without driving over D, so it gets no place
    let mut rig = Rig::new(line(&[("parking", D), ("parking", E)]), 2);
    rig.dispatch(&[at(A), at(D)]);
    assert!(rig.script.given.is_empty());
    assert_eq!(rig.dispatcher.counts().no_free_parking, 1);
}

#[test]
fn a_parking_trip_goes_to_a_free_stall_when_no_stall_is_in_the_way() {
    // the same layout with robot 1 on E: the stall in between is free, so robot 0 goes
    // to D (the nearest free place)
    let mut rig = Rig::new(line(&[("parking", D), ("parking", E)]), 2);
    rig.dispatch(&[at(A), at(E)]);
    assert_eq!(rig.script.summary(&rig.graph), [(0, Purpose::Park, D)]);
}

#[test]
fn a_charging_trip_does_not_pass_a_charger_with_a_robot_on_it() {
    // robot 1 stands on the charger D (not low, no task): robot 0, low, cannot pass it
    // to reach the charger E
    let mut rig = Rig::new(line(&[("charger", D), ("charger", E)]), 2);
    assert_eq!(rig.dispatcher.set_charging(LIMITS), 2);
    rig.dispatch(&[low(A, 20.0), at(D)]);
    assert!(
        rig.script
            .given
            .iter()
            .all(|(r, t)| !(*r == 0 && t.purpose == Purpose::Charge && t.job.drop == E)),
        "robot 0 must not drive over the closed charger D"
    );
}
