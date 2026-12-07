//! Two idle robots on each other's only route (the reproduction of the fleet freeze): with
//! the idle robots closed no robot has a route for the job, so the route is tried without
//! them and the robot in the way gets the job (the traffic rules order the robots).

use botsim_dispatcher::Purpose;

mod common;
use common::*;

#[test]
fn idle_robots_on_each_others_only_route_do_not_freeze_a_job() {
    // robot 0 at B must pass D (robot 1, idle) to reach the pickup E; robot 1 at D must
    // pass B (robot 0, idle) to reach the drop A. With both closed nothing is given.
    let mut rig = Rig::new(line(&[]), 2);
    rig.jobs(&[job(1, E, A)]);
    rig.dispatch(&[at(B), at(D)]);
    assert_eq!(rig.script.summary(&rig.graph), [(1, Purpose::Job, A)]);
    assert!(rig.pending().is_empty());
}
