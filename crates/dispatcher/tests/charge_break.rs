//! The charging break: in its hours a free robot below its limit goes to a free
//! charger although a job is waiting; outside them, or with no charger free, it takes
//! the job.

use botsim_dispatcher::{ChargeBreak, ChargePolicy, Dispatcher, Purpose};

mod common;
use common::*;

const LIMITS: ChargePolicy = ChargePolicy {
    low: 25.0,
    high: 80.0,
    critical: 10.0,
};

/// A rig on the line with one charger. The break runs from 2 s to 4 s after midnight;
/// dispatch `n` is at `n` seconds.
fn rig(robots: usize, charger: usize) -> Rig {
    let mut rig = Rig::new(line(&[("charger", charger)]), robots);
    rig.dispatcher.set_charging(LIMITS);
    rig.dispatcher.set_charge_break(ChargeBreak {
        from_ms: 2_000,
        to_ms: 4_000,
        below: 70.0,
    });
    rig
}

/// The purposes and goals of the trips of the `n`th dispatch, a job A → B waiting.
fn nth_dispatch(rig: &mut Rig, n: usize, charge: f64) -> Vec<(usize, Purpose, usize)> {
    for _ in 1..n {
        rig.dispatch(&[busy(A)]);
    }
    rig.jobs(&[job(1, A, B)]);
    rig.dispatch(&[low(A, charge)]);
    rig.script.summary(&rig.graph)
}

#[test]
fn in_the_break_a_robot_below_the_limit_charges_although_a_job_waits() {
    let mut rig = rig(1, E);
    assert_eq!(nth_dispatch(&mut rig, 2, 60.0), [(0, Purpose::Charge, E)]);
    assert_eq!(rig.pending(), [1]);
}

#[test]
fn before_and_after_the_break_it_takes_the_job() {
    for n in [1, 4] {
        let mut rig = rig(1, E);
        assert_eq!(nth_dispatch(&mut rig, n, 60.0), [(0, Purpose::Job, B)]);
        assert!(rig.pending().is_empty());
    }
}

#[test]
fn a_robot_at_the_limit_takes_the_job() {
    let mut rig = rig(1, E);
    assert_eq!(nth_dispatch(&mut rig, 2, 70.0), [(0, Purpose::Job, B)]);
}

#[test]
fn with_no_charger_free_it_takes_the_job() {
    let mut rig = rig(1, E);
    rig.script.held.insert(E, 9);
    assert_eq!(nth_dispatch(&mut rig, 2, 60.0), [(0, Purpose::Job, B)]);
}

/// The one charger goes to the low robot, although the other is nearer to it.
#[test]
fn a_low_robot_comes_first() {
    let mut rig = rig(2, C);
    rig.dispatch(&[busy(A), busy(D)]);
    rig.jobs(&[job(1, D, E)]);
    rig.dispatch(&[low(A, 20.0), low(D, 60.0)]);
    assert_eq!(
        rig.script.summary(&rig.graph),
        [(0, Purpose::Charge, C), (1, Purpose::Job, E)]
    );
}
