//! The steps of one cycle. [`Controller::step`](crate::controller::Controller::step)
//! runs them in a fixed order, the numbers below; the order of the messages of a
//! cycle follows from it. Each step is one function whose arguments are what it
//! reads (`&`) and what it writes (`&mut`), so it cannot use more than it says.
//! Steps 4, 7 and 14, which carry out work robot by robot, take these in two
//! groups, [`Reads`] and [`Writes`].
//!
//! "Rules" are the traffic rules, "desks" the lift and the door desk,
//! "changes" the lists of [`crate::changes`].
//!
//! | # | Step | Reads | Writes |
//! |---|---|---|---|
//! | 1 | [`take_jobs`] | new jobs | dispatcher |
//! | 2 | [`advance_clock`] | time | clock |
//! | 3 | [`take_reports`] | robot reports, clock, site, fixed | reports, changes |
//! | | *until every robot has reported, the cycle ends here (but step 16)* | | |
//! | 4 | [`learn_refusals`] | reports, site, fixed, names | tasks, sent, rules, desks, dispatcher, records, changes, messages |
//! | 5 | [`average_waiting`] | reports, routes, weight | waiting average of the nodes |
//! | 6 | [`rules_cycle_start`] | reports, routes, clock | rules |
//! | 7 | [`carry_on`] | reports, site, fixed, names, weights, waiting average, clock | as step 4 |
//! | 8 | [`stop_charging`] | reports, fixed | dispatcher, sent, messages |
//! | 9 | [`rules_after_releases`] | reports, routes, clock | rules |
//! | 10 | [`devices`] | lift states, reports, tasks | desks, messages |
//! | 11 | [`idle`] | reports, routes | rules |
//! | 12 | [`zone_sets`] | reports, site, fixed | sent, messages |
//! | 13 | [`zone_answers`] | reports, routes, clock, fixed | rules, sent, messages |
//! | 14 | [`dispatch`] | as step 7 | as step 4 |
//! | 15 | [`held_back`] | reports, tasks, desks, rules | (its result) |
//! | 16 | [`reservations`] | whether watched, rules | (its result) |

use botsim_dispatcher::{
    Answer, Blocked, Control, Cycle, Dispatcher, KeepClear, Purpose, Site as DispatchSite,
    StopAction, Task,
};
use botsim_link::device::FromLift;
use botsim_link::ids::{ActionId, OrderId};
use botsim_link::instant::{InstantAction, InstantKind};
use botsim_link::message::{FromRobot, Header, Millis, ToRobot, ToRobotBody};
use botsim_link::response::Response;
use botsim_link::state::{ActionStatus, Error, ErrorKind, ErrorLevel, RequestStatus, State};
use botsim_model::errors::ErrorType;
use botsim_model::graph::{EdgeIdx, Graph, NodeIdx, TypeIdx};
use botsim_model::job::Job;
use botsim_model::reservation::Reservation;
use botsim_model::robot::{RobotId, RobotNo};
use botsim_model::waiting::{HeldBack, WaitReason};
use botsim_router::lift::route_through_waiting_avoiding;
use botsim_router::load::{self, Load};
use botsim_router::route::{Arrival, Mover, blocked_for_target, plan_path};

use crate::changes::Changes;
use crate::controller::{Completed, Records, Rejected, WAIT_AVERAGE_SECONDS, Weights};
use crate::cycle::{Known, Message};
use crate::doors::DoorDesk;
use crate::fleet::{Aside, Cancelling, Fixed, OrderNotes, Outgoing, Reports, Sent, Tasks, Then};
use crate::lifts::{LiftDesk, LiftRobot};
use crate::order_builder::{DROP, OrderHeader, PICK, Plan, build_order_with};
use crate::policy::{ActiveRoute, Ask, Fleet, TrafficPolicy, ZoneWait};
use crate::site::Site;

/// What the steps that carry out work read.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Reads<'a> {
    pub site: &'a Site,
    pub fixed: &'a [Fixed],
    pub names: &'a [RobotId],
    pub reports: &'a Reports,
    pub weights: Weights,
    /// For each node, the waiting average of step 5.
    pub node_wait: &'a [f64],
    /// The controller's clock.
    pub clock: Millis,
    /// The time of the cycle, for the messages.
    pub time: Millis,
}

/// What the steps that carry out work write (and the dispatcher, which step 14
/// calls beside these).
#[derive(Debug)]
pub(crate) struct Writes<'a, P: TrafficPolicy> {
    pub policy: &'a mut P,
    pub lifts: &'a mut LiftDesk,
    pub doors: &'a mut DoorDesk,
    pub tasks: &'a mut Tasks,
    pub sent: &'a mut [Outgoing],
    pub records: &'a mut Records,
    pub changes: &'a mut Changes,
    /// The messages of the cycle.
    pub out: &'a mut Vec<Message>,
}

/// Step 1: the dispatcher takes the new jobs.
pub(crate) fn take_jobs(jobs: Vec<Job>, dispatcher: &mut dyn Dispatcher) {
    for job in jobs {
        dispatcher.add_job(job);
    }
}

/// Step 2: move the clock to `now`; the seconds since the cycle before (none if
/// the time has not gone on).
pub(crate) fn advance_clock(now: Millis, clock: &mut Millis) -> f64 {
    let elapsed = now.seconds_since(*clock);
    *clock = (*clock).max(now);
    elapsed
}

/// Step 3: keep the newest report of each robot, mark and list those that got a
/// new one in this cycle, and note the time each counts (`elapsed`: since the
/// cycle before) and the node it stands on.
pub(crate) fn take_reports(
    inbox: Vec<FromRobot>,
    elapsed: f64,
    clock: Millis,
    site: &Site,
    fixed: &[Fixed],
    reports: &mut Reports,
    changes: &mut Changes,
) {
    let Reports {
        known,
        pace,
        node,
        first,
    } = reports;
    // the reports of the cycle before are no longer new
    for &i in &changes.reported {
        let kept = match first.get_mut(i) {
            Some(kept) => kept.as_mut(),
            None => known.get_mut(i),
        };
        if let Some(kept) = kept {
            kept.new = false;
        }
    }
    changes.reported.clear();
    for report in inbox {
        let no = report.header.robot;
        let i = usize::try_from(no.slot()).unwrap_or(usize::MAX);
        // (a robot the fleet does not have)
        if fixed.get(i).is_none_or(|robot| robot.no != no) {
            continue;
        }
        let new = Known { report, new: true };
        if let Some(kept) = first.get_mut(i) {
            if kept
                .as_ref()
                .is_none_or(|k| not_older(&new.report, &k.report))
            {
                if !kept.as_ref().is_some_and(|k| k.new) {
                    changes.reported.push(i);
                }
                *kept = Some(new);
            }
        } else if let Some(kept) = known.get_mut(i)
            && not_older(&new.report, &kept.report)
        {
            if !kept.new {
                changes.reported.push(i);
            }
            *kept = new;
        }
    }
    changes.reported.sort_unstable();
    for &i in &changes.reported {
        let kept = match first.get(i) {
            Some(kept) => kept.as_ref(),
            None => known.get(i),
        };
        if let Some(kept) = kept {
            node[i] = site.node_of(&kept.report.state);
        }
        let pace = &mut pace[i];
        pace.elapsed = pace.heard.map_or(elapsed, |t| clock.seconds_since(t));
        pace.heard = Some(clock);
    }
    if first.iter().all(Option::is_some) {
        // (every robot has reported; with no robot there is nothing to move)
        known.extend(std::mem::take(first).into_iter().flatten());
    }
}

/// Step 4: take off what the states show as accepted, and act on what they show as
/// refused: a new order is given up at once; for an update, the release and the
/// route it brought are taken back and the order is cancelled (S70).
pub(crate) fn learn_refusals<P: TrafficPolicy>(
    reads: Reads,
    writes: &mut Writes<P>,
    dispatcher: &mut dyn Dispatcher,
) {
    for (i, known) in reads.reports.known.iter().enumerate() {
        if !known.new {
            continue;
        }
        let state = &known.report.state;
        if writes.tasks.get(i).is_some() && is_broken(state) {
            // the robot needs a person and has dropped its order: its jobs go on
            // to other robots
            count_drops(i, state, reads, writes);
            writes.break_down(i, &reads.names[i], dispatcher);
            continue;
        }
        let Some((_, order)) = writes.tasks.get_mut(i) else {
            continue;
        };
        if order.cancelling().is_some() {
            continue;
        }
        order.confirm(state);
        let resends = reads.weights.resend_after > 0.0;
        let Some(reason) = refusal(&reads.site.graph, state, order, resends) else {
            // the states do not show the oldest message for too long: it may have been
            // lost, so what is not shown is sent again, in its order
            let seconds = reads.weights.resend_after;
            if seconds > 0.0
                && order
                    .unconfirmed
                    .front()
                    .is_some_and(|s| reads.time.seconds_since(s.sent_at) >= seconds)
            {
                for sent in &mut order.unconfirmed {
                    if let Some(message) = &sent.message {
                        writes.out.push(message.clone());
                        sent.sent_at = reads.time;
                    }
                }
            }
            continue;
        };
        if order.awaiting_ack() {
            // The robot refused the order: give the job up.
            writes.give_up(i, reason, &reads.names[i], dispatcher);
            continue;
        }
        // the oldest unconfirmed update was not accepted, so neither was what
        // came with it or after it
        let mut sent = std::mem::take(&mut order.unconfirmed);
        if let Some(first) = sent.front() {
            writes
                .tasks
                .set_released(i, first.released_before, writes.changes);
        }
        writes.records.reroutes = writes
            .records
            .reroutes
            .saturating_sub(sent.iter().filter(|s| s.rerouted).count());
        if let Some(plan) = sent.iter_mut().find_map(|s| s.plan_before.take()) {
            writes.tasks.set_plan(i, plan, writes.changes);
            if let Some((route, _)) = writes.tasks.get(i) {
                writes.policy.route_changed(i, &route.route);
            }
        }
        writes.cancel_order(i, reads.fixed[i].no, reads.time, reason);
    }
}

/// Step 5: the waiting average of the nodes (only needed for the route cost, so
/// left alone without a wait weight).
pub(crate) fn average_waiting(
    elapsed: f64,
    wait_weight: f64,
    reports: &Reports,
    routes: &[Option<ActiveRoute>],
    node_wait: &mut [f64],
) {
    if wait_weight > 0.0 {
        let keep = (-elapsed / WAIT_AVERAGE_SECONDS).exp();
        for w in node_wait.iter_mut() {
            *w *= keep;
        }
        for (i, known) in reports.known.iter().enumerate() {
            if routes[i].is_some()
                && known.report.state.is_waiting()
                && let Some(n) = reports.node[i]
            {
                node_wait[n] += 1.0 - keep;
            }
        }
    }
}

/// Step 6: the rules see everyone's progress before the releases.
pub(crate) fn rules_cycle_start<P: TrafficPolicy>(fleet: &Fleet, policy: &mut P) {
    policy.cycle_start(fleet);
}

/// Step 7: for each robot with a new report, release more of its route, or finish
/// its task.
pub(crate) fn carry_on<P: TrafficPolicy>(
    reads: Reads,
    writes: &mut Writes<P>,
    dispatcher: &mut dyn Dispatcher,
    closed: &Blocked,
) {
    for (i, known) in reads.reports.known.iter().enumerate() {
        if known.new {
            carry_on_robot(i, &known.report.state, reads, writes, dispatcher, closed);
        }
    }
}

/// The blocked nodes now (P1, R3): what the dispatcher names from the robots as they are
/// (see [`Dispatcher::blocked_nodes`]).
pub(crate) fn closed_now<P: TrafficPolicy>(
    reads: Reads,
    writes: &Writes<P>,
    dispatcher: &dyn Dispatcher,
) -> Blocked {
    let robots: Vec<botsim_dispatcher::Robot> = (0..reads.reports.known.len())
        .map(|i| dispatch_view(i, reads, writes))
        .collect();
    dispatcher.blocked_nodes(&robots, &waiting_now(reads))
}

/// The waiting places of the keep-clear areas (W1), for the dispatcher's blocked nodes.
fn waiting_now(reads: Reads) -> Vec<NodeIdx> {
    reads
        .site
        .keep_clear
        .as_ref()
        .map_or_else(Vec::new, |k| k.waiting.concat())
}

/// The nodes a new route of the robot that stands on `own` must not pass, as (stalls,
/// transit): the nodes the policy asks to avoid and the closed stalls of the other robots
/// (P1), and the transit nodes of the other robots (R3).
fn avoid_set(
    wish: &std::collections::HashSet<NodeIdx>,
    closed: &Blocked,
    own: Option<NodeIdx>,
) -> (
    std::collections::HashSet<NodeIdx>,
    std::collections::HashSet<NodeIdx>,
) {
    let stalls = wish
        .iter()
        .copied()
        .chain(closed.stalls.iter().copied().filter(|&n| Some(n) != own))
        .collect();
    let transit = closed
        .transit
        .iter()
        .copied()
        .filter(|&n| Some(n) != own)
        .collect();
    (stalls, transit)
}

/// On a trip with several totes a job is done when its tote is dropped: count the
/// jobs whose `drop` the state shows as finished (the id ends in the job's number,
/// see [`crate::order_builder`]).
fn count_drops<P: TrafficPolicy>(i: usize, state: &State, reads: Reads, writes: &mut Writes<P>) {
    let waiting_seconds = writes.tasks.waiting(i);
    let Some((_, order)) = writes.tasks.get_mut(i) else {
        return;
    };
    let assigned = order.assigned;
    for action in &state.actions {
        if action.status == ActionStatus::Finished
            && let Some(job) = picked_job(action.id.as_str(), order.job.id)
            && !order.picked.contains(&job)
        {
            order.picked.push(job);
        }
    }
    let Some(totes) = order.totes.as_mut() else {
        return;
    };
    for action in &state.actions {
        if action.status != ActionStatus::Finished {
            continue;
        }
        let Some(dropped) = dropped_job(action.id.as_str()) else {
            continue;
        };
        if let Some(k) = totes.iter().position(|j| j.id == dropped) {
            writes.records.completed.push(Completed {
                job: totes.remove(k),
                robot: reads.names[i].clone(),
                assigned,
                finished: reads.clock,
                waiting_seconds,
            });
        }
    }
}

/// The job of an action id `pick-<node>-<job>` (on a trip with several totes), or
/// `single` for `pick-<node>` (an order with one job).
fn picked_job(id: &str, single: u64) -> Option<u64> {
    let rest = id.strip_prefix("pick-")?;
    match rest.split_once('-') {
        Some((_, job)) => job.parse().ok(),
        None => Some(single),
    }
}

/// Has the state a FATAL error: a robot that needs a person (a breakdown)?
fn is_broken(state: &State) -> bool {
    state.errors.iter().any(|e| e.level == ErrorLevel::Fatal)
}

/// The job of an action id `drop-<node>-<job>`.
fn dropped_job(id: &str) -> Option<u64> {
    let (_, job) = id.strip_prefix("drop-")?.split_once('-')?;
    job.parse().ok()
}

/// Release more of the route, or finish the job, for robot `i`.
fn carry_on_robot<P: TrafficPolicy>(
    i: usize,
    state: &State,
    reads: Reads,
    writes: &mut Writes<P>,
    dispatcher: &mut dyn Dispatcher,
    closed: &Blocked,
) {
    let elapsed = reads.reports.pace[i].elapsed;
    let robot = &reads.fixed[i];
    count_drops(i, state, reads, writes);
    let Some((route, order)) = writes.tasks.get(i) else {
        return;
    };
    if let Some(cancel) = order.cancelling() {
        // wait until the robot has the cancel (its state lists the action) and
        // has stopped (it brakes to the next node); until then the way it is on
        // stays reserved
        let has_it = state.instant_actions.iter().any(|a| a.id == cancel.action);
        if has_it && !state.driving {
            match cancel.then.clone() {
                Then::GiveUp(reason) => writes.give_up(i, reason, &reads.names[i], dispatcher),
                // the old order is over: the route from the node goes on as a new order
                Then::StepAside(stepped, aside) => {
                    let plan = route.route.clone();
                    let from = route.released_through;
                    let order_id = order.order_id.clone();
                    writes.tasks.uncancel(i, writes.changes);
                    writes.give_back(i, &plan, from, Some(&order_id));
                    send_fresh_order(i, state, reads, writes, dispatcher, stepped, Some(aside));
                }
            }
        }
        return;
    }
    if order.awaiting_ack() {
        return; // not answered yet
    }
    if state.order_id.as_ref() != Some(&order.order_id) {
        return; // the robot has not taken the order yet
    }
    let at = state.last_step() as usize;
    let last = route.route.last();
    // a robot that stepped aside stands on its free node: its job goes on there, as a
    // new order, once the rules let it step back (its task is not ended meanwhile)
    if at == last
        && is_idle(state)
        && let Some(aside) = order.aside.clone()
    {
        if order.unconfirmed.is_empty() && writes.policy.may_step_back(i, aside.back) {
            resume_after_aside(i, state, reads, writes, dispatcher, closed, aside);
        }
        return;
    }

    if at == last && is_idle(state) {
        let Some(ended) = writes.tasks.end(i, writes.changes) else {
            return;
        };
        let order = ended.order;
        writes.policy.route_finished(i, &ended.route.route);
        dispatcher.arrived(i, order.purpose);
        match order.purpose {
            Purpose::Job => {}
            Purpose::Charge => {
                // arrived at the charger: start charging; no job was done
                let id = ActionId::new(format!("charge-{}", order.order_id));
                writes.send_instant(i, robot.no, reads.time, InstantKind::StartCharging, id);
                return;
            }
            // the robot stands on its place now
            Purpose::Park => return,
        }
        // (on a trip with several totes, those not counted at their drop)
        for job in order.unfinished() {
            writes.records.completed.push(Completed {
                job,
                robot: reads.names[i].clone(),
                assigned: order.assigned,
                finished: reads.clock,
                waiting_seconds: ended.waiting_seconds,
            });
        }
        return;
    }

    let from = route.released_through;
    // S32: waiting = standing still with a job, and not busy with an action
    if state.is_waiting() {
        writes.tasks.wait(i, elapsed);
    }

    // A report further along than what is released does not fit what was sent:
    // release() is not asked, no lift or door claimed, no route changed and
    // nothing of the route released. What the robot holds stays held.
    if at > from {
        return;
    }

    // a robot that has to wait for a lift is led into the lay-by beside it (S49)
    let detoured = wait_in_lay_by(i, at, from, &reads, writes, closed);

    // ask the policy how far the route may be released now
    let Some((route, notes)) = writes.tasks.get(i) else {
        return;
    };
    let plan = &route.route;
    let wanted = plan.released_through(at, writes.policy.window());
    // a ride in the window needs its lift (S47)
    let wanted = writes.lifts.window(i, plan, at, from, wanted);
    writes
        .policy
        .claim_limit(i, writes.lifts.claim(i, plan, at, from));
    // so does an edge through a door (S51)
    let wanted = writes.doors.window(i, plan, at, from, wanted);
    let answer = writes.policy.release(&Ask {
        robot: i,
        state,
        route: plan,
        at,
        released_through: from,
        limit: wanted,
        elapsed,
    });
    // (what is released cannot be taken back, and the limit holds)
    let rt = answer.through.min(wanted).max(from);
    writes.doors.settle(i, rt);

    // the policy may ask for another route beyond what is released (S53); and a route
    // that still runs through a closed stall (P1) is re-planned round it, even if the
    // policy asks for nothing: it was planned before the stall was occupied
    let mut other = None;
    // (the step aside made for this release, if any: its job goes on after it)
    let mut aside_now: Option<Aside> = None;
    let own = reads.reports.node[i];
    // a robot with no task (R3) counts only where the route passes it, not where it
    // stops (a route may end there)
    let through_closed = plan.nodes.get(rt..).is_some_and(|ns| {
        ns.iter().enumerate().any(|(k, &n)| {
            let stops = plan.actions.get(rt + k).is_none_or(|a| !a.is_empty());
            Some(n) != own
                && (closed.stalls.contains(&n)
                    || (closed.transit.contains(&n) && !stops && rt + k != plan.last()))
        })
    });
    if answer.reroute.is_some() || through_closed {
        let wish_aside = answer.reroute.as_ref().is_some_and(|w| w.aside);
        let wish_avoid = answer.reroute.map(|w| w.avoid).unwrap_or_default();
        let kind = &reads.site.types[robot.type_idx];
        let pays = pays_areas(kind, notes.purpose, &notes.job);
        let base = if pays {
            &kind.area_cost
        } else {
            &kind.route_cost
        };
        let loaded = loaded_cost(
            base,
            &reads.site.graph,
            &*writes.policy,
            reads.weights,
            reads.node_wait,
            i,
        );
        let mover = match (&loaded, pays) {
            (Some(c), _) => kind.mover_with(c),
            (None, true) => kind.mover_area(),
            (None, false) => kind.mover(),
        };
        let (stalls, transit) = avoid_set(&wish_avoid, closed, own);
        other = reroute(
            &reads.site.graph,
            &stalls,
            &transit,
            writes.lifts,
            writes.doors,
            &mover,
            i,
            plan,
            rt,
        );
        // no route round the nodes: a yield, if the rules ask for one of a robot that
        // stands on the node it was released to
        if other.is_none() && wish_aside && at == from && rt == from {
            let taken = |n: NodeIdx| {
                writes.policy.node_holder(n).is_some_and(|h| {
                    let holder_at = reads.reports.node.get(h).copied().flatten();
                    h != i && keeps(&reads.site.graph, n, holder_at)
                })
            };
            // the roads of the robots that wait to pass here: the next node beyond
            // what is released to them is the one this robot stands on
            let here = plan.nodes.get(at);
            let mut road = WaitedRoad::default();
            for h in (0..reads.fixed.len()).filter(|&h| h != i) {
                let Some((r, _)) = writes.tasks.get(h) else {
                    continue;
                };
                let from = r.released_through;
                if let (Some(nodes), Some(edges)) =
                    (r.route.nodes.get(from + 1..), r.route.edges.get(from..))
                    && nodes.first() == here
                {
                    road.nodes.extend(nodes);
                    road.edges.extend(edges);
                }
            }
            let policy = &*writes.policy;
            let waited = |x: NodeIdx| road.blocked_by(x, |n, e| policy.in_the_way(n, e));
            if let Some((stepped, aside)) = step_aside(
                &reads.site.graph,
                &stalls,
                &transit,
                &waited,
                &taken,
                writes.lifts,
                writes.doors,
                &mover,
                i,
                plan,
                rt,
            ) {
                other = Some(stepped);
                aside_now = Some(step_after(aside, notes.aside.as_ref()));
            } else {
                writes.policy.aside_refused(i);
            }
        }
    }
    // a step aside is a new order from the node the robot stands on: the rules take the
    // old route back first (a route that goes over its own nodes is not taken)
    // (the robot's order is still active, and a new one is refused until it is
    // cancelled: the cancel is sent first, then the new route goes on, see
    // carry_on_robot)
    if let Some(aside) = aside_now.take()
        && let Some(stepped) = other.take()
    {
        let action = ActionId::new(format!("cancel-{}", notes.order_id));
        writes.send_instant(
            i,
            robot.no,
            reads.time,
            InstantKind::CancelOrder { order_id: None },
            action.clone(),
        );
        writes.tasks.cancel(
            i,
            Cancelling {
                then: Then::StepAside(stepped, aside),
                action,
            },
            writes.changes,
        );
        return;
    }
    let changed = detoured || other.is_some();
    if let Some(plan) = other {
        writes.tasks.set_plan(i, plan, writes.changes);
        if let Some((route, _)) = writes.tasks.get(i) {
            writes.policy.route_changed(i, &route.route);
        }
    }

    // one order update for a changed route and for newly released nodes
    if changed || rt > from {
        let Some((route, order)) = writes.tasks.get_mut(i) else {
            return;
        };
        if let Some(aside) = aside_now.take() {
            order.aside = Some(aside);
        }
        order.update_id += 1;
        let sent_to = &mut writes.sent[i];
        let header = OrderHeader {
            robot: robot.no,
            seq: sent_to.order_seq,
            time: reads.time,
            order_id: &order.order_id,
            order_update_id: order.update_id,
        };
        let plan = &route.route;
        let msg = build_order_with(
            &reads.site.graph,
            &header,
            plan,
            from,
            rt,
            orientation_of(reads.site, robot.type_idx),
            Some(layout_type_of(reads.site, robot.type_idx)),
        );
        sent_to.order_seq += 1;
        match msg {
            Some(msg) => {
                let message = Message::Robot(msg);
                writes.out.push(message.clone());
                order.unconfirmed.push_back(
                    note_sent(
                        &reads.site.graph,
                        state,
                        order.update_id,
                        from,
                        changed,
                        plan.edges[from..].to_vec(),
                    )
                    .sent_as(message, reads.time),
                );
                writes.tasks.set_released(i, rt, writes.changes);
                if changed {
                    writes.records.reroutes += 1;
                }
            }
            // no message can be made for the next part or the changed route:
            // give the job up, as for a refused update (S70)
            None => writes.cancel_order(i, robot.no, reads.time, ErrorType::ValidationFailure),
        }
    }
}

/// Step 8: a charging robot that has reached the upper limit stops charging and
/// is free for jobs again.
pub(crate) fn stop_charging(
    time: Millis,
    reports: &Reports,
    fixed: &[Fixed],
    dispatcher: &mut dyn Dispatcher,
    sent: &mut [Outgoing],
    out: &mut Vec<Message>,
) {
    for (i, known) in reports.known.iter().enumerate() {
        if known.new && dispatcher.stop_charging(i, known.report.state.charge) {
            let id = ActionId::new(format!("stop-charge-{}", sent[i].instant_seq));
            let kind = InstantKind::StopCharging;
            send_instant(out, time, fixed[i].no, &mut sent[i], kind, id);
        }
    }
}

/// Step 9: the rules see everyone again after the releases.
pub(crate) fn rules_after_releases<P: TrafficPolicy>(fleet: &Fleet, policy: &mut P) {
    policy.after_releases(fleet);
}

/// Step 10: call, release and send the lifts that robots use (see
/// [`crate::lifts`]), then the doors (see [`crate::doors`]).
#[allow(clippy::too_many_arguments)]
pub(crate) fn devices(
    time: Millis,
    lift_states: &[FromLift],
    reports: &Reports,
    tasks: &Tasks,
    lifts: &mut LiftDesk,
    doors: &mut DoorDesk,
    out: &mut Vec<Message>,
) {
    // the plan index of each robot's last node; `None` for a robot without a job
    let ats: Vec<Option<usize>> = reports
        .known
        .iter()
        .enumerate()
        .map(|(i, known)| {
            let state = &known.report.state;
            tasks
                .get(i)
                .filter(|(_, order)| state.order_id.as_ref() == Some(&order.order_id))
                .map(|_| state.last_step() as usize)
        })
        .collect();
    let robots: Vec<LiftRobot> = ats
        .iter()
        .zip(&reports.known)
        .zip(&reports.node)
        .enumerate()
        .map(|(i, ((&at, known), &node))| LiftRobot {
            at,
            node,
            new: known.new,
            last: at.and_then(|at| tasks.get(i)?.0.route.nodes.get(at).copied()),
        })
        .collect();
    lifts.update(lift_states, &robots, time, out);
    doors.update(&ats, &reports.known, time, out);
}

/// Step 11: the rules hear of every robot without a job and where it stands.
pub(crate) fn idle<P: TrafficPolicy>(
    reports: &Reports,
    routes: &[Option<ActiveRoute>],
    policy: &mut P,
) {
    for (i, (route, node)) in routes.iter().zip(&reports.node).enumerate() {
        if route.is_none()
            && let Some(n) = *node
        {
            policy.idle(i, n);
        }
    }
}

/// Step 12: give every robot the site's zone sets (S62), one after the other: send
/// the `zoneSet` message; when the robot's state shows it (disabled), send the
/// `enableZoneSet` instant action. Each is sent once; the controller reads the
/// answer from the state (which may be old, with a message delay).
pub(crate) fn zone_sets(
    time: Millis,
    site: &Site,
    fixed: &[Fixed],
    reports: &Reports,
    sent: &mut [Outgoing],
    out: &mut Vec<Message>,
) {
    if site.zones.is_empty() {
        return;
    }
    for (i, known) in reports.known.iter().enumerate() {
        if !known.new {
            continue;
        }
        let state = &known.report.state;
        // the first set the robot has not enabled yet, and its place among those sent
        let next = site
            .zones
            .iter()
            .filter(|z| z.send)
            .map(|z| (&z.set, Site::zone_set_enabled(state, &z.set.id)))
            .enumerate()
            .find(|(_, (_, enabled))| *enabled != Some(true));
        let Some((place, (zs, enabled))) = next else {
            continue;
        };
        let no = fixed[i].no;
        let sent = &mut sent[i];
        if enabled.is_none() && sent.zone_sets_sent <= place {
            let body = ToRobotBody::ZoneSet(zs.clone());
            out.push(message(no, sent.zone_set_seq, time, body));
            sent.zone_set_seq += 1;
            sent.zone_sets_sent = place + 1;
        } else if enabled == Some(false) && sent.enables_sent <= place {
            let id = ActionId::new(format!("enable-{}", zs.id));
            let kind = InstantKind::EnableZoneSet {
                zone_set: zs.id.clone(),
            };
            send_instant(out, time, no, sent, kind, id);
            sent.enables_sent = place + 1;
        }
    }
}

/// Step 13: send the rules' answers to the RELEASE zone requests the robots
/// state, and with them those to their corridor requests (`corridor`, see
/// [`crate::swerve_desk`]).
pub(crate) fn zone_answers<P: TrafficPolicy>(
    fleet: &Fleet,
    time: Millis,
    fixed: &[Fixed],
    policy: &mut P,
    corridor: Vec<(usize, Response)>,
    sent: &mut [Outgoing],
    out: &mut Vec<Message>,
) {
    let answers = policy.zone_answers(fleet);
    // one `responses` message per robot
    for (i, (robot, sent)) in fixed.iter().zip(sent).enumerate() {
        let mine: Vec<Response> = answers
            .iter()
            .filter(|a| a.robot == i)
            .map(|a| Response {
                request: a.request_id.clone(),
                grant: a.grant,
                lease_expiry: None,
            })
            .chain(
                corridor
                    .iter()
                    .filter(|(r, _)| *r == i)
                    .map(|(_, response)| response.clone()),
            )
            .collect();
        if mine.is_empty() {
            continue;
        }
        let body = ToRobotBody::Responses(mine);
        out.push(message(robot.no, sent.response_seq, time, body));
        sent.response_seq += 1;
    }
}

/// Step 14: let the dispatcher give out tasks: waiting jobs, and trips to
/// chargers and parking places. It acts through [`Orders`].
pub(crate) fn dispatch<P: TrafficPolicy>(
    elapsed: f64,
    reads: Reads,
    writes: Writes<P>,
    dispatcher: &mut dyn Dispatcher,
) {
    let robots: Vec<botsim_dispatcher::Robot> = (0..reads.reports.known.len())
        .map(|i| dispatch_view(i, reads, &writes))
        .collect();
    let site = DispatchSite {
        graph: &reads.site.graph,
        types: &reads.site.types,
        rides: &reads.site.rides,
    };
    let cycle = Cycle {
        now: reads.clock,
        elapsed,
    };
    let closed = dispatcher.blocked_nodes(&robots, &waiting_now(reads));
    let mut orders = Orders {
        reads,
        writes,
        closed,
    };
    dispatcher.dispatch(&site, &robots, cycle, &mut orders);
}

/// Robot `i` as the dispatcher sees it. Without a new report it is not ready,
/// and one with a task is busy.
fn dispatch_view<P: TrafficPolicy>(
    i: usize,
    reads: Reads,
    writes: &Writes<P>,
) -> botsim_dispatcher::Robot {
    let known = &reads.reports.known[i];
    let state = &known.report.state;
    let work = match writes.tasks.get(i) {
        None => botsim_dispatcher::Work::None,
        Some((route, order))
            if known.new && takes_extension(route, order, i, state, writes.lifts, writes.doors) =>
        {
            let at = state.last_step() as usize;
            let rt = route.released_through;
            botsim_dispatcher::Work::Parking {
                from: route.route.nodes[rt],
                ahead: route.route.edges.get(at..rt).unwrap_or_default().to_vec(),
                arrival: (rt > 0).then(|| route.route.edges[rt - 1]),
            }
        }
        Some(_) => botsim_dispatcher::Work::Busy,
    };
    botsim_dispatcher::Robot {
        type_idx: reads.fixed[i].type_idx,
        node: reads.reports.node[i],
        heading: state.position.as_ref().map(|p| p.theta),
        charge: state.charge,
        ready: known.new && !is_broken(state) && reads.site.zones_ready(state),
        work,
        elapsed: if known.new {
            reads.reports.pace[i].elapsed
        } else {
            0.0
        },
    }
}

/// Step 15: for each robot that stands still on its order: why it is held back,
/// and by whom (see [`botsim_model::waiting`]).
/// - Road released ahead of it and a zone request not granted: the zone, with
///   the robots the policy names.
/// - At the end of its released route, with more to go: the lift or door another
///   robot owns, else the release, with the policy's holder.
pub(crate) fn held_back<P: TrafficPolicy>(
    reports: &Reports,
    tasks: &Tasks,
    lifts: &LiftDesk,
    doors: &DoorDesk,
    policy: &P,
) -> Vec<Option<HeldBack>> {
    reports
        .known
        .iter()
        .enumerate()
        .map(|(i, known)| {
            let state = &known.report.state;
            let (route, order) = tasks.get(i)?;
            if route.cancelling
                || state.order_id.as_ref() != Some(&order.order_id)
                || !state.is_waiting()
            {
                return None;
            }
            let at = state.last_step() as usize;
            let rt = route.released_through;
            let plan = &route.route;
            // a zone the rules say holds it back is the reason; one that they say
            // does not hold it (granted, or none) is no reason at all
            let zone = policy.zone_wait(i, plan, at, rt);
            let free = zone == ZoneWait::Free;
            let (reason, blockers) = if let ZoneWait::Held(holders) = zone {
                (WaitReason::Zone, holders)
            } else if at < rt {
                if free {
                    return None;
                }
                let asks =
                    state.zone_requests.iter().flatten().any(|q| {
                        matches!(q.status, RequestStatus::Requested | RequestStatus::Queued)
                    });
                if !asks {
                    return None;
                }
                (WaitReason::Zone, policy.zone_blockers(i))
            } else if at == rt && rt < plan.last() {
                if let Some(owner) = lifts.held_by(i, plan, rt) {
                    (WaitReason::Lift, vec![owner])
                } else if let Some(owner) = doors.held_by(i, plan, rt) {
                    (WaitReason::Door, vec![owner])
                } else {
                    let holder = policy.blocker(i, plan, rt);
                    (WaitReason::Release, holder.into_iter().collect())
                }
            } else {
                return None;
            };
            Some(HeldBack { reason, blockers })
        })
        .collect()
}

/// Step 16: what is reserved (only if someone watches).
pub(crate) fn reservations<P: TrafficPolicy>(
    watched: bool,
    policy: &P,
) -> Option<Vec<Reservation>> {
    watched.then(|| policy.reservations())
}

/// Do the stops of a trip with several totes fit its route? They are in route order,
/// each at the node of its job's pickup or drop, the first a pick after `pickup_at`
/// edges, the last at the end of the route; every job is picked once and dropped once,
/// later, and the task's job is one of them.
fn stops_fit(graph: &Graph, task: &Task) -> bool {
    // the node after each number of edges (the route connects: checked by the caller)
    let mut nodes = vec![task.from];
    nodes.extend(
        task.edges
            .iter()
            .filter_map(|&e| graph.edges.get(e))
            .map(|e| e.end),
    );
    let mut before = 0;
    // the jobs picked: (id, dropped)
    let mut picked: Vec<(u64, bool)> = Vec::new();
    for stop in &task.stops {
        let id = stop.job.id;
        let node = match stop.action {
            StopAction::Pick => stop.job.pickup,
            StopAction::Drop => stop.job.drop,
        };
        if stop.at < before || nodes.get(stop.at) != Some(&node) {
            return false;
        }
        before = stop.at;
        match (stop.action, picked.iter_mut().find(|(j, _)| *j == id)) {
            (StopAction::Pick, None) => picked.push((id, false)),
            (StopAction::Drop, Some((_, dropped))) if !*dropped => *dropped = true,
            _ => return false,
        }
    }
    task.stops
        .first()
        .is_some_and(|s| s.action == StopAction::Pick && s.at == task.pickup_at)
        && task.stops.last().is_some_and(|s| s.at == task.edges.len())
        && picked.iter().all(|&(_, dropped)| dropped)
        && picked.iter().any(|&(id, _)| id == task.job.id)
}

/// The jobs of a trip with several totes; `None` for a task with one job.
fn totes_of(task: &Task) -> Option<Vec<Job>> {
    (!task.stops.is_empty()).then(|| {
        task.stops
            .iter()
            .filter(|s| s.action == StopAction::Pick)
            .map(|s| s.job)
            .collect()
    })
}

/// What the controller does for the dispatcher during step 14: it answers its
/// questions and carries out its tasks (see [`Control`]).
struct Orders<'a, P: TrafficPolicy> {
    reads: Reads<'a>,
    writes: Writes<'a, P>,
    /// The blocked nodes of this cycle (P1, R3).
    closed: Blocked,
}

impl<P: TrafficPolicy> Orders<'_, P> {
    /// Does the route of `task` start at `from` and connect edge by edge, and, for
    /// a job, lead to its pickup node after `pickup_at` edges and end at its drop
    /// node?
    fn connects(&self, from: NodeIdx, task: &Task) -> bool {
        if task.from != from {
            return false;
        }
        let mut here = from;
        let mut pickup = (task.pickup_at == 0).then_some(from);
        for (k, &e) in task.edges.iter().enumerate() {
            match self.reads.site.graph.edges.get(e) {
                Some(edge) if edge.start == here => here = edge.end,
                _ => return false,
            }
            if k + 1 == task.pickup_at {
                pickup = Some(here);
            }
        }
        if !task.stops.is_empty() {
            return task.purpose == Purpose::Job && stops_fit(&self.reads.site.graph, task);
        }
        task.purpose != Purpose::Job || (pickup == Some(task.job.pickup) && here == task.job.drop)
    }

    /// The route of `task` with its actions.
    fn plan(&self, task: Task) -> Option<Plan> {
        let graph = &self.reads.site.graph;
        match task.purpose {
            Purpose::Job if !task.stops.is_empty() => {
                let stops: Vec<(usize, &str, u64)> = task
                    .stops
                    .iter()
                    .map(|s| {
                        let kind = match s.action {
                            StopAction::Pick => PICK,
                            StopAction::Drop => DROP,
                        };
                        (s.at, kind, s.job.id)
                    })
                    .collect();
                Plan::for_stops(graph, task.from, task.edges, &stops)
            }
            Purpose::Job => Plan::for_edges(graph, task.from, task.edges, task.pickup_at),
            Purpose::Charge | Purpose::Park => Some(Plan::new(graph, task.from, task.edges)),
        }
    }

    /// Place the route of a free robot with the traffic rules and send the order.
    fn assign(
        &mut self,
        i: usize,
        job: Job,
        totes: Option<Vec<Job>>,
        mut plan: Plan,
        purpose: Purpose,
    ) -> Answer {
        let order_id = OrderId::new(format!("{}-{}", order_prefix(purpose), job.id));
        let wanted = plan.released_through(0, self.writes.policy.window());
        let wanted = self.writes.lifts.window(i, &plan, 0, 0, wanted);
        self.writes
            .policy
            .claim_limit(i, self.writes.lifts.claim(i, &plan, 0, 0));
        let wanted = self.writes.doors.window(i, &plan, 0, 0, wanted);
        let answer = self.writes.policy.place(&Ask {
            robot: i,
            state: &self.reads.reports.known[i].report.state,
            route: &plan,
            at: 0,
            released_through: 0,
            limit: wanted,
            elapsed: 0.0,
        });
        let released_through = answer.through.min(wanted);
        self.writes.doors.settle(i, released_through);
        let robot = &self.reads.fixed[i];
        if let Some(wish) = answer.reroute {
            let kind = &self.reads.site.types[robot.type_idx];
            let pays = pays_areas(kind, purpose, &job);
            let loaded = if pays {
                self.area_route_cost(i)
            } else {
                self.route_cost(i)
            };
            let mover = match (&loaded, pays) {
                (Some(c), _) => kind.mover_with(c),
                (None, true) => kind.mover_area(),
                (None, false) => kind.mover(),
            };
            let (stalls, transit) =
                avoid_set(&wish.avoid, &self.closed, self.reads.reports.node[i]);
            if let Some(other) = reroute(
                &self.reads.site.graph,
                &stalls,
                &transit,
                self.writes.lifts,
                self.writes.doors,
                &mover,
                i,
                &plan,
                released_through,
            ) {
                plan = other;
                self.writes.policy.route_changed(i, &plan);
            }
        }
        let sent_to = &mut self.writes.sent[i];
        let header = OrderHeader {
            robot: robot.no,
            seq: sent_to.order_seq,
            time: self.reads.time,
            order_id: &order_id,
            order_update_id: 0,
        };
        let msg = build_order_with(
            &self.reads.site.graph,
            &header,
            &plan,
            0,
            released_through,
            orientation_of(self.reads.site, robot.type_idx),
            Some(layout_type_of(self.reads.site, robot.type_idx)),
        );
        sent_to.order_seq += 1;
        match msg {
            Some(msg) => {
                let message = Message::Robot(msg);
                self.writes.out.push(message.clone());
                let state = &self.reads.reports.known[i].report.state;
                let order = note_sent(
                    &self.reads.site.graph,
                    state,
                    0,
                    0,
                    false,
                    plan.edges.clone(),
                )
                .sent_as(message, self.reads.time);
                let route = ActiveRoute {
                    route: plan,
                    released_through,
                    cancelling: false,
                };
                let mut order = OrderNotes::new(job, purpose, order_id, self.reads.clock, order);
                order.totes = totes;
                self.writes
                    .tasks
                    .begin(i, route, order, self.writes.changes);
                Answer::Taken
            }
            // no message can be made of this route
            None => {
                self.writes.give_back(i, &plan, released_through, None);
                if purpose == Purpose::Job {
                    for job in totes.unwrap_or_else(|| vec![job]) {
                        self.writes.records.rejected.push(Rejected {
                            job,
                            robot: self.reads.names[i].clone(),
                            reason: ErrorType::ValidationFailure,
                        });
                    }
                }
                Answer::Refused
            }
        }
    }
}

impl<P: TrafficPolicy> Control for Orders<'_, P> {
    fn node_holder(&self, node: NodeIdx) -> Option<usize> {
        if node >= self.reads.site.graph.nodes.len() {
            return None;
        }
        self.writes.policy.node_holder(node)
    }

    fn route_cost(&self, robot: usize) -> Option<Vec<f64>> {
        let kind = &self.reads.site.types[self.reads.fixed.get(robot)?.type_idx];
        loaded_cost(
            &kind.route_cost,
            &self.reads.site.graph,
            &*self.writes.policy,
            self.reads.weights,
            self.reads.node_wait,
            robot,
        )
    }

    fn area_route_cost(&self, robot: usize) -> Option<Vec<f64>> {
        let kind = &self.reads.site.types[self.reads.fixed.get(robot)?.type_idx];
        loaded_cost(
            &kind.area_cost,
            &self.reads.site.graph,
            &*self.writes.policy,
            self.reads.weights,
            self.reads.node_wait,
            robot,
        )
    }

    fn keep_clear(&self) -> Option<KeepClear> {
        self.reads.site.keep_clear.clone()
    }

    fn give(&mut self, i: usize, task: Task) -> Answer {
        let Some(known) = self.reads.reports.known.get(i) else {
            return Answer::Invalid;
        };
        let here = self.reads.reports.node.get(i).copied().flatten();
        // (nothing new for a robot without a new report)
        if !known.new || self.writes.tasks.has(i) || !here.is_some_and(|n| self.connects(n, &task))
        {
            return Answer::Invalid;
        }
        let (job, purpose) = (task.job, task.purpose);
        let totes = totes_of(&task);
        match self.plan(task) {
            Some(plan) => self.assign(i, job, totes, plan, purpose),
            None => Answer::Invalid,
        }
    }

    /// An update of the trip's order from the last released node: the released part
    /// as before, then the job. Nothing more is released here; that happens in the
    /// next cycle. The traffic rules are asked first: if they do not take the new
    /// route, nothing is sent or changed but the mark that no further job is offered
    /// on this trip, and the answer is [`Answer::Invalid`], so the job goes on
    /// waiting.
    fn extend(&mut self, i: usize, task: Task) -> Answer {
        let Some(known) = self.reads.reports.known.get(i) else {
            return Answer::Invalid;
        };
        let state = &known.report.state;
        let from = self
            .writes
            .tasks
            .get(i)
            .filter(|_| known.new)
            .filter(|(route, order)| {
                takes_extension(route, order, i, state, self.writes.lifts, self.writes.doors)
            })
            .and_then(|(route, _)| route.route.nodes.get(route.released_through));
        // (a robot does not run the actions of the node an update starts at, so the
        // pickup must lie beyond it)
        if task.purpose != Purpose::Job
            || task.pickup_at == 0
            || !from.is_some_and(|&n| self.connects(n, &task))
        {
            return Answer::Invalid;
        }
        let job = task.job;
        let totes = totes_of(&task);
        let Some(then) = self.plan(task) else {
            return Answer::Invalid;
        };
        let robot = &self.reads.fixed[i];
        let Some((route, order)) = self.writes.tasks.get(i) else {
            return Answer::Invalid;
        };
        let from = route.released_through;
        let plan = route.route.continued(from, then);
        let header = OrderHeader {
            robot: robot.no,
            seq: self.writes.sent[i].order_seq,
            time: self.reads.time,
            order_id: &order.order_id,
            order_update_id: order.update_id + 1,
        };
        let msg = build_order_with(
            &self.reads.site.graph,
            &header,
            &plan,
            from,
            from,
            orientation_of(self.reads.site, robot.type_idx),
            Some(layout_type_of(self.reads.site, robot.type_idx)),
        );
        // the traffic rules are asked before anything is changed
        if msg.is_some() {
            self.writes
                .policy
                .claim_limit(i, self.writes.lifts.claim(i, &plan, from, from));
        }
        if msg.is_some() && !self.writes.policy.extend_route(i, &plan) {
            if let Some((_, order)) = self.writes.tasks.get_mut(i) {
                order.extension_refused = true;
            }
            return Answer::Invalid;
        }
        self.writes.tasks.restart_waiting(i);
        let Some((_, order)) = self.writes.tasks.get_mut(i) else {
            return Answer::Invalid;
        };
        order.job = job;
        order.totes = totes;
        order.purpose = Purpose::Job;
        order.assigned = self.reads.clock;
        order.update_id += 1;
        self.writes.sent[i].order_seq += 1;
        match msg {
            Some(msg) => {
                let message = Message::Robot(msg);
                self.writes.out.push(message.clone());
                let mut update = note_sent(
                    &self.reads.site.graph,
                    state,
                    order.update_id,
                    from,
                    false,
                    plan.edges[from..].to_vec(),
                )
                .sent_as(message, self.reads.time);
                update.plan_before = self.writes.tasks.set_plan(i, plan, self.writes.changes);
                if let Some((_, order)) = self.writes.tasks.get_mut(i) {
                    order.unconfirmed.push_back(update);
                }
                Answer::Taken
            }
            // no message can be made of this route: cancel the order and give the
            // job up, as for any refused update (S70)
            None => {
                self.writes.cancel_order(
                    i,
                    robot.no,
                    self.reads.time,
                    ErrorType::ValidationFailure,
                );
                Answer::Refused
            }
        }
    }

    fn charge_here(&mut self, i: usize, trip: usize) {
        let Some(known) = self.reads.reports.known.get(i) else {
            return;
        };
        if known.new && !self.writes.tasks.has(i) {
            let id = ActionId::new(format!("charge-here-{trip}"));
            let no = self.reads.fixed[i].no;
            self.writes
                .send_instant(i, no, self.reads.time, InstantKind::StartCharging, id);
        }
    }
}

impl<P: TrafficPolicy> Writes<'_, P> {
    /// The order of a task was refused or cannot be sent: give back any lift or
    /// door the robot was given, and tell the policy that the route is gone, with
    /// the id of its order if a message of it was sent (`None` if none was).
    fn give_back(
        &mut self,
        robot: usize,
        plan: &Plan,
        released_through: usize,
        order: Option<&OrderId>,
    ) {
        self.lifts.forget(robot);
        self.doors.forget(robot);
        self.policy
            .route_dropped(robot, plan, released_through, order);
    }

    /// Give up the task of `robot` (`name`), which refused its order or an update
    /// of it with `reason`.
    fn give_up(
        &mut self,
        robot: usize,
        reason: ErrorType,
        name: &RobotId,
        dispatcher: &mut dyn Dispatcher,
    ) {
        let Some(ended) = self.tasks.end(robot, self.changes) else {
            return;
        };
        let order = ended.order;
        self.give_back(
            robot,
            &ended.route.route,
            ended.route.released_through,
            Some(&order.order_id),
        );
        if order.purpose == Purpose::Job {
            // (totes already dropped are done; the others are lost with the order)
            for job in order.unfinished() {
                self.records.rejected.push(Rejected {
                    job,
                    robot: name.clone(),
                    reason,
                });
            }
        }
        dispatcher.given_up(robot, order.purpose);
    }

    /// The robot `robot` (`name`) reports a FATAL error and has dropped its order:
    /// end its task and give back its route. The jobs whose tote it has not picked
    /// up go back to the dispatcher for other robots; one it carries is lost with
    /// the robot and recorded as rejected.
    fn break_down(&mut self, robot: usize, name: &RobotId, dispatcher: &mut dyn Dispatcher) {
        let Some(ended) = self.tasks.end(robot, self.changes) else {
            return;
        };
        let order = ended.order;
        self.give_back(
            robot,
            &ended.route.route,
            ended.route.released_through,
            Some(&order.order_id),
        );
        if order.purpose == Purpose::Job {
            for job in order.unfinished() {
                if order.picked.contains(&job.id) {
                    self.records.rejected.push(Rejected {
                        job,
                        robot: name.clone(),
                        reason: ErrorType::MobileRobotNotAvailable,
                    });
                } else {
                    dispatcher.add_job(job);
                }
            }
        }
        dispatcher.given_up(robot, order.purpose);
    }

    /// The robot refused an update of its order: tell it to cancel the order (it
    /// brakes to the next node and stops), and note that the job is to be given up
    /// once it has stopped (see [`OrderNotes::cancelling`]).
    fn cancel_order(&mut self, robot: usize, no: RobotNo, time: Millis, reason: ErrorType) {
        let Some((_, order)) = self.tasks.get(robot) else {
            return;
        };
        let action = ActionId::new(format!("cancel-{}", order.order_id));
        let kind = InstantKind::CancelOrder { order_id: None };
        self.send_instant(robot, no, time, kind, action.clone());
        self.tasks.cancel(
            robot,
            Cancelling {
                then: Then::GiveUp(reason),
                action,
            },
            self.changes,
        );
    }

    /// Send one instant action to `robot`, whose number in the messages is `no`.
    fn send_instant(
        &mut self,
        robot: usize,
        no: RobotNo,
        time: Millis,
        kind: InstantKind,
        id: ActionId,
    ) {
        send_instant(self.out, time, no, &mut self.sent[robot], kind, id);
    }
}

/// A message to the robot `no`, as the `seq`-th of its kind.
fn message(no: RobotNo, seq: u32, time: Millis, body: ToRobotBody) -> Message {
    let header = Header {
        robot: no,
        seq,
        time,
    };
    Message::Robot(ToRobot { header, body })
}

/// Send one instant action to the robot `no`, to which `sent` has been sent.
fn send_instant(
    out: &mut Vec<Message>,
    time: Millis,
    no: RobotNo,
    sent: &mut Outgoing,
    kind: InstantKind,
    id: ActionId,
) {
    let body = ToRobotBody::InstantActions(vec![InstantAction { id, kind }]);
    out.push(message(no, sent.instant_seq, time, body));
    sent.instant_seq += 1;
}

/// The start of the order id of a task.
fn order_prefix(purpose: Purpose) -> &'static str {
    match purpose {
        Purpose::Job => "job",
        Purpose::Charge => "charge",
        Purpose::Park => "park",
    }
}

/// For an omnidirectional type, its number in the layout: the orders to its
/// robots get the layout's edge orientations by it.
fn orientation_of(site: &Site, type_idx: usize) -> Option<TypeIdx> {
    site.types[type_idx]
        .omnidirectional
        .then(|| layout_type_of(site, type_idx))
}

/// The number by which the layout knows a robot type: the orders to its robots
/// get their corridors by it.
fn layout_type_of(site: &Site, type_idx: usize) -> TypeIdx {
    site.types[type_idx].robot_type
}

/// Is `report` at least as new as `kept`, another report of the same robot? By
/// the time in the header, then its sequence number.
fn not_older(report: &FromRobot, kept: &FromRobot) -> bool {
    (report.header.time, report.header.seq) >= (kept.header.time, kept.header.seq)
}

/// Can the trip to a parking place that robot `i` is on take a job now (S144)? Its
/// order is answered and shown by the robot, it is not being cancelled, the traffic
/// rules have not refused a job on it, and the robot owns no lift or door (those
/// claims depend on the route).
fn takes_extension(
    route: &ActiveRoute,
    order: &OrderNotes,
    i: usize,
    state: &State,
    lifts: &LiftDesk,
    doors: &DoorDesk,
) -> bool {
    order.purpose == Purpose::Park
        && !route.cancelling
        && !order.awaiting_ack()
        && !order.extension_refused
        && state.order_id.as_ref() == Some(&order.order_id)
        && !lifts.owns(i)
        && !doors.owns(i)
}

/// The note on an order or update that names `edges`, made when the robot reports
/// `state`.
fn note_sent(
    graph: &Graph,
    state: &State,
    update_id: u32,
    released_before: usize,
    rerouted: bool,
    edges: Vec<EdgeIdx>,
) -> Sent {
    let orientation_errors = orientation_errors(graph, state, &edges);
    Sent {
        update_id,
        released_before,
        plan_before: None,
        rerouted,
        edges,
        orientation_errors,
        message: None,
        sent_at: Millis(0),
    }
}

/// Is this an `ORIENTATION_UNREACHABLE` error that names one of `edges`?
fn names_orientation(graph: &Graph, error: &Error, edges: &[EdgeIdx]) -> bool {
    error.kind == ErrorKind::Predefined(ErrorType::OrientationUnreachable)
        && error.references.iter().any(|(key, value)| {
            &**key == "edgeId"
                && edges
                    .iter()
                    .any(|&e| graph.edges.get(e).is_some_and(|e| *e.id == **value))
        })
}

/// How many errors of `state` say that an orientation on one of `edges` cannot be
/// taken.
fn orientation_errors(graph: &Graph, state: &State, edges: &[EdgeIdx]) -> usize {
    state
        .errors
        .iter()
        .filter(|e| names_orientation(graph, e, edges))
        .count()
}

/// The error type of an error in `state` that says the robot has refused an order
/// or update of `order` not yet confirmed: an error that names the order (VDA 5050
/// puts the `orderId` in the references), or a new `ORIENTATION_UNREACHABLE` error
/// for an edge sent (it names only the edge).
fn refusal(graph: &Graph, state: &State, order: &OrderNotes, resends: bool) -> Option<ErrorType> {
    if order.unconfirmed.is_empty() {
        return None;
    }
    // where messages are sent again, a robot that answers that it has this one (or a
    // later one) already has refused nothing
    let has_it = |e: &Error| {
        resends
            && matches!(
                e.kind,
                ErrorKind::Predefined(
                    ErrorType::SameOrderUpdateId | ErrorType::OutdatedOrderUpdate
                )
            )
    };
    let error = state.errors.iter().filter(|e| !has_it(e)).find(|e| {
        e.references
            .iter()
            .any(|(key, value)| &**key == "orderId" && &**value == order.order_id.as_str())
            || order.unconfirmed.iter().any(|s| {
                names_orientation(graph, e, &s.edges)
                    && orientation_errors(graph, state, &s.edges) > s.orientation_errors
            })
    })?;
    Some(match error.kind {
        ErrorKind::Predefined(t) => t,
        ErrorKind::Other(_) => ErrorType::ValidationFailure,
    })
}

/// The route cost of every edge for `robot`, with the penalties of
/// [`load::loaded_cost`]: this says to the router which edges and nodes the policy
/// gives to other robots. `None` if both weights are 0.
/// Whether a trip of this purpose pays the route areas (A1): a parking trip does, a
/// charging trip does not, and a job does unless its pickup or drop is in an area (then
/// its routes pay nothing, as a re-route of it is not split by leg here).
fn pays_areas(kind: &botsim_router::types::TypeRouting, purpose: Purpose, job: &Job) -> bool {
    match purpose {
        Purpose::Job => !(kind.in_area(job.pickup) || kind.in_area(job.drop)),
        Purpose::Park => true,
        Purpose::Charge => false,
    }
}

fn loaded_cost<P: TrafficPolicy>(
    cost: &[f64],
    graph: &Graph,
    policy: &P,
    weights: Weights,
    node_wait: &[f64],
    robot: usize,
) -> Option<Vec<f64>> {
    let other = |h: Option<usize>| h.is_some_and(|h| h != robot);
    // (who holds what matters only with a load weight)
    let (edge_held, node_held): (Vec<bool>, Vec<bool>) = if weights.load > 0.0 {
        (
            (0..graph.edges.len())
                .map(|e| other(policy.edge_holder(e)))
                .collect(),
            (0..graph.nodes.len())
                .map(|n| other(policy.node_holder(n)))
                .collect(),
        )
    } else {
        Default::default()
    };
    load::loaded_cost(
        graph,
        cost,
        &Load {
            load_weight: weights.load,
            wait_weight: weights.wait,
            edge_held: &edge_held,
            node_held: &node_held,
            node_wait,
        },
    )
}

/// A new route for the rest of the job of `robot`, which stands at plan node `at`
/// at the end of its released route: it goes to the same places (the nodes of the
/// rest of the plan that have actions, and the last node) and does the same
/// actions, but **does not enter a node in `blocked`** (the policy's wish: the
/// baseline names the nodes other robots hold). `None` if there is no such route, if
/// the route would change nothing, or if the job uses a lift or a door (those have
/// their own rules and claims that depend on the route).
#[allow(clippy::too_many_arguments)]
fn reroute(
    graph: &Graph,
    stalls: &std::collections::HashSet<NodeIdx>,
    transit: &std::collections::HashSet<NodeIdx>,
    lifts: &LiftDesk,
    doors: &DoorDesk,
    mover: &Mover,
    robot: usize,
    plan: &Plan,
    at: usize,
) -> Option<Plan> {
    let special = |e| lifts.is_ride(e) || doors.is_guarded(e);
    if lifts.owns(robot) || doors.owns(robot) || plan.edges[at..].iter().any(|&e| special(e)) {
        return None;
    }
    // no lift ride and no door; the edges the robot's type may drive (S55) and the
    // turns it can make (S73) are in `mover`
    let mut nodes = plan.nodes[..=at].to_vec();
    let mut edges = plan.edges[..at].to_vec();
    let mut actions = plan.actions[..=at].to_vec();
    let mut here = plan.nodes[at];
    // how the robot arrives at `here`: by the edge it has driven (not known at the
    // very start)
    let mut arrival = if at > 0 {
        Arrival::Edge(plan.edges[at - 1])
    } else {
        Arrival::Free
    };
    for j in at + 1..=plan.last() {
        if j != plan.last() && plan.actions[j].is_empty() {
            continue; // not a place the job needs to stop at
        }
        let target = plan.nodes[j];
        let blocked = blocked_for_target(stalls, transit, target);
        for e in plan_path(graph, mover, arrival, here, target, &blocked, special)? {
            edges.push(e);
            nodes.push(graph.edges[e].end);
            actions.push(Vec::new());
            arrival = Arrival::Edge(e);
        }
        // (there is at least the node the robot stands on)
        actions.last_mut()?.extend(plan.actions[j].iter().cloned());
        here = target;
    }
    (edges != plan.edges).then_some(Plan {
        nodes,
        edges,
        actions,
    })
}

/// Leads the route of robot `i`, at plan node `at` and released up to `from`, into the
/// lay-by it is to wait in for a lift, and back ([`LiftDesk::wants_lay_by`]). `true` if
/// the plan was changed.
fn wait_in_lay_by<P: TrafficPolicy>(
    i: usize,
    at: usize,
    from: usize,
    reads: &Reads,
    writes: &mut Writes<'_, P>,
    closed: &Blocked,
) -> bool {
    let Some((route, order)) = writes.tasks.get(i) else {
        return false;
    };
    let Some((lay_by, entrance)) = writes.lifts.wants_lay_by(i, &route.route, at) else {
        return false;
    };
    let kind = &reads.site.types[reads.fixed[i].type_idx];
    let mover = if pays_areas(kind, order.purpose, &order.job) {
        kind.mover_area()
    } else {
        kind.mover()
    };
    let none = std::collections::HashSet::new();
    let (stalls, transit) = avoid_set(&none, closed, reads.reports.node[i]);
    let Some(plan) = via_lay_by(
        &reads.site.graph,
        &stalls,
        &transit,
        writes.lifts,
        &mover,
        &route.route,
        from,
        lay_by,
        entrance,
    ) else {
        return false;
    };
    writes.tasks.set_plan(i, plan, writes.changes);
    if let Some((route, _)) = writes.tasks.get(i) {
        writes.policy.route_changed(i, &route.route);
    }
    true
}

/// `plan` led to `lay_by` and back before the lift entrance at plan index `entrance`:
/// from the last node before it that the job stops at, or from `from`, the node the
/// robot is released to, if there is none. `None` if it cannot get there and back.
#[allow(clippy::too_many_arguments)]
fn via_lay_by(
    graph: &Graph,
    stalls: &std::collections::HashSet<NodeIdx>,
    transit: &std::collections::HashSet<NodeIdx>,
    lifts: &LiftDesk,
    mover: &Mover,
    plan: &Plan,
    from: usize,
    lay_by: NodeIdx,
    entrance: usize,
) -> Option<Plan> {
    let from = (from + 1..entrance)
        .rev()
        .find(|&j| plan.actions.get(j).is_some_and(|a| !a.is_empty()))
        .unwrap_or(from);
    let arrival = match from.checked_sub(1).and_then(|k| plan.edges.get(k)) {
        Some(&e) => Arrival::Edge(e),
        None => Arrival::Free,
    };
    let leg = |a: NodeIdx, arrival, b: NodeIdx| {
        let blocked = blocked_for_target(stalls, transit, b);
        plan_path(graph, mover, arrival, a, b, &blocked, |e| lifts.is_ride(e))
    };
    let out = leg(*plan.nodes.get(from)?, arrival, lay_by)?;
    let there = out.last().map_or(arrival, |&e| Arrival::Edge(e));
    let back = leg(lay_by, there, *plan.nodes.get(entrance)?)?;

    let mut edges = plan.edges.get(..from)?.to_vec();
    edges.extend(out);
    edges.extend(back);
    let mut nodes = plan.nodes.get(..=from)?.to_vec();
    nodes.extend(edges.get(from..)?.iter().map(|&e| graph.edges[e].end));
    let mut actions = plan.actions.get(..=from)?.to_vec();
    actions.resize(nodes.len(), Vec::new());
    // (what the job does at the entrance stays there)
    actions.last_mut()?.clone_from(plan.actions.get(entrance)?);

    edges.extend_from_slice(plan.edges.get(entrance..)?);
    nodes.extend_from_slice(plan.nodes.get(entrance + 1..)?);
    actions.extend_from_slice(plan.actions.get(entrance + 1..)?);
    Some(Plan {
        nodes,
        edges,
        actions,
    })
}

/// How many nodes a robot that steps aside looks through, counted from its own node, for a
/// free one.
const ASIDE_SEARCH: usize = 12;

/// Does another robot keep `node`, which it holds and whose last reached node is
/// `holder_at`? It does if it stands on it, or if the node is a dead end: a held dead end
/// is gone into to stop there. A node it only passes it will have left.
fn keeps(graph: &Graph, node: NodeIdx, holder_at: Option<NodeIdx>) -> bool {
    let mut neighbours = graph.edges.iter().filter_map(|e| {
        if e.start == node {
            Some(e.end)
        } else if e.end == node {
            Some(e.start)
        } else {
            None
        }
    });
    let first = neighbours.next();
    holder_at == Some(node) || neighbours.all(|n| Some(n) == first)
}

/// The step aside `next` of a robot whose job had the step `before` in progress, if
/// any: a robot that is stepping aside already may step again, and what its job has
/// still to do is as before the first step.
fn step_after(next: Aside, before: Option<&Aside>) -> Aside {
    Aside {
        back: next.back,
        rest: before.map_or(next.rest, |a| a.rest.clone()),
    }
}

/// The roads of the robots that wait to pass a robot that steps aside: the nodes and
/// edges beyond what is released to them.
#[derive(Debug, Default)]
struct WaitedRoad {
    nodes: std::collections::HashSet<NodeIdx>,
    edges: std::collections::HashSet<EdgeIdx>,
}

impl WaitedRoad {
    /// Would a robot standing on `x` be in the way of these roads: is `x` one of their
    /// nodes, or in the way of one of their edges, as `in_the_way` says (the traffic
    /// rules: [`TrafficPolicy::in_the_way`])?
    fn blocked_by(&self, x: NodeIdx, in_the_way: impl Fn(NodeIdx, EdgeIdx) -> bool) -> bool {
        self.nodes.contains(&x) || self.edges.iter().any(|&e| in_the_way(x, e))
    }
}

/// The plan of a step aside (a yield) of robot `robot`, which stands on node `at` of
/// `plan`, the node it was released to: its route goes to a free neighbour of that node
/// (one that the plan does not pass, that `stalls` and `transit` do not hold, where a
/// robot would not be in the way of a robot waiting to pass, as `waited` says, and that
/// is reached over no node another robot keeps, as `taken` says), and
/// ends there. What the job still does is kept in the [`Aside`] (see
/// [`OrderNotes::aside`]). `None` if there is no such neighbour, or the robot has a lift
/// or a door now. The step itself goes through neither; the rest of the job may.
#[allow(clippy::too_many_arguments)]
fn step_aside(
    graph: &Graph,
    stalls: &std::collections::HashSet<NodeIdx>,
    transit: &std::collections::HashSet<NodeIdx>,
    waited: &dyn Fn(NodeIdx) -> bool,
    taken: &dyn Fn(NodeIdx) -> bool,
    lifts: &LiftDesk,
    doors: &DoorDesk,
    mover: &Mover,
    robot: usize,
    plan: &Plan,
    at: usize,
) -> Option<(Plan, Aside)> {
    let special = |e| lifts.is_ride(e) || doors.is_guarded(e);
    if lifts.owns(robot)
        || doors.owns(robot)
        || at >= plan.last()
        || !plan.actions.get(at)?.is_empty()
    {
        return None;
    }
    let here = *plan.nodes.get(at)?;
    let arrival = match at.checked_sub(1).and_then(|k| plan.edges.get(k)) {
        Some(&e) => Arrival::Edge(e),
        None => Arrival::Free,
    };
    // a node next to one the others need is not free: the rules would not take it
    // (the robot's own node is no stall for it: it leaves that node)
    let near_stall = |x: NodeIdx| {
        graph
            .edges
            .iter()
            .any(|e| e.start == x && e.end != here && stalls.contains(&e.end))
    };
    // the nearest free nodes first, by the number of edges from the robot's node
    let mut order = vec![here];
    let mut seen = std::collections::HashSet::from([here]);
    let mut at_step = 0;
    let mut candidates = Vec::new();
    while let Some(&node) = order.get(at_step) {
        at_step += 1;
        if at_step > ASIDE_SEARCH {
            break;
        }
        for edge in graph.edges.iter().filter(|e| e.start == node) {
            if seen.insert(edge.end) {
                order.push(edge.end);
                candidates.push(edge.end);
            }
        }
    }
    // a node the rest of the route passes is not aside: a robot that stood there would
    // stand in the way of those that follow it (a one-way lane)
    let ahead = plan.nodes.get(at + 1..)?;
    for x in candidates {
        if ahead.contains(&x) || stalls.contains(&x) || transit.contains(&x) || near_stall(x) {
            continue;
        }
        // on the road of a robot that waits to pass, or beside it in its way, this robot
        // would end up waiting for the one that waits for it
        if waited(x) {
            continue;
        }
        let blocked = blocked_for_target(stalls, transit, x);
        let Some(out) = plan_path(graph, mover, arrival, here, x, &blocked, special) else {
            continue;
        };
        // a robot sent to a node it cannot reach (a dead end another stands in) would wait
        // at its mouth, shut the other in, and could not step aside again
        if out.iter().any(|&f| taken(graph.edges[f].end)) {
            continue;
        }
        // the new route starts where the robot stands
        let mut nodes = vec![here];
        let mut edges = Vec::new();
        let mut actions = vec![Vec::new()];
        for &f in &out {
            edges.push(f);
            nodes.push(graph.edges[f].end);
            actions.push(Vec::new());
        }
        let rest = (at + 1..=plan.last())
            .filter(|&j| j == plan.last() || !plan.actions[j].is_empty())
            .map(|j| (plan.nodes[j], plan.actions[j].clone()))
            .collect();
        let aside = Aside { back: here, rest };
        return Some((
            Plan {
                nodes,
                edges,
                actions,
            },
            aside,
        ));
    }
    None
}

/// Order 2 of a step aside: the robot stands on the node it stepped to, its first order has
/// ended there, and the rest of the job goes on from it as a new order. The rules take the
/// old route back and are asked afresh for the new one. The task is kept meanwhile, so the
/// job is neither counted nor given up. If no way on is found yet, the robot waits there.
#[allow(clippy::too_many_arguments)]
fn resume_after_aside<P: TrafficPolicy>(
    i: usize,
    state: &State,
    reads: Reads,
    writes: &mut Writes<P>,
    dispatcher: &mut dyn Dispatcher,
    closed: &Blocked,
    aside: Aside,
) {
    let Some((route, order)) = writes.tasks.get(i) else {
        return;
    };
    let Some(&start) = route.route.nodes.last() else {
        return;
    };
    let graph = &reads.site.graph;
    let kind = &reads.site.types[reads.fixed[i].type_idx];
    let pays = pays_areas(kind, order.purpose, &order.job);
    let mover = if pays {
        kind.mover_area()
    } else {
        kind.mover()
    };
    let own = reads.reports.node[i];
    let none = std::collections::HashSet::new();
    let (stalls, transit) = avoid_set(&none, closed, own);
    let mut nodes = vec![start];
    let mut edges = Vec::new();
    let mut actions = vec![Vec::new()];
    let mut here = start;
    let mut arrival = match route.route.edges.last() {
        Some(&e) => Arrival::Edge(e),
        None => Arrival::Free,
    };
    for (target, acts) in &aside.rest {
        // (as a first route: through doors, and straight to lifts)
        let Some(path) = route_through_waiting_avoiding(
            graph,
            &mover,
            writes.lifts.route_rides(),
            arrival,
            here,
            *target,
            &stalls,
            &transit,
        ) else {
            return;
        };
        for e in path {
            edges.push(e);
            nodes.push(graph.edges[e].end);
            actions.push(Vec::new());
            arrival = Arrival::Edge(e);
        }
        if let Some(stop) = actions.last_mut() {
            stop.extend(acts.iter().cloned());
        }
        here = *target;
    }
    let plan = Plan {
        nodes,
        edges,
        actions,
    };
    // the rules take the first route back: the robot has ended it
    writes.policy.route_finished(i, &route.route);
    send_fresh_order(i, state, reads, writes, dispatcher, plan, None);
}

/// Give robot `i` a new order for `plan`, in place of the one of its task (a new order id,
/// from the first node of `plan`): the rules place the route and release what they can,
/// and the task keeps its job. `aside` is what the job still has to do after the step, if
/// the plan is the first order of a step aside. The rules have been told the old route is
/// over (by the caller). If no message can be made of the plan, the job is given up.
#[allow(clippy::too_many_arguments)]
fn send_fresh_order<P: TrafficPolicy>(
    i: usize,
    state: &State,
    reads: Reads,
    writes: &mut Writes<P>,
    dispatcher: &mut dyn Dispatcher,
    plan: Plan,
    aside: Option<Aside>,
) {
    let Some((_, order)) = writes.tasks.get(i) else {
        return;
    };
    let purpose = order.purpose;
    let jobs = order.unfinished();
    let next_id = OrderId::new(format!("{}-r", order.order_id));
    let graph = &reads.site.graph;
    let wanted = plan.released_through(0, writes.policy.window());
    let wanted = writes.lifts.window(i, &plan, 0, 0, wanted);
    writes
        .policy
        .claim_limit(i, writes.lifts.claim(i, &plan, 0, 0));
    let wanted = writes.doors.window(i, &plan, 0, 0, wanted);
    let answer = writes.policy.place(&Ask {
        robot: i,
        state,
        route: &plan,
        at: 0,
        released_through: 0,
        limit: wanted,
        elapsed: 0.0,
    });
    let released_through = answer.through.min(wanted);
    writes.doors.settle(i, released_through);

    let robot = &reads.fixed[i];
    let header = OrderHeader {
        robot: robot.no,
        seq: writes.sent[i].order_seq,
        time: reads.time,
        order_id: &next_id,
        order_update_id: 0,
    };
    let msg = build_order_with(
        graph,
        &header,
        &plan,
        0,
        released_through,
        orientation_of(reads.site, robot.type_idx),
        Some(layout_type_of(reads.site, robot.type_idx)),
    );
    writes.sent[i].order_seq += 1;
    let Some(msg) = msg else {
        // no message can be made of the rest: the job is given up, as a refused route
        let _ = writes.tasks.end(i, writes.changes);
        writes.give_back(i, &plan, released_through, None);
        if purpose == Purpose::Job {
            for job in jobs {
                writes.records.rejected.push(Rejected {
                    job,
                    robot: reads.names[i].clone(),
                    reason: ErrorType::ValidationFailure,
                });
            }
        }
        dispatcher.given_up(i, purpose);
        return;
    };
    let message = Message::Robot(msg);
    writes.out.push(message.clone());
    let sent =
        note_sent(graph, state, 0, 0, false, plan.edges.clone()).sent_as(message, reads.time);
    writes.tasks.set_plan(i, plan, writes.changes);
    writes
        .tasks
        .set_released(i, released_through, writes.changes);
    if let Some((_, order)) = writes.tasks.get_mut(i) {
        order.order_id = next_id;
        order.update_id = 0;
        order.unconfirmed = std::collections::VecDeque::from([sent]);
        order.aside = aside;
    }
}

/// Not driving, and every action is done.
fn is_idle(state: &State) -> bool {
    !state.driving
        && state.route.ahead().is_empty()
        && state
            .actions
            .iter()
            .all(|a| matches!(a.status, ActionStatus::Finished | ActionStatus::Failed))
}

#[cfg(test)]
mod tests {
    use super::*;
    use botsim_model::spec::Kinematics;
    use botsim_router::types::TypeRouting;

    /// `A → B → D → F`, and `A → E → D` when `other_way`; `B` is a charger bow (its
    /// station is a charger) when `charger`, so the planner charges the edge into it.
    fn graph(other_way: bool, charger: bool) -> Graph {
        let ty = r#"{"mobileRobotTypes":[{"manufacturer":"ACME","seriesName":"X1"}]"#;
        let mut nodes = vec![
            ("A", 0.0, 0.0),
            ("B", 10.0, 0.0),
            ("D", 20.0, 0.0),
            ("F", 30.0, 0.0),
        ];
        let mut edges = vec![("A", "B"), ("B", "D"), ("D", "F")];
        if other_way {
            nodes.push(("E", 15.0, 10.0));
            edges.extend([("A", "E"), ("E", "D")]);
        }
        let nodes: Vec<String> = nodes
            .iter()
            .map(|(id, x, y)| {
                format!(
                    r#"{{"nodeId":"{id}","mapId":"M","nodePosition":{{"x":{x},"y":{y}}},
                    "mobileRobotTypeNodeProperties":[{ty}}}]}}"#
                )
            })
            .collect();
        let edges: Vec<String> = edges
            .iter()
            .map(|(a, b)| {
                format!(
                    r#"{{"edgeId":"{a}-{b}","startNodeId":"{a}","endNodeId":"{b}",
                    "mobileRobotTypeEdgeProperties":[{ty},
                    "orientationType":"TANGENTIAL","mobileRobotOrientations":[0.0]}}]}}"#
                )
            })
            .collect();
        let stations = if charger {
            r#"[{"stationId":"S","interactionNodeIds":["B"],"stationType":"charger"}]"#
        } else {
            "[]"
        };
        let lif: vdma_lif::Lif = serde_json::from_str(&format!(
            r#"{{"metaInformation":{{"lifId":"t","creator":"t","exportTimestamp":"2026-11-20T10:00:00.000Z","lifVersion":"2.0.0"}},
            "origins":[{{"originId":"O","layouts":[{{"layoutId":"L","layoutVersion":"1",
            "nodes":[{}],"edges":[{}],"stations":{stations}}}]}}]}}"#,
            nodes.join(","),
            edges.join(",")
        ))
        .unwrap();
        Graph::from_lif(&lif).unwrap()
    }

    /// The route A B D F as a plan, with its edges.
    fn route_abdf(g: &Graph) -> Plan {
        let ids = ["A", "B", "D", "F"].map(|id| g.node_idx(id).unwrap());
        let edges = ids
            .windows(2)
            .map(|w| {
                g.edges
                    .iter()
                    .position(|e| e.start == w[0] && e.end == w[1])
                    .unwrap()
            })
            .collect();
        Plan {
            nodes: ids.to_vec(),
            edges,
            actions: vec![Vec::new(); ids.len()],
        }
    }

    /// Where a robot that stands on `A` with the route A B D F steps aside to; `None` if
    /// it does not step aside.
    fn aside_from_a(g: &Graph) -> Option<String> {
        aside_from_a_held(g, &[])
    }

    /// [`aside_from_a`] while another robot holds the nodes `held`.
    fn aside_from_a_held(g: &Graph, held: &[&str]) -> Option<String> {
        aside_from_a_with(g, held, &DoorDesk::new(&[]))
    }

    fn aside_from_a_with(g: &Graph, held: &[&str], doors: &DoorDesk) -> Option<String> {
        aside_from_a_waited(g, held, doors, &|_| false)
    }

    /// [`aside_from_a_with`] where `waited` says which nodes are in the way of a robot
    /// that waits to pass.
    fn aside_from_a_waited(
        g: &Graph,
        held: &[&str],
        doors: &DoorDesk,
        waited: &dyn Fn(NodeIdx) -> bool,
    ) -> Option<String> {
        let held: Vec<NodeIdx> = held.iter().filter_map(|id| g.node_idx(id)).collect();
        let x1 = g.type_idx("ACME", "X1");
        let routing = TypeRouting::new(g, Kinematics::Differential, x1, &[]);
        let lifts = LiftDesk::new(g, &[]);
        let none = std::collections::HashSet::new();
        let (stepped, _) = step_aside(
            g,
            &none,
            &none,
            waited,
            &|n| held.contains(&n),
            &lifts,
            doors,
            &routing.mover(),
            0,
            &route_abdf(g),
            0,
        )?;
        Some(g.nodes[*stepped.nodes.last()?].id.clone())
    }

    #[test]
    fn a_waiting_robot_is_led_to_the_lay_by_and_on_to_the_entrance() {
        // E stands for the lay-by, D for the lift entrance
        let g = graph(true, false);
        let node = |id: &str| g.node_idx(id).unwrap();
        let x1 = g.type_idx("ACME", "X1");
        let routing = TypeRouting::new(&g, Kinematics::Differential, x1, &[]);
        let lifts = LiftDesk::new(&g, &[]);
        let none = std::collections::HashSet::new();
        let led = |plan: &Plan| {
            let mover = routing.mover();
            via_lay_by(&g, &none, &none, &lifts, &mover, plan, 0, node("E"), 2)
        };
        let through = led(&route_abdf(&g)).unwrap();
        assert_eq!(through.nodes, ["A", "E", "D", "F"].map(node));
        assert_eq!(through.edges.len(), 3);
        assert_eq!(through.actions.len(), 4);
        // a job stop at B comes first, and there is no way from B to E
        let mut stops_at_b = route_abdf(&g);
        stops_at_b.actions[1].push(crate::order_builder::PlanAction::new(DROP));
        assert_eq!(led(&stops_at_b), None);
    }

    #[test]
    fn a_robot_does_not_step_aside_along_its_own_route() {
        // a one-way line: every free node ahead is on the route, so a robot that stood
        // there would stand in the way of those behind it
        assert_eq!(aside_from_a(&graph(false, false)), None);
    }

    #[test]
    fn a_robot_steps_aside_to_a_node_off_its_route() {
        // B is nearer in the search, but the route passes it
        assert_eq!(aside_from_a(&graph(true, false)).as_deref(), Some("E"));
    }

    #[test]
    fn a_robot_steps_aside_though_a_door_is_further_along_its_route() {
        let g = graph(true, false);
        let [d, f] = ["D", "F"].map(|id| g.node_idx(id).unwrap());
        let edge = g
            .edges
            .iter()
            .position(|e| e.start == d && e.end == f)
            .unwrap();
        let doors = DoorDesk::new(&[crate::doors::Door {
            id: "door".into(),
            edges: vec![edge],
        }]);
        assert_eq!(aside_from_a_with(&g, &[], &doors).as_deref(), Some("E"));
    }

    #[test]
    fn a_second_step_aside_keeps_what_the_job_has_still_to_do() {
        let step = |back, target| Aside {
            back,
            rest: vec![(target, Vec::new())],
        };
        let first = step_after(step(0, 3), None);
        let again = step_after(step(4, 1), Some(&first));
        assert_eq!(again.back, 4);
        assert_eq!(again.rest.len(), 1);
        assert_eq!(again.rest[0].0, 3, "the job's target, not the first step's");
    }

    /// A node beside the road of a robot that waits to pass, in the way of one of its
    /// edges, is no place to step aside to: the robot there would hold up the one it
    /// made room for (clinic, 2026-12-22: C-003 stepped from L2-75 to L2-81, beside
    /// the edge L2-75 to L2-82 that C-002 then needed to reach the lift).
    #[test]
    fn a_robot_does_not_step_aside_into_the_way_of_one_that_waits_to_pass() {
        let g = graph(true, false);
        let [b, e] = ["B", "E"].map(|id| g.node_idx(id).unwrap());
        let edge_bd = g.edges.iter().position(|x| x.start == b).unwrap();
        // the robot that waits behind has B and the edge from it ahead; E is beside it
        let road = WaitedRoad {
            nodes: std::collections::HashSet::from([b]),
            edges: std::collections::HashSet::from([edge_bd]),
        };
        let beside = |n: NodeIdx, x: EdgeIdx| (n, x) == (e, edge_bd);
        assert!(road.blocked_by(b, beside), "on its road");
        assert!(road.blocked_by(e, beside), "in the way of its edge");
        assert!(!road.blocked_by(e, |_, _| false), "the rules say it is not");
        let doors = DoorDesk::new(&[]);
        let waited = |x: NodeIdx| road.blocked_by(x, beside);
        assert_eq!(aside_from_a_waited(&g, &[], &doors, &waited), None);
        // with E clear of that edge the robot steps there, as before
        let clear = |x: NodeIdx| road.blocked_by(x, |_, _| false);
        assert_eq!(
            aside_from_a_waited(&g, &[], &doors, &clear).as_deref(),
            Some("E")
        );
    }

    #[test]
    fn a_robot_does_not_step_aside_to_a_node_another_keeps() {
        assert_eq!(aside_from_a_held(&graph(true, false), &["E"]), None);
    }

    #[test]
    fn a_held_node_is_kept_if_its_robot_stands_on_it_or_it_is_a_dead_end() {
        let g = graph(false, false);
        let [b, d, f] = ["B", "D", "F"].map(|id| g.node_idx(id).unwrap());
        assert!(!keeps(&g, b, Some(d)), "a robot on D only passes B");
        assert!(keeps(&g, b, Some(b)), "a robot stands on B");
        assert!(keeps(&g, f, Some(d)), "F leads nowhere else");
    }

    #[test]
    fn a_bow_asked_to_be_avoided_is_taken_round_by_the_other_way() {
        // R2 (a), the planner's part: the robot takes A E D F at once when B is blocked
        let g = graph(true, true);
        let x1 = g.type_idx("ACME", "X1");
        let routing = TypeRouting::new(&g, Kinematics::Differential, x1, &[]);
        let lifts = LiftDesk::new(&g, &[]);
        let doors = DoorDesk::new(&[]);
        let blocked = std::collections::HashSet::from([g.node_idx("B").unwrap()]);
        let plan = route_abdf(&g);
        let none = std::collections::HashSet::new();
        let other = reroute(
            &g,
            &blocked,
            &none,
            &lifts,
            &doors,
            &routing.mover(),
            0,
            &plan,
            0,
        )
        .expect("a way round B");
        let ids: Vec<&str> = other
            .nodes
            .iter()
            .map(|&n| g.nodes[n].id.as_str())
            .collect();
        assert_eq!(ids, ["A", "E", "D", "F"]);
    }

    #[test]
    fn a_bow_asked_to_be_avoided_with_no_other_way_keeps_the_route() {
        // R2 (b): no way round B: the planner finds none, and the route is kept
        let g = graph(false, true);
        let x1 = g.type_idx("ACME", "X1");
        let routing = TypeRouting::new(&g, Kinematics::Differential, x1, &[]);
        let lifts = LiftDesk::new(&g, &[]);
        let doors = DoorDesk::new(&[]);
        let blocked = std::collections::HashSet::from([g.node_idx("B").unwrap()]);
        let plan = route_abdf(&g);
        let none = std::collections::HashSet::new();
        assert!(
            reroute(
                &g,
                &blocked,
                &none,
                &lifts,
                &doors,
                &routing.mover(),
                0,
                &plan,
                0
            )
            .is_none()
        );
    }
}
