//! Actions as timed waits, with VDA 5050 blocking types (§6.2.2).
//!
//! When the robot reaches a point with actions (here: a node), they are queued in
//! the order of the `actions` array. The queue is processed like this:
//! - `NONE` / `SOFT` actions are collected and run in parallel;
//! - a `SINGLE` / `HARD` action starts only when nothing else is running, and runs
//!   alone; later actions wait until it is finished;
//! - driving is not allowed while a `SOFT` or `HARD` action is unfinished.
//!
//! An action takes a fixed time (from [`ActionTimes`]); it has no effect on the
//! world. Time is quantised to the step: an action that finishes in a step lets
//! the next one start at once (no leftover time carried over).
//!
//! Not yet: failing actions, paused actions, instant actions, edge actions.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use botsim_link::ids::{ActionId, ActionType, OrderId};
use botsim_link::order::Blocking;
use botsim_link::state::{ActionState, ActionStatus};
use botsim_model::graph::NodeIdx;
use botsim_model::random::Rng;

/// Remaining time at or below this counts as done. Subtracting a step ten times
/// (10 × 0.1) from 1.0 leaves about 1e-16, not 0; without a tolerance the action
/// would finish one step late.
pub const TIME_EPSILON: f64 = 1e-9;

/// How long actions take, in seconds: a default and per-action-type overrides.
#[derive(Debug, Clone, PartialEq)]
pub struct ActionTimes {
    pub default: f64,
    pub by_type: HashMap<String, f64>,
    /// Random extra time per action (S38), if disturbances are on.
    pub noise: Option<DurationNoise>,
    /// Extra time for a `pick` or `drop` at a shelf, if the robot has a lift.
    pub shelf: Option<ShelfLift>,
}

/// A `pick` or `drop` at a shelf node also takes the time of the fork going up to
/// the shelf and down again. The shelf height belongs to the job: it is drawn
/// evenly from the seed, the job (the order id without the `-r` of a re-planned
/// order) and the action type, so the same job has the same height whichever
/// robot takes it. In an order with several jobs the action id names the job,
/// `<type>-<node>-<job>`, and the job is then `job-<job>`, the order id that job
/// has alone.
#[derive(Debug, Clone, PartialEq)]
pub struct ShelfLift {
    /// The nodes where a `pick` or `drop` is at a shelf.
    pub nodes: Arc<HashSet<NodeIdx>>,
    /// Seconds up and down for the highest shelf.
    pub highest_seconds: f64,
    pub seed: u64,
    /// The job of the current order (empty without an order).
    pub job: String,
}

impl ShelfLift {
    /// The extra seconds of the action `action_id` of this type at `node`.
    pub fn seconds(&self, node: NodeIdx, action_id: &str, action_type: &str) -> f64 {
        if !matches!(action_type, "pick" | "drop") || !self.nodes.contains(&node) {
            return 0.0;
        }
        // `<type>-<node>-<job>`: a tote of an order with several jobs
        let tote = action_id
            .strip_prefix(action_type)
            .and_then(|rest| rest.strip_prefix('-'))
            .and_then(|rest| rest.split_once('-'))
            .and_then(|(_, job)| job.parse::<u64>().ok());
        let name = match tote {
            Some(job) => format!("shelf-job-{job}-{action_type}"),
            None => format!("shelf-{}-{action_type}", self.job),
        };
        Rng::stream(self.seed, &name).next_f64() * self.highest_seconds
    }
}

/// Each action takes its base time times `1 + u × variation`, with `u` drawn
/// uniformly from [0, 1): a variation of 0.2 adds up to 20 %.
#[derive(Debug, Clone, PartialEq)]
pub struct DurationNoise {
    pub rng: Rng,
    pub variation: f64,
}

impl ActionTimes {
    pub fn new(default: f64) -> ActionTimes {
        ActionTimes {
            default,
            by_type: HashMap::new(),
            noise: None,
            shelf: None,
        }
    }

    /// Turn on random extra time; `rng` is the robot's own stream.
    pub fn with_noise(mut self, rng: Rng, variation: f64) -> ActionTimes {
        self.noise = Some(DurationNoise { rng, variation });
        self
    }

    /// The times for the next order of a robot. Without noise this is a plain
    /// copy. With noise every order gets its own random stream, taken from this
    /// one, so the durations of an order do not depend on what earlier orders did.
    pub fn for_next_order(&mut self) -> ActionTimes {
        let mut t = self.clone();
        if let (Some(master), Some(order)) = (self.noise.as_mut(), t.noise.as_mut()) {
            order.rng = Rng::new(master.rng.next_u64());
        }
        t
    }

    /// These times for the order `id`: shelf heights are those of its job.
    pub fn for_order(mut self, id: &OrderId) -> ActionTimes {
        if let Some(shelf) = self.shelf.as_mut() {
            let mut job = id.as_str();
            while let Some(first) = job.strip_suffix("-r") {
                job = first;
            }
            shelf.job = job.to_string();
        }
        self
    }

    pub fn with(mut self, action_type: &str, seconds: f64) -> ActionTimes {
        self.by_type.insert(action_type.to_string(), seconds);
        self
    }

    pub fn duration(&self, action_type: &str) -> f64 {
        self.by_type
            .get(action_type)
            .copied()
            .unwrap_or(self.default)
    }
}

/// An action as the order describes it, before a duration is chosen.
#[derive(Debug, Clone, PartialEq)]
pub struct ActionSpec {
    pub action_id: ActionId,
    pub action_type: ActionType,
    pub blocking: Blocking,
}

impl ActionTimes {
    /// Decide the duration of an action (with random extra time if noise is on;
    /// each call draws one number).
    pub fn plan(&mut self, a: &ActionSpec) -> PlannedAction {
        self.plan_extra(a, 0.0)
    }

    /// Like [`ActionTimes::plan`] for an action done at `node`: at a shelf the
    /// time of the lift is added.
    pub fn plan_at(&mut self, a: &ActionSpec, node: NodeIdx) -> PlannedAction {
        let lift = self.shelf.as_ref().map_or(0.0, |s| {
            s.seconds(node, a.action_id.as_str(), a.action_type.as_str())
        });
        self.plan_extra(a, lift)
    }

    fn plan_extra(&mut self, a: &ActionSpec, extra: f64) -> PlannedAction {
        let base = self.duration(a.action_type.as_str()) + extra;
        let duration = match self.noise.as_mut() {
            Some(n) => base * (1.0 + n.rng.next_f64() * n.variation),
            None => base,
        };
        PlannedAction {
            action_id: a.action_id.clone(),
            action_type: a.action_type.clone(),
            blocking: a.blocking,
            duration,
        }
    }
}

/// An action to be executed, with its duration already decided.
#[derive(Debug, Clone, PartialEq)]
pub struct PlannedAction {
    pub action_id: ActionId,
    pub action_type: ActionType,
    pub blocking: Blocking,
    /// Seconds, ≥ 0.
    pub duration: f64,
}

#[derive(Debug, Clone, PartialEq)]
struct Item {
    action: PlannedAction,
    status: ActionStatus,
    /// Seconds left while running.
    remaining: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ActionQueue {
    items: Vec<Item>,
}

impl ActionQueue {
    pub fn new() -> ActionQueue {
        ActionQueue::default()
    }

    /// Queue actions (in the given order) and start whatever may start now.
    pub fn push(&mut self, actions: impl IntoIterator<Item = PlannedAction>) {
        for a in actions {
            let remaining = a.duration.max(0.0);
            self.items.push(Item {
                action: a,
                status: ActionStatus::Waiting,
                remaining,
            });
        }
        self.settle();
    }

    /// Let `dt` seconds pass.
    pub fn step(&mut self, dt: f64) {
        for it in &mut self.items {
            if it.status == ActionStatus::Running {
                it.remaining -= dt;
            }
        }
        self.settle();
    }

    /// Finish what is done and start what may start, until nothing changes.
    fn settle(&mut self) {
        loop {
            let mut changed = false;

            for it in &mut self.items {
                if it.status == ActionStatus::Running && it.remaining <= TIME_EPSILON {
                    it.status = ActionStatus::Finished;
                    changed = true;
                }
            }

            // Start waiting actions in queue order; the first one that may not
            // start holds back everything behind it.
            let mut running = self
                .items
                .iter()
                .filter(|i| i.status == ActionStatus::Running)
                .count();
            let mut exclusive_running = self
                .items
                .iter()
                .any(|i| i.status == ActionStatus::Running && is_exclusive(i.action.blocking));
            for it in &mut self.items {
                if it.status != ActionStatus::Waiting {
                    continue;
                }
                let exclusive = is_exclusive(it.action.blocking);
                let may_start = if exclusive {
                    running == 0
                } else {
                    !exclusive_running
                };
                if !may_start {
                    break;
                }
                it.status = ActionStatus::Running;
                running += 1;
                exclusive_running |= exclusive;
                changed = true;
                if exclusive {
                    break; // nothing may start next to it
                }
            }

            if !changed {
                return;
            }
        }
    }

    /// Cancel everything waiting or running (all actions are treated as
    /// cancellable): they become `FAILED`, as `cancelOrder` requires.
    pub fn cancel_all(&mut self) {
        for it in &mut self.items {
            if matches!(it.status, ActionStatus::Waiting | ActionStatus::Running) {
                it.status = ActionStatus::Failed;
            }
        }
    }

    /// List actions that were cancelled before they were ever triggered (`FAILED`).
    pub fn push_failed(&mut self, actions: impl IntoIterator<Item = PlannedAction>) {
        for a in actions {
            self.items.push(Item {
                action: a,
                status: ActionStatus::Failed,
                remaining: 0.0,
            });
        }
    }

    /// Driving is allowed unless a `SOFT` or `HARD` action is unfinished.
    pub fn driving_allowed(&self) -> bool {
        !self.items.iter().any(|i| {
            !is_done(i.status) && matches!(i.action.blocking, Blocking::Soft | Blocking::Hard)
        })
    }

    /// Does the robot carry a load? While it has more finished `pick`s than finished
    /// `drop`s, counted in queue order (a failed or cancelled one changes nothing).
    pub fn carrying(&self) -> bool {
        let mut load = 0_usize;
        for i in &self.items {
            if i.status == ActionStatus::Finished {
                match i.action.action_type.as_str() {
                    "pick" => load += 1,
                    "drop" => load = load.saturating_sub(1),
                    _ => {}
                }
            }
        }
        load > 0
    }

    /// No unfinished action left (finished and failed ones are done).
    pub fn is_idle(&self) -> bool {
        self.items.iter().all(|i| is_done(i.status))
    }

    /// Id, type and status of every action ever queued, in queue order (finished
    /// ones stay listed).
    pub fn states(&self) -> impl Iterator<Item = (&str, &str, ActionStatus)> {
        self.items.iter().map(|i| {
            (
                i.action.action_id.as_str(),
                i.action.action_type.as_str(),
                i.status,
            )
        })
    }

    /// The same as the state report carries them.
    pub(crate) fn reported(&self) -> impl Iterator<Item = ActionState> {
        self.items.iter().map(|i| ActionState {
            id: i.action.action_id.clone(),
            kind: Some(i.action.action_type.clone()),
            status: i.status,
        })
    }
}

fn is_done(s: ActionStatus) -> bool {
    matches!(s, ActionStatus::Finished | ActionStatus::Failed)
}

/// `SINGLE` and `HARD` allow no other action next to them.
fn is_exclusive(b: Blocking) -> bool {
    matches!(b, Blocking::Single | Blocking::Hard)
}
