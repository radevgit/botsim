//! Several totes per trip: which waiting jobs a robot takes together (see
//! [`Dispatcher::set_trays`](crate::Dispatcher::set_trays)).
//!
//! The jobs of a trip share one end, a station or dock: their totes are all brought
//! there from the racks, or all taken from there to the racks. The oldest waiting job
//! is taken first; then, until the trays are full, the waiting job of the same station
//! whose rack is nearest (by route length) to the rack before. The racks are visited in
//! that order. A robot does not wait for more jobs.
//!
//! A rack is a node of a station of type `shelf`. If neither end of the oldest job is
//! one (or the layout has none), the shared end is the one more waiting jobs have. A
//! job from rack to rack goes alone.

use std::collections::{BTreeSet, HashSet, VecDeque};

use botsim_model::graph::NodeIdx;
use botsim_model::job::Job;
use botsim_router::route::{distances_from, distances_to};

use crate::{Site, StopAction};

/// The jobs one robot would take in one go.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Trip {
    /// The oldest first, then in the order their racks are visited.
    pub jobs: Vec<Job>,
    /// The shared end is the drop (the totes are picked at the racks) or the pickup.
    pub to_shared: bool,
    /// Metres from the first pick to the last drop; not set for a single job.
    pub length: f64,
    /// Where the last drop is.
    pub end: NodeIdx,
}

impl Trip {
    /// The oldest job alone.
    pub fn single(job: Job) -> Trip {
        Trip {
            jobs: vec![job],
            to_shared: true,
            length: 0.0,
            end: job.drop,
        }
    }

    /// The stops of the trip, in order.
    pub fn stops(&self) -> Vec<(NodeIdx, Job, StopAction)> {
        let picks = self.jobs.iter().map(|&j| (j.pickup, j, StopAction::Pick));
        let drops = self.jobs.iter().map(|&j| (j.drop, j, StopAction::Drop));
        picks.chain(drops).collect()
    }
}

/// What the choice of the jobs depends on, beside the queue.
pub(crate) struct TripRules<'a> {
    /// The trays of the robot type.
    pub trays: usize,
    /// A trip is made of this many of the oldest waiting jobs at most (`None`: all).
    pub window: Option<usize>,
    /// The nodes of the shelf stations.
    pub shelves: &'a HashSet<NodeIdx>,
    /// (job, robot type) pairs that type cannot do.
    pub unserviceable: &'a BTreeSet<(u64, usize)>,
}

/// The trip of a robot of type `t` whose oldest job is `lead`; `queue` holds the
/// younger waiting jobs, oldest first. `lead` must be a job the type can do.
pub(crate) fn plan_trip(
    site: &Site,
    t: usize,
    lead: Job,
    queue: &VecDeque<Job>,
    rules: &TripRules,
) -> Trip {
    if rules.trays <= 1 {
        return Trip::single(lead);
    }
    let graph = site.graph;
    let nodes = graph.nodes.len();
    let room = rules
        .window
        .map_or(queue.len(), |w| w.saturating_sub(1).min(queue.len()));
    let young = || {
        queue.iter().take(room).filter(|j| {
            j.pickup < nodes && j.drop < nodes && !rules.unserviceable.contains(&(j.id, t))
        })
    };
    let to_shared = match (
        rules.shelves.contains(&lead.pickup),
        rules.shelves.contains(&lead.drop),
    ) {
        (true, false) => true,
        (false, true) => false,
        (true, true) => return Trip::single(lead),
        (false, false) => {
            young().filter(|j| j.drop == lead.drop).count()
                >= young().filter(|j| j.pickup == lead.pickup).count()
        }
    };
    let mut others: Vec<Job> = young()
        .filter(|j| {
            if to_shared {
                j.drop == lead.drop
            } else {
                j.pickup == lead.pickup
            }
        })
        .copied()
        .collect();
    let rack = |j: &Job| if to_shared { j.pickup } else { j.drop };
    let (into, cost) = (&site.types[t].into, &site.types[t].cost);
    // (to a shared drop: how far it is from every rack; infinite if it cannot be reached)
    let to_end = to_shared.then(|| distances_to(graph, into, cost, lead.drop));
    let mut length = if to_shared {
        0.0
    } else {
        distances_from(graph, into, cost, lead.pickup)[lead.drop]
    };
    let mut jobs = vec![lead];
    let mut here = rack(&lead);
    while jobs.len() < rules.trays && !others.is_empty() {
        let from_here = distances_from(graph, into, cost, here);
        let mut best: Option<(f64, usize)> = None;
        for (k, j) in others.iter().enumerate() {
            let n = rack(j);
            let d = from_here[n];
            if d.is_finite()
                && to_end.as_ref().is_none_or(|e| e[n].is_finite())
                && best.is_none_or(|(b, _)| d < b)
            {
                best = Some((d, k));
            }
        }
        let Some((d, k)) = best else {
            break;
        };
        let j = others.remove(k);
        length += d;
        here = rack(&j);
        jobs.push(j);
    }
    let end = match &to_end {
        Some(e) => {
            length += e[here];
            lead.drop
        }
        None => here,
    };
    Trip {
        jobs,
        to_shared,
        length,
        end,
    }
}
