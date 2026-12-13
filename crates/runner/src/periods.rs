//! The figures of a run per period of `[jobs] demand_per_hour` (`docs/rules.md` §8):
//! how many orders came and were done in each, the queue at its end, and how long
//! the orders that came in it had to wait. A wait counts in the period in which the
//! order arrived, however late it ends.

use std::collections::HashMap;
use std::num::NonZeroU64;

use botsim_model::job::Job;
use botsim_model::time::Millis;
use botsim_server::controller::Controller;
use botsim_server::policy::TrafficPolicy;
use serde::Serialize;

use crate::scenario::Scenario;
use crate::summary::round_micro;

/// One period of the run.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PeriodSummary {
    /// Simulated seconds from the start of the run to the start of the period.
    pub start: f64,
    pub demand_per_hour: f64,
    /// Orders that came in this period.
    pub arrived: usize,
    /// Orders finished in this period, whenever they came.
    pub done: usize,
    /// `done / arrived`, above 1 while a queue is being cleared; `null` if no order
    /// came.
    pub fulfilment: Option<f64>,
    /// Orders that no robot has taken yet, at the end of the period.
    pub queue_at_end: usize,
    /// Over the orders that came in this period: the seconds from an order's arrival
    /// until a robot took it. An order never taken counts with the time to the end of
    /// the run. A refused order is left out.
    pub order_wait_avg_seconds: Option<f64>,
    pub order_wait_max_seconds: Option<f64>,
    /// The longest time from arrival to done of the orders that came in this period
    /// and are done.
    pub delivery_max_seconds: Option<f64>,
    /// Orders of this period not done when the run ended (waiting, on a robot, or
    /// refused).
    pub not_done: usize,
}

/// What the run loop notes for the figures.
pub(crate) struct Periods {
    /// Steps in one period.
    steps: NonZeroU64,
    rates: Vec<f64>,
    /// Each order with the index of the period it came in.
    orders: Vec<(usize, Job)>,
    /// The queue at the end of each period that is over.
    queue: Vec<usize>,
}

/// What became of one order.
#[derive(Debug, Clone, Copy)]
struct Order {
    /// The period it came in.
    period: usize,
    arrived: Millis,
    taken: Option<Millis>,
    done: Option<Millis>,
    refused: bool,
}

impl Periods {
    /// `None` for a scenario without `demand_per_hour`.
    pub(crate) fn new(scenario: &Scenario) -> Option<Periods> {
        let (steps, rates) = scenario.demand()?;
        Some(Periods {
            steps,
            rates: rates.to_vec(),
            orders: Vec::new(),
            queue: Vec::new(),
        })
    }

    /// Orders that came in the step `tick` (the first is 0).
    pub(crate) fn arrived(&mut self, tick: u64, jobs: &[Job]) {
        let period = (tick / self.steps) as usize;
        self.orders.extend(jobs.iter().map(|&job| (period, job)));
    }

    /// Call after each step, with the steps done and the orders waiting for a robot.
    pub(crate) fn stepped(&mut self, ticks_done: u64, waiting: impl FnOnce() -> usize) {
        if ticks_done % self.steps == 0 {
            self.queue.push(waiting());
        }
    }

    /// The figures, at the end of the run: `ticks` steps of `dt` seconds, ending at
    /// `end`; `start` is the clock at the start.
    pub(crate) fn finish<P: TrafficPolicy>(
        self,
        controller: &Controller<P>,
        start: Millis,
        end: Millis,
        ticks: u64,
        dt: f64,
    ) -> Vec<PeriodSummary> {
        let mut done: HashMap<u64, (Millis, Millis)> = HashMap::new();
        for c in controller.completed() {
            done.insert(c.job.id, (c.assigned, c.finished));
        }
        let working: HashMap<u64, Millis> = controller
            .in_progress()
            .map(|(job, assigned)| (job.id, assigned))
            .collect();
        let refused: HashMap<u64, ()> = controller
            .rejected()
            .iter()
            .map(|r| (r.job.id, ()))
            .collect();
        let orders: Vec<Order> = self
            .orders
            .iter()
            .map(|&(period, job)| {
                let done = done.get(&job.id);
                Order {
                    period,
                    arrived: job.created,
                    taken: done
                        .map(|&(assigned, _)| assigned)
                        .or_else(|| working.get(&job.id).copied()),
                    done: done.map(|&(_, finished)| finished),
                    refused: refused.contains_key(&job.id),
                }
            })
            .collect();
        let count = ticks.div_ceil(self.steps.get()) as usize;
        let seconds = self.steps.get() as f64 * dt;
        let mut queue = self.queue;
        queue.resize(count, controller.pending().count());
        figures(&orders, &self.rates, &queue, seconds, start, end)
    }
}

/// The figures of each period (`queue` has one entry per period, `seconds` long).
fn figures(
    orders: &[Order],
    rates: &[f64],
    queue: &[usize],
    seconds: f64,
    start: Millis,
    end: Millis,
) -> Vec<PeriodSummary> {
    let count = queue.len();
    let mut arrived = vec![0; count];
    let mut done = vec![0; count];
    let mut not_done = vec![0; count];
    let mut waits: Vec<Vec<f64>> = vec![Vec::new(); count];
    let mut delivery: Vec<Option<f64>> = vec![None; count];
    let seconds_between = |from: Millis, to: Millis| to.millis_since(from) as f64 / 1000.0;
    for o in orders {
        let p = o.period.min(count.saturating_sub(1));
        arrived[p] += 1;
        if !o.refused {
            waits[p].push(seconds_between(o.arrived, o.taken.unwrap_or(end)));
        }
        match o.done {
            Some(finished) => {
                let in_period = (seconds_between(start, finished) / seconds) as usize;
                done[in_period.min(count.saturating_sub(1))] += 1;
                let took = seconds_between(o.arrived, finished);
                delivery[p] = Some(delivery[p].map_or(took, |d| d.max(took)));
            }
            None => not_done[p] += 1,
        }
    }
    (0..count)
        .map(|p| {
            let w = &waits[p];
            PeriodSummary {
                start: p as f64 * seconds,
                demand_per_hour: rates.get(p).copied().unwrap_or(0.0),
                arrived: arrived[p],
                done: done[p],
                fulfilment: (arrived[p] > 0)
                    .then(|| round_micro(done[p] as f64 / arrived[p] as f64)),
                queue_at_end: queue[p],
                order_wait_avg_seconds: (!w.is_empty())
                    .then(|| round_micro(w.iter().sum::<f64>() / w.len() as f64)),
                order_wait_max_seconds: w.iter().copied().reduce(f64::max),
                delivery_max_seconds: delivery[p],
                not_done: not_done[p],
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn order(period: usize, arrived: i64, taken: Option<i64>, done: Option<i64>) -> Order {
        Order {
            period,
            arrived: Millis(arrived * 1000),
            taken: taken.map(|s| Millis(s * 1000)),
            done: done.map(|s| Millis(s * 1000)),
            refused: false,
        }
    }

    /// A wait belongs to the period the order came in, also when it ends later;
    /// an order done later counts as done there; an open one keeps its age.
    #[test]
    fn a_wait_counts_in_the_period_the_order_came_in() {
        let orders = [
            // came in period 0, taken in period 2, done in period 2
            order(0, 10, Some(250), Some(280)),
            // came and done in period 0
            order(0, 20, Some(30), Some(90)),
            // came in period 1, never taken
            order(1, 150, None, None),
            // came in period 1, on a robot at the end
            order(1, 160, Some(200), None),
            Order {
                refused: true,
                ..order(2, 210, None, None)
            },
        ];
        let p = figures(
            &orders,
            &[72.0, 72.0, 36.0, 0.0],
            &[1, 2, 1, 1],
            100.0,
            Millis(0),
            Millis(400_000),
        );
        assert_eq!(p.len(), 4);
        assert_eq!(
            p[0],
            PeriodSummary {
                start: 0.0,
                demand_per_hour: 72.0,
                arrived: 2,
                done: 1,
                fulfilment: Some(0.5),
                queue_at_end: 1,
                order_wait_avg_seconds: Some(125.0),
                order_wait_max_seconds: Some(240.0),
                delivery_max_seconds: Some(270.0),
                not_done: 0,
            }
        );
        assert_eq!((p[1].arrived, p[1].done, p[1].not_done), (2, 0, 2));
        assert_eq!(p[1].order_wait_max_seconds, Some(250.0));
        assert_eq!(p[1].delivery_max_seconds, None);
        // the order of period 0 done at 280 s
        assert_eq!((p[2].arrived, p[2].done, p[2].not_done), (1, 1, 1));
        assert_eq!(p[2].fulfilment, Some(1.0));
        assert_eq!(p[2].order_wait_max_seconds, None);
        // no order came
        assert_eq!((p[3].arrived, p[3].fulfilment), (0, None));
        assert_eq!(p[3].start, 300.0);
    }
}
