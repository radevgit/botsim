# botsim-server

The fleet server: the control loop that carries out transport jobs, with a slot for
the traffic rules. It talks to the robots, doors and lifts only through the
messages of [botsim-link](../link/README.md), which for robots have the meaning of
VDA 5050; real VDA 5050 messages come from the translator,
[botsim-vda](../vda/README.md).

Library only. It knows no simulator and no scenario file, reads no files and no
clock and uses no network: it is given data and gives back messages.

## Using it

```text
Controller::with_policy(&config, rules)        a controller with these traffic rules
Controller::with_dispatcher(&config, rules, d) and another dispatcher
controller.step(now, inbox)                    one cycle; returns the outbox
controller.completed(), rejected(), pending(), metrics(seconds)
```

`config` (`cycle::Config`) holds the layout, the robots with their identity and
type from their factsheets (`FleetRobot::from_factsheet`), the zone sets
(`SiteZones`: the set and whether its message is sent), the lifts, the doors and
the time the controller starts.
Robots, lifts and doors are named in the messages by their places in these lists;
the order of the robots also decides ties.

`now` is a time in whole milliseconds since 1970. `inbox` (`cycle::Inbox`) holds
what has arrived since the cycle before: robot state reports and lift states, in
any order, none or several of one robot or lift, and new jobs. The result
(`cycle::Outbox`) holds the messages to robots, doors and lifts in the order to
send them, why each robot is held back, and the reservations if somebody watches.
Cycles may come at any interval.

To run it against the simulator use the [command line crate](../runner/README.md)
`botsim`, which connects the two.

A refusal of an order shows only in the robot's state; see the
[rules](../../docs/rules.md), §1a.

Optional: `set_charging`, `set_load_weight`, `set_wait_weight`.

## Reports, silent robots and time

- Of several reports of a robot the **newest** counts: the latest time in its
  header, of equal times the higher sequence number, of equal headers the later in
  the list. A report older than the one kept is not looked at; the same one again
  counts as arrived. So **a robot whose clock goes back is held back** until its
  time has passed that of the kept report.
- **Until every robot of the fleet has reported once**, nothing new goes to
  anyone; reports and jobs are taken.
- **A robot without a new report** then holds back only itself: nothing is sent or
  released to it, what it holds (nodes, zones, a lift, a door) stays held, and the
  dispatcher gives it no job. This is the strict rule: a robot that reports less
  often than the cycles run is released only in the cycles with its report.
- A time that does not advance or goes back counts no time; a jump counts in
  full. A robot's waiting counts the time since its report before.
- **A report further along the route than what has been released:** in that cycle
  the rules' `release` is not asked for the robot, no lift or door is claimed for
  it and nothing of its route is released. Zone answers, go-first and a job added to
  a parking trip are not held back by this.

The details are in the documentation of the `cycle` module.

## The state it keeps

A robot is a small number, its place in `Config::robots`. What the controller
keeps of the robots is in arrays indexed by it, one for each use:

| Use | What |
|---|---|
| fixed by the setup | its number in the messages and the number of its type; its identity, in a side table |
| touched every cycle | its newest report, when it was heard, the layout node it stands on; its route, how far that is released, whether the order is being cancelled; how long it has waited with its task |
| changed now and then | the notes on its order (job, order id, what is not yet confirmed, a cancel under way); the sequence numbers of its messages and what was sent of the zones |

What robots of one type share (routing tables, names) and what belongs to the site
(layout, ride table, zone set) is kept once. Lifts and doors have arrays of their
own in the lift and the door desk. The traffic rules and the dispatcher keep their
own state.

## The steps of a cycle

A cycle runs its steps in a fixed order; each is one function whose arguments are
what it reads and what it writes (the table is in `pipeline.rs`):

1. the dispatcher takes the new jobs;
2. the clock moves;
3. the reports are taken. Until every robot has reported, the cycle ends here,
   with the reservations for a watcher;
4. refused orders and updates;
5. the waiting average of the nodes;
6. the traffic rules see the fleet;
7. for each robot with a new report: release, or arrival;
8. end of charging;
9. the rules again, after the releases;
10. lifts and doors;
11. the rules hear of the robots without a route;
12. zone sets;
13. zone answers;
14. the dispatcher gives out tasks;
15. why robots are held back;
16. the reservations.

No step works on only what changed yet: those about the robots go over the whole
fleet.

## What a cycle changed

`Controller::changes()` lists, for the last cycle, **two things only**:

- the robots with a new report (the controller reads this list itself in the next
  cycle);
- the robots whose route changed: given, released further, replaced, being
  cancelled, taken back, or ended (nothing reads this list yet).

There is **no list of lifts, doors, jobs or claims** (what is held is inside the
traffic rules).

## Recording and replay

Everything the controller decides on is what it is made from, and the time and the
inbox of each cycle. [botsim-replay](../replay/README.md) writes these to a file
and plays them back. To compare the two runs, `checksum::of_outbox` hashes what a
cycle gave back and `Controller::state_checksum` the state it left; traffic rules
and dispatchers add their own state with their `checksum` method.

## Parts

- The **controller** (`controller`) carries out the tasks: it builds the
  messages, releases routes, finds another route when asked (with
  [botsim-router](../router/README.md)), runs lifts and doors and keeps track of
  each robot's work.
- The **dispatcher** says which robot gets which job, and which one drives to a
  charger or a parking place. It is the trait `Dispatcher` of
  [botsim-dispatcher](../dispatcher/README.md), which also holds the baseline's,
  used unless another is given.
- The **traffic rules** say who may go now: how far each route is released, and
  the answers to zone requests. Their slot is the trait `policy::TrafficPolicy`;
  whoever makes the controller chooses them. A policy must implement `start`,
  `place`, `release` and `zone_answers`, and must give nothing to, and take nothing
  from, a robot without a new report.

## Traffic rules

| Rules | Made with |
|---|---|
| first come, first served, the reference | `botsim_baseline::controller(&config)` of [botsim-baseline](../baseline/README.md) |
| the traffic module, [botsim-traffic](../traffic/README.md) | `traffic_policy::TrafficAdapter::new(&lif, &types, &options)`: the layout, the robot types and what the conflict map counts ([botsim-space](../space/README.md)); `.with_claims(claims)` limits how far ahead it takes routes |
| any other | `Controller::with_policy(&config, rules)` |

**A changed route.** When the controller sends a robot another way, or takes back a
route because the robot refused an update, it tells the rules (`route_changed`): they
have to follow. **A job for a robot on its way to a parking place** is different, as the
robot can go on with its trip: the controller asks first (`extend_route`). Rules that
answer `false` keep the old route; the controller then sends nothing, the dispatcher is
told that nothing happened (the job stays with it), and the robot takes no further job
until the trip ends. The default takes every route, so the baseline never refuses; the
traffic module does (see [its README](../traffic/README.md#running-it-in-botsim)). A
policy that wraps another passes `extend_route` on.

The controller's work and the rules the baseline follows are in
[docs/rules.md](../../docs/rules.md), §9.
