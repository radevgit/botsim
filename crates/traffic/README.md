# botsim-traffic

Who may go now, in a mixed fleet of VDA 5050 robots on a LIF layout: the module keeps a
passing order at every place that two robots cannot use at the same time, and releases
each robot's route node by node according to it.

It **never plans paths** and never talks to a robot. Routes come from the caller (in botsim
the controller, first routes from the dispatcher); the controller sends what is released and,
when asked, looks for another way. The crate depends only on
[`botsim-space`](../space/README.md) and `vdma-lif`, not on the simulator.

## What it decides

- A **route** is node, edge, node, … of one robot type (`manufacturer/seriesName`). The index
  of a piece is its VDA 5050 `sequenceId` in an order that starts at 0.
- Two robots **conflict** if they use the same node, the same edge, a pair the conflict map
  lists for their types (edge and edge, node and edge, node and node), or two pieces of one
  RELEASE zone.
- Every conflict gets an **order**: who passes first. Conflicts that can only be ordered
  together (head-on, following) share one decision. The orders never form a cycle.
- A new route's passes go **after** those already ordered. It goes ahead only where it cannot
  wait, and only if the other robot is not yet released there and the new route does not end
  there.
- A route that cannot be ordered whole is **taken as far as it can be**; later releases take
  more.
- With a **claim horizon** (below, off unless asked for) a route is taken only a few nodes
  ahead, and grows as the robot is released further.
- **Release** is first come, first served where that is safe: a robot that asks first may be
  put ahead, for the whole group, if the orders stay valid.
- A route is changed in one of two ways. **`change`** says what the robot is to drive from
  now on: what is not released is removed and ordered anew, and where nothing of the new
  rest can be taken, the robot keeps only what is released. **`change_whole`** asks first:
  the new route is taken only if its first part can be (up to the claim horizon, or all of
  it without one; no shorter part is tried). If it cannot, nothing changes: the route, the
  part taken, the wanted route, the orders and what is released stay as they were, and
  nothing of the attempt is kept.
- A `change` that is refused is tried once more after the robots behind the changing one
  that refused it are cut back to the node where they wait for it, if nothing is released
  to them beyond that node (their wanted route stays). Only then does the change fail. With
  `whole_stretches` on the cut is off: no robot is cut back, and the change fails as before.
- It asks for **another way** after a new or changed route of which nothing beyond what the
  robot holds can be taken (until one is), while a robot waits for one whose route ends
  there, and when the robot is on a ring of waiting robots (then: keep clear of its next
  node). The answer to who is on a ring is kept until a route, a wanted route, an order,
  how far a robot is or who refused a route changes
  ([`src/traffic/rings.rs`](src/traffic/rings.rs)). Such an ask also keeps the way the
  robot was refused, so it is not asked back onto that way.
- What is released is not taken back, except by a confirmed cancel.
- A robot asks again and again; an attempt that **must fail the same way** is skipped. A
  failed attempt (more route, the next node) is made again once a route or an order has
  changed anywhere, or a robot it looked at, its own among them, has reached a node by which
  it leaves a piece the attempt looked at, or has been released such a piece. The answers are
  those of trying every time; why: [`src/retry.rs`](src/retry.rs).

## Claim horizon

`Traffic::set_claims(Claims { horizon, whole_stretches })`, before the first robot; the
default is no limit. With a horizon of H nodes:

- A part ends at most **H nodes beyond the last released node**, for new, changed and further
  parts alike. While the horizon reaches no further than the part, nothing is tried.
- **Taking more keeps the places held**: the part and its orders stay, and only conflicts
  without an order get one. A group without any is placed as a new route would be. In a group
  that has some, the rest gets the same direction, or the part ends earlier. (Without a
  horizon, taking more orders everything not released anew.) A changed route is ordered anew
  beyond what is released, as without a horizon. `change_whole` asks for the part up to the
  horizon only; the rest is taken later like any other, and waits where it cannot be.
- **`whole_stretches`**: no part is made to end inside a two-way single-lane stretch (nodes
  with two neighbours, edges both ways to each) unless the route ends there; it goes on to the
  way out, beyond H, or ends before the way in. A single two-way edge between two crossings
  has no node inside, so this does nothing there.

How it works and why skipped attempts and the one-search placement stay exact:
[`src/traffic/horizon.rs`](src/traffic/horizon.rs).

## What it guarantees

- **No collision**, as far as the conflict map lists every pair, the progress reports are
  true and the robots keep to what is released: the module releases no robot into a place
  that conflicts with one another robot holds. It cannot undo robots that already stand in
  conflicting places when the second one is added; it names them. A claim horizon does not
  change this: a part has its orders before any of it is released.
- **No deadlock guarantee.** An order over whole routes would give one, but routes are taken
  in parts, and robots can come to wait for each other for good (see below). With a claim
  horizon the order covers only parts of at most H nodes (longer only for a stretch kept
  whole), so robots wait at the ends of their parts more often, and the module sees less far
  ahead what could lock them.

The same calls give the same answers. Wrong names and impossible reports are answered with
an error or `None`.

## Interface

```rust
use botsim_space::{MapOptions, compute};
use botsim_traffic::{Report, Route, Spots, Traffic};

// types: one botsim_space::TypeRef per robot type, from its factsheet
let map = compute(&lif, &types, &MapOptions::default()).ok_or("not a graph")?;
let mut traffic = Traffic::new(Spots::new(&lif, &map)?);

// the robot stands on the first node; an error can still mean that it was added
let route = Route::new("ACME/Small", &["A", "B"], &["A-B"]).ok_or("not a route")?;
let robot = traffic.add(route)?;

// every cycle: first everyone's progress (node indices), then one query per robot
traffic.cycle_start(&[Report { robot, reached: 0, released: 0 }]);
if let Some(answer) = traffic.release(robot, 4) {
    // release up to node `answer.through`; look for another way if `answer.reroute`
}
```

| call | when | answer |
|---|---|---|
| `Spots::new`, `Spots::add_zone` | once, before the fleet | an error for names that are unknown or listed twice |
| `set_claims(Claims)` | once, before the fleet; not needed for no limit | |
| `add(route)` | a robot enters, standing on the first node | its number. `NotAdded::Standing`: it is kept on that node, with the reason and the robots already released there |
| `new_order(robot, route)` | the next order, from a robot at the end of its route | `NotAdded::Reroute`: it is on the new order, but nothing beyond its node is taken yet. Other errors change nothing |
| `change(robot, route)` | another route beyond what is released | `NotAdded` if nothing more can be taken; the route then ends at the last released node |
| `change_whole(robot, route)` | the same, while the robot can still keep its route | `NotAdded` if the first part cannot be taken; nothing changes |
| `cycle_start(&[Report])` | first in every cycle | the reports that cannot be; the others are taken |
| `release(robot, limit)` | per robot | `Release { through, reroute }` |
| `reroute_needed(robot)` | any time | `Reroute { avoid }`: what another way should keep clear of |
| `next_stop(robot)` | any time (R2) | `NextStop { node, edge, destination }`: the node the robot waits to enter, the edge into it, and whether it is the route's last node (on the wanted route when the taken one stops short of it); `None` if nothing beyond the released part. Who holds the node: `holder` |
| `waiting_behind(robot, standing)` | any time (R1) | `Reroute { avoid }` for the pieces the robot waits to enter at its next node, if the robot that holds them back passes `standing`; the caller decides the time (the server does, `standing` module) |
| `cut_short(robot)` | its order is refused or being cancelled | it still holds what was released |
| `cancelled(robot, Cancel)` | a state report on the cancel | `true` once confirmed: what is beyond where it stands is free |
| `zone_request(robot, zone_set, zone)` | a request to enter a RELEASE zone | `Granted` or `Queued` |
| `holder`, `holders`, `blockers`, `next_holder`, `refused_by`, `waiting_on_rings` | questions; change nothing | who holds a piece (`holders`: every held piece at once) or a robot back |

`give_next` (one node) is the step `release` repeats; `reverse` turns the order of one
conflict's group by hand.

## Running it in botsim

The scenario file says that the module runs
([botsim-scenario](../scenario/README.md)). The example scenarios say
`policy = "baseline"`; change that line in the file:

```toml
policy = "traffic"
```

```sh
cargo run --release -p botsim -- scenarios/mixed/mixed_fleet.toml
```

The horizon is set there too, by `claim_horizon` and `claim_whole_stretches`. The
example scenarios say `claim_horizon = 3`, `ring_jobs.toml` among them. Its RELEASE zone
is answered by the module under the traffic rules (step Z1): ring_jobs gives 29 of 35 jobs
done with no horizon and with horizon 3, as without its zone.

The adapter is [`server/src/traffic_policy.rs`](../server/src/traffic_policy.rs), behind the
slot of the [fleet server](../server/README.md) for the traffic rules. It builds the conflict
map of the whole fleet; `botsim` gives it the scenario's `conflict_clearance`. With the
scenario's safety stop on, the map also counts what the protective field of a standing robot
reaches along an edge (`MapOptions::protective_field`), so that the order covers the wait of
a robot stopped by its field. `--timing` cannot be used with this policy.

**A job for a robot on its way to a parking place** is asked first
(`change_whole`): if the module does not take the new route, the server sends nothing,
the robot drives on to its parking place, the job waits or goes to another robot, and
that robot is offered no further job until the trip ends. All other changes of a route are
told to the module after they are decided (`change`): another way, and the old route
restored after a robot refused an update.

The server asks the adapter who holds a node or an edge: the robot to which it is released
and which has not left it (a robot without a route: the node it stands on). Routes planned
with `route_load_weight` keep away from what others hold, and the dispatcher sends no robot
to a charger or parking place another one holds. What is only in a taken part, not yet
released, does not count.

## Not solved

- **Deadlocks remain.** In botsim's M1 measurement (12 robots, 90 runs of two hours, at
  commit `dd988c4` with the safety field in the map) there were 19 deadlocks, and in 13 runs
  the whole fleet stopped. No collision. Against a ring the module can only ask for another
  way; the controller may have none, and botsim's gives none to a job with a lift or a door.
- **The way out is not kept free.** A robot that waits next to a station with one way in and
  out can keep the robot there from ever leaving.
- **Two robots already standing in conflicting places** (the same node, one zone) get no new
  route. A cancel helps only if it stops a released robot short of the conflict; otherwise
  an operator has to move one.
- A head-on meeting on a single lane without a passing place is not prevented
  (`scenarios/corridor/corridor_deadlock.toml`).
- **Adapter gaps:**
  - RELEASE zones are given to the module by the adapter (at start, per robot type, from the
    path each edge is driven on and the nodes inside) and zone requests are answered from it
    (step Z1; `zone_request` is the answer, `zone_holders` names the robots that keep a zone
    from one). Still open: two robots already standing in one zone (T31), and zone types other
    than RELEASE.
  - A zone piece is held until the robot has left that piece, i.e. reached its end node, not
    when it leaves the zone's border: an edge that touches a zone is held as a whole, so a robot
    past the zone's border on such an edge still holds it, and a robot behind it waits longer
    than it must. (Step Z1; the module stays on the safe side.)
  - Refused or cancelled orders (step Z2) are passed on by botsim's adapter
    (`crates/server/src/traffic_policy.rs`, `route_dropped`). The module cuts the route at the
    last node released to the robot, and what was released and is not left stays held until
    the robot is proven not to drive it: a cancel confirmed (`cancelOrder` FINISHED, or FAILED
    with NO_ORDER_TO_CANCEL, the robot not driving, on a node, with nothing left), or a new order
    refused and never taken (the robot not driving, on the order's first node, with nothing of
    the order left, and its state naming another order). A route never sent is freed at once.
    The first is the module's confirmation (`cancelled`). The second goes beyond the module's
    own wording: it needs no cancel, since the robot never took the order.
  - Limits of the proofs: they read the robot's state only, not the refusal error (an error may
    be stale when an order id is sent again). A robot whose state no longer lists its cancel
    action keeps what it held, for good.
  - The controller can only be told nodes to keep clear of.

## Tests

```sh
cargo test -p botsim-traffic
# a million random cases per kind; takes minutes
cargo test -p botsim-traffic --release many_cases -- --ignored --nocapture
```

The random cases compare how a route is placed (`add`, `change`, `new_order`) with trying
every order. They use the module's own grouping of conflicts, list edge pairs only, and do
not check that no longer part of a route could have been taken. `change_whole` is compared
in the same way without a limit and under each of the horizons below, in the states driven
fleets come to: taken exactly as far as the claims allow, refused only where that part has
no valid choice, and then nothing changed.

The order graph keeps the orders by pair of robots, shared between its copies until one
writes, and searches for cycles only over the orders no other one implies (why that gives
the same answers: [`src/graph.rs`](src/graph.rs)). Random operations on it are compared with
a plain graph that keeps one set of orders and walks them one by one: every answer, what it
holds after each step, and that earlier copies stay as they were.

Where a route is placed, one search judges all the groups in which its robot is to wait,
and one more follows each group that is turned round (why that is enough:
[`src/graph.rs`](src/graph.rs)). In all tests every placement is also made the plain way,
with a search for each group and all of them again after a turn, and must give the same
orders or the same refusal; random fleets in which each kind of placement is counted, and
random graphs, check the same.

Skipping attempts is checked in two ways on random fleets, driven on, changed, cut short,
cancelled and given new orders: a module that makes every attempt must answer every call and
keep every route and order as the one that skips does; and in all other tests an attempt that
would be skipped is made all the same and must fail again and change nothing.

Random fleets are also driven under horizons of 1, 2, 3 and 5 nodes, with and without whole
stretches (their layouts have none, so every second node counts as inside one). Checked after
the steps: no release gives a piece that conflicts with a held one; every conflict between two
parts has an order; no part ends beyond what the claims allow; no order is lost when a part
grows; each longer part agrees with trying every choice for the conflicts without an order;
skipping comes to the same as trying always; and the orders are those of the plain way with a
search for each group.
