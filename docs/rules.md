# botsim: rules and decisions

This file lists the rules the simulator and the bundled baseline controller
follow, and where a rule is a decision (marked **S&lt;n&gt;**, the numbered question
in the project journal) rather than something the standards prescribe. It is
meant to be kept up to date with the code and to be the source for a later
user document.

Standards: VDA 5050 version 3.0.1 (orders, state, instant actions) and VDMA
LIF 2.0 (layouts).

## 1. Time and the world

- Time is a fixed step (`time_step` in the scenario, in seconds). There is no
  default: the scenario must give it. Time is counted in steps, never read from
  the clock, so a run is repeatable.
- One step: the controller reads states and sends orders (with a `[server] cycle`
  above the time step only in every n-th step, §11), then every robot moves (in
  the order they were added), then collisions are checked.
- Message times are simulated time on top of the scenario's `start_time` (UTC),
  in milliseconds. Each robot numbers its state reports 0, 1, 2, … (the VDA 5050
  `headerId`), and so does each door and lift.
- A robot is identified by `manufacturer` + `serialNumber`, as in the VDA 5050
  topic. Serial numbers are `<serial_prefix>-001`, `-002`, ….
- A layout (LIF) can have several maps (levels); every node and every robot
  pose carries a `mapId`. Robots on different maps never collide. Lifts are
  simulated (§7f, §7g); doors on layout edges are separate peripherals (§7h).

## 1a. Message delay (**S58**)

- Without a delay (the default) the controller and the robots exchange messages
  within the step: an order is received at once and the robot answers at once;
  the controller reads the robot's state as it is now.
- With `message_delay` (scenario, seconds, rounded to whole steps) every message
  takes that long **in each direction**: orders, instant actions, responses and
  zone sets arrive at the robot that many steps after they were sent (in the
  order they were sent), and the state reports the controller gets are that many
  steps old. Before the first report has "arrived" the controller sees the first
  one. A round trip (an order and the state that shows it) takes twice the delay.
- **The robot's answer to an order is not returned any more:** the sender gets
  "in transit" and learns the outcome from the state — the `orderId` of the
  state, or an error that names the order (as in VDA 5050).
- Only the messages to and from robots are delayed. **Lift and door commands and
  what the controller gets from lifts and doors are instant**, and so is
  everything the simulator itself looks at (collisions, deadlocks, the observer,
  metrics).
- **Baseline:** it uses no answer, with or without a delay. It takes every order
  and update it sends as accepted and learns of a refusal from the state: one that
  does not show the order or update yet and has an error that names the order, or
  a new `ORIENTATION_UNREACHABLE` error for an edge it sent (that error names only
  the edge). Without a delay this is the step after the one in which it sent. A
  refused new order: the job is given up (job refused, what was reserved for it is
  released, a lift or door it was given is given back). A refused update: the
  order is cancelled, and once the state lists the `cancelOrder` and the robot has
  stopped, the job is given up. Releases, re-routing and the end of a job are all
  decided on the state as it is, with a delay an old one, so a robot may reach the
  end of its released route before the next update arrives and wait there.
- Not yet: a different delay per direction or per robot, random delays or lost
  messages, a delay for the lift and door commands.

## 1b. The controller's messages (VDA 5050 meaning)

(How the controller takes them in, cycle by cycle: §1c.)

The controller sees the robots only through these messages (S61 lists what is
and is not a message yet). Inside the program the controller and the simulated
robots speak their compact form, `botsim-link`: it has the meaning of VDA 5050
and nothing that VDA 5050 cannot express, and nothing is translated. Robots are
named by their numbers, in the order of the scenario.

The translator `botsim-vda` makes VDA 5050 messages of them and reads those. A
**route through `vda`** takes every message to a robot and every report of a
robot through that translation and back; it tests the translation without real
robots and is used by the tests only (`botsim::vda_route`). What the translator
refuses of a message to a robot then shows in that robot's errors, like the
robot's own refusals; a state it refuses whole counts as one that has not
arrived, so the controller has no new report of that robot (§1c).

A message with numbers that name nothing (a node, edge or map outside the layout,
a robot, lift or door that is not there) is refused by the robot or the
simulator; it never stops the program.

| Direction | Message | State |
|---|---|---|
| to the robot | `order` | done (§3) |
| to the robot | `instantActions` | done: `cancelOrder`, `startCharging`, `stopCharging`, `enableZoneSet`, `deleteZoneSet` (§5) |
| to the robot | `responses` (answers to zone requests) | done (§7e) |
| to the robot | `zoneSet` + instant actions `enableZoneSet` / `deleteZoneSet` | done (**S62**, §7c): the scenario's zone set file is the *site's* zone set; the baseline controller sends it to every robot and enables it |
| from the robot | `state` | done (§3); delayed with a message delay (§1a) |
| from the robot | `factsheet` | done (**S61**): `World::factsheet(id)` is the factsheet the robot's spec was made from, with the robot's own header (manufacturer, serial number, protocol version, time now, `headerId` 0); not delayed. The baseline gets each robot's type (`manufacturer`, `seriesName`) from it |
| from the robot | `visualization` | **not planned** (S66 discussion): it is the standard's optional topic for a high-rate position and path feed to outside visualization tools (never used by fleet control for logic). Viewers and recorders use the observer port (§7b), which shows the whole world; the message would only matter once an MQTT adapter feeds an outside tool |

Lift and door commands are not VDA 5050; they have their own ports (§7f, §7h).
The commands to lifts and doors and their states are `botsim-link`'s too and name
each lift and door by its number.

## 1c. The server's cycle: reports, silent robots, time

- The controller works in **cycles**. It reads no clock: each cycle is given the
  time, in whole milliseconds, and an **inbox** with what has arrived since the
  cycle before (robot state reports, lift states, new jobs), and gives back an
  **outbox** (the messages, why each robot is held back, the reservations for a
  watcher). In `botsim`'s runs there is one cycle in every step.
- **Newest report:** an inbox may hold none or several reports of a robot or
  lift, in any order. Of a robot's, the one with the latest time in its header
  counts, of equal times the higher sequence number, of equal headers the later in
  the list. A robot has a **new report** in a cycle if the inbox holds one that is
  not older than the one the controller kept; the very same one again counts. **A
  robot whose clock goes back is held back** until its time has passed that of the
  kept report. Of a lift's states the newest in the inbox counts; none is kept.
  Reports of robots or lifts the site does not have are not looked at.
- **Before every robot of the fleet has reported once**, nothing new goes to
  anyone: no task, release, order, instant action, zone set, answer or device
  command, because the controller cannot know where a robot it has not heard
  stands. Reports and jobs are taken.
- **A silent robot** (none new in a cycle, after that) holds back only itself:
  - nothing is sent to it, and its kept report is not looked at again for
    refusals, an arrival, a release, another route or waiting;
  - what it holds stays held: its nodes and edges (it still claims the node of its
    kept report when it has no route), its zone grants and place in the queue, its
    lift and door. No zone is granted to it, and go-first neither lets it go first
    nor takes anything from it;
  - the dispatcher sees it as not ready, one with a task as busy;
  - a lift it owns is not sent on or let go (while the robot has not been seen in
    the cabin it is only called to the entrance again); its door is asked open as
    before. A ride starts only in a cycle with a new report of the robot and a
    state of the lift that names it.
- The rule is strict: a real robot that stands still may report only every 30 s,
  and is released only in the cycles with its report.
- **A report beyond the release:** a report further along the route than what has
  been released to the robot does not fit what was sent. In that cycle the traffic
  rules are not asked how far the robot's route may go, no lift or door is claimed
  for it, its route is not changed and nothing of its route is released; what the
  robot holds stays held. The rest of the cycle still sees the robot: a zone request
  of it can be answered, go-first can still take a node or edge over for it, and on
  a trip to a parking place it can still be given a job.
- **Recording and replay:** the controller decides on nothing but what it is made
  from, the time and the inbox of each cycle. `botsim --record-inputs` writes these
  to a file with two checksums per cycle (the outbox, the state left), and
  `botsim --replay` runs the same cycles from that file alone and names the first
  that differs ([botsim-replay](../crates/replay/README.md)); with
  `--messages-only` it compares the outbox only. Same results are promised only
  for the same build on the same kind of machine.
- **What a cycle changed:** the controller lists the robots with a new report and
  those whose route changed, and nothing else (no lifts, doors, jobs or claims).
- **Time:** the controller's clock is the latest time it has been given. A time
  that does not advance or goes back counts nothing; a jump counts in full.
  Timeouts are in seconds. A robot's waiting (the metric, the baseline's wait
  timeouts, the wait for a charger) counts the time since the cycle with its report
  before, so a robot that reports rarely is timed correctly, and after a long
  silence the whole of it counts if the new report shows it waiting. A wait is
  seen only in cycles.
- The simulator's time step need not be a whole number of milliseconds; the time
  between two cycles then differs from the step by up to 1 ms, and waiting figures
  and the cycle in which a timeout ends can differ slightly.

## 2. Robot motion

- **Differential**, **omnidirectional** (**S63**) and **three-wheel** (car-like,
  **S70**) robots are supported.
- The robot's position is its kinematic center. Its body (a rectangle or a
  circle) is taken from the factsheet and turns with the heading.
- Speed and acceleration limits come from the factsheet. If the factsheet has
  no maximum angular speed, 1.0 rad/s is used (**S7**).
- **Loaded speed.** A real robot is often slower with a load (a pallet robot: 2.0
  m/s empty, 1.5 m/s loaded). The factsheet has one `maximumSpeed`, so the
  scenario gives the speed with a load, `loaded_speed` of the `[[robot]]` group
  (above 0, not above `maximumSpeed`, else the scenario is refused). A robot
  carries a load from a **finished `pick` action** to the next finished `drop`
  action; while it does, its top speed is the loaded speed (the lower of it and
  the edge's and the curve's limits). A new order starts without a load. The
  acceleration limits stay the same. A robot without `loaded_speed` drives the
  same with and without a load. A random speed factor (**S36**) scales both.
- On an edge the robot accelerates, cruises and brakes to stop at the end
  node, unless it drives through the node (next point).
- **Driving through nodes (S66).** With `drive_through_nodes` (scenario, default
  `true`; the simulator's world has it off until `World::set_pass_through(true)`) a robot
  does **not** stop at a node when
  - the next edge is part of the **released** route (the end of the base, with
    the horizon behind it, is a stop),
  - nothing is to be done at the node (**no actions**: `pick`, `drop`, … stop it),
  - it goes **straight on** (same direction) and needs no turn (a corner, or an
    orientation it does not have yet, means a stop and a turn),
  - the next edge is not one it must not start yet (a RELEASE zone not granted, a
    door that is not open), and is not a **door's edge** or a **lift ride** (it
    stops in front of those, so the door or lift can be seen ready from a
    standstill),
  - and it is not being stopped (hold, zone release lost, safety stop, a
    cancelled order).
  Its speed at the node is then the lowest of the two edges' speed limits, and low
  enough to stop at the end of the next edge. The node counts as reached when the
  robot gets to it (the state's `lastNodeId` changes then), so the controller's
  release window (2 nodes ahead) is wide enough for it to keep going; with late
  orders it stops at the end of what it has and goes on when the update arrives.
  - Simplifications: the distance left over in the step in which a node is
    reached is dropped (at most one step's travel, 7.5 cm at 1.5 m/s); a
    `cancelOrder` while driving through a node cannot always stop at the next
    node within the deceleration limit (the speed then drops to 0 at that node);
    turning corners without stopping (blending) is not modelled.
- At a node it turns on the spot to the heading of the next edge, then drives.
- Heading on an edge (**S9**, **S13**): no orientation given → always drive
  forwards. Orientation 0 → forwards, π → backwards (3.14 is accepted for π,
  tolerance 0.01 rad). Any other value is refused (`ORIENTATION_UNREACHABLE`).
- **Rotation allowed at nodes (S64).** The LIF can say, per edge and robot type,
  which ways a robot may turn on the spot at the edge's start node
  (`rotationAtStartNodeAllowed`) and end node (`rotationAtEndNodeAllowed`):
  `NONE`, `CCW`, `CW` or `BOTH` (default). At a node where a robot comes in on one
  edge and leaves on another, the two rules are **combined as a boolean and**
  (LIF §8.3.13.1): `BOTH` + `CCW` = `CCW`, `CW` + `CCW` = nothing. For the first
  edge of an order only its start node rule counts (how the robot came is not
  known); an order update continues from the last edge of what was planned.
  - When the robot has to turn (its heading is not the heading the next edge
    needs), it takes the **shorter way if it is allowed**, else the **other way
    round** (up to 270°), and if no direction is allowed the **order (or update)
    is refused** (`NO_ROUTE_TO_TARGET`, the text names the edge and the node) —
    when it is received, not when the robot gets there.
  - Applies to differential robots and to omnidirectional robots that must turn
    (a named orientation); an omnidirectional robot without orientation keeps its
    heading and never needs a turn (§ above). A lift ride resets the rule (the
    robot is in a cabin).
  - **The baseline controller plans around these rules (S73, §9):** it does not
    send a route that needs a turn the robot cannot make.
  - **A planner can ask the layout (S71):** `Graph::can_follow(prev, next, kinematics,
    manufacturer, series)` says whether a robot that has driven edge `prev` can drive
    edge `next` (no orientation given), and `Graph::can_start(heading, end_rotation,
    edge, …)` the same for the first edge from a known heading. They apply the same
    rules as the robot (rotation rules for a differential robot, "no turn on the
    spot" for a three-wheel robot, nothing for an omnidirectional one, §2) and are
    tested against the robot's own acceptance of an order. The baseline uses them
    (S73).
  - Not yet: `maximumRotationSpeed` per edge; rotation while driving
    (`reachOrientationBeforeEntering = false`).
- **Omnidirectional robots (S63).** Heading and travel direction are
  independent: the robot travels along the edge whatever it faces.
  - With **no orientation** in the order it **keeps its heading** (the standard
    lets the robot choose; for a differential robot S13 says "forwards"). A robot
    that never turns is faster than a differential robot on a route with corners.
  - **The baseline sends the layout's orientation (S98):** for an omnidirectional
    robot every edge of an order carries `orientationType` and `orientation` from
    the LIF (the first of `mobileRobotOrientations` for the type; the graph keeps
    it as `EdgeTypeProps::orientation`, `Graph::edge_orientation`). With the usual
    `TANGENTIAL` 0 the robot faces along its road, turning on the spot at the node.
    Before, no order named one and the robot kept its start heading across its road
    (72 % of the time more than 40° off its travel in warehouse 4). Other robot
    types get no orientation (they drive forwards).
  - With an orientation: `TANGENTIAL` is relative to the edge direction (any
    value, not only 0 and π); `GLOBAL` is relative to the map (valid for
    omnidirectional robots only). The robot **reaches the orientation before it
    enters the edge** (turning on the spot at the node) and keeps it. The LIF
    option `reachOrientationBeforeEntering = false` (turn while driving) is not
    modelled.
  - The state's `velocity` has `vx` and `vy` in the robot frame (x forward, y
    left): the speed along the edge split by the angle between travel and
    heading, so a robot facing east and driving north has `vy` = speed. The
    observer's `speed` is the speed over the ground for a robot that moves
    sideways (the signed speed along the heading otherwise).
  - The protective field (§7a) looks the way the robot travels, so it also works
    for sideways travel. Not modelled: the width of the body across the travel
    direction for a door (§7h) is taken across the heading; accelerations are
    the same in every direction.
- **Curved edges (S69).** An edge is a straight line unless the LIF gives the
  robot's type a **`trajectory`**: a NURBS curve (`degree`, default 1; `knotVector`,
  default uniform and clamped; `controlPoints` with `weight`, default 1) in the edge's
  properties for that type. So the same edge can be straight for one type and curved
  for another.
  - The layout is checked when it is read: a valid curve (degree ≥ 1, at least
    degree + 1 finite control points, weights above 0, a knot vector of the right
    length that does not decrease) that **starts at the start node and ends at the
    end node** of its edge (5 cm tolerance); otherwise an error naming the edge.
  - The curve is **sampled every 2 cm** into a path with a length; the robot
    follows it, and the trip is as long as the curve. The edge's `length` in the
    graph stays the straight distance between the nodes; the baseline's **route
    costs** use the length of the curve for the robot's type (S74,
    `Graph::edge_travel_length`).
  - **Heading follows the direction of the path** for a differential robot (forwards;
    backwards with orientation π, then the heading is against the direction) and
    for an omnidirectional robot with a tangential orientation (that angle to the
    direction). At a node it turns on the spot to the direction the curve **starts**
    in, as for a straight edge; on the curve it turns with it, and ends with the
    direction the curve **ends** in. A global orientation, or none for an
    omnidirectional robot (§ above), keeps the heading fixed: the robot then drives
    the curve sideways. The state's `omega` is the speed times the curvature.
  - **Driving through nodes** (§ above) works where the end direction of one edge is
    the start direction of the next (the curves join smoothly); a kink is a stop and
    a turn.
  - The protective field (§7a) and the checks that look the way the robot goes use the
    direction of the path where the robot is.
  - **Speed on a curve (S70):** where the heading follows the path, the robot turns at
    speed × curvature, which may not exceed its maximum angular speed. So on a curve
    the speed is at most (maximum angular speed) / (sharpest curvature of the edge),
    one limit for the whole edge, besides the robot's and the edge's own limits.
    This holds for every kinematics (a differential robot slows down in a tight curve
    too). The LIF `corridor` does not move the robot: it follows the curve.
  - **Corridor:** every edge of an order carries the layout's `corridor` for the
    robot's type: the two widths, `corridorReferencePoint` as the layout says
    (`KINEMATIC_CENTER` if it says nothing) and `releaseRequired` true (the robot
    must ask before it leaves the edge). A node where the route goes straight on
    between two such edges, with no action there, carries an `allowedDeviationXY`
    across the line (0.1 m along it, assumed). A simulated robot with a thing on its
    line asks to go round it and, once granted, drives round, also beside such
    nodes; over a node only if it drives through nodes (`drive_through_nodes`). A
    cancelled order does not stop it beside a node: it finishes the way. Off the
    line it goes at most 0.3 m/s (the scenario's `drive_round_speed`) and its
    protective field stays on; the way is planned so that the field does not reach
    the thing it passes. If the way round needs edges that are not released yet (the
    order goes straight on there), the robot stands where that way would begin and
    looks again when more is released, but not short of the last node in front of
    the thing. Until a robot asks, the conflicts and the release are as without the
    corridor.
    Where the way would begin the robot first stands for 3 s, and asks only if the
    thing is still on the same spot; if it has gone or moved, the robot drives on.
    It does not know what the thing is: a chair and a person are the same to it.
  - **Three-wheel (car-like) robots (S70).** The factsheet has no field for a turning
    radius, so these limits are the simulator's own choice:
    - It **cannot turn on the spot**. An edge must start in the direction the robot
      heads at that node (a little less than 1 degree, 0.02 rad, off counts as aligned
      and is set right). If not, the order is refused (`NO_ROUTE_TO_TARGET`, with a
      message that names the edge and the node). Rotation rules at nodes (S64) do not
      matter for it. A robot standing on a node must therefore already face the way
      its first edge starts.
    - It **may drive backwards** (orientation π on the edge), but only if it already
      heads that way: turning around is turning on the spot.
    - A curve is refused if the speed limit above is lower than the **lowest speed
      the robot can drive** (factsheet `minimumSpeed`): the smallest radius is
      `minimumSpeed / maximumAngularSpeed`. With the factsheet's usual values this is
      small (0.1 m/s and 1 rad/s give 0.1 m); a factsheet with a high minimum speed
      and a low angular speed gives a larger radius.
    - **The baseline plans around the turns** (S73, §9). What it does not know is
      how tight a curve may be (the limit above): if the robot refuses an order
      (the first one: the job is listed as rejected and not tried again) or an order
      *update* (the baseline then sends `cancelOrder`, keeps what the robot holds
      until it has stopped, it brakes to the next node, and lists the job as rejected
      with the robot's error, `NO_ROUTE_TO_TARGET`), the job is given up. The same
      happens if a robot refuses a changed route (re-routing, §9). The baseline sees
      a refusal in the robot's state (§1a). A layout for car-like robots needs
      rounded corners (trajectories); where there is no route without a sharp turn,
      the job waits in the queue.
  - **No panic (project rule):** a robot refusing an order is a result of the
    scenario, not a fault of the simulator; the controller must not stop the run
    for it.
  - **Fix found on the way (S70):** an order update that continued a curved edge
    started from the *start* heading of that edge, not from the heading the curve ends
    with, so the first edge of the update could be refused or turned for nothing.
- Edges are straight lines (without a trajectory); their length is the distance
  between the nodes.
- **Robot types in the layout (S55).** The LIF lists, for every node and edge,
  the robot types (`manufacturer` + `seriesName`) that may use it
  (`mobileRobotTypeNodeProperties`, `mobileRobotTypeEdgeProperties`; "a robot
  type without an entry may not use the node/edge"). A robot's type is the one in
  its factsheet. So:
  - A robot **cannot be placed** on a node its type may not use (the scenario
    names the node and the type).
  - An order with a **node or edge the type may not use** is refused
    (`NO_ROUTE_TO_TARGET`, the nearest predefined error; the text names the node
    or edge). An edge may be used only if it lists the type **and** both its end
    nodes do.
  - **Speed limit:** an edge's `maximumSpeed` for the robot's type limits the
    speed on that edge (the robot's own limit still applies; it brakes to stop at
    the end node as always). A `maximumSpeed` of 0 or less is an error when the
    layout is read (a robot could never drive the edge).
  - **Baseline:** routes are planned per robot type, over the edges the type may
    use; a job goes to the nearest free robot that has a route for it; a job no
    robot type can do waits (it is not refused) (§9).
  - The test layouts therefore list the robot type used in the tests (the
    official LIF example 14 names `Manufacturer_A` / `Series_1`; the copies used
    in tests were changed to `ACME` / `X1`).
  - Not yet: the other per-type properties (own trajectory, leaving the edge
    within the corridor, orientations and rotation rules, `maximumRotationSpeed`,
    load restrictions, required and forbidden actions); travel time (not length) as
    the route cost.

## 3. Orders (VDA 5050)

- Sequence numbers are shared by nodes and edges: node 0, edge 1, node 2, ….
  The first node of an order is always released. After an unreleased element
  nothing released may follow. The released part is the *base*, the rest the
  *horizon*.
- The robot drives the base only. At the end of the base it waits; an order
  *update* (same `orderId`, higher `orderUpdateId`, starting at the last base
  node) extends it.
- Acceptance order (Figure 8 of the standard):
  1. the order must be valid, else `VALIDATION_FAILURE` or `NO_ROUTE_TO_TARGET`:
     its nodes and edges are in the layout, each edge connects its two nodes, a
     new order starts at `sequenceId` 0. (An order in the compact form of
     `botsim-link` cannot have wrong counts, `sequenceId`s with gaps or broken
     release rules; for a VDA 5050 message the translator `botsim-vda` checks
     those, and the names);
  2. a new `orderId` is accepted only if the robot is idle (else
     `OTHER_ORDER_ACTIVE`), `orderUpdateId` is 0, and the first node is where
     the robot stands within 0.1 m (else `START_NODE_OUT_OF_RANGE`);
  3. the same `orderId` is an update: lower id → `OUTDATED_ORDER_UPDATE`,
     same id → `SAME_ORDER_UPDATE_ID`, after a cancel →
     `ORDER_UPDATE_FOLLOWING_CANCEL`; it must start at the end of the base, with
     the `sequenceId` of that node (the numbers of an order run on through its
     updates, VDA 5050 §6.1), else `VALIDATION_FAILURE`.
- A refused message changes nothing; its error stays in the state until a new
  order or update is accepted.
- An order is finished only when all its actions are finished.

## 4. Actions

- Node actions run when the robot reaches the node (the node counts as
  reached before its actions). Blocking types follow §6.2.2 of the standard:
  NONE (driving and parallel actions allowed), SOFT (parallel allowed, no
  driving), SINGLE (driving allowed, runs alone), HARD (neither).
- Actions take simulated time. `action_time` in the scenario is the default
  duration, `[robot.action_times]` sets it per action type. `pick` and `drop`
  take 5 s unless the scenario says otherwise (**S30**).
- **Shelf lift** (optional): with `lift_speed` (m/s) on a robot group and a
  `[shelves]` section (`min_height`, `max_height`, m), a `pick` or `drop` at a
  station of `stationType` `shelf` also takes the fork up to the shelf and down
  again: `2 × (height − min_height) / lift_speed` more. The height is drawn
  evenly between the two for each job and action type, from the scenario seed, so
  the same job has the same height whichever robot takes it. Other stations take
  no lift time.
- Not yet: edge actions, failing or paused actions.

## 5. Instant actions

- Every instant action received is listed with its status among the state's
  instant action states, and stays listed.
- `cancelOrder` (optional parameter `orderId`): the robot brakes to the next
  node and stops; running and waiting actions become FAILED; the instant action
  is RUNNING until all movement has stopped, then FINISHED. Order ids are kept.
  With no active order or a wrong `orderId` it fails with `NO_ORDER_TO_CANCEL`.
- `startPause`: the robot brakes and stands, and turns no more; actions run on.
  It is RUNNING until the robot has stopped, then FINISHED. `stopPause` lets the
  robot go on and is finished at once; a `startPause` still RUNNING becomes
  FAILED. botsim's own controller sends neither.
- `stateRequest` and `factsheetRequest`: finished at once. Over MQTT a
  `factsheetRequest` is answered with the factsheet.
- `startCharging` and `stopCharging`: finished at once; `startCharging` fails if
  the robot has no battery or does not stand on a charger (§10a).
- `enableZoneSet` and `deleteZoneSet` (parameter `zoneSetId`; **S62**, §7c):
  finished at once; they fail if the robot has no such zone set, and
  `deleteZoneSet` also if it is enabled. Enabling one disables the others.
- Every other instant action type fails. All these failures except that of
  `cancelOrder` have the error `INVALID_INSTANT_ACTION`. The error of a failed
  instant action names its `actionId` and stays in the state until a new order or
  update is accepted.
- Simplification: every action can be cancelled.

## 6. State report

- Built from the robot's real state, in the compact form of `botsim-link`. The
  tests translate it to the VDA 5050 `state` message and check that against the
  official schema; the names below are those of the message.
- `nodeStates` / `edgeStates` list everything still ahead (base and horizon);
  the first node of an order is never listed; `lastNodeId` is the last node
  reached. `driving` is true while driving or turning on the spot.
- The charge and whether the robot is charging come from its battery model
  (§10a); a robot without one reports 100 %, not charging (a permanently powered
  robot).
- Placeholders: operating mode AUTOMATIC, no emergency stop, no loads.
- Errors use the 28 predefined error types of the standard (Table 9), as an
  enumeration (**S20**).

## 7. Collisions

- After every step each pair of robots on the same map is tested for overlap
  (rectangle or circle, filled; **touching counts as overlap**).
- A collision is recorded when two robots *start* to overlap, once per
  contact; they must separate before a new contact counts again.
- Robots do not react to a collision itself; they brake *before* one with the
  onboard safety stop (section 7a). The count must be 0 for a good controller.

## 7a. Onboard safety stop (**S54**)

- Every robot has a **protective field** ahead of it, in the direction of
  **travel** (the direction of the edge, not the heading: a robot driving
  backwards looks backwards). If the body of **another robot** is in the field,
  the robot **brakes with its maximum deceleration and stands still** until the
  field is clear; then it goes on with its order. A robot standing at a node has
  no field, and a robot that is turning does not look for other robots.
- **Field:** a rectangle that starts at the front of the robot's body and is as
  wide as the body plus **0.1 m** on each side. Its length is the braking
  distance at the present speed (`v² / (2 d)`) plus the distance covered in one
  time step plus a margin of **0.3 m**. The margins are our choice, not from a
  standard.
- **On a curve the field bends** with the way ahead: where the path turns within
  that length (an arc, a way round something), the field is what lies ahead of
  the body's front at each place on the way, with the same 0.1 m at the sides,
  and what the body itself passes over. It follows the way only where the robot
  goes on without turning; at a node where it turns, and where its way ends, it
  looks straight on. On a straight way it is the rectangle above. The layout's
  conflict map still takes the straight field at each place of an edge.
- The robot reports a **protective field violation** in its state while it is
  stopped by the field. Like a random stop (S37), this **does not count as
  waiting** in the waiting metric (the controller sees only the state). The
  world's own deadlock check does count it: a robot stopped by another robot
  waits for that robot, so two robots stopped head-on are a deadlock.
- The check uses the same broad phase as the collision check (§13) and the
  positions after each step, so a robot reacts one step (0.05 s) later; the
  length of one step is part of the field for that reason.
- **Switch:** scenario key `safety_stop` (default `true`); `false` lets robots
  drive into each other, which is what the collision tests need. In the simulator
  library the world has it off until `set_safety_stop(true)`.
- Robots, the obstacles of the scenario and its people (both below) are seen;
  there are no walls yet. Observer status `Obstructed`.
- **Meaning for the collision count:** with the stop on, a controller that
  releases a robot onto a node another robot stands on makes the robot stop
  (waiting, perhaps a deadlock) instead of colliding; collisions then only show
  modelling gaps, as the brief says (edges that cross without a node, a robot
  placed on another, nodes closer than a robot is long).
- Not yet: the field depending on the load, walls, a speed reduction
  before stopping (the robot brakes at full deceleration when the field is
  blocked, and only when the other robot is already inside it).

### Obstacles

- `[[obstacle]]` in the scenario: a circle on a floor (a chair, a standing
  person) that appears at `from` and is removed at `until`.
- With `safety_stop` on, a robot whose field meets one brakes and stands until it
  is removed. While the robot turns on the spot, it looks close around its body
  instead: 0.1 m on every side, plus how far its outermost corner goes in one time
  step. This field turns with the body, so a robot stops part way through a turn
  if it comes to a thing, and a thing beside a small turn does not hold it. (MiR250:
  80 mm when it pivots; Omron OL: 0.23 m.)
- Where the edge's corridor has room, the robot stands for 3 s, then asks the
  controller and drives round it (above). Otherwise the controller does not know
  of it: it keeps the robot's reservations.
- An obstacle that is due appears only when no robot's body or field (also the one
  around a turning robot) meets its spot.
- The summary counts the `stops` for obstacles, the `stopped_seconds` and the
  `contacts` (a robot's body ran into one). These stops are not in
  `safety_stops`.

### People

- `[[walk]]` in the scenario: a route people walk on a floor. `id`, `map`,
  `points` (`[[x, y], ...]` in metres), `per_hour`, `speed` (m/s), `stand`
  (seconds at the last point or at the place, 0 without it; or `[least, most]`:
  each person draws their own when they arrive, evenly between the two, on a
  stream of its own, assumed), `diameter` (0.5 without it),
  `width` (2.5 without it), and `seats` and `standing_places` (`[[x, y], ...]`,
  both empty without them).
- People come at random times, `per_hour` on average (at most 3600), walk the
  route, stand at its end and are gone. The times are drawn from the seed and
  the walk's `id`, on a stream of their own.
- A walk with `seats` or `standing_places` is a visit. At the route's end each
  person takes the nearest free chair of the walk, with none the nearest free
  standing place, goes straight to it and stays their `stand` seconds. Then they go
  back to where they left the route, walk it the other way and are gone at its
  start. With no place free they turn back at once. A place is taken from when
  it is chosen until they leave it, for all walks of the floor: two places
  nearer each other than a person's diameter count as one.
- A walk with `ride` goes on by lift (assumed rules): its `points` end at the
  door of the `[[lift]]` `ride.lift`, and from it its people are at the first of
  `ride.points` on the floor `ride.map`. Chairs, standing places and the
  standing at the end are there, and a visit comes back down the same way. In
  the cabin they are on no floor.
- A lift that people ride has `people`, the most in its cabin, and no `stops`:
  people and robots do not share one. Its cabin moves as any lift does (§7f),
  and the world calls it and closes its door. Those inside come first: an idle
  cabin goes where they go, else to who has waited the longest.
- Waiting for it: 3 m from the door a person takes a free spot round it, at
  least 1 m from the door and 1 m from the ways people take to and from the
  door (their first 6 m), and stands there. One whom people keep from the door
  or their spot for 2 s waits where they are (up to 8 m from the door). Robots
  stop for those who wait as for anyone.
- With the door open, those inside who are there for that floor get out first,
  then the waiting get in, the longest waiting first, up to `people`, one each
  second. One on the way in walks through the others. The door closes when
  nobody is left to get out and no one can or waits to get in, or after 10 s
  and twice the seconds all places take to fill. Who did not fit waits for the
  next trip.
- People keep out of each other (assumed rules). A person does not step into
  another one and steps around one ahead, inside `width`, to their own right
  where both sides are as good. With no room they wait, and after 3 s take any
  free way round. One held by people for 3 s with no way round walks through
  them until they are clear; so does one still held 3 s later. A person appears
  beside those at the start of their line.
- Without chairs or standing places, people standing at the end of the route are
  in nobody's way: others walk through them and may stand where they stand.
- Each person walks a line of their own: beside the route, to the left or to
  the right, with their whole body inside `width`. Now and then they cross to
  the other side (every 10 m of route on average, over 3 m of it; both
  assumed). These are drawn from the seed and the walk's `id` too.
- People give way to robots. A person does not step into a robot's body, nor
  into the field of a moving robot (the one around its body while it turns): they
  wait, without looking ahead at where the field will be. One who is in it
  already goes on only if that takes them away from the robot.
- A standing robot is only its body: the person steps around it, inside
  `width` if there is room there and farther out (up to 10 m) if there is not,
  stepping back first where they are too close. One who has got no farther for
  3 s (assumed) looks for any free way round, to 1.5 m past where they had got,
  and takes it. So a standing robot never keeps a person where they are for
  good.
- A person never steps back for a moving robot: on the way back to their line
  they walk on beside it, or wait.
- A person appears at the start of their line, beside a robot that stands
  there, once no moving robot's field is there.
- With `safety_stop` on, a robot's protective field (also the one while it turns) stops
  for a person, and it goes round one who stays on its line as it goes round any
  thing (above): it cannot tell them apart.
- The summary counts, under `people`: the robots' `stops` for people and the
  `stopped_seconds`, the `contacts_by_robot` (a moving robot ran into a person)
  and `contacts_by_person` (a person into a standing robot), and how long people
  waited for robots (`waited_seconds`, `longest_wait_seconds`): the time in which
  a person got no farther on their way than they had been, standing, or going to
  the side or back. These stops are not in `safety_stops`. The same for other
  people (`waited_for_people_seconds`, `longest_wait_for_people_seconds`), the
  `squeezes` (times one began to walk through people), and of the visits those
  who got to a chair (`sat`), to a standing place (`stood`) or found neither
  free (`turned_back`). For each lift people ride, `lifts` gives `rides` (those
  who got out at their floor), `mean_wait_seconds` and `longest_wait_seconds`
  (from coming near the lift until let in) and `left_behind` (times the door
  closed with somebody still waiting on that floor).
- There are no obstacles or doors for people.
- Walls exist only with `[site] geometry`: nobody steps through a wall, rack or
  shelf of that file, on their way, beside it, round a robot or through people.
  It is their centre that stays on its side; a body may overlap a wall a little.
  A chair behind a wall is not taken, and one who has a robot and walls all
  around waits. Robots do not see the file.
- A walk's `points` need not follow the passages: a piece between two points that
  goes through a wall is replaced by the way round, so two points, where people
  enter and where they go, are enough. It is the shortest way that keeps 1 m
  from the walls where there is room (assumed), searched over places 0.2 m apart
  and then straightened, once when the scenario is loaded. A narrow doorway
  counts as longer than it is, so a corridor is taken rather than the way in and
  out of a room beside it; a room with wide doors can still be walked through,
  as the walls do not say what is a room. No way round is an error. Give more
  points to make people go a certain way.
- A recording carries where each person is, and the viewer draws them.

## 7b. Observer port (for viewers and recorders)

- The simulator has a **read-only observer port**, so a viewer or recording
  file can be added later without tying the simulator to any particular
  library (**U5**: no Rerun for now). The simulator never depends on a viewer.
- When an observer is attached it gets the **layout** once (maps, nodes, edges)
  and **snapshots**, after every step or, like a frame rate, only every chosen
  interval of simulated time (rounded to whole steps; the snapshot is only
  built when due; what happens between two snapshots is not seen by the
  observer, but the simulator still counts it): the time; for every robot its id, map,
  pose, body outline, status (idle, driving, turning, acting, waiting for
  release, held by a disturbance), speed, order id, last node, and the nodes and
  edges still ahead split into **released** and **planned** (horizon); the
  controller's **reservations**; **who blocks whom** (the wait-for rule of
  section 10); robot pairs that **overlap**; and the **deadlocks** that last.
- The data is plain (no file format). Observing changes nothing: a run with and
  without an observer gives the same result, and the same run gives the same
  snapshots. Without an observer no snapshot is built.
- The baseline controller and the traffic rules publish their reservations to the
  observer (the holder queries' answers, asked only of a watched run); any
  controller can do the same.
- Lifts and doors are in the snapshot (state, queue, edges). Not in it yet:
  stations, zones (they are not part of the layout the observer gets), RELEASE
  zone requests. A recording file or a viewer will be an adapter later.

## 7c. Zones (VDA 5050 zone set)

- A scenario can name **zone set** files (`[site] zone_sets`): each a JSON file
  with the VDA 5050 `zoneSet` object (`mapId`, `zoneSetId`, `zones`), or a whole
  `zoneSet` message (its header is ignored). All VDA 5050 zone types are read.
- They are **loaded and checked** when the world is built. Only RELEASE zones have
  behaviour so far (section 7e); the other types are loaded and listed only. The
  result lists the zones and their types (`zone_set`, and `other_zone_sets` for
  the sets after the first).
- Checks (**S40**): the map is a map of the layout; zone ids are unique; every
  polygon has at least 3 finite vertices, no repeated vertex in a row, no
  crossing or touching sides, and an area; `SPEED_LIMIT` speed > 0,
  `PRIORITY` and `PENALTY` factors from 0 to 1, directions finite.
- A zone is a filled shape; a point on its border is inside. Concave polygons
  are fine.
- One zone set is for one map. A site has at most one for each map, each with its
  own `zoneSetId`.
- **Zone sets are messages (S62).** The scenario's zone sets are those of the
  **site**: the world holds them and the controller reads them; the **robots do
  not have them** until the controller gives them to them, as in VDA 5050 §6.4.2:
  - the **`zoneSet` message** (to one robot): the robot checks it against the
    layout (§7c checks) and stores it **disabled**. A zone set with a
    `zoneSetId` the robot already has is **not taken over**: error
    `DUPLICATE_ZONE_SET` (WARNING, reference `zoneSetId`), reported in the state
    for **10 s** ("a reasonable amount of time", our choice). A zone set that does
    not fit is refused: unknown map → `UNKNOWN_MAP_ID`, any other fault →
    `VALIDATION_FAILURE` (reference `zoneSetId`), also for 10 s;
  - the **instant action `enableZoneSet`** (parameter `zoneSetId`): the zone set is
    enabled and every other one of its map disabled; from then on the robot states RELEASE
    zone requests (§7e) for its zones, also for an order that is under way.
    `deleteZoneSet` removes a stored zone set that is not enabled. Both finish at
    once; they fail (`INVALID_INSTANT_ACTION`, reference `actionId`) if the robot
    has no such zone set (or it is enabled);
  - the robot's **state** has `zoneSets` (`zoneSetId`, `mapId`, `zoneSetStatus`
    ENABLED/DISABLED) while it stores any, and no `zoneRequests` until a zone set
    is enabled.
  - **Simplifications:** no `downloadZoneSet`; the content of a zone set with an
    id is never compared.
  - `World::set_zones` still gives a zone set to all robots already enabled (a
    shortcut for tests); the scenario uses `World::set_site_zones`.
  - **Baseline:** for each robot it sends the `zoneSet` message once; when the
    state shows the set (disabled) it sends `enableZoneSet` once; it gives a robot
    **no job until the state shows the zone set enabled** (a robot without its
    zones would drive into RELEASE zones without asking). With a message delay
    that takes a few round trips (§1a). The first jobs therefore start a few
    cycles later than before S62.

## 7e. RELEASE zone requests (robot side) and the baseline's answers

- Before an edge that **enters** a RELEASE zone the robot adds a `zoneRequest`
  to its state: `requestType` ACCESS, `requestStatus` REQUESTED, a `requestId`
  unique per robot (`req-1`, `req-2`, …), the `zoneId` and `zoneSetId`. A request
  is needed even when the edge is released. With zones loaded the state always
  has a `zoneRequests` array (empty if none); without zones it has none.
- An edge **enters** a zone if the path the robot drives on it starts outside the
  zone and reaches its inside or border. That path is the edge's trajectory for the
  robot's type, or the straight line between its two nodes where there is none
  (**I77**, Q532: a curved edge is judged by its curve, not by the chord between
  its nodes; a straight edge is judged as before). An edge that starts inside the
  zone, or passes beside it, does not enter it. Only RELEASE zones are requested.
  All zone sets count as enabled from the start.
- **When to request** (**S41**; the standard leaves it to the robot, so it is a
  setting per robot group, `zone_requests` in `[[robot]]`; a real fleet contains
  both kinds, so the controller should be tested against both):
  - `"on_release"` (default): when the entering edge is **released**. Only
    robots that are really coming ask. Risk: the robot reaches the zone before
    the answer, and has to stop.
  - `"on_horizon"`: as soon as the entering edge is **in the order**, also as
    horizon. The controller sees demand early (e.g. to call a lift ahead of
    time); but the order may still change, so requests can go stale and hold up
    grants others need.
- The request stays while the robot is inside the zone or an edge ahead still
  enters it (by the timing rule). After the robot has left the zone, or when no
  edge ahead enters it any more, the request is removed. A zone the robot has
  already crossed on the edge it is still driving is not requested again.
- **Answers and waiting** (**S42**): the controller answers in a `responses`
  message. GRANTED → status GRANTED, the robot may enter. QUEUED → status QUEUED,
  the robot still waits (it changes nothing for a request that is granted,
  revoked or expired). REJECTED → the robot stays out and **removes the request**
  (VDA 5050 §6.9); while it still wants the zone it states a new request (new id)
  at once; the standard leaves retry delays to the integration. An answer to a
  request the robot does not have is ignored.
- **Lease, REVOKED and release loss** (**S43**): a GRANTED answer can carry a
  `leaseExpiry` (ISO 8601 UTC; an unreadable one counts as no lease; no lease =
  valid for ever); a later GRANTED answer with a new one extends it. When the
  lease runs out, or the controller answers REVOKED:
  - **before the robot has entered the zone**: it must not enter. It removes the
    request; if it is already on the entering edge it **brakes and stands still**
    outside the zone (with its maximum deceleration; it cannot stop in less
    than its braking distance); it states a new request and goes on when that is
    granted;
  - **inside the zone** the robot has **lost its release**. The request stays in
    the state with status REVOKED or EXPIRED until the zone is left or the release
    is granted again, and the zone's `releaseLossBehavior` applies (STOP if the
    zone has none):
    - `STOP`: the robot stops driving and stands still; error
      `ZONE_RELEASE_LOST` (CRITICAL) with references `zoneId` and `requestId`,
      until it is granted again (it then drives on) or has left the zone;
    - `CONTINUE`: it drives on along its order; error
      `ZONE_RELEASE_LOSS_HANDLING` (WARNING) until it has left the zone or the
      order has ended inside it;
    - `EVACUATE`: **simplification:** our robot has no evacuation behaviour of
      its own, so it does the same as CONTINUE.
  - A robot that brakes after losing the release and rolls out of the zone
    while braking has left it: the loss is over and it drives on.
  - The baseline controller never revokes and gives no lease (it grants for
    good); the behaviour above is tested by sending the answers by hand.
- **The robot does not start an edge that enters a RELEASE zone unless the
  request for it is GRANTED.** It may turn towards the edge first, but then it
  stands still on the **start node of the entering edge** (reported as not
  driving; it counts as waiting in the waiting metric). A robot that never gets
  an answer waits for ever.
- **Baseline controller** (exit before enter, see 7d): a zone is granted to
  **one robot at a time**, first come first served in the order requests were
  first seen. A robot that has to wait is told QUEUED once, and GRANTED when it
  is its turn. A zone is not free while another robot holds a grant for it (until
  its request is gone, i.e. it has left the zone) or stands inside it without a
  grant. A request for another zone is not held back by one that has to wait.
  Grants have no lease and are never revoked.
- **Not yet:** the requests in the observer snapshot, COORDINATED_REPLANNING, a
  retry delay after a rejection, the layout check that a waiting node lies
  outside the approach (7d), a robot-specific evacuation behaviour.

## 7d. Design rule for RELEASE zones: where a robot waits

(Domain rule given by the user; it is about how layouts and zones are made, and
how the controller uses them. Not enforced by the simulator yet.)

- A robot that waits for access must stand **outside the single-lane stretch**
  that leads to the lift door (or to any shared narrow place). A robot coming
  out needs that same stretch, so anything parked on it blocks the exit:
  - waiting on the **last node before the door**: the robot coming out meets the
    waiting one head-on, and both are stuck (a deadlock);
  - waiting on the **node before that** works only if the robot coming out can
    turn off before reaching it; if the approach is one lane for several
    nodes, it is still blocked.
- **Rule:** wait on a **side waiting node** (a lay-by next to the approach) or
  before the **last junction**, so the way out stays free.
- **Mapping to our tools:** treat the cabin **plus its one-lane approach as one
  RELEASE zone**. The waiting robot asks for access and gets it only after the
  robot inside has left the zone ("exit before enter" as a zone rule). The
  layout has to provide the waiting node; the controller decides when to let the
  robot go.
- Consequence for the robot: it requests the zone before the edge that enters
  it, and waits on the node before that edge, so that node must lie **outside**
  the zone.

## 7f. Lifts (peripheral)

- A lift is a **peripheral** of the simulated world: not a robot and not part
  of VDA 5050 (the standard leaves talking to lifts and doors to the fleet
  control). It has its **own small command port** next to the messages of the
  robots (**S44**). Robots ride it as described in §7g.
- **Lift:** a list of floors (the maps it stops at, lowest first, at least two,
  all different), one cabin, one or more doors (see Doors). The cabin passes one floor in
  `travel_seconds_per_floor`; the door goes closed → opening
  (`door_open_seconds`) → open → closing (`door_close_seconds`) → closed. The
  cabin only moves with the door closed. Times are quantised to the simulation
  step.
- **Commands:**
  - `call(floor)`: bring the cabin to that floor and open the door. Calls are
    served **first come first served**, in the order they came (no reordering to
    save travel). A call for the floor the cabin is at with the door open or
    opening, or going to, needs nothing; the same floor twice in a row in the
    queue is queued once.
  - `release()`: "I am done here": an **open door** is closed. Nothing happens if
    the door is not open. **A queued call waits until the open door is released**
    (or closes by itself, see next); a door that nobody releases blocks the lift.
  - Option `door_hold_seconds`: the door closes by itself after being open that
    long. Without it the door stays open until released.
- **Doors (S45):** a cabin has one or more named **doors** (default one, `front`;
  a through-cabin has e.g. `front` and `rear`). Every door can open at every
  floor, all have the same times, and **only one door is open at a time**.
  `call_door(floor, door)` opens a chosen door; `call(floor)` is the first door.
  A call is a (floor, door) pair: the same floor with another door is a **new
  call** that waits until the open door has been released and closed (no
  travel). Dedup rules above apply to the pair.
- **Status** (for the controller and the observer): floor, position in floors
  (1.5 = half way), door state, the door that is open (or used last), the floor
  it moves to, the calls waiting (floor + door).
- **Scenario:** `[[lift]]` sections (`id`, `floors` as `mapId`s, optional
  `doors`, optional `stops` (§7g), optional `start_floor`, the times, optional
  `door_hold_seconds`).
  Wrong lifts (also no door or twice the same door name) are refused with the
  lift named. The result lists each lift at the end of the run (floor map, door
  state, door name, queued calls).
- **Not yet:** doors as separate peripherals, several cabins in one shaft,
  different door sets per floor. Riding: see §7g.

## 7g. Riding a lift (S46)

- **Stops.** A lift lists its **stops**: a layout node at the cabin entrance
  with the floor (the map of that node) and the door that opens there. A node
  belongs to at most one lift. Scenario: `stops = [{ node = "N2" },
  { node = "N102", door = "rear", waiting = "W1" }]` (door default: the first
  door; `waiting` optional, see §9).
- **Ride.** A layout edge whose start and end are stops of one lift on
  different floors (the LIF lift edge, e.g. N2→N102) is a **ride**. An order
  may contain it only if it is one; any other edge to another map is refused as
  before (`NO_ROUTE_TO_TARGET`). A ride edge has no length and no driving.
- **Getting in.** A robot that arrives at the start node of a ride stands there
  (status `WaitingForLift`) until the cabin is **at that floor with the door of
  that stop fully open and nobody in the cabin**. Then it is in the cabin at once
  (`RidingLift`). Robots waiting for the same lift get in in the order they were
  added.
- **In the cabin.** The robot's reported pose and `lastNodeId` stay at the
  entrance until it gets out. It is **on no floor**: it cannot collide and
  nobody waits for it on its node (collisions, deadlock rule). The cabin holds
  **one robot** (simplification).
- **Moving the cabin is the controller's job** (own command port, §7f): the
  robot does not call, release or send the lift anywhere. A controller that
  forgets to send the cabin on leaves the robot in the cabin for ever.
- **Getting out.** The robot is out at once when the cabin is at the floor of
  the ride's **end** stop with that stop's door fully open: its pose becomes the
  end node (other map), the heading is kept (**simplification**: the robot
  leaves facing as it got in; no turning in the cabin), the actions of the end
  node start, and it goes on with its order.
- **cancelOrder** at the entrance ends the order there; in the cabin the robot
  cannot stop between floors, so it finishes the ride and stops at the end node
  (like braking to the next node while driving).
- **Waiting metric:** the robot does not drive during the whole ride, so by the
  S32 rule (standing still with a job, not doing an action) the **ride counts as
  waiting**.
- **Simplifications:** getting in and out takes no time and needs no space; one
  robot per cabin; no cabin size or door width; the robot is invisible while in
  the cabin (observer: pose unchanged, status `RidingLift`).
- The baseline controller uses lifts in jobs: see §9 (S47).

## 7h. Doors (peripheral)

- A door is a **peripheral** like a lift (§7f): not a robot, not part of VDA
  5050, with its **own command port** (**S50**). This section is the door model
  and what robots do at a door; the baseline controller uses doors as in §9
  (**S51**).
- **Door:** guards one or more **layout edges** (e.g. both directions of a
  passage). States: closed → opening (`open_seconds`) → open → closing
  (`close_seconds`) → closed. Times are quantised to the simulation step.
- **Commands:** `open()` — the controller wants the door open (a closed door
  opens; a closing door finishes closing and then opens again). `release()` —
  the controller is done; the door closes. Without a release it stays open.
  Option `hold_seconds`: the door releases itself after being open that long.
- **Safety:** a door **never closes while a robot is on one of its edges**
  (the robot is driving on it, having left the start node); it stays open until
  the robot has left the edge, then closes. A door that is released while a robot
  waits in front of it (has not started) does close.
- **Robots do not open doors.** A robot does not start an edge of a door unless
  the door is **fully open**: it turns towards the edge and waits on the start
  node (status `WaitingForZone`, the same wait as for an ungranted RELEASE zone;
  it counts as waiting under S32).
- **Passage width:** a robot wider than the door's `passage_width` (its body
  width across the direction of travel) cannot pass: an order with an edge of
  that door is refused (`NO_ROUTE_TO_TARGET`, as for any edge the robot cannot
  drive). No width = any robot.
- **Scenario:** `[[door]]` sections (`id`, `edges` as `edgeId`s, optional
  `passage_width`, `open_seconds`, `close_seconds`, optional `hold_seconds`).
  Wrong doors (unknown edge, an edge another door has, bad numbers, same id
  twice) are refused with the door named. The result lists each door at the end
  of the run (`doors` with `id`, `state`; absent without doors). The observer
  snapshot has the doors with their state and edges.
- **Not yet:** doors that open by themselves for a robot; doors on nodes;
  partly open doors; a lift whose cabin door is one of these doors.

## 8. Jobs

- A job moves something from a pickup node to a drop node (**S28**): the
  robot drives to the pickup node, runs `pick`, drives to the drop node, runs
  `drop`.
- Jobs are created at random with a fixed average rate per hour between the
  nodes listed in the scenario's `[jobs]` section. Pickup and drop differ.
  The seed in the scenario fixes the sequence; the job random stream is
  separate from any future random feature.
- At most one job per step is created.
- **A rate that changes over the day.** Instead of `rate_per_hour`, `[jobs]`
  can give `demand_per_hour = [...]`: the average rate in each period of
  `demand_period` seconds (default 1800, a whole number of time steps), from the
  start of the run. The list must cover `duration`; a list with the same value
  everywhere gives the same jobs as that `rate_per_hour`. The kinds of job keep
  their shares all run long. The summary then has `periods`, one entry per
  period, with its `start` (seconds into the run) and `demand_per_hour`:
  - `arrived`, `done` (finished in this period, whenever they arrived) and
    `fulfilment` = `done / arrived` (above 1 while a queue is cleared; `null`
    if none arrived);
  - `queue_at_end`: jobs no robot has taken yet at the end of the period;
  - of the jobs that **arrived in this period** (a wait belongs there, however
    late it ends): `order_wait_avg_seconds` and `order_wait_max_seconds`, from
    arrival until a robot got the job (a job never taken counts up to the end of
    the run, a refused job not at all); `delivery_max_seconds`, from arrival to
    done, of those done; `not_done`, those not done when the run ended.
  These waits are the order's, not the robot's standstill of "Waiting" in §10.
- **Pickup and drop lists (U11):** instead of `nodes` or `stations`, `[jobs]` can
  give `pickup_stations` and `drop_stations` (both; no station in both): a job is
  picked up at one of the first and dropped at one of the second, each drawn
  evenly (a station with several interaction nodes draws its node as below). With
  `both_directions = true` each job is, with equal chance, that way or the reverse.
  Only the job generator changes; scenarios without the lists give the same jobs as
  before.
- **Kinds of job with shares (J1).** `[[jobs.kinds]]` tables, each with `share` (in
  percent; the shares add up to 100) and `from` and `to` (station ids, both or
  neither; neither draws between the stations of `stations`, or of all the layout).
  For each job the kind is drawn first, with the shares; then its pickup and drop
  are drawn in its route: a pickup and a drop of the kind are two nodes that differ,
  each pair equally likely (so a station with several nodes counts in proportion to
  its nodes). Rack to rack is `from` and `to` with the same stations. The kinds draw
  from their own random stream (`"job-kinds"`), so the seed fixes the sequence as
  before. Scenarios without `[[jobs.kinds]]` give the same jobs as before. Not
  combined with `nodes`, `pickup_stations` or `drop_stations`. Errors: shares not
  adding up to 100 or negative, a kind with only `from` or only `to`, an unknown
  station, a kind with no pickup and drop node that differ, two stations of a
  between-stations kind that share a node.
- **Stations (S60).** The LIF can list stations: logical places where a robot
  interacts with the environment (`stationId`, optional name and type, and the
  `interactionNodeIds` where the interaction takes place). They are read into
  the layout (all layouts of the file; ids must be unique, every interaction
  node must exist, at least one). A job can go **between stations**: the
  scenario's `[jobs]` has `nodes = [...]` or `stations = [...]` (not both); with
  neither, jobs go between **all the stations of the layout**. A job goes from
  one station to a different one, and its pickup and drop are interaction nodes.
  - A station with **several interaction nodes**: the LIF leaves the choice to
    fleet control. Here the node is **drawn at random (seeded) for each job**,
    not chosen by distance (a simplification; stations with one node draw
    nothing, so a run between plain nodes gives the same jobs as before).
  - The station's name, type and height are not forwarded in the order (the
    LIF says they may be), and stations are not in the observer's snapshots or
    the result. Not yet: stations that are busy or hold loads, a choice of the
    interaction node by the controller, edges' load restrictions.

- **Several totes per trip.** A `[[robot]]` group with `trays` above 1 takes
  several jobs in one trip (default 1: one job per trip, and a run is exactly as
  without the setting). The jobs of a trip share one end, a station: their totes are
  all brought there from the racks, or all loaded there and taken to the racks. The
  baseline dispatcher takes the oldest waiting job, then, until the trays are full,
  the waiting job of the same station node whose rack is nearest (by route length)
  to the rack before; the racks are visited in that order. A robot does not wait for
  more jobs. `[jobs] trip_window = n` makes a trip of the `n` oldest waiting jobs at
  most (the oldest and the `n - 1` after it); without it every waiting job can
  join.
  - A **rack** is a node of a station of type `shelf`. If neither end of the oldest
    job is one (or the layout has none), the shared end is the one more waiting
    jobs have. A job from rack to rack goes alone.
  - The order has a `pick` and a `drop` for every job, with the action ids
    `<type>-<node>-<job>`. Each pick and drop takes its own action time, at a shelf
    with its own shelf height (the one the job would have alone).
  - **A job is done when its tote is dropped** (throughput and job time count jobs,
    not trips; the job time counts from when the robot got the trip, the waiting is
    the trip's up to the drop). If the order is given up, the jobs not yet dropped
    are rejected.
  - The energy rule (I1b) asks the charge for the whole trip and the work of all its
    jobs. A re-route of a trip pays the route areas as the oldest job would.
  - If no route leads over all the stops now, the oldest job goes alone.
  - Not yet: dropping and loading at a station in one trip, waiting to fill the
    trays. The viewer's and export's "jobs done" count orders, so trips.

## 9. Baseline controller

The *baseline controller* is the fleet server's controller with the baseline's
traffic rules and dispatcher. It talks to the robots only through the messages of
`botsim-link`, which have the meaning of VDA 5050 (§1b).

**Controller, dispatcher and traffic policy (U9).** The **controller**
(`botsim_server::controller`) carries out tasks: it re-plans routes when asked,
runs lifts and doors, builds and sends the messages and keeps track of each robot's
work. **Who gets which task** is a `Dispatcher` (`botsim_dispatcher`; the
baseline's is `BaselineDispatcher`): jobs, charging and parking trips, and the
routes they start with.
**Who may go now** is a `TrafficPolicy` (`botsim_server::policy`): how far each
route is released (robot by robot, in the order of the robots, after a `cycle_start`
with all of them), the wish for another route (with nodes to avoid), what happens
after the releases (go-first), idle robots, RELEASE zone answers, and who holds a node
or edge. The controller never releases less than before nor past the window, a lift or
a door, whatever the policy answers. The rules of this section about reservations,
swept areas, go-first, the wait timeout and zone answers are the baseline's policy,
`BaselinePolicy` (`botsim_baseline`). **They are frozen (U10):** only bug fixes
(wrong behaviour against its own rules, panics, collisions caused by a bug); no new
rules and no tuning, because the baseline is the reference other policies are
measured against. The library runs a scenario with another policy with
`botsim::summary::run_with_policy` (it gets the same conflict lists the baseline
gets); the `botsim` command chooses by the scenario's `policy`.

- **Free robot**: no job. It stays where it is (**S31**) unless the dispatcher
  sends it to a charger or a parking place (see below). Its position is the layout
  node nearest to its reported position, within 0.1 m.
- **Assignment**: jobs are served first come first served; each job goes to
  the nearest free robot (shortest route length to the pickup; a tie goes to
  the robot added first). A job no free robot can reach waits and does not
  block later jobs.
- **Route**: shortest route by edge length (edges are one-way as in the
  layout), **per robot type** (**S55**): only over edges the robot's type may use
  (§2). The nearest free robot is chosen by the route length of its own type.
  The robot type comes from the robot's factsheet message (§1b). An edge's
  speed limit is not part of the route cost (length only). **The length of an
  edge with a curve is the length of the curve** (S74), which can differ between
  types (a type may have a trajectory on the edge, another a straight line).
- **Swept-area reservation (S102, setting `conflict_reservation`, default true):**
  two edges that cross, merge or run close have no node in common, so the node
  and edge reservations let two robots use them at the same time. The library
  `botsim-space` (shared with the layout checker; the runner does not depend on the
  checker, U8) makes the **conflict map**: per pair of robot types, the pairs of
  edges whose swept outlines (the factsheet body, placed at most 0.25 m, and never
  more than the body length, apart; on curves so finely that no corner moves more
  than 2 cm from one place to the next, `CORNER_STEP`) overlap or come
  nearer than the **clearance** (setting `conflict_clearance`, default 0.10 m; with 0
  only overlaps of 5 cm or more). The runner reads the scenario's layout and factsheets again,
  takes the pairs that have **no node in common and are near a junction** (merge or
  diverge; parallel conflicts, which are layout faults, are left out) and gives them
  to the traffic policy (`TrafficPolicy::conflicts`, the lists of
  `botsim_server::conflicts`; the baseline's: `BaselinePolicy::set_conflicts`). A
  robot is then released onto an edge (as for the nodes, in order, up to the window)
  only if no other robot **holds** an edge that conflicts with it for that pair of
  types; it waits at the end of its released route as for a held node. The whole
  edge is reserved, not the overlapping stretch.
  - **Go-first covers it (S77):** X that waits for a conflicting edge, not a node,
    and has H, the holder, stopped and in front of it, goes first under the same
    conditions; X is then released onto its edge although H still holds the other
    (`waived`, until it has been released). Without that a robot waiting before a
    merge and a robot on the merge curve that its field stops froze each other
    (warehouse 4, 1100 s: 4 robots moving, 76 waiting).
  - **Same route for a conflict wait:** the "same route" test of go-first is also
    met if X's route reaches the end node of H's conflicting edge within its next
    three nodes and both go on from there to the same node (a robot on the road
    beside the end of a merge curve, warehouse 4, N908).
  - **Robots standing on a node (S109):** the node-edge conflicts of the map
    (`node_pairs`: a robot standing on a node against an edge that does not touch
    it, near a junction) are used too (`BaselinePolicy::set_node_conflicts`). A robot is
    not released onto an edge if another robot holds a node that the edge passes too
    close to for those two types, nor if it would end at a node next to an edge
    another robot holds. Holding a node counts as standing on it (a robot released
    through it holds it). Go-first knows these waits too (S114): X waits for such a
    node or edge that H holds as part of its route, H has been standing with its route
    released for 2 s (`GIVE_WAY_HOLD_SECONDS`, so that a robot only just released is
    not taken from), and the other conditions hold; X is then released although H
    still holds it (`waived`).
  - **Two nodes (U16):** the map's node-node pairs (`node_node_pairs`: two
    different nodes too close for a robot on each, standing or turning there; all of
    them, also far from a junction) are used too
    (`BaselinePolicy::set_node_node_conflicts`). A robot is not released to a node while
    another robot holds a node too close to it for those two types. Go-first treats
    such a wait like a node-edge one if the other robot only **holds** that node
    (released to it, not there). While a robot **stands** on it (its reported
    position is on the node), go-first does nothing (S183): no node is taken over,
    and a `waived` edge does not let the robot to its end node either. Weak spot,
    older than this rule and left as it is: a `waived` edge skips **every other**
    conflict test of that edge, against any robot, not only against H.
  - Result on warehouse 4, first 1100 s (weight 5): collisions 21 to 6 (edge pairs
    only) to 1 (with node-edge conflicts), jobs done 91, 86, 79, 59 to 61 robots
    moving at 1000 s, no stand-off at 1100 s. Not covered: the turn on
    the spot, the protective field, driving backwards; the deadlock detector of the
    simulator does not see waits for a conflicting edge.
- **Route with load (S91, brief request of 2026-11-23):** the shortest route is
  the same every time, so an equally long parallel lane was never chosen. With
  the scenario setting `route_load_weight` (metres, default 0 = off, same routes as
  before) the cost of an edge, when a route is planned, is its length plus the
  weight for each **other** robot that holds the edge and for each that holds the
  node it ends at (so 0 to 2 times the weight). It applies when a job is assigned
  and in the timeout re-route (§9, S53), which can now find the empty lane. Load
  is the current reservations; under the traffic module it is what the module has
  released to a robot and the robot has not left. **Waiting average (S93):** the setting
  `route_wait_weight` (metres, default 0) adds to an edge the weight times the
  moving average (time constant 60 s) of how many robots waited on the node the
  edge ends at (1.0 = one robot waiting all the time), so routes also avoid places
  far ahead where robots keep waiting. Both are off by default. Deterministic. Not
  applied to the choice of the nearest robot; the lift and door rules are unchanged.
- **Charger bows (R1, fix A; constant `CHARGER_BOW_PENALTY` = 10 m, in
  `botsim-router`).** A charger bow is an interaction node of a station of type
  `charger`. For every robot type the route cost of an edge that ends at such a node
  is its length plus 10 m. So a robot whose destination is not that node takes a
  bypass up to 10 m longer rather than drive through the bow; a route to the bow
  itself pays the penalty on its last edge only, which every route to that node pays,
  so its choice is the same as before. With no other way the route through the bow is
  still taken: no robot becomes unroutable. The penalty is in the planner's cost only
  (`TypeRouting::route_cost`, the base of the load-aware cost); the dispatcher's
  distances keep the plain length. A layout without charger stations has no bows, so
  its routes do not change. Other stations (parking, waiting) are not penalised.
- **Route areas (A1; the scenario's `[[area]]` sections, `botsim-scenario`,
  `botsim-router`).** An area is a shape on the floor: polygons in metres (A12); the nodes
  inside them (a node on a border counts) are the area's nodes, found once when the scenario
  loads. An area with no node inside gets a warning. A factor of at least 1.0
  (default 1.0: no change). For a robot type, an edge that starts or ends in an area costs
  its route cost times the factor (the factors of several areas multiply). It is a cost,
  not a wall: with no other way the robot goes through. The costs are used by:
  a **job** (the legs to the pickup and to the drop), a **parking trip** and the
  **re-route** of a job or a parking trip after a refusal. A **charging trip** uses the
  plain costs (its charger bow penalty still applies). A job leg uses the plain costs when
  a job node is in an area: the leg to the pickup when the pickup is in an area, the leg
  from the pickup to the drop when the pickup or the drop is. A re-route of a job
  is not split by leg: it uses the
  plain costs if its pickup or drop is in an area. A robot standing in an area pays on the
  edges it drives out of it (their start is in the area). There is no cap on the extra cost
  and no check for a detour being long: a route may go a long way round. The recording
  carries each area's
  polygons; the viewer draws them (a recording made with node areas keeps the discs).
  Applies to every traffic and baseline policy that plans with the router.
- **Keep-clear areas (W1; `keep_clear = true` on an `[[area]]`, `botsim-scenario`,
  `botsim-dispatcher`).** A kept-clear area is a place where an idle robot is not wanted, for
  example a dock. An idle robot in it (no task, not charging) is sent by the baseline
  dispatcher to the nearest free waiting place outside every kept-clear area, as a parking
  trip, and waits there. A robot waiting for a charger in such an area is sent too: it keeps
  no charger place while it waits, and when a charger is free its charging trip starts from
  the waiting place. There is no charge queue: a robot below the low limit waits and tries
  again each cycle. The waiting places are the `wait_nodes` of the area if it names some;
  otherwise the nodes outside every kept-clear area that are not on a one-way through lane
  (one road in and one road out).
  The fleet rule (A12, the scenario's `[waiting]` section with `nodes = [...]`): when a run
  names its waiting places there, every node that is not a waiting place, not a parking
  station and not in a kept-clear `[[area]]` (its nodes or waiting places) is kept clear,
  chargers and docks included, and the `[waiting]` nodes are its waiting places. It is the
  last of the run's areas and is not recorded as an area. Without `[waiting]` nothing
  changes. A robot with a job, a charging robot and a robot on a trip
  are not moved. A robot that has left is not sent back, and a robot standing at a waiting
  place is not sent to a parking place by the parking step. With no free waiting place the
  robot stays where it is and is counted (`no_free_waiting` in the summary, once until it
  gets a task). The `allow` conditions (on type, charge, purpose) are not in this version:
  see the scenario README for the planned form.
- **Re-route behind a standing robot (R1, fix B; constants in `botsim-server`
  `standing`).** Under the traffic rules only (`TrafficAdapter`, when a release is
  answered): a robot that has stood on its node for **60 s** (`STANDING_SECONDS`) and
  whose next node is held back by a robot that has stood as long gets a new route
  that keeps clear of its own piece for that node (the same answer as the module's
  own re-route, §9 "Route with load" for the search). "Stood" means the robot has not
  reached a new node since the report that said so. A request is made at most once in
  **60 s** (`REROUTE_COOLDOWN_SECONDS`) and **10 times an hour** per robot
  (`REROUTES_PER_HOUR`), counted when it is made; a request that finds no other route
  keeps the old one (the controller's re-route, §9). The baseline's timeout re-route
  (S53, 10 s) is unchanged. The traffic module's `reroute_needed` does not include it;
  it is in the release answer the controller reads. The request history is part of
  the state checksum only once a request has been made, so a run without one keeps
  its checksum.
- **Re-route round a held charger bow (R2; constants in `botsim-server` `standing`,
  not settings).** Under the traffic rules only (`TrafficAdapter`, when a release is
  answered, after fix B finds nothing). A robot whose next node is a charger bow (a
  node of a station of type `charger`, as `charger_bows` names them) that another
  robot holds gets a request to keep clear of that node and of the edge into it, if:
  the robot has stood for **60 s**, the holder has stood for **60 s** too, and the
  bow is not the robot's own destination (a robot that goes to that charger still
  goes in). "Holds" is the module's holder query (what the robot holds), not an
  order: a charging or idle robot standing on the bow has no order that holds the
  robot back. Its own bound, not the fix B budget: at most once per **60 s**
  (`CHARGER_COOLDOWN_SECONDS`) and **10 times an hour** per robot
  (`CHARGER_REROUTES_PER_HOUR`), both internal constants, not settings; counted when
  the request is made. A request that finds no other route keeps the route, as in
  fix B. Layouts without a charger have no bows: no change. The checksum part for
  this history is added only once a request has been made.
- **Module re-route rate limit (R4; constant `RELEASE_COOLDOWN_SECONDS` in
  `botsim-server` `standing`, not a setting).** The traffic module's own re-route in a
  release answer (`release.reroute`) is requested at most once per **60 s** per robot.
  A request that comes sooner keeps the old route for that tick, as fix B does. There
  is no hourly cap: the first request for a robot always passes, so a route that cannot
  be placed is re-routed at once. Fix B and the charger rule (R1, R2) still apply after
  it, each with its own bound. The checksum part for this history is added only once a
  request has been made. A request that asks for a step aside (below) is not counted
  when no step aside can be made: it is asked again in the next cycle.
- **Ring ask keeps the refused way (traffic module, `wish`):** when a robot on a ring of
  waiting robots is asked to keep clear of its next node, the ask also keeps the way the
  module refused it, so the next re-route does not come back to that way. Test
  `a_ring_wish_keeps_the_refused_way_after_the_next_node`.
- **Refused change cuts back the robots behind (traffic module, `change`, (ii)):** when a
  changed route is refused, the robots behind the changing one that refused it, and that
  have nothing released beyond the node where they wait for it, are cut back to that node,
  and the change is tried once more. Their wanted route stays, so they take it again after
  the robot ahead. The cut is off with `whole_stretches` (no robot is cut back then, so the
  change stays refused). Tests `a_front_robot_refused_by_one_behind_it_gets_its_way_after_the_cut`,
  `a_robot_behind_released_past_the_shared_node_is_not_cut` and
  `with_whole_stretches_no_robot_is_cut_back`.
- **Turns (S73):** for a type that cannot make every turn (a three-wheel robot,
  or a differential robot where the layout bars some rotation, §2) the route is
  searched over edges: an edge may follow another only if `Graph::can_follow` says the
  robot can. The first edge must suit the robot's heading from its state
  (`Graph::can_start`), the second part of a job (pickup to drop) the edge it arrives
  on at the pickup; re-routing (S53) does the same. Other types use the plain search
  by node, as before (no change in speed). The choice of the nearest robot stays by
  the node distance, as before; if that robot has no route, the next one is tried.
- **Release window** (**S29**, changed to 2 by the user): the robot's node
  and the next **2** nodes are released; each time the robot reaches a node the
  base is extended by an order update.
- **Reservations** (**S34**): a node, and the edge leading to it, are reserved
  for a robot from the moment they are released to it until the robot has
  driven on to the next node; a robot is released only onto nodes and edges
  nobody else holds. A robot standing still holds its node. If the way is
  not free the robot waits at the end of its released route and the
  controller tries again every cycle. A node the route passes again later
  (e.g. a second lap of a ring) stays reserved while it is still ahead.
  Consequence of "stays where it is" (S31): a robot that has finished a job
  keeps its node reserved, so it can block others until it gets a new route.
- **Lifts** (**S47**): a route with a lift ride (§7g) needs the lift. The
  controller moves the cabin with the lift's command port (§7f); the robot only
  drives and waits.
  - **One robot per lift at a time**, first come first served: the lift is
    *owned* by the robot that asks first.
  - **Where a robot waits (S49, design rule §7d):** a lift stop can name a
    **waiting node** (lay-by, scenario key `waiting`, on the stop's map, not the
    stop itself, off the lane to the stop). The route of a job leads **straight**
    to the entrance. A robot that stands at its gate while the lift is not free
    for it is led into the lay-by and back, if nobody has the lay-by: its route
    changes to the lay-by, back, the entrance, the ride. A robot that finds the
    lift free never goes there.
  - **The area of a stop:** the stop and the two-way lane that leads to it, up to
    the first junction (a node with more than two neighbours; the lay-by's own
    branch does not count). It is worked out from the layout on every floor. A
    stop on a one-way lane has none.
  - **The gate**, where a robot waits for the lift: the node before that junction,
    or, with `policy = "traffic"`, further back while a robot standing there would
    be in the way of one that drives the lane or a road at the junction. With a
    lay-by, one robot at a time may wait there instead: the first that asks while
    the lift is taken gets the lay-by, and the lift before the others. With no
    junction before the entrance it is the lay-by, else the node before the
    entrance.
  - A robot is **never released past its gate unless it owns the lift**, and the
    traffic rules take no road for it beyond the gate either, so that nobody is
    ordered before the owner on road the owner needs. At the gate it asks: if the
    lift is free it owns it from then on and is released through the ride;
    otherwise it waits and asks again every cycle.
  - **What the layout still has to give:** a gate that is off the two-way lanes.
    A robot waiting before a junction on another two-way lane can block the robot
    that comes out (deadlock); a lay-by beside the lift's lane avoids that.
  - **Calling:** the cabin is called to the entrance (floor and door of the
    stop) and called again every cycle until the robot is in the cabin (the
    lift tells the controller who is in the cabin).
  - **Riding:** when the robot is in the cabin the door is released and the cabin
    is sent to the floor and door of the stop at the end of the ride.
  - **Exiting:** when the robot has got out, the door stays open until the robot
    has driven away from the end node (or its job is done); then the door is
    released. The lift stays the robot's until it has left the area of that stop
    (or its job is done); then it is free for the next robot.
  - Not yet: several robots in a cabin, choosing between lifts, taking the lift
    back from a robot that never comes, parking the cabin somewhere.
- **Doors** (**S51**): a route with an edge through a door (§7h) needs the door
  open. The controller opens and releases it with the door's command port.
  - **One robot per door at a time**, first come first served. A robot asks when
    its release window would include a guarded edge: if the door is free it owns
    it and may be released through the edge; if another robot owns it, the robot
    is released only up to the **start node** of the edge and waits there.
  - The claim is **tentative**: if the robot cannot be released onto the edge's
    end node (somebody else holds it), the claim is dropped in the same cycle, so
    a robot that cannot use the door does not keep it shut for others.
  - **Opening:** asked for every cycle while the robot owns the door. **Passing:**
    when the robot has reached the end node of the edge (or its job is over) the
    door is released and is free for the next robot; the door itself waits until
    the robot has left the edge (§7h).
  - A robot wider than the door cannot pass; its order is refused and the job
    ends up in the refused jobs (no route around the door is looked for).
  - **Opposite directions through a door in a one-lane corridor get stuck:** each
    robot waits on the node the other needs (tested; no collision, no
    resolution), like a lift without a lay-by.
  - Not yet: robots sharing an open door, routes around a door that is too narrow.
- **Timeout re-routing** (**S53**; the brief's "timeout re-routing"). A robot that
  stands at the end of its released route, is waiting (not doing an action) and
  wants to go on, but cannot because another robot holds the next node or edge,
  is counted as *held up*. After **10 s** (`REROUTE_AFTER_SECONDS`, my choice,
  well before the 30 s of a reported deadlock) the controller looks for a new
  route for the rest of the job:
  - same places (the pickup and the drop, each with its action) and same actions,
    but **no node that another robot holds** (its node, or released to it);
  - sent as an **order update** from the robot's node that releases nothing new and
    replaces the unreleased part of the route; node and edge numbering and the
    action ids follow the new route (`pick-3`, `drop-4`);
  - not used for a job with a lift ride or a door edge, nor for a robot that owns a
    lift or a door (their rules and claims depend on the route), and the new route
    uses no lift ride or door edge;
  - if there is no way round (or the pickup or drop itself is held), nothing
    changes and the controller tries again after another 10 s.
  - **What it does and does not solve:** a robot held by an idle robot, or by a
    robot that stays long, goes round. In a dense one-way layout it often finds no
    way round, because the nodes around are held too. Measured (one-way grid,
    40 × 40, 600 s): 300 robots 137 → 212 jobs done, deadlocks 11 → 6; 500 robots
    64 → 121 jobs done, deadlocks 15 → 15. A one-way edge cannot be driven back,
    so a robot cannot "back off"; resolving the rest needs more (e.g. reserving
    more of the route ahead, or fewer robots per street).
- **Going first (S77, brief `baseline_deadlocks.md`, item 2).** A deadlock with a
  safety link: robot X stands at the end of its released route and waits for the
  next node, which robot H has released; H is stopped (forward and sideways speed
  under 0.05 m/s and turning under 0.05 rad/s; bug fix, step 103: a robot turning
  on the spot counted as stopped, was gone first past, and then drove into the
  robot that had taken its node) and
  X is right in front of it: within 4 m and 60° of H's heading, heading the same
  way (within 45°). H cannot move until X does. After `GIVE_WAY_AFTER_SECONDS`
  (5 s, my choice, before the 10 s re-route) X **takes the node and the edge over**
  (`Reservations::take_over_node/edge`): X holds them, its release goes on as
  usual, and H gets them back when X lets go of them (and not if H gave them up
  itself). While a node or edge on H's released way ahead is another robot's, H is
  released **no further** (bug fix, step 97: H used to be released past X, drove
  after it and hit it on a curve, warehouse 4 with charging, 770 s). What H had
  released before the take-over stays released (a base cannot be taken back).
  **X must stand in H's way** (bug fix, step 121, **S163**, **S164**; for every
  kind of go-first): X's body lies on the area H would cover, its body widened by
  0.1 m on each side (the protective field's side margin), from where it is along
  its released route, turning on the spot where its heading changes, up to what H
  holds that keeps X: the contested node, or for a swept-area or node-edge wait the
  end of the held edge, or the held node. Reason: a robot that only stands, e.g. in
  its own random stop (the state report does not tell it from a stop by the
  protective field), was gone first past and then drove into the taker (M1, 2
  collisions).
  `BaselinePolicy::give_ways()` counts it. **Not done head-on** (X heading
  against H): there both would run into each other; that needs a back-off to
  another node (not built). **Lane change / merge (brief update, X-011/O-018):**
  "same way" also holds when X's route after the node is the one H takes after it
  (`same_route_after`), so X on H's curve, heading across it, still goes first
  (warehouse 4 pair `[34,76]`; no unit test for the crossing geometry yet, and the
  other six pairs are not checked). With the same route X may stand up to 100°
  (not 60°) off H's heading: X-008 on node 137 beside O-015's curve is at 77°
  (warehouse 4, second example). The wider limits (100°, 5 m) also apply when X
  stands on a node H has released (`on_h_way`). Checked by hand against the
  4 deadlocks of the final snapshot of `data/warehouse4.jsonl` (the earlier 7 were
  from another run): X-008/O-015, X-011/O-018, O-014/O-001 (X on a node O-001
  holds) and Y-001/O-013 (the cycle behind Y-011; Y-011 itself is behind O-013 and
  correctly does not go first) are covered. **Turning clearance:** if X has to
  turn on the spot to drive off (its heading is more than 15° off the bearing to
  the node), it goes first only if its distance to H is larger than the sum of the
  two bodies' reach plus 0.1 m. **(Replaced in S86: the circle was too coarse;
  now `turn_is_clear` places both bodies like the world does, turns X in 5°
  steps by the shortest way to the start of the edge, and H is grown by 0.05 m;
  any overlap means no take-over. `Shape::reach` is gone.)** Reason: warehouse 4, 309 s, forklift Y-020 (2.4 × 1.4 m)
  turned 1.7 m from the stopped O-015 and hit it (the recording shape is
  `[cx, cy, half_length, half_width]`, so those are half sizes; there was no
  simulator bug). Where there is no clearance the stand-off stays (needs the
  back-off, not built). **H must be on its way (S84):** the node is in H's released
  route and H does not stand on it; a robot parked on a node (an idle robot holds
  its node) is never gone around, there X would drive into it. The turn is judged
  by the edge's start direction (`Graph::edge_directions`), not the bearing to
  the node, because a curve starts in another direction. **Heading (S86):** if X
  stands on a node H holds, it may head any way as long as it does not face H
  (90° or more off the bearing to H); the 46° case Y-015/Y-005 (limit 45°) was
  stuck on that. "X stands on H's way" means X's node is in H's released route,
  not that H holds it (X may have taken it over earlier; then H no longer held it
  and Y-015/Y-005 stayed stuck). **X's direction (S97, viewer session's finding
  on O-008/T-008):** the 45° test and "does not face H" use the way X will head
  once released, the start direction of its next edge, not its present heading (a
  robot standing on a node has not turned to the edge). **Omnidirectional X does
  not turn** (it drives off the way it faces), so the turn clearance is not tested
  for it. In the first 1100 s of `warehouse4` (weight 5) this took the stand-offs
  from 3 to 1 (T-010/O-009 and O-001/C-003 resolved), jobs done 53 to 59. Still unresolved, by design: Y-024/O-009
  (warehouse 4, 380 s on): O-009 must turn toward the edge, and the turn sweeps
  into the forklift's body 1.9 m away (the exact test says overlap); only H
  backing off would help (not built). **A node taken over is
  not released again** while it is the next node of X's route (up to the first node
  after the released ones) even if the route passed it earlier
  (`Reservations::is_taken_over_node/edge`); before, the release of the old visit
  gave the node back every tick and X took it over again every tick (170 take-overs
  in 400 s, now 12). **Not for ever (S100):** the first version kept a taken-over
  node as long as the robot lived: after the take-over the robot drove on, but the
  node stayed reserved to it, and a route that has the node again a lap later (116
  nodes on) kept it for the whole lap: in warehouse 4 four nodes 50-158 m from
  their holders (Y-007: N724, N744; T-001: N737, N905) froze the two ring junctions
  of the viewer session's stand-offs X-019/T-009 and Y-015/X-018. Now it is given
  back (to the robot it was taken from) as soon as the robot has driven past. Old text continues: a back-off to
  another node (not built). Test `give_way.rs`: O has a long edge released past the
  node where X stands and waits; both jobs are done, no deadlock, no collision. The
  rule is for the case of the brief; whether it frees the warehouse recordings is
  not measured yet.
- **Known limit: a cycle around a block (S67).** In a dense one-way grid (300
  robots on 40 × 40 nodes, 600 s) the baseline's deadlocks are all **cycles of four
  robots around one block** (two of eight): each robot stands on a corner and waits
  for the next robot's corner. Timeout re-routing is active (hundreds of
  re-routes) but cannot break such a cycle when the other exits of the corners are
  held too. Driving through nodes (§2) does not cause them; it only gets the
  system there sooner and more often (14 against 5 deadlocks, 224 against 192 jobs
  done). The baseline is "today's practice": it does not avoid them (an avoidance
  rule would have to keep a free place in every cycle); they are what a better
  controller is measured against. The result lists the re-routes (`jobs.rerouted`).
- **Head-on swaps in dead-end spurs and at junctions.** The traffic policy keeps
  two robots from deadlocking head-on in three ways. (1) **Stub zone:** the nodes of a
  dead-end spur that holds a station form one zone; only a robot whose route goes into
  the stub is let in, and only one robot at a time. While another robot holds the
  stub, a robot whose route goes into it is not released onto the node in front of it
  (the stub's mouth): it waits one node earlier, or further back while a robot
  standing there would be in the way of one that drives the stub, so the robot inside
  can leave, and it has no turn at the mouth meanwhile, so the robot inside is not
  ordered behind it. A robot that only passes the mouth is not held. (2) **Step aside:**
  when a robot has stood 60 s behind robots that stand too, they and it are asked to
  step aside: the holders of a stub ahead of it, or the holder of the node it needs
  next if that one waits for a lift or a held stub, or the two wait in a ring. A
  robot that is asked, and stands on its node, steps to a free node nearby that the rest
  of its route does not pass, and comes back when the way is clear; with no such node it
  waits where it is. A robot that has a lift or a door does not step aside; one further
  along its route does not stop it, and a robot that is stepping aside may step again.
  Neither that node nor one on the way to it may be one
  another robot keeps: a node it holds and stands on, or a dead end it holds. Nor is the node one on the road ahead of a robot that waits to pass (its next node beyond what is released to it is the one the stepping robot stands on), nor one where a robot would be in the way of an edge of that road (as the traffic rules say, from the conflict map): from there the stepping robot would wait for the one that waits for it. The order is cancelled first and sent again
  with the step, and the job stays with the robot. (3) **Junction zone:** a junction
  (two nodes sharing at least two exits, each of which conflicts with the other's
  exits) is derived from the conflict map and the graph, and only one robot at a time
  is let into it. No layout is named.
- **Merge zone.** Two entry nodes `a` and `b` of a merge share a next node `c`. The
  merge is found from the graph and the conflict map: `c` has at least two incoming
  edges; there is no edge `c -> a` or `c -> b`; `a` and `b` are not joined by an edge;
  and a robot on `a` conflicts with the edge `b -> c`, and a robot on `b` with the edge
  `a -> c`. The zone is the three nodes `{a, b, c}`, one robot at a time. Two-way pieces
  (a chain where robots meet head-on) are left to the stub and junction zones.
- Not yet: look-ahead beyond the window, robot types
  and per-type edge rules.

### Parking idle robots (U13, S143)

- Dispatcher behaviour, the same for every traffic policy (the user's exception to
  the U10 freeze). **Parking places** are the interaction nodes of the layout
  stations whose `stationType` is `parking` (any case), one robot each. A layout
  without them: idle robots stay where they are, as before.
- After the jobs of a cycle are given out, every robot left without one that does
  not stand on a parking place is sent to a free one, the pair of robot and place
  with the shortest route first. A place is free if no robot stands on it or holds
  it and none is on its way there. The trip is an order `park-<n>` without actions;
  it is not a job (not in completed, rejected or `in_progress`).
- A robot that gets no place (none free, or no route to one) stays where it is; the
  summary counts it once until it gets a route again (`parking.no_free_place`;
  also `places`, `trips`; the section is left out without parking places).
- A robot with a job leaves its place at once. A robot that refused a parking order
  is not sent again until it has had a job. A free robot below the low battery charge
  takes no place and waits where it is (S1).
- A robot **on its way** to a place can take a job (S144). It competes with the free
  robots by route length: the released way it still has to drive, then the route from
  its last released node to the pickup. The job **extends its order** (same order id
  `park-<n>`, next `orderUpdateId`): the released part stays, the job's route
  follows; the place is free again. The update releases nothing new; the next cycle
  does. Not a candidate: its last released node is the pickup (a robot does not run
  the actions of the node an update starts at), its order is not yet answered or is
  being cancelled, it owns a lift or a door, or its battery is below the low limit.
  A refused update cancels the order and gives the job up, as for any update (S70).
- **The traffic rules are asked before the job is added**
  (`TrafficPolicy::extend_route`). If they do not take the new route, nothing is
  sent, the robot goes on with its trip, the job stays waiting (in the same or a
  later cycle it can go to another robot) and this robot is offered no further job
  until the trip ends. The baseline's rules take every route. The traffic module
  takes it only if its first part can be placed
  ([its README](../crates/traffic/README.md)).
- **Refused and cancelled orders under the traffic rules (step Z2).** The controller
  gives a route up with `route_dropped`: a refused new order (the robot never took it),
  a refused update (its `cancelOrder` is sent, and the route is given up once the robot
  has stopped), or a route that could not be sent (no message; given with no order id).
  The traffic module then keeps what was released of the route and holds it until the
  robot is proven not to drive it. Freed beyond the node the robot stands on:
  - a cancel that is over: `cancelOrder` FINISHED, or FAILED with NO_ORDER_TO_CANCEL,
    with the robot not driving, standing on a node and nothing left of the order;
  - a refused new order: the robot not driving, standing on the order's first node,
    nothing left of the order, and its state naming another order;
  - a route never sent: at once, since the robot has never driven it.
  Until then nothing is freed, and a robot queued for it waits. The proof is made on the
  robot's newest state, so a robot that is silent keeps what it holds. A new order
  waiting behind a cancel starts when the cancel is proven over. The baseline's
  reservations are given back at the give-up, as before. Each step of a refusal is
  tested in `crates/server/tests/traffic_refusals.rs` and `traffic_zones.rs`.
- Fixed with it: after a route without an action at its end (a trip to a charger or
  a parking place) the baseline kept the last edge and the node before it reserved
  for good; it now gives back everything behind the robot when a route is done.

### Charging (charging brief step 2, first part; S129)

- On only if the scenario has `charger_power_w` (chargers) and a battery model; the
  limit is `charge_low` (percent, default 25). The baseline reads the charge from the
  robot's state, as a real controller does.
- A **free** robot (no job) whose charge is below the limit gets a trip to a charger,
  planned like a job route (route load included) but without actions: the order id is
  `charge-<n>`. The chargers are the stations of type `charger`. A charger is free if
  no robot holds its node and no other robot is on its way there. The pair of a low
  robot and a free charger with the shortest route is served first, so the nearest
  robot gets the charger. A robot that already stands on a charger just starts.
- On arrival the controller sends `startCharging`; the robot gets no jobs while it
  charges. A trip is not a job: it is not in the completed or rejected jobs.
- If no charger is free, the robot stays where it is and gets no job (S1; before S1
  a low robot with no charger free took jobs down to the critical limit).
- A charging robot whose reported charge has reached the upper limit (80 %, or
  `charge_low` if that is higher) gets `stopCharging` and is free for jobs again; it
  stands on the charger node until a job takes it away.
- **A free robot below the low limit takes no job (S1).** Whether or not it gets a
  charger, it is not given a job or parked. A robot on a job below the low limit
  finishes the job, and gets its charge trip when the job has ended and it is free.
  The critical limit (10 %, `critical` in the settings) is not used by the baseline
  any more: it stays in the settings, and nothing reads it there.
- **A robot at 0 %** (charge 0, the simulator's empty test, §10a) that does not stand
  on a charger node gets no trip, and holds no charger: a charger it had reserved for
  its trip is free for another robot. Its own trip is not cancelled and no new order
  is given to it. It is not counted in `waiting_for_charger_seconds`. A robot at 0 %
  that stands on a charger node still starts charging there. A robot above 0 % is a
  low robot as before. This changed the figures of runs in which a robot reached 0 %
  (before the change such a robot was sent to a charger it could not reach, and kept
  the charger reserved).
- **Metrics** in the summary's `battery` section: `charge_trips` (trips sent) and
  `waiting_for_charger_seconds` (free robots below the low limit, counted per
  dispatch cycle in which they got no charger, all robots together; a robot that gets
  a job in that cycle is counted for that cycle; the time counted is the robot's,
  §1c).

### Charging break

- On only with a `[server.charge_break]` section in the scenario (and chargers): `from` and
  `to` as `"HH:MM"` of the run's clock (`start_time`, UTC), `from` before `to`, `to`
  not included, and `below` in percent, above `charge_low` and at most the upper
  limit (80 %, or `charge_low` if that is higher). It holds on every day of the run.
- In these hours a free robot below `below` goes to a free charger, **also when jobs
  are waiting**. The robots below `charge_low` are served first; the chargers still
  free go to the others, the shortest route first.
- Such a robot charges like any other: no job until the upper limit, also when the
  break has ended meanwhile.
- A robot that gets no charger takes jobs as usual: the break makes no robot wait.
- Its trips count in `charge_trips`; `waiting_for_charger_seconds` counts only the
  robots below `charge_low`.

### Energy rule (I1b, the D4 brief)

- On with the charging rules (`charger_power_w`) for the robot types that have a
  battery (`battery_wh` in their `[[robot]]` group). The reserve is `charge_reserve`
  (percent, default 10, 0 to 100).
- A free robot takes a job only if its charge covers the trip to the pickup, the
  pickup to the drop, and the drop to the nearest charger, plus the work of the job
  (`work_w` × pick and drop seconds, which default to 5 s each, `action_times`; with a
  shelf lift also the lift of two stops at a shelf of middle height), plus
  the reserve. The energy used is `drive_wh_per_m` per metre and the battery's
  `capacity_wh`; the metres are the curve lengths of the robot type (as the routes).
- A robot that does not cover its job is not given it, and goes to a free charger
  that takes it (`Energy` trips), like a low robot; while it waits it takes no job and
  is not parked. Such a robot can wait for a charger for 20 minutes; then it may take
  the job anyway (the **fallback**, counted as `energy_fallback_jobs`). The same
  fallback applies at once when no charger can be reached from the drop.
- A type without a battery keeps the rules above (no energy check). A scenario without
  batteries or chargers is not changed.
- Metrics in the summary's `battery` section: `energy_charge_trips` and
  `energy_fallback_jobs`, left out when 0.
- The robots below the low limit are dealt with first, as before (their charge trip
  or their wait); the energy check is for the robots that remain free.

## 10. Metrics

- **Throughput**: finished jobs per simulated hour.
- **Job time** (U11, `job_time_avg_seconds`): the mean, over finished jobs, of the
  time from the moment a robot got the job until it finished it. The time a job
  waited for a free robot is not in it.
- **Safety stops** (U11, `safety_stops`): how many times a robot driving or turning
  was stopped by its protective field. The field gets shorter while the robot
  brakes and can let go and catch again, so a stop that begins less than 1 s
  (`SAFETY_STOP_GAP_SECONDS`) after the field last held the same robot counts as
  the same one. Random stops are counted apart (`random_stops`).
- **Waiting** (**S32**): the time a robot stands still while it has a job and
  is not busy with an action (`pick`, `drop`, …); per job, reported as average
  and maximum over finished jobs. Jobs still running at the end are not
  counted.
- **Collisions**: see section 7.
- **Waits** (U12 definition, U15 step 2; **S157**, **S158**; `botsim_sim::waiting`):
  decided once per step by the world (`World::waits`: reason and blocker). A robot
  **waits** when it has an order ahead of it and stands still without running an
  action, or its protective field stops or brakes it.
  - **Safety stop:** the blocker is the robot in its protective field.
  - **Release, zone, lift, door:** the controller says why it holds the robot back
    and who causes it (`World::publish_held_back`):
    - *zone:* released road ahead, a RELEASE zone request not granted; the robots
      with a grant for that zone and those standing inside it
      (`TrafficPolicy::zone_blockers`). Under the traffic rules (step Z1) a robot
      standing still before the edge that enters a zone is held by the zone when the
      rules say so (`TrafficPolicy::zone_wait`, I80): the edge's zone is not granted
      to it and other robots hold pieces inside it, and no road reason names another
      robot instead (then *release*, as below). The blockers are then the robots that
      hold pieces inside the zone. A granted robot is held by no zone. Under the
      default request timing (OnRelease) the traffic rules show a robot held by a zone
      as *zone*, while the baseline shows such a wait as *release* (observed on
      `ring_jobs`: the baseline's waits are 594 s release and 0 s zone; the traffic
      rules' are 3,112 robot-cycles of zone (about 156 s in all), the rest release): zone-wait
      totals of the two rules are not comparable under that timing;
    - at the end of the released route with more to go: *lift* or *door* if another
      robot owns the one needed there, else *release*, with the policy's holder
      query (`TrafficPolicy::blocker`; the baseline names the first of: the holder
      of the next node, of the edge to it, of an edge whose swept area meets it,
      the other robot of a node-edge conflict).
  - If several robots cause a wait, the **nearest** is named (smallest gap between
    the bodies; at equal gaps the one added first). Nobody named: **unknown**.
  - Without a controller that publishes (runs without jobs), a release wait names
    the robot standing on the next node (within 0.1 m), else the one that has it
    released ahead of it (**S76**).
  - A wait the controller names is seen one step after it starts (the controller
    reads the states before the step).
- **Waiting caused by others** (U12; **S167**–**S170**): summary section
  `waiting_for_others`, in the JSON summary only, with a controller (`[jobs]`); all
  times in robot-seconds.
  - The waits above, added up step by step, **without** the steps in which the
    waiting robot is in its own stop (a random stop or an empty battery), even with
    another robot in its field. The deadlock detector still sees those.
  - `total_seconds` (known and unknown blockers), `unknown_seconds`, `by_reason`
    (release, zone, lift, door, safety stop), per robot `caused_seconds` and
    `suffered_seconds` (the unknown part is suffered, caused by nobody).
  - `top_pairs`: the 10 blocker → waiter pairs with the most waiting; `top_places`:
    the 10 places with the most: the node the waiting robot stands on (within
    0.1 m), else the edge it is on. Equal times: the order of robots and nodes.
  - Each robot of an observer snapshot carries the same wait (`waiting`: reason and
    blocker, nothing during its own stop). Not yet: the recording fields
    (`waiting_for`, `reason`; `briefs/waiting_recording.md` for the record crate).
- **Deadlocks** (**S35**): the simulator only observes and reports; resolving
  them is the controller's job. A deadlock is a cycle of these waits (two robots
  head-on, a longer ring, with any reasons) that lasts at least the timeout — 30 s, or
  `deadlock_timeout` in the scenario. Each deadlock is reported once
  with its robots, when it formed, when it was reported, when it ended (if it
  did) and its duration. Before S76 only "B stands on the next node" was seen,
  and the freezes of the big layouts (a robot on a node waiting for nodes another
  robot has reserved, that robot stopped by the first one's body) were not
  reported (`deadlock_count` 0 with 80–105 of 112 robots frozen). Limits: one
  blocker per robot (a cycle through a second robot that causes the same wait is
  missed), and a robot waiting for a robot that is not itself waiting (e.g. one idle
  for ever) or for an unknown one is not a deadlock by this rule.
- **Controller time per step** (**S39**): the real (wall-clock) time of every
  controller step: number of steps, total, mean and maximum. It differs from
  run to run, so it is reported **only with `--timing`**; without the flag the
  output of a scenario stays byte-identical. Only the controller is timed, not
  the simulation.
- Not yet: a debug option to stop at the first deadlock.

## 10a. Battery (charging brief, step 1)

- A robot has a battery model only if its `[[robot]]` group sets `battery_wh`
  (capacity, Wh). Without it the state says `stateOfCharge` 100 for ever, as before,
  so the existing scenarios do not change.
- Energy: a step in which the robot moved costs `drive_wh_per_m` per metre moved; a
  step without motion costs `work_w` while an action runs at a node (phase Acting),
  else `idle_w` (standing, waiting, turning on the spot, obstructed). Defaults 0.
  The charge does not go below 0 (`botsim_sim::battery`).
- `start_charge` (percent, default 100): a number for all robots of the group, or a
  range `[low, high]` from which each robot gets a random value. The values come from
  an own stream of the scenario seed (`"battery"`), so the same seed gives the same
  charges and runs without batteries are not changed. A random start keeps all robots
  from reaching a charge limit together.
- The state reports the charge (`powerSupply.stateOfCharge`). `World::battery_percent`
  gives it directly.
- **Chargers:** the scenario key `charger_power_w` (W, above 0) makes the stations of
  the layout whose `stationType` is `charger` (any case) chargers; the nodes where
  they are interacted with are the charger nodes (`World::set_chargers`). Without
  the key there are no chargers. A robot with a battery that stands on a charger node
  (within 0.1 m) and receives the instant action `startCharging` gains
  `charger_power_w` per hour of charge (no losses, no taper, nothing drained while
  charging) and the state says `powerSupply.charging = true`. It ends at
  `stopCharging`, when the battery is full, or when the robot moves. `startCharging`
  is FINISHED at once; if the robot has no battery or does not stand on a charger it
  FAILS with `INVALID_INSTANT_ACTION` (reference `actionId`). `stopCharging` is
  always FINISHED. The robot does not drive to a charger by itself.
- **Empty battery:** a robot whose charge is 0 (and that is not charging) is held
  where it is: it brakes as for a hold and stays (status `Held` in the observer), and
  its state has the error `BATTERY_EMPTY` (level FATAL; not one of the predefined
  types, which the standard allows) until it has charge again (charging at a charger).
  The baseline sends such a robot to no charger, unless it stands on one (Charging,
  section 9).
- **Metrics:** the run summary has a `battery` section (left out if no robot has a
  battery model): `robots`, `ran_empty` (robots whose battery was empty at some
  time), `empty_at_end`, `charging_seconds` (all robots together).
- Not yet: the controller's metrics (time waiting for a charger) and the baseline's
  charging rule.
- The observer snapshot carries it: `RobotSnapshot.charge` (`None` without a
  battery model) and `RobotSnapshot.charging` (false until the chargers exist). The
  recording writer is the record crate's (viewer session); it has to copy the two
  fields.

## 10b. Disturbances

- Optional `[disturbances]` section, seeded by the scenario seed, with an
  on/off switch (`enabled`, default true; `false` keeps the values in the file
  but turns them off).
- **Speed variation** (**S36**): each robot's top speed is lowered by a random
  share between 0 and `speed_variation` (0.05 = up to 5 %), fixed for the whole
  run. Acceleration and turning speed are unchanged. The result reports every
  robot's top speed for the run (`max_speed`).
- The random numbers have their own stream, so switching disturbances on or off
  never changes the jobs of a seed. One number is drawn per robot in the order
  of the scenario file.
- **Random short stops** (**S37**): a robot that is driving or turning is
  stopped for a random time between `stop_seconds_min` and `stop_seconds_max`
  (defaults 5 and 15 s), as if something stood in its way. `stops_per_hour`
  is the average number of stops per hour **of driving or turning** (a robot
  that stands still, or is stopped already, cannot be stopped); 0 = none.
  Each robot has its own random stream, so its stops do not depend on the other
  robots. While driving the robot brakes with its maximum deceleration; while
  turning it stops at once; actions go on running. It then continues with its
  order.
- A stopped robot reports a **protective field violation** in its state
  (`safetyState.fieldViolation`) and `driving` false once it stands still. It
  is **not counted as waiting** (section 10) and therefore not part of a
  deadlock cycle: the controller is not at fault.
- The result has the number of stops (`random_stops`).
- **Varying action durations** (**S38**): with `action_variation` (0.2 = up to
  20 %) every action takes its normal time (section 4) times
  `1 + u × action_variation`, with `u` drawn at random between 0 and 1 for each
  action. Durations only get longer. Each robot has its own random stream and
  each order its own part of it, so the durations of an order do not depend on
  what earlier orders did. 0 = none.
- **Breakdowns**: one `[[breakdown]]` section per breakdown (`manufacturer`, `serial`,
  `at` seconds from the start, optional `repair_after` seconds). At `at` the robot drops
  its order as `cancelOrder` does (the part to the node it is heading for is kept),
  brakes to a stop where it is (a robot on a lift ride was not tried), and until repaired reports a FATAL error `BREAKDOWN` (not one of the
  predefined types, as `BATTERY_EMPTY`) and refuses every new order with
  `MOBILE_ROBOT_NOT_AVAILABLE`. Instant actions are still taken. At the repair the error
  goes and the robot drives on to the end of the edge it was braking on, then takes
  orders again. No breakdown is random; times are rounded to whole steps; the robot must
  exist, and `at` and `repair_after` must be finite (`at` 0 or more, `repair_after` above
  0), else the scenario is refused with the number of the entry. botsim's own controller
  sees the FATAL error in the robot's state: it gives the robot no job (it is not
  ready), ends its task, gives back its route, and puts the jobs whose tote the robot has
  not picked up back in the queue for other robots. A tote the robot carries is lost
  with it and counted as rejected (`MOBILE_ROBOT_NOT_AVAILABLE`). The queue behind a
  broken robot on a lane stays (counted as standstills, not as a deadlock) until it is
  repaired. Any FATAL error is treated alike, not only `BREAKDOWN`.
- **Connection outages** (only with `[mqtt]`): one `[[mqtt.outage]]` section per outage
  (`manufacturer`, `serial`, `at` and `length`, seconds of world time). At `at` the
  robot's connection to the broker is cut without a goodbye, so the broker sends its
  last will (`CONNECTION_BROKEN`; in 2.1 `CONNECTIONBROKEN`). The robot goes on with its
  order, but sends no state and takes no message (an order sent meanwhile is lost, not
  kept by the broker). After `length` it connects again, publishes `ONLINE` and sends its
  state at once. The factsheet stays retained at the broker. The robot must exist,
  `at` must be 0 or more and `length` above 0, else the run is refused. With botsim's
  own controller (`fleet = "botsim"`) nothing reacts to the silence.
- **Lost messages** (only with `[mqtt]`): one `[[mqtt.loss]]` section per loss
  (`manufacturer`, `serial`, `message` = `order`, `instantActions` or `state`, `at`
  seconds of world time, optional `count`, default 1). From `at` on, the next `count`
  messages of that kind to the robot (orders, instant actions) or from it (states) never
  arrive; the connection stays. A lost state counts as sent for the robot (so another
  controller's robot does not send it again before its next event or heartbeat). Only
  these three kinds, no random loss, and no delay of single messages (`message_delay`
  delays all). The run's notes say how many were lost. The robot must exist, `at` 0
  or more and `count` 1 or more, else the run is refused. botsim's own controller waits
  for the robot's state to show an order; with `resend_after` in `[mqtt]` (seconds, above
  0, default off) it sends the orders and updates not yet shown again, in their order,
  when the oldest was sent that long ago (the same message, as a lost one would have
  been). A robot that had it after all answers `SAME_ORDER_UPDATE_ID` or
  `OUTDATED_ORDER_UPDATE`; with `resend_after` set these are not taken as refusals.
  Without it a lost order stays unanswered and its job stays on the robot.

## 11. Scenario file and result

- One TOML file, `version = 1`: `[run]` (name, seed, duration, `start_time`),
  `[site]` (the layout `lif`), `[sim]` (`time_step`), robot groups (`[[robot]]`)
  and optional `[server]` and `[jobs]`. Paths are relative to the scenario file;
  unknown keys are errors. All keys: [botsim-scenario](../crates/scenario/README.md).
- `[site] zone_sets` names the site's zone set files (§7c: the controller sends
  them to the robots).
- `[server] cycle` (seconds, default the time step, a whole number of steps): the
  controller runs once in each cycle, with the reports of all steps since its
  last one and the jobs that came meanwhile; in the first step and once at the end
  of the run too.
- Optional in `[sim]`: `deadlock_timeout` (seconds, default 30), `safety_stop`
  (default true, §7a), `drive_through_nodes` (default true, §2) and
  `message_delay` (seconds, default 0, §1a).
- **Start heading (S96):** per robot group `start_heading` is a number (radians, 0 =
  east, the same for all, default 0) or `"road"`: each robot faces the start
  direction of the first edge in the layout that leaves its start node and that its
  type may drive (an edge between maps only if there is no other; no such edge:
  east). `start_headings = [...]` gives one heading for each start node instead
  (the count must match `start_nodes`). `botsim_scenario::road_heading` gives the
  heading for a node, for the checker.
- Optional `conflict_reservation` (default true, §9 "Swept-area reservation") and
  `conflict_clearance` (m, default 0.10, the gap below which two bodies conflict).
- Optional `route_load_weight` and `route_wait_weight` (metres, default 0, §9
  "Route with load").
- **Debug option `stop_at_first_deadlock`** (**S59**, default `false`): the run
  ends in the step in which the first deadlock is reported (that is after the
  deadlock timeout, §10), so the situation can be looked at (who is in the
  cycle, where the robots stand). The result has `stopped_at_first_deadlock:
  true`, `ticks` is the number of steps actually run (it is the scenario's full
  number otherwise), the jobs and metrics are those of the shortened run, and the
  deadlock is listed as still lasting (`ended_time` null). Without a deadlock the
  run goes on to its end.
- Result: a JSON summary on standard output (scenario, seed, ticks, jobs,
  deadlocks,
  metrics, collisions, and for each robot its type (`manufacturer`,
  `series_name`, **S57**), the number of jobs it finished (`jobs_done`, 0 without
  jobs) and its final position). It has no clock times or
  file paths, so the same scenario gives the same bytes.
- Exit codes: 0 done, 1 error (message on standard error), 2 wrong command line.
- Command line: `botsim [--timing] <scenario.toml>` (the package of `crates/runner`, U7).

## 12. Known simplifications (not modelled yet)

**Future: rescue of an empty robot (decided later, not now).** A robot with an empty
battery stays where it is for ever; in a real warehouse an operator helps from
outside the system. Two ways, to be built when wanted: (a) a timed battery swap in
place (scenario keys such as `rescue_after_seconds` and `rescue_charge`, off by
default): the charge jumps up and the controller goes on with the same plan; (b) a
manual move: the robot is carried away and told its new position with the instant
action `initPosition`; the controller sees the new node and plans the rest of the
job (pickup or drop) from there, which needs an interface to move a robot by hand.
The job of an empty robot that carries a load stays on that robot meanwhile.

Three-wheel limits are the simulator's own choice (no turning radius in the
factsheet, §2), and the baseline does not know how tight a curve may be; a job
that no route without a forbidden turn can serve waits for ever (and is searched
for again every cycle); the nearest robot is chosen by route length by node, not
counting turns; no blending through corners; route costs are distances, not
travel times (a curve may be driven slower, §2); leaving the edge within the LIF
corridor; per-robot-type edge properties of the LIF (paths, speeds, corridors);
rotation restrictions at nodes; node orientation and deviation; edge actions; other instant actions;
operating modes; state report timing (a report is made when the controller asks
for it, once in every step, not every 0.5 s, and a delay is the same for all
messages, §1a); horizon actions;
random breakdowns (§10b has the scripted ones); walls as obstacles of the safety stop (§7a); deadlock
resolution beyond the baseline's re-routing (§9);
station properties beyond the interaction nodes (§8); the other per-type LIF edge properties (§2, rotation rules done, not planned around by the baseline); the viewer (the
Rerun recording was dropped, U5). Lifts hold one robot and doors are tied to
edges (§7g, §7h).

## 13. Speed and scale (**S52**)

All figures in this section are from botsim 0.1 and were not taken again.

The brief's target is about 1,000 robots. Measured with
`cargo run --release -p botsim --example scale -- <robots> <side> <seconds> <jobs per robot per hour>`
(a one-way Manhattan grid with 6 m between nodes, 0.05 s steps, one thread):

| Robots | Grid | Before | After |
|---|---|---|---|
| 1000, idle | 50 × 50 | 65 ms per step | 3 ms |
| 1000, busy | 50 × 50 | 102 ms per step (0.5 × real time) | 5–17 ms (3 – 10 × real time) |
| 1000, busy | 100 × 100 | not measured | 11 ms (4.5 × real time) |
| 100 | 30 × 30 | 1.4 ms | 0.3 ms |

What was slow, and what was done:
- **Collisions:** every pair of robots was tested (500,000 pairs at 1,000 robots,
  18 ms). Now a **broad phase** with the `aabb` index (a bounding box per robot,
  rebuilt every step; robots in a lift cabin are left out; one tree for all
  floors, the floor is compared in the exact test) hands only robots with
  meeting boxes to the exact test. The boxes are padded by 1 µm so that touching
  robots are never missed. The result and its order are the same as before
  (tested against all pairs).
- **Which node a robot stands on** (controller, several times per cycle) scanned
  every node. Now a grid of 1 m cells (`NodeGrid`); same answer (tested).
- **Dispatch:** a path search per free robot per job. Now **one search backwards
  from the pickup** gives the route length from every node; only the chosen robot
  gets a plan. The nearest robot is chosen as before (equal distance, to a
  nanometre: the robot added first). A job whose drop cannot be reached from its
  pickup is recognised once and waits (before, it was retried against every free
  robot in every cycle). Note: the distance used to choose the robot is the plain
  shortest route; a later detour into a lift lay-by to wait (§9) is not counted.
- **Deadlock check:** "who stands on my next node" looked at every robot; now a
  grid of the robots' positions.

What was still the biggest cost at 1,000 robots when these figures were taken
(botsim 0.1, about 6 + 5 ms per step): a VDA 5050 state message built for every
robot twice per step. Robots now report in the compact form of `botsim-link`; the
figures have not been taken again.

**Observer cost** (the `aabb` change does not touch the observer; measured
separately, 1,000 robots on 100 × 100, an observer that only counts): no
observer 5.4 ms per step; a snapshot every step (0.05 s) 7.1 ms (+1.7 ms);
every 0.5 s 5.7 ms; every 2 s about 5.7–6.3 ms (within the noise of the
measurement, ±0.5 ms). So a viewer should not take a snapshot every step at this
size; the snapshot interval (§7b) exists for that.

**Result worth knowing:** with 1,000 robots on 2,500 nodes (40 % of the nodes)
the baseline gridlocks: in 100 s of simulated time 6 of 1,659 jobs were done and
9 deadlocks were reported, with 0 collisions. The baseline reserves nodes first
come first served and cannot resolve a deadlock. At 1,000 robots on 10,000 nodes
no deadlock was reported in 120 s.
