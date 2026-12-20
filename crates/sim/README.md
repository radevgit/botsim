# botsim-sim

The simulator: one layout, a clock with a fixed time step, and robots that
execute orders. It reads no files and uses no network; a controller and the file
formats live in other crates.

The same inputs and seed give the same run.

It talks in the messages of [botsim-link](../link/README.md), which for robots
have the meaning of VDA 5050; it reads and writes no VDA 5050 message (that is
[botsim-vda](../vda/README.md)'s). VDA 5050 types are used for setup data only: a
robot's factsheet and the zone set of the site.

## Main types

The layout graph (`Graph`) and the robot types (`RobotSpec`) are in
[botsim-model](../model/README.md), the zone set (`ZoneSet`) in
[botsim-link](../link/README.md).

| Type | |
|---|---|
| `world::World` | the world: add robots, doors, lifts, obstacles, walks and breakdowns, send messages, step, get the reports and the results |
| `obstacle::ObstacleSpec`, `botsim_crowd::WalkSpec` | a thing that appears and is removed; a route people walk |
| `robot::Unread` | what was sent to a robot and could not be read, with its error |
| `jobs::JobGenerator` | seeded random transport jobs (pickup node, drop node) |
| `observer::Observer` | a read-only view of the run, e.g. for a recording or a viewer |

## Using it

1. Build a `Graph`, then `World::new(graph, time_step, start_unix_ms)`.
2. `add_robot` for each robot.
3. Each step: take `reports` (once in every step) and `lift_reports` or
   `door_reports`, let your controller (in every step or less often) send messages
   with `send`, `command_door` and `command_lift`, then `step`.
4. Read `collisions`, `deadlocks`, `wait_totals` and `snapshot`.

Robot `i`, in the order the robots were added, has the number `(i, 0)`; doors and
lifts are numbered the same way. A message that names what is not there is an
error or is refused by the robot, never a panic.

The controller of the [fleet server](../server/README.md), with the
[baseline's traffic rules](../baseline/README.md), is a ready controller; the
[command line crate](../runner/README.md) connects it to a world, and the
[scenario crate](../scenario/README.md) builds a world from a TOML file. The
simulator and the server do not depend on each other.

## What it simulates

- **Orders:** base and horizon, order updates, rejection with the VDA 5050
  errors. Node actions are timed waits with their blocking types.
- **Instant actions:** `cancelOrder`, `startPause`, `stopPause`, `startCharging`,
  `stopCharging`, `enableZoneSet`, `deleteZoneSet`, `stateRequest`,
  `factsheetRequest`; others are answered with an error.
- **Driving:** differential, omnidirectional and three-wheel robots; straight
  edges and LIF trajectories; edge orientation, rotation rules and speed limits;
  driving through nodes where it can; several maps.
- **Safety stop:** a protective field ahead of a moving robot; it brakes for
  another robot, an obstacle or a person in it.
- **Obstacles:** circles such as chairs that appear and are removed at set times
  (`World::add_obstacle`).
- **People:** they walk set routes, give way to robots and step around a standing
  one (`World::add_walk`). A robot cannot tell a person from a thing.
- **Going round:** where an edge's corridor has room, a robot that has stood 3 s
  before a thing asks its controller and drives round it.
- **Breakdowns:** a robot stops and reports a fault, and may be repaired
  (`World::add_breakdown`).
- **Doors and lifts**, with their own command ports; one robot rides a lift at a
  time.
- **RELEASE zones:** robots request them and do not enter before they are
  granted; leases and revocation.
- **Battery and chargers**, **message delay**, and **disturbances** (lower top
  speed, random short stops, varying action times).
- **Observation:** collisions, deadlocks (rings of waiting robots), who waits for
  whom and why.

## What it does not do

- It does not decide anything: no routes, no job assignment, no traffic rules.
- Collisions and deadlocks are reported, not prevented or resolved.
- No walls. A robot standing at a node has no protective field; one turning there
  looks only for obstacles and people, not for robots.
- Zone types other than RELEASE are loaded and checked, but robots do not react
  to them. One zone set, for one map.
- No edge actions. The operating mode is always `AUTOMATIC`.

The exact rules are in [docs/rules.md](../../docs/rules.md).
