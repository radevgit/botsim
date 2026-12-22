# botsim-scenario

The scenario file (TOML) that describes one run: loading it, checking it, and
reading the files it names. Used by the [runner](../runner/README.md), which
builds the simulated world from it, and by the [layout checker](../check/README.md).

## Using it

| Call | |
|---|---|
| `Scenario::load(path)` | read and check a scenario file (`from_toml` for text) |
| `load_files(base_dir)` | read the layout, factsheets and zone sets once, relative to `base_dir` (the scenario's folder): `SiteFiles` |

Unknown keys are errors. Problems with the scenario or its files come back as a
`ScenarioError`.

## File format

Examples are in [scenarios/](../../scenarios). A file starts with `version = 1`;
a file of another layout is refused.

```toml
version = 1

[run]
name = "ring-jobs"
seed = 7
duration = 1800.0
start_time = 2026-11-20T10:00:00Z

[site]
lif = "ring.lif.json"
zone_sets = ["ring_zones.json"]

[sim]
time_step = 0.05

[server]
policy = "traffic"

[[robot]]
# …
```

### `[run]`

| Key | Default | |
|---|---|---|
| `name`, `seed` | required | the seed fixes all random values |
| `duration` | required | seconds |
| `start_time` | required | UTC, like `2026-11-20T10:00:00Z` |
| `stop_at_first_deadlock` | false | end the run at the first deadlock |

### `[site]`

| Key | Default | |
|---|---|---|
| `lif` | required | the LIF layout file |
| `zone_sets` | none | a list of VDA 5050 zone set files (each the `zoneSet` object or a whole message), at most one for each map |
| `charger_power_w` | none | makes stations of type `charger` chargers |
| `geometry` | none | a `botsim-record` geometry file: people of the walks do not step through its walls, racks and shelves; robots do not see it |

### `[sim]`: the simulated world

| Key | Default | |
|---|---|---|
| `time_step` | required | seconds |
| `deadlock_timeout` | 30 | seconds a ring of waiting robots must last |
| `safety_stop` | true | robots brake for robots and obstacles ahead |
| `drive_through_nodes` | true | no stop at a node where it is not needed |
| `drive_round_speed` | 0.3 | m/s at most while a robot drives round a thing on its line |
| `message_delay` | 0 | seconds a message takes, each way |

### `[server]`: the controller (the section may be left out)

| Key | Default | |
|---|---|---|
| `cycle` | `time_step` | seconds between two cycles of the controller, a whole number of time steps |
| `policy` | `"baseline"` | who decides which robot may go: the [bundled baseline](../baseline/README.md) or `"traffic"`, the [traffic module](../traffic/README.md) (it also answers RELEASE zone requests). The `botsim` command goes by it; the run functions of its library take the rules from their caller |
| `charge_low` | 25 | percent below which the controller sends a robot to charge |
| `charge_reserve` | 10 | percent a robot keeps above what a job needs (the trip, the work and the way to a charger); a robot that does not cover a job goes to charge instead ([rules](../../docs/rules.md#energy-rule-i1b-the-d4-brief)). Used with `charger_power_w` and batteries |
| `[server.charge_break]` | none | a daily charging break: `from` and `to` (`"HH:MM"`, the clock of `start_time`) and `below` (percent); in these hours a free robot below `below` goes to a free charger also when jobs are waiting ([rules](../../docs/rules.md#charging-break)). Needs `charger_power_w` |
| `conflict_reservation` | true | the controller gets the conflict map of the layout |
| `conflict_clearance` | 0.10 | metres: bodies nearer than this conflict |
| `route_load_weight`, `route_wait_weight` | 0 | metres added to a route's cost for busy places: for each other robot that holds an edge or the node it ends at (as the rules of `policy` say), and for the robots that have waited there |
| `claim_horizon` | none | traffic module only: nodes beyond the last released one that a route is taken into the passing order (at least 1); without it there is no limit |
| `claim_whole_stretches` | false | traffic module only, with `claim_horizon`: no taken part ends inside a two-way single-lane stretch |

### `[[robot]]`: a group of robots of one type (at least one)

| Key | |
|---|---|
| `manufacturer`, `serial_prefix` | serial numbers are `<prefix>-001`, `-002`, … |
| `factsheet` | VDA 5050 factsheet file |
| `start_nodes` | one node per robot; this sets the number of robots |
| `start_heading` | radians (default 0), or `"road"`: along the road leaving the start node |
| `start_headings` | instead: one heading per start node |
| `action_time` | seconds an action takes |
| `[robot.action_times]` | seconds per action type; `pick` and `drop` take 5 s unless listed here |
| `loaded_speed` | top speed in m/s while the robot carries a load, from a finished `pick` to the next finished `drop`; the factsheet's `maximumSpeed` is the speed without a load. Above 0 and not above `maximumSpeed`. Default: the same speed with and without a load |
| `trays` | totes a robot carries (at least 1, default 1); with more than one a trip takes several jobs that share a station ([rules](../../docs/rules.md)) |
| `lift_speed` | m/s of the fork up and down its mast, at stations of type `shelf`; needs `[shelves]`. Default: the fork takes no time |
| `zone_requests` | `"on_release"` (default) or `"on_horizon"`: when a RELEASE zone is requested |
| `battery_wh` | battery capacity; without it no battery model |
| `drive_wh_per_m`, `idle_w`, `work_w` | energy use (default 0); need `battery_wh` |
| `start_charge` | percent, or `[low, high]` for a random value per robot (default 100); needs `battery_wh` |

### `[jobs]`

Without this section no jobs are created and no controller runs.

| Key | |
|---|---|
| `rate_per_hour` | average new jobs per simulated hour, the same all run long, or |
| `demand_per_hour` | a list: the average new jobs per hour in each period from the start of the run. It must cover `duration`; the summary then has figures per period |
| `demand_period` | seconds one value of `demand_per_hour` holds for (default 1800), a whole number of time steps |
| `trip_window` | with `trays`: a trip is made of this many of the oldest waiting jobs at most (default: of all) |
| `nodes` | jobs between these nodes (at least two), or |
| `stations` | jobs between these LIF stations, or |
| `pickup_stations`, `drop_stations` | jobs from the first to the second list; `both_directions = true` also makes them backwards |

With none of the three, jobs go between all stations of the layout.

**Kinds of job.** `[[jobs.kinds]]` tables give kinds of job with their shares
(in percent, adding up to 100). For each job the kind is drawn first, then its
pickup and drop as the kind says. Use it with `stations` or without, not with
`nodes`, `pickup_stations` or `drop_stations`.

| Key | |
|---|---|
| `share` | the share of this kind in percent (>= 0) |
| `from`, `to` | station ids: picked up at one of `from`, dropped at one of `to` (both, or neither) |
| `name` | optional, for the messages |

A kind with neither `from` nor `to` draws between the stations of `stations` (all of
the layout if there are none), as the jobs without kinds do. A pickup and a drop are
never the same node. Racks at both ends (rack to rack) is `from` and `to` with the same
station ids. It is an error if a kind with `from` and `to` has no pickup node and drop
node that differ, or if two stations of a kind without `from` and `to` share a node.

```toml
[jobs]
rate_per_hour = 900.0
stations = ["GOODS-IN-1", "RW00", "GOODS-OUT-1"]
[[jobs.kinds]]
name = "inbound"
share = 35.0
from = ["GOODS-IN-1"]
to = ["RW00"]
[[jobs.kinds]]
name = "other"
share = 65.0
```

### `[disturbances]`

| Key | Default | |
|---|---|---|
| `enabled` | true | false switches the section off |
| `speed_variation` | 0 | each robot's top speed lowered by up to this share |
| `action_variation` | 0 | each action up to this share longer |
| `stops_per_hour` | 0 | random short stops per hour of driving |
| `stop_seconds_min`, `stop_seconds_max` | 5, 15 | length of a stop |

### `[[breakdown]]`

A robot breaks down: it drops its order, stops, reports a FATAL `BREAKDOWN` error and
refuses new orders until repaired. One section per breakdown.

| Key | Default | |
|---|---|---|
| `manufacturer`, `serial` | required | the robot, e.g. `ACME` and `R-001` |
| `at` | required | seconds from the start of the run |
| `repair_after` | never | seconds after the breakdown until it is repaired |

### `[[obstacle]]`

A thing on a floor that is not a robot, such as a chair or a standing person: a circle.
A robot stops for it (with `safety_stop`) and goes on when it is removed, or, after 3 s,
drives round it where the edge's corridor has room and the controller allows it. The controller does
not know of it otherwise. An obstacle that is due appears only when no robot is on its
spot or too close to stop. The run's summary then has
`obstacles` with the `stops`, the `stopped_seconds` and the `contacts` (a robot ran
into one). One section per obstacle.

| Key | Default | |
|---|---|---|
| `id` | required | a name of its own |
| `map` | required | the floor (map id of the layout) |
| `x`, `y` | required | the centre in metres, as in the layout |
| `diameter` | required | metres |
| `from` | 0 | seconds from the start of the run at which it appears |
| `until` | never | seconds from the start at which it is removed |

### `[[walk]]`

A route people walk on a floor. People come at random times (from the seed), walk the
route, each a little to its left or right and now and then crossing it, stand at its end
and are gone. They give way to robots and step around a standing one, and with
`safety_stop` a robot's protective field stops for them and a robot goes round one who
stays on its line, as round any thing ([rules](../../docs/rules.md)). A recording carries where each person is, and the viewer
draws them. One section per route.

| Key | Default | |
|---|---|---|
| `id` | required | a name of its own |
| `map` | required | the floor (map id of the layout) |
| `points` | required | `[[x, y], ...]` in metres, at least two. With `[site] geometry` a piece that goes through a wall is replaced by the way round, so two points are enough |
| `per_hour` | required | people who start it per hour, on average; at most 3600 |
| `speed` | required | m/s |
| `stand` | 0 | seconds a person stands at the last point, or sits or stands at their place on a visit. `[least, most]`: each person draws their own, evenly between the two (assumed) |
| `diameter` | 0.5 | metres |
| `width` | 2.5 | metres people keep inside, around the route; at least `diameter`. A person leaves it only where a standing robot leaves no room in it |
| `seats`, `standing_places` | none | `[[x, y], ...]`: with either, a walk is a visit, see [rules](../../docs/rules.md) |
| `ride` | none | `{ lift, map, points }`: `points` above end at the door of the `[[lift]]` `lift`, and this goes on from its door on the floor `map` |

### `[shelves]`

The heights of the shelves, for robots with a `lift_speed`: the height is drawn evenly
between the two for each job.

| Key | |
|---|---|
| `min_height` | metres, the lowest shelf: there the fork takes no time |
| `max_height` | metres, the highest shelf |

### `[mqtt]`

With this section the run goes through an MQTT broker as VDA 5050
([botsim-mqtt](../mqtt/README.md)). It cannot be used with `--timing` or
`--record-inputs`.

| Key | Default | |
|---|---|---|
| `host`, `port` | `127.0.0.1`, `1883` | the broker |
| `interface` | `"vda5050"` | the `interfaceName` level the topics start with |
| `speed` | 1 | the run goes at most this much faster than real time |
| `fleet` | `"botsim"` | whose fleet controller drives the robots: botsim's own, with the jobs of `[jobs]`, or `"external"`, yours |
| `version` | `"3.0.1"` | the VDA 5050 version the robots speak; `"2.1"` only with an external controller |
| `resend_after` | never | seconds after which botsim's own controller sends an order again that the robot's states have not shown |

### `[[mqtt.outage]]`

With `[mqtt]` only. A robot's connection to the broker is cut: the broker sends its last
will (`CONNECTION_BROKEN`), the robot hears and says nothing, but keeps driving its
order. After the outage it connects again, publishes `ONLINE` and sends its state at
once. For testing a controller's reconnect handling. One section per outage.

| Key | Default | |
|---|---|---|
| `manufacturer`, `serial` | required | the robot, e.g. `ACME` and `R-001` |
| `at` | required | seconds from the start of the run |
| `length` | required | seconds without a connection |

### `[[mqtt.loss]]`

With `[mqtt]` only. Single messages of a robot are lost: from `at` on, the next `count`
messages of that kind never arrive, and the connection stays. For testing how a
controller handles a lost order or state. One section per loss. See `resend_after` in
`[mqtt]`.

| Key | Default | |
|---|---|---|
| `manufacturer`, `serial` | required | the robot, e.g. `ACME` and `R-001` |
| `message` | required | `order` or `instantActions` (to the robot), `state` (from it) |
| `at` | required | seconds from the start of the run |
| `count` | 1 | how many messages are lost |

### `[[door]]` and `[[lift]]`

| Door key | |
|---|---|
| `id`, `edges` | the layout edges through the door |
| `passage_width` | metres (optional): wider robots cannot pass |
| `open_seconds`, `close_seconds` | |
| `hold_seconds` | optional: closes by itself after this long open |

| Lift key | |
|---|---|
| `id`, `floors` | map ids, lowest floor first (at least two) |
| `doors` | names of the cabin's doors (default `["front"]`) |
| `stops` | where robots ride: `{ node, door, waiting }` (`door` and `waiting` optional) |
| `people` | optional: a lift that people ride (the `ride` of a `[[walk]]`), with room for this many; then no `stops` |
| `start_floor` | default: the first floor |
| `travel_seconds_per_floor`, `door_open_seconds`, `door_close_seconds` | |
| `door_hold_seconds` | optional: the door closes by itself after this long open |

### `[[area]]`: an area of the layout (route costs, keep-clear)

| Key | |
|---|---|
| `name` | for the error messages |
| `polygons` | the shape of the area: one or more polygons in metres on its map, each a list of at least 3 corners `[x, y]` (`polygons = [[[0.0, 0.0], [10.0, 0.0], [10.0, 5.0]], ...]`). No zero side, no zero area, not crossing itself. The nodes inside a polygon (a node on its border counts) are the area's nodes; at least one is expected, else a warning |
| `map` | optional: the name of the map the polygons are on (as in the layout); may be left out when the layout has one map, required with several |
| `factor` | optional, default `1.0`: at least 1.0 (not `nan`); the cost of an edge that starts or ends in the area is multiplied by it for jobs, parking trips and their re-routes (not charging trips; see `docs/rules.md`) |
| `keep_clear` | optional, default `false`: an idle robot in the area (no task, not charging, or waiting for a charger there) is sent to a waiting place outside every kept-clear area and waits there (see `docs/rules.md`) |
| `wait_nodes` | optional, only with `keep_clear = true`: the node ids of the waiting places of this area; default: the nodes outside every kept-clear area that are not on a one-way through lane. A waiting place must not be in a kept-clear area |

### `[waiting]`: the waiting places of the run

| Key | |
|---|---|
| `nodes` | the layout's node ids of the waiting places (at least one) |

With this section every node that is not a waiting place, not a parking station and not in a
kept-clear `[[area]]` is kept clear: an idle robot there is sent to a waiting place (the fleet
rule, see `docs/rules.md`). Chargers and docks are kept clear too. Without the section nothing
changes. A node the layout does not have, or no node, is an error that names `[waiting]`.

A `nodes` key on `[[area]]` is an error: an area is given by its polygons. A bad polygon, no polygon, an
unknown or missing map, a factor below 1.0 or not a number, a `wait_nodes` without
`keep_clear`, a waiting place the layout does not have or one inside a
kept-clear area, or an unknown key is an error that names the area: nothing is loaded.
Without `[[area]]` sections the routes are the plain ones and no robot is sent out of any
place.

## What it does not do

It runs nothing and chooses no controller. Many controller settings above are
only carried here; the runner passes them on.
