# botsim-record

The recording of a run: a binary file that the [viewer](../viewer/README.md) and
the [PNG exporter](../export/README.md) replay. This crate has the line types, the
`Writer` and the reader. The recorder that fills a file from a running simulation
is in the [`botsim` command](../runner/README.md)'s crate.

```sh
cargo run --release -p botsim -- --record run.botrec scenarios/ring/ring_jobs.toml
```

## Using it

| | |
|---|---|
| Record a run | `botsim::recorder::Recorder::new(output)` gives the recorder and a handle; attach it with `World::set_observer_at(Box::new(recorder), interval_seconds)`; call `handle.finish()` after the run to flush and to get write errors |
| Write lines | `Writer::new(output, &layout)`, then `snapshot`, `obstacle`, `people` in the order things happen |
| Read | `read_recording` (whole file), `Reader` (snapshot by snapshot; `next_or_cut` also accepts a cut off last record), `read_recording_partial` (accepts a last record cut off by a stopped run) |

## Format (version 2)

The file starts with the 7 bytes `botrec\0` and the version (one byte). Records
follow, each a kind (one byte), the length of its payload (`u32`) and the payload.
Numbers are little-endian; a text is its length (`u32`) and its UTF-8 bytes; a
list is its length (`u32`) and its items. Maps, nodes, edges and robots are
referred to by their position in the lists. Positions and counts are `u32`, and
`u32::MAX` means none.

| Kind | Record | Payload |
|---|---|---|
| 1 | layout (the first record) | JSON, see below |
| 2 | obstacle | JSON: `id`, `map`, `x`, `y`, `radius`, `time`, `present` |
| 3 | robot | position in the list, id, shape (0: rectangle, 4 × `f64`; 1: circle, 3 × `f64`) |
| 4 | person | number, id, radius (`f64`) |
| 5 | people | time (`f64`), then blocks, one per run of people of one map: map, count, and per person number, x and y (`f32`) |
| 6 | snapshot | see below |

A robot or person record comes before the first line that uses it, and again if
it changes. An obstacle record comes before the first snapshot in which it shows.
A people record comes before each snapshot with people in it, and one more, empty,
when the last has gone. Between two of them a person has moved in a straight line
(`people_at`).

**Snapshot:** tick (`u64`), time (`f64`), the robots and the parts.

Each robot is a byte of flags (1 last node, 2 charge, 4 charging, 8 job,
16 waiting, 32 order, 64 released route, 128 planned route), then map, x, y,
heading, speed (`f64`) and status (one byte), then what the flags say: last node,
charge (`f64`), waiting (the robot waited for, and the reason), order, released
route, planned route. A route is a list of nodes and a list of edges. The order
and the two routes are there only when they differ from the snapshot before.

The parts are a byte (1 reservations, 2 blocking, 4 overlapping, 8 deadlocks,
16 lifts, 32 doors) and then those it names, again only the ones that changed.

| | |
|---|---|
| reservations | the nodes and edges each robot holds, as the controller published them |
| blocking | `[waiter, blocker]` pairs, as the deadlock detector sees them |
| overlapping | pairs of robots whose bodies overlap |
| deadlocks | the rings of waiting robots that last |
| lifts, doors | their state |

Status, in the order of its byte: `Idle`, `Charging`, `Driving`, `Turning`,
`Acting`, `WaitingForRelease`, `WaitingForZone`, `WaitingForLift`, `RidingLift`,
`Held`, `Obstructed`, `Broken`. `Charging` is written instead of `Idle` for a robot
that is idle and charging; the simulator's own status stays `Idle`.

A robot's `job` says that its order is work (it picks or drops something), not a
trip to a charger or to park. The wait reasons are `Release`, `Zone`, `Lift`,
`Door` and `SafetyStop`; a wait is written only while a robot waits for others,
not during its own stop. Door states are `Closed`, `Opening`, `Open`, `Closing`.

**Layout:** `version`; `maps`; `nodes` (id, map, x, y); `edges` (id, start, end,
length, map_transition, and, where there are any, the curves and the corridors per
robot type); `geometry` (static shapes); `robots` (id and type); `areas`
(optional: each area of the scenario with `name`, `keep_clear`, `factor`, its
`nodes`, each with id, map, x and y, and its `polygons`: each with its `map` (an
index into `maps`) and `corners` in metres). A kept-clear area is one an idle
robot is sent away from; `factor` is the cost factor of its edges, 1.0 for none.
`start_unix_ms` (optional) is the time of tick 0, from the scenario's
`start_time`, in milliseconds since the Unix epoch: with it the clock of the
viewer and of the videos shows the time of day (UTC); without it the clock counts
from 00:00:00. Snapshot times are simulated seconds from the start either way.

A reader refuses another format version, and a recording as JSON Lines (format
version 1).

## Static geometry

Walls and racks are not in LIF. They come from a separate file
(`GeometryFile`, given to `botsim --geometry`) and are stored in the layout:

```json
{"version": 1, "shapes": [
  {"id": "wall-north", "mapId": "M", "kind": "wall", "shape": "polyline",
   "vertices": [{"x": 0.0, "y": 8.0}, {"x": 30.0, "y": 8.0}]}
]}
```

`kind`: `wall`, `rack`, `shelf`, `station`, `other`, `image`; `shape`: `polygon` or
`polyline`. Coordinates are metres on the map `mapId`.

`image` is a picture on the floor, such as a floor plan: `"image": "plan.png"` names a PNG
file (relative to the geometry file). It is stretched over the box of the shape's vertices,
drawn under everything else, and stored in the recording. It is for looks only: a wall that
is only in the picture stops no robot.

A shape can carry a name for the viewer and the movie exporter: `label` (the text,
written over the middle of the shape's box), `label_angle` (degrees counter-clockwise,
0 reads left to right, 90 reads upwards; default 0) and `label_size` (the text height in
metres, default 2; it scales with the picture, and text under 4 pixels is left out). A
label needs a font on the system; without one the labels are left out.

## What it does not do

- A snapshot is taken at the chosen interval; what happens in between is not
  recorded.
- No jobs, messages, zones, LIF stations or run figures: those are in the run's
  summary or the layout file.
- It only stores a run; it cannot replay it into the simulator.
