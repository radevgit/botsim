# botsim-record

The recording of a run: a JSON Lines file that the [viewer](../viewer/README.md)
and the [PNG exporter](../export/README.md) replay. This crate has the line
types, the writer and the reader.

```sh
cargo run --release -p botsim -- --record run.jsonl scenarios/ring/ring_jobs.toml
```

## Using it

| | |
|---|---|
| Write | `Recorder::new(output)` gives the recorder and a handle; attach it with `World::set_observer_at(Box::new(recorder), interval_seconds)`; call `handle.finish()` after the run to flush and to get write errors |
| Read | `read_recording` (whole file), `Reader` (snapshot by snapshot), `read_recording_partial` (accepts a last line cut off by a stopped run) |

## Format (version 1)

Line 1 is the layout, every other line a snapshot, or an obstacle that appears or
is removed. Maps, nodes, edges and robots are referred to by their position in the
lists.

**Obstacle** (`"type": "obstacle"`): `id`, `map`, `x`, `y`, `radius`, `time` and
`present` (true: it appears, false: it is removed). It comes before the first
snapshot in which that shows. A recording without obstacles has no such line; a
reader made before them cannot read one that has.

**Layout** (`"type": "layout"`): `version`; `maps`; `nodes` (id, map, x, y);
`edges` (id, start, end, length, map_transition, and the curves per robot type
where there are any); `geometry` (static shapes); `robots` (id and type); `areas`
(Z1, optional: each area of the scenario with `name`, `keep_clear`, `factor`, its
`nodes`, each with id, map, x and y, and its `polygons` (A12): each with its `map` (an index
into `maps`) and `corners` in metres; the field is left out when there are no areas). A
recording made before A12 has no `polygons`: its areas are drawn as discs round their nodes.
A kept-clear area is one an idle robot is sent away from (W1); `factor` is the cost
factor of its edges (A1), 1.0 for none. A recording made before Z1 has no `areas`, so
its viewer and exporter show no zones. The format version stays 1: the field is
optional, like `geometry` and `robots`. `start_unix_ms` (optional too) is the time of
tick 0, from the scenario's `start_time`, in milliseconds since the Unix epoch: with it
the clock of the viewer and of the videos shows the time of day (UTC); without it, as in
a recording made before the field, the clock counts from 00:00:00. Snapshot times are
simulated seconds from the start either way.

**Snapshot** (`"type": "snapshot"`):

| Field | |
|---|---|
| `tick`, `time` | step number and simulated seconds |
| `robots` | per robot: id, map, x, y, heading, shape, status, speed, order, last_node, released and planned route; if present: `charge`, `charging`, `waiting` |
| `reservations` | the nodes and edges each robot holds, as the controller published them |
| `blocking` | `[waiter, blocker]` pairs, as the deadlock detector sees them |
| `overlapping` | pairs of robots whose bodies overlap |
| `deadlocks` | the rings of waiting robots that last |
| `lifts`, `doors` | their state |

`waiting` is `{"waiting_for": <robot or null>, "reason": ...}` with the reason
`Release`, `Zone`, `Lift`, `Door` or `SafetyStop`. It is written only while a
robot waits for others, not during its own stop.

`status` has the values `Idle`, `Charging`, `Driving`, `Turning`, `Acting`,
`WaitingForRelease`, `WaitingForZone`, `WaitingForLift`, `RidingLift`, `Held`,
`Obstructed` and `Broken` (broken down; a viewer made before it cannot read such a
recording). `Charging` (V4) is written instead of `Idle` for a robot that is idle
and charging (its `charging` flag is true); the simulator's own status stays `Idle`.
An idle robot that is not charging, also one waiting near a charger, is `Idle`. The
`charging` flag itself is written as before. Recordings made before V4 have no
`Charging` value, but their charging robots are `Idle` with the flag set. The readers
(`read_recording`, `read_recording_partial`) read such a robot as `Charging` (V5), so
the viewer and the exporter show it as charging; the file itself is not changed. Other
robots, and robots already written as `Charging`, read unchanged. An older reader does
not know `Charging`, so a recording with it is for the current viewer and exporter. The
format version stays 1.

Readers accept older recordings without the optional fields, and refuse another
format version.

## Static geometry

Walls and racks are not in LIF. They come from a separate file
(`GeometryFile`, given to `botsim --geometry`) and are stored in the layout line:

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
is only in the picture stops no robot. A viewer made before it cannot read such a
recording.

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
