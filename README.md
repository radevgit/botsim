# botsim

Warehouse fleet simulator for mobile robots (AMR, AGV, forklifts). Test your
fleet logic before you connect real robots.

- Dispatching, traffic control and charging
- VDA 5050 LIF layouts
- Runs headless, 12 hours of warehouse work in minutes
- Measured on throughput, waiting, deadlocks and collisions
- Replay in a viewer or export as video

![Robots in a simulated warehouse](docs/img/warehouse.gif)

Video: [a run on a more complex warehouse, 6:40](https://www.youtube.com/watch?v=WVp4MgZwQKg)

```text
12 h run, 90 robots, mixed fleet
jobs offered   10,836  (about 900 per hour, 3x what the fleet can carry)
jobs done       3,130
collisions          0
deadlocks           3  (25 to 60 s each, all resolved)
```

## VDA 5050

- Layouts: LIF files
- Messages: standard VDA 5050 3.0.1, no custom fields, checked against the
  official schemas
- Library only, no MQTT ([details](crates/vda/README.md))

## Quick start

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.jsonl scenarios/warehouse.toml
cargo run --release -p botsim-viewer -- run.jsonl
```

## What's new in 0.2

- Traffic rules (`policy = "traffic"`): each road piece and spot is held by one
  robot at a time, with a claim horizon of 3; routes avoid charger bows unless they
  end there; a robot standing behind another that has stood still re-routes; a refused
  charger is replaced by the next one; a free robot below the low limit takes a job
  only when no charge trip can start; RELEASE zones; cancelled and refused orders.
- Areas as polygons: an `[[area]]` (keep-clear or route area) is a shape on the floor;
  the nodes inside it are found when the scenario loads.
- `[waiting]` fleet rule: an idle robot that is not at a waiting place steps out to
  the nearest free waiting place, or to a free parking stall when none is free.
- Viewer: the Zones toggle shows the areas, and `--check` loads the road groups of the
  scenario (`<scenario>.groups.json`) and the layout check overlay.

## warehouse6: the final warehouse

`scenarios/warehouse6.toml`: a warehouse of 240 m x 140 m with 90 robots of five types
(X1 carrier, Y2 forklift, T3 three-wheel, O4 omnidirectional, C5 small), jobs between
shelf, rack and bay stations, traffic rules, 12 simulated hours, seed 29.

A 24-hour run of the same file (86,400 s): 0 collisions, 0 deadlocks, 2,446 jobs done,
101.9 jobs per hour.

Run it and view it from the repository:

```sh
cargo run --release -p botsim -- --record warehouse6.jsonl --record-interval 10 \
    --geometry scenarios/warehouse6.geometry.json scenarios/warehouse6.toml
cargo run --release -p botsim-viewer -- --check scenarios/warehouse6.toml warehouse6.jsonl
```

From an unpacked release, with the programs next to the `scenarios` folder, the same
commands use `./botsim` and `./botsim-viewer` in place of `cargo run`. The layout is
read next to the scenario file, so the scenario path can be given from any folder.
The 12-hour run takes a few minutes.

## How a run works

```mermaid
flowchart LR
    scenario["Scenario file<br/>layout, robots, jobs"] --> run

    subgraph run["botsim"]
        sim["Simulator<br/>robots, doors, lifts"] -->|states| controller["Fleet controller<br/>jobs, routes, traffic"]
        controller -->|orders| sim
    end

    run --> summary["Summary (JSON)"]
    run --> recording["Recording"]
    recording --> viewer["Replay viewer"]
```

## Workspace

```text
botsim/
├── crates/
│   ├── model/         layout graph, robot types, path and safety geometry
│   ├── link/          compact messages: fleet server, robots, doors, lifts
│   ├── vda/           translation between link and VDA 5050 messages
│   ├── sim/           simulator: world, robots, orders, collisions, jobs
│   ├── scenario/      scenario file (TOML): loading, building the world
│   ├── router/        route search on the layout graph
│   ├── dispatcher/    jobs to robots, charging and parking trips
│   ├── server/        fleet server: control loop, slot for the traffic rules,
│   │                  traffic adapter
│   ├── baseline/      first come, first served traffic rules, kept as reference
│   ├── traffic/       passing order at shared spots (policy = "traffic")
│   ├── space/         swept robot outlines and the conflict map
│   ├── runner/        command line, JSON summary; connects the server and the
│   │                  simulator (package botsim)
│   ├── check/         static layout checker (checks: see its README)
│   ├── record/        recording of a run (JSON Lines)
│   ├── replay/        recording of the fleet server's inputs, and replay
│   ├── export/        PNG frames for videos, layout generators
│   └── viewer/        replay window, check overlay, usage heat map
└── scenarios/         example scenarios and layouts
```

Each crate's package is `botsim-<folder>`, except the runner, which is `botsim`.

Details: [run](crates/runner/README.md), [check](crates/check/README.md),
[conflict map](crates/space/README.md), [viewer](crates/viewer/README.md),
[video](crates/export/README.md).

## Licence

MIT
