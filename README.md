# botsim

Warehouse fleet simulator for mobile robots (AMR, AGV, forklifts). Test your
fleet logic before you connect real robots.

- Dispatching, traffic control and charging
- VDA 5050 LIF layouts
- Several floors, with robots riding lifts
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
- MQTT: with an `[mqtt]` section in the scenario, the run goes through your
  broker ([translation details](crates/vda/README.md))
- Your own fleet controller: with `fleet = "external"` in `[mqtt]`, only the
  robots run here and your controller drives them over VDA 5050 3.0.1, or 2.1
  with `version = "2.1"` (example: `scenarios/mqtt/ring_robots_only.toml`)

## Quick start

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.jsonl scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- run.jsonl
```

## How a run works

```mermaid
flowchart LR
    scenario["Scenario file<br/>layout, robots, jobs"] --> run

    subgraph run["botsim"]
        sim["Simulator<br/>robots, doors, lifts"] -->|states| controller["Fleet controller<br/>jobs, routes, traffic"]
        controller -->|orders| sim
    end

    broker["MQTT broker<br/>VDA 5050 messages"]
    sim <-.->|"with [mqtt]"| broker
    broker <-.->|"with [mqtt]"| controller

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
│   ├── mqtt/          those messages over an MQTT broker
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
└── scenarios/         example scenarios and layouts, one folder per layout
                       (the robots' factsheets in robots/)
```

Each crate's package is `botsim-<folder>`, except the runner, which is `botsim`.

Details: [run](crates/runner/README.md), [check](crates/check/README.md),
[conflict map](crates/space/README.md), [viewer](crates/viewer/README.md),
[video](crates/export/README.md).

## Licence

MIT
