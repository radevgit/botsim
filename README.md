[简体中文](README.zh-CN.md) | [한국어](README.ko.md) | [日本語](README.ja.md)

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
  broker ([MQTT details](crates/mqtt/README.md))
- Your own fleet controller: with `fleet = "external"` in `[mqtt]`, only the
  robots run here and your controller drives them over VDA 5050 3.0.1, or 2.1
  with `version = "2.1"` (example: `scenarios/mqtt/ring_robots_only.toml`)

## Quick start

Needs Rust 1.95 or later.

```sh
# run a scenario, print a JSON summary
cargo run --release -p botsim -- scenarios/ring/ring_jobs.toml

# check a layout without simulating
cargo run --release -p botsim-check -- scenarios/warehouse4/warehouse4.toml

# record a run and watch it
cargo run --release -p botsim -- --record run.botrec scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- run.botrec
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

<pre>
botsim/
├── crates/
│   ├── <a href="crates/model">model/</a>         layout graph, robot types, path and safety geometry
│   ├── <a href="crates/link">link/</a>          compact messages: fleet server, robots, doors, lifts
│   ├── <a href="crates/vda">vda/</a>           translation between link and VDA 5050 messages
│   ├── <a href="crates/mqtt">mqtt/</a>          those messages over an MQTT broker
│   ├── <a href="crates/sim">sim/</a>           simulator: world, robots, orders, collisions, jobs
│   ├── <a href="crates/crowd">crowd/</a>         people who walk set routes among the robots
│   ├── <a href="crates/scenario">scenario/</a>      scenario file (TOML): types, checks, its files
│   ├── <a href="crates/router">router/</a>        route search on the layout graph
│   ├── <a href="crates/dispatcher">dispatcher/</a>    jobs to robots, charging and parking trips
│   ├── <a href="crates/server">server/</a>        fleet server: control loop, slot for the traffic rules,
│   │                  traffic adapter
│   ├── <a href="crates/baseline">baseline/</a>      first come, first served traffic rules, kept as reference
│   ├── <a href="crates/traffic">traffic/</a>       passing order at shared spots (policy = "traffic")
│   ├── <a href="crates/space">space/</a>         swept robot outlines and the conflict map
│   ├── <a href="crates/layout">layout/</a>        layout analysis for the checker and the server
│   ├── <a href="crates/runner">runner/</a>        command line, JSON summary; connects the server and the
│   │                  simulator (package botsim)
│   ├── <a href="crates/check">check/</a>         static layout checker (checks: see its README)
│   ├── <a href="crates/record">record/</a>        recording of a run (binary file)
│   ├── <a href="crates/analysis">analysis/</a>      reports made from a recording after the run
│   ├── <a href="crates/replay">replay/</a>        recording of the fleet server's inputs, and replay
│   ├── <a href="crates/export">export/</a>        PNG frames for videos, layout generators
│   └── <a href="crates/viewer">viewer/</a>        replay window, check overlay, usage heat map
└── <a href="scenarios">scenarios/</a>         example scenarios and layouts, one folder per layout
                       (the robots' factsheets in robots/)
</pre>

Each crate's package is `botsim-<folder>`, except the runner, which is `botsim`.

Details: [scenario file](crates/scenario/README.md), [rules](docs/rules.md),
[run](crates/runner/README.md), [check](crates/check/README.md),
[conflict map](crates/space/README.md), [viewer](crates/viewer/README.md),
[video](crates/export/README.md).

## Licence

MIT
