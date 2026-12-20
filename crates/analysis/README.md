# botsim-analysis

Reports made from a [recording](../record/README.md) after the run.

```sh
cargo run --release -p botsim -- --record run.botrec scenarios/ring/ring_jobs.toml
cargo run --release -p botsim-analysis --example report -- run.botrec
```

The example prints each report as CSV:

| Report | One row per | Holds |
|---|---|---|
| `StatusTime` | robot | seconds in each status |
| `WaitPlaces` | node | seconds robots waited there, and how many robots |
| `JobsDone` | time slice (300 s; `JobsDone::new` takes another) | jobs done in it, and up to its end |

`jobs_done_by_snapshot` and `jobs_in_progress` give the job figures that the viewer
and the exported frames show. A job counts when the robot gets its next order, so
a job that a robot finishes and then stays without an order is not counted.

## Your own report

Implement `Report`: `snapshot` is called for each snapshot with the time it stands
for, `finish` gives a `Table`. Give it to `run` together with the others, as
[examples/report.rs](examples/report.rs) does. The file is read once, a snapshot at
a time.

What happens between two snapshots is not recorded (`--record-interval`, default
0.1 s).
