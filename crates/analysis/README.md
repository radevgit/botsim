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

## Your own report

Implement `Report`: `snapshot` is called for each snapshot with the time it stands
for, `finish` gives a `Table`. Give it to `run` together with the others, as
[examples/report.rs](examples/report.rs) does. The file is read once, a snapshot at
a time.

What happens between two snapshots is not recorded (`--record-interval`, default
0.1 s).
