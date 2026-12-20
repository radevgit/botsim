# How many robots does this warehouse need?

I simulated one day in a made-up warehouse of 150 m x 95 m with [botsim](https://github.com/radevgit/botsim), an open
source warehouse fleet simulator. The robots carry up to six totes per trip. Orders, one tote each, come in from 07:00 to 20:00, with
peaks around 11:00 and 15:00: 4,053 orders in the day.

![Orders coming in and orders done per hour, with 20, 30 and 50 robots](../img/warehouse9_day.png)

| Robots | Order delivered after, on average | Slowest order | Longest queue |
|---|---|---|---|
| 20 | 33 min | 153 min | 488 orders |
| 30 | 15 min | 79 min | 188 orders |
| 50 | 10 min | 29 min | 16 orders |

With 20 robots the orders pile up already in the morning. 30 robots follow the demand for most of the day, then fall
behind. There are only eight chargers: over the day the 20, 30 and 50 robots spend 9, 21 and 6 robot-hours waiting
for one, and the deep drops in the afternoon are probably that.

The model has one-way rack aisles (a VDA 5050 layout), traffic rules, batteries and charging, lifting to rack
heights and short random stops. The demand, the battery and charger figures, the handling time and the lift speed
are assumed, not measured.

## Try it

This needs botsim built from the repository (it is newer than release 0.2):

```sh
cargo run --release -p botsim -- scenarios/warehouse9/robots_50.toml

# record the day and watch it
cargo run --release -p botsim -- --record warehouse9.botrec --record-interval 10 \
    --geometry scenarios/warehouse9/warehouse9.geometry.json scenarios/warehouse9/robots_50.toml
cargo run --release -p botsim-viewer -- warehouse9.botrec
```

Use `robots_20.toml` or `robots_30.toml` for the smaller fleets.
