# botsim-replay

Records what the [fleet server](../server/README.md) decides on, and plays it back.
When a fleet behaves wrongly, the file of its inputs is enough to make the same
decisions again at a desk: no simulator, scenario, layout or factsheet file is
needed.

```sh
cargo run --release -p botsim -- --record-inputs run.inputs scenarios/ring/ring_jobs.toml
cargo run --release -p botsim -- --replay run.inputs
```

(Not to be confused with [botsim-record](../record/README.md), the recording of what
happened in a simulated run, for the viewer.)

## What a recording holds

| Part | |
|---|---|
| header | the format number and the botsim version that wrote it |
| setup | the layout (LIF text), the fleet, zones, lifts, doors, the start time; the traffic rules (the baseline's, or the traffic module with the robot types and conflict map settings it is made from, and its claim horizon if it has one) and the dispatcher; every set-up call (route weights, charging, conflict lists) |
| every cycle | the time and the inbox (state reports, lift states, new jobs, whether somebody watches); a checksum of what came out and one of the state left |
| end | the number of cycles; a file without it was cut off |

A report is written as what changed since the robot's report before. Numbers with a
fraction come back bit for bit. Every part has a check value, so a changed byte is
found.

## Using it

| | |
|---|---|
| Record | make the controller with `controller(&setup)`, then `Recorder::new(output, &setup)`, `recorder.step(&mut controller, now, inbox)` for each cycle, `recorder.finish()` |
| Replay | `replay(input)` gives how many cycles it compared, the first that differs, and what broke the reading, if anything did |
| Replay, messages only | `replay_with(input, Compare::Messages)`, on the command line `--replay run.inputs --messages-only` |
| Read or rewrite | `Reader` (setup, then cycle by cycle), `Writer` |

## What a replay promises

- The same decisions **with the same build on the same kind of machine**. A file of
  another botsim version is replayed all the same; a difference then says no more
  than that the two differ. (Builds of one version cannot be told apart.)
- It **stops at the first cycle that differs** and says whether the messages, the
  state or both do.
- The **messages** checksum covers the whole outbox. The **state** checksum covers
  everything the controller, its dispatcher and its traffic rules keep that can
  change, not the fixed tables made at the start. An input that changes nothing that
  is kept or sent (a report older than the one kept, say) is not seen, since the run
  is the same with it. The state checksum changes whenever the server's inner types
  do; the messages one only with the message types (or another compiler).
- **Messages only:** a recording of a build that keeps the state in another way
  differs in the state checksum from the first cycle. Comparing the messages only
  leaves the state aside (it is not computed) and says whether every cycle gave the
  same messages, held-back reasons and reservations.
- **Watched traffic recordings made before the held road was shown** (botsim
  `b415c5a`, where a watcher got no reservations under the traffic rules) do not
  replay as recorded: a watched outbox now carries the held road, which is in the
  **messages** checksum, so the first cycle with a held road differs. Their state is
  the same in every cycle (checked on a 600 s `m1_short` run: with the reservations
  of each outbox taken as `Some(empty)`, the messages match the recorded checksums
  and the state matches, in all 12,001 cycles). Unwatched recordings and baseline recordings replay unchanged.
- **Recordings made with botsim `3df8817`,** before the traffic rules were asked
  about a job for a robot on a parking trip: baseline recordings replay unchanged. A
  traffic recording replays up to the first such job of which the module cannot place
  the first part; there the decisions change (the old build sent the job all the
  same), so messages and state differ. A recording without such a job replays
  unchanged. What the controller keeps of a refusal is in the **state** checksum only
  while it is there. (Checked on three M1 runs of two hours, unwatched: a baseline
  one and a traffic one without a refusal match in all 144,001 cycles; a traffic one
  differs from cycle 16,914, its first refused job.)
- **RELEASE zones under the traffic rules (step Z1).** The format is unchanged: the setup
  of a recording already holds the site's zones, and the traffic module now gives them to
  its adapter at start and answers the robots' zone requests. So a recording of a zone run
  made by a build before step Z1 does not replay the same on this build: the answers the
  old build left out differ from the first answered request (checked on a ring_jobs run
  under the traffic rules: cycle 474, t = 23.65 s, the first request of the run; the state
  differs from cycle 1, since the module now holds the zones). Conversely, a build before
  step Z1 replaying a new zone recording differs at that same cycle (messages only), and
  its state from cycle 1. Recordings without zones, and baseline recordings, replay the
  same as before (checked on m1_short and mixed_fleet under the traffic rules, and on ring_jobs
  without zones and under the baseline). The wait reasons of a zone run also changed (step Z1,
  I80): the held-back reasons are in the messages checksum, so a recording of a zone run made
  before that differs from the first cycle where a robot's wait reason changes.
- Only the traffic rules and the dispatcher that botsim has can be recorded.
- A file that is damaged, cut off or something else gives an error, not a panic. The
  cycles before a break are replayed.

## Format

Own binary format, number 1; see the documentation of the `file` module.
