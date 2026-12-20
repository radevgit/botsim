# botsim-model

What the botsim crates share about a site and its robots. Library only; it
depends on no other botsim crate, reads no files and uses no network.

## Modules

| Module | |
|---|---|
| `graph` | the track graph of a LIF layout (`Graph::from_lif`): nodes on one or more maps, directed edges, per-robot-type edge rules and curves, stations |
| `spec` | a robot type from a VDA 5050 factsheet (`RobotSpec`): kinematics, speed and acceleration limits, body outline |
| `path` | the geometry of an edge as a line to drive along: straight, or a sampled LIF trajectory (NURBS) |
| `orientation` | the heading a robot must have on an edge (VDA 5050 `orientation`, `OrientationType`) |
| `safety` | the protective field ahead of a moving robot |
| `battery` | what a robot type draws and holds (`BatterySpec`) |
| `disturbance` | the settings of the random disturbances of a run and their checks (`StopSpec`) |
| `swerve` | the shape of a way round a thing, inside the corridor |
| `area` | an area of the layout: routes avoid it, or idle robots are kept out of it |
| `checksum` | a small hash, to tell whether two runs of the same build are in the same state |
| `job` | a transport job (`Job`): from a pickup node to a drop node |
| `robot` | who a robot is: its VDA 5050 identity (`RobotId`) and the small number that stands for it (`RobotNo`) |
| `random` | the random numbers of a run (`Rng`), the same on every platform |
| `angle` | normalising and subtracting angles |
| `zones` | the checks and geometry of the zones of a map on plain points, and a zone in plain data (`Area`); the whole zone set is in [botsim-link](../link/README.md) |
| `collision` | robot bodies placed in the world: overlap and gap |
| `waiting` | when a robot counts as waiting (`stands_waiting`), and why a controller holds one back (`HeldBack`, `WaitReason`) |
| `reservation` | what a controller has reserved for a robot (`Reservation`) |
| `protocol` | the VDA 5050 version in the message headers |
| `errors` | the predefined VDA 5050 error types (`ErrorType`): names and levels (`ErrorLevel`) |
| `time` | a time in whole milliseconds since 1970 (`Millis`); VDA 5050 timestamps (ISO 8601 UTC) from and to it |
