# botsim-crowd

The people who walk set routes among the robots. It depends on `botsim-model` only
and is called by the simulator ([`botsim-sim`](../sim/README.md)).

- In: the walks (`WalkSpec`) and, at each step, the robots as people see them
  (`RobotSeen`).
- Out: where the people are, floor by floor, and how long they waited.

Each floor has a grid over its people and one over its robots, so that a question
about an area looks only at what is near it. How people behave is described at
`WalkSpec`'s module (`src/walk.rs`).
