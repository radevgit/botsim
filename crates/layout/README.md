# botsim-layout

Analysis of a LIF layout for a robot fleet, shared by the static checker
(`botsim-check`) and the fleet server (`botsim-server`). It depends on `botsim-model`,
`botsim-space` and `vdma-lif` only.

- `reach`: where each robot type can drive (the biggest connected set, with its turn
  rules).
- `exit_block`: the places whose only way out another robot can block, and the dead-end
  stubs.
- `junctions`: the junctions and merges where robots cannot pass each other.

It reports nothing by itself: `botsim-check` turns the results into findings.
