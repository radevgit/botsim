# botsim-viewer

Replays a botsim recording in a window: where the robots are, what they do (colour
by status), who blocks whom, where a deadlock forms. The picture is the same one
`botsim-export` draws for a video (same colours, same drawing), made for the size
of the window. Obstacles are brown discs with a dark rim, people pink discs.

![The viewer on a warehouse run: the map with robots coloured by status, the selected robot's details and the status counts on the right, the timeline below](screenshot.png)

Run the commands from the root of the repository (the directory with the
workspace `Cargo.toml`, `scenarios/` and `data/`; `data/` is not in git):

```sh
cd /path/to/botsim
# record a run (and its static geometry), then open it
cargo run --release -p botsim -- --record data/warehouse.jsonl \
    --geometry scenarios/warehouse/warehouse.geometry.json scenarios/warehouse/warehouse.toml
cargo run --release -p botsim-viewer -- data/warehouse.jsonl
```

Use `--release`: a debug build is too slow to load a large recording.

Controls:

| | |
|---|---|
| **Space**, or the Play / Pause button | play / pause |
| **Left** / **Right** | 1 s back / forward (with **Shift**: 10 s) |
| **Home** / **End**, or **Ctrl + Left** / **Ctrl + Right** | jump to the start / the end |
| **[** / **]** | slower / faster |
| **W**, or the **Waits** box | the "waiting caused by others" overlay: instead of the red blocking arrows, an arrow from each waiting robot to its blocker coloured by reason (the legend is beside the box), and a ring in that colour round a robot whose blocker is unknown; "no wait data in this recording" for a recording without it |
| the **Held road** box | the nodes and edges each robot holds, drawn under the robots, each robot in its own colour (the same for the whole recording); with a robot selected, the others are faded and its held road is drawn strong. Off at the start. A recording made without a watcher has none, so the box shows nothing for it; the road-use heat map (**Usage**) counts the same edges |
| **B**, or the **Blocking arrows** box | the red arrows from each waiting robot to the robot that blocks it. Off at the start. With the **Waits** box on, the coloured waits arrows are drawn instead and this box does nothing |
| **Z**, or the **Zones** box | the areas of the scenario as light translucent discs round their nodes, under the robots: keep-clear areas light blue, areas whose edges cost more light amber, an area with neither not drawn; the name of each area in small text when the font is available. Off at the start. A recording made before the areas were recorded shows none |
| the **Corridors** box | the corridors of the layout as light blue bands: how far a robot's body may go to the left and right of a lane; with a robot selected, only those of its type. Off at the start |
| **R** | the roads: with arrows, then thin lines, then off |
| the floor menu | only for a layout with more than one floor: one floor, or **All floors** side by side in a grid (shown at the start). The grid is a view of its own: node dots, the usage heat map (one colour scale for all floors), the layout check's findings and clicks on robots and nodes work on every floor; a jump to a node rings it and stays in the grid. Zoom is in the single floor view only |
| **click a robot** | its details appear in the side panel; click empty floor to deselect |
| the slider | scrub through the run |
| the speed menu | simulated seconds per real second (0.5× to 100×) |

At the end it stops; Play then starts again from the beginning.

The side panel (right) shows, for the selected robot and the moment on the
timeline: its id, status, speed, order, last node, the nodes ahead that it may
drive (released) and those not released yet (planned), the robots it waits for
and the robots that wait for it. It follows the robot as time moves.

With no robot and no node selected, the top of the side panel has three fleet
figures at the time shown (a selection replaces them): the longest current wait (the time since the robot that has waited
longest got its waiting status, for a robot, a zone or a lift; the recording
gives no start, so it is the first snapshot with that status), the average charge
of the robots that report one, and the robots below 25 % (the dispatcher's default
`charge_low`, fixed in the viewer), with those at 0 % in brackets.

Nodes are small dots on the floor; hovering one shows its id, position and station
(the stations come from the LIF file next to the recording, read only; the recording
is not changed). A click on a node selects it: its box at the top of the side panel
shows its position, station, the robots whose held road includes it and the robots
whose released route passes it. Each id in a robot's Released and Planned lists is a
link to its node. The box **node** in the controls takes an id (`N466`, or `466`)
and Enter centres the picture on that node; an unknown id shows "no such node". A
jump, from a link or the box, only pans: the zoom stays as it is (at the whole floor
there is nothing to pan, so the view stays), and it switches floor if the node is on
another one.

The status table at the right lists every status, `Charging` directly after
`Idle`, with a count; an idle robot that is charging is counted as `Charging`, not as
`Idle`. Its swatch is the robot's own look (grey with the orange border).
A robot that has broken down is `Broken`: red, with a white X on it.

The time line at the bottom is a stacked histogram of the robot statuses over
time (the colours of the table at the right, the first status at the top; `Charging` is
a grey with an orange tint, after `Idle`) and is also
the scrubber: click or drag on it to jump. Each status with a robot at that moment is at
least 1 pixel high, so a few robots show; the column keeps its height, and the
pixels of the minimum come from the largest band. An older recording shows its
charging robots (idle, with the `charging` flag) as `Charging`, in the table, the strip
and the picture. The wheel zooms, dragging moves the picture,
and the **Show all** button (beside the zoom factor) shows the whole floor again. A
click does not change the zoom.

The time is written as digits, `hh:mm:ss` (for example `00:31:05`): whole seconds, the
hour field grows beyond 99 hours. The clock in the picture is in its bottom right corner,
and the name `botsim` in the bottom left corner, both in the strip below the map: the map
keeps its size and place. Where the map's own marks reach into that strip at a corner,
the clock or the name is drawn on top of them. The same form is used for the "recording
ends at" line of a run that was stopped and for the from and to fields of the usage
window, which also take a typed time (`hh:mm:ss`, `mm:ss` or seconds). The digits are
drawn as seven-segment shapes, the same as in the videos made with `botsim-export` (see
its README), with the segments that are not lit faint. A time that is not a number shows
as `--:--:--`.

## Layout check

```sh
cargo run --release -p botsim-viewer -- --check scenarios/warehouse4/warehouse4.toml data/warehouse4.jsonl
```

With `--check <scenario.toml>` the [layout checker](../check/README.md) runs in
the background. Each finding is drawn as a ring (red error, orange warning, blue
info; click one for the text), with one box for each severity, and the pairs of
edges that overlap without a common node as lines.

## Road usage

The **Usage** box shows only a heat map of how long each road was reserved and
where robots waited, for a window of time ("from" and "to"). With
`<scenario>.groups.json` next to the scenario (the generated warehouse scenarios
have one) it also lists the use by group of roads. A run that freezes says most
about its first minutes, so use the window.

The same as text (busiest edges, waiting, groups of roads):

```sh
cargo run --release -p botsim-viewer --example usage_report -- data/warehouse4.jsonl --to 600
```

## Drawing

Where robot types follow different curves on an edge, all the curves are drawn
dimmed; with a robot selected, the curve of its type is drawn strong.

The clock in the picture is drawn as digits at the bottom right and needs no font. The
name `botsim` is at the bottom left and needs a font on the system; without one it is
left out.

On Linux the window uses Wayland or X11, whichever the session has.
