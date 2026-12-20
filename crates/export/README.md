# botsim-export

Draws a botsim recording as numbered PNG frames, for making a video. No window
and no GPU: the frames are drawn with [tiny-skia](https://crates.io/crates/tiny-skia).
The same recording and the same options give the same frames (on one machine).

## Make a video

Three steps; the recording first, then the frames, then the movie. Run the
commands from the root of the repository (the directory with the workspace
`Cargo.toml`, `scenarios/` and `data/`).

```sh
cd /path/to/botsim
mkdir -p data    # not in git: a new checkout does not have it

# 1. run a scenario and record it (and draw the static geometry: walls, racks, ...)
cargo run --release -p botsim -- --record data/warehouse.jsonl \
    --geometry scenarios/warehouse/warehouse.geometry.json scenarios/warehouse/warehouse.toml

# 2. draw the frames: 900 simulated seconds at speed 10 = 2700 frames, about 80 s
cargo run --release -p botsim-export -- data/warehouse.jsonl data/warehouse_frames --speed 10

# 3. make the movie (H.264, plays on YouTube; -framerate must be the --fps of step 2)
ffmpeg -framerate 30 -i data/warehouse_frames/frame_%06d.png \
  -c:v libx264 -preset slow -crf 18 \
  -vf "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p" -colorspace bt709 \
  -movflags +faststart data/warehouse.mp4
```

The ffmpeg options: `-crf 18 -preset slow` is high quality (the thin lines and the
text in the frames stay sharp; YouTube encodes it again anyway), the `bt709`
options tell players which colour standard the video uses (HD video is assumed to
be bt709), `format=yuv420p` is what YouTube needs, and `-movflags +faststart` lets
the video start playing before it is fully downloaded. Plain
`ffmpeg -framerate 30 -i …/frame_%06d.png -pix_fmt yuv420p out.mp4` also works, at
a lower quality.

`data/` is not in git. To look at the run in a window instead, see
[the viewer](../viewer/README.md). The movie is 1920×1080 at 30 frames per second, as YouTube
recommends. Use `scenarios/warehouse/warehouse_rush.toml` instead of `warehouse.toml` for a
run that ends in a deadlock.

## `botsim-export`

```
botsim-export <recording.jsonl> <out-dir> [--map <mapId>] [--size WxH]
              [--fps N] [--speed X] [--from <s>] [--to <s>] [--no-clock] [--waits]
```

| Option | Default | |
|---|---|---|
| `--map <mapId>` | the first map | the floor to draw; one image shows one floor |
| `--size WxH` | `1920x1080` | image size; both numbers must be even (ffmpeg `yuv420p` needs it) |
| `--fps N` | `30` | video frames per second |
| `--speed X` | `1` | simulated seconds per video second; `10` is ten times faster than the run |
| `--from <s>`, `--to <s>` | first / last snapshot | the part of the run to draw, in simulated seconds |
| `--no-clock` | clock on | leave out the clock (the words `240.0 s`, or the digits of `digital_clock`) |
| `--waits` | off |the "waiting caused by others" overlay: instead of the red blocking arrows, an arrow from each waiting robot to its blocker coloured by reason (release orange, zone blue, lift purple, door brown, safety stop black), and a ring in that colour round a robot whose blocker is unknown. A recording made before the wait was recorded shows neither. No legend in the frames |

- Frame number k shows the simulated time `from + k × speed / fps`. Robot
  positions are interpolated between the snapshots of the recording, so the
  movement is smooth at any speed. A robot that starts a step turning on the
  spot stays on its node for the time the turn takes at 0.6 rad/s (an assumed
  rate; the recording has no turning speed), turning its heading, and then drives on.
- The frames are `frame_000001.png`, `frame_000002.png`, … (six digits) in
  `<out-dir>`, which is created if needed. Files with the same names are
  replaced; nothing else in the directory is touched.
- The view is fitted once to the floor and stays the same in all frames.
- Errors go to stderr with exit code 1; a wrong command line gives exit code 2.

### The movie file: what the frames show

Beside the recording, a file `<name>.movie.toml` for `<name>.jsonl` (the name with
`.jsonl` replaced) sets what the frames show. Its keys:

```toml
held_road = true      # draw the held road under the robots (default false)
digital_clock = true  # the clock as digits hh:mm:ss, e.g. 00:31:05 (default false: words)
wait_arrows = false   # no red arrows from a waiting robot to its blocker (default true)
zones = true          # the areas of the scenario as light discs (default false)
depth = true          # soft shadows and bevelled edges (default false)
name = false          # no name "botsim" in the frames (default true)
roads = "lines"       # plain lines and small dots; "off": no roads (default "arrows")
```

For a plain picture of the hall: `depth = true`, `name = false`, `roads = "lines"` and
`wait_arrows = false` in the movie file, `--no-clock` on the command line, and a `--size`
in the shape of the floor (the view keeps a margin of 5% on each side; a floor of
150 m × 95 m fills `1696x1080`).

- `depth = true` keeps the view straight from above and only suggests height: walls,
  racks, shelves and robots cast a soft low shadow to the lower right, and their edges
  are bevelled (lit upper left, darker lower right), with rounded corners on boxes. Stations
  and other shapes lie flat. The effect is some pixels wide, so a larger `--size` shows
  it better.

- `zones = true` draws each area of the scenario (from the layout line of the
  recording) on this floor as a light translucent disc round each of its nodes, under
  the robots. A kept-clear area is light blue; an area whose edges cost more (factor
  above 1) is light amber; a kept-clear area with a factor is blue. An area with neither
  is not drawn. The name of the area is written in small text over the middle of its
  nodes when the font is available. A recording without `areas` shows no zones, even
  with the key on.

- No file, or no key: the frames as without it. The recording needs reservations for
  the held road: a recording made without a watcher has none, and shows none.
- `wait_arrows = false` leaves out the red arrows of the frames (the arrow from each
  waiting robot to the robot that blocks it, see below). Without the key they are drawn,
  as before, so frames without the key are unchanged. With `--waits` the coloured arrows
  and rings of the waits are drawn as they are, whatever this key says: `--waits` puts
  them in place of the red arrows, so with both set the key changes nothing.
- A file that cannot be read, is not TOML, has a key other than `held_road`,
  `digital_clock`, `wait_arrows`, `zones`, `depth`, `name` and `roads`, or has a wrong
  value (`roads` takes one of its three words, the others `true` or `false`) stops the
  export with exit code 1 and a message that names the file. Nothing is drawn. The
  message for a wrong key lists the keys; for a wrong value it says which key it is, what
  it must be and what it was.
- `digital_clock = true` puts the clock of the frames in seven-segment digits
  (`hh:mm:ss`, whole seconds, the hour field grows beyond 99 hours) in the bottom right
  corner, and the name `botsim` in the bottom left corner. Both are in the bottom strip
  that the plain fit leaves below the map (5 % of the height), so the map keeps its size
  and place. The digits are about 3.5 % of the height high; the plates have a padding of
  0.3 % and the corners a margin of 0.4 %, so a plate starts no more than 4.5 % from the
  bottom. Where the layout's own marks reach into that strip at that corner, the clock is
  drawn on top of them. `--no-clock` removes the clock; then the frame is as without the
  key, with the name at the bottom right. A name that would overlap the clock (a very
  small picture) is left out of the frame. The digits are drawn as shapes, so they need
  no font: lit segments in the text colour, the segments that are not lit faint
  (`CLOCK_UNLIT` in `src/clock.rs`).
- It is not a command line option, and the viewer does not read it.

What a frame shows: static geometry (walls, racks, shelves, stations), the track
graph (one-way edges have an arrowhead; a curved edge is drawn as its curve, and if
robot types follow different curves on an edge, all of them are drawn dimmed), the
held road if the movie file asks for it (each robot's held nodes and edges in its own
colour, under the robots), obstacles (brown discs with a dark rim), people (pink discs),
the robots (body and heading, coloured by status; a charging
robot, status `Charging`, has the grey of an idle one and a steady yellow-orange
border, a little thicker, with no blinking), red rings
around robots in a deadlock, magenta rings around robots that overlap (in a big hall
the roads, nodes and arrowheads are drawn at least 2, 6 and 7 pixels big, so they stay
visible), a red arrow from each waiting robot to the robot that blocks it (unless
`wait_arrows = false`, see the movie file), the clock
(top left: the words, such as `240.0 s`; with `digital_clock` the digits at the bottom
right instead), and the name `botsim` (at the bottom right, ending a few metres inside the
right wall of the building; with `digital_clock` at the bottom left instead). The colours are in `src/palette.rs`; the colour of a robot's
held road is set in `src/render.rs`.

The text needs a font; it is looked up on the system (monospace fonts first).
Without one the export stops with a message.

## The warehouse example

`scenarios/warehouse/warehouse.lif.json` and `warehouse.geometry.json` beside it (48 aisle
nodes in a one-way grid, 8 bays, 35 rack and shelf blocks) are generated by an
example program (also run from the repository root); change the size of the
warehouse with the constants at the top of the file:

```sh
cargo run -p botsim-export --example gen_warehouse
```

"Warehouse 2" (work in progress) is a bigger hall: 150 m × 90 m, a rounded ring road,
a rack grid, a labyrinth, a roundabout, bays and a lane along a wall. Its generator
writes `scenarios/warehouse2/warehouse2.lif.json` and `warehouse2.geometry.json` beside it, and
a preview picture of the layout (no robots) to `data/warehouse2_layout.png`:

```sh
cargo run --release -p botsim-export --example gen_warehouse2
```

## As a library

`Renderer::new(&layout, map, width, height)` draws the floor once;
`renderer.frame(&snapshot)` adds the robots; `sample(&snapshots, t)` gives the
interpolated world at a time; `export_frames(&recording, dir, &options)` does the
whole export. The recording types and the reader are in `botsim-record`.
