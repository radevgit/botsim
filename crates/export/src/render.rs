//! Drawing one frame: geometry, track graph and robots of one floor.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

use base64::Engine;
use base64::engine::general_purpose::STANDARD;
use botsim_record::{
    AreaNodeRecord, AreaPolygonRecord, AreaRecord, DEFAULT_LABEL_SIZE, EdgePath, EdgeRecord,
    GeometryKind, LayoutLine, ObstacleRecord, Outline, PeopleLine, PersonRecord, ReservationRecord,
    RobotRecord, ShapeRecord, SnapshotLine, StaticShape, StatusRecord, people_at,
};
use tiny_skia::{
    FillRule, FilterQuality, LineCap, LineJoin, Paint, Path, PathBuilder, Pixmap, PixmapPaint,
    Stroke, Transform,
};

use crate::clock::{Clock, Digital, NoFont, Plate, digital_in_image, overlaps};
use crate::depth::{self, Shadows};
use crate::fleet::Figures;
use crate::palette::{self, Rgb};
use crate::view::{View, ViewError};

/// Width of a wall line, metres.
const WALL_WIDTH: f64 = 0.2;
/// Width of the outline of a polygon, metres.
const OUTLINE_WIDTH: f64 = 0.06;
/// Width of a track edge, metres.
const EDGE_WIDTH: f64 = 0.08;
/// Diameter of a node, metres; the white centre is half of it.
const NODE_DIAMETER: f64 = 0.25;
/// Arrowhead of a one-way edge, metres.
const ARROW_LENGTH: f64 = 0.35;
const ARROW_WIDTH: f64 = 0.25;
/// Outline of a robot, metres.
const ROBOT_OUTLINE: f64 = 0.04;
/// Lines are never thinner than this many pixels.
const MIN_LINE_PX: f32 = 1.0;
/// Roads, nodes and arrowheads are never smaller than this (pixels), so that they
/// stay visible when a big hall is drawn small. (In a small layout they are bigger
/// than this anyway.)
const MIN_ROAD_PX: f32 = 2.0;
const MIN_NODE_RADIUS_PX: f32 = 3.0;
const MIN_ARROW_LENGTH_PX: f64 = 7.0;
/// Width of a blocking arrow, metres.
const BLOCKING_WIDTH: f64 = 0.08;
/// Width of the ring around a robot in a deadlock or an overlap, metres.
const RING_WIDTH: f64 = 0.12;
/// Space between a robot's body and the inside of its deadlock ring, metres.
const DEADLOCK_RING_GAP: f64 = 0.15;
/// The overlap ring lies outside the deadlock ring, so a robot that is in both
/// shows both: the same gap, the ring width and a little more.
const OVERLAP_RING_GAP: f64 = DEADLOCK_RING_GAP + RING_WIDTH + 0.05;
/// The ring of a wait with an unknown blocker lies outside both, so all three show.
const WAIT_RING_GAP: f64 = OVERLAP_RING_GAP + RING_WIDTH + 0.05;
/// Width of a held edge, metres: of every robot's, and of the selected robot's.
const HELD_WIDTH: f64 = 0.05;
const HELD_SELECTED_WIDTH: f64 = 0.14;
/// Radius of a held node, as a factor of a node's radius: the same two cases.
const HELD_NODE: f64 = 0.7;
const HELD_SELECTED_NODE: f64 = 1.2;

/// How the roads of the track graph are drawn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Roads {
    /// Lines with arrowheads (one-way edges and curves) and node circles.
    #[default]
    Arrows,
    /// Thin plain lines (one pixel) and small dots, no arrowheads: the direction is not shown.
    Lines,
    /// No roads: the geometry and the robots only.
    Off,
}

/// Draws the frames of one floor of a recording. The geometry and the track
/// graph never change, so they are drawn once; every frame starts from that
/// picture and adds the robots.
pub struct Renderer {
    layout: LayoutLine,
    view: View,
    map: usize,
    base: Pixmap,
    /// The floor with thin plain lines for roads, and the floor without roads: each drawn
    /// when first asked for (see [`Renderer::set_roads`]).
    lines: Option<Pixmap>,
    plain: Option<Pixmap>,
    /// How the roads are drawn in the base picture (see [`Renderer::set_roads`]).
    roads: Roads,
    /// Draw soft shadows and bevelled edges (see [`Renderer::set_depth`]).
    depth: bool,
    /// The font of the text in the frames (the clock, the name); `None` while no
    /// text is wanted.
    clock: Option<Clock>,
    /// The font of the labels of the geometry; `None` if no shape on this floor has a label,
    /// or the system has no usable font (the labels are then left out).
    label_font: Option<Clock>,
    show_clock: bool,
    /// The clock as seven-segment digits (`hh:mm:ss`) instead of the words; no font
    /// needed (see [`Renderer::with_digital_clock`]).
    digital_clock: bool,
    show_brand: bool,
    /// Draw the waits instead of the blocking arrows (see [`Renderer::set_waits`]).
    show_waits: bool,
    /// Draw the held road (see [`Renderer::set_held`]).
    show_held: bool,
    /// Draw the red blocking arrows (see [`Renderer::set_blocking`]). On at first.
    show_blocking: bool,
    /// Draw the areas of the scenario as light discs (see [`Renderer::set_zones`]). Off at
    /// first.
    show_zones: bool,
    /// Draw the corridors of the edges (see [`Renderer::set_corridors`]). Off at first.
    show_corridors: bool,
    /// The obstacles of the recording (see [`Renderer::set_obstacles`]).
    obstacles: Vec<ObstacleRecord>,
    /// The people of the recording (see [`Renderer::set_people`]).
    people: Arc<Vec<PeopleLine>>,
    /// The radius of a zone's disc round a node, metres (see [`zone_radius`]).
    zone_radius_m: f64,
    ///Where the right edge of the name `botsim` is (pixels from the left): a few
    /// metres inside the right wall of the building.
    brand_right: f32,
    /// Where the left edge of the clock is (pixels from the left): a few metres
    /// inside the left wall of the building.
    clock_left: f32,
}

/// How far inside the right wall of the building the name ends, and inside the left
/// wall the clock begins (metres), at most 5% of the width of the image.
const BRAND_INSET_M: f64 = 3.0;

impl Renderer {
    /// A renderer for floor `map` (an index into the layout's maps), with the
    /// view fitted once to that floor.
    pub fn new(
        layout: &LayoutLine,
        map: usize,
        width: u32,
        height: u32,
    ) -> Result<Renderer, ViewError> {
        let view = View::fit(layout, map, width, height)?;
        Renderer::with_view(layout, map, view)
    }

    /// A renderer for floor `map` with a given view (the image has the size of the
    /// view): for a picture that is zoomed in on a part of the floor.
    pub fn with_view(layout: &LayoutLine, map: usize, view: View) -> Result<Renderer, ViewError> {
        if map >= layout.maps.len() {
            return Err(ViewError::NoSuchMap(map));
        }
        let (width, height) = (view.width, view.height);
        // the labels need a font, which is looked for only if some shape has a label
        let label_font = has_labels(layout, map).then(|| Clock::new().ok()).flatten();
        let base = floor(
            layout,
            &view,
            map,
            Roads::Arrows,
            false,
            label_font.as_ref(),
        )
        .ok_or(ViewError::NoPixels)?;
        // the name ends a few metres inside the right wall of the building (and never
        // outside the image)
        let right_wall = View::content_bounds(layout, map).map_or(width as f64, |b| {
            let inset = (BRAND_INSET_M * view.scale).min(0.05 * width as f64);
            view.to_px(b.2, 0.0).0 as f64 - inset
        });
        // (zoomed in, the walls can be out of the image: the text stays in it)
        let brand_right = right_wall
            .min(width as f64 - 0.03 * height as f64)
            .max(width as f64 / 2.0) as f32;
        // the clock begins a few metres inside the left wall
        let clock_left = View::content_bounds(layout, map)
            .map_or(0.0, |b| {
                let inset = (BRAND_INSET_M * view.scale).min(0.05 * width as f64);
                view.to_px(b.0, 0.0).0 as f64 + inset
            })
            .clamp(0.0, width as f64 / 2.0) as f32;
        Ok(Renderer {
            layout: layout.clone(),
            view,
            map,
            base,
            lines: None,
            plain: None,
            roads: Roads::Arrows,
            depth: false,
            clock: None,
            label_font,
            show_clock: false,
            digital_clock: false,
            show_brand: false,
            show_waits: false,
            show_held: false,
            show_blocking: true,
            show_zones: false,
            show_corridors: false,
            obstacles: Vec::new(),
            people: Arc::default(),
            zone_radius_m: zone_radius(layout),
            brand_right,
            clock_left,
        })
    }

    /// The plate of the clock `(x, y, width, height)` in pixels for a time, if the
    /// clock is on (see [`Renderer::with_clock`] and [`Renderer::with_digital_clock`]).
    /// The digital clock is in the bottom right corner, the words in the top left.
    pub fn clock_area(&self, seconds: f64) -> Option<Plate> {
        if !self.show_clock {
            return None;
        }
        if self.digital_clock {
            return Some(self.digital_places(seconds).1);
        }
        let text = self.clock.as_ref()?;
        Some(text.area(self.clock_left, self.view.height, seconds))
    }

    /// The plate of the name `botsim` `(x, y, width, height)` in pixels, if the name
    /// is on (see [`Renderer::with_brand`]). With the digital clock the name is in the bottom
    /// left corner, and it is left out where it would overlap the clock: only in a picture
    /// too small for both (at a time of the same text width as `00:00:00`; see
    /// [`Renderer::name_area`] for a time).
    pub fn brand_area(&self) -> Option<Plate> {
        if self.digital_clock {
            return self.name_area(0.0);
        }
        let text = self.clock.as_ref().filter(|_| self.show_brand)?;
        Some(text.brand_area(self.brand_right, self.view.height))
    }

    /// The plate of the name `botsim` for a frame at a time, with the digital clock on (see
    /// [`Renderer::brand_area`]); `None` where the name is not drawn in that frame.
    pub fn name_area(&self, seconds: f64) -> Option<Plate> {
        if !self.digital_clock {
            return self.brand_area();
        }
        self.digital_places(seconds).2
    }

    /// The plate of the figures (jobs done, median charge) for a frame at a time: in the bottom
    /// strip, left of the clock. Only with the digital clock on; `None` where the figures are not
    /// drawn in that frame (no room between the name and the clock, or no clock).
    pub fn figures_area(&self, seconds: f64, figures: &Figures) -> Option<Plate> {
        if !(self.show_clock && self.digital_clock) {
            return None;
        }
        let (_, clock, name) = self.digital_places(seconds);
        self.clock
            .as_ref()?
            .figures_plate(figures, self.view.height, clock, name)
    }

    /// With the digital clock on: the clock (its text, its corner and its plate) at the
    /// bottom right, and the name's plate at the bottom left, its left edge at the margin,
    /// if the name is drawn (it needs the font, and it is left out where it would overlap
    /// the clock).
    fn digital_places(&self, seconds: f64) -> (Digital, Plate, Option<Plate>) {
        // the time of day, where the recording says when it started
        let (digital, (x, y)) = digital_in_image(
            self.layout.clock_seconds(seconds),
            self.view.width,
            self.view.height,
        );
        let (w, h) = digital.plate_size();
        let clock = (x, y, w, h);
        let name = match &self.clock {
            Some(text) if self.show_brand => {
                let plate = text.brand_area_left(self.view.height);
                (!overlaps(plate, clock)).then_some(plate)
            }
            _ => None,
        };
        (digital, clock, name)
    }

    /// Put the simulated time in a corner of every [`Renderer::frame`] (not of
    /// [`Renderer::empty_frame`]).
    /// Fails if the system has no usable font for the label.
    pub fn with_clock(mut self, on: bool) -> Result<Renderer, NoFont> {
        self.show_clock = on;
        self.digital_clock = false;
        self.load_font()?;
        Ok(self)
    }

    /// Put the simulated time as seven-segment digits (`hh:mm:ss`, drawn as shapes, so no
    /// font is needed) in the same corner and plate as [`Renderer::with_clock`] puts the
    /// words. Replaces the words clock where both are asked for.
    pub fn with_digital_clock(mut self, on: bool) -> Renderer {
        self.show_clock = on;
        self.digital_clock = on;
        self
    }

    /// Put the name `botsim` at the bottom of every [`Renderer::frame`] (not of
    /// [`Renderer::empty_frame`]), a few metres inside the right wall of the
    /// building. Fails if the system has no usable font.
    pub fn with_brand(mut self, on: bool) -> Result<Renderer, NoFont> {
        self.show_brand = on;
        self.load_font()?;
        Ok(self)
    }

    /// The "waiting caused by others" overlay: when on, every [`Renderer::frame`] shows,
    /// **instead of** the red arrows of `blocking`, an arrow from each waiting robot to
    /// its blocker in the colour of the reason, and a ring in that colour round a
    /// waiting robot whose blocker is unknown. Off at first.
    pub fn set_waits(&mut self, on: bool) {
        self.show_waits = on;
    }

    /// The held road overlay: when on, every [`Renderer::frame`] shows, under the
    /// robots, the nodes and edges each robot holds (the snapshot's reservations), in
    /// the colour of that robot; with a robot selected, the others are faded and its
    /// held road is drawn strong. Off at first. A recording has reservations only if
    /// it was watched.
    pub fn set_held(&mut self, on: bool) {
        self.show_held = on;
    }

    /// The red blocking arrows: when on (the default), every [`Renderer::frame`] shows an
    /// arrow from each waiting robot to the robot that blocks it (the snapshot's blocking
    /// pairs). Off, no such arrow is drawn. Not used with the waits overlay (see
    /// [`Renderer::set_waits`]), which replaces these arrows and draws its own.
    pub fn set_blocking(&mut self, on: bool) {
        self.show_blocking = on;
    }

    /// The areas of the scenario (Z1): when on, every [`Renderer::frame`] shows each area of
    /// the layout on this floor as a light translucent disc round each of its nodes, under the
    /// robots. A kept-clear area has one tint, an area whose edges cost more (factor above 1)
    /// another, and an area with neither is not drawn. Its name is written in small text
    /// over the middle of its nodes if the font is loaded (see [`Renderer::with_clock`]). Off
    /// at first. A recording made before the areas were recorded has none to show.
    pub fn set_zones(&mut self, on: bool) {
        self.show_zones = on;
    }

    /// The corridors of the layout: when on, every [`Renderer::frame`] shows the band each
    /// edge of this floor gives a robot to deviate in, under the robots. With a robot
    /// selected, only the corridors of its type. Off at first. A recording made before the
    /// corridors were recorded, or of a layout without any, has none to show.
    pub fn set_corridors(&mut self, on: bool) {
        self.show_corridors = on;
    }

    /// The obstacles of the recording: every [`Renderer::frame`] shows those of this floor
    /// that were there at the snapshot's time, under the robots. None at first.
    pub fn set_obstacles(&mut self, obstacles: &[ObstacleRecord]) {
        self.obstacles = obstacles.to_vec();
    }

    /// The people of the recording: every [`Renderer::frame`] shows those of this floor
    /// where they were at the snapshot's time, over the robots. None at first.
    pub fn set_people(&mut self, people: Arc<Vec<PeopleLine>>) {
        self.people = people;
    }

    /// How the roads (the nodes and edges of the track graph) are drawn, see [`Roads`]:
    /// with arrows at first. A dense graph hides the floor under arrowheads; `Lines` or
    /// `Off` keep it readable. The picture for a style is drawn the first time it is asked
    /// for (quick: the geometry is drawn again, and the graph only for `Lines`).
    pub fn set_roads(&mut self, roads: Roads) {
        self.roads = roads;
        let slot = match roads {
            Roads::Arrows => return,
            Roads::Lines => &self.lines,
            Roads::Off => &self.plain,
        };
        if slot.is_some() {
            return;
        }
        let Some(pixmap) = self.floor(roads) else {
            // (no memory for another picture: the roads stay as they were drawn first)
            self.roads = Roads::Arrows;
            return;
        };
        if roads == Roads::Lines {
            self.lines = Some(pixmap);
        } else {
            self.plain = Some(pixmap);
        }
    }

    /// The depth look: when on, the view stays straight from above, walls, racks, shelves
    /// and robots cast a soft low shadow to the lower right, and their edges are bevelled
    /// (lit upper left, darker lower right). Off at first. Walls, racks and shelves are
    /// drawn once, so a frame costs only the robots' shadows and edges more.
    pub fn set_depth(&mut self, on: bool) {
        if self.depth == on {
            return;
        }
        self.depth = on;
        let Some(base) = self.floor(Roads::Arrows) else {
            // (no memory for another picture: the floor stays as it was)
            self.depth = !on;
            return;
        };
        self.base = base;
        self.lines = None;
        self.plain = None;
        self.set_roads(self.roads);
    }

    /// A new picture of the floor without robots, with the roads drawn as `roads` says.
    fn floor(&self, roads: Roads) -> Option<Pixmap> {
        floor(
            &self.layout,
            &self.view,
            self.map,
            roads,
            self.depth,
            self.label_font.as_ref(),
        )
    }

    /// The picture every frame starts from: the floor with the roads as chosen.
    fn ground(&self) -> &Pixmap {
        let chosen = match self.roads {
            Roads::Arrows => None,
            Roads::Lines => self.lines.as_ref(),
            Roads::Off => self.plain.as_ref(),
        };
        chosen.unwrap_or(&self.base)
    }

    /// The font is looked for once, and only if some text is wanted.
    fn load_font(&mut self) -> Result<(), NoFont> {
        // (the digital clock needs no font, the figures beside it do)
        if !(self.show_clock || self.show_brand) {
            self.clock = None;
        } else if self.clock.is_none() {
            self.clock = Some(Clock::new()?);
        }
        Ok(())
    }

    pub fn view(&self) -> &View {
        &self.view
    }

    pub fn layout(&self) -> &LayoutLine {
        &self.layout
    }

    /// The picture of a snapshot: the floor and the robots that are on it, then
    /// the rings of deadlocks and overlaps and the blocking arrows above them.
    pub fn frame(&self, snapshot: &SnapshotLine) -> Pixmap {
        self.frame_selected(snapshot, None)
    }

    /// Like [`Renderer::frame`], with a robot selected (by its id): on edges where
    /// the robot types follow different curves, the curve of the selected robot's
    /// type is drawn strong over the dimmed ones. A robot whose type is not in the
    /// layout line, or an id that is no robot, selects nothing.
    pub fn frame_selected(&self, snapshot: &SnapshotLine, selected: Option<&str>) -> Pixmap {
        self.paint(snapshot, selected, None)
    }

    /// Like [`Renderer::frame`], with the figures (jobs done, median charge) in the bottom strip
    /// left of the clock when the digital clock is on (see [`Renderer::figures_area`]).
    pub fn frame_with_figures(&self, snapshot: &SnapshotLine, figures: &Figures) -> Pixmap {
        self.paint(snapshot, None, Some(figures))
    }

    fn paint(
        &self,
        snapshot: &SnapshotLine,
        selected: Option<&str>,
        figures: Option<&Figures>,
    ) -> Pixmap {
        let mut pixmap = self.ground().clone();
        if self.show_zones {
            let size = (self.view.height as f32 / 60.0).clamp(9.0, 16.0);
            draw_zones(
                &mut pixmap,
                &self.layout,
                &self.view,
                self.map,
                self.zone_radius_m,
                self.clock.as_ref(),
                size,
            );
        }
        let robot_type = selected.and_then(|id| {
            self.layout
                .robots
                .iter()
                .find(|r| r.id == id)
                .map(|r| r.robot_type.as_str())
        });
        if self.show_corridors {
            draw_corridors(&mut pixmap, &self.layout, &self.view, self.map, robot_type);
        }
        if let Some(robot_type) = robot_type {
            draw_selected_curves(&mut pixmap, &self.layout, &self.view, self.map, robot_type);
        }
        if self.show_held {
            let selected_robot =
                selected.and_then(|id| snapshot.robots.iter().position(|r| r.id == id));
            draw_held(
                &mut pixmap,
                &self.layout,
                &self.view,
                self.map,
                &snapshot.reservations,
                selected_robot,
            );
        }
        // a robot in a lift cabin is not on any floor (its pose is where it got in)
        let on_floor =
            |robot: &RobotRecord| robot.map == self.map && robot.status != StatusRecord::RidingLift;
        for o in &self.obstacles {
            if o.map == self.map && o.is_there_at(snapshot.time) {
                draw_obstacle(&mut pixmap, &self.view, o);
            }
        }
        // (all shadows first, so that none falls on a neighbour's body)
        if self.depth {
            for robot in snapshot.robots.iter().filter(|r| on_floor(r)) {
                draw_robot_shadow(&mut pixmap, &self.view, robot);
            }
        }
        for robot in snapshot.robots.iter().filter(|r| on_floor(r)) {
            draw_robot(&mut pixmap, &self.view, robot, self.depth);
        }
        // over the robots: nobody sees anybody yet, and a person may walk through one
        for p in people_at(&self.people, snapshot.time) {
            if p.map == self.map {
                draw_person(&mut pixmap, &self.view, &p);
            }
        }
        // the lists of the snapshot refer to robots by position; one that is not
        // on this floor (or does not exist) is left out
        let robot_on_floor = |i: usize| snapshot.robots.get(i).filter(|r| on_floor(r));
        for &i in snapshot.deadlocks.iter().flatten() {
            if let Some(r) = robot_on_floor(i) {
                draw_ring(
                    &mut pixmap,
                    &self.view,
                    r,
                    DEADLOCK_RING_GAP,
                    palette::DEADLOCK,
                );
            }
        }
        for &i in snapshot.overlapping.iter().flatten() {
            if let Some(r) = robot_on_floor(i) {
                draw_ring(
                    &mut pixmap,
                    &self.view,
                    r,
                    OVERLAP_RING_GAP,
                    palette::OVERLAP,
                );
            }
        }
        if self.show_waits {
            for waiter in snapshot.robots.iter().filter(|r| on_floor(r)) {
                let Some(wait) = waiter.waiting else {
                    continue;
                };
                let colour = palette::wait(wait.reason);
                match wait.waiting_for {
                    None => draw_ring(&mut pixmap, &self.view, waiter, WAIT_RING_GAP, colour),
                    // (a blocker on another floor, or that does not exist: nothing)
                    Some(i) => {
                        if let Some(b) = robot_on_floor(i) {
                            draw_blocking(&mut pixmap, &self.view, waiter, b, colour);
                        }
                    }
                }
            }
        } else if self.show_blocking {
            for &[waiter, blocker] in &snapshot.blocking {
                if let (Some(w), Some(b)) = (robot_on_floor(waiter), robot_on_floor(blocker)) {
                    draw_blocking(&mut pixmap, &self.view, w, b, palette::BLOCKING);
                }
            }
        }
        if self.show_clock && self.digital_clock {
            // the digital clock (no font needed) at the bottom right, the name at the top left
            let (digital, clock, name) = self.digital_places(snapshot.time);
            digital.draw(&mut pixmap, (clock.0, clock.1));
            if let (Some(text), Some(plate)) = (&self.clock, name) {
                text.draw_brand_at(&mut pixmap, (plate.0, plate.1));
            }
            if let (Some(text), Some(figures)) = (&self.clock, figures)
                && let Some(plate) = text.figures_plate(figures, self.view.height, clock, name)
            {
                text.draw_figures(&mut pixmap, figures, plate);
            }
        } else if let Some(text) = &self.clock {
            if self.show_clock {
                text.draw(&mut pixmap, self.clock_left, snapshot.time);
            }
            if self.show_brand {
                text.draw_brand(&mut pixmap, self.brand_right);
            }
        }
        pixmap
    }

    /// The floor without robots.
    pub fn empty_frame(&self) -> Pixmap {
        self.ground().clone()
    }
}

fn color(c: Rgb) -> tiny_skia::Color {
    tiny_skia::Color::from_rgba8(c[0], c[1], c[2], 255)
}

fn paint(c: Rgb) -> Paint<'static> {
    let mut p = Paint::default();
    p.set_color(color(c));
    p.anti_alias = true;
    p
}

fn stroke(width_px: f32) -> Stroke {
    Stroke {
        width: width_px.max(MIN_LINE_PX),
        line_cap: LineCap::Round,
        line_join: LineJoin::Round,
        ..Stroke::default()
    }
}

fn fill(pixmap: &mut Pixmap, path: &Path, c: Rgb) {
    pixmap.fill_path(
        path,
        &paint(c),
        FillRule::Winding,
        Transform::identity(),
        None,
    );
}

fn line(pixmap: &mut Pixmap, path: &Path, c: Rgb, width_px: f32) {
    pixmap.stroke_path(
        path,
        &paint(c),
        &stroke(width_px),
        Transform::identity(),
        None,
    );
}

/// An open or closed path through world points.
fn polyline(view: &View, points: &[(f64, f64)], closed: bool) -> Option<Path> {
    let mut pb = PathBuilder::new();
    for (i, &(x, y)) in points.iter().enumerate() {
        let (px, py) = view.to_px(x, y);
        if i == 0 {
            pb.move_to(px, py);
        } else {
            pb.line_to(px, py);
        }
    }
    if closed {
        pb.close();
    }
    pb.finish()
}

/// A new picture of floor `map` without robots: the geometry, the roads and the labels.
/// `None` if there is no memory for it.
fn floor(
    layout: &LayoutLine,
    view: &View,
    map: usize,
    roads: Roads,
    deep: bool,
    font: Option<&Clock>,
) -> Option<Pixmap> {
    let mut pixmap = Pixmap::new(view.width, view.height)?;
    pixmap.fill(color(palette::BACKGROUND));
    draw_images(&mut pixmap, layout, view, map);
    if deep {
        draw_deep_geometry(&mut pixmap, layout, view, map);
    } else {
        draw_geometry(&mut pixmap, layout, view, map);
    }
    if roads != Roads::Off {
        draw_graph(&mut pixmap, layout, view, map, roads == Roads::Lines);
    }
    if let Some(font) = font {
        draw_labels(&mut pixmap, layout, view, map, font);
    }
    Some(pixmap)
}

/// How many decoded pictures are kept (see [`decoded`]).
const PICTURES_KEPT: usize = 8;

thread_local! {
    /// The pictures decoded last, each with the text it was decoded from.
    static PICTURES: RefCell<Vec<(String, Rc<Pixmap>)>> = const { RefCell::new(Vec::new()) };
}

/// The picture in `text` (a PNG, base64). It is decoded once and kept: the viewer makes a
/// new renderer at every step of a zoom, and decoding a large plan takes much longer than
/// drawing the rest of the floor. `None` if it cannot be decoded.
fn decoded(text: &str) -> Option<Rc<Pixmap>> {
    PICTURES.with_borrow_mut(|kept| {
        if let Some((_, picture)) = kept.iter().find(|(from, _)| from.as_str() == text) {
            return Some(picture.clone());
        }
        let bytes = STANDARD.decode(text).ok()?;
        let picture = Rc::new(Pixmap::decode_png(&bytes).ok()?);
        if kept.len() >= PICTURES_KEPT {
            kept.remove(0);
        }
        kept.push((text.to_owned(), picture.clone()));
        Some(picture)
    })
}

/// The pictures on the floor (shapes of kind `image`), under everything else: each
/// stretched over the box of its vertices. One that cannot be decoded is left out.
fn draw_images(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize) {
    for shape in layout.geometry.iter().filter(|s| s.map == map) {
        let Some(picture) = shape.image.as_deref().and_then(decoded) else {
            continue;
        };
        let start = (f64::INFINITY, f64::NEG_INFINITY);
        let end = (f64::NEG_INFINITY, f64::INFINITY);
        // the top left and the bottom right corner (y is up in the world)
        let (top_left, bottom_right) = shape.vertices.iter().fold((start, end), |(a, b), v| {
            ((a.0.min(v.x), a.1.max(v.y)), (b.0.max(v.x), b.1.min(v.y)))
        });
        let (x0, y0) = view.to_px(top_left.0, top_left.1);
        let (x1, y1) = view.to_px(bottom_right.0, bottom_right.1);
        let transform = Transform::from_row(
            (x1 - x0) / picture.width() as f32,
            0.0,
            0.0,
            (y1 - y0) / picture.height() as f32,
            x0,
            y0,
        );
        let paint = PixmapPaint {
            quality: FilterQuality::Bilinear,
            ..PixmapPaint::default()
        };
        pixmap.draw_pixmap(0, 0, (*picture).as_ref(), &paint, transform, None);
    }
}

fn draw_geometry(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize) {
    for shape in layout.geometry.iter().filter(|s| s.map == map) {
        draw_shape(pixmap, view, shape);
    }
}

/// The geometry in the depth look (see [`Renderer::set_depth`]): what lies on the floor
/// (stations and other shapes) as usual, then the shadows of walls, racks and shelves,
/// then those with bevelled edges.
fn draw_deep_geometry(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize) {
    let on_map = || layout.geometry.iter().filter(move |s| s.map == map);
    for shape in on_map().filter(|s| depth::height(s.kind).is_none()) {
        draw_shape(pixmap, view, shape);
    }
    let raised: Vec<(&StaticShape, f64, Path)> = on_map()
        .filter_map(|shape| {
            let height = depth::height(shape.kind)?;
            let points: Vec<(f64, f64)> = shape.vertices.iter().map(|v| (v.x, v.y)).collect();
            let path = match shape.shape {
                Outline::Polygon => {
                    let corners: Vec<(f32, f32)> =
                        points.iter().map(|&(x, y)| view.to_px(x, y)).collect();
                    depth::rounded(&corners, view.px(depth::SHAPE_CORNER))?
                }
                Outline::Polyline => polyline(view, &points, false)?,
            };
            Some((shape, height, path))
        })
        .collect();
    let blur = view.px(depth::BLUR);
    if let Some(mut shadows) = Shadows::whole(pixmap) {
        for (shape, height, path) in &raised {
            let stroked = (shape.shape == Outline::Polyline)
                .then(|| view.px(line_width(shape)).max(MIN_LINE_PX));
            shadows.cast(path, view.px(*height), stroked);
        }
        shadows.lay(pixmap, blur);
    }
    for (shape, _, path) in &raised {
        let style = palette::kind(shape.kind);
        match shape.shape {
            Outline::Polygon => {
                if let Some(fill_colour) = style.fill {
                    fill(pixmap, path, fill_colour);
                    depth::bevel(pixmap, path, view.px(depth::BEVEL));
                }
                line(pixmap, path, style.line, view.px(OUTLINE_WIDTH));
            }
            Outline::Polyline => line(pixmap, path, style.line, view.px(line_width(shape))),
        }
    }
}

/// The width of a shape that is a line, metres.
fn line_width(shape: &StaticShape) -> f64 {
    if shape.kind == GeometryKind::Wall {
        WALL_WIDTH
    } else {
        OUTLINE_WIDTH
    }
}

/// One shape of the geometry, flat.
fn draw_shape(pixmap: &mut Pixmap, view: &View, shape: &StaticShape) {
    // (drawn by `draw_images`)
    if shape.kind == GeometryKind::Image {
        return;
    }
    let style = palette::kind(shape.kind);
    let points: Vec<(f64, f64)> = shape.vertices.iter().map(|v| (v.x, v.y)).collect();
    match shape.shape {
        Outline::Polygon => {
            let Some(path) = polyline(view, &points, true) else {
                return;
            };
            if let Some(fill_colour) = style.fill {
                fill(pixmap, &path, fill_colour);
            }
            line(pixmap, &path, style.line, view.px(OUTLINE_WIDTH));
        }
        Outline::Polyline => {
            let Some(path) = polyline(view, &points, false) else {
                return;
            };
            line(pixmap, &path, style.line, view.px(line_width(shape)));
        }
    }
}

/// Whether some shape on floor `map` has a label to write.
fn has_labels(layout: &LayoutLine, map: usize) -> bool {
    layout
        .geometry
        .iter()
        .any(|s| s.map == map && s.label.as_deref().is_some_and(|t| !t.is_empty()))
}

/// The labels of the geometry on floor `map`: each written over the middle of its shape's
/// box, `label_size` metres high (see [`DEFAULT_LABEL_SIZE`]), turned `label_angle` degrees
/// counter-clockwise, in the dark text colour. Drawn over the roads.
fn draw_labels(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize, font: &Clock) {
    for shape in layout.geometry.iter().filter(|s| s.map == map) {
        let Some(text) = shape.label.as_deref().filter(|t| !t.is_empty()) else {
            continue;
        };
        let Some(first) = shape.vertices.first() else {
            continue;
        };
        let init = (first.x, first.y, first.x, first.y);
        let (x0, y0, x1, y1) = shape.vertices.iter().fold(init, |b, v| {
            (b.0.min(v.x), b.1.min(v.y), b.2.max(v.x), b.3.max(v.y))
        });
        let middle = view.to_px((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let size = view.px(shape.label_size.unwrap_or(DEFAULT_LABEL_SIZE));
        let angle = shape.label_angle.unwrap_or(0.0).to_radians() as f32;
        font.draw_label_turned(pixmap, text, middle, size, angle, crate::clock::CLOCK_TEXT);
    }
}

/// Track edges (a two-way pair as one line, a one-way edge with an arrowhead),
/// then the nodes. Edges between maps are not drawn. `thin`: one-pixel lines, small dots,
/// no arrowheads (see [`Roads::Lines`]).
fn draw_graph(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize, thin: bool) {
    draw_edges(pixmap, layout, view, map, thin);
    draw_nodes(pixmap, layout, view, map, thin);
}

/// The fill and the name colour of an area (Z1): a kept-clear area has one tint; an area
/// whose edges cost more (factor above 1) another; an area with neither is not drawn.
fn zone_colours(area: &AreaRecord) -> Option<(Rgb, Rgb)> {
    if area.keep_clear {
        Some((palette::ZONE_KEEP_CLEAR, palette::ZONE_KEEP_CLEAR_TEXT))
    } else if area.factor > 1.0 {
        Some((palette::ZONE_ROUTE_COST, palette::ZONE_ROUTE_COST_TEXT))
    } else {
        None
    }
}

/// The radius of an area's disc round a node (Z1), metres: half the median distance from
/// a node to its nearest other node on its floor, so that the discs of neighbours touch.
/// Not needed without areas (1 m); also 1 m if no floor has two nodes.
fn zone_radius(layout: &LayoutLine) -> f64 {
    if layout.areas.is_empty() {
        return 1.0;
    }
    let mut nearest: Vec<f64> = Vec::new();
    for (i, a) in layout.nodes.iter().enumerate() {
        let best = layout
            .nodes
            .iter()
            .enumerate()
            .filter(|&(j, b)| j != i && b.map == a.map)
            .map(|(_, b)| (a.x - b.x).hypot(a.y - b.y))
            .fold(f64::INFINITY, f64::min);
        if best.is_finite() {
            nearest.push(best);
        }
    }
    if nearest.is_empty() {
        return 1.0;
    }
    nearest.sort_by(f64::total_cmp);
    0.5 * nearest[nearest.len() / 2]
}

/// The corridors of the edges on floor `map`, those of `robot_type` only if one is given.
/// The bands are first drawn opaque on a layer of their own and then laid over the picture
/// as one, so overlapping corridors are not darker.
fn draw_corridors(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    robot_type: Option<&str>,
) {
    let Some(mut layer) = Pixmap::new(pixmap.width(), pixmap.height()) else {
        return;
    };
    // without smoothing: two smoothed pieces leave a pale hairline where they meet
    let mut paint = Paint::default();
    let [r, g, b] = palette::CORRIDOR;
    paint.set_color(tiny_skia::Color::from_rgba8(r, g, b, u8::MAX));
    paint.anti_alias = false;
    for edge in &layout.edges {
        let (Some(a), Some(b)) = (layout.nodes.get(edge.start), layout.nodes.get(edge.end)) else {
            continue;
        };
        if edge.map_transition || a.map != map || b.map != map {
            continue;
        }
        for corridor in &edge.corridors {
            if robot_type.is_some_and(|t| !corridor.types.iter().any(|c| c == t)) {
                continue;
            }
            // the curve of these types, else the straight line
            let points: Vec<(f64, f64)> = edge
                .paths
                .iter()
                .find(|p| p.types.iter().any(|t| corridor.types.contains(t)))
                .map(|p| p.points.iter().map(|q| (q[0], q[1])).collect())
                .unwrap_or_else(|| vec![(a.x, a.y), (b.x, b.y)]);
            for quad in band(&points, corridor.left, corridor.right) {
                if let Some(path) = polyline(view, &quad, true) {
                    layer.fill_path(
                        &path,
                        &paint,
                        FillRule::Winding,
                        Transform::identity(),
                        None,
                    );
                }
            }
        }
    }
    let paint = tiny_skia::PixmapPaint {
        opacity: f32::from(palette::CORRIDOR_ALPHA) / f32::from(u8::MAX),
        ..Default::default()
    };
    pixmap.draw_pixmap(0, 0, layer.as_ref(), &paint, Transform::identity(), None);
}

/// The band `left` and `right` of the line through `points`, as one quadrilateral per
/// piece; neighbours share their sides, so a curve has no gaps. At the two ends the
/// sides are square to the curve itself, not to its end piece, so that the band meets
/// the band of the next edge.
fn band(points: &[(f64, f64)], left: f64, right: f64) -> Vec<[(f64, f64); 4]> {
    let unit = |i: usize, j: usize| {
        let (dx, dy) = (points[j].0 - points[i].0, points[j].1 - points[i].1);
        let length = dx.hypot(dy).max(1e-9);
        (dx / length, dy / length)
    };
    let last = points.len().saturating_sub(1);
    let sides: Vec<[(f64, f64); 2]> = (0..points.len())
        .map(|i| {
            let (dx, dy) = if last >= 2 && (i == 0 || i == last) {
                // half a turn further than the end piece, as the curve goes on turning
                let (end, next) = if i == 0 {
                    (unit(0, 1), unit(1, 2))
                } else {
                    (unit(last - 1, last), unit(last - 2, last - 1))
                };
                (3.0 * end.0 - next.0, 3.0 * end.1 - next.1)
            } else {
                unit(i.saturating_sub(1), (i + 1).min(last))
            };
            let length = dx.hypot(dy).max(1e-9);
            let (nx, ny) = (-dy / length, dx / length); // to the left
            let (x, y) = points[i];
            [
                (x + nx * left, y + ny * left),
                (x - nx * right, y - ny * right),
            ]
        })
        .collect();
    sides
        .windows(2)
        .map(|w| [w[0][0], w[1][0], w[1][1], w[0][1]])
        .collect()
}

/// The areas of the layout on floor `map` (Z1, A12): each polygon of an area's shape on
/// this floor, filled translucent with a thin outline, and its name in `size` pixels over
/// the middle of its corners if there is a font (`names`). An area recorded without
/// polygons (an older recording) is drawn as before: a translucent disc of `radius_m`
/// round each of its nodes there.
fn draw_zones(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    radius_m: f64,
    names: Option<&Clock>,
    size: f32,
) {
    for area in &layout.areas {
        let Some((fill_c, text_c)) = zone_colours(area) else {
            continue;
        };
        if !area.polygons.is_empty() {
            draw_polygons(pixmap, area, view, map, (fill_c, text_c), names, size);
            continue;
        }
        let here: Vec<&AreaNodeRecord> = area.nodes.iter().filter(|n| n.map == map).collect();
        if here.is_empty() {
            continue;
        }
        let radius = view.px(radius_m);
        for node in &here {
            let (cx, cy) = view.to_px(node.x, node.y);
            if let Some(path) = PathBuilder::from_circle(cx, cy, radius) {
                fill_alpha(pixmap, &path, fill_c, palette::ZONE_ALPHA);
            }
        }
        if let Some(clock) = names {
            let count = here.len() as f64;
            let (sx, sy) = here
                .iter()
                .fold((0.0, 0.0), |(sx, sy), n| (sx + n.x, sy + n.y));
            let (x, y) = view.to_px(sx / count, sy / count);
            clock.draw_label(pixmap, &area.name, (x, y), size, text_c);
        }
    }
}

/// The polygons of `area` on floor `map` (A12): filled light and translucent, with a thin
/// outline in the text colour; the name over the middle of their corners.
fn draw_polygons(
    pixmap: &mut Pixmap,
    area: &AreaRecord,
    view: &View,
    map: usize,
    colours: (Rgb, Rgb),
    names: Option<&Clock>,
    size: f32,
) {
    let (fill_c, text_c) = colours;
    let here: Vec<&AreaPolygonRecord> = area
        .polygons
        .iter()
        .filter(|p| p.map == map && p.corners.len() >= 3)
        .collect();
    let mut sum = (0.0_f64, 0.0_f64);
    let mut count = 0.0_f64;
    for poly in &here {
        let mut pb = PathBuilder::new();
        for (k, c) in poly.corners.iter().enumerate() {
            let (px, py) = view.to_px(c[0], c[1]);
            if k == 0 {
                pb.move_to(px, py);
            } else {
                pb.line_to(px, py);
            }
            sum.0 += c[0];
            sum.1 += c[1];
            count += 1.0;
        }
        pb.close();
        if let Some(path) = pb.finish() {
            fill_alpha(pixmap, &path, fill_c, palette::ZONE_ALPHA);
            let mut paint = Paint::default();
            paint.set_color(tiny_skia::Color::from_rgba8(
                text_c[0], text_c[1], text_c[2], 160,
            ));
            paint.anti_alias = true;
            pixmap.stroke_path(
                &path,
                &paint,
                &stroke(view.px(0.05).max(1.0)),
                Transform::identity(),
                None,
            );
        }
    }
    if let (Some(clock), true) = (names, count > 0.0) {
        let (x, y) = view.to_px(sum.0 / count, sum.1 / count);
        clock.draw_label(pixmap, &area.name, (x, y), size, text_c);
    }
}

/// Fills `path` with `c` at `alpha` (0 is clear, 255 is opaque).
fn fill_alpha(pixmap: &mut Pixmap, path: &Path, c: Rgb, alpha: u8) {
    let mut paint = Paint::default();
    paint.set_color(tiny_skia::Color::from_rgba8(c[0], c[1], c[2], alpha));
    paint.anti_alias = true;
    pixmap.fill_path(path, &paint, FillRule::Winding, Transform::identity(), None);
}

/// The colour of a robot's held road: the same for the whole recording (by its number
/// in the controller), the colours spread round the hue circle.
fn held_colour(robot: usize) -> Rgb {
    let hue = (robot as f64 * 0.618_033_988_749_895).fract();
    hsv(hue, 0.8, 0.75)
}

/// HSV (each in 0 to 1) as a colour.
fn hsv(h: f64, s: f64, v: f64) -> Rgb {
    let sector = (h * 6.0).floor();
    let f = h * 6.0 - sector;
    let p = v * (1.0 - s);
    let q = v * (1.0 - s * f);
    let t = v * (1.0 - s * (1.0 - f));
    let (r, g, b) = match (sector as i64).rem_euclid(6) {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    };
    [r, g, b].map(|x| (x * 255.0).round() as u8)
}

/// `c` mixed half-way with white.
fn faded(c: Rgb) -> Rgb {
    c.map(|v| ((v as u16 + 255) / 2) as u8)
}

/// The held road of this floor: each robot's held nodes and edges in its colour. With
/// a robot selected, the others are faded and its own is drawn over them, strong.
fn draw_held(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    reservations: &[ReservationRecord],
    selected: Option<usize>,
) {
    for is_selected in [false, true] {
        for r in reservations
            .iter()
            .filter(|r| (selected == Some(r.robot)) == is_selected)
        {
            let full = held_colour(r.robot);
            let (c, width, node) = match (selected, is_selected) {
                (None, _) => (full, HELD_WIDTH, HELD_NODE),
                (Some(_), false) => (faded(full), HELD_WIDTH, HELD_NODE),
                (Some(_), true) => (full, HELD_SELECTED_WIDTH, HELD_SELECTED_NODE),
            };
            for &n in &r.nodes {
                draw_held_node(pixmap, layout, view, map, n, c, node);
            }
            for &e in &r.edges {
                draw_held_edge(pixmap, layout, view, map, e, c, width);
            }
        }
    }
}

/// A held node of this floor, as a dot.
fn draw_held_node(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    n: usize,
    c: Rgb,
    factor: f64,
) {
    let Some(node) = layout.nodes.get(n).filter(|node| node.map == map) else {
        return;
    };
    let (x, y) = view.to_px(node.x, node.y);
    let radius = view.px(node_radius(view) * factor).max(MIN_NODE_RADIUS_PX);
    if let Some(path) = PathBuilder::from_circle(x, y, radius) {
        fill(pixmap, &path, c);
    }
}

/// An obstacle: a disc of its size with a rim, never too small to see.
fn draw_obstacle(pixmap: &mut Pixmap, view: &View, o: &ObstacleRecord) {
    let (x, y) = view.to_px(o.x, o.y);
    let radius = view.px(o.radius).max(4.0);
    if let Some(path) = PathBuilder::from_circle(x, y, radius) {
        fill(pixmap, &path, palette::OBSTACLE_RIM);
    }
    if let Some(path) = PathBuilder::from_circle(x, y, radius * 0.75) {
        fill(pixmap, &path, palette::OBSTACLE);
    }
}

/// A person: a disc of their size with a rim, never too small to see.
fn draw_person(pixmap: &mut Pixmap, view: &View, p: &PersonRecord) {
    let (x, y) = view.to_px(p.x, p.y);
    let radius = view.px(p.radius).max(4.0);
    if let Some(path) = PathBuilder::from_circle(x, y, radius) {
        fill(pixmap, &path, palette::PERSON_RIM);
    }
    if let Some(path) = PathBuilder::from_circle(x, y, radius * 0.75) {
        fill(pixmap, &path, palette::PERSON);
    }
}

/// A held edge of this floor, along its curves (or straight between its nodes).
fn draw_held_edge(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    e: usize,
    c: Rgb,
    width: f64,
) {
    let Some(edge) = layout.edges.get(e) else {
        return;
    };
    let (Some(a), Some(b)) = (layout.nodes.get(edge.start), layout.nodes.get(edge.end)) else {
        return;
    };
    if edge.map_transition || a.map != map || b.map != map {
        return;
    }
    let px = view.px(width).max(MIN_ROAD_PX);
    if edge.paths.is_empty() {
        if let Some(path) = polyline(view, &[(a.x, a.y), (b.x, b.y)], false) {
            line(pixmap, &path, c, px);
        }
        return;
    }
    for path in distinct_paths(edge) {
        let points: Vec<(f64, f64)> = path.points.iter().map(|p| (p[0], p[1])).collect();
        if let Some(path) = polyline(view, &points, false) {
            line(pixmap, &path, c, px);
        }
    }
}

/// The distinct curves of an edge (several robot types can follow the same one).
fn distinct_paths(edge: &EdgeRecord) -> Vec<&EdgePath> {
    let mut distinct: Vec<&EdgePath> = Vec::new();
    for path in &edge.paths {
        if !distinct.iter().any(|d| d.points == path.points) {
            distinct.push(path);
        }
    }
    distinct
}

/// A curve as a line with an arrowhead along its last piece (`thin`: a one-pixel line, no
/// arrowhead).
fn draw_edge_path(
    pixmap: &mut Pixmap,
    view: &View,
    points: &[[f64; 2]],
    c: Rgb,
    width: f64,
    thin: bool,
) {
    let points: Vec<(f64, f64)> = points.iter().map(|p| (p[0], p[1])).collect();
    if let Some(path) = polyline(view, &points, false) {
        if thin {
            line(pixmap, &path, c, MIN_LINE_PX);
            return;
        }
        // a wider line (the selected curve) keeps its proportion at the minimum
        let min_px = MIN_ROAD_PX * (width / EDGE_WIDTH) as f32;
        line(pixmap, &path, c, view.px(width).max(min_px));
    }
    if let [.., a, b] = points[..] {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = dx.hypot(dy);
        if length > 1e-9 {
            let u = (dx / length, dy / length);
            let rim = node_radius(view);
            let tip = (b.0 - u.0 * rim, b.1 - u.1 * rim);
            draw_arrow_head_in(pixmap, view, tip, u, c);
        }
    }
}

/// The radius of a node in metres: at least [`MIN_NODE_RADIUS_PX`] pixels.
fn node_radius(view: &View) -> f64 {
    (NODE_DIAMETER / 2.0).max(MIN_NODE_RADIUS_PX as f64 / view.scale)
}

/// An edge with curves: the one curve, or all of them dimmed if the types of
/// robots follow different ones.
fn draw_curved_edge(pixmap: &mut Pixmap, view: &View, edge: &EdgeRecord, thin: bool) {
    let distinct = distinct_paths(edge);
    let colour = if distinct.len() == 1 {
        palette::GRAPH
    } else {
        palette::GRAPH_DIM
    };
    for path in distinct {
        draw_edge_path(pixmap, view, &path.points, colour, EDGE_WIDTH, thin);
    }
}

/// On the edges where the types of robots follow different curves: the curve of
/// this robot type, strong, over the dimmed ones.
fn draw_selected_curves(
    pixmap: &mut Pixmap,
    layout: &LayoutLine,
    view: &View,
    map: usize,
    robot_type: &str,
) {
    let mut drawn = false;
    for edge in &layout.edges {
        let on_floor =
            !edge.map_transition && layout.nodes.get(edge.start).is_some_and(|n| n.map == map);
        if !on_floor || distinct_paths(edge).len() < 2 {
            continue;
        }
        if let Some(path) = edge
            .paths
            .iter()
            .find(|p| p.types.iter().any(|t| t == robot_type))
        {
            draw_edge_path(
                pixmap,
                view,
                &path.points,
                palette::GRAPH_SELECTED,
                EDGE_WIDTH * 1.5,
                false,
            );
            drawn = true;
        }
    }
    // the strong lines end in the middle of the nodes: draw the nodes again (only
    // then: drawing them twice changes the anti-aliased rim)
    if drawn {
        draw_nodes(pixmap, layout, view, map, false);
    }
}

fn draw_edges(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize, thin: bool) {
    for (i, e) in layout.edges.iter().enumerate() {
        // an edge that names a node the recording does not have is left out
        let (Some(a), Some(b)) = (layout.nodes.get(e.start), layout.nodes.get(e.end)) else {
            continue;
        };
        if e.map_transition || a.map != map || b.map != map {
            continue;
        }
        if !e.paths.is_empty() {
            draw_curved_edge(pixmap, view, e, thin);
            continue;
        }
        let reverse = layout
            .edges
            .iter()
            .position(|r| r.start == e.end && r.end == e.start && !r.map_transition);
        match reverse {
            // a two-way pair: drawn once, by the edge that comes first
            Some(j) if j < i => continue,
            Some(_) => {}
            None if !thin => draw_arrow_head(pixmap, view, (a.x, a.y), (b.x, b.y)),
            None => {}
        }
        if let Some(path) = polyline(view, &[(a.x, a.y), (b.x, b.y)], false) {
            let width = if thin {
                MIN_LINE_PX
            } else {
                view.px(EDGE_WIDTH).max(MIN_ROAD_PX)
            };
            line(pixmap, &path, palette::GRAPH, width);
        }
    }
}

fn draw_nodes(pixmap: &mut Pixmap, layout: &LayoutLine, view: &View, map: usize, thin: bool) {
    let rim = node_radius(view);
    for n in layout.nodes.iter().filter(|n| n.map == map) {
        let (x, y) = view.to_px(n.x, n.y);
        if thin {
            // a small dot of the road colour
            if let Some(path) = PathBuilder::from_circle(x, y, 1.5) {
                fill(pixmap, &path, palette::GRAPH);
            }
            continue;
        }
        for (radius, c) in [(rim, palette::GRAPH), (rim / 2.0, palette::NODE_CENTRE)] {
            if let Some(path) = PathBuilder::from_circle(x, y, view.px(radius).max(1.0)) {
                fill(pixmap, &path, c);
            }
        }
    }
}

/// A triangle that ends at the target node's rim and points along the edge.
fn draw_arrow_head(pixmap: &mut Pixmap, view: &View, from: (f64, f64), to: (f64, f64)) {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let length = dx.hypot(dy);
    if length < 1e-9 {
        return;
    }
    let u = (dx / length, dy / length);
    let rim = node_radius(view);
    let tip = (to.0 - u.0 * rim, to.1 - u.1 * rim);
    draw_arrow_head_in(pixmap, view, tip, u, palette::GRAPH);
}

/// A filled triangle with its tip at `tip`, pointing along the unit vector `u`; at
/// least [`MIN_ARROW_LENGTH_PX`] pixels long, in the same proportion.
fn draw_arrow_head_in(pixmap: &mut Pixmap, view: &View, tip: (f64, f64), u: (f64, f64), c: Rgb) {
    let length = ARROW_LENGTH.max(MIN_ARROW_LENGTH_PX / view.scale);
    let width = ARROW_WIDTH * length / ARROW_LENGTH;
    let base = (tip.0 - u.0 * length, tip.1 - u.1 * length);
    let (nx, ny) = (-u.1 * width / 2.0, u.0 * width / 2.0);
    let points = [tip, (base.0 + nx, base.1 + ny), (base.0 - nx, base.1 - ny)];
    if let Some(path) = polyline(view, &points, true) {
        fill(pixmap, &path, c);
    }
}

/// A ring around the body, `gap` metres outside it.
fn draw_ring(pixmap: &mut Pixmap, view: &View, robot: &RobotRecord, gap: f64, c: Rgb) {
    if let Some(path) = body_path(view, robot, gap + RING_WIDTH / 2.0) {
        line(pixmap, &path, c, view.px(RING_WIDTH));
    }
}

/// An arrow from the waiting robot to the one that blocks it: from the edge of
/// one body to the edge of the other, in the colour `c`. Nothing if the bodies touch.
fn draw_blocking(
    pixmap: &mut Pixmap,
    view: &View,
    waiter: &RobotRecord,
    blocker: &RobotRecord,
    c: Rgb,
) {
    let (from, to) = (body_centre(waiter), body_centre(blocker));
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let distance = dx.hypot(dy);
    if distance < 1e-9 {
        return;
    }
    let u = (dx / distance, dy / distance);
    let start = body_reach(waiter, u);
    let end = distance - body_reach(blocker, (-u.0, -u.1));
    if end <= start {
        return;
    }
    let tail = (from.0 + u.0 * start, from.1 + u.1 * start);
    let tip = (from.0 + u.0 * end, from.1 + u.1 * end);
    if let Some(path) = polyline(view, &[tail, tip], false) {
        line(pixmap, &path, c, view.px(BLOCKING_WIDTH));
    }
    draw_arrow_head_in(pixmap, view, tip, u, c);
}

/// A point given in the robot frame (x forward, y left), in the world.
fn to_world(robot: &RobotRecord, lx: f64, ly: f64) -> (f64, f64) {
    let (sin, cos) = robot.heading.sin_cos();
    (robot.x + lx * cos - ly * sin, robot.y + lx * sin + ly * cos)
}

/// The outline of a robot's body, grown by `margin` metres on every side.
fn body_path(view: &View, robot: &RobotRecord, margin: f64) -> Option<Path> {
    match robot.shape {
        ShapeRecord::Rect([cx, cy, half_length, half_width]) => {
            let (l, w) = (half_length + margin, half_width + margin);
            let corners = [
                to_world(robot, cx + l, cy + w),
                to_world(robot, cx - l, cy + w),
                to_world(robot, cx - l, cy - w),
                to_world(robot, cx + l, cy - w),
            ];
            polyline(view, &corners, true)
        }
        ShapeRecord::Circle([cx, cy, radius]) => {
            let (x, y) = to_world(robot, cx, cy);
            let (px, py) = view.to_px(x, y);
            PathBuilder::from_circle(px, py, view.px(radius + margin).max(1.0))
        }
    }
}

/// The middle of the body, in the world.
fn body_centre(robot: &RobotRecord) -> (f64, f64) {
    let (cx, cy) = match robot.shape {
        ShapeRecord::Rect([cx, cy, ..]) | ShapeRecord::Circle([cx, cy, _]) => (cx, cy),
    };
    to_world(robot, cx, cy)
}

/// How far the body's edge is from its middle, looking along the world
/// direction `(ux, uy)` (a unit vector).
fn body_reach(robot: &RobotRecord, (ux, uy): (f64, f64)) -> f64 {
    match robot.shape {
        ShapeRecord::Circle([_, _, radius]) => radius,
        ShapeRecord::Rect([_, _, half_length, half_width]) => {
            // the direction in the robot frame
            let (sin, cos) = robot.heading.sin_cos();
            let (lx, ly) = ((ux * cos + uy * sin).abs(), (-ux * sin + uy * cos).abs());
            let along = if lx > 1e-12 {
                half_length / lx
            } else {
                f64::INFINITY
            };
            let across = if ly > 1e-12 {
                half_width / ly
            } else {
                f64::INFINITY
            };
            along.min(across)
        }
    }
}

/// The body of a robot as it is drawn: in the depth look a box has rounded corners.
fn drawn_body(view: &View, robot: &RobotRecord, deep: bool) -> Option<Path> {
    match robot.shape {
        ShapeRecord::Rect([cx, cy, half_length, half_width]) if deep => {
            let corners = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].map(|(l, w)| {
                let (x, y) = to_world(robot, cx + l * half_length, cy + w * half_width);
                view.to_px(x, y)
            });
            depth::rounded(&corners, view.px(depth::ROBOT_CORNER))
        }
        _ => body_path(view, robot, 0.0),
    }
}

/// The soft shadow of a robot in the depth look.
fn draw_robot_shadow(pixmap: &mut Pixmap, view: &View, robot: &RobotRecord) {
    let Some(path) = drawn_body(view, robot, true) else {
        return;
    };
    let (reach, blur) = (view.px(depth::ROBOT_HEIGHT), view.px(depth::BLUR));
    if let Some(mut shadow) = Shadows::around(pixmap, &path, reach, blur) {
        shadow.cast(&path, reach, None);
        shadow.lay(pixmap, blur);
    }
}

fn draw_robot(pixmap: &mut Pixmap, view: &View, robot: &RobotRecord, deep: bool) {
    let world = |lx: f64, ly: f64| to_world(robot, lx, ly);
    let fill_colour = palette::status(robot.status);
    // a charging robot has the steady orange border, a little thicker (V4)
    let (outline, outline_px) = if robot.status == StatusRecord::Charging {
        (palette::CHARGING_BORDER, view.px(ROBOT_OUTLINE * 1.6))
    } else {
        (palette::darker(fill_colour), view.px(ROBOT_OUTLINE))
    };

    if let Some(path) = drawn_body(view, robot, deep) {
        fill(pixmap, &path, fill_colour);
        if deep {
            depth::bevel(pixmap, &path, view.px(depth::BEVEL));
        }
        line(pixmap, &path, outline, outline_px);
    }

    // a broken robot has a white X over its body, in place of the heading
    if robot.status == StatusRecord::Broken {
        let (cx, cy, rx, ry) = match robot.shape {
            ShapeRecord::Rect([cx, cy, half_length, half_width]) => {
                (cx, cy, half_length * 0.7, half_width * 0.7)
            }
            ShapeRecord::Circle([cx, cy, radius]) => (cx, cy, radius * 0.6, radius * 0.6),
        };
        for side in [ry, -ry] {
            let ends = [world(cx - rx, cy - side), world(cx + rx, cy + side)];
            if let Some(path) = polyline(view, &ends, false) {
                line(
                    pixmap,
                    &path,
                    [0xFF, 0xFF, 0xFF],
                    view.px(ROBOT_OUTLINE * 3.0),
                );
            }
        }
        return;
    }

    // the heading: a white line from the kinematic center to the front of the body
    let front = match robot.shape {
        ShapeRecord::Rect([cx, cy, half_length, _]) => (cx + half_length, cy),
        ShapeRecord::Circle([cx, cy, radius]) => (cx + radius, cy),
    };
    let (centre, tip) = (world(0.0, 0.0), world(front.0, front.1));
    if let Some(path) = polyline(view, &[centre, tip], false) {
        line(
            pixmap,
            &path,
            [0xFF, 0xFF, 0xFF],
            view.px(ROBOT_OUTLINE * 2.0),
        );
    }
}
