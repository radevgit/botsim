//! The text in a frame: the clock (the simulated time, top-left) and the name
//! `botsim` (at the bottom, a few metres inside the right wall of the building).

use std::fmt;

use ab_glyph::{Font, FontVec, PxScale, ScaleFont, point};
use tiny_skia::{
    Color, FillRule, Paint, PathBuilder, Pixmap, PremultipliedColorU8, Rect, Transform,
};

use crate::fleet::Figures;
use crate::palette::{self, Rgb};

/// Fonts to look for, in this order: monospace ones, so the label does not
/// jitter when the digits change. Any monospace, then any sans-serif font of the
/// system is the fallback.
const FONT_NAMES: &[&str] = &[
    "DejaVu Sans Mono",
    "Liberation Mono",
    "Noto Sans Mono",
    "Ubuntu Mono",
    "Menlo",
    "Consolas",
    "Courier New",
];

/// Text size as a share of the image height.
const TEXT_SIZE: f32 = 0.035;
/// Distance of the label from the corner, as a share of the image height.
const MARGIN: f32 = 0.03;
/// Space between the text and the edge of its plate, as a share of the text size.
const PADDING: f32 = 0.4;
/// The colour of the clock's text and digits, on its plate.
pub const CLOCK_TEXT: Rgb = [0x37, 0x41, 0x51];
/// The colour of the segments that are not lit (the digits' unlit parts), on the plate.
pub const CLOCK_UNLIT: Rgb = [0xD8, 0xDC, 0xE2];
/// The name in the corner of every frame; a little smaller and lighter than the
/// clock.
pub const BRAND: &str = "botsim";
const BRAND_SIZE: f32 = 0.028;
const BRAND_TEXT: Rgb = [0x6B, 0x72, 0x80];
/// The plate behind the text: the background colour, mostly opaque.
pub const CLOCK_PLATE_ALPHA: u8 = 217;

/// Draws the label.
pub struct Clock {
    font: FontVec,
}

/// No usable font on the system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NoFont;

impl fmt::Display for NoFont {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "no usable font found on this system for the text in the frames"
        )
    }
}

impl std::error::Error for NoFont {}

impl Clock {
    /// Find a font on the system (see [`FONT_NAMES`]).
    pub fn new() -> Result<Clock, NoFont> {
        let mut db = fontdb::Database::new();
        db.load_system_fonts();
        let mut families: Vec<fontdb::Family> =
            FONT_NAMES.iter().map(|n| fontdb::Family::Name(n)).collect();
        families.push(fontdb::Family::Monospace);
        families.push(fontdb::Family::SansSerif);
        let query = fontdb::Query {
            families: &families,
            ..fontdb::Query::default()
        };
        let id = db.query(&query).ok_or(NoFont)?;
        let font = db
            .with_face_data(id, |data, index| {
                FontVec::try_from_vec_and_index(data.to_vec(), index).ok()
            })
            .flatten()
            .ok_or(NoFont)?;
        Ok(Clock { font })
    }

    /// The words: `100.0 s`.
    pub fn text(seconds: f64) -> String {
        format!("{seconds:.1} s")
    }

    /// The plate of the clock for an image of this height: `(x, y, width,
    /// height)` in pixels, at the top, its left edge at `left` (pixels from the left
    /// of the image; not nearer to the image edge than the margin).
    pub fn area(&self, left: f32, image_height: u32, seconds: f64) -> (f32, f32, f32, f32) {
        let size = (image_height as f32 * TEXT_SIZE).max(6.0);
        let (w, h) = self.plate_size(&Clock::text(seconds), size);
        let margin = image_height as f32 * MARGIN;
        (left.max(margin), margin, w, h)
    }

    /// The plate of the botsim name for an image of this height: at the bottom, its
    /// right edge at `right` (pixels from the left of the image).
    pub fn brand_area(&self, right: f32, image_height: u32) -> (f32, f32, f32, f32) {
        let size = (image_height as f32 * BRAND_SIZE).max(6.0);
        let (w, h) = self.plate_size(BRAND, size);
        let margin = image_height as f32 * MARGIN;
        (right - w, image_height as f32 - margin - h, w, h)
    }

    /// Size of the plate around `text` at a text size.
    fn plate_size(&self, text: &str, size: f32) -> (f32, f32) {
        self.plate_size_padded(text, size, size * PADDING)
    }

    /// Size of the plate around `text` at a text size, with a padding of `pad` pixels.
    fn plate_size_padded(&self, text: &str, size: f32, pad: f32) -> (f32, f32) {
        let scaled = self.font.as_scaled(PxScale::from(size));
        let text_width: f32 = text
            .chars()
            .map(|c| scaled.h_advance(scaled.glyph_id(c)))
            .sum();
        (text_width + 2.0 * pad, scaled.height() + 2.0 * pad)
    }

    /// Draw the clock for `seconds` at the top of the picture, its left edge at `left`.
    pub fn draw(&self, pixmap: &mut Pixmap, left: f32, seconds: f64) {
        let size = (pixmap.height() as f32 * TEXT_SIZE).max(6.0);
        let (x, y, ..) = self.area(left, pixmap.height(), seconds);
        self.draw_text(pixmap, &Clock::text(seconds), (x, y), size, CLOCK_TEXT);
    }

    /// Draw the name `botsim` at the bottom of the picture, its right edge at `right`.
    pub fn draw_brand(&self, pixmap: &mut Pixmap, right: f32) {
        let size = (pixmap.height() as f32 * BRAND_SIZE).max(6.0);
        let (x, y, ..) = self.brand_area(right, pixmap.height());
        self.draw_text(pixmap, BRAND, (x, y), size, BRAND_TEXT);
    }

    /// The plate of the botsim name for an image of this height: in the bottom left corner,
    /// its left edge and its bottom at the margin, inside the bottom strip (its size is
    /// `name_metrics`: the usual one, or smaller where the font would not fit the strip).
    pub fn brand_area_left(&self, image_height: u32) -> (f32, f32, f32, f32) {
        let (size, pad) = self.name_metrics(image_height);
        let (w, h) = self.plate_size_padded(BRAND, size, pad);
        let margin = image_height as f32 * STRIP_MARGIN;
        (margin, image_height as f32 - margin - h, w, h)
    }

    /// The text size and the padding of the name in the digital layout. The size is the
    /// name's usual one, or smaller where the plate would not fit in the bottom strip with
    /// the font's line height.
    fn name_metrics(&self, image_height: u32) -> (f32, f32) {
        let height = image_height as f32;
        let pad = height * STRIP_PAD;
        let wanted = (height * BRAND_SIZE).max(6.0);
        // the plate's height grows with the size: the line height of one pixel of size
        let line = self.font.as_scaled(PxScale::from(1.0)).height();
        let room = height * (STRIP - STRIP_MARGIN) - 2.0 * pad;
        let fitting = room / line.max(f32::MIN_POSITIVE);
        (wanted.min(fitting).max(1.0), pad)
    }

    /// Draw the name `botsim` on the plate whose top-left corner is at `(x, y)`, the size
    /// of the picture and the digital layout (see [`Clock::brand_area_left`]).
    pub fn draw_brand_at(&self, pixmap: &mut Pixmap, (x, y): (f32, f32)) {
        let (size, pad) = self.name_metrics(pixmap.height());
        self.draw_text_padded(pixmap, BRAND, (x, y), size, pad, BRAND_TEXT);
    }

    /// Text without a plate (Z1: the name of an area), centred horizontally on `x` and
    /// with its middle at `y` (pixels), `size` pixels high.
    pub fn draw_label(
        &self,
        pixmap: &mut Pixmap,
        text: &str,
        (x, y): (f32, f32),
        size: f32,
        c: Rgb,
    ) {
        let width = self.text_width(text, size);
        self.draw_glyphs(pixmap, text, (x - width / 2.0, y + 0.35 * size), size, c);
    }

    /// Text without a plate, in any direction (a label on the geometry): `size` pixels high,
    /// its middle at `(x, y)` (pixels), turned `angle` radians counter-clockwise on the
    /// picture (0 reads left to right, a quarter turn reads upwards). The text is drawn
    /// straight into a small buffer first, and that buffer is turned and smoothed on to the
    /// picture. Text under 4 pixels high is not drawn (it would not be readable).
    pub fn draw_label_turned(
        &self,
        pixmap: &mut Pixmap,
        text: &str,
        (x, y): (f32, f32),
        size: f32,
        angle: f32,
        c: Rgb,
    ) {
        if !(size >= 4.0 && size.is_finite() && angle.is_finite() && x.is_finite() && y.is_finite())
        {
            return;
        }
        let scale = PxScale::from(size);
        let scaled = self.font.as_scaled(scale);
        let width = self.text_width(text, size);
        let height = scaled.height();
        // the buffer, a pixel of margin all round
        let (bw, bh) = ((width.ceil() as usize) + 2, (height.ceil() as usize) + 2);
        if bw == 0 || bh == 0 || bw.saturating_mul(bh) > 4_000_000 {
            return;
        }
        let mut cover = vec![0.0f32; bw * bh];
        let mut caret = 1.0;
        let baseline = 1.0 + scaled.ascent();
        for ch in text.chars() {
            let id = scaled.glyph_id(ch);
            let glyph = id.with_scale_and_position(scale, point(caret, baseline));
            caret += scaled.h_advance(id);
            if let Some(outlined) = self.font.outline_glyph(glyph) {
                let bounds = outlined.px_bounds();
                outlined.draw(|gx, gy, coverage| {
                    let px = bounds.min.x as i64 + gx as i64;
                    let py = bounds.min.y as i64 + gy as i64;
                    if px >= 0 && py >= 0 && (px as usize) < bw && (py as usize) < bh {
                        let cell = &mut cover[py as usize * bw + px as usize];
                        *cell = cell.max(coverage);
                    }
                });
            }
        }
        // the text's middle: halfway along the line, and the middle of the lower-case letters
        // (as `draw_label` puts it)
        let (mx, my) = (bw as f32 / 2.0, baseline - 0.35 * size);
        // the direction of the text on the picture (y points down) and across it
        let (dx, dy) = (angle.cos(), -angle.sin());
        // a level or upright text (a quarter turn) has its pixels on the pixels of the
        // picture: each is taken as it is, not mixed with its neighbours, or the text blurs
        let quarters = angle / std::f32::consts::FRAC_PI_2;
        let straight = (quarters - quarters.round()).abs() < 1e-3;
        let (dx, dy) = if straight {
            (dx.round(), dy.round())
        } else {
            (dx, dy)
        };
        let (ax, ay) = (-dy, dx);
        // (rounded half up everywhere, so that no row or column is taken twice or left out)
        let on_pixel = |a: f32| if straight { (a + 0.5).floor() } else { a };
        let reach = bw.max(bh) as f32;
        let (x0, x1) = ((x - reach).floor() as i64, (x + reach).ceil() as i64);
        let (y0, y1) = ((y - reach).floor() as i64, (y + reach).ceil() as i64);
        let at = |sx: i64, sy: i64| -> f32 {
            if sx < 0 || sy < 0 || sx as usize >= bw || sy as usize >= bh {
                0.0
            } else {
                cover[sy as usize * bw + sx as usize]
            }
        };
        for py in y0..=y1 {
            for px in x0..=x1 {
                // the pixel's centre, back in the buffer
                let (rx, ry) = (px as f32 + 0.5 - x, py as f32 + 0.5 - y);
                let u = on_pixel(rx * dx + ry * dy + mx - 0.5);
                let v = on_pixel(rx * ax + ry * ay + my - 0.5);
                let (fu, fv) = (u.floor(), v.floor());
                let (tu, tv) = (u - fu, v - fv);
                let (iu, iv) = (fu as i64, fv as i64);
                let value = at(iu, iv) * (1.0 - tu) * (1.0 - tv)
                    + at(iu + 1, iv) * tu * (1.0 - tv)
                    + at(iu, iv + 1) * (1.0 - tu) * tv
                    + at(iu + 1, iv + 1) * tu * tv;
                if value > 0.0 {
                    blend(pixmap, px, py, c, value);
                }
            }
        }
    }

    /// Text on a plate; `(x, y)` is the top-left corner of the plate.
    fn draw_text(&self, pixmap: &mut Pixmap, text: &str, (x, y): (f32, f32), size: f32, c: Rgb) {
        self.draw_text_padded(pixmap, text, (x, y), size, size * PADDING, c);
    }

    /// Text on a plate with a padding of `pad` pixels; `(x, y)` is the top-left corner of the
    /// plate.
    fn draw_text_padded(
        &self,
        pixmap: &mut Pixmap,
        text: &str,
        (x, y): (f32, f32),
        size: f32,
        pad: f32,
        c: Rgb,
    ) {
        let (w, h) = self.plate_size_padded(text, size, pad);

        fill_rect(pixmap, [x, y, w, h], plate_colour());

        let baseline = y + pad + self.font.as_scaled(PxScale::from(size)).ascent();
        self.draw_glyphs(pixmap, text, (x + pad, baseline), size, c);
    }

    /// The text drawn with its left end at `x` and its baseline at `baseline` (pixels), on
    /// the picture as it is (no plate).
    fn draw_glyphs(
        &self,
        pixmap: &mut Pixmap,
        text: &str,
        (x, baseline): (f32, f32),
        size: f32,
        c: Rgb,
    ) {
        let scale = PxScale::from(size);
        let scaled = self.font.as_scaled(scale);
        let mut caret = x;
        for ch in text.chars() {
            let id = scaled.glyph_id(ch);
            let glyph = id.with_scale_and_position(scale, point(caret, baseline));
            caret += scaled.h_advance(id);
            if let Some(outlined) = self.font.outline_glyph(glyph) {
                let bounds = outlined.px_bounds();
                outlined.draw(|gx, gy, coverage| {
                    let px = bounds.min.x as i64 + gx as i64;
                    let py = bounds.min.y as i64 + gy as i64;
                    blend(pixmap, px, py, c, coverage);
                });
            }
        }
    }

    /// The size of the labels of the figures in an image of this height: the name's size,
    /// or smaller where the font's line would be taller than the plate of the clock.
    fn label_size(&self, image_height: u32) -> f32 {
        let wanted = (image_height as f32 * BRAND_SIZE).max(6.0);
        let line = self.font.as_scaled(PxScale::from(1.0)).height();
        let plate = digit_height(image_height) + 2.0 * image_height as f32 * STRIP_PAD;
        let fitting = plate / line.max(f32::MIN_POSITIVE);
        wanted.min(fitting).max(1.0)
    }

    /// The width of a label at a text size, in pixels.
    fn text_width(&self, text: &str, size: f32) -> f32 {
        let scaled = self.font.as_scaled(PxScale::from(size));
        text.chars()
            .map(|c| scaled.h_advance(scaled.glyph_id(c)))
            .sum()
    }

    /// The width of one part of the figures (see [`figure_parts`]).
    fn part_width(&self, part: &Part, label_size: f32, digit_h: f32) -> f32 {
        match part {
            Part::Label(text) => self.text_width(text, label_size),
            Part::Digits(text) => {
                Digital::of_text(text, digit_h)
                    .with_padding(0.0)
                    .plate_size()
                    .0
            }
        }
    }

    /// The plate of the figures in the bottom strip of an image of this height: its right
    /// edge a little left of the clock's plate `clock`, its top and height those of the clock.
    /// `None` where it would reach the name's plate `name` (if drawn) or the left edge of the
    /// image: the figures are then left out, as the name is when it would overlap the clock.
    pub fn figures_plate(
        &self,
        figures: &Figures,
        image_height: u32,
        clock: Plate,
        name: Option<Plate>,
    ) -> Option<Plate> {
        let digit_h = digit_height(image_height);
        let pad = image_height as f32 * STRIP_PAD;
        let size = self.label_size(image_height);
        let parts = figure_parts(figures);
        let parts_width: f32 = parts
            .iter()
            .map(|p| self.part_width(p, size, digit_h))
            .sum();
        let gaps = parts.len().saturating_sub(1) as f32 * digit_h * FIGURES_PART_GAP;
        let width = parts_width + gaps + 2.0 * pad;
        let left = clock.0 - digit_h * FIGURES_GAP - width;
        let limit = name.map_or(0.0, |n| n.0 + n.2 + digit_h * FIGURES_GAP);
        (left >= limit.max(0.0)).then_some((left, clock.1, width, clock.3))
    }

    /// Draw the figures on their plate (see [`Clock::figures_plate`]): the labels in the name's
    /// colour, the digits as segments (no font for them).
    pub fn draw_figures(&self, pixmap: &mut Pixmap, figures: &Figures, plate: Plate) {
        let (x0, y0, w, h) = plate;
        fill_rect(pixmap, [x0, y0, w, h], plate_colour());
        let image_height = pixmap.height();
        let digit_h = digit_height(image_height);
        let pad = image_height as f32 * STRIP_PAD;
        let size = self.label_size(image_height);
        let top = y0 + pad;
        let scaled = self.font.as_scaled(PxScale::from(size));
        let baseline = top + (digit_h - scaled.height()) / 2.0 + scaled.ascent();
        let mut x = x0 + pad;
        for part in figure_parts(figures) {
            let width = self.part_width(&part, size, digit_h);
            match &part {
                Part::Label(text) => {
                    self.draw_glyphs(pixmap, text, (x, baseline), size, BRAND_TEXT)
                }
                Part::Digits(text) => {
                    for shape in Digital::of_text(text, digit_h)
                        .with_padding(0.0)
                        .shapes(x, top)
                    {
                        let [r, g, b] = if shape.lit { CLOCK_TEXT } else { CLOCK_UNLIT };
                        fill_polygon(pixmap, &shape.corners, Color::from_rgba8(r, g, b, 255));
                    }
                }
            }
            x += width + digit_h * FIGURES_PART_GAP;
        }
    }
}

/// One part of the figures' line: a label (drawn with the font, in the name's colour) or
/// digits (drawn as segments).
enum Part {
    Label(&'static str),
    Digits(String),
}

/// The parts of the figures, in order: `jobs 3132 charge 48 %`. A median that is not there
/// shows as two dashes.
fn figure_parts(figures: &Figures) -> Vec<Part> {
    vec![
        Part::Label("jobs"),
        Part::Digits(figures.jobs_done.to_string()),
        Part::Label("charge"),
        Part::Digits(
            figures
                .median_charge
                .map_or_else(|| "--".to_string(), |c| format!("{c:.0}")),
        ),
        Part::Label("%"),
    ]
}

/// The room between the parts of the figures, and between them and the clock, as shares of
/// the digit height.
const FIGURES_PART_GAP: f32 = 0.35;
const FIGURES_GAP: f32 = 0.6;

// The digital clock. Its shapes are measured from the reference image (variant B of the
// preview the user chose). All lengths are in digit heights: a digit is `DIGIT_WIDTH`
// wide and 1 high, and its origin is the top-left corner.

/// The width of a digit.
const DIGIT_WIDTH: f32 = 0.60;
/// The thickness of a segment.
const SEGMENT_THICKNESS: f32 = 0.11;
/// Each side of a corner of a segment is cut back by this much (the diagonal cut).
const CORNER_CUT: f32 = 0.020;
/// The small offset of the middle segment and of the uprights at their junction.
const JOINT: f32 = 0.006;
/// The offset that closes the junction of the upper uprights and the middle segment.
const JOINT_OFFSET: f32 = 0.029;
/// The room between two digits.
const DIGIT_SPACE: f32 = 0.23;
/// The room between a colon and a digit, on each side of the colon.
const COLON_SPACE: f32 = 0.15;
/// The text of a time that is not a time (see [`digital_text`]).
const NO_TIME: &str = "--:--:--";

/// The text of the digital clock for a simulated time: `hh:mm:ss`, two digits each,
/// whole seconds (a second shows once it has fully passed). The hour field grows beyond
/// 99 hours. A time that is negative, not a number or infinite shows as `--:--:--`.
pub fn digital_text(seconds: f64) -> String {
    if !seconds.is_finite() || seconds < 0.0 {
        return NO_TIME.to_string();
    }
    // (a time too large for a u64 saturates: a huge hour field, not a panic)
    let total = seconds.floor() as u64;
    format!(
        "{:02}:{:02}:{:02}",
        total / 3600,
        (total / 60) % 60,
        total % 60
    )
}

/// The lit segments of a character, in the order a (top), b (top right), c (bottom
/// right), d (bottom), e (bottom left), f (top left), g (middle). A digit has the
/// segments of the seven-segment display; `-` is the middle segment alone; any other
/// character has none.
pub fn segments(c: char) -> [bool; 7] {
    match c {
        '0' => [true, true, true, true, true, true, false],
        '1' => [false, true, true, false, false, false, false],
        '2' => [true, true, false, true, true, false, true],
        '3' => [true, true, true, true, false, false, true],
        '4' => [false, true, true, false, false, true, true],
        '5' => [true, false, true, true, false, true, true],
        '6' => [true, false, true, true, true, true, true],
        '7' => [true, true, true, false, false, false, false],
        '8' => [true; 7],
        '9' => [true, true, true, true, false, true, true],
        '-' => [false, false, false, false, false, false, true],
        _ => [false; 7],
    }
}

/// One part of the digital clock: a polygon (its corners `[x, y]` in pixels, in order)
/// and whether it is lit (drawn in [`CLOCK_TEXT`]) or not (drawn in [`CLOCK_UNLIT`]).
#[derive(Debug, Clone, PartialEq)]
pub struct ClockShape {
    pub corners: Vec<[f32; 2]>,
    pub lit: bool,
}

/// The seven segments of a digit, in digit heights from its top-left corner, in the order
/// a, b, c, d, e, f, g.
fn unit_segments() -> [Vec<[f32; 2]>; 7] {
    let (w, t, d, e, k, m) = (
        DIGIT_WIDTH,
        SEGMENT_THICKNESS,
        CORNER_CUT,
        JOINT,
        JOINT_OFFSET,
        0.5,
    );
    let tip = [t / 2.0 - (k - e) / 2.0, m - (k + e) / 2.0];
    let a = vec![[d, 0.0], [w - d, 0.0], [w - t - d, t], [t + d, t]];
    let f = vec![
        [0.0, d],
        [t, t + d],
        [t, m - t / 2.0 - k],
        tip,
        [0.0, tip[1] - tip[0]],
    ];
    let g = vec![
        [t / 2.0 + e, m],
        [t + e, m - t / 2.0],
        [w - t - e, m - t / 2.0],
        [w - t / 2.0 - e, m],
        [w - t - e, m + t / 2.0],
        [t + e, m + t / 2.0],
    ];
    let mirror_x = |p: &[[f32; 2]]| p.iter().map(|&[x, y]| [w - x, y]).collect::<Vec<_>>();
    let mirror_y = |p: &[[f32; 2]]| p.iter().map(|&[x, y]| [x, 1.0 - y]).collect::<Vec<_>>();
    [
        a.clone(),
        mirror_x(&f),
        mirror_x(&mirror_y(&f)),
        mirror_y(&a),
        mirror_y(&f),
        f,
        g,
    ]
}

/// The width of a character's cell, in digit heights.
fn cell_width(c: char) -> f32 {
    if c == ':' {
        SEGMENT_THICKNESS
    } else {
        DIGIT_WIDTH
    }
}

/// The left edge of each character, in digit heights from the left of the first one. The
/// room after a character is a colon's room when it is or is next to a colon, else the
/// room between digits.
fn char_starts(chars: &[char]) -> Vec<f32> {
    let mut starts = Vec::with_capacity(chars.len());
    let mut x = 0.0;
    for (i, &c) in chars.iter().enumerate() {
        starts.push(x);
        let next_is_colon = chars.get(i + 1) == Some(&':');
        let room = if c == ':' || next_is_colon {
            COLON_SPACE
        } else {
            DIGIT_SPACE
        };
        x += cell_width(c) + room;
    }
    starts
}

/// The digital clock of a time, with its digits this many pixels high.
#[derive(Debug, Clone, PartialEq)]
pub struct Digital {
    text: String,
    height: f32,
    /// The room between the digits and the edge of the plate, pixels.
    pad: f32,
}

impl Digital {
    /// The clock of `seconds`, with digits `height` pixels high.
    pub fn new(seconds: f64, height: f32) -> Digital {
        Digital::of_text(&digital_text(seconds), height)
    }

    /// The clock of an arbitrary text, with digits `height` pixels high: the digits `0` to
    /// `9`, `-` and `:` are drawn, any other character is a blank.
    pub fn of_text(text: &str, height: f32) -> Digital {
        let height = height.max(1.0);
        Digital {
            text: text.to_string(),
            height,
            pad: height * PADDING,
        }
    }

    /// This clock with a plate padding of `pad` pixels (instead of the padding of the words
    /// clock).
    pub fn with_padding(mut self, pad: f32) -> Digital {
        self.pad = pad.max(0.0);
        self
    }

    /// The text, `hh:mm:ss`.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The plate around the text, `(width, height)` in pixels, with the padding of the
    /// words clock.
    pub fn plate_size(&self) -> (f32, f32) {
        let chars: Vec<char> = self.text.chars().collect();
        let text_width = match (char_starts(&chars).last(), chars.last()) {
            (Some(&start), Some(&c)) => (start + cell_width(c)) * self.height,
            _ => 0.0,
        };
        (text_width + 2.0 * self.pad, self.height + 2.0 * self.pad)
    }

    /// The parts of the text for a plate whose top-left corner is at `(x, y)`: every
    /// segment of every digit, lit or not (so that the unlit ones show), and a colon as two
    /// squares. A colon's squares are lit.
    pub fn shapes(&self, x: f32, y: f32) -> Vec<ClockShape> {
        let h = self.height;
        let (origin_x, origin_y) = (x + self.pad, y + self.pad);
        let unit = unit_segments();
        let chars: Vec<char> = self.text.chars().collect();
        let starts = char_starts(&chars);
        let mut out = Vec::new();
        for (&c, start) in chars.iter().zip(starts) {
            let left = origin_x + start * h;
            if c == ':' {
                let t = SEGMENT_THICKNESS * h;
                for at in [1.0 / 3.0, 2.0 / 3.0] {
                    let top = origin_y + (at - SEGMENT_THICKNESS / 2.0) * h;
                    out.push(ClockShape {
                        corners: vec![
                            [left, top],
                            [left + t, top],
                            [left + t, top + t],
                            [left, top + t],
                        ],
                        lit: true,
                    });
                }
            } else {
                let lit = segments(c);
                for (k, segment) in unit.iter().enumerate() {
                    out.push(ClockShape {
                        corners: segment
                            .iter()
                            .map(|&[px, py]| [left + px * h, origin_y + py * h])
                            .collect(),
                        lit: lit[k],
                    });
                }
            }
        }
        out
    }

    /// Draw the clock on `pixmap` with its plate's top-left corner at `(x, y)`.
    pub fn draw(&self, pixmap: &mut Pixmap, (x, y): (f32, f32)) {
        let (w, h) = self.plate_size();
        fill_rect(pixmap, [x, y, w, h], plate_colour());
        for shape in self.shapes(x, y) {
            let [r, g, b] = if shape.lit { CLOCK_TEXT } else { CLOCK_UNLIT };
            fill_polygon(pixmap, &shape.corners, Color::from_rgba8(r, g, b, 255));
        }
    }
}

/// A plate `(x, y, width, height)` in pixels.
pub type Plate = (f32, f32, f32, f32);

/// Whether two plates share any area.
pub(crate) fn overlaps(a: Plate, b: Plate) -> bool {
    a.0 < b.0 + b.2 && b.0 < a.0 + a.2 && a.1 < b.1 + b.3 && b.1 < a.1 + a.3
}

/// The height of the digits of the clock and of the figures in an image of this height,
/// pixels (at least one pixel): 1.3 times the height of the capitals of the labels (about
/// 0.73 of the name's text size).
fn digit_height(image_height: u32) -> f32 {
    (image_height as f32 * DIGIT_SHARE).max(1.0)
}

/// The digits' height as a share of the image height (see [`digit_height`]).
const DIGIT_SHARE: f32 = 1.3 * 0.73 * BRAND_SIZE;

/// The bottom strip of the digital layout, shares of the image height. The plain fit of the
/// map leaves 5 % of the height below the content; the clock and the name stay in that
/// strip, their plates with the margin from the bottom, the corner margin and the padding
/// all together reaching no more than `STRIP` from the bottom.
const STRIP: f32 = 0.045;
/// The margin of the digital clock and of the name from the corners (the right, the left
/// and the bottom), share of the image height.
const STRIP_MARGIN: f32 = 0.004;
/// The padding of the plates of the digital clock and of the name, share of the image
/// height.
const STRIP_PAD: f32 = 0.003;

/// The digital clock of `seconds` in an image of this size, and the top-left corner of its
/// plate: in the bottom right corner, its right edge and its bottom at the margin, inside
/// the bottom strip.
pub fn digital_in_image(
    seconds: f64,
    image_width: u32,
    image_height: u32,
) -> (Digital, (f32, f32)) {
    let (width, height) = (image_width as f32, image_height as f32);
    let margin = height * STRIP_MARGIN;
    let digital =
        Digital::new(seconds, digit_height(image_height)).with_padding(height * STRIP_PAD);
    let (w, h) = digital.plate_size();
    (digital, (width - margin - w, height - margin - h))
}

/// The colour of the plate behind the clock's text.
fn plate_colour() -> Color {
    let [r, g, b] = palette::BACKGROUND;
    Color::from_rgba8(r, g, b, CLOCK_PLATE_ALPHA)
}

/// Fill the polygon with the corners `points` (pixels, in order) with `colour`.
fn fill_polygon(pixmap: &mut Pixmap, points: &[[f32; 2]], colour: Color) {
    let mut builder = PathBuilder::new();
    let mut corners = points.iter();
    if let Some([x, y]) = corners.next() {
        builder.move_to(*x, *y);
    }
    for [x, y] in corners {
        builder.line_to(*x, *y);
    }
    builder.close();
    if let Some(path) = builder.finish() {
        let mut paint = Paint::default();
        paint.set_color(colour);
        pixmap.fill_path(
            &path,
            &paint,
            FillRule::Winding,
            Transform::identity(),
            None,
        );
    }
}

/// Fill the rectangle `[x, y, width, height]` (pixels) with `colour`.
fn fill_rect(pixmap: &mut Pixmap, [x, y, w, h]: [f32; 4], colour: Color) {
    if let Some(rect) = Rect::from_xywh(x, y, w, h) {
        let mut paint = Paint::default();
        paint.set_color(colour);
        pixmap.fill_path(
            &PathBuilder::from_rect(rect),
            &paint,
            FillRule::Winding,
            Transform::identity(),
            None,
        );
    }
}

/// Put `colour` over the pixel (opaque pictures only: the alpha stays 255).
fn blend(pixmap: &mut Pixmap, x: i64, y: i64, colour: Rgb, coverage: f32) {
    if x < 0 || y < 0 || x >= pixmap.width() as i64 || y >= pixmap.height() as i64 {
        return;
    }
    let coverage = coverage.clamp(0.0, 1.0);
    let width = pixmap.width() as usize;
    let pixel = &mut pixmap.pixels_mut()[y as usize * width + x as usize];
    let mix =
        |old: u8, new: u8| (old as f32 * (1.0 - coverage) + new as f32 * coverage).round() as u8;
    if let Some(p) = PremultipliedColorU8::from_rgba(
        mix(pixel.red(), colour[0]),
        mix(pixel.green(), colour[1]),
        mix(pixel.blue(), colour[2]),
        255,
    ) {
        *pixel = p;
    }
}
