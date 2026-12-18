//! The depth look of a picture (`depth = true` in the movie file): the view stays straight
//! from above; soft low shadows and a bevel on the edges only suggest height. The light is
//! parallel and comes from the upper left.

use botsim_record::GeometryKind;
use tiny_skia::{FillRule, LineCap, LineJoin, Paint, Path, PathBuilder, Pixmap, Stroke, Transform};

use crate::palette::Rgb;

/// How far the shadow of a robot reaches, metres.
pub(crate) const ROBOT_HEIGHT: f64 = 0.3;
/// Corner radius of a robot's body, metres.
pub(crate) const ROBOT_CORNER: f64 = 0.18;
/// Corner radius of a raised shape, metres.
pub(crate) const SHAPE_CORNER: f64 = 0.12;
/// Width of the lit and of the dark edge, metres.
pub(crate) const BEVEL: f64 = 0.12;
/// How soft a shadow's edge is (the standard deviation of its blur), metres.
pub(crate) const BLUR: f64 = 0.14;

const SHADOW: Rgb = [0x3C, 0x42, 0x54];
/// The opacity of a shadow (of 255).
const SHADOW_ALPHA: u32 = 50;
/// The opacity of the lit edge and of the dark edge (of 255).
const LIGHT_ALPHA: u32 = 115;
const DARK_ALPHA: u32 = 56;
/// The softness of a bevel's inner side, as a share of its width.
const BEVEL_BLUR: f32 = 0.3;

/// How far the shadow of a shape of this kind reaches, metres; `None` for a kind that lies
/// flat on the floor.
pub(crate) fn height(kind: GeometryKind) -> Option<f64> {
    match kind {
        GeometryKind::Wall => Some(0.25),
        GeometryKind::Rack => Some(0.2),
        GeometryKind::Shelf => Some(0.15),
        GeometryKind::Station | GeometryKind::Other | GeometryKind::Image => None,
    }
}

/// A closed polygon through `points` (pixels) with its corners rounded by `radius` pixels
/// (less where a side is short); `None` with fewer than three distinct corners.
pub(crate) fn rounded(points: &[(f32, f32)], radius: f32) -> Option<Path> {
    let mut corners: Vec<(f32, f32)> = points.to_vec();
    corners.dedup();
    if corners.len() > 1 && corners.first() == corners.last() {
        corners.pop();
    }
    let n = corners.len();
    if n < 3 {
        return None;
    }
    // the point `radius` from the corner `a` towards `b`, at most half the side
    let towards = |a: (f32, f32), b: (f32, f32)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let share = (radius / dx.hypot(dy)).min(0.5);
        (a.0 + dx * share, a.1 + dy * share)
    };
    let mut pb = PathBuilder::new();
    for i in 0..n {
        let corner = corners[i];
        let from = towards(corner, corners[(i + n - 1) % n]);
        let to = towards(corner, corners[(i + 1) % n]);
        if i == 0 {
            pb.move_to(from.0, from.1);
        } else {
            pb.line_to(from.0, from.1);
        }
        pb.quad_to(corner.0, corner.1, to.0, to.1);
    }
    pb.close();
    pb.finish()
}

/// A rectangle of pixels of a picture.
#[derive(Clone, Copy)]
struct Patch {
    x: usize,
    y: usize,
    width: usize,
    height: usize,
}

impl Patch {
    /// The pixels of `target` that the box `(left, top, right, bottom)` touches.
    fn of(target: &Pixmap, (left, top, right, bottom): (f32, f32, f32, f32)) -> Option<Patch> {
        let (w, h) = (target.width() as f32, target.height() as f32);
        let (x0, y0) = (left.floor().clamp(0.0, w), top.floor().clamp(0.0, h));
        let (x1, y1) = (right.ceil().clamp(0.0, w), bottom.ceil().clamp(0.0, h));
        (x1 > x0 && y1 > y0).then_some(Patch {
            x: x0 as usize,
            y: y0 as usize,
            width: (x1 - x0) as usize,
            height: (y1 - y0) as usize,
        })
    }

    /// A transparent picture of the size of the patch, and the move from the target's
    /// pixels to its pixels.
    fn mask(&self) -> Option<(Pixmap, Transform)> {
        let mask = Pixmap::new(self.width as u32, self.height as u32)?;
        Some((
            mask,
            Transform::from_translate(-(self.x as f32), -(self.y as f32)),
        ))
    }

    /// Mix `colour` into the target at each pixel of the patch, with the opacity (0 to
    /// 255) that `alpha` gives for it. The target is opaque.
    fn blend(&self, target: &mut Pixmap, colour: Rgb, alpha: impl Fn(usize, usize) -> u32) {
        let stride = target.width() as usize;
        let data = target.data_mut();
        for y in 0..self.height {
            for x in 0..self.width {
                let a = alpha(x, y).min(255);
                if a == 0 {
                    continue;
                }
                let i = 4 * ((self.y + y) * stride + self.x + x);
                for (channel, &c) in data[i..i + 3].iter_mut().zip(&colour) {
                    *channel = ((*channel as u32 * (255 - a) + c as u32 * a + 127) / 255) as u8;
                }
            }
        }
    }
}

fn opaque() -> Paint<'static> {
    let mut paint = Paint::default();
    paint.set_color(tiny_skia::Color::BLACK);
    paint.anti_alias = true;
    paint
}

/// The shadows of one or more shapes, gathered into one mask so that they do not darken
/// each other where they meet, then laid on the picture at once.
pub(crate) struct Shadows {
    patch: Patch,
    mask: Pixmap,
    move_to_mask: Transform,
}

impl Shadows {
    /// Room for shadows anywhere on `target`.
    pub(crate) fn whole(target: &Pixmap) -> Option<Shadows> {
        let all = (0.0, 0.0, target.width() as f32, target.height() as f32);
        Shadows::new(target, all)
    }

    /// Room for the shadow of `path` alone, `reach` pixels long and blurred by `blur`.
    pub(crate) fn around(target: &Pixmap, path: &Path, reach: f32, blur: f32) -> Option<Shadows> {
        let b = path.bounds();
        let pad = 3.0 * blur + 2.0;
        Shadows::new(
            target,
            (
                b.left() - pad,
                b.top() - pad,
                b.right() + reach + pad,
                b.bottom() + reach + pad,
            ),
        )
    }

    fn new(target: &Pixmap, area: (f32, f32, f32, f32)) -> Option<Shadows> {
        let patch = Patch::of(target, area)?;
        let (mask, move_to_mask) = patch.mask()?;
        Some(Shadows {
            patch,
            mask,
            move_to_mask,
        })
    }

    /// The shadow of a shape: `path` swept `reach` pixels down and to the right. With
    /// `line` the path is a line of that width in pixels, not the inside of a polygon.
    pub(crate) fn cast(&mut self, path: &Path, reach: f32, line: Option<f32>) {
        const STEPS: u8 = 4;
        for step in 0..=STEPS {
            let shift = reach * step as f32 / STEPS as f32;
            let place = self.move_to_mask.post_translate(shift, shift);
            match line {
                Some(width) => {
                    let stroke = Stroke {
                        width,
                        line_cap: LineCap::Round,
                        line_join: LineJoin::Round,
                        ..Stroke::default()
                    };
                    self.mask.stroke_path(path, &opaque(), &stroke, place, None);
                }
                None => self
                    .mask
                    .fill_path(path, &opaque(), FillRule::Winding, place, None),
            }
        }
    }

    /// Blur the gathered shadows by `blur` pixels and lay them on `target`.
    pub(crate) fn lay(self, target: &mut Pixmap, blur: f32) {
        let (width, height) = (self.patch.width, self.patch.height);
        let mut alpha = alpha_of(&self.mask);
        soften(&mut alpha, width, height, blur);
        self.patch.blend(target, SHADOW, |x, y| {
            (alpha[y * width + x] as u32 * SHADOW_ALPHA + 127) / 255
        });
    }
}

/// The lit edge and the dark edge inside `path`, `bevel` pixels wide: light on the sides
/// that face the upper left, darker on those that face the lower right.
pub(crate) fn bevel(target: &mut Pixmap, path: &Path, bevel: f32) {
    let shift = (bevel.round() as usize).max(1);
    let b = path.bounds();
    let Some(patch) = Patch::of(target, (b.left(), b.top(), b.right(), b.bottom())) else {
        return;
    };
    let Some((mut mask, move_to_mask)) = patch.mask() else {
        return;
    };
    mask.fill_path(path, &opaque(), FillRule::Winding, move_to_mask, None);
    let inside = alpha_of(&mask);
    let (width, height) = (patch.width, patch.height);
    let at = |x: usize, y: usize| {
        if x < width && y < height {
            inside[y * width + x]
        } else {
            0
        }
    };
    // the pixels of the shape whose neighbour `shift` pixels towards a side is outside it
    let rim = |upper_left: bool| {
        let mut rim: Vec<u8> = (0..width * height)
            .map(|i| {
                let (x, y) = (i % width, i / width);
                let neighbour = if upper_left {
                    // (a subtraction that wraps is outside the patch)
                    at(x.wrapping_sub(shift), y.wrapping_sub(shift))
                } else {
                    at(x + shift, y + shift)
                };
                inside[i].saturating_sub(neighbour)
            })
            .collect();
        soften(&mut rim, width, height, shift as f32 * BEVEL_BLUR);
        for (r, &m) in rim.iter_mut().zip(&inside) {
            *r = ((*r as u32 * m as u32 + 127) / 255) as u8;
        }
        rim
    };
    for (upper_left, colour, strength) in [
        (true, [0xFF, 0xFF, 0xFF], LIGHT_ALPHA),
        (false, [0x00, 0x00, 0x00], DARK_ALPHA),
    ] {
        let rim = rim(upper_left);
        patch.blend(target, colour, |x, y| {
            (rim[y * width + x] as u32 * strength + 127) / 255
        });
    }
}

fn alpha_of(mask: &Pixmap) -> Vec<u8> {
    mask.pixels().iter().map(|p| p.alpha()).collect()
}

/// Blur a `width` × `height` mask by about `deviation` pixels: three box blurs, which
/// come close to a Gaussian one.
fn soften(mask: &mut [u8], width: usize, height: usize, deviation: f32) {
    // three boxes of width d have the variance (d² − 1) / 4
    let radius = (((4.0 * deviation * deviation + 1.0).sqrt() - 1.0) / 2.0).round() as usize;
    if radius == 0 || width == 0 {
        return;
    }
    let mut line = Vec::with_capacity(width.max(height));
    for _ in 0..3 {
        for row in 0..height {
            box_line(mask, row * width, 1, width, radius, &mut line);
        }
        for column in 0..width {
            box_line(mask, column, width, height, radius, &mut line);
        }
    }
}

/// The mean over `2 × radius + 1` pixels along one line of `length` pixels of the mask,
/// which starts at `first` and goes on in steps of `step`; outside the line is empty.
fn box_line(
    mask: &mut [u8],
    first: usize,
    step: usize,
    length: usize,
    radius: usize,
    line: &mut Vec<u8>,
) {
    line.clear();
    line.extend((0..length).map(|i| mask[first + i * step]));
    let size = 2 * radius as u32 + 1;
    let mut sum: u32 = line.iter().take(radius + 1).map(|&v| v as u32).sum();
    for i in 0..length {
        mask[first + i * step] = ((sum + size / 2) / size) as u8;
        if let Some(&next) = line.get(i + radius + 1) {
            sum += next as u32;
        }
        if i >= radius {
            sum -= line[i - radius] as u32;
        }
    }
}
