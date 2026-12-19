//! The digital clock: its text, its digits as segments, and the frames with it.

use botsim_export::{ClockShape, Digital, Renderer, digital_in_image, digital_text, segments};
use botsim_record::{EdgeRecord, LayoutLine, NodeRecord, SnapshotLine};
use tiny_skia::Pixmap;

fn layout() -> LayoutLine {
    let node = |id: &str, x: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0), node("B", 20.0)],
        edges: vec![EdgeRecord {
            id: "A-B".into(),
            start: 0,
            end: 1,
            length: 20.0,
            map_transition: true, // not drawn, so the picture is empty but for the clock
            paths: vec![],
            corridors: vec![],
        }],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

fn at_time(time: f64) -> SnapshotLine {
    SnapshotLine {
        tick: 0,
        time,
        robots: vec![],
        reservations: vec![],
        blocking: vec![],
        overlapping: vec![],
        deadlocks: vec![],
        lifts: vec![],
        doors: vec![],
    }
}

/// The pixels that differ between two pictures of the same size.
fn differing(a: &Pixmap, b: &Pixmap) -> Vec<(u32, u32)> {
    assert_eq!((a.width(), a.height()), (b.width(), b.height()));
    (0..a.height())
        .flat_map(|y| (0..a.width()).map(move |x| (x, y)))
        .filter(|&(x, y)| a.pixel(x, y) != b.pixel(x, y))
        .collect()
}

fn inside(area: (f32, f32, f32, f32), (x, y): (u32, u32)) -> bool {
    let (ax, ay, w, h) = area;
    (x as f32) >= ax - 1.0
        && (x as f32) <= ax + w + 1.0
        && (y as f32) >= ay - 1.0
        && (y as f32) <= ay + h + 1.0
}

/// The lit segments of a character as letters, `a` to `g` in order.
fn lit(c: char) -> String {
    segments(c)
        .iter()
        .zip("abcdefg".chars())
        .filter(|(on, _)| **on)
        .map(|(_, letter)| letter)
        .collect()
}

/// The corners of each shape.
fn corners(shapes: &[ClockShape]) -> Vec<Vec<[f32; 2]>> {
    shapes.iter().map(|s| s.corners.clone()).collect()
}

/// The horizontal extent `(left, right)` of a group of shapes.
fn extent(shapes: &[ClockShape]) -> (f32, f32) {
    let xs = shapes.iter().flat_map(|s| &s.corners).map(|p| p[0]);
    (
        xs.clone().fold(f32::INFINITY, f32::min),
        xs.fold(f32::NEG_INFINITY, f32::max),
    )
}

/// The distance from `p` to the edge from `a` to `b`.
fn distance_to_edge(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
    let (x, y) = (a[0] + t * dx, a[1] + t * dy);
    ((p[0] - x).powi(2) + (p[1] - y).powi(2)).sqrt()
}

/// Whether `p` lies inside the polygon (crossing count).
fn inside_polygon(p: [f32; 2], poly: &[[f32; 2]]) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
        {
            inside = !inside;
        }
    }
    inside
}

/// The smallest distance between two different shapes: a corner of one to an edge of the other.
fn closest_apart(shapes: &[Vec<[f32; 2]>]) -> f32 {
    let mut closest = f32::INFINITY;
    for (i, a) in shapes.iter().enumerate() {
        for b in &shapes[i + 1..] {
            for (corners, edges) in [(a, b), (b, a)] {
                for p in corners {
                    for k in 0..edges.len() {
                        let (u, v) = (edges[k], edges[(k + 1) % edges.len()]);
                        closest = closest.min(distance_to_edge(*p, u, v));
                    }
                }
            }
        }
    }
    closest
}

#[test]
fn the_text_is_hours_minutes_and_whole_seconds() {
    assert_eq!(digital_text(0.0), "00:00:00");
    // a second shows once it has fully passed
    assert_eq!(digital_text(5.9), "00:00:05");
    assert_eq!(digital_text(1865.0), "00:31:05");
    assert_eq!(digital_text(359_999.9), "99:59:59");
    // beyond 99 hours the hour field grows
    assert_eq!(digital_text(360_000.0), "100:00:00");
    assert_eq!(digital_text(1_000_000.0), "277:46:40");
}

#[test]
fn a_time_that_is_not_a_time_shows_dashes_and_does_not_panic() {
    for seconds in [-1.0, -0.5, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(digital_text(seconds), "--:--:--", "{seconds}");
    }
    // a huge time: a long hour field, not a panic
    let huge = digital_text(1e300);
    assert!(huge.len() > 8, "{huge}");
    assert_eq!(huge.matches(':').count(), 2, "{huge}");
    // the drawing of such a time does not panic either
    let _ = Digital::new(f64::NAN, 10.0).shapes(0.0, 0.0);
    let _ = Digital::new(1e300, 10.0).plate_size();
}

#[test]
fn every_digit_has_the_segments_of_a_seven_segment_display() {
    let expected = [
        ('0', "abcdef"),
        ('1', "bc"),
        ('2', "abdeg"),
        ('3', "abcdg"),
        ('4', "bcfg"),
        ('5', "acdfg"),
        ('6', "acdefg"),
        ('7', "abc"),
        ('8', "abcdefg"),
        ('9', "abcdfg"),
        ('-', "g"),
        (':', ""),
    ];
    for (c, letters) in expected {
        assert_eq!(lit(c), letters, "{c:?}");
    }
}

#[test]
fn every_digit_draws_all_seven_segments_lit_or_unlit_inside_the_plate() {
    // 00:00:01: six digits of seven segments each (lit or not), and four colon squares.
    // Lit: five 0s (six each), a 1 (two) and the four squares
    let digital = Digital::new(1.0, 20.0);
    assert_eq!(digital.text(), "00:00:01");
    let shapes = digital.shapes(0.0, 0.0);
    assert_eq!(shapes.len(), 6 * 7 + 4);
    assert_eq!(shapes.iter().filter(|s| s.lit).count(), 5 * 6 + 2 + 4);
    let (w, h) = digital.plate_size();
    for corner in shapes.iter().flat_map(|s| &s.corners) {
        let [x, y] = *corner;
        assert!(x >= 0.0 && y >= 0.0, "{x} {y}");
        assert!(x <= w + 0.01 && y <= h + 0.01, "{x} {y}");
    }
}

#[test]
fn the_dashes_have_only_the_middle_segment_lit() {
    // "--:--:--": six dashes (the middle segment lit, six unlit) and four colon squares
    let shapes = Digital::of_text("--:--:--", 20.0).shapes(0.0, 0.0);
    assert_eq!(shapes.len(), 6 * 7 + 4);
    assert_eq!(shapes.iter().filter(|s| s.lit).count(), 6 + 4);
}

#[test]
fn the_plate_moves_with_its_corner() {
    let digital = Digital::new(1.0, 20.0);
    let at_origin = corners(&digital.shapes(0.0, 0.0));
    let moved = corners(&digital.shapes(7.0, 3.0));
    assert_eq!(at_origin.len(), moved.len());
    for (a, b) in at_origin.iter().zip(&moved) {
        assert_eq!(a.len(), b.len());
        for (p, q) in a.iter().zip(b) {
            assert!((q[0] - p[0] - 7.0).abs() < 1e-4 && (q[1] - p[1] - 3.0).abs() < 1e-4);
        }
    }
}

#[test]
fn the_segments_of_a_digit_do_not_overlap() {
    // all seven segments of an 8 (lit): no corner of one inside another, and they are apart
    let shapes = Digital::of_text("8", 100.0).shapes(0.0, 0.0);
    assert_eq!(shapes.len(), 7);
    let polygons = corners(&shapes);
    for (i, a) in polygons.iter().enumerate() {
        for (j, b) in polygons.iter().enumerate() {
            if i != j {
                for p in a {
                    assert!(
                        !inside_polygon(*p, b),
                        "segment {i} has a corner inside {j}"
                    );
                }
            }
        }
    }
    assert!(closest_apart(&polygons) > 0.0);
}

#[test]
fn neighbouring_segments_meet_across_a_narrow_gap() {
    // 88:88:88 at height 100: every segment of every digit is drawn, so every pair of
    // neighbours meets across the corner cut and the joint; the closest pair is a little
    // over two hundredths of the height apart (the cut, 0.020 h, across its slant)
    let polygons = corners(&Digital::of_text("88:88:88", 100.0).shapes(0.0, 0.0));
    let gap = closest_apart(&polygons);
    assert!(gap > 1.0 && gap < 3.0, "{gap}");
}

#[test]
fn the_same_digit_has_the_same_shape_in_every_place() {
    // the 0 at the start and the 0 at the end of "00:00:00" are the same shape, moved
    let shapes = Digital::of_text("00:00:00", 100.0).shapes(0.0, 0.0);
    let first = &shapes[0..7];
    let last = &shapes[shapes.len() - 7..];
    for (a, b) in first.iter().zip(last) {
        assert_eq!(a.lit, b.lit);
        assert_eq!(a.corners.len(), b.corners.len());
    }
}

#[test]
fn both_colons_have_the_same_room_on_each_side() {
    // "0:0:0": a digit, a colon, a digit, a colon, a digit. The room on each side of a colon
    // is 0.15 of the height, the same on both sides of both colons
    let shapes = Digital::of_text("0:0:0", 100.0).shapes(0.0, 0.0);
    let (d1, c1, d2, c2, d3) = (
        &shapes[0..7],
        &shapes[7..9],
        &shapes[9..16],
        &shapes[16..18],
        &shapes[18..25],
    );
    let (_, d1_right) = extent(d1);
    let (c1_left, c1_right) = extent(c1);
    let (d2_left, d2_right) = extent(d2);
    let (c2_left, c2_right) = extent(c2);
    let (d3_left, _) = extent(d3);
    let rooms = [
        c1_left - d1_right,
        d2_left - c1_right,
        c2_left - d2_right,
        d3_left - c2_right,
    ];
    for room in rooms {
        assert!((room - 15.0).abs() < 1e-2, "{rooms:?}");
    }
}

#[test]
fn a_one_is_on_the_right_of_its_cell_as_on_a_real_display() {
    // the lit segments of a 1 are its two right-hand ones; the cell is not centred
    let shapes = Digital::of_text("1", 100.0).shapes(0.0, 0.0);
    let lit_left = shapes
        .iter()
        .filter(|s| s.lit)
        .flat_map(|s| &s.corners)
        .map(|p| p[0])
        .fold(f32::INFINITY, f32::min);
    // the cell is 0.6 wide and starts at the padding (0.4): the lit segments start past its middle
    assert!(lit_left > 40.0 + 30.0, "{lit_left}");
}

#[test]
fn the_digital_clock_is_drawn_in_its_own_corner_only() {
    let plain = Renderer::new(&layout(), 0, 320, 180).unwrap();
    let digital = Renderer::new(&layout(), 0, 320, 180)
        .unwrap()
        .with_digital_clock(true);
    let area = digital.clock_area(3.0).unwrap();
    let changed = differing(&plain.frame(&at_time(3.0)), &digital.frame(&at_time(3.0)));
    assert!(!changed.is_empty());
    assert!(changed.iter().all(|&p| inside(area, p)));
}

#[test]
fn the_digital_clock_shows_the_time_of_day_where_the_recording_has_a_start() {
    let clock = |layout: &LayoutLine| {
        Renderer::new(layout, 0, 320, 180)
            .unwrap()
            .with_digital_clock(true)
    };
    // a start at 2026-12-12T07:00:00Z: an hour into the run the clock shows 08:00:00,
    // which is what a run without a start shows after eight hours
    let started = clock(&layout().with_start(1_797_058_800_000));
    let plain = clock(&layout());
    let a = started.frame(&at_time(3600.0));
    let area = started.clock_area(3600.0).unwrap();
    let b = plain.frame(&at_time(8.0 * 3600.0));
    assert!(differing(&a, &b).iter().all(|&p| !inside(area, p)));
    let c = plain.frame(&at_time(3600.0));
    assert!(differing(&a, &c).iter().any(|&p| inside(area, p)));
}

#[test]
fn the_digital_clock_needs_no_font_and_follows_the_time_per_second() {
    // no font is asked for: the digits are drawn as shapes
    let digital = Renderer::new(&layout(), 0, 320, 180)
        .unwrap()
        .with_digital_clock(true);
    let at = |t: f64| digital.frame(&at_time(t));
    // the same second: the same picture
    assert!(differing(&at(3.2), &at(3.8)).is_empty());
    // the next second: the digits change, inside the clock's area
    let area = digital.clock_area(3.0).unwrap();
    let changed = differing(&at(3.9), &at(4.0));
    assert!(!changed.is_empty());
    assert!(changed.iter().all(|&p| inside(area, p)));
}

#[test]
fn the_digital_clock_is_off_with_the_clock() {
    let off = Renderer::new(&layout(), 0, 320, 180)
        .unwrap()
        .with_digital_clock(false);
    assert_eq!(off.clock_area(3.0), None);
}

#[test]
fn the_clock_in_an_image_is_in_the_bottom_right_corner() {
    // its right edge and its bottom 0.4 % of the height from the image's right and bottom
    let (digital, (x, y)) = digital_in_image(1865.0, 900, 360);
    assert_eq!(digital.text(), "00:31:05");
    let (w, h) = digital.plate_size();
    let margin = 360.0 * 0.004;
    assert!((x + w - (900.0 - margin)).abs() < 1e-3, "{x} {w}");
    assert!((y + h - (360.0 - margin)).abs() < 1e-3, "{y} {h}");
}

#[test]
fn every_digit_of_the_clock_is_inside_its_plate_at_the_right_edge() {
    // the clock is not cut off at the right (or bottom) edge of the picture
    for (w, h) in [(1920u32, 1080u32), (640, 360)] {
        let (digital, (x, y)) = digital_in_image(86_399.0, w, h);
        let (pw, ph) = digital.plate_size();
        assert!(
            x + pw <= w as f32 && y + ph <= h as f32,
            "{w}x{h}: {x} {y} {pw} {ph}"
        );
        for shape in digital.shapes(x, y) {
            for [px, py] in shape.corners {
                assert!(
                    px >= x && px <= x + pw,
                    "{w}x{h}: corner x {px} outside {x}..{}",
                    x + pw
                );
                assert!(
                    py >= y && py <= y + ph,
                    "{w}x{h}: corner y {py} outside {y}..{}",
                    y + ph
                );
            }
        }
    }
}

/// Whether two plates `(x, y, width, height)` share any area.
fn overlaps(a: (f32, f32, f32, f32), b: (f32, f32, f32, f32)) -> bool {
    a.0 < b.0 + b.2 && b.0 < a.0 + a.2 && a.1 < b.1 + b.3 && b.1 < a.1 + a.3
}

#[test]
fn with_the_digital_clock_the_clock_is_bottom_right_and_the_name_bottom_left() {
    let (w, h) = (1920, 1080);
    let digital = Renderer::new(&layout(), 0, w, h)
        .unwrap()
        .with_digital_clock(true)
        .with_brand(true)
        .unwrap();
    let clock = digital.clock_area(3.0).unwrap();
    let name = digital.name_area(3.0).unwrap();
    let margin = 0.004 * h as f32;
    // the clock: its right edge and its bottom at the margins
    assert!(
        (clock.0 + clock.2 - (w as f32 - margin)).abs() < 1e-2,
        "{clock:?}"
    );
    assert!(
        (clock.1 + clock.3 - (h as f32 - margin)).abs() < 1e-2,
        "{clock:?}"
    );
    // the name: its left edge and its bottom at the margins, in the same strip
    assert!((name.0 - margin).abs() < 1e-2, "{name:?}");
    assert!(
        (name.1 + name.3 - (h as f32 - margin)).abs() < 1e-2,
        "{name:?}"
    );
    // the two do not overlap
    assert!(!overlaps(clock, name));
}

/// The plates drawn at a time: the clock's and the name's, `(x, y, width, height)`.
fn plates_at(renderer: &Renderer, seconds: f64) -> Vec<(f32, f32, f32, f32)> {
    [renderer.clock_area(seconds), renderer.name_area(seconds)]
        .into_iter()
        .flatten()
        .collect()
}

/// The bottom strip of the plain fit: the 5 % of the height below the content, of which the
/// clock and the name keep their plates above 4.5 % from the bottom (with the margins).
const STRIP_FROM_BOTTOM: f32 = 0.045;

/// The sizes of the pictures the layout checks use: a wide, a tall, a small and a large one.
const PICTURES: [(u32, u32); 5] = [(1920, 1080), (640, 160), (160, 640), (160, 90), (120, 60)];

/// The layouts the checks use: a wide one, a tall one, an L whose corners lie on the bottom and
/// the right, and a square.
fn shapes() -> [(&'static str, LayoutLine); 4] {
    [
        ("wide", shaped(&[(0.0, 0.0), (60.0, 0.0), (60.0, 4.0)])),
        ("tall", shaped(&[(0.0, 0.0), (0.0, 60.0), (4.0, 60.0)])),
        (
            "L",
            shaped(&[(0.0, 0.0), (0.0, 20.0), (40.0, 20.0), (40.0, 0.0)]),
        ),
        (
            "square",
            shaped(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]),
        ),
    ]
}

/// A layout with its content in a given shape: nodes `points` on map 0, joined in order.
fn shaped(points: &[(f64, f64)]) -> LayoutLine {
    let nodes: Vec<NodeRecord> = points
        .iter()
        .enumerate()
        .map(|(i, &(x, y))| NodeRecord {
            id: format!("N{i}"),
            map: 0,
            x,
            y,
        })
        .collect();
    let edges: Vec<EdgeRecord> = (1..points.len())
        .map(|i| EdgeRecord {
            id: format!("N{}-N{}", i - 1, i),
            start: i - 1,
            end: i,
            length: 1.0,
            map_transition: false,
            paths: vec![],
            corridors: vec![],
        })
        .collect();
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes,
        edges,
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
}

#[test]
fn the_map_keeps_its_pixels_with_the_clock_and_the_name() {
    // the map is drawn as without the key, so the picture differs from the plain one only
    // inside the clock's and the name's plates
    for (name, layout) in shapes() {
        for (w, h) in PICTURES {
            let plain = Renderer::new(&layout, 0, w, h).unwrap();
            let both = Renderer::new(&layout, 0, w, h)
                .unwrap()
                .with_digital_clock(true)
                .with_brand(true)
                .unwrap();
            for seconds in [0.0, 3_725.0, 359_999.0] {
                let plates = plates_at(&both, seconds);
                assert!(!plates.is_empty(), "{name} {w}x{h}: no plate");
                let snap = at_time(seconds);
                let changed = differing(&plain.frame(&snap), &both.frame(&snap));
                assert!(
                    changed
                        .iter()
                        .all(|&p| plates.iter().any(|&r| inside(r, p))),
                    "{name} {w}x{h} at {seconds} s: the map changed outside the plates"
                );
            }
        }
    }
}

#[test]
fn the_clock_and_the_name_are_in_the_bottom_strip() {
    for (name, layout) in shapes() {
        for (w, h) in PICTURES {
            let both = Renderer::new(&layout, 0, w, h)
                .unwrap()
                .with_digital_clock(true)
                .with_brand(true)
                .unwrap();
            let strip_top = h as f32 * (1.0 - STRIP_FROM_BOTTOM);
            for seconds in [0.0, 359_999.0] {
                for (x, y, pw, ph) in plates_at(&both, seconds) {
                    // inside the picture, and in the bottom strip (a half pixel of slack)
                    assert!(
                        x >= 0.0 && x + pw <= w as f32 + 0.5,
                        "{name} {w}x{h}: {x} {pw}"
                    );
                    assert!(
                        y >= strip_top - 0.5 && y + ph <= h as f32 + 0.5,
                        "{name} {w}x{h} at {seconds} s: plate {y}..{} not in the strip from {strip_top}",
                        y + ph
                    );
                }
            }
        }
    }
}

#[test]
fn the_frame_changes_only_where_the_clock_and_the_name_are() {
    let (w, h) = (1920, 1080);
    let plain = Renderer::new(&layout(), 0, w, h).unwrap();
    let both = Renderer::new(&layout(), 0, w, h)
        .unwrap()
        .with_digital_clock(true)
        .with_brand(true)
        .unwrap();
    let snap = at_time(7.0);
    let changed = differing(&plain.frame(&snap), &both.frame(&snap));
    assert!(!changed.is_empty());
    let clock = both.clock_area(7.0).unwrap();
    let name = both.name_area(7.0).unwrap();
    assert!(changed.iter().all(|&p| inside(clock, p) || inside(name, p)));
}

#[test]
fn the_name_is_left_out_where_it_would_overlap_the_clock_and_never_overlaps_it() {
    // normal sizes keep the name; very small pictures may have to leave it out, but the
    // name and the clock are never drawn over each other
    let sizes = [
        (1920, 1080),
        (320, 180),
        (120, 60),
        (40, 24),
        (24, 14),
        (12, 8),
    ];
    for (w, h) in sizes {
        let both = Renderer::new(&layout(), 0, w, h)
            .unwrap()
            .with_digital_clock(true)
            .with_brand(true)
            .unwrap();
        for seconds in [0.0, 359_999.0, 3_600_000.0] {
            let clock = both.clock_area(seconds).unwrap();
            match both.name_area(seconds) {
                Some(name) => assert!(
                    !overlaps(clock, name),
                    "{w}x{h} at {seconds}: {clock:?} {name:?}"
                ),
                None => assert!(w < 320, "the name is left out at {w}x{h}"),
            }
        }
    }
}

#[test]
fn without_the_digital_clock_the_name_stays_bottom_right() {
    // --no-clock with the key: no clock, so the name stays where it was
    let (w, h) = (1920, 1080);
    let off = Renderer::new(&layout(), 0, w, h)
        .unwrap()
        .with_digital_clock(false)
        .with_brand(true)
        .unwrap();
    let name = off.brand_area().unwrap();
    assert!(name.1 > h as f32 / 2.0, "{name:?}");
    assert_eq!(off.clock_area(3.0), None);
}
