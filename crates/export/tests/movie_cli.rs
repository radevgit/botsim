//! The command line with a movie file beside the recording: on, off, missing, bad.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use botsim_export::frame_path;
use botsim_record::{
    EdgeRecord, GeometryFile, LayoutLine, NodeRecord, ReservationRecord, RobotRecord, RouteRecord,
    ShapeRecord, SnapshotLine, StatusRecord,
};

/// The corridor A - B - C with its geometry.
fn layout() -> LayoutLine {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../scenarios/corridor/corridor_deadlock.geometry.json"
    );
    let node = |id: &str, x: f64| NodeRecord {
        id: id.into(),
        map: 0,
        x,
        y: 0.0,
    };
    let edge = |id: &str, start, end| EdgeRecord {
        id: id.into(),
        start,
        end,
        length: 10.0,
        map_transition: false,
        paths: vec![],
        corridors: vec![],
    };
    LayoutLine {
        version: 1,
        maps: vec!["M".into()],
        nodes: vec![node("A", 0.0), node("B", 10.0), node("C", 20.0)],
        edges: vec![
            edge("A-B", 0, 1),
            edge("B-A", 1, 0),
            edge("B-C", 1, 2),
            edge("C-B", 2, 1),
        ],
        geometry: vec![],
        robots: vec![],
        areas: Vec::new(),
        start_unix_ms: None,
    }
    .with_geometry(&GeometryFile::load(Path::new(path)).unwrap())
    .unwrap()
}

/// One robot standing on B, holding B and the edge A-B, a snapshot every 0.5 s to 2 s.
fn snapshots() -> Vec<SnapshotLine> {
    (0..=4)
        .map(|i| SnapshotLine {
            tick: i as u64 * 10,
            time: i as f64 * 0.5,
            robots: vec![RobotRecord {
                id: "ACME/R-1".into(),
                map: 0,
                x: 10.0,
                y: 0.0,
                heading: 0.0,
                shape: ShapeRecord::Rect([0.0, 0.0, 0.6, 0.4]),
                status: StatusRecord::Idle,
                speed: 0.0,
                order: String::new(),
                last_node: None,
                released: RouteRecord::default(),
                planned: RouteRecord::default(),
                charge: None,
                charging: false,
                waiting: None,
            }],
            reservations: vec![ReservationRecord {
                robot: 0,
                nodes: vec![1],
                edges: vec![0],
            }],
            blocking: vec![],
            overlapping: vec![],
            deadlocks: vec![],
            lifts: vec![],
            doors: vec![],
        })
        .collect()
}

fn tmp(name: &str) -> PathBuf {
    Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("movie_cli")
        .join(name)
}

/// The recording `<name>.jsonl` in a folder of its own, with `movie` (if any) written
/// beside it as `<name>.movie.toml`. The folder holds nothing else.
fn recording(name: &str, movie: Option<&str>) -> PathBuf {
    let dir = tmp(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{name}.jsonl"));
    let mut text = serde_json::to_string(&layout()).unwrap();
    for s in snapshots() {
        text.push('\n');
        text.push_str(&serde_json::to_string(&s).unwrap());
    }
    text.push('\n');
    fs::write(&path, text).unwrap();
    if let Some(movie) = movie {
        fs::write(dir.join(format!("{name}.movie.toml")), movie).unwrap();
    }
    path
}

/// Draw the frames of `recording` into `out`: a small picture of the first second.
fn export(recording: &Path, out: &Path) -> Output {
    let _ = fs::remove_dir_all(out);
    Command::new(env!("CARGO_BIN_EXE_botsim-export"))
        .arg(recording)
        .arg(out)
        .args([
            "--size", "320x180", "--fps", "1", "--from", "0", "--to", "0",
        ])
        .output()
        .unwrap()
}

fn frame(out: &Path) -> Vec<u8> {
    fs::read(frame_path(out, 0)).unwrap()
}

#[test]
fn the_digital_clock_is_drawn_when_the_movie_file_says_so_and_no_clock_removes_it() {
    let digital = export(
        &recording("digital", Some("digital_clock = true\n")),
        &tmp("digital_out"),
    );
    assert!(
        digital.status.success(),
        "{}",
        String::from_utf8_lossy(&digital.stderr)
    );
    let words = export(
        &recording("words", Some("digital_clock = false\n")),
        &tmp("words_out"),
    );
    assert!(
        words.status.success(),
        "{}",
        String::from_utf8_lossy(&words.stderr)
    );
    assert_ne!(frame(&tmp("digital_out")), frame(&tmp("words_out")));

    // --no-clock leaves out the digital clock too: the same as no clock at all
    let no_clock = |rec: &Path, out: &Path| {
        let _ = fs::remove_dir_all(out);
        Command::new(env!("CARGO_BIN_EXE_botsim-export"))
            .arg(rec)
            .arg(out)
            .args([
                "--size",
                "320x180",
                "--fps",
                "1",
                "--from",
                "0",
                "--to",
                "0",
                "--no-clock",
            ])
            .output()
            .unwrap()
    };
    let off = no_clock(
        &recording("digital_no_clock", Some("digital_clock = true\n")),
        &tmp("digital_no_clock_out"),
    );
    assert!(
        off.status.success(),
        "{}",
        String::from_utf8_lossy(&off.stderr)
    );
    let plain = no_clock(
        &recording("plain_no_clock", None),
        &tmp("plain_no_clock_out"),
    );
    assert!(
        plain.status.success(),
        "{}",
        String::from_utf8_lossy(&plain.stderr)
    );
    assert_eq!(
        frame(&tmp("digital_no_clock_out")),
        frame(&tmp("plain_no_clock_out"))
    );
}

#[test]
fn the_held_road_is_drawn_when_the_movie_file_says_so() {
    let on = export(&recording("on", Some("held_road = true\n")), &tmp("on_out"));
    assert!(
        on.status.success(),
        "{}",
        String::from_utf8_lossy(&on.stderr)
    );
    let off = export(
        &recording("off", Some("held_road = false\n")),
        &tmp("off_out"),
    );
    assert!(
        off.status.success(),
        "{}",
        String::from_utf8_lossy(&off.stderr)
    );
    assert_ne!(frame(&tmp("on_out")), frame(&tmp("off_out")));
}

#[test]
fn no_file_and_no_key_draw_the_frames_as_before() {
    let plain = export(&recording("missing", None), &tmp("missing_out"));
    assert!(
        plain.status.success(),
        "{}",
        String::from_utf8_lossy(&plain.stderr)
    );
    let no_key = export(
        &recording("no_key", Some("# nothing to say\n")),
        &tmp("no_key_out"),
    );
    assert!(
        no_key.status.success(),
        "{}",
        String::from_utf8_lossy(&no_key.stderr)
    );
    let off = export(
        &recording("off2", Some("held_road = false\n")),
        &tmp("off2_out"),
    );
    assert!(off.status.success());
    // no file, an empty key set and the explicit off are the same picture
    assert_eq!(frame(&tmp("missing_out")), frame(&tmp("off2_out")));
    assert_eq!(frame(&tmp("no_key_out")), frame(&tmp("off2_out")));
}

#[test]
fn bad_movie_files_stop_the_export_with_exit_code_1() {
    let cases = [
        (
            "wrong_type",
            "held_road = 1\n",
            "held_road must be true or false, not an integer",
        ),
        (
            "unknown",
            "held_road = true\nwaits = true\n",
            "unknown key 'waits'",
        ),
        ("syntax", "held_road = \n", "not a valid TOML file"),
    ];
    for (name, text, what) in cases {
        let rec = recording(name, Some(text));
        let out = tmp(&format!("{name}_out"));
        let o = export(&rec, &out);
        assert_eq!(o.status.code(), Some(1), "{name}: {:?}", o.status);
        let err = String::from_utf8_lossy(&o.stderr);
        assert!(err.starts_with("error: "), "{name}: {err}");
        assert!(err.contains(what), "{name}: {err}");
        assert!(err.contains(&format!("{name}.movie.toml")), "{name}: {err}");
        assert!(!out.exists(), "{name}: no frames are written");
    }
}

#[test]
fn a_movie_file_that_cannot_be_read_stops_the_export_with_exit_code_1() {
    let rec = recording("unreadable", None);
    // a folder where the file should be
    fs::create_dir_all(rec.with_file_name("unreadable.movie.toml")).unwrap();
    let out = tmp("unreadable_out");
    let o = export(&rec, &out);
    assert_eq!(o.status.code(), Some(1));
    let err = String::from_utf8_lossy(&o.stderr);
    assert!(err.contains("cannot read"), "{err}");
    assert!(!out.exists());
}
