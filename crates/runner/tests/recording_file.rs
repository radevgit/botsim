//! Writing a run to a file and reading it back.

#[path = "recording/common.rs"]
mod common;

use std::cell::RefCell;
use std::fs::File;
use std::io::BufReader;
use std::rc::Rc;

use botsim::recorder::{Recorder, snapshot_line};
use botsim_model::graph::Graph;
use botsim_record::{
    FORMAT_VERSION, LayoutLine, MAGIC, ReadError, Reader, SnapshotLine, Writer, read_recording,
    read_recording_partial,
};
use botsim_sim::observer::{Observer, Snapshot};

/// Sees the same run as the recorder, so the test can compare the two.
#[derive(Debug)]
struct Collect(Rc<RefCell<Vec<Snapshot>>>);

impl Observer for Collect {
    fn on_layout(&mut self, _: &Graph) {}
    fn on_step(&mut self, s: &Snapshot) {
        self.0.borrow_mut().push(s.clone());
    }
}

/// Two observers are not possible on one world, so run it twice: the run is
/// deterministic, and the second run is the one that is recorded.
fn run_collected(steps: usize, interval: f64) -> Vec<Snapshot> {
    let mut w = common::corridor_world();
    let log = Rc::new(RefCell::new(Vec::new()));
    w.set_observer_at(Box::new(Collect(log.clone())), interval)
        .unwrap();
    for _ in 0..steps {
        w.step();
    }
    log.borrow().clone()
}

fn run_recorded(path: &std::path::Path, steps: usize, interval: f64) {
    let mut w = common::corridor_world();
    let (recorder, handle) = Recorder::new(File::create(path).unwrap());
    w.set_observer_at(Box::new(recorder), interval).unwrap();
    for _ in 0..steps {
        w.step();
    }
    handle.finish().unwrap();
}

fn tmp(name: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name)
}

#[test]
fn a_recorded_run_reads_back_the_same() {
    let path = tmp("run.botrec");
    run_recorded(&path, 400, 0.5);
    let expected = run_collected(400, 0.5);
    assert!(expected.len() > 10 && expected.len() < 400, "interval used");

    let rec = read_recording(BufReader::new(File::open(&path).unwrap())).unwrap();
    assert_eq!(
        rec.layout,
        LayoutLine::from_graph(&common::corridor_graph())
    );
    assert_eq!(rec.layout.version, FORMAT_VERSION);
    let lines: Vec<SnapshotLine> = expected.iter().map(snapshot_line).collect();
    assert_eq!(rec.snapshots, lines);

    let bytes = std::fs::read(&path).unwrap();
    assert!(bytes.starts_with(MAGIC));
    assert_eq!(u32::from(bytes[MAGIC.len()]), FORMAT_VERSION);
}

#[test]
fn the_same_run_gives_the_same_file() {
    let (a, b) = (tmp("same_a.botrec"), tmp("same_b.botrec"));
    run_recorded(&a, 200, 0.1);
    run_recorded(&b, 200, 0.1);
    assert_eq!(std::fs::read(&a).unwrap(), std::fs::read(&b).unwrap());
}

#[test]
fn the_reader_streams_the_snapshots() {
    let path = tmp("stream.botrec");
    run_recorded(&path, 100, 0.1);
    let mut reader = Reader::new(BufReader::new(File::open(&path).unwrap())).unwrap();
    assert_eq!(reader.layout().nodes.len(), 3);
    let first = reader.next().unwrap().unwrap();
    assert!(first.time > 0.0);
    // 100 steps of 0.05 s, a snapshot every 0.1 s: 50 in all, 49 after the first
    assert_eq!(reader.count(), 49);
}

/// The layout of the corridor alone, and then `snapshots` of a run in it.
fn written(snapshots: &[Snapshot]) -> Vec<u8> {
    let layout = LayoutLine::from_graph(&common::corridor_graph());
    let mut writer = Writer::new(Vec::new(), &layout).unwrap();
    for s in snapshots {
        writer.snapshot(snapshot_line(s)).unwrap();
    }
    writer.into_inner().unwrap()
}

#[test]
fn a_stopped_run_is_read_up_to_the_cut_off_record() {
    let snapshots = run_collected(100, 0.5);
    let two = written(&snapshots[..2]);
    let three = written(&snapshots[..3]);
    // whole file: nothing cut off
    let (rec, cut) = read_recording_partial(two.as_slice()).unwrap();
    assert_eq!((rec.snapshots.len(), cut), (2, false));
    // the file ends inside the third snapshot, at every byte of it
    for end in two.len() + 1..three.len() {
        let (rec, cut) = read_recording_partial(&three[..end]).unwrap();
        assert_eq!((rec.snapshots.len(), cut), (2, true), "cut at {end}");
        // the whole-file reader stays strict
        assert!(read_recording(&three[..end]).is_err(), "cut at {end}");
    }
}

fn read_bytes(bytes: &[u8]) -> Result<botsim_record::Recording, ReadError> {
    read_recording(bytes)
}

#[test]
fn the_reader_rejects_bad_files() {
    let layout = written(&[]);
    let header = MAGIC.len() + 1;
    // a layout only is a valid recording of zero snapshots
    assert!(read_bytes(&layout).unwrap().snapshots.is_empty());
    assert!(matches!(read_bytes(b""), Err(ReadError::Empty)));
    assert!(matches!(
        read_bytes(&layout[..header]),
        Err(ReadError::Empty)
    ));
    assert!(matches!(
        read_bytes(br#"{"type":"layout","version":1}"#),
        Err(ReadError::OldFormat)
    ));
    assert!(matches!(
        read_bytes(b"not a recording"),
        Err(ReadError::NotARecording)
    ));
    let mut newer = layout.clone();
    newer[MAGIC.len()] = 9;
    assert!(matches!(
        read_bytes(&newer),
        Err(ReadError::UnsupportedVersion {
            found: 9,
            supported: 2
        })
    ));
    // a first record that is not the layout
    let mut other = layout.clone();
    other[header] = 6;
    assert!(matches!(read_bytes(&other), Err(ReadError::NotALayout)));
    // a record of an unknown kind, and one that is too short for its kind
    for record in [[99, 0, 0, 0, 0], [6, 0, 0, 0, 0], [5, 0, 0, 0, 0]] {
        let bytes = [layout.as_slice(), &record].concat();
        assert!(
            matches!(read_bytes(&bytes), Err(ReadError::Record { record: 2, .. })),
            "{record:?}"
        );
    }
    // a length far past the end asks for no memory: the record is cut off
    let bytes = [layout.as_slice(), &[6, 255, 255, 255, 255]].concat();
    assert!(read_recording_partial(bytes.as_slice()).unwrap().1);
}

#[test]
fn no_damaged_byte_makes_the_reader_panic() {
    let bytes = written(&run_collected(100, 0.5));
    for i in 0..bytes.len() {
        for value in [0, 1, 127, 255] {
            let mut damaged = bytes.clone();
            damaged[i] = value;
            // (an error or a different recording: either is fine)
            let _ = read_recording_partial(damaged.as_slice());
        }
    }
}

#[test]
fn the_geometry_is_in_the_layout_of_the_file() {
    let geometry = botsim_record::GeometryFile::from_json_str(&common::read(
        "corridor/corridor_deadlock.geometry.json",
    ))
    .unwrap();
    let path = tmp("geometry.botrec");
    let mut w = common::corridor_world();
    let (recorder, handle) =
        Recorder::with_geometry(File::create(&path).unwrap(), geometry.clone());
    w.set_observer_at(Box::new(recorder), 0.5).unwrap();
    for _ in 0..100 {
        w.step();
    }
    handle.finish().unwrap();

    let rec = read_recording(BufReader::new(File::open(&path).unwrap())).unwrap();
    assert_eq!(
        rec.layout.geometry,
        geometry.resolve(&rec.layout.maps).unwrap()
    );
    assert_eq!(rec.layout.geometry.len(), 9);
    assert_eq!(rec.snapshots.len(), 10);
}

#[test]
fn geometry_on_an_unknown_map_writes_nothing_and_finish_reports_it() {
    let geometry = botsim_record::GeometryFile::from_json_str(
        r#"{"version":1,"shapes":[{"id":"w","mapId":"Nope","kind":"wall","shape":"polyline",
            "vertices":[{"x":0,"y":0},{"x":1,"y":0}]}]}"#,
    )
    .unwrap();
    let path = tmp("bad_geometry.botrec");
    let mut w = common::corridor_world();
    let (recorder, handle) = Recorder::with_geometry(File::create(&path).unwrap(), geometry);
    w.set_observer(Box::new(recorder));
    for _ in 0..10 {
        w.step();
    }
    let err = handle.finish().unwrap_err();
    assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
    assert_eq!(
        err.to_string(),
        "geometry 'w': the layout has no map 'Nope'"
    );
    assert_eq!(std::fs::read(&path).unwrap(), b"", "nothing written");
}

/// A writer that fails, to see the error come out of `finish`.
struct Failing;

impl std::io::Write for Failing {
    fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
        Err(std::io::Error::other("disk full"))
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Err(std::io::Error::other("disk full"))
    }
}

#[test]
fn a_write_error_is_reported_by_finish() {
    let mut w = common::corridor_world();
    let (recorder, handle) = Recorder::new(Failing);
    w.set_observer(Box::new(recorder));
    for _ in 0..2000 {
        w.step(); // more than the buffer holds, so the failing writer is hit
    }
    let err = handle.finish().unwrap_err();
    assert_eq!(err.to_string(), "disk full");
}
