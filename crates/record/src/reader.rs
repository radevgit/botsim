//! Reading a recording.

use std::fmt;
use std::io::{self, BufRead};
use std::sync::Arc;

use serde::Deserialize;

use crate::{
    FORMAT_VERSION, LayoutLine, ObstacleLine, ObstacleRecord, PeopleLine, SnapshotLine,
    StatusRecord,
};

#[derive(Debug)]
pub enum ReadError {
    Io(io::Error),
    /// The file has no line at all.
    Empty,
    /// A line is not valid JSON of the expected kind.
    Line {
        line: usize,
        message: String,
    },
    /// Line 1 is not a layout line.
    NotALayout {
        line: usize,
    },
    /// The recording was written with another format version.
    UnsupportedVersion {
        found: u32,
        supported: u32,
    },
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReadError::Io(e) => write!(f, "read error: {e}"),
            ReadError::Empty => write!(f, "the recording is empty"),
            ReadError::Line { line, message } => write!(f, "line {line}: {message}"),
            ReadError::NotALayout { line } => {
                write!(f, "line {line}: the first line must be the layout")
            }
            ReadError::UnsupportedVersion { found, supported } => write!(
                f,
                "recording format version {found} is not supported (this reader: {supported})"
            ),
        }
    }
}

impl std::error::Error for ReadError {}

/// What is read first from line 1, before the rest of the line is understood.
#[derive(Deserialize)]
struct Header {
    #[serde(rename = "type")]
    kind: String,
    version: Option<u32>,
}

/// A recording read line by line: the layout is read when the reader is opened,
/// the snapshots come as an iterator. Blank lines are skipped.
pub struct Reader<R: BufRead> {
    lines: io::Lines<R>,
    line_no: usize,
    layout: LayoutLine,
    obstacles: Vec<ObstacleRecord>,
    people: Vec<PeopleLine>,
}

impl<R: BufRead> Reader<R> {
    /// Read and check line 1.
    pub fn new(input: R) -> Result<Reader<R>, ReadError> {
        let mut lines = input.lines();
        let mut line = 0;
        let first = next_line(&mut lines, &mut line)?.ok_or(ReadError::Empty)?;
        let header: Header = parse(&first, line)?;
        if header.kind != "layout" {
            return Err(ReadError::NotALayout { line });
        }
        let found = header.version.ok_or_else(|| ReadError::Line {
            line,
            message: "missing field `version`".into(),
        })?;
        if found != FORMAT_VERSION {
            return Err(ReadError::UnsupportedVersion {
                found,
                supported: FORMAT_VERSION,
            });
        }
        Ok(Reader {
            lines,
            line_no: line,
            layout: parse(&first, line)?,
            obstacles: Vec::new(),
            people: Vec::new(),
        })
    }

    pub fn layout(&self) -> &LayoutLine {
        &self.layout
    }

    /// The obstacles of the lines read so far.
    pub fn obstacles(&self) -> &[ObstacleRecord] {
        &self.obstacles
    }

    /// The snapshot on `text`; `Ok(None)` if it is a line of an obstacle or of the
    /// people, which is kept.
    fn snapshot(&mut self, text: &str) -> Result<Option<SnapshotLine>, serde_json::Error> {
        match serde_json::from_str::<SnapshotLine>(text) {
            Ok(snapshot) => Ok(Some(snapshot)),
            Err(e) => match serde_json::from_str::<ObstacleLine>(text) {
                Ok(line) => {
                    ObstacleRecord::take(&mut self.obstacles, line);
                    Ok(None)
                }
                Err(_) => match serde_json::from_str::<PeopleLine>(text) {
                    Ok(line) => {
                        self.people.push(line);
                        Ok(None)
                    }
                    Err(_) => Err(e),
                },
            },
        }
    }
}

/// The next line that is not blank, counting lines in `line_no`.
fn next_line<R: BufRead>(
    lines: &mut io::Lines<R>,
    line_no: &mut usize,
) -> Result<Option<String>, ReadError> {
    for line in lines.by_ref() {
        *line_no += 1;
        let line = line.map_err(ReadError::Io)?;
        if !line.trim().is_empty() {
            return Ok(Some(line));
        }
    }
    Ok(None)
}

impl<R: BufRead> Iterator for Reader<R> {
    type Item = Result<SnapshotLine, ReadError>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let text = match next_line(&mut self.lines, &mut self.line_no) {
                Ok(Some(text)) => text,
                Ok(None) => return None,
                Err(e) => return Some(Err(e)),
            };
            match self.snapshot(&text) {
                Ok(Some(snapshot)) => return Some(Ok(snapshot)),
                Ok(None) => {}
                Err(e) => {
                    return Some(Err(ReadError::Line {
                        line: self.line_no,
                        message: e.to_string(),
                    }));
                }
            }
        }
    }
}

fn parse<'a, T: Deserialize<'a>>(text: &'a str, line: usize) -> Result<T, ReadError> {
    serde_json::from_str(text).map_err(|e| ReadError::Line {
        line,
        message: e.to_string(),
    })
}

/// A whole recording in memory.
#[derive(Debug, Clone, PartialEq)]
pub struct Recording {
    pub layout: LayoutLine,
    pub snapshots: Vec<SnapshotLine>,
    /// The obstacles and when they were there; empty without obstacles.
    pub obstacles: Vec<ObstacleRecord>,
    /// Where the people were, in the order of the lines (see [`crate::people_at`]);
    /// empty without people. Shared, as a renderer keeps it.
    pub people: Arc<Vec<PeopleLine>>,
}

/// A snapshot of a recording made before V4 writes `Idle` for a charging robot, and the
/// robot carries the `charging` flag (V5). Such a robot is read as `Charging`, as a V4
/// snapshot writes it. Other robots, and a robot already written as `Charging`, are not
/// changed. This is the one place where the old flag is read.
fn with_charging_status(snapshot: &mut SnapshotLine) {
    for robot in &mut snapshot.robots {
        if robot.status == StatusRecord::Idle && robot.charging {
            robot.status = StatusRecord::Charging;
        }
    }
}

/// Read a whole recording.
pub fn read_recording<R: BufRead>(input: R) -> Result<Recording, ReadError> {
    let mut reader = Reader::new(input)?;
    let layout = reader.layout.clone();
    let mut snapshots = reader.by_ref().collect::<Result<Vec<_>, _>>()?;
    for snapshot in &mut snapshots {
        with_charging_status(snapshot);
    }
    let obstacles = reader.obstacles;
    let people = Arc::new(reader.people);
    Ok(Recording {
        layout,
        snapshots,
        obstacles,
        people,
    })
}

/// Read a recording of a run that may have been stopped while it was written: if the
/// **last** line is cut off (the file ends in the middle of it), that line is left out
/// and the result says so (`true`). Any other bad line is an error, as in
/// [`read_recording`]; so is a last line that is complete but wrong.
pub fn read_recording_partial<R: BufRead>(input: R) -> Result<(Recording, bool), ReadError> {
    let mut reader = Reader::new(input)?;
    let layout = reader.layout.clone();
    let mut snapshots = Vec::new();
    let mut cut = false;
    while let Some(text) = next_line(&mut reader.lines, &mut reader.line_no)? {
        match reader.snapshot(&text) {
            Ok(Some(mut snapshot)) => {
                with_charging_status(&mut snapshot);
                snapshots.push(snapshot);
            }
            Ok(None) => {}
            Err(e) => {
                let bad = ReadError::Line {
                    line: reader.line_no,
                    message: e.to_string(),
                };
                // a line that ends too early is the end of a stopped run, if nothing
                // follows it
                let is_last = next_line(&mut reader.lines, &mut reader.line_no)?.is_none();
                if e.is_eof() && is_last {
                    cut = true;
                    break;
                }
                return Err(bad);
            }
        }
    }
    let obstacles = reader.obstacles;
    let people = Arc::new(reader.people);
    Ok((
        Recording {
            layout,
            snapshots,
            obstacles,
            people,
        },
        cut,
    ))
}
