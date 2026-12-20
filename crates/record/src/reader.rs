//! Reading a recording.

use std::fmt;
use std::io::{self, BufRead, Read};
use std::sync::Arc;

use crate::binary::{self, Decoder};
use crate::{FORMAT_VERSION, LayoutLine, ObstacleLine, ObstacleRecord, PeopleLine, SnapshotLine};

#[derive(Debug)]
pub enum ReadError {
    Io(io::Error),
    /// The file has nothing in it.
    Empty,
    /// The file does not start as a recording does.
    NotARecording,
    /// A recording as JSON Lines, as botsim wrote them before format 2.
    OldFormat,
    /// A record does not hold what its kind says. Records are counted from 1.
    Record {
        record: usize,
        message: String,
    },
    /// The first record is not the layout.
    NotALayout,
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
            ReadError::NotARecording => write!(f, "this is not a botsim recording"),
            ReadError::OldFormat => write!(
                f,
                "this is a recording as JSON Lines, which is no longer read: record the run again"
            ),
            ReadError::Record { record, message } => write!(f, "record {record}: {message}"),
            ReadError::NotALayout => write!(f, "the first record must be the layout"),
            ReadError::UnsupportedVersion { found, supported } => write!(
                f,
                "recording format version {found} is not supported (this reader: {supported})"
            ),
        }
    }
}

impl std::error::Error for ReadError {}

/// What one record is.
struct Record {
    kind: u8,
    payload: Vec<u8>,
}

/// What comes next in a file.
enum Next {
    Record(Record),
    End,
    /// The file ends inside a record.
    Cut,
}

/// A recording read record by record: the layout is read when the reader is
/// opened, the snapshots come as an iterator.
pub struct Reader<R: BufRead> {
    input: R,
    record_no: usize,
    decoder: Decoder,
    layout: LayoutLine,
    obstacles: Vec<ObstacleRecord>,
    people: Vec<PeopleLine>,
}

impl<R: BufRead> Reader<R> {
    /// Read and check the start of the file and the layout.
    pub fn new(mut input: R) -> Result<Reader<R>, ReadError> {
        let header = read_up_to(&mut input, binary::MAGIC.len() + 1)?;
        match header.split_at_checked(binary::MAGIC.len()) {
            _ if header.is_empty() => return Err(ReadError::Empty),
            _ if header.starts_with(b"{") => return Err(ReadError::OldFormat),
            Some((magic, &[version])) if magic == binary::MAGIC => {
                if u32::from(version) != FORMAT_VERSION {
                    return Err(ReadError::UnsupportedVersion {
                        found: u32::from(version),
                        supported: FORMAT_VERSION,
                    });
                }
            }
            _ => return Err(ReadError::NotARecording),
        }
        let layout = match next_record(&mut input)? {
            Next::Record(r) if r.kind == binary::LAYOUT => serde_json::from_slice(&r.payload)
                .map_err(|e| ReadError::Record {
                    record: 1,
                    message: e.to_string(),
                })?,
            Next::Record(_) => return Err(ReadError::NotALayout),
            // (without its layout there is nothing to show)
            Next::End | Next::Cut => return Err(ReadError::Empty),
        };
        Ok(Reader {
            input,
            record_no: 1,
            decoder: Decoder::default(),
            layout,
            obstacles: Vec::new(),
            people: Vec::new(),
        })
    }

    pub fn layout(&self) -> &LayoutLine {
        &self.layout
    }

    /// The obstacles of the records read so far.
    pub fn obstacles(&self) -> &[ObstacleRecord] {
        &self.obstacles
    }

    /// The snapshot in `record`; `Ok(None)` if it is a record of another kind,
    /// which is kept.
    fn take(&mut self, record: &Record) -> Result<Option<SnapshotLine>, String> {
        let payload = &record.payload;
        match record.kind {
            binary::SNAPSHOT => return self.decoder.snapshot(payload).map(Some),
            binary::ROBOT => self.decoder.robot(payload)?,
            binary::PERSON => self.decoder.person(payload)?,
            binary::PEOPLE => self.people.push(self.decoder.people(payload)?),
            binary::OBSTACLE => {
                let line: ObstacleLine =
                    serde_json::from_slice(payload).map_err(|e| e.to_string())?;
                ObstacleRecord::take(&mut self.obstacles, line);
            }
            kind => return Err(format!("unknown kind of record {kind}")),
        }
        Ok(None)
    }

    /// The next snapshot; `Ok(None)` at the end. The flag says that the file
    /// ends inside a record, as that of a stopped run may; the iterator gives an
    /// error for it.
    pub fn next_or_cut(&mut self) -> Result<(Option<SnapshotLine>, bool), ReadError> {
        loop {
            let record = match next_record(&mut self.input)? {
                Next::Record(record) => record,
                Next::End => return Ok((None, false)),
                Next::Cut => return Ok((None, true)),
            };
            self.record_no += 1;
            let record_no = self.record_no;
            let taken = self.take(&record).map_err(|message| ReadError::Record {
                record: record_no,
                message,
            })?;
            if taken.is_some() {
                return Ok((taken, false));
            }
        }
    }

    fn cut_off(&self) -> ReadError {
        ReadError::Record {
            record: self.record_no + 1,
            message: "the file ends inside the record".into(),
        }
    }
}

/// The next `n` bytes, or as many as are left. Nothing is set aside for bytes
/// that are not there.
fn read_up_to<R: BufRead>(input: &mut R, n: usize) -> Result<Vec<u8>, ReadError> {
    let mut bytes = Vec::new();
    input
        .by_ref()
        .take(n as u64)
        .read_to_end(&mut bytes)
        .map_err(ReadError::Io)?;
    Ok(bytes)
}

fn next_record<R: BufRead>(input: &mut R) -> Result<Next, ReadError> {
    let head = read_up_to(input, 5)?;
    if head.is_empty() {
        return Ok(Next::End);
    }
    let &[kind, a, b, c, d] = head.as_slice() else {
        return Ok(Next::Cut);
    };
    let length = u32::from_le_bytes([a, b, c, d]) as usize;
    let payload = read_up_to(input, length)?;
    Ok(if payload.len() == length {
        Next::Record(Record { kind, payload })
    } else {
        Next::Cut
    })
}

impl<R: BufRead> Iterator for Reader<R> {
    type Item = Result<SnapshotLine, ReadError>;

    fn next(&mut self) -> Option<Self::Item> {
        match self.next_or_cut() {
            Ok((Some(snapshot), _)) => Some(Ok(snapshot)),
            Ok((None, false)) => None,
            Ok((None, true)) => Some(Err(self.cut_off())),
            Err(e) => Some(Err(e)),
        }
    }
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

/// Read a whole recording.
pub fn read_recording<R: BufRead>(input: R) -> Result<Recording, ReadError> {
    let mut reader = Reader::new(input)?;
    let layout = reader.layout.clone();
    let snapshots = reader.by_ref().collect::<Result<Vec<_>, _>>()?;
    Ok(Recording {
        layout,
        snapshots,
        obstacles: reader.obstacles,
        people: Arc::new(reader.people),
    })
}

/// Read a recording of a run that may have been stopped while it was written: if the
/// **last** record is cut off (the file ends in the middle of it), that record is left
/// out and the result says so (`true`). Any other bad record is an error, as in
/// [`read_recording`].
pub fn read_recording_partial<R: BufRead>(input: R) -> Result<(Recording, bool), ReadError> {
    let mut reader = Reader::new(input)?;
    let layout = reader.layout.clone();
    let mut snapshots = Vec::new();
    let cut = loop {
        match reader.next_or_cut()? {
            (Some(snapshot), _) => snapshots.push(snapshot),
            (None, cut) => break cut,
        }
    };
    Ok((
        Recording {
            layout,
            snapshots,
            obstacles: reader.obstacles,
            people: Arc::new(reader.people),
        },
        cut,
    ))
}
