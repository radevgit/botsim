//! The bytes of a recording.
//!
//! A file starts with [`MAGIC`] and the format version (one byte). Records follow,
//! each a kind (one byte), the length of its payload (`u32`) and the payload. All
//! numbers are little-endian; a text is its length (`u32`) and its UTF-8 bytes.
//!
//! What does not change is written once: a robot's id and shape, and a person's id
//! and radius, have a record of their own before the first line that uses them
//! (and again if they change). What repeats from the snapshot before (an order, a
//! route, the reservations, the doors, ...) is left out, so a reader takes the
//! records in their order.

use std::collections::HashMap;
use std::fmt;
use std::io::{self, Write};

use crate::{
    CallRecord, DoorRecord, DoorStateRecord, FORMAT_VERSION, LayoutLine, LiftRecord, ObstacleLine,
    PeopleLine, PersonRecord, ReservationRecord, RobotRecord, RouteRecord, ShapeRecord,
    SnapshotLine, StatusRecord, WaitReasonRecord, WaitRecord,
};

/// The first bytes of a recording.
pub const MAGIC: &[u8; 7] = b"botrec\0";

pub(crate) const LAYOUT: u8 = 1;
pub(crate) const OBSTACLE: u8 = 2;
pub(crate) const ROBOT: u8 = 3;
pub(crate) const PERSON: u8 = 4;
pub(crate) const PEOPLE: u8 = 5;
pub(crate) const SNAPSHOT: u8 = 6;

// What a robot of a snapshot has, one bit each.
const LAST_NODE: u8 = 1;
const CHARGE: u8 = 2;
const CHARGING: u8 = 4;
const JOB: u8 = 8;
const WAITING: u8 = 16;
const ORDER: u8 = 32;
const RELEASED: u8 = 64;
const PLANNED: u8 = 128;

// The parts of a snapshot that are written only when they change, one bit each.
const RESERVATIONS: u8 = 1;
const BLOCKING: u8 = 2;
const OVERLAPPING: u8 = 4;
const DEADLOCKS: u8 = 8;
const LIFTS: u8 = 16;
const DOORS: u8 = 32;

/// "No robot" or "no floor", where one is optional.
const NONE: u32 = u32::MAX;

const STATUSES: [StatusRecord; 12] = [
    StatusRecord::Idle,
    StatusRecord::Charging,
    StatusRecord::Driving,
    StatusRecord::Turning,
    StatusRecord::Acting,
    StatusRecord::WaitingForRelease,
    StatusRecord::WaitingForZone,
    StatusRecord::WaitingForLift,
    StatusRecord::RidingLift,
    StatusRecord::Held,
    StatusRecord::Obstructed,
    StatusRecord::Broken,
];

const REASONS: [WaitReasonRecord; 5] = [
    WaitReasonRecord::Release,
    WaitReasonRecord::Zone,
    WaitReasonRecord::Lift,
    WaitReasonRecord::Door,
    WaitReasonRecord::SafetyStop,
];

const DOOR_STATES: [DoorStateRecord; 4] = [
    DoorStateRecord::Closed,
    DoorStateRecord::Opening,
    DoorStateRecord::Open,
    DoorStateRecord::Closing,
];

/// The position of `value` in its list, which is its byte in the file.
fn code<T: PartialEq>(list: &[T], value: &T) -> u8 {
    // (every value is in its list, and the lists are short)
    list.iter().position(|v| v == value).unwrap_or(0) as u8
}

/// The payload of a record that is being built.
#[derive(Default)]
struct Payload {
    bytes: Vec<u8>,
    /// A number did not fit in the four bytes the format has for it.
    too_large: bool,
}

impl Payload {
    fn u8(&mut self, v: u8) {
        self.bytes.push(v);
    }
    fn u32(&mut self, v: u32) {
        self.bytes.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.bytes.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.bytes.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.bytes.extend_from_slice(&v.to_le_bytes());
    }
    /// A position, number or count of the simulator.
    fn index(&mut self, v: usize) {
        let small = u32::try_from(v).ok().filter(|&v| v != NONE);
        self.too_large |= small.is_none();
        self.u32(small.unwrap_or(0));
    }
    fn maybe_index(&mut self, v: Option<usize>) {
        match v {
            Some(v) => self.index(v),
            None => self.u32(NONE),
        }
    }
    fn text(&mut self, v: &str) {
        self.index(v.len());
        self.bytes.extend_from_slice(v.as_bytes());
    }
    fn indices(&mut self, list: &[usize]) {
        self.index(list.len());
        for &v in list {
            self.index(v);
        }
    }
    fn route(&mut self, r: &RouteRecord) {
        self.indices(&r.nodes);
        self.indices(&r.edges);
    }
    fn pairs(&mut self, list: &[[usize; 2]]) {
        self.index(list.len());
        for &[a, b] in list {
            self.index(a);
            self.index(b);
        }
    }
}

/// Writes a recording: the layout first, then what happens, in its order.
pub struct Writer<W: Write> {
    out: W,
    /// The snapshot before, against which the next one is written.
    previous: Option<SnapshotLine>,
    /// The id and shape written for the robot at each position.
    robots: Vec<(String, ShapeRecord)>,
    /// The number and radius written for each person.
    persons: HashMap<String, (u32, f64)>,
}

impl<W: Write> fmt::Debug for Writer<W> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Writer")
    }
}

impl<W: Write> Writer<W> {
    /// Start a recording with its layout.
    pub fn new(mut out: W, layout: &LayoutLine) -> io::Result<Writer<W>> {
        out.write_all(MAGIC)?;
        // (the version is a small number)
        out.write_all(&[FORMAT_VERSION as u8])?;
        let mut writer = Writer {
            out,
            previous: None,
            robots: Vec::new(),
            persons: HashMap::new(),
        };
        writer.json(LAYOUT, layout)?;
        Ok(writer)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }

    /// The output, after flushing it.
    pub fn into_inner(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }

    fn record(&mut self, kind: u8, payload: &Payload) -> io::Result<()> {
        let length = u32::try_from(payload.bytes.len()).ok();
        let (Some(length), false) = (length, payload.too_large) else {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "too large for the recording format",
            ));
        };
        self.out.write_all(&[kind])?;
        self.out.write_all(&length.to_le_bytes())?;
        self.out.write_all(&payload.bytes)
    }

    /// A record that is written rarely, as JSON text.
    fn json<T: serde::Serialize>(&mut self, kind: u8, value: &T) -> io::Result<()> {
        let payload = Payload {
            bytes: serde_json::to_vec(value)?,
            too_large: false,
        };
        self.record(kind, &payload)
    }

    /// An obstacle appears or is removed.
    pub fn obstacle(&mut self, line: &ObstacleLine) -> io::Result<()> {
        self.json(OBSTACLE, line)
    }

    /// Who is where at a time.
    pub fn people(&mut self, line: &PeopleLine) -> io::Result<()> {
        let mut numbers = Vec::with_capacity(line.people.len());
        for p in &line.people {
            let known = self.persons.get(&p.id).copied();
            let number = match known {
                Some((number, radius)) if radius == p.radius => number,
                _ => {
                    let number = match known {
                        Some((number, _)) => number,
                        None => u32::try_from(self.persons.len()).unwrap_or(NONE),
                    };
                    let mut def = Payload::default();
                    def.u32(number);
                    def.text(&p.id);
                    def.f64(p.radius);
                    self.record(PERSON, &def)?;
                    self.persons.insert(p.id.clone(), (number, p.radius));
                    number
                }
            };
            numbers.push(number);
        }
        // one block for each run of people of one floor
        let mut blocks: Vec<(usize, usize)> = Vec::new();
        for p in &line.people {
            match blocks.last_mut() {
                Some((map, count)) if *map == p.map => *count += 1,
                _ => blocks.push((p.map, 1)),
            }
        }
        let mut out = Payload::default();
        out.f64(line.time);
        out.index(blocks.len());
        let mut people = numbers.iter().zip(&line.people);
        for (map, count) in blocks {
            out.index(map);
            out.index(count);
            for (&number, p) in people.by_ref().take(count) {
                out.u32(number);
                // (a float in four bytes: better than a millimetre within 8 km)
                out.f32(p.x as f32);
                out.f32(p.y as f32);
            }
        }
        self.record(PEOPLE, &out)
    }

    /// The world after one step.
    pub fn snapshot(&mut self, line: SnapshotLine) -> io::Result<()> {
        for (i, r) in line.robots.iter().enumerate() {
            let same = self
                .robots
                .get(i)
                .is_some_and(|(id, shape)| *id == r.id && *shape == r.shape);
            if !same {
                let mut def = Payload::default();
                def.index(i);
                def.text(&r.id);
                match r.shape {
                    ShapeRecord::Rect(v) => {
                        def.u8(0);
                        v.iter().for_each(|&v| def.f64(v));
                    }
                    ShapeRecord::Circle(v) => {
                        def.u8(1);
                        v.iter().for_each(|&v| def.f64(v));
                    }
                }
                self.record(ROBOT, &def)?;
                let entry = (r.id.clone(), r.shape);
                match self.robots.get_mut(i) {
                    Some(known) => *known = entry,
                    None => self.robots.push(entry),
                }
            }
        }
        let previous = self.previous.as_ref();
        let mut out = Payload::default();
        out.u64(line.tick);
        out.f64(line.time);
        out.index(line.robots.len());
        for (i, r) in line.robots.iter().enumerate() {
            // (another robot at this position repeats nothing)
            let before = previous
                .and_then(|p| p.robots.get(i))
                .filter(|b| b.id == r.id);
            write_robot(&mut out, r, before);
        }
        let mut parts = 0;
        let mut set = |bit: u8, changed: bool| parts |= if changed { bit } else { 0 };
        set(
            RESERVATIONS,
            previous.is_none_or(|p| p.reservations != line.reservations),
        );
        set(
            BLOCKING,
            previous.is_none_or(|p| p.blocking != line.blocking),
        );
        set(
            OVERLAPPING,
            previous.is_none_or(|p| p.overlapping != line.overlapping),
        );
        set(
            DEADLOCKS,
            previous.is_none_or(|p| p.deadlocks != line.deadlocks),
        );
        set(LIFTS, previous.is_none_or(|p| p.lifts != line.lifts));
        set(DOORS, previous.is_none_or(|p| p.doors != line.doors));
        out.u8(parts);
        if parts & RESERVATIONS != 0 {
            out.index(line.reservations.len());
            for r in &line.reservations {
                out.index(r.robot);
                out.indices(&r.nodes);
                out.indices(&r.edges);
            }
        }
        if parts & BLOCKING != 0 {
            out.pairs(&line.blocking);
        }
        if parts & OVERLAPPING != 0 {
            out.pairs(&line.overlapping);
        }
        if parts & DEADLOCKS != 0 {
            out.index(line.deadlocks.len());
            for ring in &line.deadlocks {
                out.indices(ring);
            }
        }
        if parts & LIFTS != 0 {
            out.index(line.lifts.len());
            for l in &line.lifts {
                write_lift(&mut out, l);
            }
        }
        if parts & DOORS != 0 {
            out.index(line.doors.len());
            for d in &line.doors {
                write_door(&mut out, d);
            }
        }
        self.record(SNAPSHOT, &out)?;
        self.previous = Some(line);
        Ok(())
    }
}

fn write_robot(out: &mut Payload, r: &RobotRecord, before: Option<&RobotRecord>) {
    let order = before.is_none_or(|b| b.order != r.order);
    let released = before.is_none_or(|b| b.released != r.released);
    let planned = before.is_none_or(|b| b.planned != r.planned);
    let flags = [
        (LAST_NODE, r.last_node.is_some()),
        (CHARGE, r.charge.is_some()),
        (CHARGING, r.charging),
        (JOB, r.job),
        (WAITING, r.waiting.is_some()),
        (ORDER, order),
        (RELEASED, released),
        (PLANNED, planned),
    ];
    out.u8(flags
        .iter()
        .filter(|(_, on)| *on)
        .fold(0, |all, (bit, _)| all | bit));
    out.index(r.map);
    out.f64(r.x);
    out.f64(r.y);
    out.f64(r.heading);
    out.f64(r.speed);
    out.u8(code(&STATUSES, &r.status));
    if let Some(node) = r.last_node {
        out.index(node);
    }
    if let Some(charge) = r.charge {
        out.f64(charge);
    }
    if let Some(wait) = r.waiting {
        out.maybe_index(wait.waiting_for);
        out.u8(code(&REASONS, &wait.reason));
    }
    if order {
        out.text(&r.order);
    }
    if released {
        out.route(&r.released);
    }
    if planned {
        out.route(&r.planned);
    }
}

fn write_lift(out: &mut Payload, l: &LiftRecord) {
    out.text(&l.id);
    out.index(l.floor);
    out.f64(l.position);
    out.u8(code(&DOOR_STATES, &l.door));
    out.maybe_index(l.moving_to);
    out.index(l.queue.len());
    for call in &l.queue {
        out.index(call.floor);
        out.index(call.door);
    }
}

fn write_door(out: &mut Payload, d: &DoorRecord) {
    out.text(&d.id);
    out.u8(code(&DOOR_STATES, &d.state));
    out.u8(u8::from(d.wanted_open));
    out.indices(&d.edges);
}

/// A payload being read. Every read says what is wrong if the bytes do not fit,
/// and nothing is allocated for a count before the bytes for it are there.
struct Cursor<'a> {
    bytes: &'a [u8],
}

impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let (head, rest) = self
            .bytes
            .split_at_checked(n)
            .ok_or("the record is short")?;
        self.bytes = rest;
        Ok(head)
    }
    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        self.take(N)?
            .try_into()
            .map_err(|_| "the record is short".to_string())
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(u8::from_le_bytes(self.array()?))
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.array()?))
    }
    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.array()?))
    }
    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.array()?))
    }
    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.array()?))
    }
    fn index(&mut self) -> Result<usize, String> {
        usize::try_from(self.u32()?).map_err(|_| "a number is too large".to_string())
    }
    fn maybe_index(&mut self) -> Result<Option<usize>, String> {
        let v = self.u32()?;
        Ok((v != NONE).then_some(v as usize))
    }
    fn text(&mut self) -> Result<String, String> {
        let n = self.index()?;
        String::from_utf8(self.take(n)?.to_vec()).map_err(|_| "a text is not UTF-8".to_string())
    }
    /// A count and then that many of `item`.
    fn list<T>(
        &mut self,
        mut item: impl FnMut(&mut Self) -> Result<T, String>,
    ) -> Result<Vec<T>, String> {
        let n = self.index()?;
        let mut list = Vec::new();
        for _ in 0..n {
            list.push(item(self)?);
        }
        Ok(list)
    }
    fn indices(&mut self) -> Result<Vec<usize>, String> {
        self.list(Cursor::index)
    }
    fn route(&mut self) -> Result<RouteRecord, String> {
        Ok(RouteRecord {
            nodes: self.indices()?,
            edges: self.indices()?,
        })
    }
    fn pairs(&mut self) -> Result<Vec<[usize; 2]>, String> {
        self.list(|c| Ok([c.index()?, c.index()?]))
    }
    fn coded<T: Copy>(&mut self, list: &[T]) -> Result<T, String> {
        let v = self.u8()?;
        list.get(usize::from(v))
            .copied()
            .ok_or_else(|| format!("unknown value {v}"))
    }
}

/// What the records read so far say about the ones to come.
#[derive(Debug, Default)]
pub(crate) struct Decoder {
    previous: Option<SnapshotLine>,
    robots: Vec<(String, ShapeRecord)>,
    persons: HashMap<u32, (String, f64)>,
}

impl Decoder {
    pub(crate) fn robot(&mut self, payload: &[u8]) -> Result<(), String> {
        let mut c = Cursor { bytes: payload };
        let i = c.index()?;
        let id = c.text()?;
        let shape = match c.u8()? {
            0 => ShapeRecord::Rect([c.f64()?, c.f64()?, c.f64()?, c.f64()?]),
            1 => ShapeRecord::Circle([c.f64()?, c.f64()?, c.f64()?]),
            v => return Err(format!("unknown shape {v}")),
        };
        if i > self.robots.len() {
            return Err(format!("robot {i} comes before the ones ahead of it"));
        }
        match self.robots.get_mut(i) {
            Some(known) => *known = (id, shape),
            None => self.robots.push((id, shape)),
        }
        Ok(())
    }

    pub(crate) fn person(&mut self, payload: &[u8]) -> Result<(), String> {
        let mut c = Cursor { bytes: payload };
        let number = c.u32()?;
        let id = c.text()?;
        let radius = c.f64()?;
        self.persons.insert(number, (id, radius));
        Ok(())
    }

    pub(crate) fn people(&self, payload: &[u8]) -> Result<PeopleLine, String> {
        let mut c = Cursor { bytes: payload };
        let time = c.f64()?;
        let blocks = c.index()?;
        let mut people = Vec::new();
        for _ in 0..blocks {
            let map = c.index()?;
            for _ in 0..c.index()? {
                let number = c.u32()?;
                let (x, y) = (f64::from(c.f32()?), f64::from(c.f32()?));
                let (id, radius) = self
                    .persons
                    .get(&number)
                    .ok_or_else(|| format!("unknown person {number}"))?;
                people.push(PersonRecord {
                    id: id.clone(),
                    map,
                    x,
                    y,
                    radius: *radius,
                });
            }
        }
        Ok(PeopleLine { time, people })
    }

    pub(crate) fn snapshot(&mut self, payload: &[u8]) -> Result<SnapshotLine, String> {
        let mut c = Cursor { bytes: payload };
        let tick = c.u64()?;
        let time = c.f64()?;
        let previous = self.previous.take().unwrap_or_else(|| SnapshotLine {
            tick: 0,
            time: 0.0,
            robots: Vec::new(),
            reservations: Vec::new(),
            blocking: Vec::new(),
            overlapping: Vec::new(),
            deadlocks: Vec::new(),
            lifts: Vec::new(),
            doors: Vec::new(),
        });
        let n = c.index()?;
        let mut robots = Vec::new();
        for i in 0..n {
            let (id, shape) = self
                .robots
                .get(i)
                .ok_or_else(|| format!("unknown robot {i}"))?;
            let before = previous.robots.get(i).filter(|b| b.id == *id);
            robots.push(read_robot(&mut c, id.clone(), *shape, before)?);
        }
        let parts = c.u8()?;
        let has = |bit: u8| parts & bit != 0;
        let line = SnapshotLine {
            tick,
            time,
            robots,
            reservations: if has(RESERVATIONS) {
                c.list(|c| {
                    Ok(ReservationRecord {
                        robot: c.index()?,
                        nodes: c.indices()?,
                        edges: c.indices()?,
                    })
                })?
            } else {
                previous.reservations
            },
            blocking: if has(BLOCKING) {
                c.pairs()?
            } else {
                previous.blocking
            },
            overlapping: if has(OVERLAPPING) {
                c.pairs()?
            } else {
                previous.overlapping
            },
            deadlocks: if has(DEADLOCKS) {
                c.list(Cursor::indices)?
            } else {
                previous.deadlocks
            },
            lifts: if has(LIFTS) {
                c.list(read_lift)?
            } else {
                previous.lifts
            },
            doors: if has(DOORS) {
                c.list(read_door)?
            } else {
                previous.doors
            },
        };
        self.previous = Some(line.clone());
        Ok(line)
    }
}

fn read_robot(
    c: &mut Cursor,
    id: String,
    shape: ShapeRecord,
    before: Option<&RobotRecord>,
) -> Result<RobotRecord, String> {
    let flags = c.u8()?;
    let has = |bit: u8| flags & bit != 0;
    let missing = || "a robot repeats what was never written".to_string();
    let map = c.index()?;
    let (x, y, heading, speed) = (c.f64()?, c.f64()?, c.f64()?, c.f64()?);
    let status = c.coded(&STATUSES)?;
    let last_node = has(LAST_NODE).then(|| c.index()).transpose()?;
    let charge = has(CHARGE).then(|| c.f64()).transpose()?;
    let waiting = if has(WAITING) {
        Some(WaitRecord {
            waiting_for: c.maybe_index()?,
            reason: c.coded(&REASONS)?,
        })
    } else {
        None
    };
    let order = if has(ORDER) {
        c.text()?
    } else {
        before.ok_or_else(missing)?.order.clone()
    };
    let released = if has(RELEASED) {
        c.route()?
    } else {
        before.ok_or_else(missing)?.released.clone()
    };
    let planned = if has(PLANNED) {
        c.route()?
    } else {
        before.ok_or_else(missing)?.planned.clone()
    };
    Ok(RobotRecord {
        id,
        map,
        x,
        y,
        heading,
        shape,
        status,
        speed,
        order,
        job: has(JOB),
        last_node,
        released,
        planned,
        charge,
        charging: has(CHARGING),
        waiting,
    })
}

fn read_lift(c: &mut Cursor) -> Result<LiftRecord, String> {
    Ok(LiftRecord {
        id: c.text()?,
        floor: c.index()?,
        position: c.f64()?,
        door: c.coded(&DOOR_STATES)?,
        moving_to: c.maybe_index()?,
        queue: c.list(|c| {
            Ok(CallRecord {
                floor: c.index()?,
                door: c.index()?,
            })
        })?,
    })
}

fn read_door(c: &mut Cursor) -> Result<DoorRecord, String> {
    Ok(DoorRecord {
        id: c.text()?,
        state: c.coded(&DOOR_STATES)?,
        wanted_open: c.u8()? != 0,
        edges: c.indices()?,
    })
}
