//! The observer adapter that writes a recording (the format is `botsim_record`'s).

use std::cell::RefCell;
use std::fmt;
use std::io::{self, BufWriter, Write};
use std::rc::Rc;

use botsim_model::graph::Graph;
use botsim_model::spec::Shape;
use botsim_model::waiting::WaitReason;
use botsim_record::{
    AreaRecord, CallRecord, DoorRecord, DoorStateRecord, GeometryFile, LayoutLine, LayoutRobot,
    LiftRecord, ObstacleLine, PeopleLine, PersonRecord, ReservationRecord, RobotRecord,
    RouteRecord, ShapeRecord, SnapshotLine, StatusRecord, WaitReasonRecord, WaitRecord, Writer,
};
use botsim_sim::lift::DoorState;
use botsim_sim::observer::{Observer, RobotSnapshot, RobotStatus, Snapshot};
use botsim_sim::obstacle::ObstacleStatus;

/// The line of a recording for one snapshot of the world.
pub fn snapshot_line(s: &Snapshot) -> SnapshotLine {
    SnapshotLine {
        tick: s.tick,
        time: s.time,
        robots: s.robots.iter().map(robot_record).collect(),
        reservations: s
            .reservations
            .iter()
            .map(|r| ReservationRecord {
                robot: r.robot,
                nodes: r.nodes.clone(),
                edges: r.edges.clone(),
            })
            .collect(),
        blocking: s.blocking.iter().map(|b| [b.waiter, b.blocker]).collect(),
        overlapping: s.overlapping.iter().map(|&(a, b)| [a, b]).collect(),
        deadlocks: s.deadlocks.clone(),
        lifts: s
            .lifts
            .iter()
            .map(|l| LiftRecord {
                id: l.id.clone(),
                floor: l.floor,
                position: l.position,
                door: door_state(l.door),
                moving_to: l.moving_to,
                queue: l
                    .queue
                    .iter()
                    .map(|c| CallRecord {
                        floor: c.floor,
                        door: c.door,
                    })
                    .collect(),
            })
            .collect(),
        doors: s
            .doors
            .iter()
            .map(|d| DoorRecord {
                id: d.id.clone(),
                state: door_state(d.state),
                wanted_open: d.wanted_open,
                edges: d.edges.clone(),
            })
            .collect(),
    }
}

fn robot_record(r: &RobotSnapshot) -> RobotRecord {
    RobotRecord {
        id: format!("{}/{}", r.id.manufacturer, r.id.serial_number),
        map: r.pose.map,
        x: r.pose.x,
        y: r.pose.y,
        heading: r.pose.heading,
        shape: match r.shape {
            Shape::Rect {
                cx,
                cy,
                half_length,
                half_width,
            } => ShapeRecord::Rect([cx, cy, half_length, half_width]),
            Shape::Circle { cx, cy, radius } => ShapeRecord::Circle([cx, cy, radius]),
        },
        status: status_record(r.status, r.charging),
        speed: r.speed,
        order: r.order_id.clone(),
        job: r.job,
        last_node: r.last_node,
        released: RouteRecord {
            nodes: r.released_nodes.clone(),
            edges: r.released_edges.clone(),
        },
        planned: RouteRecord {
            nodes: r.planned_nodes.clone(),
            edges: r.planned_edges.clone(),
        },
        charge: r.charge,
        charging: r.charging,
        waiting: r.waiting.map(|w| WaitRecord {
            waiting_for: w.blocker,
            reason: match w.reason {
                WaitReason::Release => WaitReasonRecord::Release,
                WaitReason::Zone => WaitReasonRecord::Zone,
                WaitReason::Lift => WaitReasonRecord::Lift,
                WaitReason::Door => WaitReasonRecord::Door,
                WaitReason::SafetyStop => WaitReasonRecord::SafetyStop,
            },
        }),
    }
}

/// The status a snapshot writes for a robot: `Charging` for an idle robot that is charging
/// (the simulator's status stays `Idle`), otherwise the status as it is.
fn status_record(status: RobotStatus, charging: bool) -> StatusRecord {
    match status {
        RobotStatus::Idle if charging => StatusRecord::Charging,
        RobotStatus::Idle => StatusRecord::Idle,
        RobotStatus::Driving => StatusRecord::Driving,
        RobotStatus::Turning => StatusRecord::Turning,
        RobotStatus::Acting => StatusRecord::Acting,
        RobotStatus::WaitingForRelease => StatusRecord::WaitingForRelease,
        RobotStatus::WaitingForZone => StatusRecord::WaitingForZone,
        RobotStatus::WaitingForLift => StatusRecord::WaitingForLift,
        RobotStatus::RidingLift => StatusRecord::RidingLift,
        RobotStatus::Held => StatusRecord::Held,
        RobotStatus::Obstructed => StatusRecord::Obstructed,
        RobotStatus::Broken => StatusRecord::Broken,
    }
}

fn door_state(s: DoorState) -> DoorStateRecord {
    match s {
        DoorState::Closed => DoorStateRecord::Closed,
        DoorState::Opening => DoorStateRecord::Opening,
        DoorState::Open => DoorStateRecord::Open,
        DoorState::Closing => DoorStateRecord::Closing,
    }
}

struct Shared<W: Write> {
    /// The output until the layout is written.
    out: Option<W>,
    writer: Option<Writer<BufWriter<W>>>,
    /// The first write error. The [`Observer`] methods cannot return errors, so
    /// the recorder keeps it, writes nothing more, and [`RecordHandle::finish`]
    /// reports it.
    error: Option<io::Error>,
}

impl<W: Write> Shared<W> {
    fn write(&mut self, what: impl FnOnce(&mut Writer<BufWriter<W>>) -> io::Result<()>) {
        if self.error.is_some() {
            return;
        }
        if let Some(writer) = &mut self.writer
            && let Err(e) = what(writer)
        {
            self.error = Some(e);
        }
    }

    fn start(&mut self, layout: &LayoutLine) {
        if let Some(out) = self.out.take() {
            match Writer::new(BufWriter::new(out), layout) {
                Ok(writer) => self.writer = Some(writer),
                Err(e) => self.error = Some(e),
            }
        }
    }
}

/// An [`Observer`] that writes the layout and one snapshot per step to `W`. Give it to `World::set_observer` / `set_observer_at`; keep the
/// [`RecordHandle`] to flush and to see write errors after the run.
pub struct Recorder<W: Write> {
    shared: Rc<RefCell<Shared<W>>>,
    geometry: Option<GeometryFile>,
    robots: Vec<LayoutRobot>,
    areas: Vec<AreaRecord>,
    start_unix_ms: Option<i64>,
    /// The obstacles of the last snapshot, to write what changes.
    obstacles: Vec<ObstacleStatus>,
    /// Were there people in the last snapshot?
    people: bool,
}

/// Stays with the caller while the [`Recorder`] is inside the world.
pub struct RecordHandle<W: Write> {
    shared: Rc<RefCell<Shared<W>>>,
}

impl<W: Write> Recorder<W> {
    pub fn new(out: W) -> (Recorder<W>, RecordHandle<W>) {
        Recorder::build(out, None)
    }

    /// Like [`Recorder::new`], and the layout line carries the static geometry.
    /// If a shape is on a map that the layout does not have, nothing is written
    /// and [`RecordHandle::finish`] reports it; check beforehand with
    /// [`LayoutLine::with_geometry`] to fail early.
    pub fn with_geometry(out: W, geometry: GeometryFile) -> (Recorder<W>, RecordHandle<W>) {
        Recorder::build(out, Some(geometry))
    }

    fn build(out: W, geometry: Option<GeometryFile>) -> (Recorder<W>, RecordHandle<W>) {
        let shared = Rc::new(RefCell::new(Shared {
            out: Some(out),
            writer: None,
            error: None,
        }));
        (
            Recorder {
                shared: shared.clone(),
                geometry,
                robots: Vec::new(),
                areas: Vec::new(),
                start_unix_ms: None,
                obstacles: Vec::new(),
                people: false,
            },
            RecordHandle { shared },
        )
    }
}

impl<W: Write> Recorder<W> {
    /// The layout line also lists the type of each robot, so that a viewer can
    /// tell which curve a robot follows on an edge.
    pub fn with_robots(mut self, robots: Vec<LayoutRobot>) -> Recorder<W> {
        self.robots = robots;
        self
    }

    /// The layout line also lists the areas of the scenario, so that a viewer can draw
    /// them (Z1); see [`AreaRecord`].
    pub fn with_areas(mut self, areas: Vec<AreaRecord>) -> Recorder<W> {
        self.areas = areas;
        self
    }

    /// The layout line also says when tick 0 was (milliseconds since the Unix epoch), so
    /// that a viewer can show the time of day.
    pub fn with_start(mut self, start_unix_ms: i64) -> Recorder<W> {
        self.start_unix_ms = Some(start_unix_ms);
        self
    }
}

impl<W: Write> RecordHandle<W> {
    /// Flush the output. Returns the first error that happened while writing,
    /// if any (after an error nothing more is written).
    pub fn finish(&self) -> io::Result<()> {
        let mut s = self.shared.borrow_mut();
        if let Some(e) = s.error.take() {
            return Err(e);
        }
        match &mut s.writer {
            Some(writer) => writer.flush(),
            None => Ok(()),
        }
    }
}

impl<W: Write> fmt::Debug for Recorder<W> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Recorder")
    }
}

impl<W: Write> Observer for Recorder<W> {
    fn on_layout(&mut self, layout: &Graph) {
        let mut line = LayoutLine::from_graph(layout)
            .with_robots(self.robots.clone())
            .with_areas(self.areas.clone());
        line.start_unix_ms = self.start_unix_ms;
        let mut shared = self.shared.borrow_mut();
        match &self.geometry {
            None => shared.start(&line),
            Some(geometry) => match line.with_geometry(geometry) {
                Ok(line) => shared.start(&line),
                Err(e) => {
                    shared
                        .error
                        .get_or_insert(io::Error::new(io::ErrorKind::InvalidData, e.to_string()));
                }
            },
        }
    }

    fn on_step(&mut self, snapshot: &Snapshot) {
        let mut shared = self.shared.borrow_mut();
        if self.obstacles != snapshot.obstacles {
            let line = |o: &ObstacleStatus, present| ObstacleLine {
                id: o.id.clone(),
                map: o.map,
                x: o.x,
                y: o.y,
                radius: o.radius,
                time: snapshot.time,
                present,
            };
            for o in &self.obstacles {
                if !snapshot.obstacles.contains(o) {
                    shared.write(|w| w.obstacle(&line(o, false)));
                }
            }
            for o in &snapshot.obstacles {
                if !self.obstacles.contains(o) {
                    shared.write(|w| w.obstacle(&line(o, true)));
                }
            }
            self.obstacles.clone_from(&snapshot.obstacles);
        }
        // everyone who is there, and one empty line when the last one has gone
        if self.people || !snapshot.people.is_empty() {
            let line = PeopleLine {
                time: snapshot.time,
                people: snapshot
                    .people
                    .iter()
                    .map(|p| PersonRecord {
                        id: p.id.clone(),
                        map: p.map,
                        x: p.x,
                        y: p.y,
                        radius: p.radius,
                    })
                    .collect(),
            };
            shared.write(|w| w.people(&line));
            self.people = !snapshot.people.is_empty();
        }
        shared.write(|w| w.snapshot(snapshot_line(snapshot)));
    }
}
