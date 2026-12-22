//! The simulated world and the job generator of a scenario ([`BuildWorld`]).

use std::collections::HashSet;
use std::ops::{Deref, DerefMut};
use std::path::Path;
use std::sync::Arc;

use botsim_model::graph::{Graph, NodeIdx};
use botsim_model::random::Rng;
use botsim_model::robot::RobotId;
use botsim_model::spec::RobotSpec;
use botsim_record::{GeometryFile, GeometryKind, Outline};
use botsim_scenario::{
    DEFAULT_PICK_DROP_SECONDS, JobsConfig, Scenario, ScenarioError, SiteFiles, StartCharge,
    StartHeading, ZoneRequestsWhen, road_heading,
};
use botsim_sim::actions::{ActionTimes, ShelfLift};
use botsim_sim::battery::Battery;
use botsim_sim::disturbances::Disturbances;
use botsim_sim::door::DoorSpec;
use botsim_sim::jobs::{JobError, JobGenerator, JobKind, KindRoute};
use botsim_sim::lift::{LiftSpec, LiftStop};
use botsim_sim::world::World;
use botsim_sim::zone_requests::ZoneRequestTiming;

/// A simulated world with the files it was made from, read once. It is used as
/// the [`World`] it holds.
#[derive(Debug)]
pub struct Built {
    pub world: World,
    /// `None` for a world not made from a scenario's files: its controller gets
    /// no conflict lists and no tray and energy rules.
    pub files: Option<SiteFiles>,
}

impl From<World> for Built {
    fn from(world: World) -> Built {
        Built { world, files: None }
    }
}

impl Deref for Built {
    type Target = World;

    fn deref(&self) -> &World {
        &self.world
    }
}

impl DerefMut for Built {
    fn deref_mut(&mut self) -> &mut World {
        &mut self.world
    }
}

/// What the simulator needs of a scenario.
pub trait BuildWorld {
    /// Read the scenario's files (paths relative to `base_dir`, normally the
    /// scenario file's folder) and place all robots.
    fn build_world(&self, base_dir: &Path) -> Result<Built, ScenarioError>;

    /// The job generator for this scenario's `[jobs]` section (seeded with the
    /// scenario seed), or `None` without that section.
    fn job_generator(&self, graph: &Graph) -> Result<Option<JobGenerator>, ScenarioError>;
}

impl BuildWorld for Scenario {
    fn build_world(&self, base_dir: &Path) -> Result<Built, ScenarioError> {
        let files = self.load_files(base_dir)?;
        let world = world_of(self, &files)?;
        Ok(Built {
            world,
            files: Some(files),
        })
    }

    fn job_generator(&self, graph: &Graph) -> Result<Option<JobGenerator>, ScenarioError> {
        let Some(generator) = generator_of_places(self, graph)? else {
            return Ok(None);
        };
        let Some((period, rates)) = self.demand() else {
            return Ok(Some(generator));
        };
        generator
            .with_rates(rates, period, self.sim.time_step)
            .map(Some)
            .map_err(|e| ScenarioError::Invalid(format!("[jobs] {e}")))
    }
}

fn invalid<T>(text: String) -> Result<T, ScenarioError> {
    Err(ScenarioError::Invalid(text))
}

/// The generator of the `[[jobs.kinds]]` of the `[jobs]` section: each kind with its
/// share, from its stations to its stations (or, without `from` and `to`, between
/// the stations of `stations`, or of all the layout, as the jobs without kinds).
fn job_kinds_generator(
    scenario: &Scenario,
    graph: &Graph,
    j: &JobsConfig,
) -> Result<JobGenerator, ScenarioError> {
    let places_of = |ids: &[String]| -> Result<Vec<Vec<_>>, ScenarioError> {
        ids.iter()
            .map(|id| {
                graph
                    .station_idx(id)
                    .map(|s| graph.stations[s].interaction_nodes.clone())
                    .ok_or_else(|| {
                        ScenarioError::Invalid(format!(
                            "[jobs] station \"{id}\" is not in the layout"
                        ))
                    })
            })
            .collect()
    };
    let mut kinds = Vec::with_capacity(j.kinds.len());
    for (i, k) in j.kinds.iter().enumerate() {
        let route = match (&k.from, &k.to) {
            (Some(from), Some(to)) => KindRoute::FromTo {
                pickups: places_of(from)?,
                drops: places_of(to)?,
            },
            (None, None) => {
                let places: Vec<Vec<_>> = if j.stations.is_empty() {
                    graph
                        .stations
                        .iter()
                        .map(|s| s.interaction_nodes.clone())
                        .collect()
                } else {
                    places_of(&j.stations)?
                };
                KindRoute::Between(places)
            }
            _ => {
                return Err(ScenarioError::Invalid(format!(
                    "[jobs] kind {} needs both from and to, or neither",
                    i + 1
                )));
            }
        };
        kinds.push(JobKind {
            share: k.share,
            route,
        });
    }
    let rate = j.rate_per_hour.unwrap_or(0.0);
    JobGenerator::mixed(scenario.run.seed, &kinds, rate, scenario.sim.time_step)
        .map_err(|e| ScenarioError::Invalid(format!("[jobs] {e}")))
}

/// The generator with the places of `[jobs]`, at its `rate_per_hour` (0 with
/// `demand_per_hour`).
fn generator_of_places(
    scenario: &Scenario,
    graph: &Graph,
) -> Result<Option<JobGenerator>, ScenarioError> {
    let Some(j) = &scenario.jobs else {
        return Ok(None);
    };
    let (seed, dt) = (scenario.run.seed, scenario.sim.time_step);
    let rate = j.rate_per_hour.unwrap_or(0.0);
    let too_few = |e: JobError| ScenarioError::Invalid(format!("[jobs] {e}"));
    if !j.kinds.is_empty() {
        return job_kinds_generator(scenario, graph, j).map(Some);
    }
    if !j.pickup_stations.is_empty() {
        let places = |ids: &[String]| -> Result<Vec<Vec<_>>, ScenarioError> {
            ids.iter()
                .map(|id| {
                    graph
                        .station_idx(id)
                        .map(|s| graph.stations[s].interaction_nodes.clone())
                        .ok_or_else(|| {
                            ScenarioError::Invalid(format!(
                                "[jobs] station \"{id}\" is not in the layout"
                            ))
                        })
                })
                .collect()
        };
        return JobGenerator::between_groups(
            seed,
            &places(&j.pickup_stations)?,
            &places(&j.drop_stations)?,
            j.both_directions,
            rate,
            dt,
        )
        .map(Some)
        .map_err(too_few);
    }
    if j.nodes.is_empty() {
        // between stations: the listed ones, or all of the layout
        let stations: Vec<usize> = if j.stations.is_empty() {
            (0..graph.stations.len()).collect()
        } else {
            j.stations
                .iter()
                .map(|id| {
                    graph.station_idx(id).ok_or_else(|| {
                        ScenarioError::Invalid(format!(
                            "[jobs] station \"{id}\" is not in the layout"
                        ))
                    })
                })
                .collect::<Result<_, _>>()?
        };
        if stations.len() < 2 {
            return invalid(
                "[jobs] needs `nodes`, or at least two stations (listed or in the layout)".into(),
            );
        }
        let places: Vec<Vec<_>> = stations
            .iter()
            .map(|&s| graph.stations[s].interaction_nodes.clone())
            .collect();
        return JobGenerator::between_places(seed, &places, rate, dt)
            .map(Some)
            .map_err(too_few);
    }
    let mut nodes = Vec::new();
    for id in &j.nodes {
        match graph.node_idx(id) {
            Some(n) => nodes.push(n),
            None => return invalid(format!("[jobs] node \"{id}\" is not in the layout")),
        }
    }
    JobGenerator::new(seed, &nodes, rate, dt)
        .map(Some)
        .map_err(too_few)
}

/// Give `world` the walls, racks and shelves of a geometry file.
fn add_walls(world: &mut World, path: &Path) -> Result<(), ScenarioError> {
    let geometry = GeometryFile::load(path).map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    for shape in &geometry.shapes {
        if !matches!(
            shape.kind,
            GeometryKind::Wall | GeometryKind::Rack | GeometryKind::Shelf
        ) {
            continue;
        }
        let points: Vec<(f64, f64)> = shape.vertices.iter().map(|v| (v.x, v.y)).collect();
        // (a polygon goes back to its first corner)
        let closing = (shape.shape == Outline::Polygon)
            .then(|| points.last().copied().zip(points.first().copied()))
            .flatten();
        for (from, to) in points.windows(2).map(|w| (w[0], w[1])).chain(closing) {
            world
                .add_wall(&shape.map_id, from, to)
                .map_err(|e| ScenarioError::Invalid(format!("{}: {e}", path.display())))?;
        }
    }
    Ok(())
}

/// The world of `scenario`, whose files `files` are.
pub fn world_of(scenario: &Scenario, files: &SiteFiles) -> Result<World, ScenarioError> {
    // (the controller reads the trays on its own; an error in them is found here)
    scenario.tray_types(&files.factsheets)?;
    let graph = files.graph.clone();

    let mut world = World::new(graph, scenario.sim.time_step, scenario.start_unix_ms()?)
        .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    for z in &files.zone_sets {
        // the controller sends the zone sets to the robots and enables them (S62)
        world.set_site_zones(Arc::new(z.clone()));
    }
    // (before the walks, which are checked against them)
    if let Some(file) = &scenario.site.geometry {
        add_walls(&mut world, &files.base_dir.join(file))?;
    }
    world.set_route_areas(scenario.route_areas(world.graph())?);
    world.set_safety_stop(scenario.sim.safety_stop);
    world.set_pass_through(scenario.sim.drive_through_nodes);
    if let Some(speed) = scenario.sim.drive_round_speed {
        world.set_drive_round_speed(speed);
    }
    if let Some(d) = scenario.sim.message_delay {
        world.set_message_delay((d / scenario.sim.time_step).round() as u64);
    }
    if let Some(t) = scenario.sim.deadlock_timeout {
        world.set_deadlock_timeout(t);
    }
    for l in &scenario.lifts {
        let map = |name: &str| {
            world.graph().map_idx(name).ok_or_else(|| {
                ScenarioError::Invalid(format!(
                    "lift \"{}\": the layout has no map \"{name}\"",
                    l.id
                ))
            })
        };
        let floors = l
            .floors
            .iter()
            .map(|f| map(f))
            .collect::<Result<Vec<_>, _>>()?;
        let start_floor = match &l.start_floor {
            None => 0,
            Some(s) => {
                let m = map(s)?;
                floors.iter().position(|f| *f == m).ok_or_else(|| {
                    ScenarioError::Invalid(format!(
                        "lift \"{}\": start_floor \"{s}\" is not one of its floors",
                        l.id
                    ))
                })?
            }
        };
        let bad = |what: String| ScenarioError::Invalid(format!("lift \"{}\": {what}", l.id));
        let mut stops = Vec::new();
        for s in &l.stops {
            let node = world
                .graph()
                .node_idx(&s.node)
                .ok_or_else(|| bad(format!("the layout has no node \"{}\"", s.node)))?;
            let map = world.graph().nodes[node].map;
            let floor = floors.iter().position(|f| *f == map).ok_or_else(|| {
                bad(format!(
                    "stop node \"{}\" is on a map that is not one of the lift's floors",
                    s.node
                ))
            })?;
            let door = match &s.door {
                None => 0,
                Some(d) => l.doors.iter().position(|x| x == d).ok_or_else(|| {
                    bad(format!("stop \"{}\": the lift has no door \"{d}\"", s.node))
                })?,
            };
            let waiting = match &s.waiting {
                None => None,
                Some(w) => Some(world.graph().node_idx(w).ok_or_else(|| {
                    bad(format!(
                        "stop \"{}\": the layout has no waiting node \"{w}\"",
                        s.node
                    ))
                })?),
            };
            stops.push(LiftStop {
                node,
                floor,
                door,
                waiting,
            });
        }
        let spec = LiftSpec {
            id: l.id.clone(),
            floors,
            doors: l.doors.clone(),
            stops,
            start_floor,
            travel_seconds_per_floor: l.travel_seconds_per_floor,
            door_open_seconds: l.door_open_seconds,
            door_close_seconds: l.door_close_seconds,
            door_hold_seconds: l.door_hold_seconds,
        };
        world
            .add_lift(spec)
            .map_err(|e| ScenarioError::Invalid(format!("lift \"{}\": {e}", l.id)))?;
        if let Some(places) = l.people {
            world
                .set_lift_people(&l.id, places)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
    }
    for d in &scenario.doors {
        let edges = d
            .edges
            .iter()
            .map(|e| {
                world.graph().edge_idx(e).ok_or_else(|| {
                    ScenarioError::Invalid(format!(
                        "door \"{}\": the layout has no edge \"{e}\"",
                        d.id
                    ))
                })
            })
            .collect::<Result<Vec<_>, _>>()?;
        world
            .add_door(DoorSpec {
                id: d.id.clone(),
                edges,
                passage_width: d.passage_width,
                open_seconds: d.open_seconds,
                close_seconds: d.close_seconds,
                hold_seconds: d.hold_seconds,
            })
            .map_err(|e| ScenarioError::Invalid(format!("door \"{}\": {e}", d.id)))?;
    }
    let variation = scenario.disturbances.as_ref().filter(|d| d.enabled);
    let mut disturbances = variation
        .map(|d| Disturbances::new(scenario.run.seed, d.speed_variation))
        .transpose()
        .map_err(|e| ScenarioError::Invalid(format!("[disturbances] {e}")))?;
    if let Some(d) = variation
        && d.action_variation > 0.0
    {
        world
            .enable_duration_variation(scenario.run.seed, d.action_variation)
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    }
    if let Some(spec) = scenario.stop_spec() {
        // robots added below get their stops too
        world
            .enable_random_stops(scenario.run.seed, spec)
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    }

    // the nodes of the shelf stations, where the lift of a robot takes time
    let shelf_nodes: Arc<HashSet<NodeIdx>> = Arc::new(
        world
            .graph()
            .stations
            .iter()
            .filter(|s| {
                s.station_type
                    .as_deref()
                    .is_some_and(|t| t.eq_ignore_ascii_case("shelf"))
            })
            .flat_map(|s| s.interaction_nodes.iter().copied())
            .collect(),
    );
    if scenario.shelves.is_some() && shelf_nodes.is_empty() {
        return invalid("[shelves] but the layout has no station of stationType \"shelf\"".into());
    }

    // an own random stream: runs without batteries are not changed by it
    let mut battery_rng = Rng::stream(scenario.run.seed, "battery");
    for (gi, (g, factsheet)) in scenario.robots.iter().zip(&files.factsheets).enumerate() {
        let battery = g
            .battery_spec()
            .map_err(|m| ScenarioError::Invalid(format!("robot group {}: {m}", gi + 1)))?;
        let spec = RobotSpec::from_factsheet(factsheet).map_err(|e| ScenarioError::Input {
            path: files.base_dir.join(&g.factsheet),
            message: e.to_string(),
        })?;
        let mut spec = spec;
        if let Some(v) = g.loaded_speed {
            if v > spec.limits.max_speed {
                return invalid(format!(
                    "robot group {}: loaded_speed {v} m/s is above the factsheet's maximumSpeed {} m/s",
                    gi + 1,
                    spec.limits.max_speed
                ));
            }
            spec.loaded_speed = Some(v);
        }
        // transport jobs use `pick` and `drop`: 5 s unless the scenario says otherwise
        let mut times = ActionTimes::new(g.action_time)
            .with("pick", DEFAULT_PICK_DROP_SECONDS)
            .with("drop", DEFAULT_PICK_DROP_SECONDS);
        for (t, v) in &g.action_times {
            times = times.with(t, *v);
        }
        for (i, node) in g.start_nodes.iter().enumerate() {
            let Some(start) = world.graph().node_idx(node) else {
                return invalid(format!(
                    "robot group {}: start node \"{node}\" is not in the layout",
                    gi + 1
                ));
            };
            let id = RobotId::new(
                &g.manufacturer,
                &format!("{}-{:03}", g.serial_prefix, i + 1),
            );
            // S36: this robot's top speed is lowered by a random share
            let spec = match disturbances.as_mut() {
                Some(d) => spec.with_speed_factor(d.next_speed_factor()),
                None => spec.clone(),
            };
            let heading = match (g.start_headings.get(i), g.start_heading) {
                (Some(&a), _) | (None, StartHeading::Angle(a)) => a,
                // a node without a road: east, as the default
                (None, StartHeading::Road) => road_heading(
                    world.graph(),
                    start,
                    &factsheet.manufacturer,
                    &factsheet.type_specification.series_name,
                )
                .unwrap_or(0.0),
            };
            world
                .add_robot(id.clone(), spec, times.clone(), start, heading)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
            // S41: when this robot type requests RELEASE zones
            let timing = match g.zone_requests {
                ZoneRequestsWhen::OnRelease => ZoneRequestTiming::OnRelease,
                ZoneRequestsWhen::OnHorizon => ZoneRequestTiming::OnHorizon,
            };
            world
                .set_zone_request_timing(&id, timing)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
            if let Some(highest_seconds) = scenario.highest_lift_seconds(g) {
                let lift = ShelfLift {
                    nodes: shelf_nodes.clone(),
                    highest_seconds,
                    seed: scenario.run.seed,
                    job: String::new(),
                };
                world
                    .set_shelf_lift(&id, lift)
                    .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
            }
            // the battery, with a start charge drawn from the seed
            if let Some(bspec) = battery {
                let StartCharge(lo, hi) = g.start_charge.unwrap_or(StartCharge(100.0, 100.0));
                let percent = lo + (hi - lo) * battery_rng.next_f64();
                let b = Battery::new(bspec, percent)
                    .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
                world
                    .set_battery(&id, b)
                    .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
            }
        }
    }
    for (i, b) in scenario.breakdowns.iter().enumerate() {
        world
            .add_breakdown(
                &RobotId::new(&b.manufacturer, &b.serial),
                b.at,
                b.repair_after,
            )
            .map_err(|e| ScenarioError::Invalid(format!("breakdown {}: {e}", i + 1)))?;
    }
    for o in &scenario.obstacles {
        world
            .add_obstacle(botsim_sim::obstacle::ObstacleSpec {
                id: o.id.clone(),
                map: o.map.clone(),
                x: o.x,
                y: o.y,
                diameter: o.diameter,
                from: o.from,
                until: o.until,
            })
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    }
    for w in &scenario.walks {
        world
            .add_walk(
                scenario.run.seed,
                botsim_crowd::WalkSpec {
                    id: w.id.clone(),
                    map: w.map.clone(),
                    points: w.points.clone(),
                    per_hour: w.per_hour,
                    speed: w.speed,
                    stand: w.stand.range(),
                    diameter: w.diameter,
                    width: w.width,
                    seats: w.seats.clone(),
                    standing_places: w.standing_places.clone(),
                },
            )
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        if let Some(r) = &w.ride {
            world
                .add_ride(&w.id, &r.map, &r.points, &r.lift)
                .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
        }
    }
    if let Some(p) = scenario.site.charger_power_w {
        world
            .set_chargers(p)
            .map_err(|e| ScenarioError::Invalid(e.to_string()))?;
    }
    Ok(world)
}
