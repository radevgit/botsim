//! Everything a controller is made from, as data: the first part of a recording.
//!
//! A [`Setup`] holds the site and the fleet ([`Config`]) with the layout as the
//! text of its LIF file, which traffic rules and dispatcher ([`Rules`],
//! [`Dispatch`]), and the set-up calls made on the controller, in their order
//! ([`Call`]). [`controller`] makes the controller it describes; a run that is
//! recorded makes its controller the same way. No other file is needed.

use std::num::NonZeroUsize;
use std::sync::Arc;

use botsim_baseline::baseline_policy::BaselinePolicy;
use botsim_dispatcher::baseline::BaselineDispatcher;
use botsim_dispatcher::{ChargeBreak, ChargePolicy, TypeEnergy};
use botsim_model::area::{Area, AreaPolygon};
use botsim_model::graph::Graph;
use botsim_model::robot::RobotId;
use botsim_model::spec::{Kinematics, Shape};
use botsim_model::time::Millis;
use botsim_server::conflicts::{ConflictInput, NodeConflictInput, NodeNodeConflictInput};
use botsim_server::controller::Controller;
use botsim_server::cycle::{Config, FleetRobot, SiteZones};
use botsim_server::doors::Door;
use botsim_server::lifts::{Lift, LiftStop};
use botsim_server::policy::TrafficPolicy;
use botsim_server::traffic_policy::{Claims, TrafficAdapter};
use botsim_space::{MapOptions, TypeRef};
use vdma_lif::Lif;

use crate::Error;
use crate::codec::{Bad, Decoder, Encoder};
use crate::messages::{read_zone_set, write_zone_set};

/// What a controller is made from.
#[derive(Debug, Clone)]
pub struct Setup {
    /// The layout as the text of a LIF file; [`Setup::config`] has its graph.
    pub lif: String,
    /// The site and the fleet.
    pub config: Config,
    /// The traffic rules.
    pub rules: Rules,
    pub dispatch: Dispatch,
    /// The set-up calls on the controller, in their order.
    pub calls: Vec<Call>,
}

/// The traffic rules, of those botsim has.
#[derive(Debug, Clone)]
pub enum Rules {
    /// The baseline's ([`BaselinePolicy`]).
    Baseline,
    /// The traffic module's ([`TrafficAdapter`]), which computes the conflict map
    /// of the layout for these robot types.
    Traffic {
        types: Vec<TypeRef>,
        options: MapOptions,
        /// How far ahead the module takes routes; the default is no limit.
        claims: Claims,
    },
}

/// The dispatcher, of those botsim has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Dispatch {
    /// The baseline's ([`BaselineDispatcher`]).
    #[default]
    Baseline,
}

/// A set-up call on a controller.
#[derive(Debug, Clone, PartialEq)]
pub enum Call {
    /// [`Controller::set_load_weight`]
    LoadWeight(f64),
    /// [`Controller::set_wait_weight`]
    WaitWeight(f64),
    /// [`Controller::set_resend_after`]
    ResendAfter(f64),
    /// [`Controller::set_charging`]
    Charging(ChargePolicy),
    /// [`Controller::set_charge_break`]
    ChargeBreak(ChargeBreak),
    /// [`Controller::set_energy`]: the reserve (percent), and the battery of each robot
    /// type by manufacturer and series name.
    Energy {
        reserve: f64,
        types: Vec<(String, String, TypeEnergy)>,
    },
    /// [`Controller::set_trays`]: the window, and the trays of each robot type that
    /// carries more than one tote, by manufacturer and series name.
    Trays {
        window: Option<usize>,
        types: Vec<(String, String, usize)>,
    },
    /// [`TrafficPolicy::conflicts`]
    Conflicts(Vec<ConflictInput>),
    /// [`TrafficPolicy::node_conflicts`]
    NodeConflicts(Vec<NodeConflictInput>),
    /// [`TrafficPolicy::node_node_conflicts`]
    NodeNodeConflicts(Vec<NodeNodeConflictInput>),
}

/// Make the set-up calls `calls` on `controller`, in their order.
pub fn apply<P: TrafficPolicy>(controller: &mut Controller<P>, calls: &[Call]) {
    for call in calls {
        match call {
            Call::LoadWeight(weight) => controller.set_load_weight(*weight),
            Call::WaitWeight(weight) => controller.set_wait_weight(*weight),
            Call::ResendAfter(seconds) => controller.set_resend_after(*seconds),
            Call::Charging(policy) => {
                controller.set_charging(*policy);
            }
            Call::ChargeBreak(charge_break) => controller.set_charge_break(*charge_break),
            Call::Energy { reserve, types } => controller.set_energy(*reserve, types),
            Call::Trays { window, types } => controller.set_trays(*window, types),
            Call::Conflicts(list) => controller.policy_mut().conflicts(list),
            Call::NodeConflicts(list) => controller.policy_mut().node_conflicts(list),
            Call::NodeNodeConflicts(list) => controller.policy_mut().node_node_conflicts(list),
        }
    }
}

/// The controller that `setup` describes, ready for its first cycle.
///
/// The error says why the traffic rules cannot be made (no conflict map of the
/// layout).
pub fn controller(setup: &Setup) -> Result<Controller<Box<dyn TrafficPolicy>>, Error> {
    let Setup {
        lif,
        config,
        rules,
        dispatch,
        calls,
    } = setup;
    let policy: Box<dyn TrafficPolicy> = match rules {
        Rules::Baseline => Box::new(BaselinePolicy::new(&config.graph)),
        Rules::Traffic {
            types,
            options,
            claims,
        } => {
            let lif = read_lif(lif)?;
            let adapter = TrafficAdapter::new(&lif, types, options).map_err(Error::Setup)?;
            Box::new(adapter.with_claims(*claims))
        }
    };
    let dispatcher = match dispatch {
        Dispatch::Baseline => Box::new(BaselineDispatcher::new()),
    };
    let mut controller = Controller::with_dispatcher(config, policy, dispatcher);
    apply(&mut controller, calls);
    Ok(controller)
}

fn read_lif(text: &str) -> Result<Lif, Error> {
    serde_json::from_str(text).map_err(|e| Error::Setup(format!("the layout is not LIF: {e}")))
}

fn graph_of(text: &str) -> Result<Graph, Error> {
    Graph::from_lif(&read_lif(text)?)
        .map_err(|e| Error::Setup(format!("the layout cannot be used: {e}")))
}

// ---------------------------------------------------------------------------
// writing

tags!(
    write_kinematics,
    read_kinematics,
    Kinematics,
    Differential = 0,
    Omnidirectional = 1,
    ThreeWheel = 2
);

fn write_shape(e: &mut Encoder, shape: Shape) {
    let values = match shape {
        Shape::Rect {
            cx,
            cy,
            half_length,
            half_width,
        } => {
            e.byte(0);
            vec![cx, cy, half_length, half_width]
        }
        Shape::Circle { cx, cy, radius } => {
            e.byte(1);
            vec![cx, cy, radius]
        }
    };
    values.into_iter().for_each(|v| e.float(v));
}

fn write_robot(e: &mut Encoder, robot: &FleetRobot) {
    let FleetRobot {
        id,
        series,
        kinematics,
        shape,
    } = robot;
    let RobotId {
        manufacturer,
        serial_number,
    } = id;
    e.text(manufacturer);
    e.text(serial_number);
    e.text(series);
    write_kinematics(e, *kinematics);
    write_shape(e, *shape);
}

fn write_site_zones(e: &mut Encoder, zones: &SiteZones) {
    let SiteZones { set, send } = zones;
    write_zone_set(e, set);
    e.bool(*send);
}

fn write_area(e: &mut Encoder, area: &Area) {
    let Area {
        nodes,
        polygons,
        factor,
        keep_clear,
        wait_nodes,
    } = area;
    e.list(nodes, |e, node| e.index(*node));
    e.list(polygons, |e, AreaPolygon { map, corners }| {
        e.index(*map);
        e.list(corners, |e, &(x, y)| {
            e.float(x);
            e.float(y);
        });
    });
    e.float(*factor);
    e.bool(*keep_clear);
    e.list(wait_nodes, |e, node| e.index(*node));
}

fn write_lift(e: &mut Encoder, lift: &Lift) {
    let Lift { id, doors, stops } = lift;
    e.text(id);
    e.list(doors, |e, door| e.text(door));
    e.list(stops, |e, stop| {
        let LiftStop {
            node,
            door,
            waiting,
        } = *stop;
        e.index(node);
        e.index(door);
        e.option(waiting, Encoder::index);
    });
}

fn write_door(e: &mut Encoder, door: &Door) {
    let Door { id, edges } = door;
    e.text(id);
    e.list(edges, |e, &edge| e.index(edge));
}

fn write_type(e: &mut Encoder, kind: &TypeRef) {
    let TypeRef {
        name,
        manufacturer,
        series,
        kinematics,
        length,
        width,
        field_margin,
        field_from_factsheet,
        shape,
    } = kind;
    e.text(name);
    e.text(manufacturer);
    e.text(series);
    write_kinematics(e, *kinematics);
    e.float(*length);
    e.float(*width);
    e.float(*field_margin);
    e.bool(*field_from_factsheet);
    write_shape(e, *shape);
}

fn write_rules(e: &mut Encoder, rules: &Rules) {
    match rules {
        Rules::Baseline => e.byte(0),
        Rules::Traffic {
            types,
            options,
            claims,
        } => {
            // without a limit as before there were claims, so that such a
            // recording is the same, byte for byte
            let limited = *claims != Claims::default();
            e.byte(if limited { 2 } else { 1 });
            e.list(types, write_type);
            let MapOptions {
                sample_step,
                min_overlap,
                clearance,
                protective_field,
            } = *options;
            e.float(sample_step);
            e.float(min_overlap);
            e.float(clearance);
            e.bool(protective_field);
            if limited {
                let Claims {
                    horizon,
                    whole_stretches,
                } = *claims;
                e.option(horizon, |e, nodes| e.index(nodes.get()));
                e.bool(whole_stretches);
            }
        }
    }
}

fn write_pairs(e: &mut Encoder, pairs: &[(usize, usize)]) {
    e.list(pairs, |e, &(a, b)| {
        e.index(a);
        e.index(b);
    });
}

fn write_call(e: &mut Encoder, call: &Call) {
    match call {
        Call::LoadWeight(weight) => {
            e.byte(0);
            e.float(*weight);
        }
        Call::WaitWeight(weight) => {
            e.byte(1);
            e.float(*weight);
        }
        Call::ResendAfter(seconds) => {
            e.byte(9);
            e.float(*seconds);
        }
        Call::Charging(policy) => {
            e.byte(2);
            let ChargePolicy {
                low,
                high,
                critical,
            } = *policy;
            e.float(low);
            e.float(high);
            e.float(critical);
        }
        Call::ChargeBreak(charge_break) => {
            e.byte(8);
            let ChargeBreak {
                from_ms,
                to_ms,
                below,
            } = *charge_break;
            e.signed(from_ms);
            e.signed(to_ms);
            e.float(below);
        }
        Call::Energy { reserve, types } => {
            e.byte(6);
            e.float(*reserve);
            e.list(types, |e, (manufacturer, series, energy)| {
                e.text(manufacturer);
                e.text(series);
                e.float(energy.capacity_wh);
                e.float(energy.drive_wh_per_m);
                e.float(energy.work_w);
                e.float(energy.work_seconds);
            });
        }
        Call::Trays { window, types } => {
            e.byte(7);
            e.option(*window, |e, window| e.index(window));
            e.list(types, |e, (manufacturer, series, trays)| {
                e.text(manufacturer);
                e.text(series);
                e.index(*trays);
            });
        }
        Call::Conflicts(list) => {
            e.byte(3);
            e.list(list, |e, input| {
                let ConflictInput {
                    type_a,
                    type_b,
                    edges,
                } = input;
                e.index(*type_a);
                e.index(*type_b);
                write_pairs(e, edges);
            });
        }
        Call::NodeConflicts(list) => {
            e.byte(4);
            e.list(list, |e, input| {
                let NodeConflictInput {
                    type_node,
                    type_edge,
                    pairs,
                } = input;
                e.index(*type_node);
                e.index(*type_edge);
                write_pairs(e, pairs);
            });
        }
        Call::NodeNodeConflicts(list) => {
            e.byte(5);
            e.list(list, |e, input| {
                let NodeNodeConflictInput {
                    type_a,
                    type_b,
                    pairs,
                } = input;
                e.index(*type_a);
                e.index(*type_b);
                write_pairs(e, pairs);
            });
        }
    }
}

/// Write `setup`. An error if its graph is not the one of its LIF text, since the
/// file holds the text only.
pub(crate) fn write(e: &mut Encoder, setup: &Setup) -> Result<(), Error> {
    let Setup {
        lif,
        config,
        rules,
        dispatch,
        calls,
    } = setup;
    let Config {
        graph,
        robots,
        zones,
        lifts,
        doors,
        areas,
        start,
    } = config;
    if graph_of(lif)? != *graph {
        return Err(Error::Setup(
            "the layout text does not give the graph the controller has".into(),
        ));
    }
    e.text(lif);
    e.list(robots, write_robot);
    e.list(zones, write_site_zones);
    e.list(areas, write_area);
    e.list(lifts, write_lift);
    e.list(doors, write_door);
    let Millis(start) = *start;
    e.signed(start);
    write_rules(e, rules);
    match dispatch {
        Dispatch::Baseline => e.byte(0),
    }
    e.list(calls, write_call);
    Ok(())
}

// ---------------------------------------------------------------------------
// reading

/// A size of a robot, or a distance, that the geometry can work with: finite and at
/// most `limit` either way.
fn within(value: f64, limit: f64) -> Result<f64, Bad> {
    if value.is_finite() && value.abs() <= limit {
        Ok(value)
    } else {
        Err("a size or distance of the setup is out of range")
    }
}

/// The largest length (m) of a robot's outline or of a conflict map's setting.
const LARGEST_SIZE: f64 = 1000.0;

/// The finest sample step (m) of a conflict map: a finer one would take memory
/// without bound.
const FINEST_STEP: f64 = 0.001;

fn read_size(d: &mut Decoder) -> Result<f64, Bad> {
    within(d.float()?, LARGEST_SIZE)
}

fn read_shape(d: &mut Decoder) -> Result<Shape, Bad> {
    match d.byte()? {
        0 => Ok(Shape::Rect {
            cx: read_size(d)?,
            cy: read_size(d)?,
            half_length: read_size(d)?,
            half_width: read_size(d)?,
        }),
        1 => Ok(Shape::Circle {
            cx: read_size(d)?,
            cy: read_size(d)?,
            radius: read_size(d)?,
        }),
        _ => Err("an unknown body outline"),
    }
}

fn read_robot(d: &mut Decoder) -> Result<FleetRobot, Bad> {
    Ok(FleetRobot {
        id: RobotId {
            manufacturer: d.string()?,
            serial_number: d.string()?,
        },
        series: d.string()?,
        kinematics: read_kinematics(d)?,
        shape: read_shape(d)?,
    })
}

fn read_site_zones(d: &mut Decoder, graph: &Graph) -> Result<SiteZones, Bad> {
    let set = read_zone_set(d)?;
    set.check(graph)
        .map_err(|_| "a zone set does not fit the layout")?;
    Ok(SiteZones {
        set: Arc::new(set),
        send: d.bool()?,
    })
}

fn read_area(d: &mut Decoder, graph: &Graph) -> Result<Area, Bad> {
    let node = |d: &mut Decoder| {
        let n = d.index()?;
        if n < graph.nodes.len() {
            Ok(n)
        } else {
            Err("a route area names a node the layout does not have")
        }
    };
    let nodes = d.list(node)?;
    let polygons = d.list(|d| {
        let map = d.index()?;
        if map >= graph.maps.len() {
            return Err("a route area is on a map the layout does not have");
        }
        Ok(AreaPolygon {
            map,
            corners: d.list(|d| Ok((read_coordinate(d)?, read_coordinate(d)?)))?,
        })
    })?;
    let factor = d.float()?;
    if !(factor.is_finite() && factor >= 1.0) {
        return Err("the factor of a route area is not a number of at least 1");
    }
    Ok(Area {
        nodes,
        polygons,
        factor,
        keep_clear: d.bool()?,
        wait_nodes: d.list(node)?,
    })
}

fn read_coordinate(d: &mut Decoder) -> Result<f64, Bad> {
    let value = d.float()?;
    if value.is_finite() {
        Ok(value)
    } else {
        Err("a corner of a route area is not a number")
    }
}

fn read_lift(d: &mut Decoder, graph: &Graph) -> Result<Lift, Bad> {
    let node = |n: usize| {
        if n < graph.nodes.len() {
            Ok(n)
        } else {
            Err("a lift stop names a node the layout does not have")
        }
    };
    Ok(Lift {
        id: d.string()?,
        doors: d.list(Decoder::string)?,
        stops: d.list(|d| {
            Ok(LiftStop {
                node: node(d.index()?)?,
                door: d.index()?,
                waiting: d.option(Decoder::index)?.map(node).transpose()?,
            })
        })?,
    })
}

fn read_door(d: &mut Decoder) -> Result<Door, Bad> {
    Ok(Door {
        id: d.string()?,
        edges: d.list(Decoder::index)?,
    })
}

fn read_type(d: &mut Decoder) -> Result<TypeRef, Bad> {
    Ok(TypeRef {
        name: d.string()?,
        manufacturer: d.string()?,
        series: d.string()?,
        kinematics: read_kinematics(d)?,
        length: read_size(d)?,
        width: read_size(d)?,
        field_margin: read_size(d)?,
        field_from_factsheet: d.bool()?,
        shape: read_shape(d)?,
    })
}

fn read_rules(d: &mut Decoder) -> Result<Rules, Bad> {
    match d.byte()? {
        0 => Ok(Rules::Baseline),
        tag @ (1 | 2) => {
            let types = d.list(read_type)?;
            let options = MapOptions {
                sample_step: read_size(d)?,
                min_overlap: read_size(d)?,
                clearance: read_size(d)?,
                protective_field: d.bool()?,
            };
            if options.sample_step < FINEST_STEP {
                return Err("the sample step of the conflict map is too fine");
            }
            let claims = if tag == 2 {
                read_claims(d)?
            } else {
                Claims::default()
            };
            Ok(Rules::Traffic {
                types,
                options,
                claims,
            })
        }
        _ => Err("unknown traffic rules"),
    }
}

fn read_claims(d: &mut Decoder) -> Result<Claims, Bad> {
    let horizon = d
        .option(Decoder::index)?
        .map(|nodes| NonZeroUsize::new(nodes).ok_or("a claim horizon of no node"))
        .transpose()?;
    Ok(Claims {
        horizon,
        whole_stretches: d.bool()?,
    })
}

fn read_pairs(d: &mut Decoder) -> Result<Vec<(usize, usize)>, Bad> {
    d.list(|d| Ok((d.index()?, d.index()?)))
}

fn read_call(d: &mut Decoder) -> Result<Call, Bad> {
    Ok(match d.byte()? {
        0 => Call::LoadWeight(d.float()?),
        1 => Call::WaitWeight(d.float()?),
        9 => Call::ResendAfter(d.float()?),
        2 => Call::Charging(ChargePolicy {
            low: d.float()?,
            high: d.float()?,
            critical: d.float()?,
        }),
        8 => Call::ChargeBreak(ChargeBreak {
            from_ms: d.signed()?,
            to_ms: d.signed()?,
            below: d.float()?,
        }),
        6 => Call::Energy {
            reserve: d.float()?,
            types: d.list(|d| {
                Ok((
                    d.string()?,
                    d.string()?,
                    TypeEnergy {
                        capacity_wh: d.float()?,
                        drive_wh_per_m: d.float()?,
                        work_w: d.float()?,
                        work_seconds: d.float()?,
                    },
                ))
            })?,
        },
        7 => Call::Trays {
            window: d.option(Decoder::index)?,
            types: d.list(|d| Ok((d.string()?, d.string()?, d.index()?)))?,
        },
        3 => Call::Conflicts(d.list(|d| {
            Ok(ConflictInput {
                type_a: d.index()?,
                type_b: d.index()?,
                edges: read_pairs(d)?,
            })
        })?),
        4 => Call::NodeConflicts(d.list(|d| {
            Ok(NodeConflictInput {
                type_node: d.index()?,
                type_edge: d.index()?,
                pairs: read_pairs(d)?,
            })
        })?),
        5 => Call::NodeNodeConflicts(d.list(|d| {
            Ok(NodeNodeConflictInput {
                type_a: d.index()?,
                type_b: d.index()?,
                pairs: read_pairs(d)?,
            })
        })?),
        _ => return Err("an unknown set-up call"),
    })
}

pub(crate) fn read(d: &mut Decoder) -> Result<Setup, Error> {
    let lif = d.string()?;
    let graph = graph_of(&lif)?;
    let robots = d.list(read_robot)?;
    let zones = d.list(|d| read_site_zones(d, &graph))?;
    let areas = d.list(|d| read_area(d, &graph))?;
    let lifts = d.list(|d| read_lift(d, &graph))?;
    let doors = d.list(read_door)?;
    let start = Millis(d.signed()?);
    let rules = read_rules(d)?;
    let dispatch = match d.byte()? {
        0 => Dispatch::Baseline,
        _ => return Err(Error::from("an unknown dispatcher")),
    };
    let calls = d.list(read_call)?;
    Ok(Setup {
        lif,
        config: Config {
            graph,
            robots,
            zones,
            lifts,
            doors,
            areas,
            start,
        },
        rules,
        dispatch,
        calls,
    })
}
