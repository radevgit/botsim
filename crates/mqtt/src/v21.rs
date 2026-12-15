//! VDA 5050 2.1 for the robots: what they send goes from 3.0.1 to 2.1, what
//! they receive from 2.1 to 3.0.1.
//!
//! In what arrives, an order's `zoneSetId` and the nodes' `mapDescription` have
//! no place in 3.0.1 and are left out. An edge's `startNodeId` and `endNodeId`
//! have none either: they must name the nodes before and after the edge.
//! `rotationAllowed` is the opposite of `reachOrientationBeforeEntering`, the
//! radius of `allowedDeviationXY` becomes a circle, and every instant action
//! gets the blocking type `NONE`, the only one 3.0.1 has for them. Orders and
//! instant actions of version 2.1 are taken, and of 2.0 (read as 2.1: what 2.0
//! lacks is optional there); what the robots send says 2.1.
//!
//! The action that 2.1 calls `initPosition` is `initializePosition` in 3.0.1,
//! and is renamed both ways.
//!
//! 2.1 has less than 3.0.1, so what is sent loses something. Left out:
//! the planned and intermediate paths, zone sets, zone and edge requests, zone
//! action states, the battery current, translations of error texts, and in the
//! factsheet the supported zones, `pauseAllowed`, `cancelAllowed` and the
//! charging levels. The states of instant actions go into `actionStates`, as 2.1
//! has them.
//!
//! Where 2.1 has no such value, the nearest one is taken:
//!
//! - action status `RETRIABLE`: `FAILED`;
//! - operating mode `STARTUP` or `INTERVENED`: `MANUAL`;
//! - error level `URGENT`: `WARNING` (the robot goes on with its order), and
//!   `CRITICAL`: `FATAL` (it cannot);
//! - connection state `HIBERNATING`: `OFFLINE`;
//! - blocking type `SINGLE`: `HARD`.
//!
//! Errors that 2.1 names get its name and its level, `WARNING`; the others keep
//! their name.

use botsim_model::protocol::PROTOCOL_VERSION;
use vda5050::v2::common as v2_common;
use vda5050::v2::connection as v2_connection;
use vda5050::v2::factsheet as v2_factsheet;
use vda5050::v2::instant_actions as v2_instant;
use vda5050::v2::order as v2_order;
use vda5050::v2::state as v2_state;
use vda5050::{common, connection as v3_connection, factsheet as v3_factsheet, state as v3_state};
use vda5050::{instant_actions as v3_instant, order as v3_order};

/// The `version` of the converted messages that a robot sends.
pub const VERSION: &str = "2.1.0";

/// An `order` message that has arrived. An error is why it cannot be taken.
pub fn order(m: &v2_order::Order) -> Result<v3_order::Order, String> {
    check_version(&m.version)?;
    for (i, edge) in m.edges.iter().enumerate() {
        // (wrong counts of nodes and edges are the translator's to refuse)
        let ends = [
            (&edge.start_node_id, m.nodes.get(i)),
            (&edge.end_node_id, m.nodes.get(i + 1)),
        ];
        for (named, node) in ends {
            if node.is_some_and(|n| n.node_id != *named) {
                return Err(format!(
                    "edge {} names the node {named}, which is not at its end",
                    edge.edge_id
                ));
            }
        }
    }
    Ok(v3_order::Order {
        header_id: m.header_id,
        timestamp: m.timestamp.clone(),
        version: PROTOCOL_VERSION.to_string(),
        manufacturer: m.manufacturer.clone(),
        serial_number: m.serial_number.clone(),
        order_id: m.order_id.clone(),
        order_update_id: m.order_update_id,
        order_description: None,
        nodes: m.nodes.iter().map(order_node).collect(),
        edges: m.edges.iter().map(order_edge).collect(),
    })
}

/// An `instantActions` message that has arrived.
pub fn instant_actions(
    m: &v2_instant::InstantActions,
) -> Result<v3_instant::InstantActions, String> {
    check_version(&m.version)?;
    let one = |a: &v2_common::Action| v3_instant::InstantAction {
        action_type: incoming_action_type(&a.action_type),
        action_id: a.action_id.clone(),
        action_descriptor: a.action_description.clone(),
        blocking_type: v3_instant::InstantBlockingType::None,
        action_parameters: a.action_parameters.as_deref().map(parameters),
        retriable: None,
    };
    Ok(v3_instant::InstantActions {
        header_id: m.header_id,
        timestamp: m.timestamp.clone(),
        version: PROTOCOL_VERSION.to_string(),
        manufacturer: m.manufacturer.clone(),
        serial_number: m.serial_number.clone(),
        actions: m.actions.iter().map(one).collect(),
    })
}

/// The converted message says 3.0.1, so the version is checked here.
fn check_version(version: &str) -> Result<(), String> {
    if version.starts_with("2.1.") || version.starts_with("2.0.") {
        Ok(())
    } else {
        Err(format!("version {version} is not 2.0 or 2.1"))
    }
}

fn incoming_action_type(name: &str) -> String {
    match name {
        "initPosition" => "initializePosition",
        other => other,
    }
    .to_string()
}

fn outgoing_action_type(name: &str) -> String {
    match name {
        "initializePosition" => "initPosition",
        other => other,
    }
    .to_string()
}

fn parameters(list: &[v2_common::ActionParameter]) -> Vec<common::ActionParameter> {
    let one = |p: &v2_common::ActionParameter| common::ActionParameter {
        key: p.key.clone(),
        value: p.value.clone(),
    };
    list.iter().map(one).collect()
}

fn order_action(a: &v2_common::Action) -> v3_order::Action {
    use common::BlockingType as To;
    use v2_common::BlockingType as From;
    v3_order::Action {
        action_type: incoming_action_type(&a.action_type),
        action_id: a.action_id.clone(),
        action_descriptor: a.action_description.clone(),
        blocking_type: match a.blocking_type {
            From::None => To::None,
            From::Soft => To::Soft,
            From::Hard => To::Hard,
        },
        action_parameters: a.action_parameters.as_deref().map(parameters),
        retriable: None,
    }
}

fn order_node(n: &v2_order::Node) -> v3_order::Node {
    let circle = |r: f64| v3_order::AllowedDeviationXy {
        a: r,
        b: r,
        theta: 0.0,
    };
    v3_order::Node {
        node_id: n.node_id.clone(),
        sequence_id: n.sequence_id,
        node_descriptor: n.node_description.clone(),
        released: n.released,
        node_position: n.node_position.as_ref().map(|p| v3_order::NodePosition {
            x: p.x,
            y: p.y,
            theta: p.theta,
            allowed_deviation_xy: p.allowed_deviation_xy.map(circle),
            allowed_deviation_theta: p.allowed_deviation_theta,
            map_id: p.map_id.clone(),
        }),
        actions: n.actions.iter().map(order_action).collect(),
    }
}

fn order_edge(e: &v2_order::Edge) -> v3_order::Edge {
    let trajectory = |t: &v2_common::Trajectory| common::Trajectory {
        degree: t.degree,
        knot_vector: Some(t.knot_vector.clone()),
        control_points: t
            .control_points
            .iter()
            .map(|p| common::ControlPoint {
                x: p.x,
                y: p.y,
                weight: p.weight,
            })
            .collect(),
    };
    let corridor = |c: &v2_order::Corridor| v3_order::Corridor {
        left_width: c.left_width,
        right_width: c.right_width,
        corridor_reference_point: c.corridor_ref_point.map(|p| match p {
            v2_order::CorridorRefPoint::KinematicCenter => {
                v3_order::CorridorReferencePoint::KinematicCenter
            }
            v2_order::CorridorRefPoint::Contour => v3_order::CorridorReferencePoint::Contour,
        }),
        release_required: None,
        release_loss_behavior: None,
    };
    v3_order::Edge {
        edge_id: e.edge_id.clone(),
        sequence_id: e.sequence_id,
        edge_descriptor: e.edge_description.clone(),
        released: e.released,
        maximum_speed: e.max_speed,
        maximum_mobile_robot_height: e.max_height,
        minimum_load_handling_device_height: e.min_height,
        orientation: e.orientation,
        orientation_type: e.orientation_type.map(|t| match t {
            v2_order::OrientationType::Global => v3_order::OrientationType::Global,
            v2_order::OrientationType::Tangential => v3_order::OrientationType::Tangential,
        }),
        direction: e.direction.clone(),
        reach_orientation_before_entering: e.rotation_allowed.map(|allowed| !allowed),
        maximum_rotation_speed: e.max_rotation_speed,
        trajectory: e.trajectory.as_ref().map(trajectory),
        length: e.length,
        corridor: e.corridor.as_ref().map(corridor),
        actions: e.actions.iter().map(order_action).collect(),
    }
}

/// A `connection` message.
pub fn connection(m: &v3_connection::Connection) -> v2_connection::Connection {
    use v2_connection::ConnectionState as To;
    use v3_connection::ConnectionState as From;
    v2_connection::Connection {
        header_id: m.header_id,
        timestamp: m.timestamp.clone(),
        version: VERSION.to_string(),
        manufacturer: m.manufacturer.clone(),
        serial_number: m.serial_number.clone(),
        connection_state: match m.connection_state {
            From::Online => To::Online,
            From::Offline | From::Hibernating => To::Offline,
            From::ConnectionBroken => To::ConnectionBroken,
        },
    }
}

/// A `state` message.
pub fn state(m: &v3_state::State) -> v2_state::State {
    let actions = m.action_states.iter().chain(&m.instant_action_states);
    v2_state::State {
        header_id: m.header_id,
        timestamp: m.timestamp.clone(),
        version: VERSION.to_string(),
        manufacturer: m.manufacturer.clone(),
        serial_number: m.serial_number.clone(),
        maps: m.maps.as_ref().map(|l| l.iter().map(map).collect()),
        order_id: m.order_id.clone(),
        order_update_id: m.order_update_id,
        zone_set_id: None,
        last_node_id: m.last_node_id.clone(),
        last_node_sequence_id: m.last_node_sequence_id,
        node_states: m.node_states.iter().map(node_state).collect(),
        edge_states: m.edge_states.iter().map(edge_state).collect(),
        agv_position: m.mobile_robot_position.as_ref().map(position),
        velocity: m.velocity.as_ref().map(|v| v2_common::Velocity {
            vx: v.vx,
            vy: v.vy,
            omega: v.omega,
        }),
        loads: m.loads.as_ref().map(|l| l.iter().map(load).collect()),
        driving: m.driving,
        paused: m.paused,
        new_base_request: m.new_base_request,
        distance_since_last_node: m.distance_since_last_node,
        action_states: actions.map(action_state).collect(),
        battery_state: v2_state::BatteryState {
            battery_charge: m.power_supply.state_of_charge,
            battery_voltage: m.power_supply.battery_voltage,
            battery_health: m.power_supply.battery_health,
            charging: m.power_supply.charging,
            reach: m.power_supply.range,
        },
        operating_mode: operating_mode(m.operating_mode),
        errors: m.errors.iter().map(error).collect(),
        information: m
            .information
            .as_ref()
            .map(|l| l.iter().map(information).collect()),
        safety_state: safety_state(&m.safety_state),
    }
}

fn map(m: &v3_state::MapInfo) -> v2_state::Map {
    v2_state::Map {
        map_id: m.map_id.clone(),
        map_version: m.map_version.clone(),
        map_description: m.map_descriptor.clone(),
        map_status: match m.map_status {
            v3_state::EnabledStatus::Enabled => v2_state::MapStatus::Enabled,
            v3_state::EnabledStatus::Disabled => v2_state::MapStatus::Disabled,
        },
    }
}

fn node_state(n: &v3_state::NodeState) -> v2_state::NodeState {
    v2_state::NodeState {
        node_id: n.node_id.clone(),
        sequence_id: n.sequence_id,
        node_description: n.node_descriptor.clone(),
        released: n.released,
        node_position: n.node_position.as_ref().map(|p| v2_common::NodePosition {
            x: p.x,
            y: p.y,
            theta: p.theta,
            allowed_deviation_xy: None,
            allowed_deviation_theta: None,
            map_id: p.map_id.clone(),
            map_description: None,
        }),
    }
}

fn edge_state(e: &v3_state::EdgeState) -> v2_state::EdgeState {
    v2_state::EdgeState {
        edge_id: e.edge_id.clone(),
        sequence_id: e.sequence_id,
        edge_description: e.edge_descriptor.clone(),
        released: e.released,
        // 2.1 wants the knot vector: a trajectory without one is left out
        trajectory: e.trajectory.as_ref().and_then(trajectory),
    }
}

fn trajectory(t: &common::Trajectory) -> Option<v2_common::Trajectory> {
    let control_points = t.control_points.iter().map(|p| v2_common::ControlPoint {
        x: p.x,
        y: p.y,
        weight: p.weight,
    });
    Some(v2_common::Trajectory {
        degree: t.degree,
        knot_vector: t.knot_vector.clone()?,
        control_points: control_points.collect(),
    })
}

fn position(p: &common::MobileRobotPosition) -> v2_common::AgvPosition {
    v2_common::AgvPosition {
        position_initialized: p.localized,
        localization_score: p.localization_score,
        deviation_range: p.deviation_range,
        x: p.x,
        y: p.y,
        theta: p.theta,
        map_id: p.map_id.clone(),
        map_description: None,
    }
}

fn load(l: &v3_state::Load) -> v2_state::Load {
    v2_state::Load {
        load_id: l.load_id.clone(),
        load_type: l.load_type.clone(),
        load_position: l.load_position.clone(),
        bounding_box_reference: l.bounding_box_reference.as_ref().map(bounding_box),
        load_dimensions: l.load_dimensions.as_ref().map(dimensions),
        weight: l.weight,
    }
}

fn bounding_box(b: &common::BoundingBoxReference) -> v2_common::BoundingBoxReference {
    v2_common::BoundingBoxReference {
        x: b.x,
        y: b.y,
        z: b.z,
        theta: b.theta,
    }
}

fn dimensions(d: &common::LoadDimensions) -> v2_common::LoadDimensions {
    v2_common::LoadDimensions {
        length: d.length,
        width: d.width,
        height: d.height,
    }
}

fn action_state(a: &v3_state::ActionState) -> v2_state::ActionState {
    use v2_state::ActionStatus as To;
    use v3_state::ActionStatus as From;
    v2_state::ActionState {
        action_id: a.action_id.clone(),
        action_type: a.action_type.as_deref().map(outgoing_action_type),
        action_description: a.action_descriptor.clone(),
        action_status: match a.action_status {
            From::Waiting => To::Waiting,
            From::Initializing => To::Initializing,
            From::Running => To::Running,
            From::Paused => To::Paused,
            From::Finished => To::Finished,
            From::Retriable | From::Failed => To::Failed,
        },
        result_description: a.action_result.clone(),
    }
}

fn operating_mode(mode: v3_state::OperatingMode) -> v2_state::OperatingMode {
    use v2_state::OperatingMode as To;
    use v3_state::OperatingMode as From;
    match mode {
        From::Automatic => To::Automatic,
        From::Semiautomatic => To::Semiautomatic,
        From::Startup | From::Intervened | From::Manual => To::Manual,
        From::Service => To::Service,
        From::TeachIn => To::TeachIn,
    }
}

/// The name 2.1 gives to an error (§6.6.3, §6.6.4), if it names it. 2.1 has
/// each of these as a warning.
fn named_in_2_1(name: &str) -> Option<&'static str> {
    Some(match name {
        "NO_ORDER_TO_CANCEL" => "noOrderToCancel",
        "VALIDATION_FAILURE" => "validationError",
        "UNSUPPORTED_PARAMETER" | "INVALID_ORDER_ACTION" => "orderError",
        "OUTDATED_ORDER_UPDATE" | "SAME_ORDER_UPDATE_ID" | "ORDER_UPDATE_FOLLOWING_CANCEL" => {
            "orderUpdateError"
        }
        _ => return None,
    })
}

fn references(list: &[v3_state::Reference]) -> Vec<v2_state::Reference> {
    let one = |r: &v3_state::Reference| v2_state::Reference {
        reference_key: r.reference_key.clone(),
        reference_value: r.reference_value.clone(),
    };
    list.iter().map(one).collect()
}

fn error(e: &v3_state::StateError) -> v2_state::Error {
    use v2_state::ErrorLevel as To;
    use v3_state::ErrorLevel as From;
    let named = named_in_2_1(&e.error_type);
    let error_level = match e.error_level {
        _ if named.is_some() => To::Warning,
        From::Warning | From::Urgent => To::Warning,
        From::Critical | From::Fatal => To::Fatal,
    };
    v2_state::Error {
        error_type: named.unwrap_or(&e.error_type).to_string(),
        error_references: e.error_references.as_deref().map(references),
        error_description: e.error_description.clone(),
        error_hint: e.error_hint.clone(),
        error_level,
    }
}

fn information(i: &v3_state::StateInfo) -> v2_state::Info {
    v2_state::Info {
        info_type: i.info_type.clone(),
        info_references: i.info_references.as_deref().map(references),
        info_description: i.info_descriptor.clone(),
        info_level: match i.info_level {
            v3_state::InfoLevel::Info => v2_state::InfoLevel::Info,
            v3_state::InfoLevel::Debug => v2_state::InfoLevel::Debug,
        },
    }
}

fn safety_state(s: &v3_state::SafetyState) -> v2_state::SafetyState {
    use v2_state::EStop as To;
    use v3_state::EmergencyStop as From;
    v2_state::SafetyState {
        e_stop: match s.active_emergency_stop {
            From::Manual => To::Manual,
            From::Remote => To::Remote,
            From::None => To::None,
        },
        field_violation: s.field_violation,
    }
}

/// A `factsheet` message. 2.1 has closed lists of kinematics, classes and wheel
/// types where 3.0.1 has free text: a value outside them is an error.
pub fn factsheet(m: &v3_factsheet::Factsheet) -> Result<v2_factsheet::Factsheet, String> {
    let t = &m.type_specification;
    let p = &m.physical_parameters;
    let agv_kinematic = match t.mobile_robot_kinematics.as_str() {
        "DIFFERENTIAL" => v2_factsheet::AgvKinematic::Diff,
        "OMNIDIRECTIONAL" => v2_factsheet::AgvKinematic::Omni,
        "THREE_WHEEL" => v2_factsheet::AgvKinematic::ThreeWheel,
        other => return Err(format!("2.1 has no kinematics \"{other}\"")),
    };
    let agv_class = match t.mobile_robot_class.as_str() {
        "FORKLIFT" => v2_factsheet::AgvClass::Forklift,
        "CONVEYOR" => v2_factsheet::AgvClass::Conveyor,
        "TUGGER" => v2_factsheet::AgvClass::Tugger,
        "CARRIER" => v2_factsheet::AgvClass::Carrier,
        other => return Err(format!("2.1 has no robot class \"{other}\"")),
    };
    Ok(v2_factsheet::Factsheet {
        header_id: Some(m.header_id),
        timestamp: Some(m.timestamp.clone()),
        version: VERSION.to_string(),
        manufacturer: m.manufacturer.clone(),
        serial_number: m.serial_number.clone(),
        type_specification: v2_factsheet::TypeSpecification {
            series_name: t.series_name.clone(),
            series_description: t.series_description.clone(),
            agv_kinematic,
            agv_class,
            max_load_mass: t.maximum_load_mass,
            localization_types: t.localization_types.clone(),
            navigation_types: t.navigation_types.clone(),
        },
        physical_parameters: v2_factsheet::PhysicalParameters {
            speed_min: p.minimum_speed,
            speed_max: p.maximum_speed,
            angular_speed_min: p.minimum_angular_speed,
            angular_speed_max: p.maximum_angular_speed,
            acceleration_max: p.maximum_acceleration,
            deceleration_max: p.maximum_deceleration,
            height_min: Some(p.minimum_height),
            height_max: p.maximum_height,
            width: p.width,
            length: p.length,
        },
        protocol_limits: protocol_limits(&m.protocol_limits),
        protocol_features: protocol_features(&m.protocol_features),
        agv_geometry: geometry(&m.mobile_robot_geometry)?,
        load_specification: load_specification(&m.load_specification),
        vehicle_config: m.mobile_robot_configuration.as_ref().map(configuration),
    })
}

fn protocol_limits(l: &v3_factsheet::ProtocolLimits) -> v2_factsheet::ProtocolLimits {
    let s = &l.maximum_string_lengths;
    let a = &l.maximum_array_lengths;
    let t = &l.timing;
    v2_factsheet::ProtocolLimits {
        max_string_lens: v2_factsheet::MaxStringLens {
            msg_len: s.maximum_message_length,
            topic_serial_len: s.maximum_topic_serial_length,
            topic_elem_len: s.maximum_topic_element_length,
            id_len: s.maximum_id_length,
            id_numerical_only: s.id_numerical_only,
            enum_len: None,
            load_id_len: s.maximum_load_id_length,
        },
        max_array_lens: v2_factsheet::MaxArrayLens {
            order_nodes: a.order_nodes,
            order_edges: a.order_edges,
            node_actions: a.node_actions,
            edge_actions: a.edge_actions,
            actions_actions_parameters: a.action_action_parameters,
            instant_actions: a.instant_actions,
            trajectory_knot_vector: a.trajectory_knot_vector,
            trajectory_control_points: a.trajectory_control_points,
            state_node_states: a.state_node_states,
            state_edge_states: a.state_edge_states,
            state_loads: a.state_loads,
            state_action_states: a.state_action_states,
            state_errors: a.state_errors,
            state_information: a.state_information,
            error_error_references: a.error_error_references,
            information_info_references: a.information_info_references,
        },
        timing: v2_factsheet::Timing {
            min_order_interval: t.minimum_order_interval,
            min_state_interval: t.minimum_state_interval,
            default_state_interval: t.default_state_interval,
            visualization_interval: t.visualization_interval,
        },
    }
}

fn blocking_types(list: &[common::BlockingType]) -> Vec<v2_common::BlockingType> {
    use common::BlockingType as From;
    use v2_common::BlockingType as To;
    let mut all = Vec::new();
    for b in list {
        let b = match b {
            From::None => To::None,
            From::Soft => To::Soft,
            From::Single | From::Hard => To::Hard,
        };
        if !all.contains(&b) {
            all.push(b);
        }
    }
    all
}

/// The action, unless it is only for zones, which 2.1 does not have.
fn action(a: &v3_factsheet::MobileRobotAction) -> Option<v2_factsheet::AgvAction> {
    use v2_factsheet::ActionScope as To;
    use v3_factsheet::ActionScope as From;
    let action_scopes: Vec<To> = a
        .action_scopes
        .iter()
        .filter_map(|s| match s {
            From::Instant => Some(To::Instant),
            From::Node => Some(To::Node),
            From::Edge => Some(To::Edge),
            From::Zone => None,
        })
        .collect();
    if action_scopes.is_empty() {
        return None;
    }
    let parameter = |p: &v3_factsheet::ActionParameterSpec| {
        use v2_factsheet::ValueDataType as To;
        use v3_factsheet::ValueDataType as From;
        v2_factsheet::ActionParameterSpec {
            key: p.key.clone(),
            value_data_type: match p.value_data_type {
                From::Bool => To::Bool,
                From::Number => To::Number,
                From::Integer => To::Integer,
                From::String => To::String,
                From::Object => To::Object,
                From::Array => To::Array,
            },
            description: p.description.clone(),
            is_optional: p.is_optional,
        }
    };
    Some(v2_factsheet::AgvAction {
        action_type: outgoing_action_type(&a.action_type),
        action_description: a.action_description.clone(),
        action_scopes,
        action_parameters: a
            .action_parameters
            .as_ref()
            .map(|l| l.iter().map(parameter).collect()),
        result_description: a.action_result.clone(),
        blocking_types: a.blocking_types.as_deref().map(blocking_types),
    })
}

fn protocol_features(f: &v3_factsheet::ProtocolFeatures) -> v2_factsheet::ProtocolFeatures {
    let optional = |o: &v3_factsheet::OptionalParameter| v2_factsheet::OptionalParameter {
        parameter: o.parameter.clone(),
        support: match o.support {
            v3_factsheet::Support::Supported => v2_factsheet::Support::Supported,
            v3_factsheet::Support::Required => v2_factsheet::Support::Required,
        },
        description: o.description.clone(),
    };
    v2_factsheet::ProtocolFeatures {
        optional_parameters: f.optional_parameters.iter().map(optional).collect(),
        agv_actions: f.mobile_robot_actions.iter().filter_map(action).collect(),
    }
}

fn geometry(g: &v3_factsheet::MobileRobotGeometry) -> Result<v2_factsheet::AgvGeometry, String> {
    let wheel = |w: &v3_factsheet::WheelDefinition| {
        let wheel_type = match w.wheel_type.as_str() {
            "DRIVE" => v2_factsheet::WheelType::Drive,
            "CASTER" => v2_factsheet::WheelType::Caster,
            "FIXED" => v2_factsheet::WheelType::Fixed,
            "MECANUM" => v2_factsheet::WheelType::Mecanum,
            other => return Err(format!("2.1 has no wheel type \"{other}\"")),
        };
        Ok(v2_factsheet::WheelDefinition {
            wheel_type,
            is_active_driven: w.is_active_driven,
            is_active_steered: w.is_active_steered,
            position: v2_factsheet::WheelPosition {
                x: w.position.x,
                y: w.position.y,
                theta: w.position.theta,
            },
            diameter: w.diameter,
            width: w.width,
            center_displacement: w.center_displacement,
            constraints: w.constraints.clone(),
        })
    };
    let outline = |e: &v3_factsheet::Envelope2d| v2_factsheet::Envelope2d {
        set: e.envelope_2d_id.clone(),
        polygon_points: e
            .vertices
            .iter()
            .map(|p| v2_factsheet::PolygonPoint { x: p.x, y: p.y })
            .collect(),
        description: e.description.clone(),
    };
    let solid = |e: &v3_factsheet::Envelope3d| v2_factsheet::Envelope3d {
        set: e.envelope_3d_id.clone(),
        format: e.format.clone(),
        data: e.data.clone(),
        url: e.url.clone(),
        description: e.description.clone(),
    };
    Ok(v2_factsheet::AgvGeometry {
        wheel_definitions: g
            .wheel_definitions
            .as_ref()
            .map(|l| l.iter().map(wheel).collect::<Result<_, String>>())
            .transpose()?,
        envelopes_2d: g
            .envelopes2d
            .as_ref()
            .map(|l| l.iter().map(outline).collect()),
        envelopes_3d: g
            .envelopes3d
            .as_ref()
            .map(|l| l.iter().map(solid).collect()),
    })
}

fn load_specification(l: &v3_factsheet::LoadSpecification) -> v2_factsheet::LoadSpecification {
    let set = |s: &v3_factsheet::LoadSet| v2_factsheet::LoadSet {
        set_name: s.set_name.clone(),
        load_type: s.load_type.clone(),
        load_positions: s.load_positions.clone(),
        bounding_box_reference: s.bounding_box_reference.as_ref().map(bounding_box),
        load_dimensions: s.load_dimensions.as_ref().map(dimensions),
        max_weight: s.maximum_weight,
        min_loadhandling_height: s.minimum_loadhandling_height,
        max_loadhandling_height: s.maximum_loadhandling_height,
        min_loadhandling_depth: s.minimum_loadhandling_depth,
        max_loadhandling_depth: s.maximum_loadhandling_depth,
        min_loadhandling_tilt: s.minimum_loadhandling_tilt,
        max_loadhandling_tilt: s.maximum_loadhandling_tilt,
        agv_speed_limit: s.maximum_speed,
        agv_acceleration_limit: s.maximum_acceleration,
        agv_deceleration_limit: s.maximum_deceleration,
        pick_time: s.pick_time,
        drop_time: s.drop_time,
        description: s.description.clone(),
    };
    v2_factsheet::LoadSpecification {
        load_positions: l.load_positions.clone(),
        load_sets: l.load_sets.as_ref().map(|s| s.iter().map(set).collect()),
    }
}

fn configuration(c: &v3_factsheet::MobileRobotConfiguration) -> v2_factsheet::VehicleConfig {
    let version = |v: &v3_factsheet::Version| v2_factsheet::VersionInfo {
        key: v.key.clone(),
        value: v.value.clone(),
    };
    v2_factsheet::VehicleConfig {
        versions: c.versions.as_ref().map(|l| l.iter().map(version).collect()),
        network: c.network.as_ref().map(|n| v2_factsheet::Network {
            dns_servers: n.dns_servers.clone(),
            local_ip_address: n.local_ip_address.clone(),
            ntp_servers: n.ntp_servers.clone(),
            netmask: n.netmask.clone(),
            default_gateway: n.default_gateway.clone(),
        }),
    }
}
