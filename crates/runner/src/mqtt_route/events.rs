//! When a robot's `state` goes out (VDA 5050 §6.6): when something happened, and
//! at least every 30 seconds. Position and speed changing is no event.

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use botsim_model::robot::RobotId;
use vda5050::state::{ActionStatus, ErrorLevel, Reference, State, StateError};

/// The longest time without a state.
const LONGEST: Duration = Duration::from_secs(30);

/// What a robot sent last.
struct Sent {
    robot: RobotId,
    events: State,
    header_id: u32,
    /// The world's time, and the computer's (for a run slower than real time).
    world_ms: i64,
    at: Instant,
    /// Something happened that the state may not show.
    due: bool,
}

/// An order, or another message, refused before the robot's simulator saw it.
struct Refused {
    robot: RobotId,
    /// What the warning names: the order, or the topic.
    references: Vec<(String, String)>,
    reason: String,
    /// The order the robot had then: with another one the warning goes.
    had: (String, u32),
}

/// The instant actions of a 2.1 robot that are over and done with: 2.1 keeps
/// them in the state only until the next order (§6.10.6).
struct Instant21 {
    robot: RobotId,
    order_id: String,
    /// Sent `FINISHED` or `FAILED`: they go with the next order.
    reported: BTreeSet<String>,
    /// Gone from the state.
    gone: BTreeSet<String>,
}

/// What the robots sent last.
#[derive(Default)]
pub(super) struct Events {
    /// For 2.1 robots, their instant actions; `None` for 3.0.1, which keeps them.
    cleared: Option<Vec<Instant21>>,
    sent: Vec<Sent>,
    /// The last refused order of each robot that has not had another since.
    refused: Vec<Refused>,
    /// The `factsheetRequest`s answered: the robot and the `actionId`.
    answered: Vec<(RobotId, String)>,
}

impl Events {
    /// For robots that speak 2.1 (`v21`) or 3.0.1.
    pub(super) fn new(v21: bool) -> Events {
        Events {
            cleared: v21.then(Vec::new),
            ..Events::default()
        }
    }

    /// Do the robots speak 2.1?
    pub(super) fn speaks_21(&self) -> bool {
        self.cleared.is_some()
    }

    /// Take out of a 2.1 robot's `state` the instant actions that are over: those
    /// sent as over before the robot's order, the one `state` names, was new. One
    /// that no state has shown yet stays.
    pub(super) fn drop_old_instant_actions(&mut self, state: &mut State) {
        let Some(robots) = self.cleared.as_mut() else {
            return;
        };
        let robot = RobotId::new(&state.manufacturer, &state.serial_number);
        let Some(r) = robots.iter_mut().find(|r| r.robot == robot) else {
            robots.push(Instant21 {
                robot,
                order_id: state.order_id.clone(),
                reported: BTreeSet::new(),
                gone: BTreeSet::new(),
            });
            return;
        };
        if r.order_id != state.order_id {
            r.order_id.clone_from(&state.order_id);
            r.gone.append(&mut r.reported);
        }
        state
            .instant_action_states
            .retain(|a| !r.gone.contains(&a.action_id));
    }

    /// `state` has gone out.
    pub(super) fn went_out(&mut self, state: &State) {
        let Some(robots) = self.cleared.as_mut() else {
            return;
        };
        let robot = RobotId::new(&state.manufacturer, &state.serial_number);
        if let Some(r) = robots.iter_mut().find(|r| r.robot == robot) {
            let over = state.instant_action_states.iter().filter(|a| {
                matches!(
                    a.action_status,
                    ActionStatus::Finished | ActionStatus::Failed
                )
            });
            r.reported.extend(over.map(|a| a.action_id.clone()));
        }
    }

    /// The robot got an order: its next state goes out even if it shows nothing
    /// new (an order it has had).
    pub(super) fn order_arrived(&mut self, robot: &RobotId) {
        if let Some(sent) = self.sent.iter_mut().find(|s| s.robot == *robot) {
            sent.due = true;
        }
    }

    /// The robot refused an order. Its state warns of it from now on.
    pub(super) fn order_refused(
        &mut self,
        robot: RobotId,
        order_id: String,
        order_update_id: u32,
        reason: String,
    ) {
        let had = self.sent.iter().find(|s| s.robot == robot).map_or_else(
            || (String::new(), 0),
            |s| (s.events.order_id.clone(), s.events.order_update_id),
        );
        // (also when the same order is refused again)
        self.order_arrived(&robot);
        self.refused.retain(|r| r.robot != robot);
        let references = vec![
            ("orderId".to_string(), order_id),
            ("orderUpdateId".to_string(), order_update_id.to_string()),
        ];
        self.refused.push(Refused {
            robot,
            references,
            reason,
            had,
        });
    }

    /// A message to the robot could not be read (2.1). Its state warns of it, as
    /// of a refused order, and names the topic.
    pub(super) fn unreadable(&mut self, robot: RobotId, topic: String, reason: String) {
        let had = self.sent.iter().find(|s| s.robot == robot).map_or_else(
            || (String::new(), 0),
            |s| (s.events.order_id.clone(), s.events.order_update_id),
        );
        self.order_arrived(&robot);
        self.refused.retain(|r| r.robot != robot);
        self.refused.push(Refused {
            robot,
            references: vec![(
                "topic".to_string(),
                topic.rsplit('/').next().unwrap_or_default().to_string(),
            )],
            reason,
            had,
        });
    }

    /// Put into `state` the warning of its robot's refused order, unless the
    /// robot has taken an order since (VDA 5050 2.1 §6.6.4).
    pub(super) fn add_refused(&mut self, state: &mut State) {
        let robot = RobotId::new(&state.manufacturer, &state.serial_number);
        self.refused.retain(|r| {
            r.robot != robot || (r.had.0 == state.order_id && r.had.1 == state.order_update_id)
        });
        let Some(refused) = self.refused.iter().find(|r| r.robot == robot) else {
            return;
        };
        let references = refused
            .references
            .iter()
            .map(|(key, value)| Reference {
                reference_key: key.clone(),
                reference_value: value.clone(),
            })
            .collect();
        state.errors.push(StateError {
            error_type: "VALIDATION_FAILURE".to_string(),
            error_references: Some(references),
            error_description: Some(refused.reason.clone()),
            error_description_translations: None,
            error_hint: None,
            error_hint_translations: None,
            error_level: ErrorLevel::Warning,
        });
    }

    /// Has `state` a finished `factsheetRequest` that is not answered yet? If so,
    /// the `headerId` of the factsheet to send now (the first, sent without a
    /// request, had 0).
    pub(super) fn factsheet_asked(&mut self, state: &State) -> Option<u32> {
        let robot = RobotId::new(&state.manufacturer, &state.serial_number);
        let before = self.answered.len();
        for action in &state.instant_action_states {
            let asked = action.action_type.as_deref() == Some("factsheetRequest")
                && action.action_status == ActionStatus::Finished;
            let known = |(r, id): &(RobotId, String)| *r == robot && *id == action.action_id;
            if asked && !self.answered.iter().any(known) {
                self.answered
                    .push((robot.clone(), action.action_id.clone()));
            }
        }
        let new = self.answered.len() > before;
        let count = self.answered.iter().filter(|(r, _)| *r == robot).count();
        new.then(|| u32::try_from(count).unwrap_or(u32::MAX))
    }

    /// Does `state` go out at the world's time `now_ms`? If so it gets the next
    /// `headerId`. `min_ms` is the robot's shortest time between two states
    /// (factsheet `minimumStateInterval`): what happens sooner waits.
    pub(super) fn take(&mut self, state: &mut State, now_ms: i64, min_ms: i64) -> bool {
        let robot = RobotId::new(&state.manufacturer, &state.serial_number);
        let events = events_of(state);
        let Some(sent) = self.sent.iter_mut().find(|s| s.robot == robot) else {
            state.header_id = 0;
            self.sent.push(Sent {
                robot,
                events,
                header_id: 0,
                world_ms: now_ms,
                at: Instant::now(),
                due: false,
            });
            return true;
        };
        let since = now_ms.saturating_sub(sent.world_ms);
        let late = since >= LONGEST.as_millis() as i64 || sent.at.elapsed() >= LONGEST;
        if !late && (since < min_ms || (!sent.due && sent.events == events)) {
            return false;
        }
        sent.header_id = sent.header_id.wrapping_add(1);
        state.header_id = sent.header_id;
        sent.events = events;
        sent.world_ms = now_ms;
        sent.at = Instant::now();
        sent.due = false;
        true
    }
}

/// `state` without what changes all the time.
fn events_of(state: &State) -> State {
    let mut events = state.clone();
    events.header_id = 0;
    events.timestamp.clear();
    events.mobile_robot_position = None;
    events.velocity = None;
    events.planned_path = None;
    events.intermediate_path = None;
    events.distance_since_last_node = None;
    events.information = None;
    let power = &mut events.power_supply;
    power.state_of_charge = 0.0;
    power.battery_voltage = None;
    power.battery_current = None;
    power.range = None;
    events
}
