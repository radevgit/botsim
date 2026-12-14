//! When a robot's `state` goes out (VDA 5050 §6.6): when something happened, and
//! at least every 30 seconds. Position and speed changing is no event.

use std::time::{Duration, Instant};

use botsim_model::robot::RobotId;
use vda5050::state::{ActionStatus, State};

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

/// What the robots sent last.
#[derive(Default)]
pub(super) struct Events {
    sent: Vec<Sent>,
    /// The `factsheetRequest`s answered: the robot and the `actionId`.
    answered: Vec<(RobotId, String)>,
}

impl Events {
    /// The robot got an order: its next state goes out even if it shows nothing
    /// new (an order it has had).
    pub(super) fn order_arrived(&mut self, robot: &RobotId) {
        if let Some(sent) = self.sent.iter_mut().find(|s| s.robot == *robot) {
            sent.due = true;
        }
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
