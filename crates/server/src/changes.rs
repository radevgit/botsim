//! What a cycle changed, for later steps to work on
//! ([`Controller::changes`](crate::controller::Controller::changes)).
//!
//! **Only two things are listed:** the robots with a new report, and the robots
//! whose route changed. There is no list of lifts, doors, jobs or of what the
//! traffic rules hold: do not take a robot that is in neither list, or anything
//! that is no robot, as unchanged in other ways.
//!
//! The lists are of the last cycle ([`Controller::step`]); they are empty before
//! the first. Robots are numbers as everywhere in the controller (their places in
//! [`Config::robots`](crate::cycle::Config::robots)), ascending, each once.
//!
//! The controller reads one of them itself: [`Changes::reported`] at the start of
//! the next cycle, to know whose report is no longer new. Nothing reads
//! [`Changes::routes`] yet. Every step still goes over the whole fleet.
//!
//! [`Controller::step`]: crate::controller::Controller::step

/// The robots a cycle changed (see the module text).
#[derive(Debug, Clone, Default, PartialEq, Eq, Hash)]
pub struct Changes {
    pub(crate) reported: Vec<usize>,
    pub(crate) routes: Vec<usize>,
}

impl Changes {
    /// The robots with a new report in the cycle (see [`crate::cycle`]), also in a
    /// cycle before every robot has reported.
    pub fn reported(&self) -> &[usize] {
        &self.reported
    }

    /// The robots whose route changed in the cycle: it got one, more of it was
    /// released, it was replaced (another way, a job added to a parking trip), its
    /// order began to be cancelled, a release or a route was taken back because the
    /// robot refused it, or it ended. A robot is listed also if its route is as
    /// before at the end of the cycle (one that ended and a new one, say).
    pub fn routes(&self) -> &[usize] {
        &self.routes
    }

    /// Note that the route of `robot` changed.
    pub(crate) fn route(&mut self, robot: usize) {
        self.routes.push(robot);
    }

    /// At the end of a cycle: put the routes in order, each robot once.
    pub(crate) fn finish(&mut self) {
        self.routes.sort_unstable();
        self.routes.dedup();
    }
}
