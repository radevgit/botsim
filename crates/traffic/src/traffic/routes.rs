//! The robots' routes, with an index from each node and edge to the robots whose
//! route has it. With it a question about some pieces looks at the robots that
//! come there, not at the whole fleet.
//!
//! The routes are written only through [`Routes::push`], [`Routes::set`] and
//! [`Routes::cut`], which keep the index. It follows from the routes, so it is
//! left out of the module's checksum and of its printed state.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::hash::{Hash, Hasher};
use std::ops::Deref;

use crate::groups::Route;
use crate::spots::{Piece, Spots};

/// The routes by robot number. To read them, use it as the slice it is.
#[derive(Clone, Default)]
pub(super) struct Routes {
    list: Vec<Route>,
    /// By piece: the robots whose route has it, passed or not.
    on: BTreeMap<Piece, BTreeSet<usize>>,
}

impl Deref for Routes {
    type Target = [Route];

    fn deref(&self) -> &[Route] {
        &self.list
    }
}

impl Hash for Routes {
    fn hash<H: Hasher>(&self, h: &mut H) {
        self.list.hash(h);
    }
}

impl fmt::Debug for Routes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.list.fmt(f)
    }
}

impl Routes {
    /// The route of one more robot.
    pub(super) fn push(&mut self, route: Route) {
        let robot = self.list.len();
        for piece in route.pieces() {
            self.on.entry(piece.clone()).or_default().insert(robot);
        }
        self.list.push(route);
    }

    /// The robot gets another route. An unknown robot changes nothing.
    pub(super) fn set(&mut self, robot: usize, route: Route) {
        let Some(old) = self.list.get_mut(robot) else {
            return;
        };
        let old = std::mem::replace(old, route);
        for piece in old.pieces() {
            self.forget(piece, robot);
        }
        for piece in self.list.get(robot).into_iter().flat_map(Route::pieces) {
            self.on.entry(piece.clone()).or_default().insert(robot);
        }
    }

    /// See [`Route::cut`]. An unknown robot changes nothing.
    pub(super) fn cut(&mut self, robot: usize, node: usize) {
        let Some(route) = self.list.get_mut(robot) else {
            return;
        };
        let length = node.saturating_mul(2).saturating_add(1);
        let dropped: Vec<Piece> = route.pieces().iter().skip(length).cloned().collect();
        route.cut(node);
        for piece in &dropped {
            // a route may come to a piece twice
            let kept = self
                .list
                .get(robot)
                .is_some_and(|r| r.pieces().contains(piece));
            if !kept {
                self.forget(piece, robot);
            }
        }
    }

    fn forget(&mut self, piece: &Piece, robot: usize) {
        if let Some(robots) = self.on.get_mut(piece) {
            robots.remove(&robot);
            if robots.is_empty() {
                self.on.remove(piece);
            }
        }
    }

    /// The robots whose route has the piece, lowest number first.
    pub(super) fn on(&self, piece: &Piece) -> impl Iterator<Item = usize> {
        self.check();
        self.on.get(piece).into_iter().flatten().copied()
    }

    /// The robots whose route has a piece that conflicts with one of `route` from
    /// its piece `from` on, for any robot type; lowest number first. Those are
    /// all that can form a group with it. `None` if the spots do not have the
    /// route's names.
    pub(super) fn near(&self, spots: &Spots, route: &Route, from: usize) -> Option<Vec<usize>> {
        self.check();
        let numbers = route.piece_numbers(spots)?;
        let own = route.type_number();
        let mut near = vec![false; self.list.len()];
        let mut mark = |number: usize| {
            let robots = spots.piece(number).and_then(|piece| self.on.get(piece));
            for &robot in robots.into_iter().flatten() {
                if let Some(seen) = near.get_mut(robot) {
                    *seen = true;
                }
            }
        };
        for &piece in numbers.iter().skip(from) {
            mark(piece);
            for other in 0..spots.types() {
                spots.listed_against(own, piece, other).for_each(&mut mark);
            }
        }
        // in tests: no robot left out has a piece that conflicts
        #[cfg(test)]
        for (robot, theirs) in self.list.iter().enumerate() {
            let Some(theirs_numbers) = theirs.piece_numbers(spots) else {
                continue;
            };
            let other = theirs.type_number();
            let conflicts = numbers.iter().skip(from).any(|&p| {
                theirs_numbers
                    .iter()
                    .any(|&q| spots.numbers_conflict(own, p, other, q))
            });
            assert!(
                !conflicts || near.get(robot) == Some(&true),
                "robot {robot} is not looked at"
            );
        }
        Some(
            (0..self.list.len())
                .filter(|&robot| near.get(robot) == Some(&true))
                .collect(),
        )
    }

    /// In tests the index is compared with one made anew at every use.
    fn check(&self) {
        #[cfg(test)]
        {
            let mut anew = Routes::default();
            for route in &self.list {
                anew.push(route.clone());
            }
            assert_eq!(self.on, anew.on, "the index does not follow the routes");
        }
    }
}
