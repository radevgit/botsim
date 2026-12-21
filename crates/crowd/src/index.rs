//! A grid over one floor: which of a list of things may be in a given area.

use std::collections::HashMap;

/// The side of a cell, metres.
const CELL: f64 = 2.0;
/// Areas are looked at this much larger than asked for, metres, so that things
/// that only touch are found.
const PAD: f64 = 0.01;

/// (min x, min y, max x, max y), metres.
pub(crate) type Area = (f64, f64, f64, f64);

/// The cells an area touches: (first x, first y, last x, last y).
fn cells((x0, y0, x1, y1): Area) -> (i32, i32, i32, i32) {
    // (a number too large for a cell saturates)
    let cell = |v: f64| (v / CELL).floor() as i32;
    (
        cell(x0 - PAD),
        cell(y0 - PAD),
        cell(x1 + PAD),
        cell(y1 + PAD),
    )
}

/// How many cells these are.
fn count((x0, y0, x1, y1): (i32, i32, i32, i32)) -> u64 {
    let span = |a: i32, b: i32| (i64::from(b) - i64::from(a) + 1).max(0) as u64;
    span(x0, x1).saturating_mul(span(y0, y1))
}

/// Things, each a number, by the cells their areas touch.
#[derive(Debug, Clone, Default)]
pub(crate) struct Grid {
    cells: HashMap<(i32, i32), Vec<u32>>,
    /// Every thing once, in the order they were put in.
    all: Vec<u32>,
    /// The things with an area too large to put in cells.
    large: Vec<u32>,
    /// Every question finds every thing (to compare with, in tests).
    #[cfg(test)]
    pub(crate) everything: bool,
}

/// The most cells one thing is put in.
const MOST_CELLS: u64 = 10_000;

impl Grid {
    pub(crate) fn insert(&mut self, thing: u32, area: Area) {
        self.all.push(thing);
        let c = cells(area);
        if count(c) > MOST_CELLS {
            self.large.push(thing);
            return;
        }
        for x in c.0..=c.2 {
            for y in c.1..=c.3 {
                self.cells.entry((x, y)).or_default().push(thing);
            }
        }
    }

    /// `thing`, put in at `from`, is at `to` now.
    pub(crate) fn moved(&mut self, thing: u32, from: Area, to: Area) {
        let (a, b) = (cells(from), cells(to));
        if a == b {
            return;
        }
        let take = |list: &mut Vec<u32>| {
            if let Some(i) = list.iter().position(|&t| t == thing) {
                list.swap_remove(i);
            }
        };
        if count(a) > MOST_CELLS {
            take(&mut self.large);
        } else {
            for x in a.0..=a.2 {
                for y in a.1..=a.3 {
                    if let Some(things) = self.cells.get_mut(&(x, y)) {
                        take(things);
                    }
                }
            }
        }
        if count(b) > MOST_CELLS {
            self.large.push(thing);
            return;
        }
        for x in b.0..=b.2 {
            for y in b.1..=b.3 {
                self.cells.entry((x, y)).or_default().push(thing);
            }
        }
    }

    /// Is `is` true for a thing that may be in `area`? A thing may be asked about
    /// more than once, and one that is near but not in the area too.
    pub(crate) fn any(&self, area: Area, mut is: impl FnMut(u32) -> bool) -> bool {
        #[cfg(test)]
        if self.everything {
            return self.all.iter().any(|&t| is(t));
        }
        let c = cells(area);
        // a very wide area: asking all is less work
        if count(c) > self.all.len() as u64 {
            return self.all.iter().any(|&t| is(t));
        }
        if self.large.iter().any(|&t| is(t)) {
            return true;
        }
        for x in c.0..=c.2 {
            for y in c.1..=c.3 {
                if let Some(things) = self.cells.get(&(x, y))
                    && things.iter().any(|&t| is(t))
                {
                    return true;
                }
            }
        }
        false
    }

    /// The things that may be in `area`, each once, in rising order.
    pub(crate) fn find(&self, area: Area) -> Vec<u32> {
        let mut found = Vec::new();
        self.any(area, |t| {
            found.push(t);
            false
        });
        found.sort_unstable();
        found.dedup();
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_what_touches_the_area_in_order() {
        let mut grid = Grid::default();
        grid.insert(0, (10.0, 10.0, 11.0, 11.0));
        grid.insert(1, (-3.0, -3.0, -2.5, -2.5));
        grid.insert(2, (0.0, 0.0, 2.0, 0.5));
        grid.insert(3, (-1e12, -1.0, 1e12, 1.0));
        for t in 4..40 {
            let at = 100.0 + f64::from(t) * 5.0;
            grid.insert(t, (at, 0.0, at + 0.5, 0.5));
        }
        assert_eq!(grid.find((2.0, 0.5, 3.0, 1.0)), [2, 3]);
        assert_eq!(grid.find((10.5, 10.5, 10.6, 10.6)), [0, 3]);
        assert_eq!(grid.find((-1e30, -1e30, 1e30, 1e30)).len(), 40);
    }
}
