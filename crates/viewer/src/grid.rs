//! How the floors are laid out side by side in the "All floors" view.

/// The number of columns and rows for `floors` pictures in an area of `width` x `height`,
/// each floor `floor_width` x `floor_height` (any unit): the grid in which the floors come
/// out largest; of equally good ones, the one with the fewest empty places.
pub fn floor_grid(
    floors: usize,
    (width, height): (f64, f64),
    (floor_width, floor_height): (f64, f64),
) -> (usize, usize) {
    let floors = floors.max(1);
    let scale = |columns: usize| {
        let rows = floors.div_ceil(columns);
        (width / columns as f64 / floor_width.max(1e-9))
            .min(height / rows as f64 / floor_height.max(1e-9))
    };
    let empty = |columns: usize| columns * floors.div_ceil(columns) - floors;
    let mut best = 1;
    for columns in 2..=floors {
        let (new, old) = (scale(columns), scale(best));
        if new > old * (1.0 + 1e-9) || (new >= old * (1.0 - 1e-9) && empty(columns) < empty(best)) {
            best = columns;
        }
    }
    (best, floors.div_ceil(best))
}
