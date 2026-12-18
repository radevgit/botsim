//! The grid of the "All floors" view.

use botsim_viewer::floor_grid;

#[test]
fn wide_floors_go_above_each_other_and_tall_ones_side_by_side() {
    assert_eq!(floor_grid(2, (1000.0, 1000.0), (60.0, 20.0)), (1, 2));
    assert_eq!(floor_grid(2, (1000.0, 1000.0), (20.0, 60.0)), (2, 1));
}

#[test]
fn up_to_eight_floors_all_get_a_place() {
    for floors in 1..=8 {
        let (columns, rows) = floor_grid(floors, (1600.0, 900.0), (50.0, 45.0));
        assert!(columns * rows >= floors, "{floors}: {columns} x {rows}");
        assert!(columns * (rows - 1) < floors, "{floors}: an empty row");
    }
    assert_eq!(floor_grid(8, (1600.0, 900.0), (50.0, 45.0)), (4, 2));
}
