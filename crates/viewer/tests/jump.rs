use botsim_viewer::centre_on_node;

#[test]
fn a_jump_centres_on_the_node_and_keeps_the_zoom() {
    // zoomed in 3.5 times, centred somewhere else: now on the node, still 3.5 times
    assert_eq!(
        centre_on_node(Some((3.5, (0.0, 0.0))), 4.0, 3.0),
        Some((3.5, (4.0, 3.0)))
    );
    // a zoom of 1.2 stays 1.2 (no change to 8x)
    assert_eq!(
        centre_on_node(Some((1.2, (10.0, 10.0))), -2.0, 7.5),
        Some((1.2, (-2.0, 7.5)))
    );
}

#[test]
fn at_the_whole_floor_a_jump_changes_nothing_in_the_zoom() {
    // no zoom: nothing to pan, and no zoom is made
    assert_eq!(centre_on_node(None, 4.0, 3.0), None);
}
