use botsim_viewer::FleetFigures;

fn figures(
    longest_wait: Option<f64>,
    average_charge: Option<f64>,
    low: usize,
    empty: usize,
) -> FleetFigures {
    FleetFigures {
        longest_wait,
        average_charge,
        low,
        empty,
    }
}

#[test]
fn the_three_lines_give_the_wait_the_average_charge_and_the_low_robots_with_the_empty_ones() {
    // one hour, two minutes and five seconds; 47.4 % on average; 12 robots below 25 %, 3 at 0 %
    let lines = figures(Some(3725.0), Some(47.4), 12, 3).lines();
    assert_eq!(
        lines,
        [
            ("longest wait".to_string(), "01:02:05".to_string()),
            ("average charge".to_string(), "47 %".to_string()),
            ("below 25 %".to_string(), "12 (3 empty)".to_string()),
        ]
    );
}

#[test]
fn a_figure_the_recording_does_not_give_is_a_dash() {
    let lines = figures(None, None, 0, 0).lines();
    assert_eq!(lines[0].1, "–");
    assert_eq!(lines[1].1, "–");
    assert_eq!(lines[2].1, "–", "no charge, so no count either");
}

#[test]
fn no_waiting_robot_is_a_dash_while_the_charge_is_shown() {
    let lines = figures(None, Some(80.0), 0, 0).lines();
    assert_eq!(lines[0].1, "–");
    assert_eq!(lines[1].1, "80 %");
    assert_eq!(lines[2].1, "0 (0 empty)");
}
