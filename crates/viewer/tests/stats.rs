use botsim_viewer::FleetFigures;

/// The figures with the charge, low and empty counts, and the charger count: 5 jobs done,
/// 3 in progress, 2 of 28 chargers busy.
fn figures(
    median_charge: Option<f64>,
    low: usize,
    empty: usize,
    chargers_total: Option<usize>,
) -> FleetFigures {
    FleetFigures {
        median_charge,
        low,
        empty,
        jobs_done: 5,
        jobs_in_progress: 3,
        chargers_busy: 2,
        chargers_total,
    }
}

#[test]
fn the_five_lines_have_the_jobs_first_then_the_charge_the_low_robots_and_the_chargers() {
    // 47.4 % median; 12 robots below 25 %, 3 at 0 %
    let lines = figures(Some(47.4), 12, 3, Some(28)).lines();
    assert_eq!(
        lines,
        [
            ("jobs done".to_string(), "5".to_string()),
            ("jobs in progress".to_string(), "3".to_string()),
            ("median charge".to_string(), "47 %".to_string()),
            ("below 25 %".to_string(), "12 (3 empty)".to_string()),
            ("chargers busy".to_string(), "2 / 28".to_string()),
        ]
    );
}

#[test]
fn a_figure_the_recording_does_not_give_is_a_dash() {
    let lines = figures(None, 0, 0, None).lines();
    // the jobs are always counted; the charge and the count below it are dashes
    assert_eq!(lines[2].1, "–");
    assert_eq!(lines[3].1, "–", "no charge, so no count either");
}

#[test]
fn a_charge_is_shown_while_the_charger_count_stands_alone_without_a_lif() {
    let lines = figures(Some(80.0), 0, 0, None).lines();
    assert_eq!(lines[2].1, "80 %");
    assert_eq!(lines[3].1, "0 (0 empty)");
    assert_eq!(lines[4].1, "2", "no LIF: the busy count alone");
}
