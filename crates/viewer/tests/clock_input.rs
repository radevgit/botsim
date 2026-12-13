//! A time typed in the viewer, where the recording says when the run started.

use botsim_record::LayoutLine;
use botsim_viewer::parse_clock;

fn layout(start_unix_ms: Option<i64>) -> LayoutLine {
    LayoutLine {
        version: 1,
        maps: vec!["floor".into()],
        nodes: Vec::new(),
        edges: Vec::new(),
        geometry: Vec::new(),
        robots: Vec::new(),
        areas: Vec::new(),
        start_unix_ms,
    }
}

#[test]
fn a_full_time_is_a_time_of_day_and_the_rest_is_counted_from_the_start() {
    // 2026-12-12T07:00:00Z
    let started = layout(Some(1_797_058_800_000));
    assert_eq!(parse_clock("11:00:00", &started), Some(4.0 * 3600.0));
    assert_eq!(parse_clock("07:00:00", &started), Some(0.0));
    assert_eq!(parse_clock("30:00", &started), Some(1800.0));
    assert_eq!(parse_clock("90", &started), Some(90.0));
    assert_eq!(parse_clock("noon", &started), None);

    let plain = layout(None);
    assert_eq!(parse_clock("11:00:00", &plain), Some(11.0 * 3600.0));
}
