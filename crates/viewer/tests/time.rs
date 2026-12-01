//! The times typed in the viewer's usage window: the form it shows, and what it reads.

use botsim_export::digital_text;
use botsim_viewer::parse_time;

#[test]
fn the_shown_form_is_read_back_as_the_same_second() {
    for seconds in [0.0, 5.0, 1865.0, 359_999.0, 360_000.0, 1_000_000.0] {
        let shown = digital_text(seconds);
        assert_eq!(parse_time(&shown), Some(seconds), "{shown}");
    }
}

#[test]
fn hours_minutes_and_seconds_minutes_and_seconds_and_plain_seconds_are_read() {
    assert_eq!(parse_time("00:31:05"), Some(1865.0));
    assert_eq!(parse_time("100:00:00"), Some(360_000.0));
    assert_eq!(parse_time("31:05"), Some(1865.0));
    // the minutes of mm:ss may be more than 59
    assert_eq!(parse_time("90:00"), Some(5400.0));
    assert_eq!(parse_time("1865"), Some(1865.0));
    assert_eq!(parse_time("1865.5"), Some(1865.5));
    // spaces around the text are not in the way
    assert_eq!(parse_time("  00:31:05 "), Some(1865.0));
}

#[test]
fn bad_input_is_not_a_time() {
    for text in [
        "",
        "   ",
        "abc",
        "--:--:--",
        "-5",
        "-00:00:05",
        "NaN",
        "inf",
        "1e400",
        "1:2:3:4",
        "1::2",
        "00:60:00",
        "00:00:60",
        "1:99",
        "1.5:00:00",
        "1.5:00",
        "00:-1",
    ] {
        assert_eq!(parse_time(text), None, "{text:?}");
    }
}
