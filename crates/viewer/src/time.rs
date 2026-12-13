//! Reading a time typed in the viewer: the form the viewer shows (`hh:mm:ss`), without
//! the hours (`mm:ss`), or plain seconds.

use botsim_record::LayoutLine;

/// The seconds after the start of the run that a time typed in the viewer means, or `None`
/// if it is not a time. `hh:mm:ss` is what the clock shows, the time of day where the
/// recording says when it started; `mm:ss` and plain seconds are counted from the start.
pub fn parse_clock(text: &str, layout: &LayoutLine) -> Option<f64> {
    let time = parse_time(text)?;
    Some(if text.split(':').count() == 3 {
        layout.run_seconds(time)
    } else {
        time
    })
}

/// The time in seconds that `text` says, or `None` if it is not a time.
///
/// `hh:mm:ss`: the minutes and seconds are below 60, the hours and minutes whole.
/// `mm:ss`: the minutes are whole (any number), the seconds below 60. A plain number is
/// seconds (a fraction is allowed). Negative, infinite and not-a-number values are not
/// times.
pub fn parse_time(text: &str) -> Option<f64> {
    let parts: Vec<&str> = text.trim().split(':').collect();
    let number = |part: &str| -> Option<f64> {
        let part = part.trim();
        // (a sign is refused as text: "-00" is minus zero, which is not below zero)
        if part.starts_with('-') {
            return None;
        }
        let value: f64 = part.parse().ok()?;
        value.is_finite().then_some(value)
    };
    let whole = |value: f64| value.fract() == 0.0;
    match parts.as_slice() {
        [seconds] => number(seconds),
        [minutes, seconds] => {
            let (minutes, seconds) = (number(minutes)?, number(seconds)?);
            (whole(minutes) && seconds < 60.0).then_some(minutes * 60.0 + seconds)
        }
        [hours, minutes, seconds] => {
            let (hours, minutes, seconds) = (number(hours)?, number(minutes)?, number(seconds)?);
            (whole(hours) && whole(minutes) && minutes < 60.0 && seconds < 60.0)
                .then_some(hours * 3600.0 + minutes * 60.0 + seconds)
        }
        _ => None,
    }
}
