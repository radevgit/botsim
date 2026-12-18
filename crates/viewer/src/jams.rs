//! How many robots are in each status at each moment of a run (the stacked strip).

use botsim_record::{Recording, StatusRecord};

/// How many statuses there are (the length of [`ALL_STATUSES`]).
pub const N_STATUSES: usize = 12;

/// Every status a robot can have, in the order of the status panel and the strip
/// (`Charging` directly after `Idle`, V4).
pub const ALL_STATUSES: [StatusRecord; N_STATUSES] = [
    StatusRecord::Idle,
    StatusRecord::Charging,
    StatusRecord::Driving,
    StatusRecord::Turning,
    StatusRecord::Acting,
    StatusRecord::WaitingForRelease,
    StatusRecord::WaitingForZone,
    StatusRecord::WaitingForLift,
    StatusRecord::RidingLift,
    StatusRecord::Held,
    StatusRecord::Obstructed,
    StatusRecord::Broken,
];

/// The colour of a status (red, green, blue), the same in the strip and in the table.
pub fn status_colour(status: StatusRecord) -> [u8; 3] {
    match status {
        StatusRecord::Idle => [170, 170, 170],
        // grey with an orange tint, so that the band stays apart from Idle (V4)
        StatusRecord::Charging => [205, 170, 115],
        StatusRecord::Driving => [60, 170, 90],
        StatusRecord::Turning => [30, 150, 160],
        StatusRecord::Acting => [60, 110, 210],
        StatusRecord::WaitingForRelease => [240, 150, 30],
        StatusRecord::WaitingForZone => [235, 200, 40],
        StatusRecord::WaitingForLift => [150, 90, 200],
        StatusRecord::RidingLift => [200, 120, 220],
        StatusRecord::Held => [140, 100, 60],
        StatusRecord::Obstructed => [220, 30, 30],
        StatusRecord::Broken => [196, 0, 0],
    }
}

/// The number of robots in each status (index as in [`ALL_STATUSES`]) at one snapshot.
#[derive(Debug, Clone, PartialEq)]
pub struct StatusPoint {
    pub time: f64,
    pub counts: [usize; N_STATUSES],
}

/// The counts at each snapshot of the recording.
pub fn status_series(recording: &Recording) -> Vec<StatusPoint> {
    recording
        .snapshots
        .iter()
        .map(|s| {
            let mut counts = [0usize; N_STATUSES];
            for r in &s.robots {
                if let Some(k) = ALL_STATUSES.iter().position(|&a| a == r.status) {
                    counts[k] += 1;
                }
            }
            StatusPoint {
                time: s.time,
                counts,
            }
        })
        .collect()
}

/// The pixel heights of the status bands of one column of the strip (V5).
///
/// The column is `height` pixels for `total` robots, as before: the bands together are
/// `height × (robots in the column) / total`, rounded. Each status with a robot gets at
/// least 1 pixel. The rounding is by largest remainder: each band first gets the whole
/// pixels of its share (at least 1 if it has a robot); the pixels that are still left
/// go to the bands with the largest fraction left over; if the minimum made the column
/// too high, the extra pixels are taken from the largest band, one at a time.
pub fn band_heights(counts: &[usize; N_STATUSES], total: usize, height: u32) -> [u32; N_STATUSES] {
    let mut out = [0u32; N_STATUSES];
    let sum: usize = counts.iter().sum();
    if sum == 0 || total == 0 {
        return out;
    }
    let with_robots = counts.iter().filter(|&&c| c > 0).count() as u32;
    let target = ((height as f64) * (sum as f64) / (total as f64)).round() as u32;
    let target = target.max(with_robots).min(height);
    let scale = target as f64 / sum as f64;
    let ideal = counts.map(|c| c as f64 * scale);
    let mut base = ideal.map(|x| x.floor() as u32);
    for k in 0..N_STATUSES {
        if counts[k] > 0 && base[k] == 0 {
            base[k] = 1;
        }
    }
    let mut used: u32 = base.iter().sum();
    // too high (the minimum): the extra from the largest band, a pixel at a time
    while used > target {
        let largest = (0..N_STATUSES)
            .filter(|&k| base[k] > 1)
            .max_by_key(|&k| (base[k], std::cmp::Reverse(k)));
        let Some(k) = largest else {
            break;
        };
        base[k] -= 1;
        used -= 1;
    }
    // too low: the pixels left go to the largest fractions left over
    if used < target {
        let mut order: Vec<usize> = (0..N_STATUSES).filter(|&k| counts[k] > 0).collect();
        order.sort_by(|&a, &b| {
            let (ra, rb) = (ideal[a] - base[a] as f64, ideal[b] - base[b] as f64);
            rb.partial_cmp(&ra)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.cmp(&b))
        });
        for &k in order.iter().cycle().take((target - used) as usize) {
            base[k] += 1;
        }
    }
    out.copy_from_slice(&base);
    out
}

/// The point at `time`: the last one at or before it (the first if none is).
pub fn point_at(series: &[StatusPoint], time: f64) -> Option<&StatusPoint> {
    let k = series.partition_point(|p| p.time <= time + 1e-9);
    series.get(k.saturating_sub(1))
}
