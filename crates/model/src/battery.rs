//! What a robot type draws and holds, as the scenario gives it and the simulated
//! battery uses it.

use std::fmt;

/// What a robot type draws and holds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatterySpec {
    /// Capacity (Wh), above 0.
    pub capacity_wh: f64,
    /// Energy used per metre driven (Wh/m), 0 or more.
    pub drive_wh_per_m: f64,
    /// Power while standing, rotating or waiting (W), 0 or more.
    pub idle_w: f64,
    /// Power while the robot works at a node (an action runs) (W), 0 or more.
    pub work_w: f64,
}

/// A value of a battery setting that cannot be used.
#[derive(Debug, Clone, PartialEq)]
pub struct BatteryError {
    pub name: &'static str,
    pub value: f64,
}

impl fmt::Display for BatteryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "battery {} is not usable: {}", self.name, self.value)
    }
}

impl std::error::Error for BatteryError {}

impl BatterySpec {
    /// Check the values (finite; the capacity above 0, the others 0 or more).
    pub fn check(&self) -> Result<(), BatteryError> {
        let bad = |name, value: f64| Err(BatteryError { name, value });
        if !(self.capacity_wh.is_finite() && self.capacity_wh > 0.0) {
            return bad("capacity_wh", self.capacity_wh);
        }
        for (name, v) in [
            ("drive_wh_per_m", self.drive_wh_per_m),
            ("idle_w", self.idle_w),
            ("work_w", self.work_w),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return bad(name, v);
            }
        }
        Ok(())
    }
}
