//! The movie file beside a recording, read by `botsim-export` only (not by the viewer).
//!
//! It is `<recording>.movie.toml`: the recording's name with `.botrec` replaced (a name
//! without `.botrec` gets `.movie.toml` added). Its keys:
//!
//! - `held_road = true` or `false`: draw the held road (see [`Renderer::set_held`]).
//! - `digital_clock = true` or `false`: draw the clock as seven-segment digits,
//!   `hh:mm:ss`, instead of the words (see [`Renderer::with_digital_clock`]).
//! - `wait_arrows = true` or `false`: draw the red arrows from a waiting robot to its
//!   blocker (see [`Renderer::set_blocking`]); on by default.
//! - `zones = true` or `false`: draw the areas of the scenario as light discs (see
//!   [`Renderer::set_zones`]).
//! - `depth = true` or `false`: draw soft shadows and bevelled edges, the view still
//!   straight from above (see [`Renderer::set_depth`]).
//! - `name = true` or `false`: write the name `botsim` in the frames (see
//!   [`Renderer::with_brand`]).
//! - `roads = "arrows"`, `"lines"` or `"off"`: how the roads are drawn (see [`Roads`]).
//!
//! No file, or no key, means the defaults (`held_road`, `digital_clock`, `zones` and
//! `depth` off, `wait_arrows` and `name` on, `roads` `"arrows"`). A file that cannot be read or is not TOML, a key that is not known, or
//! a value of the wrong type is an error: the export draws nothing and says why.
//!
//! [`Renderer::set_held`]: crate::Renderer::set_held
//! [`Renderer::set_blocking`]: crate::Renderer::set_blocking
//! [`Renderer::set_depth`]: crate::Renderer::set_depth
//! [`Renderer::set_zones`]: crate::Renderer::set_zones
//! [`Renderer::with_digital_clock`]: crate::Renderer::with_digital_clock
//! [`Renderer::with_brand`]: crate::Renderer::with_brand
//! [`Roads`]: crate::Roads

use std::ffi::OsString;
use std::path::{Path, PathBuf};

use crate::Roads;

/// The file name ending of a movie file, after the name of its recording.
pub const SUFFIX: &str = ".movie.toml";

/// The settings a movie file gives; the defaults for those it does not give.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MovieSettings {
    /// Draw the held road of the robots (the reservations of the recording).
    pub held_road: bool,
    /// Draw the clock as seven-segment digits instead of the words.
    pub digital_clock: bool,
    /// Draw the red arrows from a waiting robot to its blocker.
    pub wait_arrows: bool,
    /// Draw the areas of the scenario as light discs (Z1).
    pub zones: bool,
    /// Draw soft shadows and bevelled edges.
    pub depth: bool,
    /// Write the name `botsim` in the frames.
    pub name: bool,
    /// How the roads are drawn.
    pub roads: Roads,
}

impl Default for MovieSettings {
    fn default() -> Self {
        MovieSettings {
            held_road: false,
            digital_clock: false,
            wait_arrows: true,
            zones: false,
            depth: false,
            name: true,
            roads: Roads::Arrows,
        }
    }
}

/// The movie file of `recording`: its name with `.botrec` replaced by `.movie.toml`.
pub fn movie_file_of(recording: &Path) -> PathBuf {
    let mut name = recording.as_os_str().to_os_string();
    match recording
        .as_os_str()
        .to_str()
        .and_then(|s| s.strip_suffix(".botrec"))
    {
        Some(stem) => name = OsString::from(format!("{stem}{SUFFIX}")),
        None => name.push(SUFFIX),
    }
    PathBuf::from(name)
}

/// The settings of the movie file of `recording`; the defaults if there is no file.
/// The error names the file and says what is wrong with it.
pub fn read(recording: &Path) -> Result<MovieSettings, String> {
    let path = movie_file_of(recording);
    let text = match std::fs::read_to_string(&path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(MovieSettings::default()),
        Err(e) => return Err(format!("cannot read {}: {e}", path.display())),
    };
    parse(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// The settings in the text of a movie file.
pub fn parse(text: &str) -> Result<MovieSettings, String> {
    let table: toml::Table = text
        .parse()
        .map_err(|e| format!("not a valid TOML file: {e}"))?;
    let mut settings = MovieSettings::default();
    for (key, value) in &table {
        match (key.as_str(), value) {
            ("held_road", toml::Value::Boolean(on)) => settings.held_road = *on,
            ("digital_clock", toml::Value::Boolean(on)) => settings.digital_clock = *on,
            ("wait_arrows", toml::Value::Boolean(on)) => settings.wait_arrows = *on,
            ("zones", toml::Value::Boolean(on)) => settings.zones = *on,
            ("depth", toml::Value::Boolean(on)) => settings.depth = *on,
            ("depth", other) => {
                return Err(format!(
                    "depth must be true or false, not {}",
                    describe(other)
                ));
            }
            ("name", toml::Value::Boolean(on)) => settings.name = *on,
            ("name", other) => {
                return Err(format!(
                    "name must be true or false, not {}",
                    describe(other)
                ));
            }
            ("roads", value) => {
                settings.roads = match value.as_str() {
                    Some("arrows") => Roads::Arrows,
                    Some("lines") => Roads::Lines,
                    Some("off") => Roads::Off,
                    Some(other) => {
                        return Err(format!(
                            "roads must be \"arrows\", \"lines\" or \"off\", not \"{other}\""
                        ));
                    }
                    None => {
                        return Err(format!(
                            "roads must be \"arrows\", \"lines\" or \"off\", not {}",
                            describe(value)
                        ));
                    }
                };
            }
            ("zones", other) => {
                return Err(format!(
                    "zones must be true or false, not {}",
                    describe(other)
                ));
            }
            ("wait_arrows", other) => {
                return Err(format!(
                    "wait_arrows must be true or false, not {}",
                    describe(other)
                ));
            }
            ("held_road", other) => {
                return Err(format!(
                    "held_road must be true or false, not {}",
                    describe(other)
                ));
            }
            ("digital_clock", other) => {
                return Err(format!(
                    "digital_clock must be true or false, not {}",
                    describe(other)
                ));
            }
            (unknown, _) => {
                return Err(format!(
                    "unknown key '{unknown}' (the keys are held_road, digital_clock, wait_arrows, zones, depth, name and roads)"
                ));
            }
        }
    }
    Ok(settings)
}

/// What kind of value a TOML value is, for a message.
fn describe(value: &toml::Value) -> &'static str {
    match value {
        toml::Value::String(_) => "a string",
        toml::Value::Integer(_) => "an integer",
        toml::Value::Float(_) => "a float",
        toml::Value::Boolean(_) => "a boolean",
        toml::Value::Datetime(_) => "a date or time",
        toml::Value::Array(_) => "an array",
        toml::Value::Table(_) => "a table",
    }
}
