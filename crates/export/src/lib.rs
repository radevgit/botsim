//! Headless PNG frames from a botsim recording (V4): no window, no GPU. Draws
//! with tiny-skia; the colours are in [`palette`] and are the viewer's too.

mod clock;
mod depth;
mod export;
mod fleet;
pub mod movie_file;
pub mod palette;
mod render;
mod sample;
mod view;

pub use botsim_analysis::{jobs_done_by_snapshot, jobs_in_progress};
pub use clock::{
    CLOCK_PLATE_ALPHA, CLOCK_TEXT, CLOCK_UNLIT, Clock, ClockShape, Digital, NoFont,
    digital_in_image, digital_text, segments,
};
pub use export::{
    ExportError, ExportOptions, ExportSummary, export_frames, frame_count, frame_path,
};
pub use fleet::{Figures, median_charge, recorded_index};
pub use render::{Renderer, Roads};
pub use sample::{sample, sample_on_roads};
pub use view::{View, ViewError};

/// Default image size of a video frame (YouTube 1080p).
pub const DEFAULT_WIDTH: u32 = 1920;
pub const DEFAULT_HEIGHT: u32 = 1080;
/// Default video frame rate.
pub const DEFAULT_FPS: u32 = 30;
