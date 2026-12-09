//! The overlay to draw on a frame.  It is colored line segments, in the camera image's pixels.

/// An RGBA color.  Each channel is from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rgba {
    pub r: f64,
    pub g: f64,
    pub b: f64,
    pub a: f64,
}

/// Line segments of one color and width.
#[derive(Clone, Debug, PartialEq)]
pub struct Lines {
    /// The two ends of each segment, one segment after another.  They are in the camera image's
    /// pixels, measured from the upper left corner of the upper left pixel.
    pub points: Vec<(f64, f64)>,
    pub color: Rgba,
    /// The full width of the line, in the camera image's pixels.
    pub thickness: f64,
}

/// What to draw on one frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    /// The frame's capture time, in nanoseconds on the monotonic clock.
    pub capture_ns: i64,
    /// These are drawn in order, so later lines cover earlier ones.
    pub lines: Vec<Lines>,
}
