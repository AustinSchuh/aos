//! The parts of camera_streamer that don't use GStreamer, so they build and test on any platform.
//! They convert camera images to encoder frames, turn AprilTags and calibration_server's corners
//! into overlays, match overlays with their frames, draw them, and encode the signalling messages.

pub mod annotations;
pub mod draw;
pub mod frame;
pub mod join;
pub mod overlay;
pub mod signalling;
pub mod tag_box;
