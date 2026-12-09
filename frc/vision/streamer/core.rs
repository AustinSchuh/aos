//! The parts of camera_streamer that don't use GStreamer, so they build and test on any platform.
//! They convert camera images to encoder frames, and encode the signalling messages.

pub mod frame;
pub mod signalling;
