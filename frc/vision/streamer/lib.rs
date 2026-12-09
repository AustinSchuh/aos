//! Streams the robot's cameras to the browser over WebRTC, with a box drawn on each AprilTag.  Each
//! camera is encoded once for each quality that its viewers ask for, as H.264 or VP8, and that
//! stream is sent to all of them.

pub use camera_streamer_core::{annotations, draw, frame, join, overlay, signalling, tag_box};

pub mod pipeline;
pub mod server;
pub mod streamer;
