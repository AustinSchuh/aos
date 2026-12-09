//! Streams the robot's cameras to the browser over WebRTC, with a box drawn on each AprilTag.  Each
//! camera is encoded once with H.264, and that stream is sent to every viewer.

pub use camera_streamer_core::{annotations, draw, frame, join, overlay, signalling, tag_box};

pub mod pipeline;
pub mod server;
pub mod streamer;
