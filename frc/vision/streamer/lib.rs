//! Streams the robot's cameras to the browser over WebRTC.  Each camera is encoded once with H.264,
//! and that stream is sent to every viewer.

pub use camera_streamer_core::{frame, signalling};

pub mod pipeline;
pub mod server;
pub mod streamer;
