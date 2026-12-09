//! camera_streamer shows the robot's cameras as live video in the browser.
//!
//! It watches each camera's images on `/cameraN/gray`, and streams the cameras that someone is
//! watching.  It draws a box on each AprilTag the detector found, from the `frc.vision.TargetMap`
//! on the same channel name.
//!
//! The video is H.264 from x264, or VP8 with `--codec=vp8`.  There is one encoder for each camera
//! at each quality, shared by its viewers.  Each viewer has one WebRTC peer connection, which
//! carries every camera it watches.
//!
//! Browsers set up their connections over a websocket.  It listens on localhost, and robot_server
//! serves it to them as `wss://<robot>/cameras/ws`.
//!
//! This runs tokio on the AOS event loop's thread.  See ADR 0008.

use std::net::TcpListener as StdTcpListener;
use std::path::Path;

use aos_configuration::read_config_from;
use aos_events_shm_event_loop::ShmEventLoop;
use aos_flatbuffers::Flatbuffer;
use aos_init::Init;
use camera_streamer::server::{serve, Flags};

fn main() {
    let flags = Flags::init();
    gstreamer::init().expect("Failed to start GStreamer");
    // This is never freed, because the tasks use it until the process exits.
    let config: &'static _ = Box::leak(Box::new(
        read_config_from(Path::new(&flags.config)).expect("Failed to read the config"),
    ));
    let listener = StdTcpListener::bind(("127.0.0.1", flags.port))
        .unwrap_or_else(|error| panic!("Failed to listen on {}: {error}", flags.port));
    aos_events_tokio::run_with(ShmEventLoop::new(config), |aos| {
        aos.spawn(
            serve(*aos, config.message(), flags, listener)
                .expect("Failed to start the GStreamer pipeline"),
        );
    });
}
