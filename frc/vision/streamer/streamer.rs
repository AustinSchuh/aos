//! Keeps track of which cameras each viewer watches, and sends the encoders their frames, with the
//! overlays drawn on them.

use std::collections::HashMap;

use tokio::sync::mpsc::UnboundedSender;

use crate::draw::{self, Frame};
use crate::frame;
use crate::join::{Join, JoinOptions, Ready};
use crate::overlay::Overlay;
use crate::pipeline::{Pipeline, Session, Settings};
use crate::signalling::{Quality, ToBrowser};
use crate::tag_box::{self, Intrinsics};

/// Identifies a viewer, which is one websocket connection.
pub type ViewerId = u64;

/// The options for streaming the cameras.
#[derive(Clone, Debug)]
pub struct Options {
    pub settings: Settings,
    /// Whether to halve the width and height of the image before encoding it for a grid.
    pub half_size: bool,
    /// The most frames to send each second for each camera.  The rest are skipped.
    pub max_fps: f64,
    /// The same limit, for a camera that is being tuned.  It is lower, to spend the time on
    /// quality.
    pub tune_max_fps: f64,
    /// How long a frame waits for its overlay, and how long until a silent detector isn't waited
    /// for.
    pub join: JoinOptions,
    /// How long a session waits for the first frame from all of its cameras.  After this, it starts
    /// with the cameras it has.
    pub start_wait_ns: i64,
    /// The name of the node the cameras are on, to find their calibrations.
    pub node: String,
    /// The width of an AprilTag's black square, in meters.
    pub tag_size: f64,
}

/// calibration_server's latest corners are drawn on the frames captured from this long before the
/// frame they were found in, to this long after it.
///
/// calibration_server only looks at some of the frames, and it can take longer than the time
/// between them.  So the corners are held until new ones arrive.  When they were only drawn on
/// frames close to their own, there were gaps, and the corners flashed.
const CORNERS_SHOWN_BEFORE_NS: i64 = 150_000_000;
const CORNERS_HELD_FOR_NS: i64 = 500_000_000;

struct Camera {
    /// Each quality that the camera's viewers want, and the frames going to its encoder.
    outputs: HashMap<Quality, Output>,
    /// The calibration in the vision constants, or `None` if there isn't one.  It is used to draw
    /// the boxes on the tags.
    intrinsics: Option<Intrinsics>,
    /// The calibration that the camera's detector says it is using.  This is used instead of
    /// `intrinsics` if it is known.
    detectors: Option<Intrinsics>,
    /// The latest corners that calibration_server found with this camera.
    corners: Option<Overlay>,
}

/// One camera's frames, on their way to the encoder for one quality.
struct Output {
    /// When the last frame that was sent was captured.
    last_sent_ns: Option<i64>,
    /// Frames waiting for their overlays.
    join: Join<Frame>,
    /// Stream pixels per camera-image pixel, to draw the overlays at the right size.
    scale: f64,
}

impl Output {
    fn new(join: JoinOptions) -> Self {
        Self {
            last_sent_ns: None,
            join: Join::new(join),
            scale: 1.0,
        }
    }
}

const QUALITIES: [Quality; 3] = [Quality::Grid, Quality::Single, Quality::Tune];

struct Viewer {
    /// The cameras the viewer asked for, in the order it asked.
    wanted: Vec<u32>,
    /// How the browser shows the cameras.
    quality: Quality,
    to_browser: UnboundedSender<ToBrowser>,
    session: Option<Session>,
    /// When the viewer started waiting for its cameras' encoders.
    waiting_since_ns: Option<i64>,
}

/// Streams the cameras.  This has every camera's encoders, and every viewer's session.
pub struct Streamer {
    options: Options,
    pipeline: Pipeline,
    cameras: HashMap<u32, Camera>,
    viewers: HashMap<ViewerId, Viewer>,
}

impl Streamer {
    pub fn new(options: Options, cameras: &[u32]) -> anyhow::Result<Self> {
        Ok(Self {
            pipeline: Pipeline::new(options.settings.clone())?,
            cameras: cameras
                .iter()
                .map(|&camera| {
                    (
                        camera,
                        Camera {
                            outputs: HashMap::new(),
                            intrinsics: None,
                            detectors: None,
                            corners: None,
                        },
                    )
                })
                .collect(),
            viewers: HashMap::new(),
            options,
        })
    }

    /// Returns the numbers of the cameras that can be watched, sorted.
    pub fn cameras(&self) -> Vec<u32> {
        let mut cameras: Vec<u32> = self.cameras.keys().copied().collect();
        cameras.sort();
        cameras
    }

    /// Returns true if any viewer watches `camera` at `quality`.
    fn watched(&self, camera: u32, quality: Quality) -> bool {
        self.viewers
            .values()
            .any(|viewer| viewer.quality == quality && viewer.wanted.contains(&camera))
    }

    /// Returns each quality that `camera`'s viewers want.  Each one has its own encoder.
    fn qualities(&self, camera: u32) -> Vec<Quality> {
        QUALITIES
            .into_iter()
            .filter(|&quality| self.watched(camera, quality))
            .collect()
    }

    /// Sets the cameras that viewer `id` watches, and their quality.  This replaces what it watched
    /// before.  The offer is sent to `to_browser` once the cameras have frames.
    ///
    /// Returns an error if any of the cameras doesn't exist.
    pub fn watch(
        &mut self,
        id: ViewerId,
        cameras: Vec<u32>,
        quality: Quality,
        to_browser: UnboundedSender<ToBrowser>,
    ) -> anyhow::Result<()> {
        if let Some(missing) = cameras
            .iter()
            .find(|camera| !self.cameras.contains_key(camera))
        {
            anyhow::bail!("There is no camera {missing}");
        }
        self.end_session(id);
        self.viewers.insert(
            id,
            Viewer {
                wanted: cameras,
                quality,
                to_browser,
                session: None,
                waiting_since_ns: None,
            },
        );
        self.stop_unwatched_encoders();
        Ok(())
    }

    /// Removes a viewer, when its websocket closes.
    pub fn leave(&mut self, id: ViewerId) {
        self.end_session(id);
        self.viewers.remove(&id);
        self.stop_unwatched_encoders();
    }

    fn end_session(&mut self, id: ViewerId) {
        if let Some(session) = self
            .viewers
            .get_mut(&id)
            .and_then(|viewer| viewer.session.take())
        {
            self.pipeline.end_session(session);
        }
    }

    /// Stops each encoder that no viewer needs anymore, and drops the frames waiting for it.
    fn stop_unwatched_encoders(&mut self) {
        for camera in self.cameras() {
            for quality in QUALITIES {
                if !self.watched(camera, quality) {
                    if self.pipeline.encoder_size(camera, quality).is_some() {
                        self.pipeline.stop_encoder(camera, quality);
                    }
                    if let Some(state) = self.cameras.get_mut(&camera) {
                        state.outputs.remove(&quality);
                    }
                }
            }
        }
    }

    /// Returns viewer `id`'s session, or an error if it doesn't have one.
    fn session(&self, id: ViewerId) -> anyhow::Result<&Session> {
        self.viewers
            .get(&id)
            .and_then(|viewer| viewer.session.as_ref())
            .ok_or_else(|| anyhow::anyhow!("No session to answer"))
    }

    /// Handles the answer from viewer `id`'s browser to its session's offer.
    pub fn answer(&self, id: ViewerId, sdp: &str) -> anyhow::Result<()> {
        self.pipeline.set_answer(self.session(id)?, sdp)
    }

    /// Handles an ICE candidate from viewer `id`'s browser.
    pub fn ice(&self, id: ViewerId, mline_index: u32, candidate: &str) -> anyhow::Result<()> {
        self.pipeline
            .add_ice_candidate(self.session(id)?, mline_index, candidate);
        Ok(())
    }

    /// Starts the session of each viewer that is ready for one.  A viewer is ready when all of its
    /// cameras have encoders.  It is also ready if it has waited `start_wait_ns`, and has at least
    /// one.
    ///
    /// If a session started without some of its cameras, it is restarted once more of them have
    /// encoders.
    fn start_waiting_sessions(&mut self, now_ns: i64) {
        let start_wait_ns = self.options.start_wait_ns;
        let ids: Vec<ViewerId> = self.viewers.keys().copied().collect();
        for id in ids {
            let viewer = self.viewers.get(&id).expect("Listed");
            if viewer.wanted.is_empty() {
                continue;
            }
            let quality = viewer.quality;
            // The cameras that have encoders now.
            let ready: Vec<u32> = viewer
                .wanted
                .iter()
                .copied()
                .filter(|&camera| self.pipeline.encoder_size(camera, quality).is_some())
                .collect();
            // Leave a session alone, unless there are more cameras to add to it.
            if let Some(session) = &viewer.session {
                if session.cameras.len() >= ready.len() {
                    continue;
                }
                log::info!("Viewer {id}: more of its cameras have come; starting again");
                self.end_session(id);
            }
            let viewer = self.viewers.get_mut(&id).expect("Listed");
            // Keep waiting for the other cameras, until the time is up.
            let since = *viewer.waiting_since_ns.get_or_insert(now_ns);
            if ready.is_empty()
                || (ready.len() < viewer.wanted.len() && now_ns - since < start_wait_ns)
            {
                continue;
            }
            let to_browser = viewer.to_browser.clone();
            match self
                .pipeline
                .start_session(ready, quality, to_browser.clone())
            {
                Ok(session) => {
                    log::info!("Viewer {id}: streaming cameras {:?}", session.cameras);
                    self.viewers.get_mut(&id).expect("Listed").session = Some(session);
                }
                Err(error) => {
                    log::error!("Viewer {id}: couldn't start its session: {error:#}");
                    let _ = to_browser.send(ToBrowser::Error {
                        message: format!("{error:#}"),
                    });
                    // Don't try again on every frame.  The viewer can ask again with a new `watch`.
                    self.viewers.get_mut(&id).expect("Listed").wanted.clear();
                }
            }
        }
    }

    /// Draws the overlays on each frame in `ready`, and encodes it at `quality`.  `now_ns` is the
    /// current time.
    fn send(&self, camera: u32, quality: Quality, ready: Vec<Ready<Frame>>, now_ns: i64) {
        let Some(size) = self.pipeline.encoder_size(camera, quality) else {
            return;
        };
        let scale = self
            .cameras
            .get(&camera)
            .and_then(|state| state.outputs.get(&quality))
            .map_or(1.0, |output| output.scale);
        for Ready {
            mut frame,
            capture_ns,
            overlay,
        } in ready
        {
            if (frame.width, frame.height) != size {
                // This frame was waiting when the camera's image size changed, so it doesn't fit
                // the new encoder.
                continue;
            }
            if let Some(overlay) = overlay {
                draw::draw(&mut frame, &overlay, scale);
            }
            // calibration_server only looks at about one frame in three.  So its corners are drawn
            // on every frame close in time to the one they were found in, instead of only on that
            // one.
            if let Some(corners) = self
                .cameras
                .get(&camera)
                .and_then(|state| state.corners.as_ref())
            {
                let since = capture_ns - corners.capture_ns;
                if (-CORNERS_SHOWN_BEFORE_NS..=CORNERS_HELD_FOR_NS).contains(&since) {
                    draw::draw(&mut frame, corners, scale);
                }
            }
            self.pipeline
                .push(camera, quality, frame.i420, capture_ns, now_ns);
        }
    }

    /// Handles an image from `camera`, which arrived at `now_ns`.  It is encoded at each quality
    /// that a viewer wants, unless it is too soon after the last one.
    ///
    /// `gray` and `chroma` are the image's Y, U and V planes, as in [`frame::to_i420()`].  `chroma`
    /// is `None` for a mono camera.  `cols` and `rows` are the size of `gray`.  `capture_ns` is
    /// when the image was captured.
    pub fn on_image(
        &mut self,
        camera: u32,
        gray: &[u8],
        chroma: Option<(&[u8], &[u8])>,
        cols: u32,
        rows: u32,
        capture_ns: i64,
        now_ns: i64,
    ) {
        if !self.cameras.contains_key(&camera) {
            return;
        }
        for quality in self.qualities(camera) {
            self.on_image_at(
                camera, quality, gray, chroma, cols, rows, capture_ns, now_ns,
            );
        }
        self.start_waiting_sessions(now_ns);
    }

    /// Queues an image from `camera` for its encoder at `quality`.  The arguments are the same as
    /// [`Self::on_image()`]'s.
    #[allow(clippy::too_many_arguments)]
    fn on_image_at(
        &mut self,
        camera: u32,
        quality: Quality,
        gray: &[u8],
        chroma: Option<(&[u8], &[u8])>,
        cols: u32,
        rows: u32,
        capture_ns: i64,
        now_ns: i64,
    ) {
        // Skip the image if it is too soon after the last one, to limit the frame rate.
        let max_fps = if quality == Quality::Tune {
            self.options.tune_max_fps
        } else {
            self.options.max_fps
        };
        let min_interval_ns = (1e9 / max_fps) as i64;
        let join_options = self.options.join;
        let output = self
            .cameras
            .get_mut(&camera)
            .expect("Checked")
            .outputs
            .entry(quality)
            .or_insert_with(|| Output::new(join_options));
        if let Some(last) = output.last_sent_ns {
            // Allow 10% less than the interval, so jitter doesn't skip every other frame of a
            // camera that runs at exactly max_fps.
            if capture_ns - last < min_interval_ns * 9 / 10 {
                return;
            }
        }
        let half = self.options.half_size && quality == Quality::Grid;
        let size = frame::stream_size(cols, rows, half);
        if size.0 == 0 || size.1 == 0 {
            return;
        }
        if self.pipeline.encoder_size(camera, quality) != Some(size) {
            // This is the camera's first frame, or its image size changed, so start a new encoder.
            // End the sessions that used the old one, and they will restart with the new one.
            // Sessions at other qualities aren't affected.
            let ids: Vec<ViewerId> = self
                .viewers
                .iter()
                .filter(|(_, viewer)| {
                    viewer.quality == quality
                        && viewer
                            .session
                            .as_ref()
                            .is_some_and(|session| session.cameras.contains(&camera))
                })
                .map(|(&id, _)| id)
                .collect();
            for id in ids {
                self.end_session(id);
                if let Some(viewer) = self.viewers.get_mut(&id) {
                    viewer.waiting_since_ns = None;
                }
            }
            if let Err(error) = self.pipeline.start_encoder(camera, size, quality) {
                log::error!("Couldn't start camera {camera}'s {quality:?} encoder: {error:#}");
                return;
            }
            log::info!(
                "Encoding camera {camera} at {}x{}, {quality:?} quality",
                size.0,
                size.1
            );
        }

        // Convert the image, and queue it until its overlay arrives.  This may return frames that
        // are ready to send right away.
        let mut i420 = Vec::new();
        frame::to_i420(gray, chroma, cols, rows, half, &mut i420);
        let output = self
            .cameras
            .get_mut(&camera)
            .expect("Checked")
            .outputs
            .get_mut(&quality)
            .expect("Made above");
        output.scale = size.0 as f64 / cols as f64;
        output.last_sent_ns = Some(capture_ns);
        let ready = output.join.add_frame(
            Frame {
                i420,
                width: size.0,
                height: size.1,
            },
            capture_ns,
            now_ns,
        );
        self.send(camera, quality, ready, now_ns);
    }

    /// Handles `frc.vision.CameraConstants`, which has each camera's calibration.
    pub fn on_constants(&mut self, data: &[u8]) {
        for (&camera, state) in self.cameras.iter_mut() {
            let intrinsics = Intrinsics::find(data, &self.options.node, camera);
            if intrinsics.is_none() {
                log::warn!(
                    "No calibration for camera {camera} on {}, so no boxes on its tags",
                    self.options.node
                );
            }
            state.intrinsics = intrinsics;
        }
    }

    /// Handles `camera`'s `frc.vision.DetectorCalibration`.  This is the calibration that the
    /// detector computes its tags' poses with.
    pub fn on_detector_calibration(&mut self, camera: u32, data: &[u8]) {
        if let Some(state) = self.cameras.get_mut(&camera) {
            let detectors = Intrinsics::of_detector(data);
            if detectors != state.detectors {
                log::info!("Camera {camera}: drawing tags by its detector's calibration");
            }
            state.detectors = detectors;
        }
    }

    /// Handles a `frc.vision.TargetMap` from `camera`, which arrived at `now_ns`.  It has the tags
    /// found in one of the camera's images.
    pub fn on_target_map(&mut self, camera: u32, data: &[u8], now_ns: i64) {
        let tag_size = self.options.tag_size;
        let Some(state) = self.cameras.get_mut(&camera) else {
            return;
        };
        let intrinsics = state.detectors.as_ref().or(state.intrinsics.as_ref());
        let overlay = match tag_box::target_map_overlay(data, intrinsics, tag_size) {
            Ok(overlay) => overlay,
            Err(error) => {
                log::warn!("Camera {camera}: bad TargetMap: {error}");
                return;
            }
        };
        let mut ready = Vec::new();
        for (&quality, output) in state.outputs.iter_mut() {
            ready.push((quality, output.join.add_overlay(overlay.clone(), now_ns)));
        }
        for (quality, frames) in ready {
            self.send(camera, quality, frames, now_ns);
        }
    }

    /// Handles the corners that calibration_server found in one of `camera`'s images.
    pub fn on_corners(&mut self, camera: u32, corners: Overlay) {
        if let Some(state) = self.cameras.get_mut(&camera) {
            state.corners = Some(corners);
        }
    }

    /// Returns the earliest deadline of `camera`'s frames that are waiting for overlays, or `None`
    /// if no frame is waiting.
    pub fn next_deadline_ns(&self, camera: u32) -> Option<i64> {
        self.cameras.get(&camera).and_then(|state| {
            state
                .outputs
                .values()
                .filter_map(|output| output.join.next_deadline_ns())
                .min()
        })
    }

    /// Sends `camera`'s frames whose deadline has passed at `now_ns`, without their overlays.
    pub fn expire(&mut self, camera: u32, now_ns: i64) {
        if let Some(state) = self.cameras.get_mut(&camera) {
            let ready: Vec<_> = state
                .outputs
                .iter_mut()
                .map(|(&quality, output)| (quality, output.join.expire(now_ns)))
                .collect();
            for (quality, frames) in ready {
                self.send(camera, quality, frames, now_ns);
            }
        }
    }

    /// Logs what was encoded and sent to each viewer, and how many frames got their overlays since
    /// the last call.
    pub fn log_statistics(&mut self) {
        self.pipeline.log_statistics();
        let mut ids: Vec<_> = self.viewers.keys().copied().collect();
        ids.sort();
        for id in ids {
            if let Some(session) = &self.viewers[&id].session {
                self.pipeline
                    .log_session_statistics(format!("Viewer {id}"), session);
            }
        }
        for camera in self.cameras() {
            let outputs = &mut self.cameras.get_mut(&camera).expect("Listed").outputs;
            for (quality, output) in outputs.iter_mut() {
                let join = &mut output.join;
                if join.drawn + join.missed + join.unmatched > 0 {
                    log::info!(
                        "Camera {camera} {quality:?}: {} frames with overlays, {} without (none \
                         in time), {} overlays for no waiting frame",
                        join.drawn,
                        join.missed,
                        join.unmatched
                    );
                }
                join.drawn = 0;
                join.missed = 0;
                join.unmatched = 0;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::Codec;

    /// Starts GStreamer with only the sysroot's plugins that the streamer uses.  GStreamer loads
    /// every plugin it finds to see what it contains, so the others are left out.
    fn init_gstreamer() {
        static INIT: std::sync::Once = std::sync::Once::new();
        INIT.call_once(|| {
            let sysroot = std::fs::canonicalize("../amd64_debian_sysroot+")
                .expect("The sysroot, in runfiles");
            let tmp =
                std::path::PathBuf::from(std::env::var("TEST_TMPDIR").expect("Run by bazel test"));
            let plugins = tmp.join("gstreamer-plugins");
            std::fs::create_dir_all(&plugins).expect("A plugin directory");
            for plugin in [
                "app",
                "coreelements",
                "vpx",
                "rtp",
                "rtpmanager",
                "webrtc",
                "nice",
                "dtls",
                "srtp",
                "sctp",
            ] {
                let file = format!("libgst{plugin}.so");
                let _ = std::os::unix::fs::symlink(
                    sysroot
                        .join("usr/lib/x86_64-linux-gnu/gstreamer-1.0")
                        .join(&file),
                    plugins.join(&file),
                );
            }
            // SAFETY: No other threads have started yet.
            unsafe {
                std::env::set_var("GST_PLUGIN_SYSTEM_PATH_1_0", &plugins);
                std::env::set_var("GST_REGISTRY_1_0", tmp.join("gstreamer-registry.bin"));
                // Scan the plugins in this process.  GStreamer would otherwise run a scanner
                // program from a path that is only valid inside the sysroot.
                std::env::set_var("GST_REGISTRY_FORK", "no");
            }
            gstreamer::init().expect("GStreamer starts");
        });
    }

    fn streamer() -> Streamer {
        init_gstreamer();
        Streamer::new(
            Options {
                settings: Settings {
                    codec: Codec::Vp8,
                    bitrate_kbps: 600,
                    single_bitrate_kbps: 2000,
                    tune_quantizer: 18,
                    tune_bitrate_kbps: 8000,
                    keyframe_interval: 60,
                    min_port: 40000,
                    max_port: 40100,
                    ice_addresses: vec!["127.0.0.1".into()],
                },
                half_size: true,
                max_fps: 30.0,
                tune_max_fps: 10.0,
                join: JoinOptions {
                    max_wait_ns: 0,
                    absent_after_ns: 0,
                },
                start_wait_ns: 0,
                node: "orin".into(),
                tag_size: 0.1651,
            },
            &[0],
        )
        .expect("A pipeline")
    }

    /// Sends a frame from camera 0, captured at `ms` milliseconds.
    fn frame(streamer: &mut Streamer, ms: i64) {
        let gray = vec![128u8; 1600 * 1200];
        let ns = ms * 1_000_000;
        streamer.on_image(0, &gray, None, 1600, 1200, ns, ns);
    }

    /// A second viewer at another quality gets its own encoder.  The first viewer's encoder isn't
    /// replaced when the second one comes or goes, so its video doesn't stop.
    #[test]
    fn each_quality_has_its_own_encoder() {
        let mut streamer = streamer();
        let (to_browser, _from_streamer) = tokio::sync::mpsc::unbounded_channel();
        streamer
            .watch(1, vec![0], Quality::Grid, to_browser.clone())
            .expect("Camera 0 is there");
        frame(&mut streamer, 0);
        assert_eq!(
            streamer.pipeline.encoder_size(0, Quality::Grid),
            Some((800, 600))
        );
        let grid = streamer.pipeline.encoder_generation(0, Quality::Grid);
        assert!(grid.is_some());

        streamer
            .watch(2, vec![0], Quality::Single, to_browser.clone())
            .expect("Camera 0 is there");
        frame(&mut streamer, 100);
        assert_eq!(
            streamer.pipeline.encoder_size(0, Quality::Single),
            Some((1600, 1200))
        );
        assert_eq!(streamer.pipeline.encoder_generation(0, Quality::Grid), grid);

        streamer.leave(2);
        frame(&mut streamer, 200);
        assert_eq!(streamer.pipeline.encoder_size(0, Quality::Single), None);
        assert_eq!(streamer.pipeline.encoder_generation(0, Quality::Grid), grid);

        // There are no encoders without viewers.
        streamer.leave(1);
        assert_eq!(streamer.pipeline.encoder_size(0, Quality::Grid), None);
    }
}
