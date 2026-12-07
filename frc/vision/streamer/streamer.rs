//! Which cameras each viewer watches, and feeding the encoders frames with their overlays.

use std::collections::HashMap;

use tokio::sync::mpsc::UnboundedSender;

use crate::draw::{self, Frame};
use crate::frame;
use crate::join::{Join, JoinOptions, Ready};
use crate::overlay::Overlay;
use crate::pipeline::{Pipeline, Session, Settings};
use crate::signalling::{Quality, ToBrowser};
use crate::tag_box::{self, Intrinsics};

/// Who a viewer is: one websocket session.
pub type ViewerId = u64;

/// How frames become streams.
#[derive(Clone, Debug)]
pub struct Options {
    pub settings: Settings,
    /// Halve each side of the camera image before encoding, for a grid.
    pub half_size: bool,
    /// Send at most this many frames a second of each camera; the rest are skipped.
    pub max_fps: f64,
    /// The same, while one camera is being tuned: quality over frame rate.
    pub tune_max_fps: f64,
    /// How long a frame waits for its overlays, and when a detector counts as gone.
    pub join: JoinOptions,
    /// How long a session waits for all its cameras' first frames before starting with the
    /// cameras it has.
    pub start_wait_ns: i64,
    /// The node whose cameras' calibrations to use.
    pub node: String,
    /// How big the AprilTags are, in meters, edge to edge of their black squares.
    pub tag_size: f64,
}

/// Which frames calibration_server's latest corners are drawn on: from a little before the frame
/// it found them in, and after it until newer ones come, for as long as one look can take.  It
/// looks at a frame in several, and a look can take longer than the frames between, so drawing
/// them only on frames near theirs left gaps, and they flashed.
const CORNERS_SHOWN_BEFORE_NS: i64 = 150_000_000;
const CORNERS_HELD_FOR_NS: i64 = 500_000_000;

struct Camera {
    /// What goes to each quality's encoder, for the qualities its viewers want.
    outputs: HashMap<Quality, Output>,
    /// Its calibration, for drawing the tags' boxes; `None` until the constants have one.
    intrinsics: Option<Intrinsics>,
    /// calibration_server's latest corners on this camera.
    corners: Option<Overlay>,
}

/// One camera's frames on their way to one quality's encoder.
struct Output {
    last_sent_ns: Option<i64>,
    /// Frames waiting for their overlays.
    join: Join<Frame>,
    /// Stream pixels per camera-image pixel, for drawing the overlays.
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
    /// The cameras it asked to watch, in the order it asked.
    wanted: Vec<u32>,
    /// How it shows them.
    quality: Quality,
    to_browser: UnboundedSender<ToBrowser>,
    session: Option<Session>,
    /// When it started waiting for its cameras' encoders.
    waiting_since_ns: Option<i64>,
}

/// Every camera's encoder, and every viewer's session.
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
                            corners: None,
                        },
                    )
                })
                .collect(),
            viewers: HashMap::new(),
            options,
        })
    }

    /// The cameras there are to watch.
    pub fn cameras(&self) -> Vec<u32> {
        let mut cameras: Vec<u32> = self.cameras.keys().copied().collect();
        cameras.sort();
        cameras
    }

    /// Whether a viewer watches `camera` at `quality`.
    fn watched(&self, camera: u32, quality: Quality) -> bool {
        self.viewers
            .values()
            .any(|viewer| viewer.quality == quality && viewer.wanted.contains(&camera))
    }

    /// The qualities `camera`'s viewers want it at, each encoded on its own.
    fn qualities(&self, camera: u32) -> Vec<Quality> {
        QUALITIES
            .into_iter()
            .filter(|&quality| self.watched(camera, quality))
            .collect()
    }

    /// Viewer `id` wants to watch `cameras`, shown at `quality`, replacing whatever it watched.
    /// Its offer comes once they have frames.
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

    /// A viewer's websocket closed.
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

    fn session(&self, id: ViewerId) -> anyhow::Result<&Session> {
        self.viewers
            .get(&id)
            .and_then(|viewer| viewer.session.as_ref())
            .ok_or_else(|| anyhow::anyhow!("No session to answer"))
    }

    pub fn answer(&self, id: ViewerId, sdp: &str) -> anyhow::Result<()> {
        self.pipeline.set_answer(self.session(id)?, sdp)
    }

    pub fn ice(&self, id: ViewerId, mline_index: u32, candidate: &str) -> anyhow::Result<()> {
        self.pipeline
            .add_ice_candidate(self.session(id)?, mline_index, candidate);
        Ok(())
    }

    /// Starts the sessions of viewers whose cameras all have encoders now, or that have waited
    /// long enough for the rest.  A session started without some of its cameras starts again
    /// once they come.
    fn start_waiting_sessions(&mut self, now_ns: i64) {
        let start_wait_ns = self.options.start_wait_ns;
        let ids: Vec<ViewerId> = self.viewers.keys().copied().collect();
        for id in ids {
            let viewer = self.viewers.get(&id).expect("Listed");
            if viewer.wanted.is_empty() {
                continue;
            }
            let quality = viewer.quality;
            let ready: Vec<u32> = viewer
                .wanted
                .iter()
                .copied()
                .filter(|&camera| self.pipeline.encoder_size(camera, quality).is_some())
                .collect();
            if let Some(session) = &viewer.session {
                if session.cameras.len() >= ready.len() {
                    continue;
                }
                log::info!("Viewer {id}: more of its cameras have come; starting again");
                self.end_session(id);
            }
            let viewer = self.viewers.get_mut(&id).expect("Listed");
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
                    // Don't retry every frame; a new watch tries again.
                    self.viewers.get_mut(&id).expect("Listed").wanted.clear();
                }
            }
        }
    }

    /// Draws each ready frame's overlays and encodes it at `quality`, at `now_ns`.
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
                // From before the camera changed size.
                continue;
            }
            if let Some(overlay) = overlay {
                draw::draw(&mut frame, &overlay, scale);
            }
            // calibration_server looks at a frame in three, so its corners are drawn on every
            // frame near the one they were found in, rather than joined to exactly theirs.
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

    /// One of `camera`'s gray images, arriving at `now_ns`.  Encoded, with its overlays, if
    /// anyone is watching and it isn't too soon after the last one sent.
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
            self.on_image_at(camera, quality, gray, chroma, cols, rows, capture_ns, now_ns);
        }
        self.start_waiting_sessions(now_ns);
    }

    /// One of `camera`'s images for its encoder at `quality`.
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
            // A little slack, so a camera at exactly max_fps isn't halved by jitter.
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
            // First frame, or the camera changed size: a new encoder, and new sessions for
            // everyone watching it at this quality.  Other qualities' carry on.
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

    /// The robot's `frc.vision.CameraConstants`: each camera's calibration.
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

    /// One of `camera`'s `frc.vision.TargetMap`s, the tags found in one of its images, arriving
    /// at `now_ns`.
    pub fn on_target_map(&mut self, camera: u32, data: &[u8], now_ns: i64) {
        let tag_size = self.options.tag_size;
        let Some(state) = self.cameras.get_mut(&camera) else {
            return;
        };
        let overlay = match tag_box::target_map_overlay(data, state.intrinsics.as_ref(), tag_size) {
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

    /// calibration_server's corners found in one of `camera`'s images.
    pub fn on_corners(&mut self, camera: u32, corners: Overlay) {
        if let Some(state) = self.cameras.get_mut(&camera) {
            state.corners = Some(corners);
        }
    }

    /// When `camera`'s oldest waiting frame stops waiting for its overlays, if one is waiting.
    pub fn next_deadline_ns(&self, camera: u32) -> Option<i64> {
        self.cameras.get(&camera).and_then(|state| {
            state
                .outputs
                .values()
                .filter_map(|output| output.join.next_deadline_ns())
                .min()
        })
    }

    /// Sends `camera`'s frames whose wait is over by `now_ns`, without their overlays.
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

    /// Logs, for each camera, how many frames it encoded and got their overlays since the last
    /// call, and what each viewer's been sent.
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

    /// GStreamer, with the sysroot's plugins the streamer uses, and only those: it loads every
    /// plugin it finds to list what's in it.
    fn init_gstreamer() {
        static INIT: std::sync::Once = std::sync::Once::new();
        INIT.call_once(|| {
            let sysroot = std::fs::canonicalize("../amd64_debian_sysroot+")
                .expect("The sysroot, in runfiles");
            let tmp = std::path::PathBuf::from(
                std::env::var("TEST_TMPDIR").expect("Run by bazel test"),
            );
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
            // SAFETY: Before any other thread starts.
            unsafe {
                std::env::set_var("GST_PLUGIN_SYSTEM_PATH_1_0", &plugins);
                std::env::set_var("GST_REGISTRY_1_0", tmp.join("gstreamer-registry.bin"));
                // The scanner it would fork is at the sysroot's path, not on the machine.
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

    /// A frame of camera 0, `ms` milliseconds in.
    fn frame(streamer: &mut Streamer, ms: i64) {
        let gray = vec![128u8; 1600 * 1200];
        let ns = ms * 1_000_000;
        streamer.on_image(0, &gray, None, 1600, 1200, ns, ns);
    }

    /// A second viewer at another quality gets its own encoder: the first viewer's isn't
    /// replaced when it comes, or when it goes, so the first's video doesn't stop.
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

        // Nobody watching: no encoders.
        streamer.leave(1);
        assert_eq!(streamer.pipeline.encoder_size(0, Quality::Grid), None);
    }
}
