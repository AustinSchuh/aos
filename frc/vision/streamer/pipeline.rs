//! The GStreamer pipeline that encodes the cameras and sends them to the viewers.  There is one
//! encoder for each camera at each quality, shared by the viewers that asked for that quality.
//! There is one WebRTC session for each viewer, which carries every camera it watches.
//!
//! ```text
//! appsrc (I420) -> x264enc -> h264 caps -> tee -+-> queue -> rtph264pay -> caps -+-> webrtcbin
//!   ...one encoder per camera and quality       |     ...one branch per camera   |   (send only)
//!                                               +-> other viewers                +<- other cameras
//! ```
//!
//! With `--codec=vp8`, the encoder is vp8enc and the payloader is rtpvp8pay.
//!
//! A viewer's webrtcbin takes all of its cameras.  Each one is a video track, and they are bundled
//! onto one ICE and DTLS transport.  So a viewer needs one peer connection, instead of one per
//! camera.  This is why everything is in one pipeline.
//!
//! An encoder only gets frames while someone is watching its camera.  A new session asks its
//! encoders for a keyframe, so that its video can start right away.  If the browser loses the
//! picture, it sends a PLI (picture loss indication).  That reaches the encoder through the
//! payloader as a force-key-unit event, which also asks for a keyframe.

use std::cell::Cell;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{anyhow, Context};
use gstreamer as gst;
use gstreamer::prelude::*;
use gstreamer_app as gst_app;
use gstreamer_sdp as gst_sdp;
use gstreamer_video as gst_video;
use gstreamer_webrtc as gst_webrtc;
use tokio::sync::mpsc::UnboundedSender;

use crate::signalling::{Quality, ToBrowser};

/// What the cameras are encoded with.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum Codec {
    /// H.264 Main, from x264.
    H264,
    /// VP8, from libvpx: every browser decodes it, Chromium without its proprietary codecs too.
    Vp8,
}

/// The settings for the encoders and WebRTC.
#[derive(Clone, Debug)]
pub struct Settings {
    pub codec: Codec,
    /// The target bitrate of each camera shown in a grid, in kbit/s.
    pub bitrate_kbps: u32,
    /// The target bitrate of a camera shown alone, in kbit/s.
    pub single_bitrate_kbps: u32,
    /// x264's quantizer for a camera being tuned.  Lower is better, and 0 is lossless.
    pub tune_quantizer: u32,
    /// VP8's target bitrate for a camera being tuned, in kbit/s.
    pub tune_bitrate_kbps: u32,
    /// The longest time between keyframes, in frames.
    pub keyframe_interval: u32,
    /// The range of UDP ports WebRTC may use, inclusive.
    pub min_port: u32,
    pub max_port: u32,
    /// The addresses to gather ICE candidates on.  If this is empty, libnice uses the address of
    /// every interface except loopback.
    pub ice_addresses: Vec<String>,
}

/// Returns the H.264 profile-level-id (RFC 6184) for Main profile and frames of `size`.
///
/// Each level limits the frame size, in 16x16 macroblocks (H.264 Table A-1).  This picks the lowest
/// level that `size` fits in, which is what x264 does too.  1600x1200 is 7500 macroblocks, which is
/// over the limit of 3600 for level 3.1.  1600x1304 is 8200, which is just over the limit of 8192
/// for level 4.0.
fn h264_profile_level_id(size: (u32, u32)) -> &'static str {
    let macroblocks = size.0.div_ceil(16) * size.1.div_ceil(16);
    match macroblocks {
        0..=3600 => "4d001f",     // 3.1
        3601..=8192 => "4d0028",  // 4.0
        8193..=8704 => "4d002a",  // 4.2
        8193..=22080 => "4d0032", // 5.0
        _ => "4d0033",            // 5.1
    }
}

/// Makes a GStreamer element of type `factory`.
fn element(factory: &str) -> anyhow::Result<gst::Element> {
    gst::ElementFactory::make(factory)
        .build()
        .with_context(|| format!("No {factory} element; is its GStreamer plugin installed?"))
}

/// The encoder for one camera at one quality.  It goes from the appsrc to the tee that each
/// viewer's branch connects to.
struct Encoder {
    appsrc: gst_app::AppSrc,
    /// The number of frames pushed since the last statistics, and how many of those appsrc refused.
    pushed: Cell<u64>,
    refused: Cell<u64>,
    encoder: gst::Element,
    tee: gst::Element,
    elements: Vec<gst::Element>,
    size: (u32, u32),
    /// A different number for each encoder.  It makes the element names unique, and lets a test
    /// tell when an encoder was replaced.
    generation: u64,
}

/// One camera's part of a session.  It goes from the encoder's tee to the session's webrtcbin.
struct Branch {
    camera: u32,
    tee: gst::Element,
    tee_pad: gst::Pad,
    /// The pad requested from webrtcbin.  It must be released, or webrtcbin is never freed.
    sink: gst::Pad,
    elements: Vec<gst::Element>,
    /// The number of frames that came in from the tee, and of RTP packets that went out to
    /// webrtcbin.
    frames_in: Arc<AtomicU64>,
    packets_out: Arc<AtomicU64>,
}

/// Adds the number of buffers that pass through `pad` to `count`, from now on.
fn count_buffers(pad: &gst::Pad, count: &Arc<AtomicU64>) {
    let count = count.clone();
    pad.add_probe(gst::PadProbeType::BUFFER, move |_, _| {
        count.fetch_add(1, Ordering::Relaxed);
        gst::PadProbeReturn::Ok
    });
}

/// One viewer's peer connection.  Its webrtcbin has one video track for each of `cameras`, in
/// order.
pub struct Session {
    pub cameras: Vec<u32>,
    webrtcbin: gst::Element,
    branches: Vec<Branch>,
}

/// The pipeline that contains every encoder and session.
pub struct Pipeline {
    settings: Settings,
    pipeline: gst::Pipeline,
    /// The encoders, by camera and quality.
    encoders: HashMap<(u32, Quality), Encoder>,
    /// The number of encoders started so far.
    generations: u64,
}

impl Pipeline {
    pub fn new(settings: Settings) -> anyhow::Result<Self> {
        let pipeline = gst::Pipeline::with_name("camera_streamer");
        // Handle each bus message as it is posted, and then drop it, because nothing reads the bus.
        // A message left on the bus keeps the element that sent it alive.  That would leak every
        // session's webrtcbin.
        pipeline
            .bus()
            .expect("A pipeline has a bus")
            .set_sync_handler(|_, message| {
                let source = message
                    .src()
                    .map_or_else(|| "?".into(), |source| source.path_string());
                match message.view() {
                    gst::MessageView::Error(error) => {
                        log::error!("{source}: {} ({:?})", error.error(), error.debug());
                    }
                    gst::MessageView::Warning(warning) => {
                        log::warn!("{source}: {} ({:?})", warning.error(), warning.debug());
                    }
                    _ => {}
                }
                gst::BusSyncReply::Drop
            });
        pipeline
            .set_state(gst::State::Playing)
            .context("Starting the pipeline")?;
        Ok(Self {
            settings,
            pipeline,
            encoders: HashMap::new(),
            generations: 0,
        })
    }

    /// Returns the frame size of `camera`'s encoder at `quality`, or `None` if it isn't running.
    pub fn encoder_size(&self, camera: u32, quality: Quality) -> Option<(u32, u32)> {
        self.encoders
            .get(&(camera, quality))
            .map(|encoder| encoder.size)
    }

    /// Returns a number that identifies `camera`'s encoder at `quality`, or `None` if it isn't
    /// running.  The number changes if the encoder is replaced.
    pub fn encoder_generation(&self, camera: u32, quality: Quality) -> Option<u64> {
        self.encoders
            .get(&(camera, quality))
            .map(|encoder| encoder.generation)
    }

    /// Starts an encoder for `camera` at `quality`, for frames of `size`.  If it was already
    /// running, the old encoder is replaced, and any sessions that used it must be restarted.
    pub fn start_encoder(
        &mut self,
        camera: u32,
        size: (u32, u32),
        quality: Quality,
    ) -> anyhow::Result<()> {
        self.stop_encoder(camera, quality);
        self.generations += 1;
        let generation = self.generations;
        let info = gst_video::VideoInfo::builder(gst_video::VideoFormat::I420, size.0, size.1)
            // A rate of 0 means it varies.  Frames are pushed as the camera sends them, and nothing
            // downstream needs the rate.
            .fps(gst::Fraction::new(0, 1))
            .build()?;
        let appsrc = gst_app::AppSrc::builder()
            // The name must be unique.  The encoder this replaces may still be in the pipeline,
            // because stop_encoder() removes it on another thread.
            .name(format!("camera{camera}_{quality:?}_{generation}"))
            .caps(&info.to_caps()?)
            .is_live(true)
            .format(gst::Format::Time)
            .do_timestamp(false)
            // Pushing a frame must never block the AOS thread.  If the encoder falls behind, drop
            // the oldest frame.
            .max_buffers(2)
            .leaky_type(gst_app::AppLeakyType::Downstream)
            .build();
        let (encoder, encoded) = match self.settings.codec {
            Codec::H264 => {
                let encoder = element("x264enc")?;
                encoder.set_property_from_str("tune", "zerolatency");
                // Use the superfast preset and Main profile, for its CABAC.  This gives the same
                // picture as ultrafast and constrained baseline in a third of the bits.  It takes
                // about half again as much CPU: 7.4 ms a frame instead of 4.4 ms, on one Orin Nano
                // core at 600 kbit/s.  There are still no B-frames, so it doesn't add latency.
                //
                // High profile isn't an option, because Chrome's WebRTC doesn't offer to decode it.
                // Its 8x8 transforms would gain almost nothing here anyway.  At 600 kbit/s, the
                // SSIM is 0.844 instead of 0.842.
                match quality {
                    Quality::Grid | Quality::Single => {
                        encoder.set_property_from_str("speed-preset", "superfast");
                        encoder.set_property(
                            "bitrate",
                            if quality == Quality::Grid {
                                self.settings.bitrate_kbps
                            } else {
                                self.settings.single_bitrate_kbps
                            },
                        );
                    }
                    Quality::Tune => {
                        // There are only a few frames a second, so there is time to encode them
                        // well.  A low, fixed quantizer keeps the noise and fine edges as the
                        // camera saw them, whatever the bitrate.  The medium preset takes about 160
                        // ms of one Orin Nano core for a 1600x1200 frame of pure noise.
                        encoder.set_property_from_str("speed-preset", "medium");
                        encoder.set_property_from_str("pass", "qual");
                        encoder.set_property("quantizer", self.settings.tune_quantizer);
                    }
                }
                encoder.set_property("key-int-max", self.settings.keyframe_interval);
                encoder.set_property("bframes", 0u32);
                (
                    encoder,
                    gst::Caps::builder("video/x-h264")
                        .field("profile", "main")
                        .field("stream-format", "byte-stream")
                        .build(),
                )
            }
            Codec::Vp8 => {
                let encoder = element("vp8enc")?;
                // These settings are for realtime.  Each frame is output as soon as it is encoded,
                // at a constant bitrate.
                encoder.set_property("deadline", 1i64);
                encoder.set_property("lag-in-frames", 0i32);
                encoder.set_property_from_str("end-usage", "cbr");
                encoder.set_property("cpu-used", 8i32);
                let kbps = match quality {
                    Quality::Grid => self.settings.bitrate_kbps,
                    Quality::Single => self.settings.single_bitrate_kbps,
                    Quality::Tune => self.settings.tune_bitrate_kbps,
                };
                encoder.set_property(
                    "target-bitrate",
                    i32::try_from(kbps.saturating_mul(1000)).unwrap_or(i32::MAX),
                );
                encoder.set_property(
                    "keyframe-max-dist",
                    i32::try_from(self.settings.keyframe_interval).unwrap_or(i32::MAX),
                );
                (encoder, gst::Caps::builder("video/x-vp8").build())
            }
        };
        let caps = element("capsfilter")?;
        caps.set_property("caps", encoded);
        let tee = element("tee")?;
        tee.set_property("allow-not-linked", true);
        let elements = vec![appsrc.clone().upcast(), encoder.clone(), caps, tee.clone()];
        self.pipeline.add_many(&elements)?;
        gst::Element::link_many(&elements)?;
        for element in &elements {
            element.sync_state_with_parent()?;
        }
        self.encoders.insert(
            (camera, quality),
            Encoder {
                appsrc,
                pushed: Cell::new(0),
                refused: Cell::new(0),
                encoder,
                tee,
                elements,
                size,
                generation,
            },
        );
        Ok(())
    }

    /// Stops `camera`'s encoder at `quality`, if it is running.  The sessions that use it must be
    /// ended first.
    pub fn stop_encoder(&mut self, camera: u32, quality: Quality) {
        if let Some(encoder) = self.encoders.remove(&(camera, quality)) {
            let pipeline = self.pipeline.clone();
            // Stopping waits for the encoder's streaming thread, so do it off the AOS thread.
            std::thread::spawn(move || {
                for element in encoder.elements.iter().rev() {
                    let _ = element.set_state(gst::State::Null);
                }
                let _ = pipeline.remove_many(&encoder.elements);
            });
        }
    }

    /// Encodes one I420 frame with `camera`'s encoder at `quality`.  It does nothing if the encoder
    /// isn't running.
    ///
    /// `capture_ns` is when the frame was captured, and `now_ns` is the current time.  Both are on
    /// the event loop's monotonic clock.  The RTP timestamp comes from the capture time, so jitter
    /// in the processing time doesn't change the playback timing.
    pub fn push(
        &self,
        camera: u32,
        quality: Quality,
        frame: Vec<u8>,
        capture_ns: i64,
        now_ns: i64,
    ) {
        let Some(encoder) = self.encoders.get(&(camera, quality)) else {
            return;
        };
        // GStreamer and the event loop can have different clocks.  For example, a simulation's
        // clock starts at 0.  A frame's age is the same on both, so subtract it from GStreamer's
        // current time to get when the frame was captured.
        let Some(running) = self.pipeline.current_running_time() else {
            return;
        };
        let age = gst::ClockTime::from_nseconds(now_ns.saturating_sub(capture_ns).max(0) as u64);
        let pts = running.saturating_sub(age);
        let mut buffer = gst::Buffer::from_mut_slice(frame);
        buffer
            .get_mut()
            .expect("A new buffer is writable")
            .set_pts(pts);
        // A full appsrc drops a frame without returning an error.  An error means that the pipeline
        // is shutting down.
        encoder.pushed.set(encoder.pushed.get() + 1);
        if encoder.appsrc.push_buffer(buffer).is_err() {
            encoder.refused.set(encoder.refused.get() + 1);
        }
    }

    /// Logs how many frames were pushed to each encoder since the last call, and resets the counts.
    pub fn log_statistics(&self) {
        let mut keys: Vec<_> = self.encoders.keys().copied().collect();
        keys.sort();
        for key in keys {
            let encoder = &self.encoders[&key];
            let (camera, quality) = key;
            log::info!(
                "Camera {camera} {quality:?}: {} frames to encode, {} refused",
                encoder.pushed.replace(0),
                encoder.refused.replace(0)
            );
        }
    }

    /// Logs what `session` has sent so far, labeled with `viewer`. webrtcbin gathers its statistics
    /// asynchronously, so its part is logged later.
    pub fn log_session_statistics(&self, viewer: String, session: &Session) {
        for branch in &session.branches {
            log::info!(
                "{viewer}: camera {}: {} frames in, {} RTP packets to webrtcbin",
                branch.camera,
                branch.frames_in.load(Ordering::Relaxed),
                branch.packets_out.load(Ordering::Relaxed)
            );
        }
        // Log the statistics for each RTP stream that webrtcbin sends.
        let promise = gst::Promise::with_change_func(move |reply| {
            let Ok(Some(reply)) = reply else {
                return;
            };
            for (_, value) in reply.iter() {
                let Ok(stats) = value.get::<gst::Structure>() else {
                    continue;
                };
                if stats.get::<gst_webrtc::WebRTCStatsType>("type")
                    != Ok(gst_webrtc::WebRTCStatsType::OutboundRtp)
                {
                    continue;
                }
                let field = |name: &str| {
                    stats
                        .value(name)
                        .ok()
                        .and_then(|value| value.serialize().ok())
                        .map_or_else(|| "?".to_string(), |value| value.to_string())
                };
                log::info!(
                    "{viewer}: SSRC {} sent {} packets, {} bytes; {} PLIs, {} NACKs",
                    field("ssrc"),
                    field("packets-sent"),
                    field("bytes-sent"),
                    field("pli-count"),
                    field("nack-count")
                );
            }
        });
        session
            .webrtcbin
            .emit_by_name::<()>("get-stats", &[&None::<gst::Pad>, &promise]);
    }

    /// Starts a viewer's session with `cameras` at `quality`.  Each camera must already have an
    /// encoder at that quality.  The offer and the ICE candidates are sent to `to_browser`.
    pub fn start_session(
        &mut self,
        cameras: Vec<u32>,
        quality: Quality,
        to_browser: UnboundedSender<ToBrowser>,
    ) -> anyhow::Result<Session> {
        // This has to happen in a certain order:
        //
        // 1. Create webrtcbin, and connect the signal that passes its ICE candidates to the
        //    browser.
        // 2. Build a branch for each camera, from a queue to webrtcbin.  The branches aren't linked
        //    to the encoders' tees yet, so no video flows.
        // 3. Connect the signal that makes the offer, once every track is ready.
        // 4. Start webrtcbin, and then link the branches to the tees.
        // 5. Ask the encoders for a keyframe.
        let webrtcbin = element("webrtcbin")?;
        webrtcbin.set_property_from_str("bundle-policy", "max-bundle");
        // Log each change of the connection's state, to debug video that doesn't arrive.
        webrtcbin.connect_notify(Some("connection-state"), |webrtcbin, _| {
            let state =
                webrtcbin.property::<gst_webrtc::WebRTCPeerConnectionState>("connection-state");
            log::info!("{}: connection {state:?}", webrtcbin.name());
        });
        webrtcbin.connect_notify(Some("ice-connection-state"), |webrtcbin, _| {
            let state =
                webrtcbin.property::<gst_webrtc::WebRTCICEConnectionState>("ice-connection-state");
            log::info!("{}: ICE {state:?}", webrtcbin.name());
        });
        let ice: gst::glib::Object = webrtcbin.property("ice-agent");
        ice.set_property("min-rtp-port", self.settings.min_port);
        ice.set_property("max-rtp-port", self.settings.max_port);
        for address in &self.settings.ice_addresses {
            if !ice.emit_by_name::<bool>("add-local-ip-address", &[address]) {
                log::warn!("ICE won't gather on {address}");
            }
        }
        let signalling = Arc::new(Mutex::new(Signalling::default()));
        {
            let to_browser = to_browser.clone();
            let signalling = signalling.clone();
            webrtcbin.connect("on-ice-candidate", false, move |values| {
                let mline_index = values[1].get::<u32>().expect("on-ice-candidate's mline");
                let candidate = values[2]
                    .get::<String>()
                    .expect("on-ice-candidate's candidate");
                signalling.lock().expect("Not poisoned").send(
                    &to_browser,
                    ToBrowser::Ice {
                        candidate,
                        mline_index,
                    },
                );
                None
            });
        }
        self.pipeline.add(&webrtcbin)?;

        // Collect what has been built in `session`, so that end_session() can clean it up if a
        // later step fails.
        let mut session = Session {
            cameras: Vec::new(),
            webrtcbin: webrtcbin.clone(),
            branches: Vec::new(),
        };
        let built = (|| -> anyhow::Result<()> {
            for (index, &camera) in cameras.iter().enumerate() {
                let encoder = self
                    .encoders
                    .get(&(camera, quality))
                    .ok_or_else(|| anyhow!("Camera {camera} has no {quality:?} encoder yet"))?;
                let branch = self.add_branch(camera, encoder, &webrtcbin, index)?;
                session.branches.push(branch);
                session.cameras.push(camera);
            }
            // Make each track send only, because the browser doesn't send video.
            for index in 0..cameras.len() {
                let transceiver = webrtcbin
                    .emit_by_name::<Option<gst_webrtc::WebRTCRTPTransceiver>>(
                        "get-transceiver",
                        &[&(index as i32)],
                    )
                    .ok_or_else(|| anyhow!("webrtcbin made no transceiver {index}"))?;
                transceiver.set_direction(gst_webrtc::WebRTCRTPTransceiverDirection::Sendonly);
            }
            // webrtcbin asks for negotiation once every track has its caps.  Wait for that to make
            // the offer.  When it was made earlier, a track whose caps came after the browser's
            // answer sometimes never connected, so its video never played. webrtcbin 1.22 logged
            // "has not received any caps yet.  Skipping."
            let offered = AtomicBool::new(false);
            let to_browser = to_browser.clone();
            let offer_cameras = session.cameras.clone();
            webrtcbin.connect("on-negotiation-needed", false, move |values| {
                if !offered.swap(true, Ordering::Relaxed) {
                    let webrtcbin = values[0]
                        .get::<gst::Element>()
                        .expect("on-negotiation-needed's webrtcbin");
                    log::info!("{}: offering", webrtcbin.name());
                    create_offer(
                        &webrtcbin,
                        offer_cameras.clone(),
                        to_browser.clone(),
                        signalling.clone(),
                    );
                }
                None
            });
            webrtcbin.sync_state_with_parent()?;
            // Only link the tees now that webrtcbin's pads are active.  An inactive pad refuses a
            // buffer, and that stops the branch's queue for good.
            for branch in &session.branches {
                branch.tee_pad.link(
                    &branch.elements[0]
                        .static_pad("sink")
                        .expect("A queue has a sink pad"),
                )?;
            }
            Ok(())
        })();
        if let Err(error) = built {
            self.end_session(session);
            return Err(error);
        }

        // Ask for a keyframe, so the browser can show every track right away.
        for camera in &session.cameras {
            if let Some(encoder) = self.encoders.get(&(*camera, quality)) {
                encoder.encoder.send_event(
                    gst_video::UpstreamForceKeyUnitEvent::builder()
                        .all_headers(true)
                        .build(),
                );
            }
        }
        Ok(session)
    }

    /// Builds the branch from `camera`'s `encoder` to `webrtcbin`, as track number `index`.
    /// start_session() links it to the encoder's tee later.
    fn add_branch(
        &self,
        camera: u32,
        encoder: &Encoder,
        webrtcbin: &gst::Element,
        index: usize,
    ) -> anyhow::Result<Branch> {
        let queue = element("queue")?;
        // If a viewer is slow, drop its frames here once 200 ms are queued.  Otherwise it would
        // hold up the other viewers.
        queue.set_property_from_str("leaky", "downstream");
        queue.set_property("max-size-buffers", 0u32);
        queue.set_property("max-size-bytes", 0u32);
        queue.set_property("max-size-time", 200_000_000u64);
        // Give each track its own payload type, so the browser can't confuse them.
        let payload_type = 96 + index as u32;
        let rtp_caps = gst::Caps::builder("application/x-rtp")
            .field("media", "video")
            .field("payload", payload_type as i32)
            .field("clock-rate", 90000i32);
        let (payloader, rtp_caps) = match self.settings.codec {
            Codec::H264 => {
                let payloader = element("rtph264pay")?;
                payloader.set_property("config-interval", -1i32);
                payloader.set_property_from_str("aggregate-mode", "zero-latency");
                (
                    payloader,
                    rtp_caps
                        .field("encoding-name", "H264")
                        // Say in the offer that this is Main profile, at the level for its frame
                        // size.  Without this, a browser assumes constrained baseline (RFC 6184),
                        // and may pick a decoder that can't do CABAC.  The level must match the one
                        // x264 puts in the stream, or the payloader won't negotiate.
                        .field("profile-level-id", h264_profile_level_id(encoder.size))
                        .field("packetization-mode", "1"),
                )
            }
            Codec::Vp8 => {
                let payloader = element("rtpvp8pay")?;
                payloader.set_property_from_str("picture-id-mode", "15-bit");
                (payloader, rtp_caps.field("encoding-name", "VP8"))
            }
        };
        payloader.set_property("pt", payload_type);
        let rtp = element("capsfilter")?;
        rtp.set_property("caps", rtp_caps.build());
        let elements = vec![queue.clone(), payloader, rtp.clone()];
        self.pipeline.add_many(&elements)?;
        gst::Element::link_many(&elements)?;
        let sink = webrtcbin
            .request_pad_simple(&format!("sink_{index}"))
            .ok_or_else(|| anyhow!("webrtcbin gave no sink_{index}"))?;
        rtp.static_pad("src")
            .expect("A capsfilter has a src pad")
            .link(&sink)?;
        let tee_pad = encoder
            .tee
            .request_pad_simple("src_%u")
            .ok_or_else(|| anyhow!("The tee gave no pad"))?;
        // start_session() links the queue to the tee, once webrtcbin is running.
        for element in &elements {
            element.sync_state_with_parent()?;
        }
        let frames_in = Arc::new(AtomicU64::new(0));
        let packets_out = Arc::new(AtomicU64::new(0));
        count_buffers(&tee_pad, &frames_in);
        count_buffers(
            &rtp.static_pad("src").expect("A capsfilter has a src pad"),
            &packets_out,
        );
        Ok(Branch {
            camera,
            tee: encoder.tee.clone(),
            tee_pad,
            sink,
            elements,
            frames_in,
            packets_out,
        })
    }

    /// Gives webrtcbin the browser's answer to the session's offer.  Returns an error if `sdp`
    /// can't be parsed. webrtcbin applies the answer asynchronously, and any error from that is
    /// only logged.
    pub fn set_answer(&self, session: &Session, sdp: &str) -> anyhow::Result<()> {
        let message = gst_sdp::SDPMessage::parse_buffer(sdp.as_bytes())
            .map_err(|_| anyhow!("Couldn't parse the answer's SDP"))?;
        let answer =
            gst_webrtc::WebRTCSessionDescription::new(gst_webrtc::WebRTCSDPType::Answer, message);
        log::info!("{}: answered", session.webrtcbin.name());
        let name = session.webrtcbin.name();
        let set = gst::Promise::with_change_func(move |reply| {
            if let Some(error) = description_error(reply) {
                log::error!("{name}: couldn't set the answer: {error}");
            }
        });
        session
            .webrtcbin
            .emit_by_name::<()>("set-remote-description", &[&answer, &set]);
        Ok(())
    }

    /// Gives webrtcbin one of the browser's ICE candidates.
    pub fn add_ice_candidate(&self, session: &Session, mline_index: u32, candidate: &str) {
        session
            .webrtcbin
            .emit_by_name::<()>("add-ice-candidate", &[&mline_index, &candidate]);
    }

    /// Ends a session, and removes its branches and webrtcbin from the pipeline.
    ///
    /// This returns right away, and the cleanup runs on its own thread.  The cleanup has to wait
    /// for GStreamer's streaming threads, and that must not block the AOS event loop's thread.
    pub fn end_session(&mut self, session: Session) {
        let pipeline = self.pipeline.clone();
        std::thread::spawn(move || {
            for branch in &session.branches {
                // Unlink the branch from its tee.  The IDLE probe runs when no buffer is passing
                // through the pad.
                let (unlinked, wait) = mpsc::channel();
                branch
                    .tee_pad
                    .add_probe(gst::PadProbeType::IDLE, move |pad, _| {
                        if let Some(peer) = pad.peer() {
                            let _ = pad.unlink(&peer);
                        }
                        let _ = unlinked.send(());
                        gst::PadProbeReturn::Remove
                    });
                if wait.recv_timeout(Duration::from_secs(1)).is_err() {
                    log::warn!("A tee didn't go idle to unlink a viewer");
                }
                branch.tee.release_request_pad(&branch.tee_pad);
            }
            // Stop webrtcbin before the branches that push into it.  A queue's streaming thread
            // can't stop while it is pushing into an element that is still running.
            let _ = session.webrtcbin.set_state(gst::State::Null);
            for branch in &session.branches {
                session.webrtcbin.release_request_pad(&branch.sink);
            }
            let _ = pipeline.remove(&session.webrtcbin);
            for branch in &session.branches {
                for element in branch.elements.iter().rev() {
                    let _ = element.set_state(gst::State::Null);
                }
                let _ = pipeline.remove_many(&branch.elements);
            }
        });
    }
}

impl Drop for Pipeline {
    fn drop(&mut self) {
        let _ = self.pipeline.set_state(gst::State::Null);
    }
}

/// Sends the offer and the ICE candidates to a viewer's browser, in the right order.
///
/// The browser drops a candidate that arrives before the offer.  The robot only has a few, and it
/// can't resolve the mDNS names in Chrome's.  So if one of the robot's is lost, the session may
/// never connect.
#[derive(Default)]
struct Signalling {
    offered: bool,
    /// The candidates found before the offer was sent.  They are sent right after it.
    candidates: Vec<ToBrowser>,
}

impl Signalling {
    /// Sends `candidate` to the browser, or keeps it until the offer has been sent.
    fn send(&mut self, to_browser: &UnboundedSender<ToBrowser>, candidate: ToBrowser) {
        if self.offered {
            let _ = to_browser.send(candidate);
        } else {
            self.candidates.push(candidate);
        }
    }

    /// Sends the offer, and then the candidates that were waiting for it.
    fn offer(&mut self, to_browser: &UnboundedSender<ToBrowser>, offer: ToBrowser) {
        let _ = to_browser.send(offer);
        for candidate in self.candidates.drain(..) {
            let _ = to_browser.send(candidate);
        }
        self.offered = true;
    }
}

/// Asks `webrtcbin` for an offer for `cameras`, and sends it to the browser.
///
/// The offer is set as webrtcbin's local description before it is sent.  If the browser's answer
/// came back before that was done, webrtcbin would refuse it, and the session would never connect.
fn create_offer(
    webrtcbin: &gst::Element,
    cameras: Vec<u32>,
    to_browser: UnboundedSender<ToBrowser>,
    signalling: Arc<Mutex<Signalling>>,
) {
    // Both steps are asynchronous, so the second one runs in the first one's callback.
    let offered = webrtcbin.clone();
    let promise = gst::Promise::with_change_func(move |reply| {
        let offer = match reply {
            Ok(Some(reply)) => reply
                .value("offer")
                .ok()
                .and_then(|offer| offer.get::<gst_webrtc::WebRTCSessionDescription>().ok()),
            _ => None,
        };
        let Some(offer) = offer else {
            log::error!("{}: couldn't make an offer: {reply:?}", offered.name());
            let _ = to_browser.send(ToBrowser::Error {
                message: "Couldn't make an offer".into(),
            });
            return;
        };
        let sdp = match offer.sdp().as_text() {
            Ok(sdp) => sdp,
            Err(error) => {
                log::error!("{}: the offer has no SDP text: {error}", offered.name());
                return;
            }
        };
        let name = offered.name();
        let set = gst::Promise::with_change_func(move |reply| {
            if let Some(error) = description_error(reply) {
                log::error!("{name}: couldn't set the offer: {error}");
                let _ = to_browser.send(ToBrowser::Error {
                    message: "Couldn't make an offer".into(),
                });
                return;
            }
            signalling
                .lock()
                .expect("Not poisoned")
                .offer(&to_browser, ToBrowser::Offer { sdp, cameras });
        });
        offered.emit_by_name::<()>("set-local-description", &[&offer, &set]);
    });
    webrtcbin.emit_by_name::<()>("create-offer", &[&None::<gst::Structure>, &promise]);
}

/// Returns the error in webrtcbin's `reply` to setting a description, or `None` if it worked.
fn description_error(
    reply: Result<Option<&gst::StructureRef>, gst::PromiseError>,
) -> Option<String> {
    match reply {
        Ok(Some(reply)) => reply
            .value("error")
            .ok()
            .and_then(|error| error.get::<gst::glib::Error>().ok())
            .map(|error| error.to_string()),
        Ok(None) => None,
        Err(error) => Some(format!("{error:?}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ice(candidate: &str) -> ToBrowser {
        ToBrowser::Ice {
            candidate: candidate.into(),
            mline_index: 0,
        }
    }

    fn offer() -> ToBrowser {
        ToBrowser::Offer {
            sdp: "v=0".into(),
            cameras: vec![0, 2],
        }
    }

    fn sent(outgoing: &mut tokio::sync::mpsc::UnboundedReceiver<ToBrowser>) -> Vec<ToBrowser> {
        let mut sent = Vec::new();
        while let Ok(message) = outgoing.try_recv() {
            sent.push(message);
        }
        sent
    }

    #[test]
    fn h264_level_follows_the_size() {
        assert_eq!(super::h264_profile_level_id((800, 600)), "4d001f");
        assert_eq!(super::h264_profile_level_id((1280, 720)), "4d001f");
        assert_eq!(super::h264_profile_level_id((1600, 1200)), "4d0028");
        assert_eq!(super::h264_profile_level_id((1600, 1304)), "4d002a");
        assert_eq!(super::h264_profile_level_id((2560, 1440)), "4d0032");
    }

    #[test]
    fn candidates_found_before_the_offer_follow_it() {
        let (to_browser, mut outgoing) = tokio::sync::mpsc::unbounded_channel();
        let mut signalling = Signalling::default();
        signalling.send(&to_browser, ice("a"));
        signalling.send(&to_browser, ice("b"));
        assert_eq!(sent(&mut outgoing), vec![]);

        signalling.offer(&to_browser, offer());
        assert_eq!(sent(&mut outgoing), vec![offer(), ice("a"), ice("b")]);
    }

    #[test]
    fn candidates_found_after_the_offer_go_straight_away() {
        let (to_browser, mut outgoing) = tokio::sync::mpsc::unbounded_channel();
        let mut signalling = Signalling::default();
        signalling.offer(&to_browser, offer());
        signalling.send(&to_browser, ice("a"));
        assert_eq!(sent(&mut outgoing), vec![offer(), ice("a")]);
    }
}
