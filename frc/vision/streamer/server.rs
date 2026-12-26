//! The server part of camera_streamer.  It takes the cameras' images from AOS.  For each viewer, it
//! serves a signalling websocket and sends the video over WebRTC.  On the robot, main.rs runs this.
//! `camera_streamer_add_to_simulation_with_flags` runs it in a simulation.

use std::cell::RefCell;
use std::net::TcpListener as StdTcpListener;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::Duration;

use crate::annotations::annotations_overlay;
use crate::join::JoinOptions;
use crate::pipeline::{Codec, Settings};
use crate::signalling::{FromBrowser, ToBrowser};
use crate::streamer::{Options, Streamer};
use anyhow::Context;
use aos_events_event_loop_runtime::{
    CallbackDeliveryStrategy, EventLoopRuntime, RawWatcher, Timer,
};
use aos_events_tokio::c_api::{aos_rust_application_destroy, RustApplication};
use aos_flatbuffers::Flatbuffer;
use clap::Parser;
use futures::{future::LocalBoxFuture, never::Never, stream::FuturesUnordered, SinkExt, StreamExt};
use tokio::net::{TcpListener, TcpStream};
use tokio_tungstenite::tungstenite::Message;
use vision_rust_fbs::frc::vision;

/// camera_streamer's flags: its command line, and what a simulation starts it with.
#[derive(Parser, Debug)]
#[command(name = "camera_streamer")]
pub struct Flags {
    /// The AOS configuration.
    #[arg(long, default_value = "aos_config.json")]
    pub config: PathBuf,
    /// The cameras to stream: each N streams /cameraN/gray.
    #[arg(long, value_delimiter = ',', default_value = "0,1,2,3")]
    pub cameras: Vec<u32>,
    /// Port, on localhost, for the signalling websocket; robot_server proxies it.
    #[arg(long, default_value_t = 1190)]
    pub port: u16,
    /// What to encode the cameras with.
    #[arg(long, value_enum, default_value_t = Codec::H264)]
    pub codec: Codec,
    /// The encoder's target, in kbit/s, for each camera in a grid: four cameras are 2.4 Mbit/s
    /// a viewer.
    #[arg(long, default_value_t = 600)]
    pub bitrate_kbps: u32,
    /// The encoder's target, in kbit/s, for one camera shown alone.
    #[arg(long, default_value_t = 6000)]
    pub single_bitrate_kbps: u32,
    /// x264's quantizer while a camera is tuned (lower is better, 0 lossless): ~25 Mbit/s for
    /// 1600x1200 at 10 fps, which needs Ethernet.
    #[arg(long, default_value_t = 14)]
    pub tune_quantizer: u32,
    /// VP8's bitrate, in kbit/s, while a camera is tuned (with --codec=vp8).
    #[arg(long, default_value_t = 25000)]
    pub tune_bitrate_kbps: u32,
    /// Stream at most this many frames a second of a camera being tuned.
    #[arg(long, default_value_t = 10.0)]
    pub tune_max_fps: f64,
    /// Stream at most this many frames a second of each camera.
    #[arg(long, default_value_t = 30.0)]
    pub max_fps: f64,
    /// Halve each side of the image before encoding (1600x1304 streams as 800x652).
    #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
    pub half_size: bool,
    /// The lowest and highest UDP ports WebRTC may use.
    #[arg(long, default_value_t = 5811)]
    pub min_port: u32,
    #[arg(long, default_value_t = 5830)]
    pub max_port: u32,
    /// Gather ICE candidates on loopback too, as well as every other interface: for a browser on
    /// this machine when there's nothing else, as in a test's sandbox.
    #[arg(long)]
    pub ice_loopback: bool,
    /// The longest a frame waits for its overlays (the boxes on the tags in /cameraN/gray
    /// frc.vision.TargetMap) before it is sent without them.
    #[arg(long, default_value_t = 50)]
    pub overlay_wait_ms: i64,
    /// The node whose cameras' calibrations, in /constants frc.vision.CameraConstants, to draw
    /// the tags' boxes with.
    #[arg(long, default_value = "orin")]
    pub node: String,
    /// The AprilTags' size, in meters: 6.5 inches, as the detector assumes.
    #[arg(long, default_value_t = 6.5 * 0.0254)]
    pub tag_size: f64,
}

type Shared = Rc<RefCell<Streamer>>;

/// Returns the address of every interface, including loopback.  Link-local IPv6 addresses are left
/// out, because they only work together with the name of their interface.
fn interface_addresses() -> anyhow::Result<Vec<String>> {
    let mut addresses = Vec::new();
    let mut list: *mut libc::ifaddrs = std::ptr::null_mut();
    // SAFETY: getifaddrs() fills in `list`, which is freed below.
    if unsafe { libc::getifaddrs(&mut list) } != 0 {
        return Err(std::io::Error::last_os_error()).context("Failed to list the interfaces");
    }
    let mut entry = list;
    while !entry.is_null() {
        // SAFETY: `entry` is a node of the list from getifaddrs().  If it has an address, that is a
        // sockaddr of the type its family says.
        unsafe {
            let address = (*entry).ifa_addr;
            if !address.is_null() {
                match (*address).sa_family as i32 {
                    libc::AF_INET => {
                        let address = &*(address as *const libc::sockaddr_in);
                        addresses.push(
                            std::net::Ipv4Addr::from(u32::from_be(address.sin_addr.s_addr))
                                .to_string(),
                        );
                    }
                    libc::AF_INET6 => {
                        let address = &*(address as *const libc::sockaddr_in6);
                        let address = std::net::Ipv6Addr::from(address.sin6_addr.s6_addr);
                        if !address.is_unicast_link_local() {
                            addresses.push(address.to_string());
                        }
                    }
                    _ => {}
                }
            }
            entry = (*entry).ifa_next;
        }
    }
    // SAFETY: `list` came from getifaddrs(), and is only freed here.
    unsafe { libc::freeifaddrs(list) };
    Ok(addresses)
}

/// Serves one browser's signalling websocket until it closes.  `id` identifies the viewer.
async fn session(stream: TcpStream, id: u64, streamer: Shared) {
    let socket = match tokio_tungstenite::accept_async(stream).await {
        Ok(socket) => socket,
        Err(error) => {
            log::debug!("Signalling handshake failed: {error}");
            return;
        }
    };
    let (mut to_socket, mut from_socket) = socket.split();
    let (to_browser, mut outgoing) = tokio::sync::mpsc::unbounded_channel::<ToBrowser>();
    let cameras = streamer.borrow().cameras();
    let _ = to_browser.send(ToBrowser::Cameras { cameras });

    // GStreamer's threads send offers and ICE candidates to `to_browser`.  This task forwards them
    // to the websocket.
    let writer = tokio::task::spawn_local(async move {
        while let Some(message) = outgoing.recv().await {
            if to_socket
                .send(Message::text(message.to_text()))
                .await
                .is_err()
            {
                break;
            }
        }
    });

    while let Some(Ok(message)) = from_socket.next().await {
        let text = match message {
            Message::Text(text) => text,
            Message::Close(_) => break,
            _ => continue,
        };
        let result = match FromBrowser::parse(text.as_str()) {
            Ok(FromBrowser::Watch { cameras, quality }) => {
                streamer
                    .borrow_mut()
                    .watch(id, cameras, quality, to_browser.clone())
            }
            Ok(FromBrowser::Answer { sdp }) => streamer.borrow().answer(id, &sdp),
            Ok(FromBrowser::Ice {
                candidate,
                mline_index,
            }) => streamer.borrow().ice(id, mline_index, &candidate),
            Err(error) => Err(anyhow::anyhow!(error)),
        };
        if let Err(error) = result {
            let _ = to_browser.send(ToBrowser::Error {
                message: format!("{error:#}"),
            });
        }
    }
    streamer.borrow_mut().leave(id);
    writer.abort();
}

/// Returns the event loop's monotonic time, in nanoseconds.
fn now_ns(aos: EventLoopRuntime) -> i64 {
    aos.monotonic_now().into()
}

/// Waits until `until_ns` on the event loop's monotonic clock.  This can be canceled.
async fn sleep_until(aos: EventLoopRuntime<'_>, timer: &mut Timer, until_ns: i64) {
    // If this was canceled just as the timer expired, the next tick() returns right away.  So,
    // check the time.
    while let Some(remaining) = u64::try_from(until_ns - now_ns(aos))
        .ok()
        .filter(|&ns| ns > 0)
    {
        timer.setup(aos.monotonic_now() + Duration::from_nanos(remaining), None);
        timer.tick().await;
    }
}

/// Sets up camera_streamer on `aos`'s event loop.  Call this before the event loop runs, because it
/// makes the watchers, and after GStreamer is initialized.
///
/// Returns the event loop's task, which serves signalling on `listener` until the process ends.
pub fn serve<'a>(
    aos: EventLoopRuntime<'a>,
    config: aos_configuration_fbs::aos::Configuration<'static>,
    flags: Flags,
    listener: StdTcpListener,
) -> anyhow::Result<impl std::future::Future<Output = Never> + 'a> {
    // First make the watchers, fetchers and timers, which has to happen before the event loop runs.
    // The task then handles all of them at once.
    let streamer: Shared = Rc::new(RefCell::new(Streamer::new(
        Options {
            settings: Settings {
                codec: flags.codec,
                bitrate_kbps: flags.bitrate_kbps,
                single_bitrate_kbps: flags.single_bitrate_kbps,
                tune_quantizer: flags.tune_quantizer,
                tune_bitrate_kbps: flags.tune_bitrate_kbps,
                keyframe_interval: (2.0 * flags.max_fps).round() as u32,
                min_port: flags.min_port,
                max_port: flags.max_port,
                ice_addresses: if flags.ice_loopback {
                    let addresses = interface_addresses()?;
                    log::info!("ICE gathers on {addresses:?}");
                    addresses
                } else {
                    Vec::new()
                },
            },
            half_size: flags.half_size,
            max_fps: flags.max_fps,
            tune_max_fps: flags.tune_max_fps,
            join: JoinOptions {
                max_wait_ns: flags.overlay_wait_ms * 1_000_000,
                // A detector that has been silent for a second has stopped, so don't delay the
                // video for it.
                absent_after_ns: 1_000_000_000,
            },
            // If a camera hasn't sent a frame in 2 s, start the others without it.
            start_wait_ns: 2_000_000_000,
            node: flags.node.clone(),
            tag_size: flags.tag_size,
        },
        &flags.cameras,
    )?));

    let watch = |name: &str, type_: &str| -> anyhow::Result<RawWatcher> {
        let channel = aos
            .get_raw_channel(name, type_)
            .with_context(|| format!("{name} {type_}"))?;
        Ok(aos.make_raw_watcher(channel))
    };
    // Skips to the newest message, because it is fine to drop frames.
    let watch_latest = |name: &str, type_: &str| -> anyhow::Result<RawWatcher> {
        let mut watcher = watch(name, type_)?;
        watcher.configure_delivery_strategy(CallbackDeliveryStrategy::LatestOnly);
        Ok(watcher)
    };

    // calibration_server's corners.  Not every robot's configuration has these channels.
    let corner_cameras: Vec<u32> = flags
        .cameras
        .iter()
        .copied()
        .filter(|camera| {
            config.channels().iter().flatten().any(|channel| {
                channel.name() == Some(&format!("/camera{camera}/calibration"))
                    && channel.type_() == Some("foxglove.ImageAnnotations")
            })
        })
        .collect();
    let watches: Vec<_> = flags
        .cameras
        .iter()
        .map(|&camera| {
            let channel = format!("/camera{camera}/gray");
            Ok((
                camera,
                watch_latest(&channel, "frc.vision.CameraImage")?,
                watch_latest(&channel, "frc.vision.TargetMap")?,
                aos.add_timer(),
            ))
        })
        .collect::<anyhow::Result<_>>()?;
    // The cameras' calibrations.  Fetch what was sent before this started, and watch for changes.
    let mut constants_fetcher = aos.make_raw_fetcher(
        aos.get_raw_channel("/constants", "frc.vision.CameraConstants")
            .context("/constants frc.vision.CameraConstants")?,
    );
    let mut constants = watch("/constants", "frc.vision.CameraConstants")?;
    let corner_watches: Vec<_> = corner_cameras
        .iter()
        .map(|&camera| {
            let channel = format!("/camera{camera}/calibration");
            Ok((camera, watch(&channel, "foxglove.ImageAnnotations")?))
        })
        .collect::<anyhow::Result<_>>()?;
    // The calibration each detector is using.  Not every robot's configuration has these channels.
    let detector_watches: Vec<_> = flags
        .cameras
        .iter()
        .copied()
        .filter(|camera| {
            config.channels().iter().flatten().any(|channel| {
                channel.name() == Some(&format!("/camera{camera}"))
                    && channel.type_() == Some("frc.vision.DetectorCalibration")
            })
        })
        .map(|camera| {
            let channel = format!("/camera{camera}");
            Ok((camera, watch(&channel, "frc.vision.DetectorCalibration")?))
        })
        .collect::<anyhow::Result<_>>()?;
    let statistics_timer = aos.add_timer();
    let on_run = aos.on_run();
    listener.set_nonblocking(true)?;
    let serve = async move {
        (&on_run).await;
        // These run at the same time, as part of the event loop's task, so they can all use `aos`
        // and share `streamer`.
        let tasks = FuturesUnordered::<LocalBoxFuture<Never>>::new();
        for (camera, mut watch) in corner_watches {
            let streamer = streamer.clone();
            tasks.push(Box::pin(async move {
                loop {
                    let message = watch.next().await;
                    if let Some(corners) = message.data().and_then(annotations_overlay) {
                        streamer.borrow_mut().on_corners(camera, corners);
                    }
                }
            }));
        }
        // This is sent every second, so there is no need to fetch the last one at startup.
        for (camera, mut watch) in detector_watches {
            let streamer = streamer.clone();
            tasks.push(Box::pin(async move {
                loop {
                    let message = watch.next().await;
                    if let Some(data) = message.data() {
                        streamer.borrow_mut().on_detector_calibration(camera, data);
                    }
                }
            }));
        }
        if constants_fetcher.fetch() {
            if let Some(data) = constants_fetcher.context().data() {
                streamer.borrow_mut().on_constants(data);
            }
        } else {
            log::warn!("No /constants frc.vision.CameraConstants yet, so no boxes on tags");
        }
        {
            let streamer = streamer.clone();
            tasks.push(Box::pin(async move {
                loop {
                    let message = constants.next().await;
                    if let Some(data) = message.data() {
                        streamer.borrow_mut().on_constants(data);
                    }
                }
            }));
        }

        // Handle each camera's images, its detected tags, and the deadline of the oldest frame
        // waiting for its overlay.
        for (camera, mut images, mut overlays, mut timer) in watches {
            let streamer = streamer.clone();
            tasks.push(Box::pin(async move {
                loop {
                    let deadline = streamer.borrow().next_deadline_ns(camera);
                    tokio::select! {
                        message = images.next() => {
                            let now_ns = now_ns(aos);
                            let Some(data) = message.data() else {
                                continue;
                            };
                            let Ok(image) = vision::root_as_camera_image(data) else {
                                log::warn!("Camera {camera}: not a CameraImage");
                                continue;
                            };
                            // A YUV420 image has the Y plane first, which is the gray image.  The U
                            // and V planes follow it.
                            let color = image.format() == vision::ImageFormat::YUV420;
                            if image.format() != vision::ImageFormat::MONO8 && !color {
                                continue;
                            }
                            let Some(data) = image.data() else {
                                continue;
                            };
                            let (cols, rows) =
                                (image.cols().max(0) as usize, image.rows().max(0) as usize);
                            let gray_size = cols * rows;
                            let chroma_size = cols.div_ceil(2) * rows.div_ceil(2);
                            let bytes = data.bytes();
                            let Some(gray) = bytes.get(..gray_size) else {
                                continue;
                            };
                            let chroma = if color {
                                let (Some(u), Some(v)) = (
                                    bytes.get(gray_size..gray_size + chroma_size),
                                    bytes.get(gray_size + chroma_size..gray_size + 2 * chroma_size),
                                ) else {
                                    continue;
                                };
                                Some((u, v))
                            } else {
                                None
                            };
                            streamer.borrow_mut().on_image(
                                camera,
                                gray,
                                chroma,
                                image.cols() as u32,
                                image.rows() as u32,
                                image.monotonic_timestamp_ns(),
                                now_ns,
                            );
                        }
                        message = overlays.next() => {
                            let now_ns = now_ns(aos);
                            if let Some(data) = message.data() {
                                streamer.borrow_mut().on_target_map(camera, data, now_ns);
                            }
                        }
                        // The oldest frame has waited long enough for its overlay, so send it
                        // without one.
                        () = async {
                            match deadline {
                                Some(deadline) => sleep_until(aos, &mut timer, deadline).await,
                                None => std::future::pending().await,
                            }
                        } => {
                            streamer.borrow_mut().expire(camera, now_ns(aos));
                        }
                    }
                }
            }));
        }

        {
            let streamer = streamer.clone();
            let mut timer = statistics_timer;
            let mut next_ns = now_ns(aos);
            tasks.push(Box::pin(async move {
                // Log every 10 s, on the event loop's clock.
                loop {
                    next_ns += 10_000_000_000;
                    sleep_until(aos, &mut timer, next_ns).await;
                    streamer.borrow_mut().log_statistics();
                }
            }));
        }

        let listener =
            TcpListener::from_std(listener).expect("Failed to hand the listener to tokio");
        log::info!("Signalling on 127.0.0.1:{}", flags.port);
        let accept = async {
            let mut next_id = 0u64;
            loop {
                match listener.accept().await {
                    Ok((stream, _)) => {
                        next_id += 1;
                        tokio::task::spawn_local(session(stream, next_id, streamer.clone()));
                    }
                    Err(error) => log::warn!("Failed to accept a signalling connection: {error}"),
                }
            }
        };
        let ((), never) = futures::join!(tasks.map(|_| ()).collect::<()>(), accept);
        never
    };
    Ok(serve)
}

/// Adds camera_streamer to a simulation that a C++ program set up with
/// `aos/events/tokio_simulation.h`.  It serves signalling on 127.0.0.1, on the port from `--port`.
///
/// `argv` is camera_streamer's command line, with `argc` arguments.  The first is the program's
/// name.  `config` is the simulation's configuration, as a flatbuffer of `config_size` bytes.  It
/// is used instead of `--config`.
///
/// Returns null if camera_streamer can't start, and logs why.
///
/// # Safety
///
/// `event_loop` must be live until the application is destroyed, and can't run after that.  `config`
/// must point to `config_size` bytes, and `argv` to `argc` C strings.
#[no_mangle]
pub unsafe extern "C" fn camera_streamer_add_to_simulation_with_flags(
    event_loop: *mut aos_events_event_loop_c::aos_event_loop_t,
    config: *const u8,
    config_size: usize,
    argc: std::os::raw::c_int,
    argv: *const *const std::os::raw::c_char,
) -> *mut RustApplication {
    // Set up logging the way aos/init.rs does for a separate process, unless the simulation already
    // has a logger.
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info"))
        .try_init();
    // SAFETY: The caller guarantees that `config` points to `config_size` bytes.
    let bytes = unsafe { std::slice::from_raw_parts(config, config_size) }.to_vec();
    // This is never freed, because the server's tasks use it until the process exits.
    let config: &'static _ = match aos_flatbuffers::NonSizePrefixedFlatbuffer::<
        aos_configuration_fbs::aos::Configuration<'static>,
        Vec<u8>,
    >::new(bytes)
    {
        Ok(config) => Box::leak(Box::new(config)),
        Err(error) => {
            log::error!("camera_streamer: the configuration isn't one: {error}");
            return std::ptr::null_mut();
        }
    };
    let mut args = Vec::new();
    for i in 0..argc.max(0) as usize {
        // SAFETY: The caller guarantees that `argv` points to `argc` C strings.
        match unsafe { std::ffi::CStr::from_ptr(*argv.add(i)) }.to_str() {
            Ok(arg) => args.push(arg.to_string()),
            Err(_) => {
                log::error!("camera_streamer: argument {i} isn't UTF-8");
                return std::ptr::null_mut();
            }
        }
    }
    let flags = match Flags::try_parse_from(&args) {
        Ok(flags) => flags,
        Err(error) => {
            log::error!("camera_streamer: {error}");
            return std::ptr::null_mut();
        }
    };
    if let Err(error) = gstreamer::init() {
        log::error!("camera_streamer: GStreamer won't start: {error}");
        return std::ptr::null_mut();
    }
    let listener = match StdTcpListener::bind(("127.0.0.1", flags.port)) {
        Ok(listener) => listener,
        Err(error) => {
            log::error!("camera_streamer: can't listen on {}: {error}", flags.port);
            return std::ptr::null_mut();
        }
    };
    let mut started = false;
    // SAFETY: The caller makes the same promises about `event_loop`.
    let application = unsafe {
        RustApplication::new(event_loop, |aos| {
            match serve(aos, config.message(), flags, listener) {
                Ok(server) => {
                    aos.spawn(server);
                    started = true;
                }
                Err(error) => log::error!("camera_streamer: {error:#}"),
            }
        })
    };
    if !started {
        // SAFETY: This was just made, and the event loop isn't running.
        unsafe { aos_rust_application_destroy(application) };
        return std::ptr::null_mut();
    }
    application
}
