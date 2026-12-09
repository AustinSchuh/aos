//! The server part of camera_streamer.  It takes the cameras' images from AOS.  For each viewer, it
//! serves a signalling websocket and sends the video over WebRTC.  On the robot, main.rs runs this.

use std::cell::RefCell;
use std::net::TcpListener as StdTcpListener;
use std::path::PathBuf;
use std::rc::Rc;

use crate::pipeline::Settings;
use crate::signalling::{FromBrowser, ToBrowser};
use crate::streamer::{Options, Streamer};
use anyhow::Context;
use aos_events_event_loop_runtime::{CallbackDeliveryStrategy, EventLoopRuntime, RawWatcher};
use clap::Parser;
use futures::{future::LocalBoxFuture, never::Never, stream::FuturesUnordered, SinkExt, StreamExt};
use tokio::net::{TcpListener, TcpStream};
use tokio_tungstenite::tungstenite::Message;
use vision_rust_fbs::frc::vision;

/// camera_streamer's flags: its command line.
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
    /// x264's target, in kbit/s, for each camera: four cameras are 2.4 Mbit/s a viewer.
    #[arg(long, default_value_t = 600)]
    pub bitrate_kbps: u32,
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
}

type Shared = Rc<RefCell<Streamer>>;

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
            Ok(FromBrowser::Watch { cameras }) => {
                streamer.borrow_mut().watch(id, cameras, to_browser.clone())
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

/// Sets up camera_streamer on `aos`'s event loop.  Call this before the event loop runs, because it
/// makes the watchers, and after GStreamer is initialized.
///
/// Returns the event loop's task, which serves signalling on `listener` until the process ends.
pub fn serve<'a>(
    aos: EventLoopRuntime<'a>,
    flags: Flags,
    listener: StdTcpListener,
) -> anyhow::Result<impl std::future::Future<Output = Never> + 'a> {
    // First make the watchers, fetchers and timers, which has to happen before the event loop runs.
    // The task then handles all of them at once.
    let streamer: Shared = Rc::new(RefCell::new(Streamer::new(
        Options {
            settings: Settings {
                bitrate_kbps: flags.bitrate_kbps,
                keyframe_interval: (2.0 * flags.max_fps).round() as u32,
                min_port: flags.min_port,
                max_port: flags.max_port,
            },
            half_size: flags.half_size,
            max_fps: flags.max_fps,
            // If a camera hasn't sent a frame in 2 s, start the others without it.
            start_wait_ns: 2_000_000_000,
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

    let watches: Vec<_> = flags
        .cameras
        .iter()
        .map(|&camera| {
            let channel = format!("/camera{camera}/gray");
            Ok((camera, watch_latest(&channel, "frc.vision.CameraImage")?))
        })
        .collect::<anyhow::Result<_>>()?;
    let on_run = aos.on_run();
    listener.set_nonblocking(true)?;
    let serve = async move {
        (&on_run).await;
        // These run at the same time, as part of the event loop's task, so they can all use `aos`
        // and share `streamer`.
        let tasks = FuturesUnordered::<LocalBoxFuture<Never>>::new();
        for (camera, mut images) in watches {
            let streamer = streamer.clone();
            tasks.push(Box::pin(async move {
                loop {
                    let message = images.next().await;
                    let now_ns = now_ns(aos);
                    let Some(data) = message.data() else {
                        continue;
                    };
                    let Ok(image) = vision::root_as_camera_image(data) else {
                        log::warn!("Camera {camera}: not a CameraImage");
                        continue;
                    };
                    if image.format() != vision::ImageFormat::MONO8 {
                        continue;
                    }
                    let Some(gray) = image.data() else {
                        continue;
                    };
                    streamer.borrow_mut().on_image(
                        camera,
                        gray.bytes(),
                        image.cols() as u32,
                        image.rows() as u32,
                        image.monotonic_timestamp_ns(),
                        now_ns,
                    );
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
