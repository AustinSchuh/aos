//! The robot's HTTPS server.  See `documentation/adr/0007-robot-web-server-tls-mcp-logs.md`.
//!
//! Over HTTPS, with the robot's certificate, this serves:
//!
//! * The robot's web pages.  These are the same ones that `web_proxy` serves from its `--data_dir`.
//! * `/ws`, `/foxglove`, and any paths from `--proxy`.  These are proxied to websockets on other
//!   servers, so that browsers and the Foxglove web app can connect to them over `wss://`.
//! * `/api`, which returns the latest messages on the robot's channels as JSON.  The robot's own
//!   pages can also use it to send on the channels in `--sendable-channels`.
//!
//! Over plain HTTP, it serves a page that checks whether this computer trusts the certificate.
//!
//! Starter runs this as root so that it can listen on ports 443 and 80.  It switches to `--user` as
//! soon as it's listening.  tokio runs on the AOS event loop's thread (ADR 0008).

use std::{net::TcpListener as StdTcpListener, path::Path};

use aos_configuration::read_config_from;
use aos_events_shm_event_loop::ShmEventLoop;
use aos_flatbuffers::Flatbuffer;
use aos_init::Init;
use robot_server::Flags as App;

/// Listens on `port` on every address, including IPv4 ones.  `what` is the protocol, for the panic
/// message.  The listener is non-blocking, because tokio needs that.
fn listen(port: u16, what: &str) -> StdTcpListener {
    let listener = StdTcpListener::bind(("::", port))
        .unwrap_or_else(|error| panic!("Failed to listen for {what} on {port}: {error}"));
    listener
        .set_nonblocking(true)
        .expect("Failed to make a listener non-blocking");
    listener
}

fn main() {
    let app = App::init();

    // The order matters here.  Only root can listen on these ports, so do that first.  Then
    // stop being root before reading any files or creating the event loop, so that the shared
    // memory belongs to the user.
    let https = listen(app.https_port, "HTTPS");
    let http = listen(app.http_port, "HTTP");
    if !app.user.is_empty() {
        robot_server::drop_privileges(&app.user)
            .unwrap_or_else(|error| panic!("Failed to become {}: {error}", app.user));
    } else if unsafe { libc::geteuid() } == 0 {
        panic!("robot_server won't run as root; pass --user to say who to run as");
    }

    // Leak the configuration, because the server's tasks need it to be 'static.
    let config: &'static _ = Box::leak(Box::new(
        read_config_from(Path::new(&app.config)).expect("Failed to read the config"),
    ));
    let tls = robot_server::tls_config(&app.tls_dir).unwrap_or_else(|error| {
        panic!(
            "Failed to load the TLS certificate from {}: {error}.  aos-tls.service makes it at \
             boot (aos_make_tls_cert).",
            app.tls_dir.display()
        )
    });
    let options = robot_server::Options {
        data_dir: app.data_dir.clone(),
        web_proxy_ws: format!("ws://127.0.0.1:{}/ws", app.web_proxy_port),
        foxglove_ws: format!("ws://127.0.0.1:{}", app.foxglove_port),
        proxies: app.proxies.clone(),
    };
    log::info!(
        "Serving HTTPS on {} and HTTP on {} as {}",
        app.https_port,
        app.http_port,
        if app.user.is_empty() {
            "this user"
        } else {
            &app.user
        }
    );
    let listen = robot_server::Listen::Tls {
        https,
        https_port: app.https_port,
        tls,
        http,
    };
    let api_options = app.api_options().unwrap_or_else(|error| panic!("{error}"));
    aos_events_tokio::run_with(ShmEventLoop::new(config), |aos| {
        aos.spawn(robot_server::start(
            *aos,
            config.message(),
            options,
            api_options,
            listen,
        ))
    });
}
