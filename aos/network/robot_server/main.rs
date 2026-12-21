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

use aos_init::Init;
use robot_server::Flags;

fn main() {
    robot_server::run(&Flags::init(), |_, _, _| {});
}
