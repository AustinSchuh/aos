//! The vision robot's web server.  See lib.rs.
//!
//! Starter runs this as root so that it can listen on ports 443 and 80.  It switches to `--user` as
//! soon as it's listening.

use aos_init::Init;

fn main() {
    vision_server::run(&vision_server::Flags::init());
}
