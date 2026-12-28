//! The vision robot's web server.  This is `aos/network/robot_server`, and it also runs
//! calibration_server while the vision page uses it (see [`session`]).

pub mod session;

use std::rc::Rc;

use aos_configuration_fbs::aos::Configuration;
use aos_events_event_loop_runtime::EventLoopRuntime;
use robot_server::api::ApiOptions;

/// vision_server's flags: robot_server's, and its own.
#[derive(clap::Parser, Debug)]
#[command(name = "vision_server")]
pub struct Flags {
    #[command(flatten)]
    pub server: robot_server::Flags,
    /// The apps to stop while calibration_server runs.
    #[arg(long, value_delimiter = ',')]
    pub calibration_stops: Vec<String>,
}

impl Flags {
    /// Adds the calibration sessions to robot_server's options.  This is the `setup` for
    /// [`robot_server::run()`].
    fn setup<'a>(
        &self,
        aos: EventLoopRuntime<'a>,
        config: Configuration<'static>,
        options: &mut ApiOptions<'a>,
    ) {
        let sessions =
            session::CalibrationSessions::new(aos, config, self.calibration_stops.clone());
        options.sendable.push(sessions.commands().clone());
        options.hook = Some(Rc::new(sessions));
    }
}

/// Runs the server on the robot, until the process ends.
pub fn run(flags: &Flags) {
    robot_server::run(&flags.server, |aos, config, options| {
        flags.setup(aos, config, options)
    });
}
