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

/// Adds vision_server to a simulation which a C++ test created.  It runs the same way as on the
/// robot.
///
/// `argv` is vision_server's command line, with `argc` arguments.  The first one is the program's
/// name.  `config` is the configuration, as a flatbuffer of `config_size` bytes.  See
/// [`robot_server::add_to_simulation()`].
///
/// Returns false, and logs why, if the server can't start.
///
/// # Safety
///
/// `simulation` must be a live `aos_tokio_simulation_t` which hasn't run yet, and `event_loop` must
/// be one of its event loops.  `config` must point to `config_size` bytes, and `argv` must point to
/// `argc` C strings.
#[no_mangle]
pub unsafe extern "C" fn vision_server_add_to_simulation_with_flags(
    simulation: *mut aos_events_tokio::Simulation,
    event_loop: *mut aos_events_event_loop_c::aos_event_loop_t,
    config: *const u8,
    config_size: usize,
    argc: std::os::raw::c_int,
    argv: *const *const std::os::raw::c_char,
) -> bool {
    // SAFETY: As the caller promises.
    let Some(flags) = (unsafe { robot_server::flags_from_c::<Flags>(argc, argv) }) else {
        return false;
    };
    // SAFETY: As the caller promises.
    unsafe {
        robot_server::add_to_simulation(
            simulation,
            event_loop,
            config,
            config_size,
            &flags.server,
            |aos, config, options| flags.setup(aos, config, options),
        )
    }
}
