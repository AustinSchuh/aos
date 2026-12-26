//! Runs calibration_server only while the vision page is calibrating.  It needs the cameras to
//! itself, so the applications in `--calibration-stops` have to be stopped.
//!
//! This is a [`SendHook`], which acts on the page's commands to calibration_server:
//!
//! * Before a START is sent, this has starter stop the other applications and start
//!   calibration_server.  The START is held until calibration_server is ready for it.  If it isn't
//!   ready in time, the START isn't sent, and this undoes the session's start.
//! * After a FINISH or a CANCEL is sent, this has starter stop calibration_server and start the
//!   other applications again.
//!
//! It also does the second one when the server starts.  Otherwise, if the server crashed or was
//! restarted during a session, the other applications would stay stopped.

use std::{
    cell::{Cell, RefCell},
    rc::Rc,
    time::Duration,
};

use aos_configuration::{Channel, ChannelExt, ConfigurationExt};
use aos_configuration_fbs::aos::Configuration;
use aos_events_event_loop_runtime::{EventLoopRuntime, RawFetcher, RawSender, Timer};
use robot_server::api::{node_of, now_ns, sleep, ChannelKey, Ready, SendHook};

/// The application's name in starter.
const APP: &str = "calibration_server";
/// The channel for the page's commands to calibration_server.
const COMMANDS: (&str, &str) = ("/calibration", "frc.vision.calibration.Command");
/// The channel for calibration_server's status.  It sends this regularly, so a new one means that
/// it's ready.
const STATUS: (&str, &str) = ("/calibration", "frc.vision.calibration.Status");
/// The actions which start a session.
const START_ACTIONS: [&str; 1] = ["START"];
/// The actions which end a session.
const END_ACTIONS: [&str; 2] = ["FINISH", "CANCEL"];

/// How long to wait for calibration_server to be ready.
const READY_TIMEOUT: Duration = Duration::from_secs(15);
/// How often to check whether it's ready.
const READY_POLL: Duration = Duration::from_millis(100);

/// What a command does to the session.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Effect {
    Starts,
    Ends,
    None,
}

/// Returns what the command `json` does to the session.
fn effect(json: &str) -> Effect {
    let Ok(command) = serde_json::from_str::<serde_json::Value>(json) else {
        return Effect::None;
    };
    match command.get("action").and_then(|action| action.as_str()) {
        Some(action) if START_ACTIONS.contains(&action) => Effect::Starts,
        Some(action) if END_ACTIONS.contains(&action) => Effect::Ends,
        _ => Effect::None,
    }
}

/// A command for starter.
#[derive(Clone, Debug, PartialEq)]
struct StarterCommand {
    command: &'static str,
    app: String,
}

impl StarterCommand {
    fn start(app: &str) -> Self {
        Self {
            command: "START",
            app: app.to_string(),
        }
    }

    fn stop(app: &str) -> Self {
        Self {
            command: "STOP",
            app: app.to_string(),
        }
    }

    /// Returns the command as the JSON for an `aos.starter.StarterRpc`.
    fn json(&self) -> String {
        serde_json::json!({"command": self.command, "name": self.app}).to_string()
    }
}

/// Returns the commands which start a session.  They stop the applications in `stops`, and then
/// start calibration_server.
fn starting(stops: &[String]) -> Vec<StarterCommand> {
    stops
        .iter()
        .map(|app| StarterCommand::stop(app))
        .chain([StarterCommand::start(APP)])
        .collect()
}

/// Returns the commands which end a session.  They stop calibration_server, and then start the
/// applications in `stops`.
fn ending(stops: &[String]) -> Vec<StarterCommand> {
    [StarterCommand::stop(APP)]
        .into_iter()
        .chain(stops.iter().map(|app| StarterCommand::start(app)))
        .collect()
}

/// Sends commands to starter.
struct Starter {
    channel: &'static Channel,
    sender: RefCell<RawSender>,
}

impl Starter {
    fn send(&self, commands: &[StarterCommand]) {
        for command in commands {
            log::info!("{} {}", command.command, command.app);
            let message = self
                .channel
                .json_to_message(&command.json())
                .expect("A StarterRpc is a StarterRpc");
            // SAFETY: json_to_message() makes a message of the channel's type.
            if let Err(error) = unsafe { self.sender.borrow_mut().send_message(&message) } {
                log::error!(
                    "Failed to ask starter to {} {}: {error}",
                    command.command,
                    command.app
                );
            }
        }
    }
}

/// The [`SendHook`] which starts and ends the sessions.
pub struct CalibrationSessions<'a> {
    /// The applications to stop during a session.
    stops: Vec<String>,
    /// The channel for [`COMMANDS`], after applying the configuration's maps.
    commands: ChannelKey,
    starter: Rc<Starter>,
    status: Rc<RefCell<RawFetcher>>,
    aos: EventLoopRuntime<'a>,
    /// The timer for checking whether calibration_server is ready.  AOS only allows timers to be
    /// created before the event loop runs, so this is shared if there are several STARTs at once.
    ready_timer: Rc<tokio::sync::Mutex<Timer>>,
    /// How many STARTs are waiting for calibration_server to be ready.
    waiting: Rc<Cell<usize>>,
}

impl<'a> CalibrationSessions<'a> {
    /// Creates the hook.  `stops` are the applications to stop during a session.  `aos`'s event
    /// loop must not be running yet.
    ///
    /// # Panics
    ///
    /// Panics if the configuration doesn't have the channels for calibration_server and starter.
    pub fn new(
        aos: EventLoopRuntime<'a>,
        config: Configuration<'static>,
        stops: Vec<String>,
    ) -> Self {
        let node = node_of(aos, config);
        let channel = |(name, type_): (&str, &str)| {
            let channel = config
                .get_channel(name, type_, "robot_server", node)
                .unwrap_or_else(|_| panic!("There's no channel {name} {type_}"));
            let key: ChannelKey = (
                channel.name().unwrap_or_default().to_string(),
                channel.type_().unwrap_or_default().to_string(),
            );
            (channel, key)
        };
        let (_, commands) = channel(COMMANDS);
        let (status, _) = channel(STATUS);
        let (starter, _) = channel(("/aos", "aos.starter.StarterRpc"));
        Self {
            stops,
            commands,
            starter: Rc::new(Starter {
                channel: starter,
                sender: RefCell::new(aos.make_raw_sender(starter)),
            }),
            status: Rc::new(RefCell::new(aos.make_raw_fetcher(status))),
            aos,
            ready_timer: Rc::new(tokio::sync::Mutex::new(aos.add_timer())),
            waiting: Rc::new(Cell::new(0)),
        }
    }

    /// Returns the channel for the page's commands.  The caller has to make it sendable.
    pub fn commands(&self) -> &ChannelKey {
        &self.commands
    }
}

/// Returns when calibration_server last sent its status, on the monotonic clock in nanoseconds.
/// Returns i64::MIN if it never has.
fn ready_time(status: &RefCell<RawFetcher>) -> i64 {
    let mut status = status.borrow_mut();
    status.fetch();
    let message = status.context();
    match message.data() {
        Some(_) => message.monotonic_event_time().into(),
        None => i64::MIN,
    }
}

impl<'a> SendHook<'a> for CalibrationSessions<'a> {
    fn started(&self) {
        self.starter.send(&ending(&self.stops));
    }

    fn before_send(&self, channel: &ChannelKey, json: &str) -> Option<Ready<'a>> {
        if *channel != self.commands || effect(json) != Effect::Starts {
            return None;
        }
        let before = ready_time(&self.status);
        self.starter.send(&starting(&self.stops));
        // Use the event loop's clock and timer, so that this also works in a simulation.
        let aos = self.aos;
        let status = self.status.clone();
        let timer = self.ready_timer.clone();
        let deadline_ns = now_ns(aos) + READY_TIMEOUT.as_nanos() as i64;
        let starter = self.starter.clone();
        let stops = self.stops.clone();
        let waiting = self.waiting.clone();
        waiting.set(waiting.get() + 1);
        Some(Box::pin(async move {
            while ready_time(&status) <= before {
                if now_ns(aos) > deadline_ns {
                    log::error!("{APP} didn't start");
                    waiting.set(waiting.get() - 1);
                    // There is no session, so start the other applications again.  If another START
                    // is still waiting, calibration_server could be ready in time for that one, so
                    // leave this to it.
                    if waiting.get() == 0 {
                        starter.send(&ending(&stops));
                    }
                    return Err(format!("{APP} didn't start"));
                }
                sleep(aos, &mut *timer.lock().await, READY_POLL).await;
            }
            waiting.set(waiting.get() - 1);
            Ok(())
        }))
    }

    fn after_send(&self, channel: &ChannelKey, json: &str) {
        if *channel == self.commands && effect(json) == Effect::Ends {
            self.starter.send(&ending(&self.stops));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use futures::future::LocalBoxFuture;
    use serde_json::json;

    #[test]
    fn knows_what_a_command_does() {
        assert_eq!(
            effect(&json!({"action": "START", "camera": 1}).to_string()),
            Effect::Starts
        );
        assert_eq!(
            effect(&json!({"action": "FINISH"}).to_string()),
            Effect::Ends
        );
        assert_eq!(
            effect(&json!({"action": "CANCEL"}).to_string()),
            Effect::Ends
        );
        assert_eq!(effect(&json!({"action": "UNDO"}).to_string()), Effect::None);
        assert_eq!(effect("{}"), Effect::None);
        assert_eq!(effect("not JSON"), Effect::None);
    }

    #[test]
    fn stops_what_is_in_the_way() {
        let stops = ["apriltag_detector0".into(), "apriltag_detector1".into()];
        let commands = |list: Vec<StarterCommand>| {
            list.iter()
                .map(|c| format!("{} {}", c.command, c.app))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            commands(starting(&stops)),
            [
                "STOP apriltag_detector0",
                "STOP apriltag_detector1",
                "START calibration_server"
            ]
        );
        assert_eq!(
            commands(ending(&stops)),
            [
                "STOP calibration_server",
                "START apriltag_detector0",
                "START apriltag_detector1"
            ]
        );
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&starting(&stops)[0].json()).unwrap(),
            json!({"command": "STOP", "name": "apriltag_detector0"})
        );
    }

    /// Runs `run` in a simulation.  It gets the hook, a function which sends calibration_server's
    /// status, and the server's event loop.  Returns the commands which starter got.
    fn starter_commands(
        run: impl for<'a> FnOnce(
            CalibrationSessions<'a>,
            Box<dyn Fn()>,
            EventLoopRuntime<'a>,
        ) -> LocalBoxFuture<'a, ()>,
    ) -> Vec<String> {
        use aos_events_simulated_event_loop::SimulatedEventLoopFactory;
        use aos_events_tokio::Simulation;
        use aos_flatbuffers::Flatbuffer;

        aos_test_init::test_init();
        let config: &'static _ = Box::leak(Box::new(
            aos_configuration::read_config_from(&aos_testing_path::artifact_path(
                std::path::Path::new("frc/vision/calibration/calibration_server_test_config.json"),
            ))
            .unwrap(),
        ));
        let channel = |(name, type_): (&str, &str)| {
            config
                .message()
                .get_channel(name, type_, "robot", None)
                .unwrap()
        };
        let rpc = channel(("/aos", "aos.starter.StarterRpc"));
        let status = channel(STATUS);
        let mut factory = SimulatedEventLoopFactory::new(config);
        let mut simulation = Simulation::new(&mut factory);
        let exit = simulation.make_exit_handle();
        let (send_status, mut statuses) = tokio::sync::mpsc::unbounded_channel();
        let got = Rc::new(RefCell::new(Vec::new()));
        let robot_got = got.clone();
        let _server = simulation.make_runtime("robot_server", "", |aos| {
            let sessions =
                CalibrationSessions::new(aos, config.message(), vec!["apriltag_detector0".into()]);
            let done = run(
                sessions,
                Box::new(move || send_status.send(()).unwrap()),
                aos,
            );
            let on_run = aos.on_run();
            aos.spawn(async move {
                (&on_run).await;
                done.await;
                exit.exit().await
            });
        });
        let _robot = simulation.make_runtime("robot", "", |robot| {
            let mut commands = robot.make_raw_watcher(rpc);
            let mut sender = robot.make_raw_sender(status);
            robot.spawn(async move {
                loop {
                    tokio::select! {
                        biased;
                        message = commands.next() => {
                            let json = rpc.message_to_json(message.data().unwrap(), 100).unwrap();
                            let command: serde_json::Value = serde_json::from_str(&json).unwrap();
                            robot_got.borrow_mut().push(format!(
                                "{} {}",
                                command["command"].as_str().unwrap(),
                                command["name"].as_str().unwrap()
                            ));
                        }
                        Some(()) = statuses.recv() => {
                            let message = status.json_to_message(r#"{"state": "IDLE"}"#).unwrap();
                            // SAFETY: json_to_message() makes a message of the channel's type.
                            unsafe { sender.send_message(&message) }.unwrap();
                        }
                    }
                }
            });
        });
        simulation.run();
        let got = got.borrow().clone();
        got
    }

    /// Returns the hook's wait for a START.
    fn start<'a>(sessions: &CalibrationSessions<'a>) -> Ready<'a> {
        sessions
            .before_send(&sessions.commands, r#"{"action": "START"}"#)
            .unwrap()
    }

    const STARTED: [&str; 2] = ["STOP apriltag_detector0", "START calibration_server"];
    const ENDED: [&str; 2] = ["STOP calibration_server", "START apriltag_detector0"];

    #[test]
    fn restarts_the_others_if_calibration_server_does_not_start() {
        let commands = starter_commands(|sessions, _send_status, aos| {
            let mut timer = aos.add_timer();
            Box::pin(async move {
                assert!(start(&sessions).await.is_err());
                // Let starter get the commands.
                sleep(aos, &mut timer, Duration::from_secs(1)).await;
            })
        });
        assert_eq!(commands, [STARTED, ENDED].concat());
    }

    #[test]
    fn leaves_the_others_stopped_during_a_session() {
        let commands = starter_commands(|sessions, send_status, aos| {
            let mut timer = aos.add_timer();
            Box::pin(async move {
                let (ready, _) = futures::join!(start(&sessions), async {
                    sleep(aos, &mut timer, Duration::from_secs(5)).await;
                    send_status();
                });
                assert_eq!(ready, Ok(()));
                sleep(aos, &mut timer, Duration::from_secs(30)).await;
            })
        });
        assert_eq!(commands, STARTED);
    }

    /// A START which times out must not stop calibration_server while another one waits for it.
    #[test]
    fn only_the_last_start_waiting_restarts_the_others() {
        let commands = starter_commands(|sessions, send_status, aos| {
            let mut timer = aos.add_timer();
            Box::pin(async move {
                let first = start(&sessions);
                futures::join!(
                    async {
                        assert!(first.await.is_err());
                        send_status();
                    },
                    async {
                        sleep(aos, &mut timer, Duration::from_secs(10)).await;
                        assert_eq!(start(&sessions).await, Ok(()));
                    }
                );
                sleep(aos, &mut timer, Duration::from_secs(1)).await;
            })
        });
        assert_eq!(commands, [STARTED, STARTED].concat());
    }
}
