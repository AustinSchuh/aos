# Robot logs

Getting from "the match just ended" to "debugging in Foxglove": list a robot's logs, bring the
ones you pick to a laptop, and open each match in the Foxglove desktop app, with no internet at
the venue. Logs are converted whole, never trimmed, so what the robot did before and after the
match is a scrub away.

The pieces:

| Piece | Where | What it does |
| --- | --- | --- |
| `/logs` | `aos/network/robot_server/logs.rs` | The routes the page uses, below. robot_server serves them on the robot; `logs_server` serves the same ones on a laptop. |
| `logs_server` | `aos/network/robot_server/logs_server_main.rs` | On a laptop: the page and `/logs` on `localhost`, over the logs it has downloaded. Downloads only the logs picked, and converts each one as soon as it's here. |
| `log_manager` | `frc/logs/log_manager*` | C++, run as a child process for anything that reads inside a log: finds its matches (from `/frc frc.JoystickState`), summarizes what went wrong, and converts it to MCAP with `aos/util:log_to_mcap_lib`. |
| The page | `frc/logs/www/` | One page for both. On the robot it's `/logs.html`, and the vision page's **Logs** tab. On a laptop it's `http://localhost:8080/`. |
| A Foxglove layout | `frc/logs/layouts/robot_logs.json` | Battery and brownouts, the match, and the robot's text errors. A robot's own layout adds its motors' currents against their limits. |

## Using it

On a laptop, once per event:

1. Trust the robot (`trust_orin.py`), as for the robot's other pages.
2. Install the Foxglove desktop app with its Standalone License, for offline use, and put the
   layout in its `standalone` folder so every log opens with it.

After a match:

```text
bazel run //aos/network/robot_server:logs_server -- \
    --robot=https://orin-1868-1.local --robot-ca=<the team CA's ca.crt>
```

Open <http://localhost:8080/>. Tick the robot's logs to bring over and press **Download
selected**. Each is downloaded (resuming where a dropped download stopped), moved into
`~/frc_logs` once complete, then converted. A log downloaded while the robot was still writing it
says **incomplete on laptop**: download it again for the rest, and it's converted again.
Downloads and conversions that fail are listed under **Problems** until retried or dismissed. Each match gets an **Open in Foxglove** button,
which opens the MCAP in the desktop app just before the match starts. Everything stays on the
laptop with the robot off.

On the robot, the same page is at `https://<robot>/logs.html` and on the vision page's **Logs**
tab: download a log as stored, or convert one there while the robot is disabled.

## The `/logs` routes

```text
GET    /logs/info                  {"mode": "robot" | "laptop", "free_bytes", "robot", "enabled"}
GET    /logs/presets               the channel presets conversion offers
GET    /logs                       {"logs": [...]}: files, sizes, matches, MCAPs, jobs; and
                                   {"expected": [...]}: what became of each expected log
GET    /logs/{log}/summary         log_manager's summary: matches, faults, errors, channels
GET    /logs/{log}/files/{*path}   one of the log's files, as stored, with Range
GET    /logs/{log}/download        the whole log, as stored, as one tar file
POST   /logs/{log}/convert         {"preset": "all"} or {"channels": ["<name> <type>"]}
DELETE /logs/{log}                 deletes the log, its summary and its MCAPs
GET    /logs/jobs, /logs/jobs/{id} conversions and downloads, and how far along they are
DELETE /logs/jobs/{id}             cancels one, or forgets it if it's finished
DELETE /logs/expected/{name}       forgets an expected log that isn't here
GET    /logs/mcap/{file}           an MCAP, with Range and CORS, for Foxglove
GET    /logs/robot                 laptop: the robot's logs, marked with which are here
POST   /logs/robot/{log}/pull      laptop: downloads one of the robot's logs
```

The page only talks to the server it came from: on a laptop, `logs_server` talks to the robot.
Requests that change anything are refused from other sites' pages, and `logs_server` answers only
to `localhost` unless `--listen` says otherwise.

## On the robot

robot_server serves `/logs` when given `--logs-dir`, the folder the logger writes into (`logs`,
beside the binaries, on the Orin). `log_manager` is deployed beside robot_server. It finds both
logger_main's `fbs_log-*` and the vision robot's `image_log-*`.

- **Converting only runs while the robot is disabled.** robot_server reads `/frc
  frc.JoystickState`; a request while enabled is refused, and a conversion stops if the robot is
  enabled. No JoystickState, or an old one, means robot code isn't running, so it's disabled.
- **It never gets in robot code's way.** `log_manager` runs at the lowest CPU priority, and idle
  I/O priority on Linux. Each download is limited to `--logs-max-download-rate` bytes a second
  (20 MB/s by default) so it can't starve the logger.
- **Converting leaves the logger its space.** image_logger stops with 50 GiB or less free, so a
  conversion is refused, or stopped, below `--logs-min-free-bytes` (55 GiB by default).
- **The log being written can't be deleted.** That's the one a `-current` link names, if it
  changed in the last minute and isn't in `finished/`.

### Did the robot get every log?

Two folders beside the logs have files with matching names, so comparing them shows what's
missing:

```text
logs/expected/image_log-060_<date>-q12.json   image_logger, when the log starts
logs/finished/image_log-060_<date>-q12.json   image_logger, once it's closed: its files and sizes
logs/expected/missing-<date>.json             robot_server, when the robot was enabled for 5 s
                                              with nothing logging, or briefly and nothing did
```

The page counts them, and lists the ones that aren't `finished`:

| State | Meaning |
| --- | --- |
| `writing` | Being written now. |
| `finished` | Closed properly, with every file still there. |
| `files_missing` | Closed properly, but files have since gone or been cut short. |
| `cut_off` | Never closed: the logger crashed, or the robot lost power. |
| `never_started` | The robot was enabled, but nothing logged: the logger wasn't running, or the disk was too full. |

Auto and teleop are one log. `expected/` can't list a log's files, since the logger opens new ones
as it goes. Only image_logger writes these, so `fbs_log-*` logs, and logs from before this, aren't
counted. Nothing is noted if robot_server isn't running either.

MCAPs and summaries go in `logs_server/` in the log folder (`--logs-output-dir` to move them).

## Channels

Converting with the `all` preset writes every channel. Other presets, and picking channels by
hand on the page, write fewer, always with `/aos aos.logging.LogMessageFbs`, `/frc
frc.RobotState` and `/frc frc.JoystickState`, which the layout needs. The generic presets are
`all`, `power` (RobotState and every Position) and `errors` (starter status and every Status).
A robot replaces them with its own through `--logs-presets` (robot_server) or `--presets`
(`logs_server`):

```json
{"presets": [{"name": "superstructure", "description": "Everything on /superstructure.",
              "regexes": ["/superstructure .*"]}]}
```

## What the summary finds

`log_manager analyze` replays a log once and records:

- **Matches**, from JoystickState's match type, number, event and alliance, with when auto and
  teleop started and ended, on both clocks. `foxglove_time` is the time for Foxglove's `time=`:
  log_to_mcap stamps messages with the monotonic clock, so it's monotonic time as an epoch.
- **Enabled periods**, with or without a field.
- **Faults**: every `errors` vector of enums (CAN device and zeroing errors), every `estopped`
  that's true, in any Position or Status, with its CAN ID when the table has one; and brownouts.
- **Text errors**: `/aos` log messages at ERROR and FATAL.
- **The lowest battery voltage**, and when.

## Trying it without a robot

`//frc/logs/sim:logs_robot_sim` is a robot that logs, simulated, on a Mac or
Linux: the real robot_server and `image_logger`'s own code, with a fake driver
station, camera and disk space.

```sh
bazel run -c opt //frc/logs/sim:logs_robot_sim
```

It prints the robot page's address, and the `logs_server` command for the
laptop's side. Then type commands, such as `enable`, `match 12`, `disable`,
`logger stop`, `disk full` or `power off`. It keeps its logs, so running it
again after `power off` is the robot rebooting.

It doesn't cover the Orin's disk speed, real camera rates, or a real power cut:
`power off` only kills the program, so what it had written is still on disk.
