//! What `/logs` says about a log beyond its files, worked out from its name, its `finished/`
//! entry and its summary: which match it's of, what's missing from it, and when things went
//! wrong.  All of it is JSON in and JSON out, reading no files.  See `frc/logs/README.md`.

use std::collections::{BTreeMap, VecDeque};

use serde_json::{json, Value};

/// A channel sent on at least this often, on average, should always have something in a log.
const STEADY_HZ: f64 = 1.0;
/// Logs shorter than this don't say how often channels are usually sent on, or what's missing.
const MIN_SECONDS: f64 = 3.0;
/// How many logs say how fast the robot logs, or how often a channel is sent on.
const USUAL_LOGS: usize = 5;
/// A channel that isn't a camera's is usual once it's in this many of [`USUAL_LOGS`] in a row.
/// Some depend on what the robot was doing.
const USUAL_TIMES: usize = 3;
/// How much is remembered of deleted logs.
const MAX_PAST: usize = 20;
/// A camera slower than this much of its usual rate is slow.
const SLOW: f64 = 0.5;
/// What a camera's images are sent as.
const CAMERA_TYPE: &str = "frc.vision.CameraImage";
/// How long a match takes to log: auto, the gap, teleop, and image_logger's 10 s after.
const MATCH_SECONDS: f64 = 180.0;
/// The most marks on one match's timeline.
const MAX_EVENTS: usize = 200;

/// The match in a log's name, as image_logger adds it: `<log>-<event>-q12`, or with `-r2` for a
/// replay.  In the same form as a match in a summary.
pub fn match_in_name(name: &str) -> Option<Value> {
    // <kind>_log-<index>_<date>_<time>, then the match.
    let (_, rest) = name.split_once("_log-")?;
    let (_, rest) = rest.split_once('_')?;
    let rest = rest.get("2026-03-14_10-02-11".len()..)?.strip_prefix('-')?;
    let number = |text: &str| -> Option<u64> {
        (!text.is_empty() && text.bytes().all(|c| c.is_ascii_digit()))
            .then(|| text.parse().ok())
            .flatten()
    };
    let (rest, replay) = match rest.rsplit_once("-r") {
        Some((start, replay)) if number(replay).is_some() => (start, number(replay)?),
        _ => (rest, 1),
    };
    let (event, code) = rest.rsplit_once('-').unwrap_or(("", rest));
    let match_type = match code.get(..1)? {
        "p" => "practice",
        "q" => "qualification",
        "e" => "elimination",
        _ => return None,
    };
    Some(json!({
        "match_type": match_type,
        "match_number": number(&code[1..])?,
        "replay_number": replay,
        "event_name": event,
        "alliance": "unknown",
    }))
}

/// How many messages each channel, `<name> <type>`, has in a log, and how long the log is.
#[derive(Clone, Debug, Default)]
pub struct Contents {
    seconds: f64,
    counts: BTreeMap<String, u64>,
}

impl Contents {
    /// From a log's `finished/` entry, or else its summary.  `None` if neither says.
    pub fn of(finished: &Value, summary: &Value) -> Option<Self> {
        let (seconds, channels) = if let Some(channels) = finished["channels"].as_array() {
            (finished["seconds"].as_f64()?, channels)
        } else {
            let at = |key: &str| summary[key]["monotonic_sec"].as_f64();
            (at("end")? - at("start")?, summary["channels"].as_array()?)
        };
        // An older logger's entry, or one that was told nothing.
        if channels.is_empty() || seconds < MIN_SECONDS {
            return None;
        }
        let counts = channels
            .iter()
            .filter_map(|channel| {
                Some((
                    format!(
                        "{} {}",
                        channel["name"].as_str()?,
                        channel["type"].as_str()?
                    ),
                    channel["count"].as_u64()?,
                ))
            })
            .collect();
        Some(Self { seconds, counts })
    }

    fn rate(&self, channel: &str) -> f64 {
        self.counts.get(channel).copied().unwrap_or(0) as f64 / self.seconds
    }

    /// How often each channel that's sent on steadily was.
    fn steady(&self) -> BTreeMap<String, f64> {
        self.counts
            .keys()
            .map(|channel| (channel.clone(), self.rate(channel)))
            .filter(|(_, rate)| *rate >= STEADY_HZ)
            .collect()
    }
}

/// The first part of a channel's name, which for a camera's channels is the camera: `/camera1`.
fn source_of(channel: &str) -> String {
    match channel.split(['/', ' ']).nth(1) {
        Some(first) => format!("/{first}"),
        None => channel.to_string(),
    }
}

/// What deleted logs had, and which sources aren't used any more, for one kind of log, oldest
/// first.  Without it, deleting old logs would forget that a camera ever worked.
///
/// Each goes after the log whose index is its `key`.  Loggers number a log one more than the
/// newest there is, so numbers are used again once the newest is deleted, and keys are kept no
/// higher than the newest log left.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Past(Vec<(i64, PastEvent)>);

#[derive(Clone, Debug, PartialEq)]
enum PastEvent {
    /// A deleted log, and how often each steady channel was sent on.
    Log(BTreeMap<String, f64>),
    /// This source isn't used from here on, unless it's seen again.
    Unused(String),
}

impl Past {
    pub fn from_json(json: &Value) -> Self {
        let event = |event: &Value| {
            let kind = if let Some(source) = event["unused"].as_str() {
                PastEvent::Unused(source.to_string())
            } else {
                let rates = event["rates"].as_object()?.iter();
                PastEvent::Log(
                    rates
                        .filter_map(|(channel, rate)| Some((channel.clone(), rate.as_f64()?)))
                        .collect(),
                )
            };
            Some((event["key"].as_i64()?, kind))
        };
        Self(
            json.as_array()
                .into_iter()
                .flatten()
                .filter_map(event)
                .collect(),
        )
    }

    pub fn to_json(&self) -> Value {
        self.0
            .iter()
            .map(|(key, event)| match event {
                PastEvent::Log(rates) => json!({"key": key, "rates": rates}),
                PastEvent::Unused(source) => json!({"key": key, "unused": source}),
            })
            .collect()
    }

    /// Adds `event` before everything that came after the log numbered `index`.
    fn insert(&mut self, index: i64, key: i64, event: PastEvent) {
        let at = self.0.partition_point(|(other, _)| *other < index);
        self.0.insert(at, (key, event));
    }

    /// Remembers the log numbered `index`, which is being deleted, leaving `newest_left`.
    pub fn delete(&mut self, index: u64, contents: Option<&Contents>, newest_left: Option<u64>) {
        let index = index as i64;
        if let Some(contents) = contents {
            self.insert(index, index, PastEvent::Log(contents.steady()));
        }
        let newest_left = newest_left.map_or(-1, |newest| newest as i64);
        for (key, _) in &mut self.0 {
            *key = (*key).min(newest_left);
        }
        // Fold the oldest together, keeping everything that was ever usual.
        while self.0.len() > MAX_PAST {
            let (_, oldest) = self.0.remove(0);
            let PastEvent::Log(mut rates) = oldest else {
                continue;
            };
            match &mut self.0[0].1 {
                PastEvent::Log(next) => {
                    rates.append(next);
                    *next = rates;
                }
                PastEvent::Unused(source) => {
                    rates.retain(|channel, _| source_of(channel) != *source);
                    self.0[0].1 = PastEvent::Log(rates);
                }
            }
        }
    }

    /// Notes that `source` isn't used from the log numbered `index` on.
    pub fn stop_using(&mut self, index: u64, source: &str) {
        let index = index as i64;
        self.insert(index, index - 1, PastEvent::Unused(source.to_string()));
    }
}

/// What the logs so far say is usual.
#[derive(Default)]
struct Usual {
    /// How often each usual channel is sent on, in the last few logs where that was right.
    known: BTreeMap<String, Vec<f64>>,
    /// Steady channels in the last few logs.
    recent: VecDeque<BTreeMap<String, f64>>,
}

impl Usual {
    fn rate(&self, channel: &str) -> Option<f64> {
        let mut rates = self.known.get(channel)?.clone();
        rates.sort_by(f64::total_cmp);
        rates.get(rates.len() / 2).copied()
    }

    fn learn(&mut self, steady: BTreeMap<String, f64>) {
        self.recent.push_back(steady.clone());
        if self.recent.len() > USUAL_LOGS {
            self.recent.pop_front();
        }
        for (channel, rate) in steady {
            // A camera that's been slow for a while is still slow.
            if self.rate(&channel).is_some_and(|usual| rate < usual * SLOW) {
                continue;
            }
            let times = self
                .recent
                .iter()
                .filter(|log| log.contains_key(&channel))
                .count();
            if self.known.contains_key(&channel) || is_camera(&channel) || times >= USUAL_TIMES {
                let rates = self.known.entry(channel).or_default();
                rates.push(rate);
                if rates.len() > USUAL_LOGS {
                    rates.remove(0);
                }
            }
        }
    }

    fn stop_using(&mut self, source: &str) {
        self.known.retain(|channel, _| source_of(channel) != source);
        for log in &mut self.recent {
            log.retain(|channel, _| source_of(channel) != source);
        }
    }

    /// What `log` lacks: see [`quiet_channels`].
    fn quiet(&self, log: &Contents) -> Vec<Value> {
        #[derive(Default)]
        struct Quiet {
            camera: bool,
            nothing: bool,
            channels: Vec<String>,
        }
        let mut sources: BTreeMap<String, Quiet> = BTreeMap::new();
        for channel in self.known.keys() {
            let camera = is_camera(channel);
            let nothing = log.rate(channel) == 0.0;
            let slow = self
                .rate(channel)
                .is_some_and(|usual| log.rate(channel) < usual * SLOW);
            if nothing || (camera && slow) {
                let quiet = sources.entry(source_of(channel)).or_default();
                quiet.camera |= camera;
                quiet.nothing |= nothing;
                quiet.channels.push(channel.clone());
            }
        }
        sources
            .into_iter()
            .map(|(source, quiet)| {
                json!({
                    "source": source,
                    "camera": quiet.camera,
                    "state": if quiet.nothing { "nothing" } else { "slow" },
                    "channels": quiet.channels,
                })
            })
            .collect()
    }
}

fn is_camera(channel: &str) -> bool {
    channel
        .strip_suffix(CAMERA_TYPE)
        .is_some_and(|name| name.ends_with(' '))
}

/// What usually has data and doesn't in each of `logs`, one kind of log by index, going by those
/// before it.  It's said of every log until there's data again, however long that is, or someone
/// says it isn't used any more ([`Past::stop_using`]).  Grouped by the first part of the
/// channels' names, which for a camera is the camera.  Each has
///
/// * `source`: `/camera1`
/// * `camera`: whether it's a camera that's missing images
/// * `state`: `nothing`, or for a camera `slow`
/// * `channels`: which, as `<name> <type>`
///
/// With no earlier log, nothing is known to be missing.
pub fn quiet_channels(logs: &BTreeMap<u64, Contents>, past: &Past) -> BTreeMap<u64, Vec<Value>> {
    let mut usual = Usual::default();
    let mut past = past.0.iter().peekable();
    let mut quiet = BTreeMap::new();
    for (&index, log) in logs {
        while let Some((_, event)) = past.next_if(|(key, _)| *key < index as i64) {
            match event {
                PastEvent::Log(steady) => usual.learn(steady.clone()),
                PastEvent::Unused(source) => usual.stop_using(source),
            }
        }
        quiet.insert(index, usual.quiet(log));
        usual.learn(log.steady());
    }
    quiet
}

/// How many more matches fit in `bytes`, going by the `finished/` entries of the latest logs,
/// newest first.  `None` if they don't say how fast the robot logs.
pub fn matches_that_fit<'a>(
    bytes: u64,
    finished: impl IntoIterator<Item = &'a Value>,
) -> Option<u64> {
    let (mut size, mut seconds) = (0.0, 0.0);
    let usable = finished
        .into_iter()
        .filter(|entry| entry["seconds"].as_f64().unwrap_or(0.0) >= MIN_SECONDS)
        .take(USUAL_LOGS);
    for entry in usable {
        seconds += entry["seconds"].as_f64()?;
        size += entry["files"]
            .as_array()?
            .iter()
            .filter_map(|file| file["size"].as_f64())
            .sum::<f64>();
    }
    if size <= 0.0 {
        return None;
    }
    Some((bytes as f64 / (size / seconds * MATCH_SECONDS)) as u64)
}

fn seconds(time: &Value) -> Option<f64> {
    time["monotonic_sec"].as_f64()
}

/// The most points in a preview of the battery.
const BATTERY_POINTS: usize = 120;
/// The least time between them: log_manager keeps two readings a second.
const BATTERY_PERIOD: f64 = 0.5;

/// The battery's voltage in `summary` from `from` to `to`, small enough to preview: the lowest
/// reading, `[seconds, volts]`, in each `period` that has any.  Null if there are none.
fn battery(summary: &Value, from: f64, to: f64) -> Value {
    let period = ((to - from) / BATTERY_POINTS as f64).max(BATTERY_PERIOD);
    let mut lowest: BTreeMap<u64, (f64, f64)> = BTreeMap::new();
    for reading in summary["battery"].as_array().into_iter().flatten() {
        let (Some(time), Some(volts)) = (reading[0].as_f64(), reading[1].as_f64()) else {
            continue;
        };
        if time < from || time > to {
            continue;
        }
        let point = lowest
            .entry(((time - from) / period) as u64)
            .or_insert((time, volts));
        if volts < point.1 {
            *point = (time, volts);
        }
    }
    if lowest.is_empty() {
        return Value::Null;
    }
    let points: Vec<_> = lowest.into_values().collect();
    json!({"period": period, "points": points})
}

/// What happened in `summary` from `from` to `to`, in seconds on the log's monotonic clock:
///
/// * `periods`: when the robot was enabled, and in `auto`
/// * `events`: what went wrong, each with a `kind`, when (`time`, and for some `end`) and `text`:
///   `critical` (a FATAL message, or an e-stop), `brownout`, `error` (an ERROR message) or
///   `fault` (a device's or a mechanism's errors: when each kind started)
/// * `counts`: how many of each kind, though only [`MAX_EVENTS`] are in `events`
/// * `from` and `to`: what a timeline should show
/// * `battery`: its voltage while the robot was enabled, and between: see [`battery`]
fn happenings(summary: &Value, from: f64, to: f64) -> Value {
    let list = |key: &str| summary[key].as_array().map_or(&[][..], Vec::as_slice);
    let inside = |start: f64, end: f64| start <= to && end >= from;
    let text = |value: &Value| value.as_str().unwrap_or_default().to_string();

    let periods: Vec<Value> = list("enabled_periods")
        .iter()
        .filter_map(|period| {
            let (start, end) = (seconds(&period["start"])?, seconds(&period["end"])?);
            inside(start, end).then(|| {
                json!({
                    "start": start.max(from),
                    "end": end.min(to),
                    "auto": period["autonomous"],
                })
            })
        })
        .collect();

    // In order of importance, to keep the most important.
    let (mut critical, mut brownouts, mut errors, mut faults) = (vec![], vec![], vec![], vec![]);
    for message in list("log_messages") {
        let Some(time) = seconds(&message["time"]) else {
            continue;
        };
        if !inside(time, time) {
            continue;
        }
        let what = [text(&message["name"]), text(&message["message"])]
            .into_iter()
            .filter(|part| !part.is_empty())
            .collect::<Vec<_>>()
            .join(": ");
        if message["level"] == "FATAL" {
            critical.push(json!({"kind": "critical", "time": time, "text": what}));
        } else {
            errors.push(json!({"kind": "error", "time": time, "text": what}));
        }
    }
    for brownout in list("brownouts") {
        let (Some(start), Some(end)) = (seconds(&brownout["start"]), seconds(&brownout["end"]))
        else {
            continue;
        };
        if inside(start, end) {
            let volts = brownout["min_volts"]
                .as_f64()
                .map_or(String::new(), |volts| format!(", down to {volts:.1} V"));
            brownouts.push(json!({
                "kind": "brownout",
                "time": start.max(from),
                "end": end.min(to),
                "text": format!("Brownout for {:.1} s{volts}", end - start),
            }));
        }
    }
    for fault in list("faults") {
        let (Some(first), Some(last)) = (seconds(&fault["first"]), seconds(&fault["last"])) else {
            continue;
        };
        // Brownouts are above, one at a time.
        if !inside(first, last) || fault["what"] == "browned_out" {
            continue;
        }
        let can_id = fault["can_id"]
            .as_i64()
            .map_or(String::new(), |id| format!(" (CAN {id})"));
        let what = format!(
            "{}{can_id}: {} in {}",
            text(&fault["what"]),
            text(&fault["path"]),
            text(&fault["channel"])
        );
        let estop = fault["what"] == "estopped";
        let event = json!({
            "kind": if estop { "critical" } else { "fault" },
            "time": first.max(from),
            "end": last.min(to),
            "text": what,
        });
        if estop {
            critical.push(event);
        } else {
            faults.push(event);
        }
    }
    let counts = json!({
        "critical": critical.len(),
        "brownout": brownouts.len(),
        "error": errors.len(),
        "fault": faults.len(),
    });
    let mut events: Vec<Value> = [critical, brownouts, errors, faults].concat();
    events.truncate(MAX_EVENTS);
    events.sort_by(|a, b| {
        f64::total_cmp(
            &a["time"].as_f64().unwrap_or(0.0),
            &b["time"].as_f64().unwrap_or(0.0),
        )
    });
    // As the page's timeline: the match, not the wait for it.
    let edge = |period: Option<&Value>, key: &str| period.and_then(|p| p[key].as_f64());
    let battery = battery(
        summary,
        edge(periods.first(), "start").unwrap_or(from),
        edge(periods.last(), "end").unwrap_or(to),
    );
    json!({"from": from, "to": to, "periods": periods, "events": events, "counts": counts,
           "battery": battery})
}

/// What the list says about a log's summary: its matches, what happened in each, and how much
/// went wrong.  A log that's of no match has the same for all of it, as `run`.
pub fn summary_brief(summary: &Value) -> Value {
    let matches: Vec<Value> = summary["matches"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|m| {
            let mut brief = json!({});
            for key in [
                "label",
                "match_type",
                "match_number",
                "replay_number",
                "alliance",
                "event_name",
                "start",
                "auto_start",
                "teleop_start",
                "end",
                "min_battery_voltage",
            ] {
                brief[key] = m[key].clone();
            }
            if let (Some(from), Some(to)) = (seconds(&m["start"]), seconds(&m["end"])) {
                brief["happened"] = happenings(summary, from, to);
            }
            brief
        })
        .collect();
    let run = match (seconds(&summary["start"]), seconds(&summary["end"])) {
        (Some(from), Some(to)) if matches.is_empty() => happenings(summary, from, to),
        _ => Value::Null,
    };
    let count = |key: &str| summary[key].as_array().map_or(0, Vec::len);
    json!({
        "start": summary["start"],
        "end": summary["end"],
        "matches": matches,
        "run": run,
        "fault_count": count("faults"),
        "error_count": count("log_messages"),
        "min_battery_voltage": summary["min_battery_voltage"],
        // Not in summaries from before there was a preview of it.
        "has_battery": has_battery(summary),
    })
}

/// Whether `summary` has the battery's voltage through the log, even if there wasn't any.
pub fn has_battery(summary: &Value) -> bool {
    summary["battery"].is_array()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_match_in_a_name() {
        let of = |name: &str| {
            match_in_name(name).map(|m| {
                format!(
                    "{} {} r{} {}",
                    m["match_type"].as_str().unwrap(),
                    m["match_number"],
                    m["replay_number"],
                    m["event_name"].as_str().unwrap()
                )
            })
        };
        let log = "image_log-060_1970-01-01_00-02-15";
        assert_eq!(
            of(&format!("{log}-MOSE-e11")).unwrap(),
            "elimination 11 r1 MOSE"
        );
        assert_eq!(of(&format!("{log}-q7")).unwrap(), "qualification 7 r1 ");
        assert_eq!(
            of(&format!("{log}-CA-BL-p3-r2")).unwrap(),
            "practice 3 r2 CA-BL"
        );
        for other in ["", "-", "-MOSE", "-q", "-x12", "-é1"] {
            assert_eq!(of(&format!("{log}{other}")), None, "{other}");
        }
        assert_eq!(of("image_log-060_short"), None);
        assert_eq!(of("nonsense"), None);
    }

    /// A 10 s log with these message counts.
    fn contents(counts: &[(&str, u64)]) -> Contents {
        let channels: Vec<Value> = counts
            .iter()
            .map(|(channel, count)| {
                let (name, type_) = channel.split_once(' ').unwrap();
                json!({"name": name, "type": type_, "count": count})
            })
            .collect();
        Contents::of(
            &json!({"seconds": 10.0, "channels": channels}),
            &Value::Null,
        )
        .unwrap()
    }

    const CAMERA_0: &str = "/camera0 frc.vision.CameraImage";
    const CAMERA_1: &str = "/camera1 frc.vision.CameraImage";
    const GRAY_1: &str = "/camera1/gray frc.vision.CameraImage";
    const LOCALIZER: &str = "/localizer frc.vision.Status";
    const COMMAND: &str = "/aos aos.starter.StarterRpc";

    /// What each of `logs`, numbered from 0, lacks: `<source> <state>`.
    fn lacks(logs: &[&Contents], past: &Past) -> Vec<Vec<String>> {
        let logs = logs
            .iter()
            .enumerate()
            .map(|(index, log)| (index as u64, (*log).clone()))
            .collect();
        quiet_channels(&logs, past)
            .into_values()
            .map(|quiet| {
                quiet
                    .iter()
                    .map(|quiet| {
                        format!(
                            "{} {}",
                            quiet["source"].as_str().unwrap(),
                            quiet["state"].as_str().unwrap()
                        )
                    })
                    .collect()
            })
            .collect()
    }

    fn good() -> Contents {
        contents(&[
            (CAMERA_0, 1000),
            (CAMERA_1, 1000),
            (GRAY_1, 1000),
            (LOCALIZER, 500),
            (COMMAND, 2),
        ])
    }

    fn without_camera_1() -> Contents {
        contents(&[(CAMERA_0, 1000), (LOCALIZER, 500)])
    }

    const NOTHING: [&str; 1] = ["/camera1 nothing"];

    #[test]
    fn says_what_a_log_lacks() {
        let (good, dead) = (good(), without_camera_1());
        // Nothing to go by, or nothing wrong.  Rarely sent channels don't count.
        let none = Past::default();
        assert_eq!(lacks(&[&dead, &dead], &none), [vec![""; 0], vec![]]);
        // One camera is one problem, with all its channels.
        let logs = BTreeMap::from([(3, good.clone()), (7, dead.clone())]);
        assert_eq!(
            quiet_channels(&logs, &none)[&7],
            [
                json!({"source": "/camera1", "camera": true, "state": "nothing",
                    "channels": [CAMERA_1, GRAY_1]})
            ]
        );

        // Another channel has to be in a few logs first.
        let no_localizer = contents(&[(CAMERA_0, 1000)]);
        let logs = [&dead, &dead, &no_localizer, &dead, &no_localizer];
        let lacking = lacks(&logs, &none);
        assert!(lacking[2].is_empty());
        assert_eq!(lacking[4], ["/localizer nothing"]);
    }

    /// However long it's been, it's still wrong.
    #[test]
    fn keeps_saying_so() {
        let (good, dead) = (good(), without_camera_1());
        let mut logs = vec![&good];
        logs.extend([&dead; 30]);
        logs.push(&good);
        let lacking = lacks(&logs, &Past::default());
        assert!(lacking[1..=30].iter().all(|lacks| lacks == &NOTHING));
        assert!(lacking[31].is_empty());

        // Nor does being slow become usual.
        let slow = contents(&[(CAMERA_0, 300)]);
        let camera = contents(&[(CAMERA_0, 1000)]);
        let mut logs = vec![&camera];
        logs.extend([&slow; 30]);
        let lacking = lacks(&logs, &Past::default());
        assert!(lacking[1..].iter().all(|lacks| lacks == &["/camera0 slow"]));
    }

    #[test]
    fn stops_when_told_it_isnt_used() {
        let (good, dead) = (good(), without_camera_1());
        let mut past = Past::default();
        past.stop_using(2, "/camera1");
        // From that log on, until it's back.
        assert_eq!(
            lacks(&[&good, &dead, &dead, &dead, &good, &dead], &past),
            [
                vec![],
                NOTHING.to_vec(),
                vec![],
                vec![],
                vec![],
                NOTHING.to_vec()
            ]
        );
    }

    #[test]
    fn remembers_deleted_logs() {
        let (good, dead) = (good(), without_camera_1());
        // Log 0 had the camera; 1 and 2 don't.
        let mut past = Past::default();
        past.delete(0, Some(&good), Some(2));
        let left = BTreeMap::from([(1, dead.clone()), (2, dead.clone())]);
        assert_eq!(quiet_channels(&left, &past)[&1].len(), 1);

        // Deleting a later log says nothing about an earlier one.
        let mut later = Past::default();
        later.delete(5, Some(&good), Some(6));
        let left = BTreeMap::from([(4, dead.clone()), (6, dead.clone())]);
        let quiet = quiet_channels(&left, &later);
        assert_eq!((quiet[&4].len(), quiet[&6].len()), (0, 1));

        // With all of them gone, numbers start again from 0.
        past.delete(2, Some(&dead), Some(1));
        past.delete(1, Some(&dead), None);
        assert_eq!(lacks(&[&dead], &past), [NOTHING]);
        // As kept in a file.
        assert_eq!(Past::from_json(&past.to_json()), past);

        // Not used, then the same.
        let mut unused = Past::default();
        unused.stop_using(1, "/camera1");
        unused.delete(1, Some(&dead), Some(0));
        unused.delete(0, Some(&good), None);
        assert!(lacks(&[&dead], &unused)[0].is_empty());

        // However many are deleted.
        for index in 0..100 {
            past.delete(index, Some(&dead), None);
            unused.delete(index, Some(&dead), None);
        }
        assert!(past.0.len() <= MAX_PAST);
        assert_eq!(lacks(&[&dead], &past), [NOTHING]);
        assert!(lacks(&[&dead], &unused)[0].is_empty());
    }

    #[test]
    fn reads_contents_from_either_place() {
        let summary = json!({
            "start": {"monotonic_sec": 5.0}, "end": {"monotonic_sec": 25.0},
            "channels": [{"name": "/a", "type": "T", "count": 40}],
        });
        let from_summary = Contents::of(&Value::Null, &summary).unwrap();
        assert_eq!(from_summary.rate("/a T"), 2.0);
        // An entry from before they had channels.
        assert!(Contents::of(&json!({"files": []}), &Value::Null).is_none());
        // Too short to say.
        assert!(Contents::of(
            &json!({"seconds": 1.0, "channels": [{"name": "/a", "type": "T", "count": 1}]}),
            &Value::Null
        )
        .is_none());
    }

    #[test]
    fn counts_the_matches_that_fit() {
        let log = |seconds: f64, size: u64| json!({"seconds": seconds, "files": [{"path": "a", "size": size}]});
        // 1 MB/s is 180 MB a match.
        let logs = [log(100.0, 100_000_000), log(1.0, 999_999_999)];
        assert_eq!(matches_that_fit(1_000_000_000, &logs), Some(5));
        assert_eq!(matches_that_fit(0, &logs), Some(0));
        assert_eq!(matches_that_fit(1_000_000_000, &[]), None);
        assert_eq!(
            matches_that_fit(1_000_000_000, &[json!({"files": []})]),
            None
        );
    }

    #[test]
    fn says_what_happened_in_each_match() {
        let at = |t: f64| json!({"monotonic_sec": t});
        let mut summary = json!({
            "start": at(0.0), "end": at(500.0),
            "matches": [
                {"label": "qm1", "start": at(100.0), "end": at(200.0)},
                {"label": "qm2", "start": at(300.0), "end": at(400.0)},
            ],
            "enabled_periods": [
                {"start": at(110.0), "end": at(130.0), "autonomous": true},
                {"start": at(310.0), "end": at(330.0), "autonomous": false},
            ],
            "log_messages": [
                {"time": at(120.0), "level": "FATAL", "name": "app", "message": "died"},
                {"time": at(121.0), "level": "ERROR", "name": "", "message": "hm"},
                {"time": at(250.0), "level": "FATAL", "name": "app", "message": "in between"},
            ],
            "brownouts": [{"start": at(115.0), "end": at(116.5), "min_volts": 6.25}],
            "faults": [
                {"channel": "/c C", "path": "errors", "what": "READ_FAILED", "can_id": 8,
                 "first": at(90.0), "last": at(320.0)},
                {"channel": "/frc R", "path": "browned_out", "what": "browned_out",
                 "can_id": null, "first": at(115.0), "last": at(116.5)},
                {"channel": "/s S", "path": "estopped", "what": "estopped", "can_id": null,
                 "first": at(320.0), "last": at(330.0)},
            ],
        });
        let brief = summary_brief(&summary);
        let first = &brief["matches"][0]["happened"];
        assert_eq!(
            first["counts"],
            json!({"critical": 1, "brownout": 1, "error": 1, "fault": 1})
        );
        assert_eq!(
            first["periods"],
            json!([{"start": 110.0, "end": 130.0, "auto": true}])
        );
        let events: Vec<&str> = first["events"]
            .as_array()
            .unwrap()
            .iter()
            .map(|event| event["text"].as_str().unwrap())
            .collect();
        assert_eq!(
            events,
            [
                // Already failing when the match started.
                "READ_FAILED (CAN 8): errors in /c C",
                "Brownout for 1.5 s, down to 6.2 V",
                "app: died",
                "hm",
            ]
        );
        assert_eq!(first["events"][0]["time"], 100.0);
        assert_eq!(
            brief["matches"][1]["happened"]["counts"],
            json!({"critical": 1, "brownout": 0, "error": 0, "fault": 1})
        );
        assert_eq!(brief["run"], Value::Null);

        // With no match, the whole log.
        summary["matches"] = json!([]);
        let brief = summary_brief(&summary);
        assert_eq!(brief["run"]["counts"]["critical"], 3);
        assert_eq!(brief["run"]["to"], 500.0);
    }

    #[test]
    fn previews_the_battery() {
        // An hour, with one short dip.
        let readings: Vec<Value> = (0..7200)
            .map(|i| json!([i as f64 / 2.0, if i == 4001 { 6.5 } else { 12.0 }]))
            .collect();
        let summary = json!({"battery": readings});
        let whole = battery(&summary, 0.0, 3600.0);
        let points = whole["points"].as_array().unwrap();
        assert!(points.len() <= BATTERY_POINTS);
        assert!(points.contains(&json!([2000.5, 6.5])));
        // Only what's asked for, no closer than it was kept.
        let part = battery(&summary, 10.0, 12.0);
        assert_eq!(part["period"], BATTERY_PERIOD);
        assert_eq!(part["points"][0][0], 10.0);
        assert_eq!(part["points"].as_array().unwrap().len(), 5);

        assert_eq!(battery(&json!({}), 0.0, 1.0), Value::Null);
        assert!(!has_battery(&json!({})) && has_battery(&json!({"battery": []})));
        // Of the match, not the wait for it.
        let at = |time: f64| json!({"monotonic_sec": time});
        let mut summary = summary;
        summary["enabled_periods"] =
            json!([{"start": at(100.0), "end": at(110.0), "autonomous": true}]);
        let happened = happenings(&summary, 50.0, 200.0);
        assert_eq!(happened["battery"]["points"][0][0], 100.0);
    }

    #[test]
    fn keeps_the_worst_of_too_many_events() {
        let messages: Vec<Value> = (0..2 * MAX_EVENTS)
            .map(|i| {
                json!({"time": {"monotonic_sec": i as f64}, "message": "x",
                            "level": if i + 1 == 2 * MAX_EVENTS { "FATAL" } else { "ERROR" }})
            })
            .collect();
        let happened = happenings(&json!({"log_messages": messages}), 0.0, 1e9);
        let events = happened["events"].as_array().unwrap();
        assert_eq!(events.len(), MAX_EVENTS);
        assert_eq!(events.last().unwrap()["kind"], "critical");
        assert_eq!(happened["counts"]["error"], 2 * MAX_EVENTS - 1);
    }
}
