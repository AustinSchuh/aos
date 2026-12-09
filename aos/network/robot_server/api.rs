//! Serves the robot's channels as JSON, over HTTP.
//!
//! ```text
//! GET /api/channels
//!     [{"name": "/constants", "type": "robot.Constants", "max_size": 4096,
//!       "frequency": 1, "fetchable": true}, ...]
//! GET /api/latest?name=/constants&type=robot.Constants[&max_vector_size=100]
//!     {"name": "/constants", "type": "robot.Constants",
//!      "monotonic_event_time_ns": 123, "realtime_event_time_ns": 456, "age_ns": 789,
//!      "message": {...}}
//! POST /api/send?name=/settings&type=robot.Settings, with the message as JSON in the body
//!     {"sent": true}
//! ```
//!
//! A POST can only send on the channels listed in `--sendable-channels`, and only from the robot's
//! own pages (see [`same_origin()`]).  A program built on this server can add more channels.  It
//! can also act before and after each message is sent, with a [`SendHook`].
//!
//! axum's handlers have to be `Send`, but AOS's fetchers and senders aren't.  So a handler can't
//! use them directly.  Instead, it sends an [`ApiRequest`] to [`serve()`], which owns them, and
//! waits for the reply.
//!
//! Channels with large messages, like images, can't be fetched.  They would be too big as JSON.

use std::{
    cell::RefCell, collections::HashMap, ffi::CStr, future::Future, pin::Pin, rc::Rc,
    time::Duration,
};

use aos_configuration::{AsChannel, ChannelExt, ConfigurationExt, Node};
use aos_configuration_fbs::aos::{Channel, Configuration, ReadMethod};
use aos_events_event_loop_c::aos_configuration_node_name;
use aos_events_event_loop_runtime::{
    EventLoopRuntime, RawFetcher, RawSender, SendError as AosSendError, Timer,
};

use axum::{
    extract::Query,
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
    Router,
};

use futures::{stream::FuturesUnordered, StreamExt};

use serde_json::json;
use tokio::sync::{mpsc, oneshot};

/// The largest `max_size` a channel can have and still be fetched, in bytes.
pub const MAX_FETCHABLE_SIZE: u32 = 256 * 1024;

/// The default for `max_vector_size`.  Vectors with more elements than this are left out of the
/// JSON.
pub const DEFAULT_MAX_VECTOR_SIZE: usize = 100;

/// A channel, as listed by `/api/channels`.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelInfo {
    pub name: String,
    pub type_: String,
    pub max_size: u32,
    pub frequency: i32,
    /// Whether `/api/latest` can fetch it.  This is false if its messages are too big, if it's read
    /// by pinning, or if this node can't read it.  Pinning needs a reader slot, and a channel only
    /// has so many.
    pub fetchable: bool,
}

/// A channel's latest message.
#[derive(Clone, Debug, PartialEq)]
pub struct Latest {
    pub monotonic_event_time_ns: i64,
    pub realtime_event_time_ns: i64,
    /// How long ago it was sent, by the event loop's monotonic clock.
    pub age_ns: i64,
    /// The message, as JSON.
    pub json: String,
}

/// Why the latest message couldn't be returned.
#[derive(Clone, Debug, PartialEq)]
pub enum LatestError {
    /// The configuration has no such channel.
    NoChannel,
    /// The channel isn't fetchable (see [`ChannelInfo::fetchable`]).  This holds the reason.
    NotFetchable(String),
    /// Nothing has been sent on it yet.
    NoMessage,
    /// The message couldn't be converted to JSON.  Either it doesn't match the channel's schema, or
    /// the channel has no schema.
    NotJson,
}

/// Why a message wasn't sent.
#[derive(Clone, Debug, PartialEq)]
pub enum SendError {
    /// The configuration has no such channel.
    NoChannel,
    /// The channel isn't in [`ApiOptions::sendable`].
    NotSendable,
    /// The JSON couldn't be converted to the channel's type.
    NotAMessage,
    /// The message is bigger than the channel's `max_size`.  Both are in bytes.
    TooBig { size: usize, max_size: usize },
    /// The [`SendHook`] refused it.  This holds the reason.
    Refused(String),
    /// AOS failed to send it.
    Failed(AosSendError),
}

/// A channel's name and type, after the configuration's maps are applied.
pub type ChannelKey = (String, String);

/// A future which a message waits for before it is sent.  If it returns an error, the message isn't
/// sent.  The error is the reason.
pub type Ready<'a> = Pin<Box<dyn Future<Output = Result<(), String>> + 'a>>;

/// Lets a program built on this server act on the messages which the robot's pages send.  For
/// example, it can start another application, and hold the message until that application is ready.
///
/// The methods are called on the event loop's thread.  They are only called for the channels in
/// [`ApiOptions::sendable`].
///
/// `'a` is the event loop's lifetime.
pub trait SendHook<'a> {
    /// Called once, when the server starts.  The event loop is running by then.
    fn started(&self) {}
    /// Called before `json` is sent on `channel`.  Returns a future to wait for first, or None to
    /// send it right away.  Other messages can be sent during the wait.
    fn before_send(&self, _channel: &ChannelKey, _json: &str) -> Option<Ready<'a>> {
        None
    }
    /// Called after `json` was sent on `channel`.  This is also called if sending failed, but not
    /// if [`SendHook::before_send()`] refused the message.
    fn after_send(&self, _channel: &ChannelKey, _json: &str) {}
}

/// What the robot's pages can send.
#[derive(Default)]
pub struct ApiOptions<'a> {
    /// The channels which `POST /api/send` can send on.
    pub sendable: Vec<ChannelKey>,
    pub hook: Option<Rc<dyn SendHook<'a> + 'a>>,
}

/// A request from a handler to [`serve()`].  The answer comes back through `reply`.
#[derive(Debug)]
pub enum ApiRequest {
    Channels {
        reply: oneshot::Sender<Vec<ChannelInfo>>,
    },
    Latest {
        name: String,
        type_: String,
        max_vector_size: usize,
        reply: oneshot::Sender<Result<Latest, LatestError>>,
    },
    Send {
        name: String,
        type_: String,
        json: String,
        reply: oneshot::Sender<Result<(), SendError>>,
    },
}

fn json_response(status: StatusCode, body: String) -> Response {
    (status, [(header::CONTENT_TYPE, "application/json")], body).into_response()
}

fn error(status: StatusCode, message: &str) -> Response {
    json_response(status, json!({ "error": message }).to_string())
}

fn gone() -> Response {
    error(
        StatusCode::SERVICE_UNAVAILABLE,
        "The robot's event loop isn't answering",
    )
}

async fn channels(requests: mpsc::UnboundedSender<ApiRequest>) -> Response {
    let (reply, answer) = oneshot::channel();
    if requests.send(ApiRequest::Channels { reply }).is_err() {
        return gone();
    }
    let Ok(channels) = answer.await else {
        return gone();
    };
    let list: Vec<_> = channels
        .iter()
        .map(|channel| {
            json!({
                "name": channel.name,
                "type": channel.type_,
                "max_size": channel.max_size,
                "frequency": channel.frequency,
                "fetchable": channel.fetchable,
            })
        })
        .collect();
    json_response(StatusCode::OK, serde_json::Value::from(list).to_string())
}

async fn latest(
    requests: mpsc::UnboundedSender<ApiRequest>,
    query: HashMap<String, String>,
) -> Response {
    let (Some(name), Some(type_)) = (query.get("name"), query.get("type")) else {
        return error(
            StatusCode::BAD_REQUEST,
            "Say which channel: ?name=...&type=...",
        );
    };
    let max_vector_size = match query.get("max_vector_size") {
        None => DEFAULT_MAX_VECTOR_SIZE,
        Some(size) => match size.parse() {
            Ok(size) => size,
            Err(_) => return error(StatusCode::BAD_REQUEST, "max_vector_size isn't a number"),
        },
    };
    let (reply, answer) = oneshot::channel();
    let request = ApiRequest::Latest {
        name: name.clone(),
        type_: type_.clone(),
        max_vector_size,
        reply,
    };
    if requests.send(request).is_err() {
        return gone();
    }
    let Ok(result) = answer.await else {
        return gone();
    };
    match result {
        // The message is already JSON, so paste it in instead of parsing it and writing it again.
        Ok(latest) => json_response(
            StatusCode::OK,
            format!(
                "{{\"name\":{},\"type\":{},\"monotonic_event_time_ns\":{},\
                 \"realtime_event_time_ns\":{},\"age_ns\":{},\"message\":{}}}",
                json!(name),
                json!(type_),
                latest.monotonic_event_time_ns,
                latest.realtime_event_time_ns,
                latest.age_ns,
                latest.json
            ),
        ),
        Err(LatestError::NoChannel) => error(
            StatusCode::NOT_FOUND,
            &format!("There's no channel {name} {type_}"),
        ),
        Err(LatestError::NotFetchable(why)) => error(StatusCode::FORBIDDEN, &why),
        Err(LatestError::NoMessage) => error(
            StatusCode::NOT_FOUND,
            &format!("Nothing has been sent on {name} {type_} yet"),
        ),
        Err(LatestError::NotJson) => error(
            StatusCode::INTERNAL_SERVER_ERROR,
            &format!("{name} {type_}'s latest message doesn't match its schema"),
        ),
    }
}

/// Returns whether a request could have come from one of the robot's own pages.  This is true if
/// its Origin header names the same host as its Host header, or if there is no Origin.
///
/// A page on any other site can make a browser POST to the robot, with a form, or with `fetch()`
/// and `mode: "no-cors"`.  The browser doesn't send a preflight request for those, so nothing else
/// stops them.  Anything that changes the robot has to check this first.
///
/// Browsers send an Origin with every POST.  A request without one isn't from a page.  It's from
/// something like curl, or an MCP client.
///
/// Another site could try to get around this with DNS rebinding, which points the site's own name
/// at the robot's address.  Then the Origin and the Host match.  Over HTTPS the connection fails,
/// because the robot's certificate doesn't have that name.  Plain HTTP only accepts the loopback
/// names (see [`loopback_host_only()`]).
pub fn same_origin(headers: &HeaderMap) -> bool {
    let Some(origin) = headers.get(header::ORIGIN) else {
        return true;
    };
    let host = headers
        .get(header::HOST)
        .and_then(|host| host.to_str().ok())
        .unwrap_or("");
    let origin = origin.to_str().unwrap_or("");
    let origin_host = origin
        .strip_prefix("https://")
        .or_else(|| origin.strip_prefix("http://"))
        .unwrap_or("");
    !host.is_empty() && origin_host == host
}

/// Middleware which refuses requests unless their Host is one of this computer's loopback names.
/// robot_server uses it when it serves plain HTTP, which is in a replay.
///
/// This blocks DNS rebinding.  Another site can point its own name at 127.0.0.1.  Its pages would
/// then pass [`same_origin()`], and could read and control the replay.
pub async fn loopback_host_only(
    request: axum::extract::Request,
    next: axum::middleware::Next,
) -> Response {
    let host = request
        .headers()
        .get(header::HOST)
        .and_then(|host| host.to_str().ok())
        .unwrap_or("");
    // Remove the port.  The host looks like [::1]:8000, 127.0.0.1:8000 or localhost:8000.
    let name = match host.strip_prefix('[') {
        Some(rest) => rest.split(']').next().unwrap_or(""),
        None => host.split(':').next().unwrap_or(""),
    };
    if matches!(name, "localhost" | "127.0.0.1" | "::1") {
        next.run(request).await
    } else {
        error(
            StatusCode::FORBIDDEN,
            "Only http://127.0.0.1 or http://localhost reaches this",
        )
    }
}

async fn send(
    requests: mpsc::UnboundedSender<ApiRequest>,
    headers: HeaderMap,
    query: HashMap<String, String>,
    json: String,
) -> Response {
    if !same_origin(&headers) {
        return error(
            StatusCode::FORBIDDEN,
            "Only this robot's own pages may send on its channels",
        );
    }
    let (Some(name), Some(type_)) = (query.get("name"), query.get("type")) else {
        return error(
            StatusCode::BAD_REQUEST,
            "Say which channel: ?name=...&type=...",
        );
    };
    let (reply, answer) = oneshot::channel();
    let request = ApiRequest::Send {
        name: name.clone(),
        type_: type_.clone(),
        json,
        reply,
    };
    if requests.send(request).is_err() {
        return gone();
    }
    let Ok(result) = answer.await else {
        return gone();
    };
    match result {
        Ok(()) => json_response(StatusCode::OK, json!({ "sent": true }).to_string()),
        Err(SendError::NoChannel) => error(
            StatusCode::NOT_FOUND,
            &format!("There's no channel {name} {type_}"),
        ),
        Err(SendError::NotSendable) => error(
            StatusCode::FORBIDDEN,
            &format!("robot_server doesn't send on {name} {type_}"),
        ),
        Err(SendError::NotAMessage) => error(
            StatusCode::BAD_REQUEST,
            &format!("That isn't a {type_}, as JSON"),
        ),
        Err(SendError::Refused(why)) => error(StatusCode::GATEWAY_TIMEOUT, &why),
        Err(SendError::TooBig { size, max_size }) => error(
            StatusCode::PAYLOAD_TOO_LARGE,
            &format!("That's {size} bytes as a {type_}; {name} takes at most {max_size}"),
        ),
        Err(SendError::Failed(code)) => error(
            StatusCode::INTERNAL_SERVER_ERROR,
            &format!("Sending failed: AOS error {code}"),
        ),
    }
}

/// Returns the `/api` routes.  The handlers send their requests to `requests`, for [`serve()`] to
/// answer.
pub fn router(requests: mpsc::UnboundedSender<ApiRequest>) -> Router {
    let for_latest = requests.clone();
    let for_send = requests.clone();
    Router::new()
        .route("/api/channels", get(move || channels(requests.clone())))
        .route(
            "/api/latest",
            get(move |Query(query): Query<HashMap<String, String>>| {
                latest(for_latest.clone(), query)
            }),
        )
        .route(
            "/api/send",
            post(
                move |headers: HeaderMap,
                      Query(query): Query<HashMap<String, String>>,
                      body: String| {
                    send(for_send.clone(), headers, query, body)
                },
            ),
        )
}

/// Returns the event loop's monotonic time, in nanoseconds.
pub fn now_ns(aos: EventLoopRuntime) -> i64 {
    aos.monotonic_now().into()
}

/// Waits for `duration` on the event loop's monotonic clock.
pub async fn sleep(aos: EventLoopRuntime<'_>, timer: &mut Timer, duration: Duration) {
    timer.setup(aos.monotonic_now() + duration, None);
    timer.tick().await;
}

/// Returns `aos`'s node, looked up by name in `config`.  `config` can be a copy of the event loop's
/// configuration, so the event loop's own node pointer can't be used with it.
pub fn node_of(aos: EventLoopRuntime, config: Configuration<'static>) -> Option<&'static Node> {
    let node = aos.node()?;
    // SAFETY: Nodes always have names, and the event loop's node outlives this call.
    let name = unsafe { CStr::from_ptr(aos_configuration_node_name(node)) };
    config.get_node(name.to_str().ok()?).ok()
}

/// Returns the reason `channel` can't be fetched, or None if it can be.
fn not_fetchable(channel: &Channel, node: Option<&Node>) -> Option<String> {
    if !channel.as_channel().is_readable_on_node(node) {
        Some("This node can't read it".into())
    } else if channel.read_method() == ReadMethod::PIN {
        Some("It's read by pinning, which counts its readers, so it isn't fetched".into())
    } else if channel.max_size() as i64 > MAX_FETCHABLE_SIZE as i64 {
        Some(format!(
            "Its messages can be {} bytes, more than the {MAX_FETCHABLE_SIZE} fetched for the web",
            channel.max_size()
        ))
    } else {
        None
    }
}

fn key(channel: &Channel) -> ChannelKey {
    (
        channel.name().unwrap_or_default().to_string(),
        channel.type_().unwrap_or_default().to_string(),
    )
}

/// Returns the key for a channel which `get_channel()` found.  This is the same as [`key()`], for
/// the configuration crate's own channel type.
fn mapped_key(channel: &aos_configuration::Channel) -> ChannelKey {
    (
        channel.name().unwrap_or_default().to_string(),
        channel.type_().unwrap_or_default().to_string(),
    )
}

/// The fetchers and senders which answer the requests.
///
/// AOS only allows fetchers and senders to be created before the event loop runs.  So this creates
/// one for every channel up front, instead of when it's first needed.
pub struct Fetchers<'a> {
    config: Configuration<'static>,
    node: Option<&'static Node>,
    /// One for every channel which can be fetched.
    fetchers: HashMap<ChannelKey, RawFetcher>,
    /// One for every channel in [`ApiOptions::sendable`].
    senders: HashMap<ChannelKey, RawSender>,
    hook: Option<Rc<dyn SendHook<'a> + 'a>>,
    aos: EventLoopRuntime<'a>,
}

impl<'a> Fetchers<'a> {
    /// Creates the fetchers and senders on `aos`'s event loop, which must not be running yet.
    ///
    /// # Panics
    ///
    /// Panics if a channel in `options` isn't in the configuration.
    pub fn new(
        aos: EventLoopRuntime<'a>,
        config: Configuration<'static>,
        options: ApiOptions<'a>,
    ) -> Self {
        let node = node_of(aos, config);
        let fetchers = config
            .channels()
            .iter()
            .flatten()
            .filter(|channel| not_fetchable(channel, node).is_none())
            .map(|channel| (key(&channel), aos.make_raw_fetcher(channel.as_channel())))
            .collect();
        let senders = options
            .sendable
            .iter()
            .map(|(name, type_)| {
                let channel = config
                    .get_channel(name, type_, "robot_server", node)
                    .unwrap_or_else(|_| panic!("There's no channel {name} {type_} to send on"));
                (mapped_key(channel), aos.make_raw_sender(channel))
            })
            .collect();
        Self {
            config,
            node,
            fetchers,
            senders,
            hook: options.hook,
            aos,
        }
    }

    /// Looks up a channel, after applying the configuration's maps.  Returns None if there isn't
    /// one.
    fn mapped(
        &self,
        name: &str,
        type_: &str,
    ) -> Option<(&'static aos_configuration::Channel, ChannelKey)> {
        let channel = self
            .config
            .get_channel(name, type_, "robot_server", self.node)
            .ok()?;
        Some((channel, mapped_key(channel)))
    }

    /// Converts `json` to a flatbuffer, and sends it on channel `name` `type_`.
    fn send(&mut self, name: &str, type_: &str, json: &str) -> Result<(), SendError> {
        let (channel, wanted) = self.mapped(name, type_).ok_or(SendError::NoChannel)?;
        if !self.senders.contains_key(&wanted) {
            return Err(SendError::NotSendable);
        }
        let message = channel
            .json_to_message(json)
            .ok_or(SendError::NotAMessage)?;
        // AOS crashes the process if a message is too big for its channel, so check first.
        let max_size = self
            .config
            .channels()
            .iter()
            .flatten()
            .find(|entry| key(entry) == wanted)
            .map_or(0, |entry| entry.max_size().max(0) as usize);
        if message.len() > max_size {
            return Err(SendError::TooBig {
                size: message.len(),
                max_size,
            });
        }
        let sender = self.senders.get_mut(&wanted).expect("Checked above");
        // SAFETY: json_to_message() makes a message of the channel's type.
        unsafe { sender.send_message(&message) }.map_err(SendError::Failed)
    }

    fn channels(&self) -> Vec<ChannelInfo> {
        self.config
            .channels()
            .iter()
            .flatten()
            .map(|channel| {
                let (name, type_) = key(&channel);
                ChannelInfo {
                    name,
                    type_,
                    max_size: channel.max_size().max(0) as u32,
                    frequency: channel.frequency(),
                    fetchable: not_fetchable(&channel, self.node).is_none(),
                }
            })
            .collect()
    }

    /// Returns the latest message on channel `name` `type_`, after applying the configuration's
    /// maps.
    fn latest(
        &mut self,
        name: &str,
        type_: &str,
        max_vector_size: usize,
    ) -> Result<Latest, LatestError> {
        let channel = self
            .config
            .get_channel(name, type_, "robot_server", self.node)
            .map_err(|_| LatestError::NoChannel)?;
        let channel_key = (
            channel.name().unwrap_or_default().to_string(),
            channel.type_().unwrap_or_default().to_string(),
        );
        let Some(fetcher) = self.fetchers.get_mut(&channel_key) else {
            let entry = self
                .config
                .channels()
                .iter()
                .flatten()
                .find(|entry| key(entry) == channel_key)
                .ok_or(LatestError::NoChannel)?;
            return Err(LatestError::NotFetchable(
                not_fetchable(&entry, self.node).unwrap_or_default(),
            ));
        };
        fetcher.fetch();
        let message = fetcher.context();
        let data = message.data().ok_or(LatestError::NoMessage)?;
        Ok(Latest {
            monotonic_event_time_ns: message.monotonic_event_time().into(),
            realtime_event_time_ns: message.realtime_event_time().into(),
            age_ns: now_ns(self.aos) - i64::from(message.monotonic_event_time()),
            json: channel
                .message_to_json(data, max_vector_size)
                .ok_or(LatestError::NotJson)?,
        })
    }
}

/// Sends `json` on channel `name` `type_`, and calls `hook` before and after.  The result goes to
/// `reply`.
///
/// The hook isn't called if the channel isn't sendable.  If the hook wants the message to wait,
/// this returns a future which waits and then sends it.
fn send_with_hook<'a>(
    api: &Rc<RefCell<Fetchers<'a>>>,
    hook: &Option<Rc<dyn SendHook<'a> + 'a>>,
    name: String,
    type_: String,
    json: String,
    reply: oneshot::Sender<Result<(), SendError>>,
) -> Option<impl Future<Output = ()> + 'a> {
    let hooked = hook.clone().and_then(|hook| {
        let api = api.borrow();
        let (_, key) = api.mapped(&name, &type_)?;
        api.senders.contains_key(&key).then_some((hook, key))
    });
    let Some((hook, key)) = hooked else {
        let _ = reply.send(api.borrow_mut().send(&name, &type_, &json));
        return None;
    };
    let ready = hook.before_send(&key, &json);
    let api = api.clone();
    let send = move || {
        let result = api.borrow_mut().send(&name, &type_, &json);
        hook.after_send(&key, &json);
        result
    };
    match ready {
        None => {
            let _ = reply.send(send());
            None
        }
        Some(ready) => Some(async move {
            let result = match ready.await {
                Ok(()) => send(),
                Err(why) => Err(SendError::Refused(why)),
            };
            let _ = reply.send(result);
        }),
    }
}

/// Answers `requests` using `api`, until every sender of requests is gone.  This is part of the
/// event loop's task.
pub async fn serve(api: Fetchers<'_>, mut requests: mpsc::UnboundedReceiver<ApiRequest>) {
    let on_run = api.aos.on_run();
    let api = Rc::new(RefCell::new(api));
    (&on_run).await;
    let hook = api.borrow().hook.clone();
    if let Some(hook) = &hook {
        hook.started();
    }
    // The messages which the hook is holding.
    let mut held = FuturesUnordered::new();
    loop {
        let request = tokio::select! {
            // Without this, the order would be random, and a simulation wouldn't be repeatable.
            biased;
            Some(()) = held.next() => continue,
            Some(request) = requests.recv() => request,
            else => return,
        };
        match request {
            ApiRequest::Channels { reply } => {
                let _ = reply.send(api.borrow().channels());
            }
            ApiRequest::Latest {
                name,
                type_,
                max_vector_size,
                reply,
            } => {
                let _ = reply.send(api.borrow_mut().latest(&name, &type_, max_vector_size));
            }
            ApiRequest::Send {
                name,
                type_,
                json,
                reply,
            } => held.extend(send_with_hook(&api, &hook, name, type_, json, reply)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::body::Body;
    use axum::http::Request;
    use tower::ServiceExt;

    /// Pretends to be a robot, and answers requests.  It has a /constants channel with a latest
    /// message, an image channel which can't be fetched, and an empty channel.
    fn fake_robot() -> mpsc::UnboundedSender<ApiRequest> {
        let (requests, mut incoming) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            while let Some(request) = incoming.recv().await {
                match request {
                    ApiRequest::Channels { reply } => {
                        let _ = reply.send(vec![ChannelInfo {
                            name: "/constants".into(),
                            type_: "test.Constants".into(),
                            max_size: 4096,
                            frequency: 1,
                            fetchable: true,
                        }]);
                    }
                    ApiRequest::Latest {
                        name,
                        type_,
                        max_vector_size,
                        reply,
                    } => {
                        let _ = reply.send(match (name.as_str(), type_.as_str()) {
                            ("/constants", "test.Constants") => Ok(Latest {
                                monotonic_event_time_ns: 12,
                                realtime_event_time_ns: 34,
                                age_ns: 56,
                                json: format!(
                                    "{{\"a\": 1, \"max_vector_size\": {max_vector_size}}}"
                                ),
                            }),
                            ("/image", "test.Image") => {
                                Err(LatestError::NotFetchable("Too big".into()))
                            }
                            ("/empty", _) => Err(LatestError::NoMessage),
                            _ => Err(LatestError::NoChannel),
                        });
                    }
                    ApiRequest::Send {
                        name, json, reply, ..
                    } => {
                        let _ = reply.send(match name.as_str() {
                            "/settings" if json.len() > 100 => Err(SendError::TooBig {
                                size: json.len(),
                                max_size: 100,
                            }),
                            "/settings" if json.starts_with('{') => Ok(()),
                            "/settings" => Err(SendError::NotAMessage),
                            "/constants" => Err(SendError::NotSendable),
                            _ => Err(SendError::NoChannel),
                        });
                    }
                }
            }
        });
        requests
    }

    async fn get_json(uri: &str) -> (StatusCode, serde_json::Value) {
        let response = router(fake_robot())
            .oneshot(Request::get(uri).body(Body::empty()).unwrap())
            .await
            .unwrap();
        let status = response.status();
        assert_eq!(
            response.headers()[header::CONTENT_TYPE],
            "application/json",
            "{uri}"
        );
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        (status, serde_json::from_slice(&body).unwrap())
    }

    #[tokio::test]
    async fn lists_the_channels() {
        let (status, body) = get_json("/api/channels").await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(
            body,
            json!([{"name": "/constants", "type": "test.Constants", "max_size": 4096,
                    "frequency": 1, "fetchable": true}])
        );
    }

    #[tokio::test]
    async fn gives_a_channels_latest_message() {
        let (status, body) = get_json("/api/latest?name=%2Fconstants&type=test.Constants").await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(
            body,
            json!({"name": "/constants", "type": "test.Constants",
                   "monotonic_event_time_ns": 12, "realtime_event_time_ns": 34, "age_ns": 56,
                   "message": {"a": 1, "max_vector_size": DEFAULT_MAX_VECTOR_SIZE}})
        );
        let (_, body) =
            get_json("/api/latest?name=/constants&type=test.Constants&max_vector_size=5").await;
        assert_eq!(body["message"]["max_vector_size"], 5);
    }

    #[tokio::test]
    async fn says_why_there_is_nothing() {
        for (uri, status) in [
            ("/api/latest?name=/nope&type=x", StatusCode::NOT_FOUND),
            ("/api/latest?name=/empty&type=x", StatusCode::NOT_FOUND),
            (
                "/api/latest?name=/image&type=test.Image",
                StatusCode::FORBIDDEN,
            ),
            ("/api/latest?name=/constants", StatusCode::BAD_REQUEST),
            (
                "/api/latest?name=/constants&type=test.Constants&max_vector_size=lots",
                StatusCode::BAD_REQUEST,
            ),
        ] {
            let (got, body) = get_json(uri).await;
            assert_eq!(got, status, "{uri}: {body}");
            assert!(body["error"].is_string(), "{uri}: {body}");
        }
    }

    async fn post_json(
        uri: &str,
        headers: &[(&str, &str)],
        body: &str,
    ) -> (StatusCode, serde_json::Value) {
        let mut request = Request::post(uri);
        for (name, value) in headers {
            request = request.header(*name, *value);
        }
        let response = router(fake_robot())
            .oneshot(request.body(Body::from(body.to_string())).unwrap())
            .await
            .unwrap();
        let status = response.status();
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        (status, serde_json::from_slice(&body).unwrap())
    }

    #[tokio::test]
    async fn sends_where_it_may() {
        let (status, body) = post_json(
            "/api/send?name=/settings&type=robot.Settings",
            &[],
            r#"{"action": "UNDO"}"#,
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(body, json!({"sent": true}));
        for (uri, payload, status) in [
            (
                "/api/send?name=/settings&type=robot.Settings",
                "nope",
                StatusCode::BAD_REQUEST,
            ),
            (
                "/api/send?name=/settings&type=robot.Settings",
                &format!("{{\"pad\": \"{}\"}}", "x".repeat(200)),
                StatusCode::PAYLOAD_TOO_LARGE,
            ),
            (
                "/api/send?name=/constants&type=robot.Constants",
                "{}",
                StatusCode::FORBIDDEN,
            ),
            ("/api/send?name=/nope&type=x", "{}", StatusCode::NOT_FOUND),
            ("/api/send?name=/settings", "{}", StatusCode::BAD_REQUEST),
        ] {
            let (got, body) = post_json(uri, &[], payload).await;
            assert_eq!(got, status, "{uri}: {body}");
            assert!(body["error"].is_string(), "{uri}: {body}");
        }
    }

    /// A page on the robot can send.  A page on another site can't, even though its browser does
    /// send the POST.
    #[tokio::test]
    async fn sends_only_from_the_robots_own_pages() {
        const URI: &str = "/api/send?name=/settings&type=robot.Settings";
        let (status, _) = post_json(
            URI,
            &[("host", "orin-1.local"), ("origin", "https://orin-1.local")],
            "{}",
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        for origin in [
            "https://example.com",
            "http://orin-1.local.example.com",
            "null",
        ] {
            let (status, body) =
                post_json(URI, &[("host", "orin-1.local"), ("origin", origin)], "{}").await;
            assert_eq!(status, StatusCode::FORBIDDEN, "{origin}: {body}");
        }
    }

    /// On plain HTTP, only the loopback names reach robot_server.
    #[tokio::test]
    async fn plain_http_answers_only_loopback_names() {
        let app = Router::new()
            .route("/", get(|| async { "ok" }))
            .layer(axum::middleware::from_fn(loopback_host_only));
        for (host, status) in [
            ("127.0.0.1:8000", StatusCode::OK),
            ("localhost:8000", StatusCode::OK),
            ("[::1]:8000", StatusCode::OK),
            ("localhost", StatusCode::OK),
            ("evil.example.com:8000", StatusCode::FORBIDDEN),
            ("127.0.0.1.example.com:8000", StatusCode::FORBIDDEN),
            ("", StatusCode::FORBIDDEN),
        ] {
            let response = app
                .clone()
                .oneshot(
                    Request::get("/")
                        .header("host", host)
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(response.status(), status, "{host}");
        }
    }

    #[tokio::test]
    async fn says_when_the_event_loop_is_gone() {
        let (requests, incoming) = mpsc::unbounded_channel();
        drop(incoming);
        let response = router(requests)
            .oneshot(Request::get("/api/channels").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);
    }

    /// Logs each call.  A ping with a value of 111 has to wait 100 ms, and one with 222 is refused.
    struct TestHook<'a> {
        log: Rc<RefCell<Vec<String>>>,
        timer: Rc<tokio::sync::Mutex<Timer>>,
        aos: EventLoopRuntime<'a>,
    }

    impl<'a> SendHook<'a> for TestHook<'a> {
        fn started(&self) {
            self.log.borrow_mut().push("started".into());
        }
        fn before_send(&self, channel: &ChannelKey, json: &str) -> Option<Ready<'a>> {
            assert_eq!(channel.1, "aos.examples.Ping");
            self.log.borrow_mut().push(format!("before {json}"));
            if json.contains("111") {
                let (timer, aos) = (self.timer.clone(), self.aos);
                Some(Box::pin(async move {
                    sleep(aos, &mut *timer.lock().await, Duration::from_millis(100)).await;
                    Ok(())
                }))
            } else if json.contains("222") {
                Some(Box::pin(async { Err("Not today".to_string()) }))
            } else {
                None
            }
        }
        fn after_send(&self, _channel: &ChannelKey, json: &str) {
            self.log.borrow_mut().push(format!("after {json}"));
        }
    }

    /// The hook is called before and after each message.  A message which has to wait is sent after
    /// the wait, and doesn't hold up the others.  A refused message isn't sent.
    #[test]
    fn hook_acts_around_sends() {
        use aos_events_simulated_event_loop::SimulatedEventLoopFactory;
        use aos_events_tokio::Simulation;
        use aos_flatbuffers::Flatbuffer;

        aos_test_init::test_init();
        let config: &'static _ = Box::leak(Box::new(
            aos_configuration::read_config_from(&aos_testing_path::artifact_path(
                std::path::Path::new(
                    "aos/testing/ping_pong/multinode_pingpong_test_combined_config.json",
                ),
            ))
            .unwrap(),
        ));
        let mut factory = SimulatedEventLoopFactory::new(config);
        let ping = || ("/test".to_string(), "aos.examples.Ping".to_string());
        let log = Rc::new(RefCell::new(Vec::new()));

        let mut simulation = Simulation::new(&mut factory);
        let exit = simulation.make_exit_handle();
        let hook_log = log.clone();
        let _server = simulation.make_runtime("robot_server", "pi1", |aos| {
            let hook = TestHook {
                log: hook_log,
                timer: Rc::new(tokio::sync::Mutex::new(aos.add_timer())),
                aos,
            };
            let options = ApiOptions {
                sendable: vec![ping()],
                hook: Some(Rc::new(hook)),
            };
            let fetchers = Fetchers::new(aos, config.message(), options);
            let (requests, incoming) = mpsc::unbounded_channel();
            let test = async move {
                let send = |(name, type_): ChannelKey, json: &str| {
                    let (reply, answer) = oneshot::channel();
                    let json = json.to_string();
                    requests
                        .send(ApiRequest::Send {
                            name,
                            type_,
                            json,
                            reply,
                        })
                        .unwrap();
                    async { answer.await.unwrap() }
                };
                let latest = || {
                    let (reply, answer) = oneshot::channel();
                    let (name, type_) = ping();
                    requests
                        .send(ApiRequest::Latest {
                            name,
                            type_,
                            max_vector_size: 10,
                            reply,
                        })
                        .unwrap();
                    async { answer.await.unwrap().map(|latest| latest.json) }
                };

                let waits = send(ping(), r#"{"value": 111}"#);
                assert_eq!(latest().await, Err(LatestError::NoMessage));
                assert_eq!(send(ping(), r#"{"value": 333}"#).await, Ok(()));
                assert!(latest().await.unwrap().contains("333"));
                assert_eq!(waits.await, Ok(()));
                assert!(latest().await.unwrap().contains("111"));

                assert_eq!(
                    send(ping(), r#"{"value": 222}"#).await,
                    Err(SendError::Refused("Not today".into()))
                );
                assert!(latest().await.unwrap().contains("111"));

                // The hook isn't called for a channel which isn't sendable.
                let pong = ("/test".to_string(), "aos.examples.Pong".to_string());
                assert_eq!(send(pong, "{}").await, Err(SendError::NotSendable));
                exit.exit().await
            };
            aos.spawn(async move { futures::join!(test, serve(fetchers, incoming)).0 });
        });
        simulation.run();
        assert_eq!(
            *log.borrow(),
            [
                "started",
                r#"before {"value": 111}"#,
                r#"before {"value": 333}"#,
                r#"after {"value": 333}"#,
                r#"after {"value": 111}"#,
                r#"before {"value": 222}"#,
            ]
        );
    }
}
