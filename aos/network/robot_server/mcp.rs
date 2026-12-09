//! An MCP (Model Context Protocol) server at `/mcp`.  It gives an AI assistant tools for working
//! with the running robot, like listing its channels and reading their latest messages.  See ADR
//! 0007.
//!
//! rmcp, the official Rust library for MCP, implements the protocol.  This has the tools.  They get
//! their data by sending an [`ApiRequest`] to [`api::serve()`], the same as the handlers for
//! `/api`.

use std::sync::Arc;

use axum::{
    extract::Request,
    http::StatusCode,
    middleware::{self, Next},
    response::{IntoResponse, Response},
    Router,
};
use rmcp::{
    handler::server::wrapper::Parameters,
    model::{Implementation, ServerCapabilities, ServerConfig},
    schemars::{self, JsonSchema},
    serde::Deserialize,
    tool, tool_handler, tool_router,
    transport::streamable_http_server::{
        session::never::NeverSessionManager, StreamableHttpServerConfig, StreamableHttpService,
    },
    ServerHandler,
};
use serde_json::{json, Value};
use tokio::sync::{mpsc, oneshot};

use crate::api::{self, ApiRequest, ChannelInfo, LatestError};

/// What the assistant is told when it connects.
const INSTRUCTIONS: &str = "\
This is an AOS robot.  Its processes talk over channels: each has a name (like /drivetrain) \
and a flatbuffer type (like aos.timing.Report), and a name can have several \
types.  Messages carry two send times: monotonic (the robot's clock since boot, for timing and \
comparing messages) and realtime (wall time, for lining up with logs).  On a robot with several \
nodes (computers), each node has its own channels and clocks; this server is on one of them.

Start with list_channels, filtered by a word from what you're looking for, rather than guessing \
names.  get_latest reads a channel's newest message as JSON, with how old it is; an old message \
means whatever sends it may have stopped.  Large channels (images) and channels read by pinning \
can't be fetched.";

/// The arguments of list_channels.
#[derive(Deserialize, JsonSchema)]
#[serde(crate = "rmcp::serde")]
struct ListChannels {
    /// Only channels whose name or type contains this.
    #[serde(default)]
    filter: String,
}

/// The arguments of get_latest.
#[derive(Deserialize, JsonSchema)]
#[serde(crate = "rmcp::serde")]
struct GetLatest {
    /// The channel's name, like /drivetrain.
    channel: String,
    /// The channel's type, if its name has several.
    #[serde(rename = "type")]
    type_: Option<String>,
    /// Leave out vectors longer than this.  Default 100.
    max_vector_size: Option<usize>,
}

/// The tools.  Each returns text for the assistant to read, or an error that says what went wrong.
#[derive(Clone)]
struct RobotTools {
    requests: mpsc::UnboundedSender<ApiRequest>,
}

#[tool_router]
impl RobotTools {
    #[tool(
        title = "List channels",
        description = "Lists the robot's channels: name, type, the most messages a second it may \
            send (frequency), the largest message (max_size, bytes), and whether get_latest can \
            read it.  Filter by a word in the name or type, such as \"drivetrain\" or \"timing\"; \
            matching is case-insensitive.",
        annotations(read_only_hint = true)
    )]
    async fn list_channels(
        &self,
        Parameters(arguments): Parameters<ListChannels>,
    ) -> Result<String, String> {
        let filter = arguments.filter.to_lowercase();
        let channels = self.channels().await?;
        let matching: Vec<Value> = channels
            .iter()
            .filter(|channel| {
                channel.name.to_lowercase().contains(&filter)
                    || channel.type_.to_lowercase().contains(&filter)
            })
            .map(|channel| {
                json!({
                    "name": channel.name,
                    "type": channel.type_,
                    "frequency": channel.frequency,
                    "max_size": channel.max_size,
                    "fetchable": channel.fetchable,
                })
            })
            .collect();
        if matching.is_empty() {
            return Ok(format!(
                "No channel's name or type contains {filter:?}.  There are {} channels; try a \
                 shorter word.",
                channels.len()
            ));
        }
        Ok(Value::from(matching).to_string())
    }

    #[tool(
        title = "Read a channel's latest message",
        description = "Reads a channel's newest message as JSON, with when it was sent (monotonic \
            and realtime, in ns) and its age in seconds.  The type can be left out when only one \
            type has that name.  Vectors longer than max_vector_size are left out, so big arrays \
            don't flood the answer.",
        annotations(read_only_hint = true)
    )]
    async fn get_latest(
        &self,
        Parameters(arguments): Parameters<GetLatest>,
    ) -> Result<String, String> {
        let name = arguments.channel;
        let type_ = self.type_of(&name, arguments.type_).await?;
        let latest = self
            .ask(|reply| ApiRequest::Latest {
                name: name.clone(),
                type_: type_.clone(),
                max_vector_size: arguments
                    .max_vector_size
                    .unwrap_or(api::DEFAULT_MAX_VECTOR_SIZE),
                reply,
            })
            .await?;
        match latest {
            // The message is already JSON, so paste it in instead of parsing it and writing it
            // again.
            Ok(latest) => Ok(format!(
                "{{\"channel\":{},\"type\":{},\"monotonic_event_time_ns\":{},\
                 \"realtime_event_time_ns\":{},\"age_s\":{:.3},\"message\":{}}}",
                json!(name),
                json!(type_),
                latest.monotonic_event_time_ns,
                latest.realtime_event_time_ns,
                latest.age_ns as f64 / 1e9,
                latest.json
            )),
            Err(LatestError::NoChannel) => Err(format!(
                "There's no channel {name} {type_}.  list_channels finds them."
            )),
            Err(LatestError::NotFetchable(why)) => {
                Err(format!("{name} {type_} can't be read here: {why}"))
            }
            Err(LatestError::NoMessage) => Err(format!(
                "Nothing has been sent on {name} {type_} since this node started: whatever sends \
                 it may not be running."
            )),
            Err(LatestError::NotJson) => Err(format!(
                "{name} {type_}'s latest message doesn't match its schema"
            )),
        }
    }
}

/// What the tools have in common.
impl RobotTools {
    /// Sends a request to [`api::serve()`], and waits for the reply.  `request` makes the request,
    /// given where to send the reply.  Returns an error if the event loop isn't answering.
    async fn ask<T>(
        &self,
        request: impl FnOnce(oneshot::Sender<T>) -> ApiRequest,
    ) -> Result<T, String> {
        let (reply, answer) = oneshot::channel();
        self.requests.send(request(reply)).map_err(|_| GONE)?;
        answer.await.map_err(|_| GONE.into())
    }

    /// Returns all of the channels.
    async fn channels(&self) -> Result<Vec<ChannelInfo>, String> {
        self.ask(|reply| ApiRequest::Channels { reply }).await
    }

    /// Returns the type of the channel called `name`.  This is `type_` if the assistant gave one.
    async fn type_of(&self, name: &str, type_: Option<String>) -> Result<String, String> {
        match type_ {
            Some(type_) => Ok(type_),
            None => only_type(&self.channels().await?, name),
        }
    }
}

#[tool_handler]
impl ServerHandler for RobotTools {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(
                Implementation::new("robot_server", env!("CARGO_PKG_VERSION"))
                    .with_title("AOS robot"),
            )
            .with_instructions(INSTRUCTIONS)
    }
}

const GONE: &str = "The robot's event loop isn't answering";

/// Returns the type of the channel called `name`.  Returns an error if there isn't one, or if the
/// name has several types.
fn only_type(channels: &[ChannelInfo], name: &str) -> Result<String, String> {
    let types: Vec<&str> = channels
        .iter()
        .filter(|channel| channel.name == name)
        .map(|channel| channel.type_.as_str())
        .collect();
    match types.as_slice() {
        [type_] => Ok(type_.to_string()),
        [] => Err(format!(
            "There's no channel named {name}.  list_channels finds them."
        )),
        _ => Err(format!(
            "{name} has several types; say which: {}",
            types.join(", ")
        )),
    }
}

/// Refuses requests from other websites' pages.  See [`api::same_origin()`].
async fn same_origin_only(request: Request, next: Next) -> Response {
    if !api::same_origin(request.headers()) {
        return (
            StatusCode::FORBIDDEN,
            "MCP only takes requests from this robot's pages",
        )
            .into_response();
    }
    next.run(request).await
}

/// Returns the `/mcp` route.  The tools send their requests to `requests`, for [`api::serve()`] to
/// answer.
pub fn router(requests: mpsc::UnboundedSender<ApiRequest>) -> Router {
    let tools = RobotTools { requests };
    let config = StreamableHttpServerConfig::default()
        // Nothing here lasts between requests, so sessions aren't needed.  Then, a client doesn't
        // have to reconnect when robot_server restarts.
        .with_legacy_session_mode(false)
        // Reply with plain JSON instead of a stream, because the tools only send one reply.
        .with_json_response(true)
        // By default, rmcp only takes requests for localhost.  That blocks DNS rebinding.
        // robot_server already does that, for the robot's own name.  See api::same_origin().
        .disable_allowed_hosts();
    let service = StreamableHttpService::new(
        move || Ok(tools.clone()),
        Arc::new(NeverSessionManager::default()),
        config,
    );
    Router::new()
        .route_service("/mcp", service)
        .route_layer(middleware::from_fn(same_origin_only))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::Latest;
    use axum::body::Body;
    use axum::http::Request;
    use std::collections::HashMap;
    use tower::ServiceExt;

    fn headers(pairs: &[(&str, &str)]) -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(name, value)| (name.to_string(), value.to_string()))
            .collect()
    }

    const HOST: &str = "orin-0-1.local";

    /// Pretends to be a robot, and answers requests.  /constants has one type, and a latest
    /// message.  /status has two types.  /image can't be fetched.
    fn fake_robot() -> mpsc::UnboundedSender<ApiRequest> {
        let (requests, mut incoming) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            while let Some(request) = incoming.recv().await {
                match request {
                    ApiRequest::Channels { reply } => {
                        let channel = |name: &str, type_: &str, fetchable| ChannelInfo {
                            name: name.into(),
                            type_: type_.into(),
                            max_size: 4096,
                            frequency: 10,
                            fetchable,
                        };
                        let _ = reply.send(vec![
                            channel("/constants", "test.Constants", true),
                            channel("/status", "test.StatusA", true),
                            channel("/status", "test.StatusB", true),
                            channel("/image", "test.Image", false),
                        ]);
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
                                age_ns: 1_500_000_000,
                                json: format!("{{\"a\":1,\"max_vector_size\":{max_vector_size}}}"),
                            }),
                            ("/image", _) => Err(LatestError::NotFetchable("Too big".into())),
                            _ => Err(LatestError::NoChannel),
                        });
                    }
                    _ => {}
                }
            }
        });
        requests
    }

    async fn post_to(
        requests: mpsc::UnboundedSender<ApiRequest>,
        body: Value,
        extra: HashMap<String, String>,
    ) -> (StatusCode, String) {
        let mut request = Request::post("/mcp")
            .header("content-type", "application/json")
            .header("accept", "application/json, text/event-stream")
            .header("host", HOST);
        for (name, value) in extra {
            request = request.header(name, value);
        }
        let response = router(requests)
            .oneshot(request.body(Body::from(body.to_string())).unwrap())
            .await
            .unwrap();
        let status = response.status();
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();
        (status, String::from_utf8(body.to_vec()).unwrap())
    }

    async fn rpc(method: &str, params: Value) -> Value {
        let (status, body) = post_to(
            fake_robot(),
            json!({"jsonrpc": "2.0", "id": 7, "method": method, "params": params}),
            HashMap::new(),
        )
        .await;
        assert_eq!(status, StatusCode::OK, "{body}");
        let response: Value = serde_json::from_str(&body).unwrap();
        assert_eq!(response["jsonrpc"], "2.0");
        assert_eq!(response["id"], 7);
        response
    }

    /// Calls `tool`.  Returns its text, and whether it's an error.
    async fn call(tool: &str, arguments: Value) -> (String, bool) {
        let response = rpc("tools/call", json!({"name": tool, "arguments": arguments})).await;
        let result = &response["result"];
        assert_eq!(result["content"][0]["type"], "text", "{response}");
        (
            result["content"][0]["text"].as_str().unwrap().to_string(),
            result["isError"].as_bool().unwrap_or(false),
        )
    }

    #[tokio::test]
    async fn initializes() {
        let response = rpc(
            "initialize",
            json!({"protocolVersion": "2025-03-26", "capabilities": {},
                   "clientInfo": {"name": "test", "version": "1"}}),
        )
        .await;
        let result = &response["result"];
        assert_eq!(result["protocolVersion"], "2025-03-26");
        assert_eq!(result["capabilities"], json!({"tools": {}}));
        assert_eq!(result["serverInfo"]["name"], "robot_server");
        assert!(result["instructions"]
            .as_str()
            .unwrap()
            .contains("list_channels"));
    }

    #[tokio::test]
    async fn lists_its_tools() {
        let response = rpc("tools/list", json!({})).await;
        let names: Vec<&str> = response["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .map(|tool| tool["name"].as_str().unwrap())
            .collect();
        assert_eq!(names, ["get_latest", "list_channels"]);
        for tool in response["result"]["tools"].as_array().unwrap() {
            assert_eq!(tool["inputSchema"]["type"], "object", "{tool}");
            assert!(tool["description"].as_str().unwrap().len() > 20, "{tool}");
            assert_eq!(tool["annotations"]["readOnlyHint"], true, "{tool}");
            for (name, argument) in tool["inputSchema"]["properties"].as_object().unwrap() {
                assert!(argument["description"].is_string(), "{name} in {tool}");
            }
        }
    }

    #[tokio::test]
    async fn lists_channels() {
        let (text, is_error) = call("list_channels", json!({})).await;
        assert!(!is_error);
        let channels: Value = serde_json::from_str(&text).unwrap();
        assert_eq!(channels.as_array().unwrap().len(), 4);
        assert_eq!(
            channels[0],
            json!({"name": "/constants", "type": "test.Constants", "frequency": 10,
                   "max_size": 4096, "fetchable": true})
        );

        let (text, _) = call("list_channels", json!({"filter": "IMAGE"})).await;
        let channels: Value = serde_json::from_str(&text).unwrap();
        assert_eq!(channels.as_array().unwrap().len(), 1);
        assert_eq!(channels[0]["fetchable"], false);

        let (text, is_error) = call("list_channels", json!({"filter": "nope"})).await;
        assert!(!is_error);
        assert!(text.contains("There are 4 channels"), "{text}");
    }

    #[tokio::test]
    async fn gets_the_latest() {
        let (text, is_error) = call("get_latest", json!({"channel": "/constants"})).await;
        assert!(!is_error, "{text}");
        assert_eq!(
            serde_json::from_str::<Value>(&text).unwrap(),
            json!({"channel": "/constants", "type": "test.Constants",
                   "monotonic_event_time_ns": 12, "realtime_event_time_ns": 34, "age_s": 1.5,
                   "message": {"a": 1, "max_vector_size": api::DEFAULT_MAX_VECTOR_SIZE}})
        );
        let (text, _) = call(
            "get_latest",
            json!({"channel": "/constants", "type": "test.Constants", "max_vector_size": 3}),
        )
        .await;
        assert_eq!(
            serde_json::from_str::<Value>(&text).unwrap()["message"]["max_vector_size"],
            3
        );
    }

    #[tokio::test]
    async fn says_why_it_cant_get_the_latest() {
        for (arguments, wanted) in [
            (json!({}), "missing field `channel`"),
            (
                json!({"channel": "/nope"}),
                "There's no channel named /nope",
            ),
            (
                json!({"channel": "/status"}),
                "/status has several types; say which: test.StatusA, test.StatusB",
            ),
            (json!({"channel": "/image"}), "can't be read here: Too big"),
            (
                json!({"channel": "/constants", "max_vector_size": -1}),
                "invalid value: integer `-1`",
            ),
        ] {
            let (text, is_error) = call("get_latest", arguments.clone()).await;
            assert!(is_error, "{arguments}: {text}");
            assert!(text.contains(wanted), "{arguments}: {text}");
        }
    }

    #[tokio::test]
    async fn rejects_an_unknown_tool() {
        let response = rpc("tools/call", json!({"name": "nope"})).await;
        assert_eq!(response["error"]["code"], -32602, "{response}");
    }

    #[tokio::test]
    async fn accepts_notifications_without_answering() {
        let (status, body) = post_to(
            fake_robot(),
            json!({"jsonrpc": "2.0", "method": "notifications/initialized"}),
            HashMap::new(),
        )
        .await;
        assert_eq!(status, StatusCode::ACCEPTED);
        assert_eq!(body, "");
    }

    #[tokio::test]
    async fn only_takes_pages_from_the_robot() {
        let ping = json!({"jsonrpc": "2.0", "id": 1, "method": "ping"});
        for (origin, wanted) in [
            ("https://evil.example", StatusCode::FORBIDDEN),
            ("https://orin-0-1.local", StatusCode::OK),
        ] {
            let (status, _) =
                post_to(fake_robot(), ping.clone(), headers(&[("origin", origin)])).await;
            assert_eq!(status, wanted, "{origin}");
        }
    }

    #[tokio::test]
    async fn says_when_the_event_loop_is_gone() {
        let (requests, incoming) = mpsc::unbounded_channel();
        drop(incoming);
        let (status, body) = post_to(
            requests,
            json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                   "params": {"name": "list_channels", "arguments": {}}}),
            HashMap::new(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        let response: Value = serde_json::from_str(&body).unwrap();
        assert_eq!(response["result"]["isError"], true);
        assert_eq!(response["result"]["content"][0]["text"], GONE);
    }
}
