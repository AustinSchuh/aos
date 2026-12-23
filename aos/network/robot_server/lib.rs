//! The robot's HTTPS server.  It serves the robot's web pages, and proxies websockets to other
//! servers on the robot.
//!
//! See `documentation/adr/0007-robot-web-server-tls-mcp-logs.md` for the design.  ADR 0008
//! describes how tokio runs on the AOS event loop's thread.

pub mod api;
pub mod condition;
pub mod log_comments;
pub mod log_report;
pub mod logs;
pub mod mcp;

use std::{
    ffi::CString,
    fs, io,
    net::SocketAddr,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, SystemTime},
};

use aos_events_event_loop_runtime::EventLoopRuntime;
use axum::{
    extract::ws::{self, WebSocket, WebSocketUpgrade},
    response::{Html, IntoResponse, Response},
    routing::get,
    Router,
};
use futures::{never::Never, SinkExt, StreamExt};
use hyper_util::{
    rt::{TokioIo, TokioTimer},
    service::TowerToHyperService,
};
use rustls::{
    server::{ClientHello, ResolvesServerCert},
    sign::CertifiedKey,
    ServerConfig,
};
use rustls_pki_types::{pem::PemObject, CertificateDer, PrivateKeyDer};
use tokio::{net::TcpListener, sync::mpsc};
use tokio_rustls::TlsAcceptor;
use tokio_tungstenite::tungstenite::{self, client::IntoClientRequest};
use tower_http::services::ServeDir;

/// The certificate chain file which `aos_make_tls_cert` writes.  It has the server's certificate,
/// and then the CA's.
pub const CHAIN_FILE: &str = "server-chain.crt";
/// The private key file which `aos_make_tls_cert` writes.
pub const KEY_FILE: &str = "server.key";

/// The websocket subprotocol which Foxglove uses.
const FOXGLOVE_SUBPROTOCOL: &str = "foxglove.websocket.v1";

/// The robot's certificate.  It is reloaded when its files change.
///
/// `aos_make_tls_cert` reissues the certificate at boot, and after the robot is renamed.  Without
/// reloading, the server would use a certificate for the old name until it was restarted.
///
/// Every TLS handshake checks the modification times of the files.  That is only two `stat()`
/// calls.
#[derive(Debug)]
pub struct ReloadingCert {
    chain_path: PathBuf,
    key_path: PathBuf,
    loaded: Mutex<Loaded>,
}

#[derive(Debug)]
struct Loaded {
    /// The modification times of the chain and key files.
    stamp: (SystemTime, SystemTime),
    key: Arc<CertifiedKey>,
}

fn modified(path: &Path) -> io::Result<SystemTime> {
    fs::metadata(path)?.modified()
}

fn invalid(error: impl std::fmt::Display) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, error.to_string())
}

impl ReloadingCert {
    /// Loads [`CHAIN_FILE`] and [`KEY_FILE`] from `tls_dir`.
    pub fn new(tls_dir: &Path) -> io::Result<Arc<Self>> {
        let chain_path = tls_dir.join(CHAIN_FILE);
        let key_path = tls_dir.join(KEY_FILE);
        let loaded = Self::load(&chain_path, &key_path)?;
        Ok(Arc::new(Self {
            chain_path,
            key_path,
            loaded: Mutex::new(loaded),
        }))
    }

    fn load(chain_path: &Path, key_path: &Path) -> io::Result<Loaded> {
        // Get the times before reading the files.  If a file is replaced while it's being read, its
        // time won't match, and it will be reloaded at the next handshake.
        let stamp = (modified(chain_path)?, modified(key_path)?);
        let chain = CertificateDer::pem_file_iter(chain_path)
            .map_err(invalid)?
            .collect::<Result<Vec<_>, _>>()
            .map_err(invalid)?;
        if chain.is_empty() {
            return Err(invalid(format!(
                "{} has no certificates",
                chain_path.display()
            )));
        }
        let key = PrivateKeyDer::from_pem_file(key_path).map_err(invalid)?;
        let signing_key = rustls::crypto::ring::sign::any_supported_type(&key).map_err(invalid)?;
        Ok(Loaded {
            stamp,
            key: Arc::new(CertifiedKey::new(chain, signing_key)),
        })
    }

    /// Returns the current certificate, after reloading it if its files changed.  If reloading
    /// fails, for example because a file is only partly written, this returns the previous
    /// certificate.
    fn current(&self) -> Arc<CertifiedKey> {
        let mut loaded = self.loaded.lock().unwrap();
        let stamp = (modified(&self.chain_path), modified(&self.key_path));
        if let (Ok(chain), Ok(key)) = stamp {
            if (chain, key) != loaded.stamp {
                match Self::load(&self.chain_path, &self.key_path) {
                    Ok(reloaded) => {
                        log::info!(
                            "Reloaded the TLS certificate from {}",
                            self.chain_path.display()
                        );
                        *loaded = reloaded;
                    }
                    Err(error) => log::warn!(
                        "Failed to reload the TLS certificate, keeping the old one: {error}"
                    ),
                }
            }
        }
        loaded.key.clone()
    }
}

impl ResolvesServerCert for ReloadingCert {
    fn resolve(&self, _client_hello: ClientHello<'_>) -> Option<Arc<CertifiedKey>> {
        Some(self.current())
    }
}

/// Returns a rustls server configuration which uses the certificate in `tls_dir`.
pub fn tls_config(tls_dir: &Path) -> io::Result<Arc<ServerConfig>> {
    let mut config =
        ServerConfig::builder_with_provider(Arc::new(rustls::crypto::ring::default_provider()))
            .with_safe_default_protocol_versions()
            .map_err(invalid)?
            .with_no_client_auth()
            .with_cert_resolver(ReloadingCert::new(tls_dir)?);
    config.alpn_protocols = vec![b"http/1.1".to_vec()];
    Ok(Arc::new(config))
}

/// robot_server's flags: its command line, and what a simulation starts it with.
#[derive(clap::Parser, Debug)]
#[command(name = "robot_server")]
pub struct Flags {
    /// The AOS configuration.
    #[arg(long, default_value = "aos_config.json")]
    pub config: PathBuf,
    /// Port for HTTPS: the pages and the websocket proxies.
    #[arg(long, default_value_t = 443)]
    pub https_port: u16,
    /// Port for plain HTTP: the page that checks whether this computer trusts the robot.
    #[arg(long, default_value_t = 80)]
    pub http_port: u16,
    /// The user to run as once listening.  Starter starts robot_server as root so it can listen
    /// on ports below 1024; it refuses to carry on as root without this.
    #[arg(long, default_value = "")]
    pub user: String,
    /// Where the pages are, as web_proxy's --data_dir.
    #[arg(long, default_value = "www")]
    pub data_dir: PathBuf,
    /// Where aos_make_tls_cert keeps the certificate.
    #[arg(long, default_value = "/etc/aos/tls")]
    pub tls_dir: PathBuf,
    /// web_proxy's port; /ws is proxied to its websocket.
    #[arg(long, default_value_t = 1180)]
    pub web_proxy_port: u16,
    /// The Foxglove server's port; /foxglove is proxied to it.
    #[arg(long, default_value_t = 8765)]
    pub foxglove_port: u16,
    /// Another websocket to proxy, as `PATH=URL`: `--proxy=/video/ws=ws://127.0.0.1:1190`
    /// proxies `wss://<robot>/video/ws` to that.  Repeat for each.
    #[arg(long = "proxy", value_parser = parse_proxy)]
    pub proxies: Vec<Proxy>,
    /// Channels POST /api/send may send on, as name:type.
    #[arg(long, value_delimiter = ',')]
    pub sendable_channels: Vec<String>,
    /// Where the logger writes its fbs_log-* folders, for `/logs`.  Without it, no `/logs`.
    #[arg(long)]
    pub logs_dir: Option<PathBuf>,
    /// Where `/logs` keeps its MCAPs and summaries.  `logs_server/` in --logs-dir by default.
    #[arg(long)]
    pub logs_output_dir: Option<PathBuf>,
    /// `frc/logs:log_manager`, which reads inside logs.  Relative to robot_server's own folder.
    #[arg(long, default_value = "log_manager")]
    pub log_manager: PathBuf,
    /// The robot's channel presets, for converting logs to MCAP.  The generic ones without it.
    #[arg(long)]
    pub logs_presets: Option<PathBuf>,
    /// The most bytes a second one download of a log or MCAP may take, so downloads can't starve the
    /// logger.  0 for no limit.
    #[arg(long, default_value_t = 20_000_000)]
    pub logs_max_download_rate: u64,
    /// Only convert logs with at least this many bytes free.  Above the 50 GiB image_logger
    /// needs to log, so converting can't stop it.  0 for no limit.
    #[arg(long, default_value_t = 55 << 30)]
    pub logs_min_free_bytes: u64,
    /// The application that writes the logs, which `/logs/ready` checks is running.
    #[arg(long, default_value = "image_logger")]
    pub logs_logger: String,
    /// The logger doesn't log with this many bytes free, or fewer.  image_logger's 50 GiB.
    #[arg(long, default_value_t = 50 << 30)]
    pub logs_logger_min_free_bytes: u64,
}

impl Flags {
    /// Returns the options for `/api`, or an error if `--sendable-channels` can't be parsed.
    pub fn api_options<'a>(&self) -> Result<api::ApiOptions<'a>, String> {
        Ok(api::ApiOptions {
            sendable: self
                .sendable_channels
                .iter()
                .map(|text| parse_channel(text, "sendable_channels"))
                .collect::<Result<_, _>>()?,
            hook: None,
        })
    }

    /// What `/logs` serves, if anything.  Its JoystickState comes from `/api`, in `start`.
    pub fn logs_options(&self) -> Option<logs::LogsOptions> {
        let logs_dir = self.logs_dir.clone()?;
        let log_manager = if self.log_manager.is_relative() {
            std::env::current_exe()
                .ok()
                .and_then(|exe| exe.parent().map(|dir| dir.join(&self.log_manager)))
                .unwrap_or_else(|| self.log_manager.clone())
        } else {
            self.log_manager.clone()
        };
        let mut options =
            logs::LogsOptions::new(logs_dir, log_manager, logs::Mode::Robot { api: None });
        if let Some(output_dir) = &self.logs_output_dir {
            options.output_dir = output_dir.clone();
        }
        options.presets = self.logs_presets.clone();
        options.max_download_rate = self.logs_max_download_rate;
        options.min_free_bytes = self.logs_min_free_bytes;
        options.logger = self.logs_logger.clone();
        options.logger_min_free_bytes = self.logs_logger_min_free_bytes;
        Some(options)
    }

    /// Returns the options for [`router()`].
    fn options(&self) -> Options {
        Options {
            data_dir: self.data_dir.clone(),
            web_proxy_ws: format!("ws://127.0.0.1:{}/ws", self.web_proxy_port),
            foxglove_ws: format!("ws://127.0.0.1:{}", self.foxglove_port),
            proxies: self.proxies.clone(),
            logs: self.logs_options(),
        }
    }
}

/// Parses a channel written as `name:type`.  Returns its name and type.  `flag` is the name of the
/// flag it came from, for the error message.
pub fn parse_channel(text: &str, flag: &str) -> Result<(String, String), String> {
    match text.rsplit_once(':') {
        Some((name, type_)) if !name.is_empty() && !type_.is_empty() => {
            Ok((name.to_string(), type_.to_string()))
        }
        _ => Err(format!("--{flag} {text} isn't name:type")),
    }
}

/// A websocket which robot_server proxies.
#[derive(Clone, Debug, PartialEq)]
pub struct Proxy {
    /// The path on robot_server, such as `/video/ws`.
    pub path: String,
    /// The URL of the websocket to connect it to, such as `ws://127.0.0.1:1190`.
    pub upstream: String,
}

/// Parses the value of `--proxy`, which is `PATH=URL`.
pub fn parse_proxy(arg: &str) -> Result<Proxy, String> {
    let (path, upstream) = arg
        .split_once('=')
        .ok_or_else(|| format!("{arg:?} isn't PATH=URL"))?;
    if !path.starts_with('/') {
        return Err(format!("{path:?} doesn't start with /"));
    }
    if !upstream.starts_with("ws://") && !upstream.starts_with("wss://") {
        return Err(format!("{upstream:?} isn't a ws:// or wss:// URL"));
    }
    Ok(Proxy {
        path: path.to_string(),
        upstream: upstream.to_string(),
    })
}

/// Where [`router()`] gets what it serves.
#[derive(Clone, Debug)]
pub struct Options {
    /// The directory with the web pages.  This is the same one as `web_proxy`'s `--data_dir`.
    pub data_dir: PathBuf,
    /// The URL of `web_proxy`'s websocket, such as `ws://127.0.0.1:1180/ws`.  It only carries
    /// WebRTC signaling.
    pub web_proxy_ws: String,
    /// The URL of the Foxglove server's websocket, such as `ws://127.0.0.1:8765`.
    pub foxglove_ws: String,
    /// Other websockets to proxy, from `--proxy`.
    pub proxies: Vec<Proxy>,
    /// The robot's logs, for `/logs`.  None if there aren't any.
    pub logs: Option<logs::LogsOptions>,
}

/// Returns the routes for everything except the certificate page.  This includes the web pages, the
/// websocket proxies, and `/api`.  The requests for messages are sent to `api`, for
/// [`api::serve()`] to answer.  Nothing runs the conversions for `/logs`; see
/// [`router_with_logs()`].
pub fn router(options: Options, api: mpsc::UnboundedSender<api::ApiRequest>) -> Router {
    router_with_logs(options, api).0
}

/// [`router`], with `/logs` when `options` has logs.  Run [`logs::run_jobs`] on what it returns
/// for conversions to happen.
pub fn router_with_logs(
    options: Options,
    api: mpsc::UnboundedSender<api::ApiRequest>,
) -> (Router, Option<Arc<logs::Logs>>) {
    let logs = options.logs.clone().map(|mut logs_options| {
        // Conversions only run while the robot is disabled, which /api's JoystickState says.
        logs_options.mode = logs::Mode::Robot {
            api: Some(api.clone()),
        };
        logs::Logs::new(logs_options)
    });
    let mut router = Router::new();
    if let Some(logs) = &logs {
        router = router.merge(logs::router(logs.clone()));
    }
    (router.merge(base_router(options, api)), logs)
}

fn base_router(options: Options, api: mpsc::UnboundedSender<api::ApiRequest>) -> Router {
    let web_proxy_ws = options.web_proxy_ws.clone();
    let foxglove_ws = options.foxglove_ws.clone();
    let mut router = Router::new()
        .route("/healthz", get(|| async { "ok" }))
        .merge(api::router(api.clone()))
        .merge(mcp::router(api))
        .route(
            "/ws",
            get(move |upgrade: WebSocketUpgrade| {
                let upstream = web_proxy_ws.clone();
                async move { proxy_websocket(upgrade, upstream, None) }
            }),
        )
        .route(
            "/foxglove",
            get(move |upgrade: WebSocketUpgrade| {
                let upstream = foxglove_ws.clone();
                async move { proxy_websocket(upgrade, upstream, Some(FOXGLOVE_SUBPROTOCOL)) }
            }),
        );
    for proxy in options.proxies {
        let upstream = proxy.upstream;
        router = router.route(
            &proxy.path,
            get(move |upgrade: WebSocketUpgrade| {
                let upstream = upstream.clone();
                async move { proxy_websocket(upgrade, upstream, None) }
            }),
        );
    }
    router
        .fallback_service(ServeDir::new(options.data_dir))
        // The pages change with every deploy.  Without this header, a browser can guess from a
        // page's age that its copy is still good.  With it, the browser keeps its copy, but has to
        // ask the robot before using it.  It gets a 304 if the page hasn't changed.
        .layer(axum::middleware::map_response(no_cache))
        .layer(axum::middleware::from_fn(unchanged_only_if_same))
}

/// Middleware which answers If-Modified-Since with a 304 only if the file's modification time is
/// exactly the one which the browser sent.
///
/// ServeDir also answers 304 for a file which is older than the browser's copy.  That breaks on a
/// robot whose clock isn't set.  Pages deployed then have times in 1970.  If the browser kept a
/// page from a deploy when the clock was set, it would keep showing that old page forever.
async fn unchanged_only_if_same(
    mut request: axum::extract::Request,
    next: axum::middleware::Next,
) -> Response {
    // Hide the header from ServeDir, so that it always returns the file.
    let since = request
        .headers_mut()
        .remove(axum::http::header::IF_MODIFIED_SINCE);
    let response = next.run(request).await;
    let same = response.status() == axum::http::StatusCode::OK
        && since.is_some()
        && response.headers().get(axum::http::header::LAST_MODIFIED) == since.as_ref();
    if !same {
        return response;
    }
    let mut unchanged = axum::http::StatusCode::NOT_MODIFIED.into_response();
    for name in [
        axum::http::header::LAST_MODIFIED,
        axum::http::header::CACHE_CONTROL,
    ] {
        if let Some(value) = response.headers().get(&name) {
            unchanged.headers_mut().insert(name, value.clone());
        }
    }
    unchanged
}

/// Middleware which tells browsers to check with the robot before using their copy of a page.
async fn no_cache(mut response: Response) -> Response {
    response.headers_mut().insert(
        axum::http::header::CACHE_CONTROL,
        axum::http::HeaderValue::from_static("no-cache"),
    );
    response
}

/// Accepts the browser's websocket, and connects it to the websocket at `upstream`.  `subprotocol`
/// is negotiated with both sides.
fn proxy_websocket(
    upgrade: WebSocketUpgrade,
    upstream: String,
    subprotocol: Option<&'static str>,
) -> Response {
    let upgrade = match subprotocol {
        Some(subprotocol) => upgrade.protocols([subprotocol]),
        None => upgrade,
    };
    upgrade.on_upgrade(move |browser| async move {
        if let Err(error) = pump(browser, &upstream, subprotocol).await {
            log::warn!("Websocket proxy to {upstream} ended: {error}");
        }
    })
}

/// Connects to `upstream`, and copies messages in both directions between it and `browser`.
/// Returns when either side closes.
async fn pump(
    browser: WebSocket,
    upstream: &str,
    subprotocol: Option<&'static str>,
) -> anyhow::Result<()> {
    let mut request = upstream.into_client_request()?;
    if let Some(subprotocol) = subprotocol {
        request
            .headers_mut()
            .insert("Sec-WebSocket-Protocol", subprotocol.parse()?);
    }
    let (upstream, _) = tokio_tungstenite::connect_async(request).await?;
    let (mut upstream_tx, mut upstream_rx) = upstream.split();
    let (mut browser_tx, mut browser_rx) = browser.split();

    let to_upstream = async {
        while let Some(message) = browser_rx.next().await {
            let message = match message? {
                ws::Message::Text(text) => tungstenite::Message::text(text.as_str()),
                ws::Message::Binary(data) => tungstenite::Message::binary(data),
                ws::Message::Close(_) => break,
                // The websocket libraries answer pings, so they aren't forwarded.
                ws::Message::Ping(_) | ws::Message::Pong(_) => continue,
            };
            upstream_tx.send(message).await?;
        }
        let _ = upstream_tx.close().await;
        anyhow::Ok(())
    };
    let to_browser = async {
        while let Some(message) = upstream_rx.next().await {
            let message = match message? {
                tungstenite::Message::Text(text) => ws::Message::text(text.as_str()),
                tungstenite::Message::Binary(data) => ws::Message::binary(data),
                tungstenite::Message::Close(_) => break,
                tungstenite::Message::Ping(_)
                | tungstenite::Message::Pong(_)
                | tungstenite::Message::Frame(_) => continue,
            };
            browser_tx.send(message).await?;
        }
        let _ = browser_tx.close().await;
        anyhow::Ok(())
    };
    // Stop both directions when either one ends.
    tokio::select! {
        result = to_upstream => result,
        result = to_browser => result,
    }
}

/// Returns the routes for plain HTTP.  Every path serves a page that checks whether this computer
/// trusts the robot's certificate.
///
/// If it does, the page goes to the same path over HTTPS, on `https_port`.  If it doesn't, the page
/// explains how to trust the certificate, and keeps checking.
///
/// A page served over HTTPS couldn't do this, because the browser wouldn't load it.  A browser also
/// can't tell an untrusted certificate from a server it can't reach.  But if this page loaded over
/// HTTP, then the robot is reachable.  So if the page can't connect over HTTPS, the certificate
/// must be the problem.
pub fn trust_router(https_port: u16) -> Router {
    let page = trust_page(https_port);
    Router::new().fallback(get(move || {
        let page = page.clone();
        async move { Html(page).into_response() }
    }))
}

/// Returns the HTML for [`trust_router()`].
fn trust_page(https_port: u16) -> String {
    // The port to put in the HTTPS URLs.  The default port is left out.
    let port = if https_port == 443 {
        String::new()
    } else {
        format!(":{https_port}")
    };
    format!(
        r##"<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot pages</title>
<style>
  body {{ font-family: system-ui, sans-serif; max-width: 40rem; margin: 2rem auto; padding: 0 1rem; line-height: 1.5; }}
  code {{ background: #eee; padding: 0.1rem 0.3rem; border-radius: 3px; }}
  .hidden {{ display: none; }}
</style>
</head>
<body>
<h1>Robot pages</h1>
<p id="checking">Checking whether this computer trusts the robot's certificate&hellip;</p>
<p id="trusted" class="hidden">This computer trusts the robot. Going to
  <a id="secure" href="#">the secure page</a>&hellip;</p>
<div id="untrusted" class="hidden">
  <p>This computer doesn't trust the robot's certificate yet, so browsers and Foxglove can't
  connect to it securely. To trust it, once per computer:</p>
  <ol>
    <li>Get <code>trust_orin.py</code> from meta-tvs and run it:
      <p><code id="command">python3 trust_orin.py</code></p>
      It shows the robot's certificate authority and what it can vouch for: only your team's
      robots, nothing else. Check the fingerprint it prints, then say yes.</li>
    <li>Restart the browser completely (every window). Chrome remembers a certificate it has
      already rejected until it restarts.</li>
    <li>Come back to <a id="again" href="#">this page</a>. It goes on to the secure page by
      itself once the robot is trusted.</li>
  </ol>
  <p>On a Mac, it asks for your password. On Windows, it asks you to confirm. On Linux, it
  needs <code>certutil</code> (<code>sudo apt install libnss3-tools</code>). Firefox on a Mac
  or Windows also needs <code>security.enterprise_roots.enabled</code> set in
  <code>about:config</code>. Foxglove's desktop app trusts it after a restart too.</p>
</div>
<script>
  // The certificate names orin-TEAM-N.local, not the bare name, so always go there.
  const host = /^orin-[0-9]+-[0-9]$/.test(location.hostname)
      ? `${{location.hostname}}.local` : location.hostname;
  const https = `https://${{host}}{port}`;
  const target = https + location.pathname + location.search + location.hash;
  document.getElementById('secure').href = target;
  document.getElementById('again').href = `http://${{host}}${{location.pathname}}`;
  document.getElementById('command').textContent =
      `python3 trust_orin.py ${{host.replace(/\.local$/, '')}}`;
  const show = (id) => {{
    for (const other of ['checking', 'trusted', 'untrusted']) {{
      document.getElementById(other).classList.toggle('hidden', other !== id);
    }}
  }};
  // An opaque response is enough: it only resolves if the TLS handshake succeeded.  A probe
  // that hangs counts as untrusted.
  const probe = () => fetch(`${{https}}/healthz`, {{
    mode: 'no-cors', cache: 'no-store', signal: AbortSignal.timeout(5000)}});
  const check = () => probe().then(() => {{
    show('trusted');
    // replace, so Back doesn't return here and bounce straight forward again.
    location.replace(target);
  }}, () => {{
    show('untrusted');
    setTimeout(check, 3000);
  }});
  check();
</script>
</body>
</html>
"##
    )
}

/// Permanently switches the process from root to `user`.  This sets the supplementary groups, and
/// the real, effective and saved group and user IDs.
///
/// Starter runs robot_server as root so that it can listen on ports 443 and 80.  `irq_affinity` is
/// run as root too, and keeps a way to become root again.  Nothing here needs root after the
/// listeners are open, so this doesn't.
///
/// Call this before starting any threads.  Also call it before creating the event loop, so that the
/// shared memory belongs to `user`.
///
/// Returns an error if there is no such user, or if any step fails.
pub fn drop_privileges(user: &str) -> io::Result<()> {
    let name = CString::new(user).map_err(|_| invalid(format!("Bad user name {user:?}")))?;
    let last_error = |what: String| {
        let error = io::Error::last_os_error();
        io::Error::new(error.kind(), format!("{what}: {error}"))
    };

    // SAFETY: getpwnam_r only writes into `entry` and `buffer`, which both outlive the call.
    // `entry` has pointers into `buffer`, and they aren't used after this block.
    let (uid, gid) = unsafe {
        let mut entry: libc::passwd = std::mem::zeroed();
        let mut buffer = vec![0 as libc::c_char; 16 * 1024];
        let mut found: *mut libc::passwd = std::ptr::null_mut();
        let result = libc::getpwnam_r(
            name.as_ptr(),
            &mut entry,
            buffer.as_mut_ptr(),
            buffer.len(),
            &mut found,
        );
        if result != 0 {
            let error = io::Error::from_raw_os_error(result);
            return Err(io::Error::new(
                error.kind(),
                format!("Failed to look up user {user}: {error}"),
            ));
        }
        if found.is_null() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("There is no user {user}"),
            ));
        }
        (entry.pw_uid, entry.pw_gid)
    };

    // Set the groups first, because only root can.
    unsafe {
        // OSX takes the group as an int here.
        if libc::initgroups(name.as_ptr(), gid as _) != 0 {
            return Err(last_error(format!("Failed to set {user}'s groups")));
        }
        if set_all_gids(gid) != 0 {
            return Err(last_error(format!(
                "Failed to change the group ID to {gid}"
            )));
        }
        if set_all_uids(uid) != 0 {
            return Err(last_error(format!("Failed to change the user ID to {uid}")));
        }
        // Make sure that there is no way back.
        if uid != 0 && libc::setuid(0) == 0 {
            return Err(io::Error::other(format!(
                "Still able to become root after changing to {user}"
            )));
        }
    }
    Ok(())
}

/// Sets the real, effective, and saved group IDs to `gid`.
#[cfg(target_os = "linux")]
unsafe fn set_all_gids(gid: libc::gid_t) -> libc::c_int {
    unsafe { libc::setresgid(gid, gid, gid) }
}

/// Sets the real, effective, and saved group IDs to `gid`.  OSX has no
/// setresgid, but setgid sets all three when run as root.
#[cfg(not(target_os = "linux"))]
unsafe fn set_all_gids(gid: libc::gid_t) -> libc::c_int {
    unsafe { libc::setgid(gid) }
}

/// Sets the real, effective, and saved user IDs to `uid`.
#[cfg(target_os = "linux")]
unsafe fn set_all_uids(uid: libc::uid_t) -> libc::c_int {
    unsafe { libc::setresuid(uid, uid, uid) }
}

/// Sets the real, effective, and saved user IDs to `uid`.  OSX has no
/// setresuid, but setuid sets all three when run as root.
#[cfg(not(target_os = "linux"))]
unsafe fn set_all_uids(uid: libc::uid_t) -> libc::c_int {
    unsafe { libc::setuid(uid) }
}

/// How long a client has to finish its TLS handshake, and to send the headers of a request.  After
/// that, its connection is dropped.  Otherwise, a client that did neither would hold a file
/// descriptor forever.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(30);

/// How long to wait after failing to accept a connection.  When the process is out of file
/// descriptors, the listener stays readable.  Retrying immediately would then spin the event loop's
/// thread.
const ACCEPT_ERROR_BACKOFF: Duration = Duration::from_millis(100);

/// Serves `router` over TLS on `listener`, until the future is dropped.
pub async fn serve_https(listener: TcpListener, tls: Arc<ServerConfig>, router: Router) {
    let acceptor = TlsAcceptor::from(tls);
    loop {
        let (tcp, peer) = match listener.accept().await {
            Ok(accepted) => accepted,
            Err(error) => {
                log::warn!("Failed to accept an HTTPS connection: {error}");
                tokio::time::sleep(ACCEPT_ERROR_BACKOFF).await;
                continue;
            }
        };
        let acceptor = acceptor.clone();
        let router = router.clone();
        tokio::spawn(async move {
            let stream = match tokio::time::timeout(CLIENT_TIMEOUT, acceptor.accept(tcp)).await {
                Ok(Ok(stream)) => stream,
                Ok(Err(error)) => {
                    // This is routine.  It happens whenever a browser doesn't trust the
                    // certificate.
                    log::debug!("TLS handshake with {peer} failed: {error}");
                    return;
                }
                Err(_) => {
                    log::debug!("TLS handshake with {peer} timed out");
                    return;
                }
            };
            serve_connection(TokioIo::new(stream), router, peer).await;
        });
    }
}

/// Serves `router` over plain HTTP on `listener`, until the future is dropped.
pub async fn serve_http(listener: TcpListener, router: Router) {
    loop {
        let (tcp, peer) = match listener.accept().await {
            Ok(accepted) => accepted,
            Err(error) => {
                log::warn!("Failed to accept an HTTP connection: {error}");
                tokio::time::sleep(ACCEPT_ERROR_BACKOFF).await;
                continue;
            }
        };
        let router = router.clone();
        tokio::spawn(async move { serve_connection(TokioIo::new(tcp), router, peer).await });
    }
}

/// Serves `router` on one connection, until it closes.  `peer` is only for logging.
async fn serve_connection<I>(io: I, router: Router, peer: SocketAddr)
where
    I: hyper::rt::Read + hyper::rt::Write + Unpin + Send + 'static,
{
    if let Err(error) = hyper::server::conn::http1::Builder::new()
        // Drop clients which never finish sending a request's headers.
        .timer(TokioTimer::new())
        .header_read_timeout(CLIENT_TIMEOUT)
        .serve_connection(io, TowerToHyperService::new(router))
        // Websockets need this.
        .with_upgrades()
        .await
    {
        log::debug!("HTTP connection from {peer} ended: {error}");
    }
}

/// How robot_server listens for connections.
pub enum Listen {
    /// Serves everything over HTTPS, and [`trust_router()`] over plain HTTP.  This is for the
    /// robot.
    Tls {
        https: std::net::TcpListener,
        https_port: u16,
        tls: Arc<ServerConfig>,
        http: std::net::TcpListener,
    },
    /// Serves everything over plain HTTP.  This is for a replay on a laptop, which doesn't have a
    /// robot's certificate.
    Plain { http: std::net::TcpListener },
}

/// Sets up robot_server on `aos`'s event loop, and returns a future which serves until the process
/// ends.
///
/// Call this before the event loop runs, because it creates the fetchers for `/api`.  Run the
/// future on the event loop's thread.
pub fn start<'a>(
    aos: EventLoopRuntime<'a>,
    config: aos_configuration_fbs::aos::Configuration<'static>,
    options: Options,
    api_options: api::ApiOptions<'a>,
    listen: Listen,
) -> impl std::future::Future<Output = Never> + 'a {
    let fetchers = api::Fetchers::new(aos, config, api_options);
    let (api_requests, api_incoming) = mpsc::unbounded_channel();
    let (router, logs) = router_with_logs(options, api_requests);
    async move {
        if let Some(logs) = logs {
            tokio::spawn(logs::run_jobs(logs));
        }
        let tokio_listener = |listener: std::net::TcpListener| {
            listener
                .set_nonblocking(true)
                .expect("Failed to make a listener non-blocking");
            TcpListener::from_std(listener).expect("Failed to hand a listener to tokio")
        };
        let serve = async {
            match listen {
                Listen::Tls {
                    https,
                    https_port,
                    tls,
                    http,
                } => {
                    tokio::join!(
                        serve_https(tokio_listener(https), tls, router),
                        serve_http(tokio_listener(http), trust_router(https_port)),
                    );
                }
                Listen::Plain { http } => {
                    serve_http(
                        tokio_listener(http),
                        router.layer(axum::middleware::from_fn(api::loopback_host_only)),
                    )
                    .await
                }
            }
        };
        // Don't answer requests until the event loop runs.
        futures::join!(api::serve(fetchers, api_incoming), serve);
        futures::future::pending().await
    }
}

/// Listens on `port` on every address, including IPv4 ones.  `what` is the protocol, for the panic
/// message.
fn listen(port: u16, what: &str) -> std::net::TcpListener {
    std::net::TcpListener::bind(("::", port))
        .unwrap_or_else(|error| panic!("Failed to listen for {what} on {port}: {error}"))
}

/// Runs the server on the robot, until the process ends.
///
/// `setup` lets another program build on this server.  It is called before the event loop runs,
/// with a handle to the event loop and the configuration.  It can add sendable channels and a
/// [`api::SendHook`] to the options, which start out with the ones from `flags`.
///
/// # Panics
///
/// Panics if the server can't start.
pub fn run(
    flags: &Flags,
    setup: impl for<'a> FnOnce(
        EventLoopRuntime<'a>,
        aos_configuration_fbs::aos::Configuration<'static>,
        &mut api::ApiOptions<'a>,
    ),
) {
    use aos_flatbuffers::Flatbuffer;
    // The order matters here.  Only root can listen on these ports, so do that first.  Then stop
    // being root before reading any files or creating the event loop, so that the shared memory
    // belongs to the user.
    let https = listen(flags.https_port, "HTTPS");
    let http = listen(flags.http_port, "HTTP");
    if !flags.user.is_empty() {
        drop_privileges(&flags.user)
            .unwrap_or_else(|error| panic!("Failed to become {}: {error}", flags.user));
    } else if unsafe { libc::geteuid() } == 0 {
        panic!("robot_server won't run as root; pass --user to say who to run as");
    }

    // Leak the configuration, because the server's tasks need it to be 'static.
    let config: &'static _ = Box::leak(Box::new(
        aos_configuration::read_config_from(&flags.config).expect("Failed to read the config"),
    ));
    let tls = tls_config(&flags.tls_dir).unwrap_or_else(|error| {
        panic!(
            "Failed to load the TLS certificate from {}: {error}.  aos-tls.service makes it at \
             boot (aos_make_tls_cert).",
            flags.tls_dir.display()
        )
    });
    log::info!(
        "Serving HTTPS on {} and HTTP on {} as {}",
        flags.https_port,
        flags.http_port,
        if flags.user.is_empty() {
            "this user"
        } else {
            &flags.user
        }
    );
    let listen = Listen::Tls {
        https,
        https_port: flags.https_port,
        tls,
        http,
    };
    aos_events_tokio::ShmEventLoop::new(config).run_with(|aos| {
        let mut api_options = flags
            .api_options()
            .unwrap_or_else(|error| panic!("{error}"));
        setup(*aos, config.message(), &mut api_options);
        aos.spawn(start(
            *aos,
            config.message(),
            flags.options(),
            api_options,
            listen,
        ));
    });
}

/// Logs why robot_server couldn't start in a simulation.  This also prints to stderr, because a C++
/// simulation might not have set up Rust's logging.
macro_rules! startup_error {
    ($($arg:tt)*) => {{
        log::error!($($arg)*);
        eprintln!($($arg)*);
    }};
}

/// Copies the configuration which a simulation passed in, and leaks the copy, because the server's
/// tasks need it to be 'static.  Returns None, and logs why, if it isn't a valid configuration.
///
/// # Safety
///
/// `config` must point to `config_size` bytes.
unsafe fn leak_config(
    config: *const u8,
    config_size: usize,
) -> Option<
    &'static aos_flatbuffers::NonSizePrefixedFlatbuffer<
        aos_configuration_fbs::aos::Configuration<'static>,
        Vec<u8>,
    >,
> {
    // SAFETY: As the caller promises.
    let bytes = unsafe { std::slice::from_raw_parts(config, config_size) }.to_vec();
    match aos_flatbuffers::NonSizePrefixedFlatbuffer::<
        aos_configuration_fbs::aos::Configuration<'static>,
        Vec<u8>,
    >::new(bytes)
    {
        Ok(config) => Some(Box::leak(Box::new(config))),
        Err(error) => {
            startup_error!("robot_server: the configuration isn't one: {error}");
            None
        }
    }
}

/// Adds robot_server to a simulation which a C++ log replay created.  See
/// `aos/events/tokio_simulation.h`.
///
/// This serves plain HTTP on 127.0.0.1:`port`, with the pages from `data_dir`.  `/ws` is proxied to
/// a web_proxy on `web_proxy_port`.  `config` is the configuration, as a flatbuffer of
/// `config_size` bytes.  It is copied.
///
/// Returns false, and logs why, if the server can't start.
///
/// # Safety
///
/// `simulation` must be a live `aos_tokio_simulation_t` which hasn't run yet, and `event_loop` must
/// be one of its event loops.  `config` must point to `config_size` bytes, and `data_dir` must be a
/// C string.
#[no_mangle]
pub unsafe extern "C" fn robot_server_add_to_simulation(
    simulation: *mut aos_events_tokio::Simulation,
    event_loop: *mut aos_events_event_loop_c::aos_event_loop_t,
    config: *const u8,
    config_size: usize,
    data_dir: *const std::os::raw::c_char,
    port: u16,
    web_proxy_port: u16,
) -> bool {
    use aos_flatbuffers::Flatbuffer;
    // SAFETY: As the caller promises.
    let Some(config) = (unsafe { leak_config(config, config_size) }) else {
        return false;
    };
    // SAFETY: As the caller promises.
    let data_dir = match unsafe { std::ffi::CStr::from_ptr(data_dir) }.to_str() {
        Ok(data_dir) => PathBuf::from(data_dir),
        Err(_) => {
            startup_error!("robot_server: data_dir isn't UTF-8");
            return false;
        }
    };
    // Only listen on the loopback address.  A replay serves everything in the log, and nothing
    // checks who is asking for it.
    let http = match std::net::TcpListener::bind(("127.0.0.1", port)) {
        Ok(http) => http,
        Err(error) => {
            startup_error!("robot_server: can't listen on 127.0.0.1:{port}: {error}");
            return false;
        }
    };
    // SAFETY: As the caller promises.
    let simulation = unsafe { &mut *simulation };
    // SAFETY: As the caller promises.
    unsafe {
        simulation.add_application(event_loop, |aos| {
            aos.spawn(start(
                aos,
                config.message(),
                Options {
                    data_dir,
                    web_proxy_ws: format!("ws://127.0.0.1:{web_proxy_port}/ws"),
                    foxglove_ws: "ws://127.0.0.1:8765".to_string(),
                    proxies: Vec::new(),
                    logs: None,
                },
                api::ApiOptions::default(),
                Listen::Plain { http },
            ))
        })
    };
    true
}

/// Parses `argv`, a command line from C++, as the flags `F`.  `argc` is the number of arguments,
/// and the first one is the program's name.  Returns None, and logs why, if they can't be parsed.
///
/// # Safety
///
/// `argv` must point to `argc` C strings.
pub unsafe fn flags_from_c<F: clap::Parser>(
    argc: std::os::raw::c_int,
    argv: *const *const std::os::raw::c_char,
) -> Option<F> {
    let mut args = Vec::new();
    for i in 0..argc.max(0) as usize {
        // SAFETY: As the caller promises.
        match unsafe { std::ffi::CStr::from_ptr(*argv.add(i)) }.to_str() {
            Ok(arg) => args.push(arg.to_string()),
            Err(_) => {
                startup_error!("robot_server: argument {i} isn't UTF-8");
                return None;
            }
        }
    }
    F::try_parse_from(&args)
        .inspect_err(|error| startup_error!("robot_server: {error}"))
        .ok()
}

/// Adds the server to a simulation which a C++ test or replay created.  It runs the same way as
/// [`run()`] does on the robot, including HTTPS, and with the same `flags` and `setup`.
///
/// Two of the flags are ignored.  `--config` is replaced by `config`, a flatbuffer of `config_size`
/// bytes, which is copied.  `--user` isn't needed, because nothing runs as root.
///
/// Returns false, and logs why, if the server can't start.
///
/// # Safety
///
/// `simulation` must be a live `aos_tokio_simulation_t` which hasn't run yet, and `event_loop` must
/// be one of its event loops.  `config` must point to `config_size` bytes.
pub unsafe fn add_to_simulation(
    simulation: *mut aos_events_tokio::Simulation,
    event_loop: *mut aos_events_event_loop_c::aos_event_loop_t,
    config: *const u8,
    config_size: usize,
    flags: &Flags,
    setup: impl for<'a> FnOnce(
        EventLoopRuntime<'a>,
        aos_configuration_fbs::aos::Configuration<'static>,
        &mut api::ApiOptions<'a>,
    ),
) -> bool {
    use aos_flatbuffers::Flatbuffer;
    // SAFETY: As the caller promises.
    let Some(config) = (unsafe { leak_config(config, config_size) }) else {
        return false;
    };
    if let Err(error) = flags.api_options() {
        startup_error!("robot_server: {error}");
        return false;
    }
    let bind = |port: u16, what: &str| match std::net::TcpListener::bind(("::", port)) {
        Ok(listener) => Some(listener),
        Err(error) => {
            startup_error!("robot_server: can't listen for {what} on {port}: {error}");
            None
        }
    };
    let (Some(https), Some(http)) = (
        bind(flags.https_port, "HTTPS"),
        bind(flags.http_port, "HTTP"),
    ) else {
        return false;
    };
    let tls = match tls_config(&flags.tls_dir) {
        Ok(tls) => tls,
        Err(error) => {
            startup_error!(
                "robot_server: no certificate in {}: {error}",
                flags.tls_dir.display()
            );
            return false;
        }
    };
    // SAFETY: As the caller promises.
    let simulation = unsafe { &mut *simulation };
    // setup() and start() panic if a channel isn't in the configuration.  A panic can't unwind into
    // C, so it would abort the whole process.  Catch it here instead.
    let added = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        // SAFETY: As the caller promises.
        unsafe {
            simulation.add_application(event_loop, |aos| {
                let mut api_options = flags.api_options().expect("Checked above");
                setup(aos, config.message(), &mut api_options);
                aos.spawn(start(
                    aos,
                    config.message(),
                    flags.options(),
                    api_options,
                    Listen::Tls {
                        https,
                        https_port: flags.https_port,
                        tls,
                        http,
                    },
                ));
            })
        }
    }));
    if added.is_err() {
        startup_error!("robot_server: couldn't start with those flags (see the panic above)");
    }
    added.is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustls::{pki_types::ServerName, ClientConfig, RootCertStore};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio_rustls::TlsConnector;

    fn testdata(name: &str) -> PathBuf {
        aos_testing_path::artifact_path(Path::new("aos/network/robot_server/testdata")).join(name)
    }

    /// Writes certificate `which` ("a" or "b") into `dir`, under the names the server reads.
    ///
    /// This writes the contents instead of using fs::copy(), which would also copy the file's mode.
    /// The runfiles are read-only on remote executors, so the next install couldn't overwrite the
    /// copies.
    fn install_cert(dir: &Path, which: &str) {
        for (from, to) in [
            (format!("server-{which}-chain.crt"), CHAIN_FILE),
            (format!("server-{which}.key"), KEY_FILE),
        ] {
            fs::write(dir.join(to), fs::read(testdata(&from)).unwrap()).unwrap();
        }
    }

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("robot_server_test_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn client_tls() -> TlsConnector {
        let mut roots = RootCertStore::empty();
        for cert in CertificateDer::pem_file_iter(testdata("ca.crt")).unwrap() {
            roots.add(cert.unwrap()).unwrap();
        }
        let config =
            ClientConfig::builder_with_provider(Arc::new(rustls::crypto::ring::default_provider()))
                .with_safe_default_protocol_versions()
                .unwrap()
                .with_root_certificates(roots)
                .with_no_client_auth();
        TlsConnector::from(Arc::new(config))
    }

    async fn start(tls_dir: &Path, options: Options) -> SocketAddr {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        tokio::spawn(serve_https(
            listener,
            tls_config(tls_dir).unwrap(),
            router(options, mpsc::unbounded_channel().0),
        ));
        address
    }

    fn options(data_dir: &Path) -> Options {
        Options {
            data_dir: data_dir.to_path_buf(),
            web_proxy_ws: "ws://127.0.0.1:1/ws".to_string(),
            foxglove_ws: "ws://127.0.0.1:1".to_string(),
            proxies: Vec::new(),
            logs: None,
        }
    }

    /// GETs `path` over TLS.  Returns the response, and the server's leaf certificate.
    async fn get(address: SocketAddr, path: &str) -> (String, Vec<u8>) {
        get_with(address, path, "").await
    }

    /// The same as `get()`, but adds `headers` to the request.  Each header has to end in \r\n.
    async fn get_with(address: SocketAddr, path: &str, headers: &str) -> (String, Vec<u8>) {
        let tcp = tokio::net::TcpStream::connect(address).await.unwrap();
        let mut stream = client_tls()
            .connect(ServerName::try_from("127.0.0.1").unwrap(), tcp)
            .await
            .unwrap();
        let leaf = stream.get_ref().1.peer_certificates().unwrap()[0].to_vec();
        stream
            .write_all(
                format!(
                    "GET {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n{headers}\r\n"
                )
                .as_bytes(),
            )
            .await
            .unwrap();
        let mut response = String::new();
        stream.read_to_string(&mut response).await.unwrap();
        (response, leaf)
    }

    fn leaf_of(which: &str) -> Vec<u8> {
        CertificateDer::pem_file_iter(testdata(&format!("server-{which}-chain.crt")))
            .unwrap()
            .next()
            .unwrap()
            .unwrap()
            .to_vec()
    }

    /// Pages are served over TLS, with the robot's certificate.
    #[tokio::test]
    async fn serves_pages_over_tls() {
        let tls_dir = temp_dir("pages_tls");
        install_cert(&tls_dir, "a");
        let data_dir = temp_dir("pages_data");
        fs::write(data_dir.join("field.html"), "<p>field</p>").unwrap();
        let address = start(&tls_dir, options(&data_dir)).await;

        let (response, leaf) = get(address, "/field.html").await;
        assert!(response.starts_with("HTTP/1.1 200"), "{response}");
        assert!(response.ends_with("<p>field</p>"), "{response}");
        // Browsers have to check with the robot before reusing a page.
        assert!(
            response
                .to_ascii_lowercase()
                .contains("cache-control: no-cache"),
            "{response}"
        );
        assert_eq!(leaf, leaf_of("a"));

        let (response, _) = get(address, "/healthz").await;
        assert!(response.ends_with("ok"), "{response}");
    }

    /// A page with an older modification time than the browser's copy is still sent.  This happens
    /// when a page is deployed while the robot's clock says 1970.
    #[tokio::test]
    async fn serves_pages_older_than_the_browsers() {
        let tls_dir = temp_dir("pages_older_tls");
        install_cert(&tls_dir, "a");
        let data_dir = temp_dir("pages_older_data");
        let page = data_dir.join("field.html");
        fs::write(&page, "<p>new</p>").unwrap();
        fs::File::options()
            .append(true)
            .open(&page)
            .unwrap()
            .set_modified(SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(3600))
            .unwrap();
        let address = start(&tls_dir, options(&data_dir)).await;

        let (response, _) = get_with(
            address,
            "/field.html",
            "If-Modified-Since: Sun, 06 Dec 2026 09:00:00 GMT\r\n",
        )
        .await;
        assert!(response.starts_with("HTTP/1.1 200"), "{response}");
        assert!(response.ends_with("<p>new</p>"), "{response}");

        // A page with the same modification time isn't sent again.
        let (response, _) = get_with(
            address,
            "/field.html",
            "If-Modified-Since: Thu, 01 Jan 1970 01:00:00 GMT\r\n",
        )
        .await;
        assert!(response.starts_with("HTTP/1.1 304"), "{response}");
        assert!(
            response
                .to_ascii_lowercase()
                .contains("cache-control: no-cache"),
            "{response}"
        );
    }

    /// A reissued certificate is used for the next connection, without a restart.
    #[tokio::test]
    async fn reloads_a_reissued_certificate() {
        let tls_dir = temp_dir("reload_tls");
        install_cert(&tls_dir, "a");
        let data_dir = temp_dir("reload_data");
        let address = start(&tls_dir, options(&data_dir)).await;

        assert_eq!(get(address, "/healthz").await.1, leaf_of("a"));
        // Modification times can be coarse, so make sure that the new files look newer.
        std::thread::sleep(std::time::Duration::from_millis(20));
        install_cert(&tls_dir, "b");
        let later = SystemTime::now() + std::time::Duration::from_secs(1);
        for file in [CHAIN_FILE, KEY_FILE] {
            fs::File::options()
                .append(true)
                .open(tls_dir.join(file))
                .unwrap()
                .set_modified(later)
                .unwrap();
        }
        assert_eq!(get(address, "/healthz").await.1, leaf_of("b"));
    }

    /// /foxglove is proxied to the Foxglove server.  The subprotocol is passed through, and
    /// messages go both ways.
    #[tokio::test]
    async fn proxies_foxglove_websocket() {
        // A fake Foxglove server.  It accepts one websocket, checks the subprotocol, and echoes
        // messages.
        let upstream = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let upstream_address = upstream.local_addr().unwrap();
        tokio::spawn(async move {
            let (tcp, _) = upstream.accept().await.unwrap();
            let callback =
                |request: &tungstenite::handshake::server::Request,
                 mut response: tungstenite::handshake::server::Response| {
                    assert_eq!(
                        request.headers().get("Sec-WebSocket-Protocol").unwrap(),
                        FOXGLOVE_SUBPROTOCOL
                    );
                    response.headers_mut().insert(
                        "Sec-WebSocket-Protocol",
                        FOXGLOVE_SUBPROTOCOL.parse().unwrap(),
                    );
                    Ok(response)
                };
            let mut socket = tokio_tungstenite::accept_hdr_async(tcp, callback)
                .await
                .unwrap();
            while let Some(Ok(message)) = socket.next().await {
                if message.is_text() || message.is_binary() {
                    socket.send(message).await.unwrap();
                }
            }
        });

        let tls_dir = temp_dir("ws_tls");
        install_cert(&tls_dir, "a");
        let data_dir = temp_dir("ws_data");
        let address = start(
            &tls_dir,
            Options {
                data_dir: data_dir.clone(),
                web_proxy_ws: "ws://127.0.0.1:1/ws".to_string(),
                foxglove_ws: format!("ws://{upstream_address}"),
                proxies: Vec::new(),
                logs: None,
            },
        )
        .await;

        let tcp = tokio::net::TcpStream::connect(address).await.unwrap();
        let tls = client_tls()
            .connect(ServerName::try_from("127.0.0.1").unwrap(), tcp)
            .await
            .unwrap();
        let mut request = format!("wss://127.0.0.1:{}/foxglove", address.port())
            .into_client_request()
            .unwrap();
        request.headers_mut().insert(
            "Sec-WebSocket-Protocol",
            FOXGLOVE_SUBPROTOCOL.parse().unwrap(),
        );
        let (mut socket, response) = tokio_tungstenite::client_async(request, tls).await.unwrap();
        assert_eq!(
            response.headers().get("Sec-WebSocket-Protocol").unwrap(),
            FOXGLOVE_SUBPROTOCOL
        );
        socket
            .send(tungstenite::Message::text("hello"))
            .await
            .unwrap();
        let echoed = socket.next().await.unwrap().unwrap();
        assert_eq!(echoed.to_text().unwrap(), "hello");
        socket
            .send(tungstenite::Message::binary(vec![1u8, 2, 3]))
            .await
            .unwrap();
        let echoed = socket.next().await.unwrap().unwrap();
        assert_eq!(echoed.into_data().to_vec(), vec![1u8, 2, 3]);
    }

    /// A websocket from `--proxy` is proxied, and messages go both ways.
    #[tokio::test]
    async fn proxies_flagged_websocket() {
        // A fake server, which accepts one websocket and echoes messages.
        let upstream = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let upstream_address = upstream.local_addr().unwrap();
        tokio::spawn(async move {
            let (tcp, _) = upstream.accept().await.unwrap();
            let mut socket = tokio_tungstenite::accept_async(tcp).await.unwrap();
            while let Some(Ok(message)) = socket.next().await {
                if message.is_text() || message.is_binary() {
                    socket.send(message).await.unwrap();
                }
            }
        });

        let tls_dir = temp_dir("flagged_ws_tls");
        install_cert(&tls_dir, "a");
        let data_dir = temp_dir("flagged_ws_data");
        let address = start(
            &tls_dir,
            Options {
                data_dir: data_dir.clone(),
                web_proxy_ws: "ws://127.0.0.1:1/ws".to_string(),
                foxglove_ws: "ws://127.0.0.1:1".to_string(),
                proxies: vec![
                    parse_proxy(&format!("/elsewhere/ws=ws://{upstream_address}")).unwrap(),
                ],
                logs: None,
            },
        )
        .await;

        let tcp = tokio::net::TcpStream::connect(address).await.unwrap();
        let tls = client_tls()
            .connect(ServerName::try_from("127.0.0.1").unwrap(), tcp)
            .await
            .unwrap();
        let request = format!("wss://127.0.0.1:{}/elsewhere/ws", address.port())
            .into_client_request()
            .unwrap();
        let (mut socket, _) = tokio_tungstenite::client_async(request, tls).await.unwrap();
        socket
            .send(tungstenite::Message::text("hello"))
            .await
            .unwrap();
        let echoed = socket.next().await.unwrap().unwrap();
        assert_eq!(echoed.to_text().unwrap(), "hello");
    }

    #[test]
    fn parses_channel_flags() {
        assert_eq!(
            parse_channel("/settings:robot.Settings", "f"),
            Ok(("/settings".into(), "robot.Settings".into()))
        );
        assert!(parse_channel("/settings", "f").is_err());
        assert!(parse_channel(":x", "f").is_err());
        assert!(parse_channel("/x:", "f").is_err());
    }

    #[test]
    fn parses_proxy_flags() {
        assert_eq!(
            parse_proxy("/video/ws=ws://127.0.0.1:1190"),
            Ok(Proxy {
                path: "/video/ws".to_string(),
                upstream: "ws://127.0.0.1:1190".to_string(),
            })
        );
        assert!(parse_proxy("/video/ws").is_err());
        assert!(parse_proxy("video/ws=ws://127.0.0.1:1190").is_err());
        assert!(parse_proxy("/video/ws=http://127.0.0.1:1190").is_err());
    }

    /// Fetches `path` over plain HTTP from [`trust_router()`].
    async fn fetch_trust_page(https_port: u16, path: &str) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        tokio::spawn(serve_http(listener, trust_router(https_port)));
        let mut tcp = tokio::net::TcpStream::connect(address).await.unwrap();
        tcp.write_all(
            format!("GET {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
                .as_bytes(),
        )
        .await
        .unwrap();
        let mut response = String::new();
        tcp.read_to_string(&mut response).await.unwrap();
        assert!(response.starts_with("HTTP/1.1 200"), "{response}");
        response
    }

    /// The page probes the HTTPS port it was given.  If that works, it goes to the same path over
    /// HTTPS.  If not, it says how to trust the robot, and tries again.
    #[tokio::test]
    async fn trust_page_redirects_when_trusted() {
        let response = fetch_trust_page(8443, "/").await;
        assert!(response.contains("`https://${host}:8443`"), "{response}");
        assert!(response.contains("fetch(`${https}/healthz`"), "{response}");
        assert!(
            response.contains("https + location.pathname + location.search + location.hash"),
            "{response}"
        );
        assert!(response.contains("location.replace(target)"), "{response}");
        assert!(response.contains("python3 trust_orin.py"), "{response}");
        // It keeps checking until the robot is trusted.
        assert!(response.contains("setTimeout(check"), "{response}");
    }

    /// The certificate only has the .local name.  So the page uses that one, even if it was loaded
    /// with the short name.
    #[tokio::test]
    async fn trust_page_uses_the_certificates_name() {
        let response = fetch_trust_page(443, "/").await;
        assert!(response.contains("/^orin-[0-9]+-[0-9]$/"), "{response}");
        assert!(
            response.contains("`${location.hostname}.local`"),
            "{response}"
        );
    }

    /// Every path serves the page, so that the redirect can go to the path that was asked for.
    #[tokio::test]
    async fn trust_page_serves_every_path() {
        let response = fetch_trust_page(443, "/field.html?x=1").await;
        assert!(response.contains("location.replace(target)"), "{response}");
    }

    /// The page's URLs leave out the port when it's 443.
    #[tokio::test]
    async fn trust_page_omits_the_default_port() {
        let response = fetch_trust_page(443, "/").await;
        assert!(response.contains("`https://${host}`"), "{response}");
        assert!(!response.contains(":443"), "{response}");
    }

    /// /logs is off unless told where the logs are, and then reads them with log_manager
    /// beside robot_server.
    #[test]
    fn logs_flags() {
        use clap::Parser;
        let flags = Flags::try_parse_from(["robot_server"]).unwrap();
        assert!(flags.logs_options().is_none());

        let flags =
            Flags::try_parse_from(["robot_server", "--logs-dir=logs", "--logs-presets=p.json"])
                .unwrap();
        let options = flags.logs_options().unwrap();
        assert_eq!(options.log_dir, PathBuf::from("logs"));
        assert_eq!(options.output_dir, PathBuf::from("logs/logs_server"));
        assert_eq!(options.presets, Some(PathBuf::from("p.json")));
        assert_eq!(options.max_download_rate, 20_000_000);
        // More than image_logger's 50 GiB.
        assert_eq!(options.logger_min_free_bytes, 50 << 30);
        assert!(options.min_free_bytes > options.logger_min_free_bytes);
        let exe_dir = std::env::current_exe()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        assert_eq!(options.log_manager, exe_dir.join("log_manager"));
    }

    /// Switching to a user that doesn't exist fails, and the error names the user.
    #[test]
    fn drop_privileges_to_unknown_user_fails() {
        let error = drop_privileges("no-such-user-robot-server-test").unwrap_err();
        assert!(
            error.to_string().contains("no-such-user-robot-server-test"),
            "{error}"
        );
    }
}
