//! Loopback-only read-only WebSocket endpoint.
use crate::motion;
use crate::state::{self, Ingress, OptionalStatus, MAX_MESSAGE};
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{DefaultBodyLimit, State};
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::serve::ListenerExt;
use axum::Json;
use axum::{routing::get, Router};
use serde::Deserialize;
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::broadcast;
use tokio::sync::oneshot;
use tokio::time::{self, Instant, MissedTickBehavior};

const CAPACITY: usize = 32;
const MAX_SEND: Duration = Duration::from_millis(50);
const PING_PERIOD: Duration = Duration::from_millis(200);
const PONG_LIMIT: Duration = Duration::from_millis(500);
const HEARTBEAT_PERIOD: Duration = Duration::from_millis(200);
const TIMED_PROTOCOL: &str = "adele-timed-v1";
const V2_PROTOCOL: &str = "adele-timed-v2";
const TIMED_MAX: usize = MAX_MESSAGE + 512;

// The Linux adjusted monotonic clock can be slewed by time discipline
// (observed under WSL). Use the raw kernel clock for transport stamps only.
#[cfg(target_os = "linux")]
fn raw_time() -> Result<Duration, &'static str> {
    let mut stamp = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: stamp is valid writable storage for clock_gettime.
    if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC_RAW, &mut stamp) } != 0 {
        return Err("raw host clock unavailable");
    }
    if stamp.tv_sec < 0 || !(0..1_000_000_000).contains(&stamp.tv_nsec) {
        return Err("invalid raw host clock");
    }
    Ok(Duration::new(stamp.tv_sec as u64, stamp.tv_nsec as u32))
}

struct HostClock {
    #[cfg(target_os = "linux")]
    origin: Duration,
    #[cfg(not(target_os = "linux"))]
    origin: std::time::Instant,
    id: String,
}

impl HostClock {
    fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let serial = NEXT.fetch_add(1, Ordering::Relaxed);
        let start = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        Self {
            // Fail explicitly at startup rather than silently mixing clocks
            // under the same clock_id.
            #[cfg(target_os = "linux")]
            origin: raw_time().expect("CLOCK_MONOTONIC_RAW required on Linux"),
            #[cfg(not(target_os = "linux"))]
            origin: std::time::Instant::now(),
            id: format!("h_{}_{start}_{serial}", std::process::id()),
        }
    }

    fn now_us(&self) -> Result<u64, &'static str> {
        #[cfg(target_os = "linux")]
        let elapsed = raw_time()?
            .checked_sub(self.origin)
            .ok_or("raw host clock regressed")?;
        #[cfg(not(target_os = "linux"))]
        let elapsed = std::time::Instant::now()
            .checked_duration_since(self.origin)
            .ok_or("host clock regressed")?;
        let micros = elapsed.as_micros();
        if micros > 9_007_199_254_740_991 {
            return Err("host clock exhausted");
        }
        Ok(micros as u64)
    }
}

/// A committed state and its original host publication timestamp.
#[derive(Clone, Debug)]
pub struct Published {
    pub frame: Value,
    pub motion: Value,
    pub published_us: u64,
}

#[derive(Default)]
struct Publication {
    ingress: Ingress,
    motion: Option<Value>,
    published_us: u64,
}

/// Ordered bounded distribution: no separate transition queue to overtake
/// newer data. Lagging clients are disconnected, not allowed to delay physics.
#[derive(Clone)]
pub struct Hub {
    tx: broadcast::Sender<Published>,
    publication: Arc<Mutex<Publication>>,
    clock: Arc<HostClock>,
    bench: Option<Bench>,
}

type WireEpochs = Arc<Mutex<HashMap<u64, (String, String)>>>;

#[derive(Clone)]
struct Bench {
    token: String,
    tx: mpsc::SyncSender<BenchRequest>,
    epochs: WireEpochs,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum BenchAction {
    Drive { speed_mm_s: i32, begin: bool },
    Stop,
    Push { force_mn: i32 },
    Restart,
}

#[derive(Debug)]
pub struct BenchRequest {
    pub stream_id: String,
    pub wire_id: String,
    pub action: BenchAction,
    pub received: std::time::Instant,
    pub reply: oneshot::Sender<Value>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BenchCommand {
    token: String,
    stream_id: String,
    command: BenchAction,
}

impl Default for Hub {
    fn default() -> Self {
        state::prepare_schema();
        motion::prepare_schema();
        let (tx, _) = broadcast::channel(CAPACITY);
        Self {
            tx,
            publication: Arc::new(Mutex::new(Publication::default())),
            clock: Arc::new(HostClock::new()),
            bench: None,
        }
    }
}

impl Hub {
    /// Explicit simulation-only capability. The physical ingress never gets one.
    pub fn bench() -> (Self, mpsc::Receiver<BenchRequest>, String) {
        let mut bytes = [0_u8; 32];
        getrandom::fill(&mut bytes).expect("bench entropy");
        let token: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
        let (tx, rx) = mpsc::sync_channel(1);
        let bench = Bench {
            token: token.clone(),
            tx,
            epochs: Default::default(),
        };
        (
            Self {
                bench: Some(bench),
                ..Self::default()
            },
            rx,
            token,
        )
    }

    /// Exactly one selected producer. Validation and enqueue happen in the
    /// same order. No socket operation occurs here.
    pub fn publish(&self, frame: Value) -> Result<(), &'static str> {
        self.publish_inner(frame, None)
    }

    /// The common v1 observations and v2 motion are committed atomically.
    pub fn publish_motion(&self, frame: Value, m: Value) -> Result<(), &'static str> {
        self.publish_inner(frame, Some(m))
    }

    fn publish_inner(&self, frame: Value, estimate: Option<Value>) -> Result<(), &'static str> {
        let mut publication = self.publication.lock().map_err(|_| "ingress poisoned")?;
        let published_us = self.clock.now_us()?;
        // The unconfigured wire variant is structurally fixed; its
        // reason must use the SAME ingress optional-block verdict.
        let mut m = estimate
            .clone()
            .unwrap_or_else(|| motion::unconfigured(&frame, OptionalStatus::Available));
        motion::validate(&motion::compose(frame.clone(), m.clone()))?;
        if let (Some(old), Some(old_m)) = (publication.ingress.current(), &publication.motion) {
            if old["stream_id"] == frame["stream_id"]
                && old_m["max_steps_per_s"] != m["max_steps_per_s"]
            {
                return Err("motion configuration changed");
            }
        }
        let (_, wheels) = publication.ingress.accept(&frame)?;
        if estimate.is_none() {
            m = motion::unconfigured(&frame, wheels);
        }
        publication.published_us = published_us;
        publication.motion = Some(m.clone());
        let _ = self.tx.send(Published {
            frame,
            motion: m,
            published_us,
        });
        Ok(())
    }

    pub fn publish_json(&self, input: &str) -> Result<(), &'static str> {
        self.publish(state::decode(input)?)
    }

    // Capture and subscribe under the same lock as publication. A newly
    // connected client observes the current state before any later transition.
    fn subscribe_current(
        &self,
    ) -> Result<(Option<Published>, broadcast::Receiver<Published>), &'static str> {
        let publication = self.publication.lock().map_err(|_| "ingress poisoned")?;
        let current = publication.ingress.current().map(|frame| Published {
            frame: frame.clone(),
            motion: publication.motion.clone().expect("committed motion"),
            published_us: publication.published_us,
        });
        Ok((current, self.tx.subscribe()))
    }

    // Repeat only a validated terminal snapshot. Source sequence is not
    // advanced: it belongs to the producer, while stream() assigns wire
    // sequences. Holding ingress prevents an old end overtaking a new epoch.
    fn repeat_terminal(&self) {
        if let Ok(mut publication) = self.publication.lock() {
            if let Some(frame) = publication
                .ingress
                .current()
                .filter(|v| v["run_state"] == "ended")
            {
                let frame = frame.clone();
                let Ok(published_us) = self.clock.now_us() else {
                    return;
                };
                publication.published_us = published_us;
                let _ = self.tx.send(Published {
                    frame,
                    motion: publication.motion.clone().expect("committed motion"),
                    published_us,
                });
            }
        }
    }

    pub fn subscribe(&self) -> broadcast::Receiver<Published> {
        self.tx.subscribe()
    }
}

#[derive(Clone)]
struct Server {
    hub: Hub,
    host: String,
    origin: String,
    next_connection: Arc<AtomicU64>,
}

fn exactly(headers: &HeaderMap, name: header::HeaderName, expected: &str) -> bool {
    let values = headers.get_all(name);
    let mut iter = values.iter();
    iter.next()
        .is_some_and(|v| v.as_bytes() == expected.as_bytes())
        && iter.next().is_none()
}

/// HTTP and WS share the same explicit loopback authority.
pub fn router(hub: Hub, port: u16) -> Router {
    let host = format!("127.0.0.1:{port}");
    let origin = format!("http://{host}");
    router_authority(hub, host, origin)
}

fn router_authority(hub: Hub, host: String, origin: String) -> Router {
    let server = Server {
        hub,
        origin,
        host,
        next_connection: Arc::new(AtomicU64::new(0)),
    };
    Router::new()
        .route("/", get(index))
        .route("/assets/app.js", get(script))
        .route("/assets/style.css", get(style))
        .route("/model", get(model))
        .route("/assets/model.js", get(model_script))
        .route("/assets/adele.glb", get(model_glb))
        .route("/api/v1/clock", get(clock))
        .route("/api/v1/state", get(upgrade))
        .route("/api/v2/state", get(upgrade_v2))
        .route(
            "/api/bench",
            get(bench_capability)
                .post(bench_command)
                .layer(DefaultBodyLimit::max(1024)),
        )
        .with_state(server)
}

async fn bench_capability(State(s): State<Server>, headers: HeaderMap) -> Response {
    if !exactly(&headers, header::HOST, &s.host)
        || (headers.contains_key(header::ORIGIN) && !exactly(&headers, header::ORIGIN, &s.origin))
    {
        return StatusCode::FORBIDDEN.into_response();
    }
    let Some(bench) = &s.hub.bench else {
        return StatusCode::NOT_FOUND.into_response();
    };
    // Never reveal the pairing token through the optional HTTPS proxy.
    let token = if s.origin.starts_with("https://") {
        None
    } else {
        Some(&bench.token)
    };
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(json!({"token":token})),
    )
        .into_response()
}

async fn bench_command(
    State(s): State<Server>,
    headers: HeaderMap,
    Json(command): Json<BenchCommand>,
) -> Response {
    if !exactly(&headers, header::HOST, &s.host) || !exactly(&headers, header::ORIGIN, &s.origin) {
        return StatusCode::FORBIDDEN.into_response();
    }
    let Some(bench) = &s.hub.bench else {
        return StatusCode::NOT_FOUND.into_response();
    };
    if command.token != bench.token {
        return StatusCode::FORBIDDEN.into_response();
    }
    let valid = match command.command {
        BenchAction::Drive { speed_mm_s, .. } => speed_mm_s.unsigned_abs() <= 300,
        BenchAction::Push { force_mn } => force_mn != 0 && force_mn.unsigned_abs() <= 2000,
        BenchAction::Restart | BenchAction::Stop => true,
    };
    if !valid {
        return StatusCode::BAD_REQUEST.into_response();
    }
    let source = bench.epochs.lock().ok().and_then(|e| {
        e.values()
            .find(|(wire, _)| wire == &command.stream_id)
            .map(|(_, source)| source.clone())
    });
    let Some(source) = source else {
        return StatusCode::CONFLICT.into_response();
    };
    let allowed = s.hub.publication.lock().ok().is_some_and(|p| {
        p.ingress.current().is_some_and(|v| {
            v["source_kind"] == "simulated"
                && v["stream_id"] == source
                && match command.command {
                    BenchAction::Restart => v["run_state"] == "ended",
                    _ => v["run_state"] == "running" && v["operation"]["state"] == "armed",
                }
        })
    });
    if !allowed {
        return StatusCode::CONFLICT.into_response();
    }
    let (reply, result) = oneshot::channel();
    if bench
        .tx
        .try_send(BenchRequest {
            stream_id: source,
            wire_id: command.stream_id,
            action: command.command,
            received: std::time::Instant::now(),
            reply,
        })
        .is_err()
    {
        return StatusCode::CONFLICT.into_response();
    }
    // A reply is generated only at a physical calendar boundary. Expired
    // requests are discarded by the simulation worker, never applied late.
    match time::timeout(Duration::from_millis(250), result).await {
        Ok(Ok(value)) => (StatusCode::OK, Json(value)).into_response(),
        _ => StatusCode::SERVICE_UNAVAILABLE.into_response(),
    }
}

fn configure_socket(socket: &mut tokio::net::TcpStream) {
    if let Err(error) = socket.set_nodelay(true) {
        eprintln!("TCP_NODELAY failed: {error}");
    }
}

/// Serve with low-latency TCP and independent terminal heartbeat scheduling.
pub async fn serve(listener: tokio::net::TcpListener, hub: Hub, port: u16) -> std::io::Result<()> {
    serve_router(listener, hub.clone(), router(hub, port)).await
}

/// Optional external HTTPS authority, TLS terminated by a trusted local reverse
/// proxy. The listening socket remains loopback-only; pairing is mandatory.
pub async fn serve_https_proxy(
    listener: tokio::net::TcpListener,
    hub: Hub,
    origin: String,
) -> std::io::Result<()> {
    let host = origin
        .strip_prefix("https://")
        .filter(|h| {
            !h.is_empty()
                && h.bytes().all(|c| {
                    c.is_ascii_alphanumeric() || matches!(c, b'.' | b'-' | b':' | b'[' | b']')
                })
        })
        .ok_or_else(|| {
            std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "expected exact HTTPS origin without path",
            )
        })?
        .to_owned();
    if hub.bench.is_none() || !listener.local_addr()?.ip().is_loopback() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "proxy requires loopback bench",
        ));
    }
    serve_router(listener, hub.clone(), router_authority(hub, host, origin)).await
}

async fn serve_router(
    listener: tokio::net::TcpListener,
    hub: Hub,
    app: Router,
) -> std::io::Result<()> {
    let listener = listener.tap_io(configure_socket);
    let heartbeat = async {
        let mut ticks = time::interval_at(Instant::now() + HEARTBEAT_PERIOD, HEARTBEAT_PERIOD);
        ticks.set_missed_tick_behavior(MissedTickBehavior::Skip);
        loop {
            ticks.tick().await;
            hub.repeat_terminal();
        }
    };
    tokio::select! {
        result = axum::serve(listener, app) => result,
        () = heartbeat => Ok(()),
    }
}

fn asset(
    s: &Server,
    headers: &HeaderMap,
    content_type: &'static str,
    body: &'static str,
) -> Response {
    if !exactly(headers, header::HOST, &s.host) {
        return StatusCode::FORBIDDEN.into_response();
    }
    ([
        (header::CONTENT_TYPE, content_type),
        (header::CACHE_CONTROL, "no-store"),
        (header::CONTENT_SECURITY_POLICY, "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'"),
        (header::X_CONTENT_TYPE_OPTIONS, "nosniff"),
    ], body).into_response()
}

async fn index(State(s): State<Server>, headers: HeaderMap) -> Response {
    asset(
        &s,
        &headers,
        "text/html; charset=utf-8",
        include_str!("../web/public/index.html"),
    )
}

async fn script(State(s): State<Server>, headers: HeaderMap) -> Response {
    asset(
        &s,
        &headers,
        "text/javascript; charset=utf-8",
        include_str!("../web/public/app.js"),
    )
}

async fn style(State(s): State<Server>, headers: HeaderMap) -> Response {
    asset(
        &s,
        &headers,
        "text/css; charset=utf-8",
        include_str!("../web/public/style.css"),
    )
}

async fn model(State(s): State<Server>, headers: HeaderMap) -> Response {
    asset(
        &s,
        &headers,
        "text/html; charset=utf-8",
        include_str!("../web/public/model.html"),
    )
}

async fn model_script(State(s): State<Server>, headers: HeaderMap) -> Response {
    asset(
        &s,
        &headers,
        "text/javascript; charset=utf-8",
        include_str!("../web/public/model.js"),
    )
}

async fn model_glb(State(s): State<Server>, headers: HeaderMap) -> Response {
    if !exactly(&headers, header::HOST, &s.host) {
        return StatusCode::FORBIDDEN.into_response();
    }
    ([
        (header::CONTENT_TYPE, "model/gltf-binary"),
        (header::CACHE_CONTROL, "no-store"),
        (header::X_CONTENT_TYPE_OPTIONS, "nosniff"),
        (header::CONTENT_SECURITY_POLICY, "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'"),
    ], include_bytes!("../web/public/models/adele.glb").as_slice()).into_response()
}

async fn clock(State(s): State<Server>, headers: HeaderMap) -> Response {
    if !exactly(&headers, header::HOST, &s.host)
        || (headers.contains_key(header::ORIGIN) && !exactly(&headers, header::ORIGIN, &s.origin))
    {
        return StatusCode::FORBIDDEN.into_response();
    }
    let Ok(host_time_us) = s.hub.clock.now_us() else {
        return StatusCode::SERVICE_UNAVAILABLE.into_response();
    };
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(json!({
            "clock_id": s.hub.clock.id,
            "host_time_us": host_time_us,
        })),
    )
        .into_response()
}

async fn upgrade(State(s): State<Server>, headers: HeaderMap, ws: WebSocketUpgrade) -> Response {
    if !exactly(&headers, header::HOST, &s.host) || !exactly(&headers, header::ORIGIN, &s.origin) {
        return StatusCode::FORBIDDEN.into_response();
    }
    let id = s.next_connection.fetch_add(1, Ordering::Relaxed);
    if id == u64::MAX {
        return StatusCode::SERVICE_UNAVAILABLE.into_response();
    }
    let Ok((current, rx)) = s.hub.subscribe_current() else {
        return StatusCode::SERVICE_UNAVAILABLE.into_response();
    };
    let clock = s.hub.clock.clone();
    let bench = s.hub.bench.clone();
    ws.protocols([TIMED_PROTOCOL])
        .max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, current, id, clock, false, bench))
}

async fn upgrade_v2(State(s): State<Server>, headers: HeaderMap, ws: WebSocketUpgrade) -> Response {
    if !exactly(&headers, header::HOST, &s.host) || !exactly(&headers, header::ORIGIN, &s.origin) {
        return StatusCode::FORBIDDEN.into_response();
    }
    // Require the exact offered subprotocol, no implicit downgrade.
    if !headers
        .get_all(header::SEC_WEBSOCKET_PROTOCOL)
        .iter()
        .any(|v| {
            v.to_str()
                .is_ok_and(|s| s.split(',').any(|p| p.trim() == V2_PROTOCOL))
        })
    {
        return StatusCode::BAD_REQUEST.into_response();
    }
    let id = s.next_connection.fetch_add(1, Ordering::Relaxed);
    if id == u64::MAX {
        return StatusCode::SERVICE_UNAVAILABLE.into_response();
    }
    let Ok((current, rx)) = s.hub.subscribe_current() else {
        return StatusCode::SERVICE_UNAVAILABLE.into_response();
    };
    let clock = s.hub.clock.clone();
    let bench = s.hub.bench.clone();
    ws.protocols([V2_PROTOCOL])
        .max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, current, id, clock, true, bench))
}

async fn stream(
    mut socket: WebSocket,
    mut rx: broadcast::Receiver<Published>,
    mut current: Option<Published>,
    id: u64,
    clock: Arc<HostClock>,
    v2: bool,
    bench: Option<Bench>,
) {
    let timed = socket.protocol().is_some_and(|p| {
        p.as_bytes()
            == if v2 {
                V2_PROTOCOL.as_bytes()
            } else {
                TIMED_PROTOCOL.as_bytes()
            }
    });
    let mut old_epoch = None;
    let mut epoch = 0_u64;
    let mut sequence = 0_u64;
    let mut ping_counter = 0_u64;
    let mut outstanding: Option<([u8; 8], Instant)> = None;
    let mut ticks = time::interval_at(Instant::now() + PING_PERIOD, PING_PERIOD);
    ticks.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        if outstanding.is_some_and(|(_, deadline)| Instant::now() >= deadline) {
            break;
        }
        let deadline = outstanding.map_or_else(Instant::now, |(_, deadline)| deadline);
        tokio::select! {
            biased;
            () = time::sleep_until(deadline), if outstanding.is_some() => break,
            _ = ticks.tick() => {
                if outstanding.is_none() {
                    ping_counter = ping_counter.wrapping_add(1);
                    let token = ping_counter.to_be_bytes();
                    let deadline = Instant::now() + PONG_LIMIT;
                    if !matches!(
                        time::timeout(MAX_SEND, socket.send(Message::Ping(token.to_vec().into()))).await,
                        Ok(Ok(()))
                    ) {
                        break;
                    }
                    outstanding = Some((token, deadline));
                }
            }
            incoming = socket.recv() => {
                match incoming {
                    Some(Ok(Message::Pong(payload))) => {
                        if outstanding.is_some_and(|(token, deadline)| {
                            payload.as_ref() == token && Instant::now() < deadline
                        }) {
                            outstanding = None;
                        }
                    }
                    Some(Ok(Message::Ping(_))) => {}
                    // No application client message is supported.
                    _ => break,
                }
            }
            next = async {
                match current.take() {
                    Some(frame) => Ok(frame),
                    None => rx.recv().await,
                }
            } => {
                let Ok(Published { mut frame, motion: m, published_us }) = next else { break };
                let source_epoch = frame["stream_id"].as_str().expect("validated epoch");
                if old_epoch.as_deref() != Some(source_epoch) {
                    old_epoch = Some(source_epoch.to_owned());
                    epoch += 1;
                    sequence = 0;
                    if let Some(bench) = &bench {
                        if let Ok(mut epochs) = bench.epochs.lock() {
                            epochs.insert(id,(format!("web_{id}_{epoch}"),source_epoch.to_owned()));
                        }
                    }
                }
                frame["stream_id"] = json!(format!("web_{id}_{epoch}"));
                frame["sequence"] = json!(sequence);
                if sequence >= 9_007_199_254_740_991 {
                    break;
                }
                sequence += 1;
                if v2 { frame = motion::compose(frame, m); }
                let Ok(state_text) = serde_json::to_string(&frame) else { break };
                if state_text.len() > MAX_MESSAGE {
                    break;
                }
                let text = if timed {
                    let envelope = json!({
                        "transport_version": if v2 { 2 } else { 1 },
                        "clock_id": clock.id,
                        "published_us": published_us,
                        "state": frame,
                    });
                    let Ok(text) = serde_json::to_string(&envelope) else { break };
                    if text.len() > TIMED_MAX { break; }
                    text
                } else {
                    state_text
                };
                if !matches!(
                    tokio::time::timeout(MAX_SEND, socket.send(Message::Text(text.into()))).await,
                    Ok(Ok(()))
                ) {
                    break;
                }
            }
        }
    }
    if let Some(bench) = &bench {
        if let Ok(mut epochs) = bench.epochs.lock() {
            epochs.remove(&id);
        }
    }
    let _ = tokio::time::timeout(MAX_SEND, socket.send(Message::Close(None))).await;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(target_os = "linux")]
    #[test]
    fn host_clock_uses_raw_kernel_time() {
        let reference = || {
            let mut stamp = libc::timespec {
                tv_sec: 0,
                tv_nsec: 0,
            };
            // SAFETY: stamp is valid writable storage.
            assert_eq!(
                unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC_RAW, &mut stamp) },
                0
            );
            Duration::new(stamp.tv_sec as u64, stamp.tv_nsec as u32)
        };
        let before = reference();
        let clock = HostClock::new();
        let after = reference();
        assert!((before..=after).contains(&clock.origin));
        let before = reference();
        let stamp = clock.now_us().unwrap() as u128;
        let after = reference();
        assert!((before - clock.origin).as_micros() <= stamp);
        assert!(stamp <= (after - clock.origin).as_micros());
    }

    #[tokio::test]
    async fn accepted_socket_disables_nagle() {
        use axum::serve::Listener;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let mut listener = listener.tap_io(configure_socket);
        let _client = tokio::net::TcpStream::connect(addr).await.unwrap();
        let (socket, _) = listener.accept().await;
        assert!(socket.nodelay().unwrap());
    }

    #[test]
    fn exact_authority_and_origin() {
        let mut headers = HeaderMap::new();
        assert!(!exactly(&headers, header::ORIGIN, "http://127.0.0.1:8000"));
        headers.insert(header::ORIGIN, "null".parse().unwrap());
        assert!(!exactly(&headers, header::ORIGIN, "http://127.0.0.1:8000"));
        headers.insert(header::ORIGIN, "http://127.0.0.1:8000".parse().unwrap());
        assert!(exactly(&headers, header::ORIGIN, "http://127.0.0.1:8000"));
        headers.append(header::ORIGIN, "http://127.0.0.1:8000".parse().unwrap());
        assert!(!exactly(&headers, header::ORIGIN, "http://127.0.0.1:8000"));
    }
}
