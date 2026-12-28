//! Loopback-only read-only WebSocket endpoint.
use crate::motion;
use crate::state::{self, Ingress, OptionalStatus, MAX_MESSAGE};
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::serve::ListenerExt;
use axum::Json;
use axum::{routing::get, Router};
use serde_json::{json, Value};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::broadcast;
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
        }
    }
}

impl Hub {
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
    let server = Server {
        hub,
        origin: format!("http://{host}"),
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
        .with_state(server)
}

fn configure_socket(socket: &mut tokio::net::TcpStream) {
    if let Err(error) = socket.set_nodelay(true) {
        eprintln!("TCP_NODELAY failed: {error}");
    }
}

/// Serve with low-latency TCP and independent terminal heartbeat scheduling.
pub async fn serve(listener: tokio::net::TcpListener, hub: Hub, port: u16) -> std::io::Result<()> {
    let app = router(hub.clone(), port);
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
    ws.protocols([TIMED_PROTOCOL])
        .max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, current, id, clock, false))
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
    ws.protocols([V2_PROTOCOL])
        .max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, current, id, clock, true))
}

async fn stream(
    mut socket: WebSocket,
    mut rx: broadcast::Receiver<Published>,
    mut current: Option<Published>,
    id: u64,
    clock: Arc<HostClock>,
    v2: bool,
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
