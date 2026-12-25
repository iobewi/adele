//! Loopback-only read-only WebSocket endpoint.
use crate::state::{self, Ingress, MAX_MESSAGE};
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::serve::ListenerExt;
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

/// Ordered bounded distribution: no separate transition queue to overtake
/// newer data. Lagging clients are disconnected, not allowed to delay physics.
#[derive(Clone)]
pub struct Hub {
    tx: broadcast::Sender<Value>,
    ingress: Arc<Mutex<Ingress>>,
}

impl Default for Hub {
    fn default() -> Self {
        state::prepare_schema();
        let (tx, _) = broadcast::channel(CAPACITY);
        Self {
            tx,
            ingress: Arc::new(Mutex::new(Ingress::default())),
        }
    }
}

impl Hub {
    /// Exactly one selected producer. Validation and enqueue happen in the
    /// same order. No socket operation occurs here.
    pub fn publish(&self, frame: Value) -> Result<(), &'static str> {
        let mut ingress = self.ingress.lock().map_err(|_| "ingress poisoned")?;
        ingress.accept(&frame)?;
        let _ = self.tx.send(frame);
        Ok(())
    }

    pub fn publish_json(&self, input: &str) -> Result<(), &'static str> {
        self.publish(state::decode(input)?)
    }

    // Capture and subscribe under the same lock as publication. A newly
    // connected client observes the current state before any later transition.
    fn subscribe_current(
        &self,
    ) -> Result<(Option<Value>, broadcast::Receiver<Value>), &'static str> {
        let ingress = self.ingress.lock().map_err(|_| "ingress poisoned")?;
        Ok((ingress.current().cloned(), self.tx.subscribe()))
    }

    // Repeat only a validated terminal snapshot. Source sequence is not
    // advanced: it belongs to the producer, while stream() assigns wire
    // sequences. Holding ingress prevents an old end overtaking a new epoch.
    fn repeat_terminal(&self) {
        if let Ok(ingress) = self.ingress.lock() {
            if let Some(frame) = ingress.current().filter(|v| v["run_state"] == "ended") {
                let _ = self.tx.send(frame.clone());
            }
        }
    }

    pub fn subscribe(&self) -> broadcast::Receiver<Value> {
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

/// HTTP and WS share the same explicit loopback authority. GUI-03 will
/// replace the small status response with the bundled application.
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
        .route("/api/v1/state", get(upgrade))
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

async fn index(State(s): State<Server>, headers: HeaderMap) -> Response {
    if !exactly(&headers, header::HOST, &s.host) {
        return StatusCode::FORBIDDEN.into_response();
    }
    "Adele GUI-02: read-only state WebSocket".into_response()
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
    ws.max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, current, id))
}

async fn stream(
    mut socket: WebSocket,
    mut rx: broadcast::Receiver<Value>,
    mut current: Option<Value>,
    id: u64,
) {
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
                let Ok(mut frame) = next else { break };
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
                let Ok(text) = serde_json::to_string(&frame) else { break };
                if text.len() > MAX_MESSAGE {
                    break;
                }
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
