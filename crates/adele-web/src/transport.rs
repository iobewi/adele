//! Loopback-only read-only WebSocket endpoint.
use crate::state::{self, Ingress, MAX_MESSAGE};
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::{routing::get, Router};
use serde_json::{json, Value};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::broadcast;

const CAPACITY: usize = 32;
const MAX_SEND: Duration = Duration::from_millis(50);

/// Ordered bounded distribution: no separate transition queue to overtake
/// newer data. Lagging clients are disconnected, not allowed to delay physics.
#[derive(Clone)]
pub struct Hub {
    tx: broadcast::Sender<Value>,
    ingress: Arc<Mutex<Ingress>>,
}

impl Default for Hub {
    fn default() -> Self {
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
    let rx = s.hub.subscribe();
    ws.max_message_size(MAX_MESSAGE)
        .max_frame_size(MAX_MESSAGE)
        .on_upgrade(move |socket| stream(socket, rx, id))
}

async fn stream(mut socket: WebSocket, mut rx: broadcast::Receiver<Value>, id: u64) {
    let mut old_epoch = None;
    let mut epoch = 0_u64;
    let mut sequence = 0_u64;
    loop {
        tokio::select! {
            incoming = socket.recv() => {
                match incoming {
                    Some(Ok(Message::Ping(_) | Message::Pong(_))) => {}
                    // No application client message is supported.
                    _ => break,
                }
            }
            next = rx.recv() => {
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
