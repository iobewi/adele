use adele_web::transport::Hub;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};

async fn upgrade(port: u16, origin: &str, host: &str) -> String {
    let mut socket = TcpStream::connect(("127.0.0.1", port)).await.unwrap();
    let request = format!(
        "GET /api/v1/state HTTP/1.1\r\nHost: {host}\r\nOrigin: {origin}\r\nConnection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"
    );
    socket.write_all(request.as_bytes()).await.unwrap();
    let mut result = Vec::new();
    tokio::time::timeout(std::time::Duration::from_secs(2), async {
        while !result.ends_with(b"\r\n\r\n") {
            result.push(socket.read_u8().await.unwrap());
            assert!(result.len() < 4096);
        }
    })
    .await
    .unwrap();
    String::from_utf8(result).unwrap()
}

#[tokio::test]
async fn local_upgrade_requires_exact_host_and_origin() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, Hub::default(), port)
            .await
            .unwrap();
    });
    let host = format!("127.0.0.1:{port}");
    let origin = format!("http://{host}");
    assert!(upgrade(port, "null", &host)
        .await
        .starts_with("HTTP/1.1 403"));
    assert!(upgrade(port, &origin, "localhost")
        .await
        .starts_with("HTTP/1.1 403"));
    assert!(upgrade(port, &origin, &host)
        .await
        .starts_with("HTTP/1.1 101"));
}

#[tokio::test]
async fn websocket_order_epochs_and_read_only() {
    use futures_util::{SinkExt, StreamExt};
    use serde_json::{json, Value};
    use tokio_tungstenite::tungstenite::client::IntoClientRequest;
    use tokio_tungstenite::tungstenite::Message;

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });
    let mut request = format!("ws://127.0.0.1:{port}/api/v1/state")
        .into_client_request()
        .unwrap();
    request.headers_mut().insert(
        "origin",
        format!("http://127.0.0.1:{port}").parse().unwrap(),
    );
    let (mut client, _) = tokio_tungstenite::connect_async(request).await.unwrap();
    let doc = include_str!("../../../docs/gui-design.md");
    let example = doc
        .split("```json\n")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();
    let mut frame: Value = serde_json::from_str(example).unwrap();
    for i in 0..3 {
        frame["sequence"] = json!(i);
        frame["time_us"] = json!(1_000_000 + i * 100);
        if i == 1 {
            frame["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
        }
        hub.publish(frame.clone()).unwrap();
    }
    let mut first_epoch = Value::Null;
    for i in 0..3 {
        let msg = tokio::time::timeout(std::time::Duration::from_secs(2), client.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        let received: Value = serde_json::from_str(msg.to_text().unwrap()).unwrap();
        assert_eq!(received["sequence"], i);
        assert_eq!(received["time_us"], 1_000_000 + i * 100);
        if i == 0 {
            first_epoch = received["stream_id"].clone();
        }
        assert_eq!(first_epoch, received["stream_id"]);
        if i >= 1 {
            assert_eq!(received["operation"]["stop_reason"], "watchdog");
        }
    }
    frame["stream_id"] = json!("producer2");
    frame["sequence"] = json!(0);
    hub.publish(frame).unwrap();
    let msg = tokio::time::timeout(std::time::Duration::from_secs(2), client.next())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    let received: Value = serde_json::from_str(msg.to_text().unwrap()).unwrap();
    assert_ne!(received["stream_id"], first_epoch);
    assert_eq!(received["sequence"], 0);
    client.send(Message::Text("{}".into())).await.unwrap();
    let response = tokio::time::timeout(std::time::Duration::from_secs(2), client.next())
        .await
        .unwrap();
    assert!(matches!(response, Some(Ok(Message::Close(_))) | None));
}

use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::time::Duration;
use tokio_tungstenite::tungstenite::{client::IntoClientRequest, Message};

type Client = tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<TcpStream>>;

async fn connect(port: u16) -> Client {
    let mut request = format!("ws://127.0.0.1:{port}/api/v1/state")
        .into_client_request()
        .unwrap();
    request.headers_mut().insert(
        "origin",
        format!("http://127.0.0.1:{port}").parse().unwrap(),
    );
    tokio_tungstenite::connect_async(request).await.unwrap().0
}

fn example() -> Value {
    serde_json::from_str(
        include_str!("../../../docs/gui-design.md")
            .split("```json\n")
            .nth(1)
            .unwrap()
            .split("```")
            .next()
            .unwrap(),
    )
    .unwrap()
}

async fn next_state(client: &mut Client) -> Value {
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            match client.next().await.unwrap().unwrap() {
                Message::Text(text) => return serde_json::from_str(&text).unwrap(),
                Message::Ping(_) => client.flush().await.unwrap(),
                other => panic!("unexpected frame: {other:?}"),
            }
        }
    })
    .await
    .expect("state delivery")
}

#[tokio::test]
async fn missed_pong_closes_only_the_unresponsive_client() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });

    let mut slow = connect(port).await;
    let mut healthy = connect(port).await;
    // Do not poll the slow socket, so no automatic Pong can be generated.
    // Send unrelated Pongs periodically; they must never clear the challenge.
    let start = tokio::time::Instant::now();
    for i in 0..15 {
        let mut frame = example();
        frame["sequence"] = json!(i);
        frame["time_us"] = json!(1_000_000 + i * 100);
        hub.publish(frame).unwrap();
        assert_eq!(next_state(&mut healthy).await["sequence"], i);
        if i < 7 {
            slow.send(Message::Pong(vec![0xff; 8].into()))
                .await
                .unwrap();
        }
        tokio::time::sleep(Duration::from_millis(70)).await;
    }
    assert!(start.elapsed() >= Duration::from_millis(1000));
    // The OS had room for all frames, so queue lag cannot be the reason.
    // Consume pending messages only *after* the challenge has expired.
    let received = tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            match slow.next().await {
                Some(Ok(Message::Close(_))) | None => break true,
                Some(Err(_)) => break true,
                _ => {}
            }
        }
    })
    .await;
    assert_eq!(received, Ok(true));
    let mut frame = example();
    frame["sequence"] = json!(15);
    frame["time_us"] = json!(1_001_500);
    hub.publish(frame).unwrap();
    assert_eq!(next_state(&mut healthy).await["sequence"], 15);
}

#[tokio::test]
async fn terminal_heartbeat_preserves_state_and_does_not_consume_producer_sequence() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });
    let mut client = connect(port).await;
    let mut frame = example();
    frame["source_kind"] = json!("real");
    frame["operation"] = json!({"state":"inhibited","stop_reason":"external_inhibit"});
    frame["run_state"] = json!("ended");
    frame["end_reason"] = json!("protection");
    hub.publish(frame.clone()).unwrap();
    let first = next_state(&mut client).await;
    for i in 1..=4 {
        let next = tokio::time::timeout(Duration::from_millis(250), next_state(&mut client))
            .await
            .expect("terminal heartbeat interval");
        let mut expected = first.clone();
        expected["sequence"] = json!(i);
        assert_eq!(next, expected);
    }
    let mut newcomer = connect(port).await;
    let current = next_state(&mut newcomer).await;
    assert_eq!(current["sequence"], 0);
    assert_ne!(current["stream_id"], first["stream_id"]);
    assert_eq!(current["end_reason"], "protection");
    assert_eq!(current["time_us"], first["time_us"]);

    // Heartbeats must not use the producer's next sequence; new input is
    // still accepted, and a new running epoch stops the terminal heartbeat.
    frame["sequence"] = json!(1);
    hub.publish(frame).unwrap();
    let mut running = example();
    running["source_kind"] = json!("real");
    running["stream_id"] = json!("next_session");
    hub.publish(running).unwrap();
    loop {
        if next_state(&mut newcomer).await["run_state"] == "running" {
            break;
        }
    }
    // A reconnect while the source is quiet must immediately get the last
    // running state, not wait for a fresh producer update.
    let mut reconnect = connect(port).await;
    let last = next_state(&mut reconnect).await;
    assert_eq!(last["sequence"], 0);
    assert_eq!(last["run_state"], "running");
    assert_eq!(last["time_us"], 1_000_000);
    // A real source can remain quiet; control pings are not data heartbeats.
    let quiet = tokio::time::timeout(Duration::from_millis(650), async {
        loop {
            match newcomer.next().await.unwrap().unwrap() {
                Message::Text(_) => panic!("fabricated running heartbeat"),
                Message::Ping(_) => newcomer.flush().await.unwrap(),
                other => panic!("unexpected frame: {other:?}"),
            }
        }
    })
    .await;
    assert!(quiet.is_err());
}

#[tokio::test]
async fn stdin_terminal_with_open_pipe_is_kept_alive() {
    use std::io::Write;
    use std::process::{Child, Command, Stdio};

    struct ServerProcess(Child);
    impl Drop for ServerProcess {
        fn drop(&mut self) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    drop(listener);
    let mut process = ServerProcess(
        Command::new(env!("CARGO_BIN_EXE_adele-web"))
            .args(["stdin", &port.to_string()])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .spawn()
            .unwrap(),
    );
    let mut client = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let mut request = format!("ws://127.0.0.1:{port}/api/v1/state")
                .into_client_request()
                .unwrap();
            request.headers_mut().insert(
                "origin",
                format!("http://127.0.0.1:{port}").parse().unwrap(),
            );
            if let Ok((client, _)) = tokio_tungstenite::connect_async(request).await {
                break client;
            }
            assert!(process.0.try_wait().unwrap().is_none());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .unwrap();

    let mut frame = example();
    frame["source_kind"] = json!("real");
    frame["run_state"] = json!("ended");
    frame["end_reason"] = json!("protection");
    frame["operation"] = json!({"state":"inhibited","stop_reason":"external_inhibit"});
    let input = process.0.stdin.as_mut().unwrap();
    writeln!(input, "{frame}").unwrap();
    input.flush().unwrap();

    let first = next_state(&mut client).await;
    assert_eq!(first["end_reason"], "protection");
    // Keep stdin open across several heartbeat intervals (and beyond 500 ms).
    for i in 1..=4 {
        let next = tokio::time::timeout(Duration::from_millis(250), next_state(&mut client))
            .await
            .expect("terminal heartbeat interval");
        let mut expected = first.clone();
        expected["sequence"] = json!(i);
        assert_eq!(next, expected);
    }
    assert!(process.0.try_wait().unwrap().is_none());
    let mut newcomer = connect(port).await;
    let current = next_state(&mut newcomer).await;
    assert_eq!(current["end_reason"], "protection");
    assert_eq!(current["time_us"], first["time_us"]);
    assert_eq!(current["sequence"], 0);
}

async fn get_local(port: u16, path: &str, host: &str) -> String {
    let mut socket = TcpStream::connect(("127.0.0.1", port)).await.unwrap();
    socket
        .write_all(
            format!("GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n").as_bytes(),
        )
        .await
        .unwrap();
    let mut result = String::new();
    tokio::time::timeout(Duration::from_secs(2), socket.read_to_string(&mut result))
        .await
        .unwrap()
        .unwrap();
    result
}

#[tokio::test]
async fn timed_transport_keeps_original_publication_stamp_and_legacy_state() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });

    let mut subscriber = hub.subscribe();
    let mut frame = example();
    hub.publish(frame.clone()).unwrap();
    let committed = subscriber.recv().await.unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;

    let mut request = format!("ws://127.0.0.1:{port}/api/v1/state")
        .into_client_request()
        .unwrap();
    request.headers_mut().insert(
        "origin",
        format!("http://127.0.0.1:{port}").parse().unwrap(),
    );
    request
        .headers_mut()
        .insert("sec-websocket-protocol", "adele-timed-v1".parse().unwrap());
    let (mut client, response) = tokio_tungstenite::connect_async(request).await.unwrap();
    assert_eq!(
        response.headers()["sec-websocket-protocol"],
        "adele-timed-v1"
    );
    let timed = next_state(&mut client).await;
    assert_eq!(timed["transport_version"], 1);
    assert_eq!(timed["published_us"], committed.published_us);
    assert_eq!(timed["state"]["sequence"], 0);
    assert_eq!(timed["state"]["time_us"], frame["time_us"]);
    let mut expected = frame.clone();
    expected["stream_id"] = timed["state"]["stream_id"].clone();
    assert_eq!(timed["state"], expected);

    let host = format!("127.0.0.1:{port}");
    let response = get_local(port, "/api/v1/clock", &host).await;
    assert!(response.starts_with("HTTP/1.1 200"));
    assert!(response
        .to_ascii_lowercase()
        .contains("cache-control: no-store"));
    let clock: Value = serde_json::from_str(response.split("\r\n\r\n").nth(1).unwrap()).unwrap();
    assert_eq!(clock["clock_id"], timed["clock_id"]);
    assert!(clock["host_time_us"].as_u64().unwrap() >= committed.published_us + 60_000);

    frame["sequence"] = json!(1);
    frame["time_us"] = json!(1_000_100);
    hub.publish(frame).unwrap();
    let next = next_state(&mut client).await;
    assert_eq!(next["state"]["sequence"], 1);
    assert!(next["published_us"].as_u64() > timed["published_us"].as_u64());
    assert_eq!(next["clock_id"], timed["clock_id"]);
    assert!(get_local(port, "/api/v1/clock", "localhost")
        .await
        .starts_with("HTTP/1.1 403"));
    let index = get_local(port, "/", &host).await;
    assert!(index.contains("State observer"));
    assert!(index
        .to_ascii_lowercase()
        .contains("content-security-policy"));
    assert!(get_local(port, "/assets/app.js", "localhost")
        .await
        .starts_with("HTTP/1.1 403"));
}

#[tokio::test]
async fn cad_assets_are_read_only_same_host_and_binary_exact() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, Hub::default(), port)
            .await
            .unwrap()
    });
    let host = format!("127.0.0.1:{port}");
    for path in ["/model", "/assets/model.js", "/assets/adele.glb"] {
        assert!(get_local(port, path, "localhost")
            .await
            .starts_with("HTTP/1.1 403"));
    }
    assert!(get_local(port, "/model", &host)
        .await
        .contains("CAD inspection"));
    let mut socket = TcpStream::connect(("127.0.0.1", port)).await.unwrap();
    socket
        .write_all(
            format!("GET /assets/adele.glb HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n")
                .as_bytes(),
        )
        .await
        .unwrap();
    let mut bytes = Vec::new();
    tokio::time::timeout(Duration::from_secs(3), socket.read_to_end(&mut bytes))
        .await
        .unwrap()
        .unwrap();
    let split = bytes.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    let headers = std::str::from_utf8(&bytes[..split])
        .unwrap()
        .to_ascii_lowercase();
    assert!(headers.starts_with("http/1.1 200"));
    assert!(headers.contains("content-type: model/gltf-binary"));
    assert!(headers.contains("x-content-type-options: nosniff"));
    assert!(headers.contains("cache-control: no-store"));
    assert_eq!(
        &bytes[split + 4..],
        include_bytes!("../web/public/models/adele.glb")
    );
}

#[tokio::test]
async fn timed_terminal_heartbeat_advances_host_stamp_only() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });

    let mut request = format!("ws://127.0.0.1:{port}/api/v1/state")
        .into_client_request()
        .unwrap();
    request.headers_mut().insert(
        "origin",
        format!("http://127.0.0.1:{port}").parse().unwrap(),
    );
    request
        .headers_mut()
        .insert("sec-websocket-protocol", "adele-timed-v1".parse().unwrap());
    let (mut client, _) = tokio_tungstenite::connect_async(request).await.unwrap();
    let mut f = example();
    f["run_state"] = json!("ended");
    f["end_reason"] = json!("protection");
    f["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
    hub.publish(f).unwrap();

    let first = next_state(&mut client).await;
    let next = next_state(&mut client).await;
    let mut expected = first["state"].clone();
    expected["sequence"] = json!(1);
    assert_eq!(next["state"], expected);
    assert!(next["published_us"].as_u64() > first["published_us"].as_u64());
    assert_eq!(next["clock_id"], first["clock_id"]);
}

#[tokio::test]
async fn v2_is_explicit_and_v1_payload_stays_compatible() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let hub = Hub::default();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap();
    });
    let request = || {
        let mut r = format!("ws://127.0.0.1:{port}/api/v2/state")
            .into_client_request()
            .unwrap();
        r.headers_mut().insert(
            "origin",
            format!("http://127.0.0.1:{port}").parse().unwrap(),
        );
        r
    };
    assert!(tokio_tungstenite::connect_async(request()).await.is_err());
    let mut r = request();
    r.headers_mut()
        .insert("sec-websocket-protocol", "adele-timed-v2".parse().unwrap());
    for (origin, protocol) in [
        ("null", "adele-timed-v2"),
        ("http://other", "adele-timed-v2"),
        ("", "adele-timed-v2"),
        ("", "adele-timed-v1"),
    ] {
        let mut bad = request();
        if !origin.is_empty() {
            bad.headers_mut().insert("origin", origin.parse().unwrap());
        }
        if origin.is_empty() && protocol == "adele-timed-v2" {
            bad.headers_mut().remove("origin");
        }
        bad.headers_mut()
            .insert("sec-websocket-protocol", protocol.parse().unwrap());
        assert!(tokio_tungstenite::connect_async(bad).await.is_err());
    }
    let (mut v2, response) = tokio_tungstenite::connect_async(r).await.unwrap();
    assert_eq!(
        response.headers()["sec-websocket-protocol"],
        "adele-timed-v2"
    );
    let mut legacy = format!("ws://127.0.0.1:{port}/api/v1/state")
        .into_client_request()
        .unwrap();
    legacy.headers_mut().insert(
        "origin",
        format!("http://127.0.0.1:{port}").parse().unwrap(),
    );
    legacy
        .headers_mut()
        .insert("sec-websocket-protocol", "adele-timed-v1".parse().unwrap());
    let mut v1 = tokio_tungstenite::connect_async(legacy).await.unwrap().0;
    hub.publish(example()).unwrap();
    let a: Value =
        serde_json::from_str(v1.next().await.unwrap().unwrap().to_text().unwrap()).unwrap();
    let b: Value =
        serde_json::from_str(v2.next().await.unwrap().unwrap().to_text().unwrap()).unwrap();
    assert_eq!(a["transport_version"], 1);
    assert_eq!(b["transport_version"], 2);
    adele_web::motion::validate(&b["state"]).unwrap();
    let mut base = b["state"].clone();
    base.as_object_mut().unwrap().remove("motion");
    base["version"] = json!(1);
    base["stream_id"] = a["state"]["stream_id"].clone();
    assert_eq!(a["state"], base);
}

#[test]
fn unconfigured_source_uses_optional_wheel_status_and_precedence() {
    let hub = Hub::default();
    let mut rx = hub.subscribe();
    let mut f = example();
    f["source_kind"] = json!("real");
    f["wheels"] = json!({"sample_time_us":999000,
        "left":{"emitted_steps":0,"radius_um":50000,"steps_per_revolution":3200},
        "right":{"emitted_steps":0,"radius_um":50000,"steps_per_revolution":3200},"track_width_um":250000});
    let publish = |f: &Value,
                   rx: &mut tokio::sync::broadcast::Receiver<adele_web::transport::Published>,
                   reason: &str| {
        hub.publish(f.clone()).unwrap();
        let m = rx.try_recv().unwrap().motion;
        assert_eq!(m["reason"], reason);
    };
    publish(&f, &mut rx, "configuration_missing");
    f["sequence"] = json!(1);
    f["wheels"]["sample_time_us"] = json!(1000001);
    publish(&f, &mut rx, "wheels_unavailable");
    f["sequence"] = json!(2);
    f["wheels"]["sample_time_us"] = json!(998999);
    publish(&f, &mut rx, "wheels_unavailable");
    f["sequence"] = json!(3);
    f["wheels"]["sample_time_us"] = json!(999001);
    f["wheels"]["track_width_um"] = json!(227000);
    publish(&f, &mut rx, "wheels_unavailable");
    f["sequence"] = json!(4);
    f["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
    publish(&f, &mut rx, "inhibited");
    f["stream_id"] = json!("next");
    f["sequence"] = json!(0);
    f["operation"] = json!({"state":"armed","stop_reason":null});
    publish(&f, &mut rx, "configuration_missing");
}

async fn bench_post(port: u16, origin: &str, body: &Value) -> String {
    let mut socket = TcpStream::connect(("127.0.0.1", port)).await.unwrap();
    let body = body.to_string();
    socket.write_all(format!(
        "POST /api/bench HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nOrigin: {origin}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",body.len()
    ).as_bytes()).await.unwrap();
    let mut result = String::new();
    tokio::time::timeout(Duration::from_secs(3), socket.read_to_string(&mut result))
        .await
        .unwrap()
        .unwrap();
    result
}

#[tokio::test]
async fn navigation_requires_token_origin_active_wire_epoch_and_simulation() {
    use adele_web::transport::BenchAction;
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let origin = format!("http://127.0.0.1:{port}");
    let (hub, rx, token) = Hub::bench();
    let mut state = example();
    hub.publish(state.clone()).unwrap();
    let server = hub.clone();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, server, port)
            .await
            .unwrap()
    });
    let mut client = connect(port).await;
    let wire = next_state(&mut client).await;
    let mut request = json!({"token":token,"stream_id":wire["stream_id"],"command":{"action":"drive","speed_mm_s":100,"begin":true}});
    assert!(bench_post(port, "http://other", &request)
        .await
        .starts_with("HTTP/1.1 403"));
    let mut wrong = request.clone();
    wrong["token"] = json!("bad");
    assert!(bench_post(port, &origin, &wrong)
        .await
        .starts_with("HTTP/1.1 403"));
    wrong = request.clone();
    wrong["stream_id"] = json!("old");
    assert!(bench_post(port, &origin, &wrong)
        .await
        .starts_with("HTTP/1.1 409"));
    wrong = request.clone();
    wrong["command"]["speed_mm_s"] = json!(301);
    assert!(bench_post(port, &origin, &wrong)
        .await
        .starts_with("HTTP/1.1 400"));
    assert!(rx.try_recv().is_err());
    wrong["command"] = json!({"action":"push","force_mn":5000});
    assert!(bench_post(port, &origin, &wrong)
        .await
        .starts_with("HTTP/1.1 400"));
    assert!(rx.try_recv().is_err());
    let mut second = connect(port).await;
    let second_wire = next_state(&mut second).await;
    let stop =
        json!({"token":token,"stream_id":second_wire["stream_id"],"command":{"action":"stop"}});
    assert_ne!(second_wire["stream_id"], wire["stream_id"]);
    let worker = std::thread::spawn(move || {
        let r = rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(
            r.action,
            BenchAction::Drive {
                speed_mm_s: 100,
                begin: true
            }
        );
        r.reply.send(json!({"applied":true})).unwrap();
        let r = rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(r.action, BenchAction::Stop);
        r.reply.send(json!({"applied":true})).unwrap();
    });
    let accepted = bench_post(port, &origin, &request).await;
    assert!(accepted.starts_with("HTTP/1.1 200"), "{accepted}");
    assert!(accepted.contains("\"applied\":true"));
    assert!(bench_post(port, &origin, &stop)
        .await
        .contains("\"applied\":true"));
    worker.join().unwrap();
    state["sequence"] = json!(1);
    state["run_state"] = json!("ended");
    state["end_reason"] = json!("completed");
    hub.publish(state).unwrap();
    assert!(bench_post(port, &origin, &request)
        .await
        .starts_with("HTTP/1.1 409"));
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move {
        adele_web::transport::serve(listener, Hub::default(), port)
            .await
            .unwrap()
    });
    request["token"] = json!("anything");
    assert!(
        bench_post(port, &format!("http://127.0.0.1:{port}"), &request)
            .await
            .starts_with("HTTP/1.1 404")
    );
}
