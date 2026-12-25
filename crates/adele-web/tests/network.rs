use adele_web::transport::{router, Hub};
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
        axum::serve(listener, router(Hub::default(), port))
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
    let app = router(hub.clone(), port);
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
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
