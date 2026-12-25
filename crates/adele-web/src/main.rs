//! GUI-02 host. The UI and simulator commands are later stages.
use adele_web::state;
use adele_web::transport::{router, Hub};
use balance_sim::closed_loop::{trial, Fixture};
use balance_sim::control_adapter::CommittedObservation;
use serde_json::{json, Value};
use std::io::{self, BufRead, Read};
use std::net::{Ipv4Addr, SocketAddrV4};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const PERIOD_NS: u64 = 16_666_667;

fn emit(hub: &Hub, frame: &mut Value, sequence: &mut u64) -> Result<(), &'static str> {
    frame["sequence"] = json!(*sequence);
    hub.publish(frame.clone())?;
    *sequence += 1;
    Ok(())
}

fn heartbeat(hub: &Hub, mut frame: Value, mut sequence: u64) {
    if frame["run_state"] != "ended" {
        return;
    }
    loop {
        thread::sleep(Duration::from_millis(200));
        if emit(hub, &mut frame, &mut sequence).is_err() {
            return;
        }
    }
}

fn simulation(hub: Hub, fixture: Fixture) {
    let last = Arc::new(Mutex::new(None::<Value>));
    let out = last.clone();
    let destination = hub.clone();
    let wall = Instant::now();
    let mut previous_transition = None;
    let mut next_ns = 0;
    let mut sequence = 0;
    let mut failed = false;
    let observer = Box::new(move |sample: CommittedObservation| {
        if failed {
            return;
        }
        // Check for a transition at every actual boundary, including the
        // suppressed-callback case. Periodic messages select committed
        // source events; host pacing never changes a simulation timestamp.
        let key = (
            sample.ended,
            sample.armed,
            sample.fault,
            sample.attitude.state,
            sample.attitude.fault,
            sample.attitude.reference_ready,
            sample.attitude.gyro_only_budget_available,
        );
        if Some(key) == previous_transition && sample.time_ns < next_ns {
            return;
        }
        let target = wall + Duration::from_nanos(sample.time_ns);
        if let Some(wait) = target.checked_duration_since(Instant::now()) {
            thread::sleep(wait);
        }
        next_ns = sample.time_ns.saturating_add(PERIOD_NS);
        previous_transition = Some(key);
        let mut frame = state::project(sample);
        if let Err(error) = emit(&destination, &mut frame, &mut sequence) {
            eprintln!("telemetry rejected: {error}");
            failed = true;
        } else if let Ok(mut saved) = out.lock() {
            *saved = Some(frame);
        }
    });
    let outcome = trial::run_observed(fixture, 1500, 1, 60_000_000_000, observer);
    let Some(mut frame) = last.lock().ok().and_then(|mut v| v.take()) else {
        return;
    };
    let mut sequence = frame["sequence"].as_u64().unwrap_or(0) + 1;
    if let Err(error) = outcome {
        eprintln!("simulation stopped: {error}");
        if frame["run_state"] != "ended" {
            frame["run_state"] = json!("ended");
            frame["end_reason"] = json!("source_error");
            if frame["operation"]["state"] != "inhibited" {
                frame["operation"] = json!({"state":"unknown","stop_reason":null});
            }
            if emit(&hub, &mut frame, &mut sequence).is_err() {
                return;
            }
        }
    }
    heartbeat(&hub, frame, sequence);
}

// Trusted local producer stub/adapter: stdin JSON Lines, not a network
// control path. No hardware access or source identity inferred from pose.
fn real_ingress(hub: Hub) {
    let stdin = io::stdin();
    let mut last = None;
    let mut input = stdin.lock();
    loop {
        let mut bytes = Vec::new();
        let Ok(n) = (&mut input)
            .take((state::MAX_MESSAGE + 2) as u64)
            .read_until(b'\n', &mut bytes)
        else {
            break;
        };
        if n == 0 {
            break;
        }
        if bytes.last() == Some(&b'\n') {
            bytes.pop();
            if bytes.last() == Some(&b'\r') {
                bytes.pop();
            }
        }
        if bytes.len() > state::MAX_MESSAGE {
            eprintln!("oversized ingress frame; input closed");
            break;
        }
        let Ok(line) = std::str::from_utf8(&bytes) else {
            eprintln!("invalid ingress UTF-8");
            continue;
        };
        let Ok(frame) = state::decode(line) else {
            eprintln!("invalid ingress frame");
            continue;
        };
        if frame["source_kind"] != "real" {
            eprintln!("wrong ingress source");
            continue;
        }
        if let Err(error) = hub.publish(frame.clone()) {
            eprintln!("ingress rejected: {error}");
            continue;
        }
        last = Some(frame);
    }
    if let Some(frame) = last {
        let sequence = frame["sequence"].as_u64().unwrap_or(0) + 1;
        heartbeat(&hub, frame, sequence);
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let mode = args.first().map_or("f6", String::as_str);
    let port = args.get(1).map_or(Ok(8080), |p| p.parse::<u16>())?;
    if !matches!(mode, "f1" | "f6" | "stdin") || args.len() > 2 || port == 0 {
        return Err("usage: adele-web [f1|f6|stdin] [port]".into());
    }
    let listener =
        tokio::net::TcpListener::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port)).await?;
    let hub = Hub::default();
    let destination = hub.clone();
    let selected = mode.to_owned();
    thread::spawn(move || {
        if selected == "stdin" {
            real_ingress(destination);
        } else {
            let fixture = if selected == "f1" {
                Fixture::IdealF1
            } else {
                Fixture::DynamicF6
            };
            simulation(destination, fixture);
        }
    });
    println!("http://127.0.0.1:{port} (mode {mode}, read-only)");
    axum::serve(listener, router(hub, port)).await?;
    Ok(())
}
