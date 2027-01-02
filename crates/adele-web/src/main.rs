//! GUI-02 host. The UI and simulator commands are later stages.
use adele_web::transport::{serve, serve_https_proxy, BenchAction, BenchRequest, Hub};
use adele_web::{motion, state};
use balance_sim::closed_loop::{trial, Fixture};
use balance_sim::control_adapter::CommittedObservation;
use serde_json::{json, Value};
use std::io::{self, BufRead, Read};
use std::net::{Ipv4Addr, SocketAddrV4};
use std::num::NonZeroU64;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const PERIOD_NS: u64 = 16_666_667;

const LEASE_NS: u64 = 250_000_000;
const LEASE: Duration = Duration::from_nanos(LEASE_NS);

type DriveLease = Option<(String, i32, u64, Instant)>;

// Only a fresh input may acquire an idle lease. Renewals cannot resurrect
// a drive after STOP (including STOP from a different client).
fn drive_allowed(drive: &DriveLease, wire: &str, speed: i32, begin: bool) -> bool {
    match drive {
        Some((owner, _, _, _)) => owner == wire,
        None => speed == 0 || begin,
    }
}

fn simulation(
    hub: Hub,
    fixture: Fixture,
    epoch: &str,
    bench: Option<&std::sync::mpsc::Receiver<BenchRequest>>,
) {
    let last = Arc::new(Mutex::new(None::<Value>));
    let out = last.clone();
    let destination = hub.clone();
    let wall = Instant::now();
    let mut previous_transition = None;
    let mut previous_observation = None;
    let rates = (fixture == Fixture::DynamicF6)
        .then(|| [NonZeroU64::new(balance_sim::closed_loop::MAX_STEPS_S as u64).unwrap(); 2]);
    let mut motion = motion::MotionProducer::new(rates).expect("fixture rates");
    let mut source_sequence = 0_u64;
    let mut next_ns = 0;
    let mut sequence = 0;
    let mut failed = false;
    let stream = epoch.to_owned();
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
        let publish = Some(key) != previous_transition || sample.time_ns >= next_ns;
        let observed = (key, sample.attitude.sample_time, sample.wheels);
        if !publish && Some(observed) == previous_observation {
            return;
        }
        previous_observation = Some(observed);
        let mut frame = state::project(sample);
        frame["stream_id"] = json!(stream);
        frame["sequence"] = json!(source_sequence);
        source_sequence += 1;
        let estimate = match motion.observe(&frame) {
            Ok(m) => m,
            Err(error) => {
                eprintln!("motion rejected: {error}");
                return;
            }
        };
        if !publish {
            return;
        }
        let target = wall + Duration::from_nanos(sample.time_ns);
        if let Some(wait) = target.checked_duration_since(Instant::now()) {
            thread::sleep(wait);
        }
        next_ns = sample.time_ns.saturating_add(PERIOD_NS);
        previous_transition = Some(key);
        frame["sequence"] = json!(sequence);
        if let Err(error) = destination.publish_motion(frame.clone(), estimate) {
            eprintln!("telemetry rejected: {error}");
            failed = true;
        } else if let Ok(mut saved) = out.lock() {
            sequence += 1;
            *saved = Some(frame);
        }
    });
    let outcome = if let Some(bench) = bench {
        let mut drive: DriveLease = None;
        trial::run_bench(1500, 1, 60_000_000_000, observer, |at, can_push| {
            if drive
                .as_ref()
                .is_some_and(|(_, _, deadline, wall)| at >= *deadline || Instant::now() >= *wall)
            {
                drive = None;
            }
            let mut input = trial::BenchInput::default();
            if let Ok(request) = bench.try_recv() {
                if !request.reply.is_closed()
                    && request.received.elapsed() < LEASE
                    && request.stream_id == epoch
                {
                    match request.action {
                        BenchAction::Drive {speed_mm_s, begin} if drive_allowed(&drive, &request.wire_id, speed_mm_s, begin) => {
                            if request.reply.send(json!({"applied":true,"source_time_ns":at,"speed_mm_s":speed_mm_s})).is_ok() {
                                drive = (speed_mm_s!=0).then(|| (request.wire_id,speed_mm_s,at+LEASE_NS,request.received+LEASE));
                            }
                        }
                        BenchAction::Stop => {
                            if request.reply.send(json!({"applied":true,"source_time_ns":at,"speed_mm_s":0})).is_ok() {
                                drive = None;
                                input.brake = true;
                            }
                        }
                        BenchAction::Push {force_mn} if can_push => {
                            if request.reply.send(json!({"applied":true,"source_time_ns":at,"force_mn":force_mn,"duration_ns":trial::BENCH_PULSE_NS})).is_ok() {
                                input.push_mn=Some(force_mn);
                            }
                        }
                        _ => { let _=request.reply.send(json!({"applied":false})); }
                    }
                }
            }
            input.speed_mm_s = drive.as_ref().map_or(0, |(_, speed, _, _)| *speed);
            input
        })
    } else {
        trial::run_observed(fixture, 1500, 1, 60_000_000_000, observer)
    };
    let Some(mut frame) = last.lock().ok().and_then(|mut v| v.take()) else {
        return;
    };
    let sequence = frame["sequence"].as_u64().unwrap_or(0) + 1;
    if let Err(error) = outcome {
        eprintln!("simulation stopped: {error}");
        if frame["run_state"] != "ended" {
            frame["run_state"] = json!("ended");
            frame["end_reason"] = json!("source_error");
            if frame["operation"]["state"] != "inhibited" {
                frame["operation"] = json!({"state":"unknown","stop_reason":null});
            }
            frame["sequence"] = json!(sequence);
            let mut m = motion::unconfigured(&frame, state::OptionalStatus::Absent);
            if let Some(r) = rates {
                m["max_steps_per_s"] = json!({"left":r[0].get(),"right":r[1].get()});
            }
            let _ = hub.publish_motion(frame, m);
        }
    }
}

fn bench_loop(hub: Hub, receiver: std::sync::mpsc::Receiver<BenchRequest>) {
    let mut counter = 0_u64;
    loop {
        let epoch = format!("bench_{counter}");
        simulation(hub.clone(), Fixture::DynamicF6, &epoch, Some(&receiver));
        loop {
            let Ok(request) = receiver.recv() else {
                return;
            };
            if request.reply.is_closed() || request.received.elapsed() >= LEASE {
                continue;
            }
            if request.stream_id == epoch && request.action == BenchAction::Restart {
                if request
                    .reply
                    .send(json!({"applied":true,"stream_id":format!("bench_{}",counter+1)}))
                    .is_ok()
                {
                    counter += 1;
                    break;
                }
            } else {
                let _ = request.reply.send(json!({"applied":false}));
            }
        }
    }
}

// Trusted local producer stub/adapter: stdin JSON Lines, not a network
// control path. No hardware access or source identity inferred from pose.
fn real_ingress(hub: Hub) {
    let stdin = io::stdin();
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
        if let Err(error) = hub.publish(frame) {
            eprintln!("ingress rejected: {error}");
            continue;
        }
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let mode = args.first().map_or("f6", String::as_str);
    let port = args.get(1).map_or(Ok(8080), |p| p.parse::<u16>())?;
    if !matches!(mode, "f1" | "f6" | "stdin" | "bench") || args.len() > 2 || port == 0 {
        return Err("usage: adele-web [f1|f6|stdin|bench] [port]".into());
    }
    let listener =
        tokio::net::TcpListener::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port)).await?;
    let proxy_origin = std::env::var("ADELE_BENCH_HTTPS_ORIGIN").ok();
    if proxy_origin.is_some() && mode != "bench" {
        return Err("HTTPS proxy option only valid for bench".into());
    }
    let (hub, bench) = if mode == "bench" {
        let (hub, rx, token) = Hub::bench();
        if proxy_origin.is_some() {
            println!("Bench pairing token: {token}");
        }
        (hub, Some(rx))
    } else {
        (Hub::default(), None)
    };
    let destination = hub.clone();
    let selected = mode.to_owned();
    thread::spawn(move || {
        if let Some(receiver) = bench {
            bench_loop(destination, receiver);
        } else if selected == "stdin" {
            real_ingress(destination);
        } else {
            let fixture = if selected == "f1" {
                Fixture::IdealF1
            } else {
                Fixture::DynamicF6
            };
            simulation(destination, fixture, "producer", None);
        }
    });
    if let Some(origin) = proxy_origin {
        println!("{origin} (bench via trusted HTTPS reverse proxy)");
        serve_https_proxy(listener, hub, origin).await?;
    } else {
        println!("http://127.0.0.1:{port} (mode {mode})");
        serve(listener, hub, port).await?;
    }
    Ok(())
}

#[cfg(test)]
mod bench_tests {
    use super::*;
    #[test]
    fn stopped_owner_cannot_renew_without_new_gesture() {
        let drive = Some(("first".to_owned(), 100, LEASE_NS, Instant::now() + LEASE));
        assert!(drive_allowed(&drive, "first", 100, false));
        assert!(!drive_allowed(&drive, "other", 100, true));
        assert!(!drive_allowed(&drive, "other", 0, false));
        let stopped = None;
        assert!(!drive_allowed(&stopped, "first", 100, false));
        assert!(drive_allowed(&stopped, "first", 100, true));
        assert!(drive_allowed(&stopped, "other", 100, true));
    }
}
