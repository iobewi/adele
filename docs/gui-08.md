# GUI-08 — Interactive exploration (longitudinal F6)

GUI-06b-R1 accepted, GUI-07 recording deferred. This increment is a
simulation-only experimental bench, not a new qualified robot controller.
The existing v1/v2 telemetry and frozen nominal gains remain unchanged.

## Usage

```sh
cargo run --release -p adele-web -- bench 8080
```

Open http://127.0.0.1:8080/. A trial starts automatically (F6, seed 1,
initial pitch +1.5°, 60 seconds). The panel enables only for fresh, armed
simulation telemetry. Use the up/down arrows or drag the virtual stick
vertically. Releasing it, Space or STOP requests zero speed while retaining
balance; it is not a hardware emergency stop. Opposing keys cancel;
left/right remain unsupported by the common-mode model, not fake steering.
A 10% dead zone applies to touch input. The speed-reference ceiling is
adjustable from 0.05 to 0.30 m/s (default 0.15). A new trial is available
after the run ends or a protection trips.

Independently apply a signed axle force of 0.25, 0.5, 1 or 2 N for up to
100 ms of source time. This is a physical load, not a motor or pose command.
The 5 N exploratory case is intentionally excluded from this interactive menu: independent tests triggered the original protection in 21/21 trials.
The actual committed start is acknowledged by the simulation worker. A
terminal failure may shorten it. The standard f1/f6/stdin modes remain
read-only and do not have a command capability.

## Navigation

An opt-in outer proportional speed loop uses actual emitted STEP counts
and coincident committed attitude timestamps; no hidden plant state.
Velocity is conditional on rolling without missed steps. Averaging uses
a source-time window of at least 50 ms; missing or invalid observations
remove the navigation reference. Speed-reference acceleration is limited
to 0.20 m/s², tracking gain is 6000 mdeg/(m/s), pitch reference ±2° and
reference slew 4°/s. These are exploratory limits on requests, not a
guarantee on actual speed, acceleration or tilt. The production PID
receives measured pitch minus reference, derivative on measurement and
the original actual-angle, age, interval, estimator and watchdog guards.
The zero-reference historical API remains in place. There is no yaw
dynamics, absolute position measurement, or position-hold controller.

Drive requests refresh every 70 ms while held. The host checks both
monotonic host age and simulation-time expiry (250 ms), requires the
current wire epoch, a session capability and exact Host/Origin, and
accepts one active driving client. A new gesture begins a lease; a
heartbeat cannot acquire one after expiry or explicit STOP. Explicit STOP
(or Space) is accepted from any paired client of the current epoch,
including before any drive, and activates the zero-speed outer loop.
It does not inhibit the balance controller. A retained touch/keyboard
gesture tolerates up to 400 ms of transient display delay, only in the same
armed, valid, running epoch. No new or renewed nonzero request is sent
while the display is not valid. The 250 ms host lease is unchanged;
after expiry a fresh gesture is required. A release, loss of focus, pointer
cancellation, visibility change or reconnect cancels the local input.
A disconnected or silent client cannot renew the lease. A queue of one
and a bounded request body prevent indefinite buildup. A push is
independent of the speed reference. No new mutation/campaign CI job.

## Smartphone or tablet

The frontend is responsive and uses Pointer Events with pointer capture.
Local mode deliberately listens only on 127.0.0.1. To expose this test
bench on a trusted LAN, use an HTTPS reverse proxy with a browser-trusted
certificate and authentication, forwarding the original Host and Origin
and WebSocket upgrade to 127.0.0.1:8080. For example, set the exact public
origin:

```sh
ADELE_BENCH_HTTPS_ORIGIN=https://adele.example.net cargo run --release -p adele-web -- bench 8080
```

Replace the example domain with the configured proxy name. The backend
still listens only on loopback. The server prints a random pairing token;
enter it on the phone/tablet. The HTTPS capability GET does not disclose
the token. Do not expose the port directly or forward untrusted headers
from an arbitrary client. The proxy/certificate and physical phones
must be tested on the maintainer's network.

## Local checks

```sh
cargo test --workspace
cd crates/adele-web/web
npm ci --ignore-scripts
npm run check
npm test
# In another terminal, launch the actual bench as above.
CHROMIUM_PATH=/path/to/chromium node tests/pilot-browser.mjs
# Input-only fallback on a machine without a usable GPU:
ADELE_PILOT_ONLY=1 CHROMIUM_PATH=/path/to/chromium node tests/pilot-browser.mjs
# To isolate the 16 touch gestures on a fresh bench trial:
ADELE_PILOT_ONLY=1 ADELE_PILOT_MOBILE_ONLY=1 CHROMIUM_PATH=/path/to/chromium node tests/pilot-browser.mjs
```

The browser smoke test is optional/local. Independent qualification is
separate. No hardware commands, flashing or fusion are included.


## R1 exploratory limitations

Independent GUI-08 measurements at a 0.30 m/s request found a peak of
0.37 m/s, approximately 0.27 m of travel after release, and roughly
3.9 s until speed fell below 30 mm/s. These are not position-hold or
speed-limit guarantees. The outer-loop gains are unchanged in R1;
improving tracking/braking is a separate tuning task. The interactive
force ceiling is now 2 N; existing SIM-08 diagnostic forces are unchanged.
Mobile Chromium emulation and a real touch device must be checked
independently; neither changes the production controller safeguards.
