# GUI-05 — Live 3D attitude

GUI-04 was accepted on R1 (`42db7ea74e0e632a37d2333ad4eb27b05efcc82d`).
The remaining optional double-sided material test is not a GUI-05
requirement. Its context-loss experiment was a simulated WebGL extension
event in a software renderer, not a graphics driver failure test.

## Run

```sh
cargo run --release -p adele-web -- f6 8080
```

Open <http://127.0.0.1:8080/> (read-only). The original static CAD
inspection remains at /model. The dashboard renders the same GLB, mounted
at its axle origin, and uses the existing validated state v1 observation.
There is no simulation-specific rendering path. Orbit and zoom affect
only the camera.

## Pose

The body up vector Q30 is mapped to scene coordinates (x,z,-y) by the
qualified CAD basis. The renderer computes the shortest rotation from
that direction to world up. The explicitly chosen exact antipode is a
half turn about +X; the near-antipodal cases use atan2 rather than an
epsilon branch. There is no inferred heading: yaw is an unobserved gauge,
and there is no position, wheel spin, or extrapolation. Displayed wheel
geometry stays fixed relative to the body. The grid is an axle-reference
plane, not a physical ground/contact estimate.

The rendering cache consumes only live receiver views, including degraded
GyroOnly observations. During fault, delay, silence, pause, or end it
retains the last drawable pose, visibly dimmed and dated, **within the
current receiver epoch**. After a silent connection triggers automatic
reconnection (about 2 s), opening the replacement connection clears
its old frame and therefore the pose cache. A new stream also clears
that cache. Until a new live drawable sample there is no robot pose.
Invalid frames and optional measurements do not update the pose. The
WebGL availability indicator is independent of telemetry validity.
A missing model or rendering context must not prevent use of the telemetry.

## Rendering cost

Animation draws at most once per browser animation frame, and skips
unchanged poses and offscreen 3D views. One WebGL drawing buffer pixel
per CSS pixel avoids unnecessary high-DPI supersampling. Charts retain
all their source-timestamped data, with gap and freeze semantics unchanged.
Only visible charts are redrawn, at most 10 Hz during continuous updates,
with no copied filter/value arrays. Returning to a visible chart refreshes
it, including frozen charts. The caption and its provenance are updated
from retained samples independently of canvas visibility; validity
transitions refresh immediately and ordinary readouts follow the 10 Hz
cadence. Frozen captions continue to describe the frozen snapshot. Sampling at transport cadence (60 Hz) is
explicitly marked; the plots are not control-loop tuning traces.

## Checks

```sh
cd crates/adele-web/web
npm ci --ignore-scripts
npm run build
npm run check
npm test
# After building the Rust host with cargo build -p adele-web:
npm run test:browser
npm run test:model
# Browser-only synthetic state smoke (does not need Rust):
node tests/tilt-browser.mjs
```

The two additional TypeScript tests cover the full vector, planar signs,
exact and near antipodes, malformed vectors, historical freeze and epoch
reset. The host/browser smoke now expects the dynamic 3D view and checks
lateral and inverted attitudes from synthetic real ingress. Keep the
existing geometry, receiver, transport and SIM-00 checks. No independent
mutation, training or performance campaign is added to CI.

### Desktop performance (remaining qualification)

Use a 1920×1080 desktop browser on the reference machine, foreground tab,
with one visible 3D view and continuous state v1 traffic. Record browser,
OS, GPU/backend, window size and history window. Sample requestAnimationFrame
intervals for 60 s of active telemetry; report mean cadence and p50/p95/p99
frame intervals, together with the proportion of live observations and
whether rendered pose changes with the source. The frozen target is
at least 55 FPS on Lionel's desktop; software-rendering observations
are exploratory and cannot substitute for that measurement.
The browser-only smoke also supports a reproducible exploratory measurement:
```sh
# In crates/adele-web/web; set CHROMIUM_PATH to an installed browser if needed.
ADELE_PERF_SECONDS=60 ADELE_GPU=1 ADELE_HEADFUL=1 node tests/tilt-browser.mjs
```
This uses mock state v1 transport, not the production Rust host; without
ADELE_GPU=1 it requests software rendering. It prints cadence and percentiles.
It is an exploratory benchmark, not an independent qualification.

For a source running longer than 60 s, use the existing trusted stdin
ingress with a sustained synthetic stream, not fabricated production data
or control commands. Also verify the actual F6 preview separately.

The initial GUI-05 revision did not change SIM-00 components, Rust host
source, GLB, contracts, receiver, clock or CI. GUI-06 and later milestones remain unengaged. Remaining
historical observations and physical limitations are unchanged.

### Developer exploratory measurement

Headless Chromium 158, Linux, software rendering, 1920×1080 viewport,
60 s moving synthetic tilt, 60 s chart window: mean 8.16 FPS, p50 116.6 ms,
p95 250 ms, p99 400 ms; 99.19% of sampled animation frames labelled live.
This was measured immediately before adding renderer exception isolation
(no change to nominal rendering). The software result is below the
desktop target and cannot qualify it. Hardware GPU measurement is still
required. The synthetic browser smoke passed; the Rust toolchain is
unavailable in the developer environment, so host regression remains
for CI and independent local qualification.

## GUI-05-R1 — focused corrections

- O-1: the pose cache behavior is unchanged; the text now explicitly
  explains reconnection/epoch reset.
- O-2: caption provenance no longer depends on drawing a visible chart.
  The existing synthetic browser smoke now checks a hidden rate canvas
  while source progress stops.
- O-3: Linux (including WSL) now uses the kernel's CLOCK_MONOTONIC_RAW
  for both publication stamps (including terminal heartbeats) and
  /api/v1/clock. Claude's reference-machine diagnosis measured an
  adjusted clock rate difference of 2.014% and a raw clock difference
  of 0.001%; the external raw-clock workaround restored VALID according
  to Lionel. This is recorded evidence about the workaround, not a
  measurement of the R1 executable.

The raw clock is selected at host startup; Linux startup fails explicitly
if it cannot be read. A later read failure rejects new publications, skips
terminal heartbeat publication or returns HTTP 503 for clock requests.
There is no silent fallback to another clock under the same clock ID.
Other platforms retain the native monotonic Instant source. The existing
libc version in Cargo.lock is now a direct Linux-only adele-web dependency.
The hardware/source time, simulation event calendar, Tokio timeouts,
wire protocol, browser estimator and its 0.1% drift assumption and 100 ms
display threshold remain unchanged. The RAW source is not proof of bounded
relative drift on every machine; recheck the reference Windows/WSL pair.
The underlying cause of WSL clock adjustment is not identified or fixed.

The new Linux unit test brackets the host timestamp against kernel raw
time; existing HTTP/WS and heartbeat tests check common clock identity and
publication stamps. Run the usual short tests, differential browser smoke
and the reference-machine GPU/clock check; no new CI campaign.

Developer checks for R1: Rust 1.101.0, Rustfmt, 16 adele-web tests
(debug), strict adele-web Clippy, release host build, 23 TypeScript tests,
10 Python tests, and byte-reproducible assets passed. Browser-only smoke
covers the offscreen caption transition. On local software Chromium, the
real-host browser smoke was intermittent: the uninstrumented runs lost
the connection during the F6 scenario; an instrumented replay of the
same three scenarios passed and recorded temporary host-delay bounds of
about 1.7 s while the browser was stalled. No timeout or validity limit
has been relaxed. Repeat on the reference GPU, including the clock
check without the external workaround. The R1 desktop performance
verdict and cause of the intermittent local browser test remain open.

## Closure — GUI-05-R1

Independent qualification on `b1aac60d7e0db0800a992fb7a37360e92c424eb5`
returned PASS on Q01–Q10 after the reference-machine performance test.
Lionel accepted closure. GUI-05 O-1, O-2 and O-3, POC O-1 and O-3, and
GUI-03 O-2 are closed. Native Windows compilation remains unverified;
the underlying WSL clock adjustment is not corrected by this project.
The next candidate is described in [GUI-06a](gui-06a.md).
