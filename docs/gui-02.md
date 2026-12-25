# GUI-02 — Host telemetry and transport

The GUI-01-R1 contract was independently accepted at
`405501fbe6d19b380147c933a2f7f14976d32c99`. The frozen design and v1 schema
are unchanged. GUI-02 implements the host observation and transport only;
there is no graphical renderer, physical robot connection or command endpoint.

## Run locally

```sh
cargo run --release -p adele-web -- f6 8080
```

The host listens **only** on `127.0.0.1`. Open `http://127.0.0.1:8080/`
for the stage status. The read-only WebSocket is `/api/v1/state`; its exact
allowed Origin is `http://127.0.0.1:8080` and Host `127.0.0.1:8080`.
The browser UI is GUI-03. Mode `f1` uses the other frozen fixture. Each
nominal run uses the production gains, +1.5 degrees, seed 1 and 60 s; source
time includes the initialization prefix. The observer paces wall time, not
physical time. After termination the last state is published every 200 ms.
The application does not restart or arm the physical robot.

A trusted local JSON Lines ingress is available for producer integration:

```sh
python3 scripts/gui02-stub.py | cargo run --release -p adele-web -- stdin 8080
```

This is a **synthetic test source**, not a connection to Adele. The script
provides the real-source interface shape with unknown operation. Start the
server beforehand using a pipe if you need to observe the entire stub.
The real firmware is deliberately outside GUI-00. A running source that
ceases delivering frames is not refreshed by the host; a receiver will
classify it according to GUI-01-R1. A recorded or real producer cannot
send commands through the WebSocket. Non-loopback access is disabled.

## Implementation boundary

- `balance-sim::control_adapter` stores an opt-in committed observation at
  accepted completion before starting any equal-time callback. A suppressed
  result is not committed; latch publishes the supervisory fault. Raw IMU
  data are copied at delivery or initialization with original acquisition
  time. `run_observed` returns no physical state or legacy trace to the
  host. Existing headless entry points are unchanged in behavior.
- `adele-web::state` maps only this boundary into the authoritative schema.
  The schema is loaded from the frozen JSON; both strict lexical validation
  and semantic/temporal checks are applied. A bad optional timestamp remains
  in the recording/wire for independent block rejection, never masks a
  valid core fault. No fabricated wheel counts: wheels are null in F1/F6.
- `Hub` is a single chronological bounded broadcast of 32 frames. A
  subscriber cannot delay the producer; lag/failed send closes that
  subscriber. Source/operation/estimator transitions bypass the periodic
  sampling gate. Per-connection epochs and sequences are assigned in order;
  a new running connection waits for a new actual frame. No running
  heartbeat is fabricated. A terminal heartbeat retains source time.
- Host-only dependencies are confined to `adele-web`; the three embedded
  crates and frozen physical/controller contract remain unchanged. The
  Cargo lockfile pins host dependency resolution. Existing regular CI
  workspace builds/lints/tests cover the new crate automatically.

## Tests and independent qualification

Ordinary regression tests include same-time completion and next entry,
external inhibit during a callback, actual late delivery/clock regression,
headless numerical equality with and without observation, authoritative
schema and JSON lexical gates, optional block rejection, slow subscriber,
real loopback upgrade checks, chronological socket frames, epoch changes
and rejection of client application messages. Run `cargo test --workspace`
and `cargo test --release --workspace`; no independent campaign is added
to the CI.

Independent GUI-02 qualification must specifically exercise R1-O1 to R1-O4,
including multiple event phases, source freeze at the future receiver
boundary, production deadline/watchdog/contact stops, fault ordering and
slow clients. Re-run the historical mutations and SIM-00 physical campaigns
on the exact candidate (because the host simulator crate changed), compare
traces with the qualified baseline, and verify host dispatch latency in
Lionel's environment. The browser's display precedence, two liveness timers,
TypeScript decoder, rendering target, replay and simulation commands belong
to GUI-03 and later. No STEP asset, hardware exercise or transfer claim.
