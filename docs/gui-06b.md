# GUI-06b — Conditional motion over protocol v2

The approved specification is [GUI-06a](gui-06a.md), including D-1.
The v1 schema and SIM-00 design contract remain unchanged. The v2
schema is [gui-state-v2.schema.json](gui-state-v2.schema.json).

## Run

```sh
cargo run --release -p adele-web -- f6 8080
```

Open http://127.0.0.1:8080/ for v2 or
http://127.0.0.1:8080/?protocol=v1 for the legacy timed protocol.
The two WebSocket endpoints share the same source observation and host
clock. V2 requires the exact `adele-timed-v2` subprotocol.
There is no automatic version fallback or command channel.

## Source and displayed estimate

F6 is the first configured source: the passive acquisition cache reads
the signed count of actual emitted STEP edges in the dynamic drive,
after the physical boundary and at the IMU acquisition instant. This
planar common-mode model has one drive, so its count is reported for
both wheels. Geometry and emission ceilings come from the simulated
configuration (50 mm, 250 mm, 3200 STEP/revolution, 15000 STEP/s).
These are not the CAD dimensions. F1 has ideal continuous rotation and
no such applied STEP count; its motion is unavailable. The legacy real
stdin adapter has no v2 rate configuration; it does not invent one.
No firmware or real hardware is connected.

A source-side estimator integrates paired STEP and committed attitude
observations, not physical truth or target velocity. It publishes the
complete latest committed segment and paired timestamps; an intermediate
event does not refresh them. A segment is broken on an applicable
invalid condition or the 100 ms no-commitment timeout. The browser
interprets freshness independently (7 ms source sample age plus all
existing GUI-03 gates). It plots published axle-midpoint coordinates,
without integration, extrapolation or interpolation across interruption.
The plot is limited to 3600 samples and redrawn at most about 20 Hz;
this is a diagnostic display, not a control-loop trace.

The estimate is conditional on rolling without slipping or missed
steps; uncertainty is unbounded, not a measured position or a
slip alarm. Quantization alone at 60 Hz can yield 2.95 mm/s and
1.35 degrees/s with the simulated geometry. The 1 us allowance in the
rate ceiling accounts for truncated timestamps, not extra motor rate.
A producer counter reset always requires a new epoch; small resets
cannot reliably be detected by the ceiling.

## Developer verification and independent qualification

Short tests cover D-1 retention and deadline, skew boundary, signed
counts, rate limits, segment/epoch resets, explicit v2 negotiation and
v1 compatibility, and passive observer equality of a short F1/F6 trial.
The 3D asset, embedded crates, gains, physical equations, integration
calendar and CI workflow are unchanged. The independent qualifier must
replay SIM-00 trajectories with and without observation, confirm actual
STEP counts and pairing, challenge v2 schema and receiver chronology,
exercise the real host in a browser and measure runtime throughput at
the reference conditions. No qualification campaigns or mutation runs
are added to CI. GUI-07 recording and replay remain out of scope.
