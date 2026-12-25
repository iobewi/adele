# GUI-03 — Browser receiver

GUI-03 implements the TypeScript browser foundation and the
[candidate freshness amendment](gui-design-gui03-amendment.md).
It does not implement Three.js, STEP/GLB assets, motion inference, plots,
recording/replay, scenario controls, firmware or hardware integration.

## Run

```sh
cargo run --release -p adele-web -- f6 8080
```

Open `http://127.0.0.1:8080/` (exact numeric loopback address, not
`localhost`). The observer displays source identity, estimator and
operation state, pitch/rate, data/progress/dispatch ages and optional
block availability, with explicit live vs historical status. F1 and
the real-shaped synthetic stdin producer work through the same receiver;
see [GUI-02](gui-02.md). No motor control is exposed. Source v1 and legacy
WebSocket clients are unchanged; the browser negotiates
`adele-timed-v1` and obtains a same-origin monotonic host clock bracket.

## Build and test

The host embeds the checked-in, reproducible browser bundle and static
assets; no Node runtime, external CDN, or internet connection is needed
at runtime. Development requires Node 24 and the pinned npm dependencies.

```sh
cd crates/adele-web/web
npm ci --ignore-scripts
npm run build
npm run check
npm test
```

`build.mjs` compiles the original v1 JSON Schema into standalone Ajv code
(no runtime eval); TypeScript is checked and esbuild bundles assets.
Ajv strict type lint is disabled only because nested conditionals in the
frozen schema inherit their object type; validation semantics are unchanged.
`npm run check` compares the generated browser bundle byte-for-byte.
Normal web compile/unit tests run in the existing CI host job. The
independent qualification campaigns and mutation suites do not.

Optional local browser smoke test (not CI; build the host first):

```sh
cargo build -p adele-web
cd crates/adele-web/web
npx playwright install chromium
npm run test:browser
```

Set `CHROMIUM_PATH` to an installed Chromium executable instead of
installing one, or `ADELE_WEB_BIN` to a different built host.
The smoke test checks actual F6 telemetry, a delayed WebSocket delivery
path (300 ms injected application delay), cached real-shaped state,
terminal heartbeat and reconnect in Chromium. It is not a bandwidth
qualification or a measurement on Lionel's reference desktop.

## Independent qualification

Review the amendment and all receiver paths, independently verify
structural/lexical and semantic equivalence with the frozen schema and
production host, exercise timing/precedence/epoch/optional cases and real
browser fault and disconnect handling. Check bounds with independently
varied clocks and throughput (including a responsive 100 kB/s reference),
not just the developer smoke. Re-run ordinary Rust and web tests plus
transport mutations and GUI-02 regression evidence; prove unchanged
SIM-00 component/source identity before retaining its campaign proofs.
No physical operation, GUI-04 or merge. O-1/O-3 of GUI-02 and historical
SIM-00 observations remain open; R1-O1/R1-O2 require independent closure
using this implementation.
