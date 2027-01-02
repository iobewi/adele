# Dashboard POC — exploratory visualization after GUI-03-R1

This is Lionel's first visual review prototype, based on GUI-03-R1
(`dd7a2ae6d3bc6a66d5f7c3d9d78b39fa21db1c78`).
It is not the qualified GUI-04 STEP/GLB integration or GUI-05 renderer.
The frozen schema, source transport, receiver, clocks, simulator, embedded
crates and CI workflows are unchanged.

Run from the repository root:

```sh
cargo run --release -p adele-web -- f6 8080
```

Open `http://127.0.0.1:8080/`. The F1, F6 and real-shaped stdin sources
use the same browser receiver. The host serves bundled local assets.

## Review scope

- Responsive read-only dashboard: pitch schematic, charts, current source
  status, and collapsible transport and estimator/operation diagnostics.
- The schematic only displays near-planar upright pitch (lateral up-vector
  component at most sin(1 degree)); inverted/non-planar pose is not rendered.
  No CAD asset, yaw, inferred position, or wheel geometry animation.
- History: pitch and pitch rate from accepted estimator samples; raw IMU
  XYZ only when independently current and measurement status is available;
  native estimator reference scores scaled to percent (not probabilities).
  The host delay plot includes accepted delayed publications and a 100 ms
  reference line. Each series identifies its last recorded value/provenance.
- Optional wheel plots use emitted STEP counts: count difference per elapsed
  source second, plus relative commanded rotor angle (2*pi*delta_steps /
  steps_per_revolution). Neither is measured wheel rotation, linear velocity,
  displacement nor heading. Angle baseline restarts after loss of usable
  wheel observations or a long gap; no trajectory integration.
- Select 5, 10, 30 or 60 seconds. Freeze/resume affects only plots; live
  reception, protections, status and schematic continue. Frozen data is
  labelled historical and discarded when the stream epoch changes.
- Histories use source/measurement timestamps, not browser frame time.
  Duplicate sample timestamps do not create new points. A provenance break
  or a gap above 100 ms breaks the line; the chart does not fill missing
  samples. Retention is bounded to 60 source seconds and 8192 points per
  chart, whichever is reached first. Plot redraw is capped at about 25 Hz
  in this POC, independent of the 60 Hz transport; this is not the future
  GUI-05 rendering FPS qualification.

## Development checks

```sh
cd crates/adele-web/web
npm ci --ignore-scripts
npm run build
npm test
npm run check
```

Browser smoke (after building the Rust host): `npm run test:browser`.
The original GUI-03 tests remain, and the POC adds history provenance,
deduplication, epoch resets, gaps, count conversion, bounded retention and
browser freeze/resume regressions. Independent GUI-04/05 qualification
and user desktop performance review are still pending. No new CI campaigns.
