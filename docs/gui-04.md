# GUI-04 — Adèle CAD asset and verified mounting

## Scope and input

Based on the qualified GUI-POC-01 (`07d29e83fb237114794905b021b4b7660c7765ae`).
On 2026-12-28 Lionel authorized GUI-04 using his **already tessellated
binary STL** `adele.stl` instead of the earlier STEP input and confirmed
CAD +Y is the robot's forward direction. This is a source-format substitution
for the GUI-04 offline conversion; the frozen GUI design's output GLB,
coordinate rules, and separation requirements remain unchanged.

The exact source is stored losslessly as `assets/gui04/adele.stl.gz`
(inflate SHA-256 `44f15aefd1ab8d5fc5dfbca63765c3542269fb746473add751c5d4f18c39b362`).
6,712,284 bytes, 134,244 triangles, 78 connected components at the
documented partitioning tolerance. STL itself does not encode units; the
millimetre interpretation is based on the CAD dimensions. Original STL
tessellation tolerances are not available; no re-tessellation, simplification,
geometry fitting, or triangle deletion is performed. The converter validates
the source identity and finite, non-degenerate triangles, retains original
winding, groups triangles by ATF/Magics per-facet colours (sRGB converted to
linear GLB factors), and uses double-sided flat-shaded materials. Two source
facet normals disagree with geometric winding; supplied normals are not
used. No estimate of mass, inertias, or installed physical wheel radius is
made from the mesh.

## Coordinate transform and parts

| CAD axis | Robot body | GLB scene |
| --- | --- | --- |
| +Y | +X forward | +X forward |
| −X | +Y left | −Z left |
| +Z | +Z up | +Y up |

Body axle origin in CAD coordinates is (0, 0, −30) mm. From CAD
`(x,y,z)`, the **direct** GLB transform is `(y, z+30, x)/1000`.
It is a proper rotation (determinant +1) followed by translation and
millimetres-to-metres conversion. Do not apply a second CAD/body mounting
transform at loading. GLB scene uses metres; scene +Z is right. The wheel
rim supports axle centre CAD y=0, z=−30 mm and radius 45 mm. Wheel midplane
positions CAD x=−109.75 / +109.75 mm map to scene z=−0.10975 / +0.10975 m.
Their 219.5 mm spacing refers to the full wheel meshes, including hubs,
and is **not the ground track**. The CAD outer tread bands (radial distance
from the axle greater than 44.9 mm) occupy x=−117…−110 and +110…+117 mm.
Their midplanes are at x=±113.5 mm, giving a nominal CAD tread spacing of
227.0 mm. This is not a measured installed track: the SIM-00 radius/track
remain 50/250 mm and neither CAD spacing is used for odometry or control.

| Root scene node | Triangles | Origin in scene |
| --- | ---: | --- |
| `body` | 102,460 | (0,0,0) |
| `wheel_left` | 15,892 | (0,0,−0.10975) m |
| `wheel_right` | 15,892 | (0,0,+0.10975) m |

Wheels are independent render nodes, identified by connected components
using a 0.0001 mm grid solely to discover connectivity. Their vertices
are stored relative to their own axle midplane. Other triangles stay in
the body, including motor assemblies. No faces are welded/moved by the
connectivity pass. Partition checks reject missing/ambiguous/asymmetric
wheel components. Source mesh extents approx. 237 × 90 × 154.4 mm
(width × depth × height). The axle is 45 mm above the nominal CAD ground.

The GLB contains the complete 134,244 triangles with original winding and
attribute membership, indexed by exact float32 local position per
material. See `assets/gui04/manifest.json` for hashes and measured bounds.
The GLB is rendering geometry only. It is not authoritative for installed
odometry geometry or SIM-00 parameters.

## Static inspection

```sh
cargo run --release -p adele-web -- f6 8080
```

Open `http://127.0.0.1:8080/model` or follow **3D CAD** from the dashboard.
The inspection page has orbit/zoom, front/right/top/isometric camera
presets, visual axes at the axle origin, and independent body/left/right
visibility. It uses pinned local Three.js and GLTFLoader, bundled offline.
It fetches a single self-contained GLB with exact loopback Host validation
via the existing Rust host. It opens no telemetry WebSocket and has no
continuous rendering loop; a static redraw occurs on interaction/resize.
The dashboard retains its qualified schematic and histories; GUI-05
will integrate the model into the source-neutral attitude view and qualify
the exact 3D tilt transform, historical behaviour and FPS.
No motor/robot control is exposed. Browser WebGL2 availability is required
for the inspection view; failures are explicit and leave the dashboard usable.

## Reproduce and test

```sh
python3 scripts/gui04-convert.py
python3 scripts/gui04-convert.py --check
python3 scripts/test_gui04_geometry.py
cargo test --locked -p adele-web
cd crates/adele-web/web
npm ci --ignore-scripts
npm run build
npm run check
npm test
npm run test:browser
npm run test:model
```

The Python geometry test independently checks exact transformed float32
triangle/colour coverage, axis/pivot, full bounds, indices, and wheel
geometry. The Rust host test checks the binary route, exact bytes and
wrong-Host denial. The Chromium model smoke verifies loading, camera
presets, node visibility controls, narrow viewport and navigation back to
the live dashboard. The existing browser smoke is retained. No
qualification campaign or mutation job is added to CI.

## Follow-up

GUI-POC-01 O-1 (plot rendering cost) and GUI-03 O-2 remain for GUI-05;
POC O-2/O-3/O-4/O-5 remain for the visual dashboard revision. Historical
GUI-02 and SIM-00 observations remain open. No modification of simulation,
embedded crates, telemetry semantics, gains, or frozen contracts.
GUI-05, GUI-06 and later milestones have not been started.

## GUI-04-R1 — minor observations

- O-1: distinguish full mesh pivot spacing from the nominal CAD tread
  spacing; no change to GLB, pivots or physical parameters.
- O-2: check numerical linear RGB factors and alpha against the STL
  facet attributes/header, in addition to triangle material identity.
- O-3: run conversion byte check and ordinary Python geometry regressions
  in the existing CI host job. No independent qualification, mutation
  or browser campaign is added to CI.
- O-4: count triangles of the loaded mesh geometry (indexed and
  non-indexed) and show the actual count; do not hardcode the count.
- O-5: on WebGL context loss, show an explicit unavailable state and
  disable inspection controls. On successful restoration, rebuild
  renderer resources through Three.js and redraw immediately with the
  last camera and node visibility, before marking the model ready.
  An unsuccessful restoration remains explicitly unavailable; a loss
  during loading cannot publish a false ready state.

The source STL, GLB and manifest remain byte-for-byte identical to GUI-04.
The static inspection page is still not an attitude renderer.
