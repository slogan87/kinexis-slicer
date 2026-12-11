# Kinexis → PrusaSlicer fork: continuous 5-axis non-planar migration plan

**Goal:** A best-in-class, fully open-source slicer that does **true continuous
non-planar 5-axis** FDM — curved deposition layers with the nozzle tilting
continuously along each path — by forking PrusaSlicer and inheriting its mature
toolpath quality, rather than reimplementing a slicer from scratch.

**License:** PrusaSlicer is AGPL-3.0. Kinexis is open source forever, so this is
fully compatible and in the spirit of the project. Keep the fork AGPL, publish
all changes.

**Inspiration:** Open5x (open 5-axis non-planar FDM) for the toolpath/tilt and
Klipper-based motion ideas — but bring it *inside a real slicer* so it's a
general tool, not a CAD-scripted pipeline. Also study RotBot (ZHAW, 4-axis
non-planar) and the S³-Slicer paper (support-reducing non-planar).

---

## Current implementation checklist (2026-12-10)

This is the working todo list for the PrusaSlicer port. Use it instead of the
historical Rust roadmap or the dated acceptance snapshots below. Update these
boxes as work is verified; retain the dated entries as evidence and history.
A completed diagnostic fixture does not mean the general production feature is
complete. Validation order remains **software → Duet/RRF → Klipper**.

### Completed software foundations

- [x] Build the Windows PrusaSlicer application and native tests; establish CI.
- [x] Implement virtual three-actuator bed kinematics, limits and motion checks.
- [x] Preserve disabled/zero-tilt planar replay byte-for-byte on fixed fixtures.
- [x] Generate and check a gradual planar-to-curved height-map coupon, including
      flow, spacing, travel, scene/history collision and substrate-fit checks.
- [x] Feed bounded native sliced-object and binary-STL paths into the diagnostics,
      preserving source coordinates, roles, order, widths and native extrusion.
- [x] Validate bounded wall/infill and dense-raster contact profiles.
- [x] Validate planar one-/two-layer solid profiles and a three-layer
      requested-100%-density profile with preceding-layer strip support.
- [x] Validate adaptive MultiPath geometry: all three native parts and 25 segments,
      including width changes and connectors. Bounded three-layer motion is checked;
      production firmware output remains blocked.
- [x] Export checked diagnostic CSV for supported profiles; preserve existing files
      and reject invalid jobs. This is not production firmware G-code.

### Next: finish bounded adaptive-path validation

Source-identity groundwork (2026-12-10): native extraction now retains a
one-based segment index within each MultiPath part. The geometry gate preserves
these identities and rejects missing, reused or out-of-order indices. This does
not complete the first item below: motion/sample propagation and chronological
replay are still pending, and adaptive motion/export remains blocked.
Local verification: 394 adaptive checks and all 12 standalone CTest groups
passed. The rebuilt native diagnostic regression suite and fresh-substrate
integration also passed. The transferable foundation patch is refreshed; no
new CI or hardware acceptance is claimed.

Replay groundwork (2026-12-11): `Sample` carries native adaptive part/segment
identities and bed simulation retains them. A deposition-only replay gate checks
all source segment endpoints in order, stable path/consecutive leg IDs, native
role/width/flow, forward progress, chronology and interval extrusion dose across
continuous joins and diagonal connectors. Independently interpolated fixtures
exercise this contract; adaptive planner generation is still disabled. Material
replay explicitly rejects adaptive sample markers pending support/contact gates.
The first checklist item remains open until the actual generator uses this path.
Local verification: 493 adaptive geometry/replay checks, all 12 standalone
CTest groups, all 33 rebuilt native cases and fresh-substrate integration passed.
The foundation patch includes this increment. No new CI or hardware validation
was performed.

Adaptive source-support groundwork (2026-12-11): the native control now checks
all 25 middle-layer segments against the immediately preceding extracted layer.
The contracted-strip union clips diagonal connector interiors as well as lanes;
missing support, sparse/adaptive lower strips and excessive uncertainty cannot
establish coverage. Ordinary solid paths retain their axis-alignment gate.
This is source planning only: completed-material replay support, qualifying
adaptive lanes for the top layer and chronological local contact remain open.
Adaptive motion/export stays blocked and the checklist below remains unchanged.
Local verification: 556 adaptive checks, all 12 standalone CTest groups
(including fresh-substrate integration) and all 34 native cases passed. Native
controls verify every segment's source support and preserve existing output on
uncertainty rejection. The transferable foundation patch is refreshed.

Completed-material support groundwork (2026-12-11): successful material replay
now returns completed independent solid lanes with geometry, width/flow, layer,
fill ID and completion time. A standalone adaptive support gate replays the
prior history itself and checks all 25 source-validated adaptive segments using
only completed immediately preceding-layer strips. History must end before the
adaptive anchor; missing/unfinished/future support, bad dose, wrong layers and
exhausted budgets reject. A full endpoint without leaving deposition is not a
completed lane. Generator integration, landing/departure and adaptive local
contact remain blocked; adaptive lanes still cannot support a top layer.
Local verification: 589 adaptive checks, all 12 standalone CTest groups,
including fresh-substrate integration, and all 34 rebuilt native cases passed.
Both plan copies and the transferable patch include this increment. No new CI
or hardware validation is claimed.

Adaptive deposition-contact groundwork (2026-12-11): a standalone checker now
uses replayed prior bead boxes and chronological adaptive cells. Source fidelity,
completed lower support, short cells, native dose and work limits remain required.
Local/neighbor contact candidates require both bounded boxes in the existing 2w
projection disk; unrelated and non-neighbor material reject. The positive fixture
uses a declared 0.1 mm virtual tip radius over 2,000 intervals. The existing
0.2 mm tip model rejects an unresolved edge-connector overlap; no scene default
or contact-radius policy was relaxed. Landing/departure, tool-body clearance,
machine rates, native generation and export remain open and blocked.
Local verification: 599 adaptive checks, all 12 standalone CTest groups with
fresh-substrate integration and all 34 rebuilt native cases passed. Collision
controls verify the intended unrelated/non-neighbor rejection reasons. The
foundation patch is refreshed; no new CI or hardware acceptance is claimed.

Adaptive sequence groundwork (2026-12-11): standalone validation now combines
prior staged history, fixed-pose vertical landing, adaptive deposition and
stationary retract/vertical lift-off. Phase endpoints and native identities must
match; staging requires continuous XYZ/pose/E and recovered extrusion. Boundary
motion is checked against bead history with endpoint-local departure contact;
all phases share a work budget. The combined samples also pass machine limit/rate
simulation. Controls reject prior-material landing collisions, invalid identities,
pose/lateral changes, priming/recovery, excess/moving retract, descending lift,
missing clearance, unrecovered staging and fast departure. The positive virtual
tip is still 0.1 mm; the existing 0.2 mm contact rejection is preserved. Native
generation/export, full tool/fixture clearance and adaptive-to-top support remain
open. No production or physical readiness is claimed.
Local verification: 627 adaptive checks, all 12 standalone CTest groups
(including fresh-substrate integration) and all 34 rebuilt native cases passed.
The plan copies and transferable patch are updated; no new CI run is claimed.

- [x] Carry native part, width, flow, path and leg identities through bounded
      native-preflight generated motion and replay, preserving every segment
      and continuous joins. Production export remains separate.
- [x] Check every adaptive segment against the immediately preceding completed
      layer. Allow only qualifying completed lanes to support the next layer.
- [x] Validate local connector and neighboring-lane contact against material
      deposited so far; keep unrelated/non-neighbor material collision checks.
- [x] Reject broken or reused identities, missing/future support, invalid
      landing/departure, excessive uncertainty and unsafe contact.
- [x] Enable adaptive checked CSV only after those gates pass. Verify native and
      imported fixtures, per-part dose/timing, continuity and no partial output.
- [x] Run the core/native regressions and fresh-substrate integration; record
      checked artifacts and CI evidence for the completed feature.

### Then: expand software coverage and integrate the product

- [ ] Extend beyond the bounded coupons: longer solid stacks, connected patterns,
      solid/sparse boundaries, walls, holes and general model geometry, with
      explicit support and contact acceptance tests for each extension.
- [ ] Integrate deformation/height-map planning with the production PrusaSlicer
      pipeline, including mesh pre-deformation, curved paths and native flow.
- [ ] Extend collision/reachability checks to the supported production geometry
      and complete machine/tool/fixture model, including all travel/transitions.
- [ ] Integrate the per-point kinematic transform and firmware output with
      `GCodeWriter`; prove disabled/zero-tilt equivalence through that actual path.
- [ ] Add persistent machine/field settings, curved-path and tilt preview, and
      actionable validation errors in the native GUI.
- [ ] Complete interactive GUI import/slice/preview/export verification and
      repeatable desktop packaging/release checks.
- [ ] Generalize deformation fields and consider native curved-surface slicing
      after the height-map production path is validated.

### Duet/RRF commissioning, then later firmware targets

- [ ] When the machine is built, measure the actual actuator/linkage geometry,
      axis names/signs, pivot, tool dimensions, travel and tilt/rate limits.
- [ ] Implement and validate Duet/RRF axis mapping, configuration, homing,
      coordinated motion and startup/shutdown behavior against that machine.
- [ ] Commission with controlled dry runs, then validate physical registration,
      bead dimensions, bonding/support and planar-to-curved print coupons.
- [ ] Reconcile measured errors with software budgets before claiming hardware
      acceptance; retain `printer_safe: false` for current diagnostics.
- [ ] Add Klipper only after the software and Duet/RRF milestones.

Maintenance throughout: preserve upstream compatibility and current review
artifacts, keep build storage tidy, remove task containers, and delete task
branches only after their merge is verified.

---

## 0. The core idea (read this first)

### Execution status (2026-11-24)

This is the authoritative migration plan; `ROADMAP.md` is the historical Rust
prototype record. The existing fork is
[slogan87/kinexis-slicer](https://github.com/slogan87/kinexis-slicer), with full
PrusaSlicer history. Do not create another fork. Its inspected default-branch
revision is `d9f1e73a32809fc21e481b8cfd8118ceedbe401e` (PrusaSlicer 2.9.6
plus migration documents and branding). No Actions runs were returned when
inspected. A workflow file alone is not a verified CI build.

**Confirmed validation order:** software simulation first (the physical machine
has not been built), then the Duet/RRF three-actuator tilting bed. Klipper is
last priority; it is not the primary firmware target. Hardware acceptance stays
open until the Duet machine exists and has been commissioned.

The Rust prototype supplies algorithms and fixtures, not validated continuous
5-axis motion. Its nozzle collision warning is approximate; the radius argument
is currently unused. Reachability checks and negative-Z/non-finite detection
do not prove collision freedom. Rust export currently writes detected dangerous
moves with a warning, so that behavior must not become the fork's acceptance rule.

Original acceptance snapshot (2026-11-24); use the current checklist above for
today's priorities. These broad gates include physical/product work that remains
open even where a bounded diagnostic now passes:

- [x] Locate the existing fork and identify its baseline revision.
- [ ] Phase 0: reproduce a Windows dependency build, app build, tests, and launch;
      record compiler/CMake versions and the exact commit.
- [x] Phase 0: run fork-owned CI on a pushed revision and record a green run.
- [x] Phase 1: select validation order: simulation, Duet/RRF, then Klipper.
- [ ] Phase 1: document simulated and Duet axis names, signs, pivot, tool
      length, firmware configuration, and travel/tilt limits. Simulator values
      must be explicit fixtures, not assumed final hardware measurements.
- [ ] Phase 1: prove disabled/zero-tilt output equivalence on fixed fixtures;
      validate nonzero poses against independently calculated expected axes.
- [ ] Phase 2: print one height-map test coupon with per-point Z/orientation,
      bounded geometric error, deposition compensation, and safe travel moves.
- [ ] Phase 3: validate collision/reachability across extrusion, travel, and
      pose transitions. Reject invalid export until the user corrects the job.

Do not expand the Rust planar slicer as part of this migration. Preserve its
tests and fixtures as reference material and revalidate each port independently.

**Verified foundation:** Windows dependency and complete app/test builds passed
with CMake 3.31.6, VS 2022 17.14 / MSVC 14.44.35207, and SDK 10.0.26100.0.
All 7 native CTest suites passed locally (143.34 seconds). The console app
exported the L-bracket STL as planar G-code successfully. Fork-owned CI passed
on `549e65fd5c26acdd34d5362b6cfa6edadcf12e60`
([run 45322490518](https://github.com/slogan87/kinexis-slicer/actions/runs/45322490518)).
The local optional ATL path was subsequently verified by the complete build and
tests. GUI visual verification remains open: Windows automation timed out on
window discovery after retries and a helper reset. No simulator, zero-tilt
equivalence check, non-planar port, or physical validation is claimed by these
baseline results. See the fork's `doc/Kinexis-baseline.md` for build instructions.

**Simulation progress (2026-11-26):** the fork now contains a standalone C++17
kinematics harness under `tools/kinexis_sim`, with an explicit virtual bed
fixture, forward/inverse plane reconstruction, nozzle-tip rigid transforms,
and limits/rate checks for extrusion and non-extruding moves. Disabled and
zero-pose identity are tested within its motion representation. This does not
yet establish slicer G-code equivalence. The support model assumes ideal
vertical actuators with sliding contacts; the real Duet linkage and firmware
configuration remain unmeasured. Collision checks, tool solids, 3D motion
preview, and slicer integration are still open. The foundation follow-up CI
passed on `de3458760f99f4c8a14d397f6dec4a51d418e3ac`
([run 45332556022](https://github.com/slogan87/kinexis-slicer/actions/runs/45332556022)).
GUI retry displayed the L-bracket but interaction failed with Windows access
denied; GUI slice/export acceptance remains open.
The simulation commit `4e4c81647f171575e42b306b583786ba72634c54` passed its
Windows and Ubuntu CI jobs
([run 45694082655](https://github.com/slogan87/kinexis-slicer/actions/runs/45694082655)).
Locally, all 3 Windows CTest groups passed, including 225 C++ numerical and
validation checks and the Python command-line rejection tests.

**Planar replay progress (2026-11-27):** `kinexis-gcode-check` now decodes a
restricted, explicit G-code subset into simulator motion, tracking XYZ/E modes,
G92 offsets, retractions and dwells. The real L-bracket export replays 10,009
moves. Disabled and zero-tilt adapter paths preserve the entire source file
byte-for-byte after validation. All five local test groups passed, including
246 C++ checks and a fresh export from the built PrusaSlicer CLI. Standalone CI
uses the checked-in real export; native Windows CI also regenerates it.
This closes the first adapter-level planar regression, not the production
slicer's non-planar integration gate. Homing paths, heater waits, controller
dynamics and collision geometry remain outside the replay model. Unsupported
commands are rejected rather than skipped. Nonzero-tilt G-code generation is
still unimplemented; the adapter report never marks output printer-safe.

**Height-map trajectory progress (2026-11-27):** the standalone
`kinexis-coupon` generator now produces a two-layer quadratic-surface raster
with per-point Z and bed orientation. Its default software fixture has 2,730
samples. Geometry is subdivided using conservative bounds for linear machine
axis interpolation; local-tangent deposition, normal alignment, point travel
clearance and actuator/XYZ/E speed limits are checked. All six local test
groups passed, including independent reconstruction of interior motion and a
separate deposition integral. This is a sparse diagnostic trajectory with no
substrate/support or printable first-layer solution. Tool-body collisions,
controller dynamics, general mesh warping and nonzero-tilt printer output
remain unimplemented. Phase 2's physical coupon acceptance is still open.

**Virtual scene progress (2026-11-27):** `kinexis-scene-check` now places the
trajectory on a matched 2 mm substrate and checks finite tip/nozzle/hotend
primitives against a bed plane, substrate/material envelope, bed-fixed boxes
and world-fixed boxes across complete interpolated intervals. It rejects
uncertain overlaps and deliberate collisions, including mid-segment obstacles.
The default virtual scene passes 2,730 intervals and exports a watertight
4,096-triangle substrate with a 0.00060625 mm surface bound. All seven local
test groups pass. These fixtures are not measured hardware. Substrate
manufacturing, tip contact with all prior printed material, complete printer
geometry and physical commissioning remain open; `printer_safe` stays false.

**Chronological material progress (2026-11-27):** scene preflight now checks
the tip disk against deposited bead cells in time order, with conservative
continuous interval bounds. The default coupon has 10 tracks and 2,560 cells.
Only the active monotone straight track and stationary/vertical lift-off from
its fresh endpoint permit contact. Unrelated crossings, low lateral dragging,
low pose changes, reversals, excess priming and unrecovered extrusion reject.
All eight local test groups pass. This closes the first sparse-coupon
prior-track regression; arbitrary joins, physical bead behaviour, substrate
manufacturing and nonzero-tilt firmware export remain open.
The full native Windows build and fresh-export CI also passed on
`443875bbb07a563b2a6b84e65f24bab15e5090d5`
([run 45960077844](https://github.com/slogan87/kinexis-slicer/actions/runs/45960077844)).

A draft planar manufacturing preview for the matched substrate also exported
and replayed 1,243 moves with exact disabled/zero-tilt identity. It uses isolated
virtual CLI defaults and is not a commissioned job. The next gate is the fit
between the manufactured planar stair-step top and the ideal curved first
layer, followed by coordinate registration and a real printer profile. The
ideal STL's mesh bound alone does not establish that manufacturing fit.

**Manufactured-interface assessment (2026-11-28):** a bounded rounded-strip
surface model now reconstructs planar G-code deposition and checks the entire
conservative first-layer footprint using adaptive cell bounds. It rejects
missing support and unresolved endpoint coverage. The direct curved-base
0.05 mm plan fails the fixed virtual 0.15–0.25 mm gap limits; a 0.025 mm rear-seam
experiment remains uncertain. A flat-base/flat-first-layer control passes at
roughly 0.195–0.221 mm. All ten local test groups pass, including fresh native
generation, replay and assessment of the passing/rejected cases. A gradual
planar-to-curved transition is the next implementation gate; it is not yet
implemented or validated. Physical registration and bead calibration remain open.

### First deliverable: software simulation for Duet/RRF

The first runnable motion target is a three-actuator-bed simulation, independent
of a connected printer. Use a small fixed STL corpus (square/cube, overhang
L-bracket, and the existing cylinder-head regression). Store explicit simulated
actuator contact points, pivot, axis names, travel limits, and speed limits with
the fixtures. These are test values until physical measurements are available.

The simulation acceptance gate must check:

1. Disabled and zero-tilt transforms preserve the baseline planar motion and
   extrusion, with any permitted metadata differences explicitly excluded.
2. Positive/negative pitch, roll, and combined poses match independently
   calculated actuator heights and a forward/inverse pose round trip.
3. Extrusion, travel, retract/lift, and pose-transition moves remain finite and
   respect configured XYZ/actuator limits and motion rates. Reject bad output.
4. The 3D preview agrees with reconstructed machine motion and exposes the
   unvalidated collision assumptions; it must not label a path machine-safe
   merely because its coordinates are finite and non-negative.
5. RRF command dialect and actuator synchronization are checked against the
   eventual firmware configuration before hardware use. Software success does
   not close the commissioning or physical-print gates.

### Engineering corrections to the initial proposal

The transforms must cover travel moves, retractions, layer changes, wipe paths,
and any arc output, as well as extrusion. Subdivide curved moves to a specified
position/orientation tolerance; warping just segment endpoints is insufficient.

`det(Dφ)` describes local volume change, but is not by itself a complete
deposition rule. Derive extrusion from transformed segment length and deposited
cross-section/layer spacing, and validate conservation on test coupons. A
height-map shear has determinant one even when a surface path length changes.
Do not silently clamp tilt after warping positions: any orientation adjustment
must be checked again for geometry, clearance, and machine feasibility.

PrusaSlicer's entire pipeline assumes **flat layers**: slice the mesh with
horizontal planes, generate 2D toolpaths per layer, emit X/Y moves at a fixed Z.
Fighting that assumption everywhere is how you drown.

The winning architecture keeps Prusa's planar core **untouched** and brackets it
with two transforms:

```
   your mesh ──►  PRE-DEFORM (inverse warp φ⁻¹)  ──►  PrusaSlicer (unmodified,
                                                       flat slicing + perimeters
                                                       + infill + supports)
                                                            │
                                                            ▼
   5-axis G-code  ◄──  POST-DEFORM at G-code export:  every extrusion point
                       (x, y, layer_z) ──► φ(x,y,z) = (X,Y,Z), nozzle tilt
                       (A,B) from the warp's surface normal, flow scaled by the
                       local Jacobian, collision-checked.
```

- A smooth **deformation field φ** maps flat build space to the curved target
  space (and back). Pre-deforming the mesh by φ⁻¹ means that when Prusa slices it
  flat and we warp the toolpaths back by φ, the flat layers become the desired
  **curved** layers and the part comes out the right shape.
- You inherit **all** of Prusa's perimeter/infill/support/seam quality for free.
- The only new core-adjacent code is: the warp, the orientation math, flow
  compensation, 5-axis G-code, and collision/kinematics.

This is **Approach A (deformation)**. It handles a large, useful class of parts
(overhang reduction on shells, conformal surfaces, curved bridging) and gets you
a working, high-quality 5-axis slicer fastest.

**Approach B (native curved-layer slicing)** — slicing against curved surfaces
inside `TriangleMeshSlicer`, generating toolpaths in a surface parameterization —
is the deeper change needed for arbitrary topology where a single warp breaks
down. Build it *after* A, reusing the same 3D+orientation toolpath/G-code layer.

**Invariant to design in from day one:** toolpaths and G-code carry **per-point Z
and per-point orientation**. In Approach A this lives only at the G-code export
stage (ExtrusionPath stays 2D through Prusa's pipeline — far less invasive). In
Approach B it becomes native. Design the export/orientation layer so both feed it.

---

## 1. PrusaSlicer pipeline primer (where to cut)

`libslic3r` is the core (no GUI). Key stages and files:

| Stage | Classes / files | Notes for us |
|---|---|---|
| Model | `Model`, `ModelObject`, `ModelVolume`, `TriangleMesh` (`its` indexed set) | Where we inject the **pre-deform**. |
| Slice to layers | `TriangleMeshSlicer` / `slice_mesh_ex`, `PrintObject::slice()` → `Layer`, `LayerRegion`, `LayerSlices` (ExPolygons at constant Z) | The **planar assumption** lives here. Untouched in A; replaced in B. |
| Perimeters | `PerimeterGenerator`, `Arachne::WallToolPaths` | Keep as-is — this is Prusa's quality. |
| Infill | `Fill*` classes | Keep as-is. |
| Supports | `SupportMaterial`, `TreeSupport`/`OrganicSupport` | Keep as-is (this is what we spent 20 builds failing to match). |
| Seam | `SeamPlacer` | Keep; revisit for non-planar later. |
| Toolpaths | `ExtrusionEntity` → `ExtrusionPath`/`ExtrusionLoop` (2D `Points` + the `Layer`'s `print_z`) | **2D today.** In A we read these and warp at export. |
| G-code | `GCodeGenerator` (formerly `GCode`), `GCodeWriter` | **Primary injection point for A.** Extend the writer with Z-per-point + A/B axes. |
| Config | `PrintConfig`, `ConfigOptionXXX`, profiles | Add non-planar + machine-kinematics options here. |

The single highest-leverage fact: in Approach A you intercept at
**`GCodeGenerator`/`GCodeWriter`**, where 2D extrusion points + the layer's Z are
turned into machine moves. That's where φ, orientation, flow scaling, and the
5-axis output plug in — the rest of Prusa is untouched.

---

## 2. Phased implementation

Honest magnitude: this is a multi-month effort. Phasing keeps each step
independently testable and always leaves you with something that runs.

### Phase 0 — Fork, build, hygiene (foundation)
- Use the existing `slogan87/kinexis-slicer` fork of `prusa3d/PrusaSlicer`, keep
  full git history, and add `upstream` for periodic rebases.
- Get it building on your platform via Prusa's dep bundles / `build_linux.sh`
  (Boost, TBB, CGAL, Eigen, wxWidgets, OpenVDB, …). This alone is a real task.
- CI that builds the fork. Brand as Kinexis (later; don't churn early).
- **Rule:** keep every change modular and clearly fenced (`// KINEXIS:` blocks or
  separate files) so you can keep merging upstream. Never scatter edits.

### Phase 1 — 3D + orientation output plumbing (de-risk the machine first)
Before any non-planar math, prove you can drive the machine.
- Extend `GCodeWriter` with per-point XYZ and a `GCodeConfig`-driven
  kinematic/post-transform hook. First simulate the three-point bed's configured
  linear actuator axes (e.g. U/V/W); A/B words alone do not drive that machine.
- Add a **machine-kinematics** module, starting with the three-point tilting bed
  from Kinexis. Given a desired nozzle position and bed pose, produce axis values
  and reject unreachable poses. Trunnion and tilting-toolhead implementations
  (including tool-length compensation) follow after the first target works.
- Round-trip test: slice a normal flat part, run it through the new 3D/orientation
  path with **zero tilt**, confirm byte-for-byte-equivalent motion. This proves
  the plumbing without changing results.
- Output targets, in order: a deterministic software simulation, Duet/RRF
  three-actuator bed output, then Klipper. Use Open5x as a reference, but do
  not make its firmware choice a prerequisite for Kinexis.

### Phase 2 — Deformation-based non-planar (Approach A, the big win)
- Define the **deformation field** φ: start with a height-map warp
  `z' = z + h(x,y)` (raise/curve layers over a base surface), then generalize to a
  full 3D field. Must be smooth, invertible over the build region, and
  orientation-computable (need ∇φ for the surface normal → nozzle tilt).
- **Pre-deform** the mesh by φ⁻¹ before handing it to `PrintObject::slice()`.
- At **G-code export**, for each extrusion point `(x, y, print_z)`:
  1. `(X,Y,Z) = φ(x,y,print_z)` — the real curved position.
  2. Nozzle orientation = normal of the deformed layer surface at that point
     (from ∇φ) → `(A,B)`; validate against machine limits. Any adjusted
     orientation requires renewed feasibility and clearance checks.
  3. **Flow compensation:** derive extrusion from transformed segment length,
     deposited cross-section, and layer spacing. Use the Jacobian to analyze
     the deformation, but do not use its determinant alone as the flow rule.
  4. Emit the 5-axis move.
- Field authoring: auto-fit φ to reduce overhangs / follow a top surface
  (reuse Kinexis's overhang + top-surface analysis), plus manual control. Partition
  into multiple fields/regions where one global warp can't cover the part.

### Phase 3 — Collision + kinematic feasibility (port Kinexis IP)
- Port Kinexis's **nozzle-vs-part clearance** and **reachability** checks as a
  validation/adjustment pass over the 3D toolpaths: nozzle body, heater block, and
  gantry vs. already-printed material and the tilted part.
- On collision/unreachable: locally reduce tilt, re-order, or fall back to planar
  for that region. Surface warnings in the UI (Kinexis already models these).

### Phase 4 — Native curved-layer slicing (Approach B, hardest cases)
- Where a single deformation can't represent the target (undercuts, high-genus,
  wildly varying curvature): add curved-surface slicing in/next to
  `TriangleMeshSlicer` — iso-surfaces of a scalar field, or successive geodesic
  offsets of a base surface.
- Generate perimeters/infill in a **local surface parameterization**, then lift to
  3D — reusing the Phase 1–2 orientation + G-code layer unchanged.
- This is a genuine core extension; only invest once A is delivering value.

### Phase 5 — UI & preview
- Non-planar **preview** in the GUI: the current layer viewer assumes flat Z
  bands. Add curved-layer / 3D-path rendering and a tilt indicator (you built a
  version of this in Kinexis — same concepts, wxWidgets/OpenGL this time).
- Field-authoring UI, machine setup (kinematics, tool length, limits), feasibility
  warnings.

---

## 3. What to port from Kinexis (nothing is wasted)

The Rust **slicing** code retires (Prusa replaces it), but the 5-axis IP becomes
the spec and gets reimplemented in C++:

| Kinexis module | Fate |
|---|---|
| Planar slicing, perimeters, infill, supports | **Retire** — Prusa does these far better. |
| Tilt-band planner / auto-suggest from overhang & top-surface analysis | **Port** → the field-authoring / overhang-reduction logic in Phase 2. |
| Kinematics: 3-point bed, trunnion, tilting head + tool-length comp | **Port** → Phase 1 kinematics module. |
| Nozzle-collision & reachability checks | **Port** → Phase 3. |
| Machine-profile modeling, feasibility warnings | **Port** → Phase 3/5. |
| Firmware-aware output (RRF/Marlin/Klipper/LinuxCNC) | **Port/adapt** → Phase 1 post-processors (Duet/RRF first; Klipper last). |

Treat the Kinexis repo as the **reference design + test cases** for the port.

---

## 4. Risks & open questions
- **Flow compensation under warp** is the make-or-break print-quality detail —
  budget real tuning time and test coupons.
- **Upstream drift:** Prusa moves fast. Modular changes + regular `upstream`
  rebases are non-negotiable or you'll fork off into an unmaintainable island.
- **Collision is genuinely hard** in continuous 5-axis; expect to iterate.
- **Build complexity:** getting a PrusaSlicer fork building is itself a Phase-0
  project; don't underestimate it.
- **Hardware/firmware loop:** simulation is the first gate. Physical print
  validation must wait for the Duet/RRF machine to be built and commissioned;
  Klipper is a later target, not a prerequisite.

## 5. Original implementation sequence (historical)

For current tasks and completion status, use the
[current implementation checklist](#current-implementation-checklist-2026-12-10).
The sequence below records the initial plan, not the present backlog.
1. Use the existing Kinexis PrusaSlicer fork and get it building locally + in CI (Phase 0).
2. Stand up the kinematics + 5-axis `GCodeWriter` and prove the zero-tilt
   round-trip (Phase 1) — this de-risks everything downstream.
3. Prototype the simplest height-map warp end-to-end on one test part (Phase 2 MVP):
   pre-deform → Prusa slice → warp toolpaths at export → software validation;
   print on Duet/RRF once the machine is built and commissioned.
4. Only then generalize the field, add collision, and tackle native curved slicing.

---

*This plan lives in the Kinexis (Rust) repo as the bridge document; carry it into
the new PrusaSlicer fork and evolve it there.*

## 2026-11-28: gradual transition software fixture

Implemented a flat first layer progressing to full curvature over 24 sparse
layers in `tools/kinexis_sim/fixtures/transition-coupon.cfg`. Variable-spacing
extrusion and explicit layer metadata accompany the geometry. Conservative
interlayer bounds are 0.177368–0.247342 mm within configured 0.15–0.25 mm.
All eleven local test groups pass, including independent interpolation/dose
checks, chronological material/scene preflight and a newly sliced flat-base
first-interface assessment. See `tools/kinexis_sim/TRANSITION_MODEL.md` in the
fork. This is a software fixture; general production slicing, firmware output
and physical Duet/RRF commissioning remain open. Klipper stays last.

## 2026-11-30: native infill integration boundary

Added an opt-in `KINEXIS_NATIVE_DIAGNOSTICS` target connecting real
`libslic3r::FillAlignedRectilinear` paths to the transition planner. The planner
now accepts explicit bed-local straight paths and preserves all native path
endpoints, order and direction over the layer schedule. Scene/history preflight
and optional actual planar substrate-fit checks precede successful output.
Connected native paths reject as unsupported.

See `tools/kinexis_native/README.md` in the fork for build commands, verification
and limitations. This integrates one native infill stage, not a complete sliced
object or the production GCodeWriter. Full-object role/flow handling, joined
paths, physical Duet/RRF commissioning and firmware export remain open.

Local verification passed all eleven standalone groups, including native path
fit against a freshly sliced substrate, plus four native integration cases.
The fixture preserves three native paths across 24 layers (72 tracks and
25,462 motion samples); modeled volume is 119.103885 mm³.

### Restricted sliced-object bridge

The native diagnostic now has `--object`: a rectangular mesh is processed
through Print/PrintObject with explicit 20% aligned sparse infill. All layer
extrusion leaves are checked for supported roles, width, height, registration
and native rounded-bead flow. Every layer must have identical straight paths
in collection order. Perimeters, supports, thin paths, turns and changing
layouts reject; no path is filtered to make a job pass.

The native source supplies five paths per layer, giving 120 tracks over 24
layers and 38,878 retimed samples. A relative flow ratio of about 0.892699
preserves native planar volume; curved dose and its error bound use that same
ratio while collision envelopes keep full nominal bead dimensions. Modeled
volume is 177.167731 mm3 with error bound 0.082198 mm3. This is an explicit
relative-flow model, not validation of real curved bead shape or support.

See the native diagnostic README for commands and restrictions. This remains
an opt-in software fixture without general model import, production
GCodeWriter export, GUI settings or physical printer approval.

### Per-layer native paths and tapered object

The adapter now preserves each native layer's paths instead of repeating a
reference layer. `--object-taper` slices a mesh with 20% narrowing in X and
passes actual shrinking paths through transition, scene/history and substrate
fit checks. Every upper centerline must be contained within one collinear
preceding-layer centerline; new lanes, overhanging endpoints, perpendicular
crossings, missing or empty layers reject. Disappearing lanes are supported
without removing their previously deposited material from collision history.

This virtual centerline criterion is reported separately from physical bead
support, which remains unvalidated. Existing dose, spacing, motion and scene
gates remain mandatory. Native planar flow and source path order are preserved
per layer. The taper produces 120 tracks and 31,106 samples, with modeled volume
157.299089 mm3 and dose error bound 0.075024 mm3. All eleven local standalone
groups and seven native cases pass, including a freshly sliced substrate.

Production export, arbitrary models/path roles, real bead support and Duet/RRF
commissioning remain open. Details are in `tools/kinexis_native/README.md`.

### Controlled binary STL import

`--stl INPUT.stl` now feeds a user-supplied planar precursor into the native
object/transition diagnostic. Coordinates and winding are retained without
automatic scaling, centering or repair. Binary STL input is capped at 10,000
facets and 500,084 bytes. Exact length, finite data, domain/height registration,
closed consistently wound topology, vertex fans, one connected shell and
positive signed volume are checked before native slicing. CGAL validation must
preserve every triangle, reject self-intersections and confirm a bounded volume.

Successful imports still require supported native roles/flow, preceding-layer
centerline support, bounded motion, chronological scene clearance and optional
first-interface fit. A valid mesh does not imply a supported job. Source Z is
zero through the configured planar height; substrate thickness is separate.
The transition then changes layer Z/pose, so the STL is precursor geometry.

Independent binary box/taper fixtures and malformed/open/reversed/disconnected/
pinched/self-intersecting and misregistered controls pass eleven native cases.
Input bytes remain unchanged. Fresh-substrate integration also checks an
imported taper. ASCII STL/3MF, mesh repair, general path roles, production export
and physical bead support remain open. See `tools/kinexis_native/README.md`.

## 2026-12-02: checked native motion export

The full Windows baseline for commit 33ac6a7fb passed. Native/imported models
now support `--csv NEW_FILE` after all scene/history and substrate-fit checks
pass; CSV export requires `--fit`. The new file contains every retimed sample:
bed-local/world coordinates, absolute actuator commands, extrusion, pose,
layer/curvature context, relative flow and incoming error bounds. Exclusive
creation prevents overwriting existing files, including concurrent exports
targeting the same filename. Export failures return nonzero without a success
report and attempt cleanup of the new partial file.

Fourteen native regression cases pass, including independent row-by-row geometry,
actuator, dose and speed checks, rejected-job output preservation and concurrent
creation. Fresh-substrate integration passes through imported taper CSV export.
A local sample contains 31,106 samples and 120 tracks. This is diagnostic data,
not production G-code; physical bead support and firmware export remain open.
See `tools/kinexis_native/README.md` for the schema and commands.

## 2026-12-04: bounded perimeters and joined infill

Added explicit native profiles `--object-outline` (single classic perimeter,
zero infill) and `--object-joined` (connected 20% aligned infill). Binary STL
imports can select `--outline` or `--joined-infill`. Native paths remain intact;
no vertices or legs are filtered to make them pass. Only axis-aligned right-angle
turns, constant flow and legs at least four bead widths long are supported.

Material replay assigns each leg a distinct identity. Contact with the previous
leg is permitted only when both bounded tip/cell footprints lie inside a local
radius of two bead widths around the shared vertex. A validated closing seam
has a similarly local first-leg exception. Other material, including non-adjacent
legs of the same path, remains checked. Joined intervals are limited to a quarter
bead width in XY. Tests reject non-adjacent self-crossings, absent seam permission,
forged identities, short/disconnected legs and oversized tools.

First-interface fit now follows individual leg footprints rather than filling
the bounding-box interior of a loop. Joined centerline support allows 2e-6 mm
native-grid variation (independent paths retain 1e-8 mm), without snapping source
coordinates or relaxing motion bounds. CSV adds path/leg/closing metadata.

All eleven core groups and seventeen native cases pass locally, including fresh
substrate slicing and CSV export for native/imported profiles. The rectangular
outline produces 96 legs and 21,786 samples; native connected infill produces
216 legs and 42,353 samples over 24 layers.

Mixed wall/infill contact remains rejected, as do unsupported angles, variable
flow loops and laterally shifting walls without established support. Corner
pressure, thermal behavior, acceleration/blending and physical seam behavior
remain unvalidated. There is still no production printer G-code export.

## 2026-12-04: bounded mixed wall/infill contact

Added `--object-mixed` and imported-STL `--mixed`: one closed classic rectangular
wall followed by 10% independent straight aligned infill, with zero anchors and
configured overlap. The native box has 216 legs and 39,156 samples over 24 layers.
Every native path and relative flow is retained. Existing outline/connected-infill
profiles stay separate; their combination and the original general mixed fixture
remain rejection controls.

Replay authorizes endpoint contact only against a completed same-layer wall's
specific perpendicular leg. Both bounded tip and old cell must fit within a
radius of two bead widths about the endpoint's wall projection. Corners are
excluded; landing/departure are fixed-pose vertical moves, and identity cannot be
reacquired. Other walls, layers and infill remain checked. Native rounded-bead
spacing defines the minimum endpoint distance; source coordinates are unchanged.
CSV adds wall/fill identities; JSON reports mixed roles and local-contact counts.

All eleven core test groups pass locally, including ten fresh-substrate native/
imported profiles. Nineteen native cases and 65 chronological material checks
pass, including forged references, wrong layers, interrupted/reacquired contact,
invalid landing, open walls, invalid endpoints and an infill crossing. The prior
full Windows CI build for 6bd28684e passed; CI for this increment is tracked
separately. Documentation and the foundation patch include this increment.

General dense contact, multiple walls, solids, connected mixed infill, physical
bead adhesion/support and printer firmware export remain open. The next software
step is to extend checked material contact to adjacent beads/solid regions before
attempting general model slicing. Duet validation remains after software; Klipper
is last, matching the owner's machine plans.

## 2026-12-04: bounded adjacent dense raster

Added `--object-dense` and imported-STL `--dense`: 90% aligned straight infill
without walls or solid layers. A dedicated 8 by 4 mm coupon keeps all paths
inside the diagnostic resource budgets. Automatic small-area solid infill is
disabled explicitly; paths are not filtered or changed. The native/imported
box cases each have 19 lines per layer, 456 tracks and 32,867 checked samples.

Replay permits bounded contact only with the immediately preceding completed
raster lane on the same layer. Axis, span and flow must match; offsets progress
monotonically between native rounded-bead pitch and nominal width. Both tip and
old cell boxes must fit in a local two-width disk about the current projection
onto that neighbor. Unrelated/older lanes retain collision checks. Existing
landing/departure phases, dose, normals, support, scene, fit and work limits apply.
JSON reports adjacent contacts; positive CSV fill identities with zero wall
reference distinguish raster contact. Native source rows append the raster role.

All eleven core groups and twenty-one native cases pass locally, including
fresh-substrate checks/CSV for twelve native/imported profiles. Seventy-six
chronological checks include missing metadata, invalid pitch/span/flow/order,
crossings, unrelated material and intervening deposition. Alternating lane print
direction passes. The previous full Windows CI for c991b2b3c passed; this
increment's CI is tracked separately. The foundation patch is refreshed.

This remains a declared virtual fresh-bead contact model. Dense infill enclosed
by walls, general solid regions, shifted/crossed rasters, physical bead bonding
and production firmware export remain open. Next is bounded dense-raster/wall
integration, followed by solid-region roles, retaining software-first and Duet
before Klipper validation.

## 2026-12-04: dense raster inside a rectangular wall

Added `--object-dense-wall` and imported-STL `--dense-wall`, combining one closed
classic rectangular wall with 90% independent aligned infill. Every native path,
coordinate and flow is retained. The 8 by 4 mm, 24-layer native/imported boxes
produce 504 tracks and 38,548 samples. A dedicated fixture explicitly permits
20 million material work operations; the prior 10-million limit rejects this
case. Point/cell/index limits are unchanged and no candidates are skipped.

Dense contact is now an explicit sample/CSV role, consistent across vertical
landing, straight printing and vertical departure. Adjacent lanes must reference
the same completed wall, with matching axis/span/flow and monotone native-pitch
spacing. Dense endpoint projections may approach corners to one native bead
pitch; sparse endpoints retain two bead widths. Parallel wall contact is local
to the exact leg at pitch-through-width spacing, with both bounded boxes inside
the existing two-width projection disk. Other material and layers remain checked.

All eleven core groups and twenty-three native cases pass locally, including
fourteen fresh-substrate native/imported profiles through checked CSV export.
Eighty-two material checks cover combined contact, missing/forged roles, unknown
walls and overly close side lanes in addition to prior chronology controls.
Synthetic cases exercise parallel-wall contact; the native fixture clears its
side walls without that exception and exercises endpoint/adjacent contact.
The previous full Windows CI for 931835fb6 passed. CI for this increment is
tracked separately; the foundation patch and diagnostic preview are refreshed.

General solid regions, multiple walls, connected dense infill, arbitrary meshes,
physical bead bonding/support and production firmware export remain open. The
next software increment is explicit solid-region roles within bounded raster
geometry. Hardware order remains Duet after software, then Klipper last.

## 2026-12-08: bounded native single-layer solid roles

Added `--object-solid` and imported-STL `--solid` for an 8 by 4 mm, single flat
0.2 mm plate with 100% solid fill and no walls. Both external patterns use native
Monotonic Lines; connected paths, other roles and unsupported schedules reject.
The profile explicitly requests 0.38 mm widths within a 0.4 mm collision envelope.
Native solid-spacing adjustment is preserved: 23 solid-infill lines, 1,590 checked
samples, adjusted width about 0.390746 mm and rho about 0.869565.

Source rows and checked CSV add solid-role and actual-width metadata, retained
through landing/printing/departure. Role 1 means native solid infill, 2 top solid
infill; legacy paths retain zero role/width. Replay independently relates actual
width to rounded-bead flow and uses that width for the minimum solid-lane pitch.
All collision boxes, contact-radius size gates and fit footprints retain the
full configured width. Native float32 dimension/area rounding is accounted for
in independent dose tests; extrusion itself preserves the native source flow.

All eleven core groups, twenty-six native cases and ninety-two material checks
pass locally. Native and independent binary-plate paths pass role/width, timing,
CSV and dose controls; freshly sliced substrate integration covers sixteen
native/imported profiles. Controls reject missing/forged metadata, unsupported
layers/curvature, width envelopes, flow mismatches and incompatible modifiers.
The previous full Windows build for 6ad6a8c68 passed; this increment's CI is
tracked separately. Checked solid CSV/JSON and the foundation patch are refreshed.

This validates a single planar solid layer before attempting a solid stack.
Multilayer or curved solid support, solid/sparse boundaries, solid walls and
physical solid coverage/bonding remain open. Next is bounded multilayer solid
layout/support; hardware remains software first, then Duet, with Klipper last.

## 2026-12-08: two-layer solid strip support

Added `--object-solid-stack` and imported-STL `--solid-stack` for exactly two
planar solid layers. Both layers are external surfaces, so native Monotonic Lines
produces unconnected bottom/top paths with no core fill-pattern changes or path
filtering. The 8 by 4 by 0.4 mm plate has 23 bottom and 11 perpendicular top lines:
34 tracks and 3,053 samples. Actual widths are about 0.390746 and 0.406556 mm;
the dedicated fixture uses a conservative 0.42 mm collision-width envelope.

Every upper solid centerline must be fully covered by a union of preceding
native-width rectangular support strips, contracted on all four sides by twice
the configured position tolerance plus 2e-6 mm. Segment/rectangle parameter
intervals must cover [0,1], not just endpoints or isolated crossings. No end caps,
nominal-width expansion or physical bead-patch guarantee are inferred. Replay
repeats the check against completed preceding-layer solid lanes only. Gaps,
overhangs, excess uncertainty, invalid coordinates, sparse/future support and
dropped upper roles reject. Ordinary paths retain collinear support rules, and
no earlier-layer collision exception is added.

Native JSON reports the strip-support flag, contraction and replay check count
(11 for this fixture). Source coordinates, roles, widths, layer order and native
flow remain unchanged. Independent native/imported tests verify fixture interval
coverage, CSV dose/timing, provenance and fresh substrate fit. All eleven core
groups, twenty-nine native cases and 105 material checks pass locally; fresh
substrate integration covers eighteen native/imported profiles. CI is tracked
separately. Checked stack CSV/JSON and the foundation patch are refreshed.

This establishes a bounded virtual two-layer centerline-support gate, not full
upper-bead coverage, physical bonding or load support. Longer internal-solid
stacks, connected patterns, solid/sparse boundaries, walls and curved solid
layers remain open. Next is internal solid patterns and longer bounded stacks;
hardware order remains software first, Duet next and Klipper last.

## 2026-12-09: three-layer requested-full-density interior

Added `--object-solid-volume` and imported-STL `--solid-volume` for exactly three
planar layers. Native bottom/interior/top collections contain 23/11/23 independent
lines: 57 tracks and 4,640 samples. All source points, directions, widths, order
and native extrusion are retained. The profile requests 100% rectilinear interior
infill with 0.38 mm width and zero anchors; the native interior remains classified
as InternalInfill, represented distinctly by protocol role 3 between roles 1/2.
The bridge verifies the requested region density and restricts role 3 to layer 2.
This is not a physical density or void-free coverage certificate.

The same contracted-strip support criterion now checks both upper layers against
the immediately preceding completed material. The fixture's 0.002 mm numerical
position budget gives 0.004002 mm contraction. Increasing it to 0.005 mm creates
middle-layer gaps and rejects. Replay cannot borrow older bottom-layer support
when the middle is missing or insufficient. Existing dose, body/history, source
width-envelope and substrate-fit checks stay mandatory; no contact exception is
added. Numerical budgets remain virtual assumptions, not measured calibration.

Source inspection found that forcing native solid-infill-every-layer instead
selects adaptive Ensuring MultiPaths with variable-width parts and connectors.
These remain explicitly unsupported. The `--object-solid-adaptive` regression
control rejects the whole entity at layer 2 with bounded diagnostics, without
filtering parts or producing checked motion. Existing review files are preserved.
This increment establishes the three-layer full-density preset; it does not claim
adaptive internal-solid connector support.

All eleven core groups, thirty-three native cases and 113 material checks pass
locally, including role provenance, native dose/timing, uncertainty, missing-middle
support and adaptive rejection. Fresh-substrate integration covers twenty native/
imported profiles. The previous full Windows baseline for a7d83b6fe passed; current
CI is tracked separately. Checked volume CSV/JSON and the foundation patch are
refreshed. Next is bounded adaptive variable-width MultiPath/connector support;
curved layers and physical bonding remain open. Duet still follows software,
with Klipper last.

## 2026-12-09: adaptive native chain geometry gate

The adaptive control now extracts and validates all three native MultiPath parts
and all 25 segments without changing widths, flow, endpoints or order. A bounded
geometry module checks part continuity, monotone raster lanes, short diagonal/
perpendicular connectors, turns, flow consistency and self-intersections. The
native fixture's 13 long lanes and 12 short connectors pass. The narrow edge-row
spacing is modeled explicitly rather than forced into the independent-raster
pitch rule. Contact candidates are restricted to local continuation and adjacent
rows; future/self/non-neighbor entries receive no blanket permission.

Motion/export remains blocked: geometry alone cannot authorize nozzle contact
with previously deposited material. The planner explicitly rejects adaptive
provenance, and native extraction reports the successful geometry check followed
by the pending chronological validation. Existing output files are preserved.
Next: replay each completed adaptive leg with its native part/width/flow identity,
check preceding-layer support, then authorize only bounded local/neighbor contact
against actual historical cells. Only after that may adaptive checked CSV output
be enabled. This increment does not claim adaptive motion or physical readiness.

Local validation: twelve core CTest groups pass, including 384 adaptive geometry
checks; all 33 native cases pass. Previous commit a5c616eb3 passed both simulation
and full Windows baseline CI. Adaptive motion is still intentionally blocked.

## 2026-12-11: generated native/imported adaptive preflight

Added `--object-adaptive-check` and imported-STL `--adaptive-check`, generating
the actual native bottom and adaptive middle sequence with all 25 segments and
three native width/flow parts intact. The 0.1 mm virtual tip fixture checks
3,579 samples, 1,982 adaptive intervals, completed lower support, bounded local/
neighbor contact, staged landing/departure, machine rates and static tool/fixture
clearance. Only 13 long completed raster lanes can support the 23 top-source
paths; connectors do not qualify. The top layer is not deposited.

Preflight emits JSON only. Checked CSV and firmware remain blocked, the existing
0.2 mm tip overlap still rejects, and no scene defaults are changed. Native and
independently imported fixtures verify provenance, continuity, per-part native
dose and actual substrate fit. All 12 standalone groups, 635 adaptive checks
and all 36 native cases passed, including fresh native/imported substrate checks.
The accumulated software foundation is prepared for merging into fork `master`.
This does not establish production output, curved adaptive paths or physical
Duet/RRF readiness. Full top motion and broader production integration remain.

## 2026-12-11: top deposition after the adaptive middle

`--adaptive-top` now extends native/imported adaptive preflight through the actual
native top layer: 5,171 checked samples, 23 top paths and 1,472 top deposition
intervals. The top checker replays the real predecessor instead of trusting
cached support, promotes only the 13 completed long adaptive lanes with retained
part/segment/path/leg provenance, and checks every upper path against those
immediately preceding strips. Borrowing older bottom support rejects.

The existing solid material checker now supports this internal validated
continuation, preserving prior bead boxes, E/retraction continuity and globally
fresh fill IDs. Top source fidelity, native per-path dose, chronology, contact,
travel, support, machine limits/rates and combined static scene checks all pass
for the explicit 0.1 mm virtual tip. The original middle-only preflight and
0.2 mm tip rejection remain unchanged. CSV/firmware and printer-safe claims stay
blocked; this is bounded software validation, not production machine output.

Local verification: 795 adaptive checks, all 12 standalone CTest groups and all
38 native cases pass, including fresh native/imported three-layer substrate
integration. Also made the two inaccessible inherited ASAN wrappers manual-only,
matching the other upstream templates; fork-owned CI stays enabled.


## 2026-12-11: complete adaptive diagnostic CSV

Enabled opt-in `--csv NEW_FILE` only for complete `--adaptive-top` native or
imported adaptive preflight with successful actual substrate fit. Source,
chronological contact/support, prior-material history, top departure, machine
limits/rates and combined static scene checks all precede exclusive file
creation. Middle-only mode still rejects CSV. The 0.1 mm virtual tip remains
explicit; the unchanged 0.2 mm scene continues to reject connector contact.

The complete ordered diagnostic contains 5,171 samples and retains native
part/segment metadata in two appended columns, alongside native width/flow,
path/leg/fill identity, world coordinates and actuator states. Independent
bottom/top paths use zero adaptive identities. Existing non-adaptive CSV schema
is unchanged. Firmware output and printer-safe claims remain false.

Native/imported CSV regression controls independently integrate each source
segment and top-path dose, verify source endpoints/order, identities and machine
rates, and preserve existing bytes after a fully valid job reaches the writer.
Rejection controls cover missing fit, bad actual fit, uncertainty, exhausted
material budgets, default-tip contact, incomplete stacks and missing output
parents without partial files. Fresh-substrate integration also exercises both
complete-stack exports. All 40 native cases and all 12 standalone groups pass
locally, retaining the 795 adaptive checks. Full Windows and cross-platform
simulation CI are tracked on this increment separately. The preceding top-layer
commit passed full Windows CI run 48710415766 before merge, and its merged tree
passed simulation CI run 48715146279. The portable patch and checked local
CSV/JSON review artifacts are refreshed.
