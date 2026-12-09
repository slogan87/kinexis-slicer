# Kinexis Windows migration baseline

The starting revision is `d9f1e73a32809fc21e481b8cfd8118ceedbe401e`, based on
PrusaSlicer 2.9.6. The initial changes establish Phase 0. Later additions provide
standalone nonplanar diagnostics and an opt-in native infill bridge; normal
PrusaSlicer GUI/export behavior remains unchanged.

## Build and verification

Use Windows x64, Visual Studio 2022 with C++ desktop tools, **C++ ATL for latest
v143 build tools (x86 & x64)**, and a Windows SDK,
Git, and **CMake 3.31.6**. The dependency recipes predate CMake 4; pinning the
tool avoids changing upstream dependency code simply to prepare a baseline.
CI installs the pinned CMake package with Python pip.
The build script initializes Visual Studio's x64 developer environment itself,
so Windows SDK libraries are found from a normal PowerShell session too.
If `atlbase.h` is missing, add `Microsoft.VisualStudio.Component.VC.ATL` through
Visual Studio Installer > Modify > Individual components. The script checks for
it before compiling. Installing this component requires Windows administrator
approval; it is not installed automatically by the build script.
Alternatively, pass `-AtlRoot C:/path/to/atlmfc` with matching Microsoft ATL
headers and x64 libraries from your Visual Studio toolset. That folder must
contain `include/atlbase.h` and `lib/x64/atls.lib`. Include/library search paths
are changed only for the invoked build commands and restored afterwards. Keep
SDK files outside version control; the script does not download or redistribute
them. This route supports workspace-local dependencies without changing the
Visual Studio installation.

```powershell
python -m pip install cmake==3.31.6
./scripts/kinexis-build.ps1 -Jobs 2
```

For a portable CMake installation, pass `-CMake C:/path/to/cmake.exe`.
The script builds Release dependencies, configures the GUI and unit tests,
builds the app, and runs CTest with failure output and JUnit results. The first
baseline targets STL input and excludes optional STEP/OpenCascade support.
Pass `-WithStep` consistently to every stage to include that CAD import stack.
Eigen's own tests/documentation are disabled; slicer unit tests stay enabled. Each
native command's exit code is checked. Individual stages can be resumed using
`-Stage ConfigureDeps`, `Deps`, `Configure`, `Build`, or `Test`.
The job limit also caps MSVC `/MP` fan-out through a temporary `_CL_` value;
the original environment value is restored after each command. This prevents
dependency projects from silently spawning a compiler per logical CPU.
Keep dependency downloads enabled for a fresh build. Build directories are
`deps/build-kinexis` and `build/kinexis-baseline` and are Git-ignored.

The fork-owned `Kinexis Windows baseline` workflow uses the same script. It is
independent of Prusa's reusable workflows and needs no repository secrets.
The application configuration is Release-only, matching the dependency bundle;
requesting Debug as well would require a second OpenVDB/Boost dependency build.
CI caches completed dependency bundles by compiler version and build inputs,
before compiling the app, so later app failures do not discard that setup work.
It must run successfully on the pushed revision before Phase 0 is complete.
The inherited Windows/macOS/Flatpak automation references an inaccessible Prusa
reusable-workflow repository. Those templates are manual-only, and the inherited
analysis schedule is disabled. They are retained for reference; they are not
working Kinexis CI. The fork-owned Windows baseline is the automatic build.

After build/tests pass, launch the generated GUI executable under
`build/kinexis-baseline/src/Release`, load a known STL, slice, and export a
normal planar job. Record the revision, tool versions, test results, executable
path, and visual result. A successful configure is not a successful build.

## Verification record (2026-11-24)

Local configuration used CMake 3.31.6, Visual Studio 2022 17.14, MSVC
14.44.35207, and Windows SDK 10.0.26100.0. The Release dependency bundle built
successfully, and the complete application/test build returned exit code zero.
The generated console executable started and exported
`test/overhang_lbracket.stl` from the Rust reference repository as planar G-code
with exit code zero. Its unsupported-bridge warning is expected for this fixture
with default supports disabled. This is a startup/export smoke test, not a
zero-tilt comparison or a physical-print validation.

GUI launch was attempted with an isolated workspace data directory. Visual
verification remains open: the Windows automation helper timed out on
`list_windows`, including after a kernel reset. Do not mark the GUI gate passed
from the CLI result.

All **7 CTest suites passed** locally (143.34 seconds, zero failures). The
fork-owned Windows workflow also passed on pushed commit
`549e65fd5c26acdd34d5362b6cfa6edadcf12e60`:
[run 45322490518](https://github.com/slogan87/kinexis-slicer/actions/runs/45322490518).
The optional workspace-local `-AtlRoot` path was verified by the successful
local application/test build and CTest run; that option was added after the
referenced CI revision. GUI verification still keeps the full Phase 0 gate open.

## Next gate

Update (2026-11-26): the final foundation follow-up commit
`de3458760f99f4c8a14d397f6dec4a51d418e3ac` passed
[CI run 45332556022](https://github.com/slogan87/kinexis-slicer/actions/runs/45332556022).
The GUI retry displayed the loaded L-bracket and configuration wizard, but
input failed with `GetCursorPos failed: Access is denied. (0x80070005)`.
Startup/model loading were observed; GUI slice/export remains unverified.

The first standalone C++ simulation is in
[`tools/kinexis_sim`](../tools/kinexis_sim/README.md). Its identity checks cover
the simulator representation, not PrusaSlicer's G-code pipeline. Its ideal
sliding-support fixture is not a physical machine profile.

Simulation commit `4e4c81647f171575e42b306b583786ba72634c54` passed
[Windows and Ubuntu CI](https://github.com/slogan87/kinexis-slicer/actions/runs/45694082655).
Its local Windows build passed all three CTest groups, including 225 C++ checks
and the command-line rejection suite. The parent PrusaSlicer GUI pipeline was
not changed by this standalone harness.

Planar adapter update (2026-11-27): local verification now passes five CTest
groups, including 246 C++ checks, modal G-code regression tests, and a fresh
PrusaSlicer CLI export. The 10,009-move L-bracket export is byte-identical after
both disabled and zero-tilt replay. Homing is counted but its path is explicitly
excluded from validation. This tests the external adapter; it adds no nonzero
tilt export to the PrusaSlicer GUI. The Windows baseline workflow now includes
fresh-export replay after the native app/tests are built.
Simulation-only pushes use the dedicated simulation workflow. Neither these
nor Markdown-only pushes restart an unchanged full PrusaSlicer build. Native changes still
run the Windows baseline, and `workflow_dispatch` can explicitly run the full
fresh-export integration on any development revision.

The first software-only height-map trajectory is now `kinexis-coupon`, with
its fixture and bound derivations under `tools/kinexis_sim`. All six local
test groups pass, including independent interpolation/volume tests and fresh
planar export identity. The default run emits 2,730 samples with conservative
position-error bound below 0.0047 mm. It is not a physical-print validation:
support/substrate, tool-body collisions and nonzero-tilt firmware export remain
open, and the result explicitly reports `printer_safe: false`.

The next software increment adds `kinexis-scene-check`: a matched 2 mm virtual
substrate, tip disk, nozzle/hotend capsules and fixed/moving box obstacles.
All seven local test groups pass, including watertight mesh tests and deliberate
mid-segment collisions. A default pass checks 2,730 intervals and can export
4,096 substrate triangles. This checks configured primitives only; substrate
manufacturing, chronological prior-track tip collisions and complete hardware
geometry remain open. See `tools/kinexis_sim/SCENE_GEOMETRY.md`.

Chronological tip/material preflight now passes the sparse supported coupon
with 10 tracks and 2,560 bounded bead cells. All eight local test groups pass,
including before/after material crossings and contact/retraction regressions.
`tip_vs_prior_tracks_checked` is now true for this bounded coupon model;
`printer_safe` remains false. Contact rules and limitations are documented in
`tools/kinexis_sim/MATERIAL_MODEL.md`; general joins and physical calibration
remain separate gates.

The full native Windows build, original CTest suites, and fresh-export replay
also passed on `443875bbb07a563b2a6b84e65f24bab15e5090d5`:
[run 45960077844](https://github.com/slogan87/kinexis-slicer/actions/runs/45960077844).

A separate virtual planar substrate preview exported and replayed 1,243 moves
with byte identity in both neutral modes. It does not close the manufacturing
gate: coordinate registration and fit between the planar stepped top and curved
first layer remain unvalidated. See
[`Kinexis-substrate-preview.md`](Kinexis-substrate-preview.md).

Surface-fit assessment is now implemented under `tools/kinexis_sim`. All ten
local test groups pass, including fresh native substrate generation/replay.
The curved manufacturing candidate is intentionally rejected/unproven; the
flat-interface control passes the unchanged model limits. A green test result
does not approve the complete curved job. The next gate is a checked
planar-to-curved transition; see `tools/kinexis_sim/SURFACE_FIT.md`.

Validation order is confirmed: software simulation first, Duet/RRF when the
three-actuator machine is built, then Klipper last. Record explicit simulator
fixtures and later the physical machine's axis names/signs, pivot, tool length,
and limits. Do not treat simulated measurements as commissioned hardware data.
Prove disabled and zero-tilt output equivalence on fixed fixtures
before enabling any nonzero tilt. Collision and reachability failures must
prevent export. Travel, wipes, retraction, and pose transitions need validation
alongside extrusion paths.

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
