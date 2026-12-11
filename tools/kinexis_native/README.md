# Native infill-to-transition diagnostic

This opt-in executable links real `libslic3r` and the bounded transition planner.
It generates aligned rectilinear fill for the configured rectangular domain,
with 20% density and disconnected anchors. Every returned two-point path is
passed to the planner in native order and direction, repeated identically over
all configured layers. There is no synthetic-row replacement or path filtering.
Default mode rejects joined polylines. Explicit joined/outline profiles use the
bounded corner and seam policy described below.

Configure the normal PrusaSlicer build with `-DKINEXIS_NATIVE_DIAGNOSTICS=ON`.
The default is OFF. Build target `kinexis-native-infill`, then run, for example
from the repository root on Windows:

```powershell
build/kinexis-baseline/tools/kinexis_native/Release/kinexis-native-infill.exe `
  tools/kinexis_sim/fixtures/virtual-bed.machine `
  tools/kinexis_sim/fixtures/transition-coupon.cfg `
  tools/kinexis_sim/fixtures/coupon.scene `
  --fit tools/kinexis_sim/fixtures/substrate-fit.cfg `
        tools/kinexis_sim/fixtures/substrate-flat-005.gcode
ctest --test-dir build/kinexis-baseline -C Release -R native-infill-transition --output-on-failure
```

The planner recalculates dose for its local-tangent rectangular-bead model and
variable vertical spacing. Native fill supplies XY geometry, not a calibrated
material dose. Source path coordinates and actual warped run endpoints/dose
appear in JSON only after complete scene/history checks succeed. With `--fit`,
the actual imported first-layer footprint must also pass assessment against the
specified planar substrate G-code. Without it, `first_interface_fit_checked` is
false. `--connected` enables bounded orthogonal native anchor connections in
the geometry-only fill diagnostic; no native path is silently separated.

The test independently integrates volume from native path coordinates and
checks that all paths retain their endpoints, order, direction and layer
schedule. It includes short-transition, resource-exhaustion, joined-path and
first-interface failure controls. Existing standalone regression tests still
run without the PrusaSlicer dependencies. Native CI opts into this target.

The default transition fixture produces three native paths, 72 deposited tracks
over 24 layers, and 25,462 motion samples. Modeled volume is 119.103885 mm³
with an integration bound of 0.049330 mm³; conservative planned spacing remains
0.177368–0.247342 mm. Native regression cases include the
stored planar substrate fit and rejection controls. To include a freshly sliced
substrate, configure the separate standalone build with both
`KINEXIS_SLICER_EXECUTABLE` and `KINEXIS_NATIVE_INFILL_EXECUTABLE`; its
`fresh-substrate-assessment` then checks the actual imported footprint too.

## Sliced rectangular object

Add `--object` to create a rectangular mesh and process it through `Print` and
`PrintObject` using explicit 20% aligned rectilinear infill, no perimeters and
no top/bottom solid layers. All extrusion leaves are visited in collection
order. Only ordinary internal infill with matching width/height and canonical
rounded-bead native flow is supported. Every layer's actual paths, directions
and flow are preserved. Upper paths must have established centerline support
from the preceding layer, as described below. Nothing is filtered out to pass.
Instance translation is explicitly 100,100; paths map back into the bed-local
model frame, matching the substrate fit registration. Variable layer heights,
perimeters, thin paths, native support extrusions and turns reject in the default
profile. Explicit outline/joined profiles are described below. Negative
controls are `--object-perimeters` and `--object-alternate`.

The object fixture supplies five paths per layer: 120 tracks and 38,878 samples.
Modeled transition volume is 177.167731 mm³ with error bound 0.082198 mm³.
Native regression cases check both source stages, taper, STL import and
rejection controls; the optional fresh-substrate regression checks all four too.

## Per-layer paths and taper

`--object-taper` slices a mesh whose X width decreases by 20% from bottom to
top. It supplies each native layer's paths directly to `make_coupon_layers`,
rather than repeating a reference layer. Track counts, order, endpoints and
flow may differ by layer. The taper fixture produces 120 tracks and 31,106
samples, with modeled volume 157.299089 mm³ and dose bound 0.075024 mm³.

The bounded support gate requires both endpoints of every upper straight path
to lie on and within one preceding-layer straight path. Collinearity and
longitudinal containment use a 1e-8 mm numerical tolerance for independent paths;
explicit joined paths use the native-grid tolerance described below. No paths are snapped
or extended. This admits shrinking centerlines and disappearing lanes. It
rejects a new lane, an overhanging endpoint, or a perpendicular crossing that
only has support at one point. Multiple prior paths are not merged to infer
coverage. Empty layers and mismatched layer counts also reject.

`centerline_support_checked: true` describes this virtual geometric criterion.
`physical_bead_support_validated: false` remains explicit: finite bead shape,
pressure, load and actual support coverage are not established by it. All
existing spacing, dose, cleared-travel and chronological collision gates remain
mandatory. Alternating native infill fails the centerline gate.

## Controlled binary STL import

Use `--stl INPUT.stl` instead of an object-fixture flag. The model is a planar
precursor: XY is already in bed-local millimeters, Z starts at zero and ends at
`layers*layer_height` (4.8 mm in the transition fixture). Substrate thickness
is separate. No centering, scaling, Z shift, orientation repair or mesh repair
is applied to the imported model. The transition subsequently changes its layer
Z and bed orientation; it does not preserve the precursor's original Z shape.

Only binary STL is supported, with 4–10,000 triangles, at most 500,084 bytes,
and exact header/count/length agreement. Facet attributes must be zero. Normal
values must be finite; orientation comes from triangle winding, not stored
normals. All vertex values must be finite, XY must fit the configured domain,
and Z registration/height must match the schedule (2e-6 mm numerical tolerance).

Identical vertex coordinates share indices without moving coordinates. The
loader rejects degenerate triangles, open/nonmanifold/inconsistently wound
edges, disconnected shells, nonmanifold vertex fans and nonpositive signed
volume. Native CGAL validation must preserve every triangle, find no
self-intersections and confirm a bounded volume. An uncertain conversion or
validation failure rejects; there is no repair fallback.

Valid meshes proceed through the same native 20% sparse-infill profile and all
path-role, width/height/flow, centerline-support, motion and scene checks. A
structurally valid STL may still produce unsupported paths and reject. `--fit`
adds the actual first-interface check as before. `stl_imported: true` and
`input_mesh_repaired: false` appear only in a successful imported report.

Tests independently construct binary box and tapered models, check their paths
and integrated dose, and verify input bytes stay unchanged. Rejection controls
cover ASCII/truncated/extra/oversized data, facet attributes, nonfinite values,
bad winding, open and disconnected shells, pinched vertices, self-intersections,
out-of-domain/shifted geometry and invalid CLI combinations. Fresh-substrate
integration includes an independently generated imported taper.

For each native path, rho=source_mm3_per_mm/(width*layer_height), about 0.892699
here. The planner multiplies its rectangular-model dose and quadrature bound
by rho, preserving native volume exactly in the flat planar limit. Collision
envelopes retain the full nominal width/depth; they never shrink with rho.
This constant relative-flow model on curved layers does not establish real
rounded bead shapes, pressure behavior or support coverage. Flow is constant
within a track and constrained to 0<rho<=1. The original geometry-only mode
retains rho=1 and reports `native_planar_flow_preserved: false`.

JSON `source_paths` rows are [x0,y0,x1,y1], `source_flow_scales` contains rho
for the first layer. `source_layers` contains all layers in order, with each
path stored as [x0,y0,x1,y1,rho],
and `warped_tracks` rows are [layer,x0,y0,z0,x1,y1,z1,filament_mm]. These are
collection-order paths; GCodeWriter travel, sorting and retraction are replaced
by the bounded diagnostic planner's cleared travel and retiming.

This connects native infill and restricted sliced objects to validated motion
diagnostics. ASCII STL/3MF, mesh repair, general perimeter/infill contacts,
general layer patterns, GUI settings and GCodeWriter firmware output remain open.
The fixture remains sparse and uses a virtual bed model. Physical registration,
real linkage calibration and commissioning remain open; `printer_safe` and
`firmware_exported` remain false. Extending supported path roles requires new
contact and flow checks before broader jobs can pass.

## Checked motion CSV

Add `--csv NEW_FILE` to export every retimed sample of native or imported motion.
This option requires `--fit`; the CSV is created only after the native-path,
support, scene/history and actual planar first-interface fit gates pass. The
filename must be new. Creation is exclusive, including concurrent invocations;
an existing file or directory is never truncated. A write/close/format failure
rejects the command and attempts removal of its newly created partial file.
No success JSON is emitted after an export failure.

For example, add these arguments to the commands above:

```text
--stl precursor.stl --fit tools/kinexis_sim/fixtures/substrate-fit.cfg tools/kinexis_sim/fixtures/substrate-flat-005.gcode --csv checked-motion.csv
```

Keep the JSON report and input configurations with the CSV. The report records
provenance, passed gates, geometric/volume error bounds and `motion_csv_written`.
CSV numeric fields use locale-independent
17-digit precision. Fields are:

| Columns | Meaning |
| --- | --- |
| time, kind | Seconds and incoming motion kind |
| x, y, z | Bed-local tip position, mm |
| e | Absolute filament position, mm, including retraction/recovery |
| lift, pitch, roll | Bed lift in mm and plane-slope angles in degrees |
| world_x, world_y, world_z | Commanded world tip position, mm |
| axis_NAME | Absolute actuator command, mm, including configured sign/zero |
| position_bound | Incoming interval's positional error bound, mm |
| layer, surface_fraction | Planner layer context and curvature fraction |
| volume_scale | Relative dose factor; meaningful for deposition rows |

Travel layer labels are planner context, not a claim that a cleared-travel
point lies on that layer surface. These are endpoint commands for bounded
linear world/actuator interpolation. This CSV is a review format, not firmware
G-code or the legacy `kinexis-sim` input schema. The standalone raw coupon CSV
command retains its existing separate behavior.

Thirty-three native cases now include independent checks of every exported row's
world geometry, actuator reconstruction, timing/speed limits, layer/flow data
and integrated extrusion. Controls cover failed preflights/fit, output creation
failure, existing-file preservation and two runs competing for one filename.
Fresh-substrate integration exports the imported taper's complete checked CSV.

## Bounded outlines and joined infill

`--object-outline` slices a single-wall rectangular outline using classic
perimeters, explicit matching widths, and zero infill. `--object-joined` slices
20% aligned infill with native anchor connections. For imported binary models,
use `--stl INPUT.stl --outline` or `--stl INPUT.stl --joined-infill`. A structurally
valid imported model can still reject if its paths violate the supported shape.

Only axis-aligned, 90-degree turns are supported. Each leg must be at least
4*bead_width long, with constant flow through the path. Closed loops must have
at least four legs and a valid orthogonal closing seam. Multi-flow perimeter
loops, diagonal/short connectors, reversals and arbitrary corners reject.
No vertices or legs are removed to make a path pass. Retraction and cleared
travel occur between paths; extrusion remains continuous through their corners.
An inward-tapering wall may still fail centerline support even though the
earlier independent-infill taper case passes; finite bead-width support for
laterally shifting walls is not inferred by this model.

[MATERIAL_MODEL.md](../kinexis_sim/MATERIAL_MODEL.md) defines the finite local
contact exceptions and their independent replay checks. Non-adjacent material
remains checked even within the same path. First-interface assessment now uses
each leg's actual footprint instead of filling the whole path's bounding box.
Unprinted interior is not added to the requested contact footprint.

Joined-path centerline support uses a 2e-6 mm numerical tolerance for native
scaled-coordinate variation between layers; independent-path tolerance remains
1e-8 mm. This does not move source coordinates or relax motion error bounds.
The rectangular outline produces 96 legs and 21,786 samples over 24 layers;
the native joined-infill case produces 216 legs and 42,353 samples. Both pass
scene/history and first-interface fit checks. Fresh-substrate integration also
checks these profiles and their imported-box equivalents through CSV export.

`source_layers` path rows append `join_previous` and `close_loop` after rho.
The JSON report identifies `outline_profile`/`joined_infill_profile`, and includes
corner/seam permitted-contact counters. `warped_tracks` summarizes each leg,
including legs of continuous paths. CSV appends `path_id`, `leg_id` and
`closing_leg`: positive identities mark a continuous path, while zero identities
retain the legacy independent-track meaning. The closing marker applies to
all intervals of a closing leg, not just its final sample.

Combining outline and joined-infill profiles rejects; the separate bounded mixed
profile below is required. The original `--object-perimeters` fixture remains a
rejection control. General overlapping beads, corner angles, corner pressure,
acceleration/blending and physical seam behavior remain unvalidated. This is
still diagnostic motion data with `printer_safe: false` and no firmware export.

## Rectangular wall with straight infill

`--object-mixed`, or `--stl INPUT.stl --mixed`, selects one classic rectangular
wall followed by 10% aligned, independent straight infill. Widths are explicit,
angle is 90 degrees, and anchors and configured infill overlap are zero. Native
coordinates, order within wall/fill collections, and flow are preserved. This
profile does not combine a wall with connected infill, multiple walls or solids.

The wall must close before any infill contact is authorized. Each infill endpoint
must meet a unique perpendicular wall leg, away from corners; its bounded tip
and the contacted wall cell must both fit inside a two-bead-width disk. Only
fixed-pose vertical landing, straight deposition and fixed-pose vertical departure
retain this permission. Other walls, layers and infill still undergo collision
checks. See [the contact model](../kinexis_sim/MATERIAL_MODEL.md).

The native fixture has four wall legs and five infill lines per layer: 216 legs
and 39,156 samples over 24 layers, passing scene/history and first-interface fit.
Fresh-substrate integration checks native and imported-box variants through CSV.
JSON adds `mixed_profile` and `permitted_wall_pairs`; `source_layers` rows append
`wall` and `wall_contact` after the existing join/closure fields. CSV appends
`wall_path_id` (self for a wall, target for contacting infill) and `fill_id`
(unique contiguous landing/deposition/departure identity). Both are zero for
legacy independent tracks. Mixed centerline support uses the same 2e-6 mm native
grid allowance as joined paths, without coordinate snapping.

## Dense parallel raster

`--object-dense`, or `--stl INPUT.stl --dense`, selects 90% aligned straight infill
without walls, solid layers or anchors. `solid_infill_below_area` is explicitly
zero so small coupons do not silently become solid infill. Use
`../kinexis_sim/fixtures/dense-coupon.cfg`: its 8 by 4 mm domain keeps the complete
24-layer raster within the diagnostic's point/cell/work budgets. The native and
independently generated binary-box fixtures each produce 19 lines per layer,
456 tracks and 32,867 samples. Every native coordinate, path and flow is retained.
The original larger fixture may reject dense jobs on resource limits.

The next lane must have the same axis, longitudinal span and flow as the previous
completed lane on that layer. Lane positions must progress monotonically, with
spacing between the native rounded-bead pitch and nominal bead width. Alternating
printing direction is supported. Only that immediate neighbor can receive local
contact permission; unrelated and older lanes retain collision checks. Fixed-pose
vertical landing/departure and quarter-width deposition cells are still required.
See [the material model](../kinexis_sim/MATERIAL_MODEL.md) for the exact bounds.

CSV uses `adjacent=1`, a positive `fill_id` and zero `wall_path_id` for these contiguous raster
landing/printing/departure sequences. JSON adds `dense_raster_profile` and
`permitted_adjacent_pairs`; `source_layers` rows append `adjacent` after the wall
roles. Tests check native/imported CSV, independent volume integration, lane
spacing and identities, invalid modifiers and freshly sliced substrate fit.
The separate combined profile below authorizes bounded walls around this raster.
General solid regions, crossed rasters, shifted layouts and physical bonding remain open.

## Rectangular wall with dense infill

`--object-dense-wall`, or `--stl INPUT.stl --dense-wall`, combines one closed
classic rectangular wall with 90% independent aligned infill. Use
`../kinexis_sim/fixtures/dense-wall-coupon.cfg`, an 8 by 4 mm, 24-layer coupon
with an explicit 20-million-operation history budget. The earlier 10-million
budget rejects this case; no history candidates are skipped. Native and imported
box variants produce 504 tracks and 38,548 samples, preserving all source paths.

Each infill lane has both a completed-wall reference and the explicit adjacent
role. Adjacent contact still requires the same wall, axis, span, flow and monotone
lane progression. Dense endpoint projections may approach wall corners to the
native rounded-bead pitch, compared with the sparse profile's two-width clearance.
Their perpendicular distance to the endpoint wall remains half-pitch through w.
A parallel wall leg can receive local contact only at transverse spacing from
native pitch through w, using the same entire-box, radius-2*w projection test
as adjacent lanes. Opposite/unrelated walls, other lanes and earlier layers keep
their ordinary checks. Existing tool-body and substrate checks still apply.

The native fixture exercises adjacent-lane and wall-endpoint contact; its side
walls clear without a side-contact exception. Independent synthetic cases exercise
the parallel-side allowance and reject overly close side lanes. CSV appends
`adjacent`, retained throughout landing/printing/departure; forged or inconsistent
roles reject. JSON adds `dense_wall_profile` and `permitted_wall_side_pairs`
(included in `permitted_wall_pairs`). Native/imported CSV and fresh-substrate
checks cover this profile. Walls with connected infill, multiple walls, solid
regions and physical adhesion/support remain outside this diagnostic.

## Bounded single-layer solid fill

`--object-solid`, or `--stl INPUT.stl --solid`, selects a single flat 100% solid
plate with no perimeters. Use `../kinexis_sim/fixtures/solid-coupon.cfg`: an 8 by
4 mm, 0.2 mm high plate on the existing planar substrate. Curved or multilayer
solid jobs reject explicitly. This is the first solid-role integration gate;
it does not establish support for a stack of solid layers.

Both external solid patterns are explicitly `monotoniclines`, so PrusaSlicer
emits unconnected straight paths. Configured first-layer, solid and top widths
are 0.38 mm inside the fixture's 0.4 mm collision-width envelope. The native
solid-spacing adjustment is retained: the fixture emits 23 lines, 1,590 samples,
actual width about 0.390746 mm and relative dose about 0.869565. The extracted
native role is solid infill. The bridge accepts solid/top-solid roles and rejects
bridges, turns, other roles, nonmatching heights and widths outside [h,w].

`solid_role` is 1 for native solid infill, 2 for native top solid infill, 3 for the
three-layer profile's requested-full-density internal infill, and 0 for unmarked
paths. `source_width` records the native width, or zero for legacy
profiles. JSON appends these fields to each `source_layers` row; CSV appends both
columns and carries them through the complete contact sequence. Dose preserves
the native rounded-rectangle area using this actual width. Collision envelopes
continue to use the full configured width w; the narrower native width never
shrinks the material/tool bounds. Solid lane pitch uses the actual width-derived
rounded-bead spacing, with the existing local neighbor exception and all unrelated
material checks. No source vertices, lanes or native flow are replaced.

Native and independently generated binary-plate cases pass CSV geometry, timing,
flat dose integration, role/width provenance and freshly sliced substrate fit.
Controls reject unsupported schedules, insufficient width envelopes, incompatible
modifiers and inconsistent role/width/dose metadata. Solid-region transitions,
walls around solid fill, connected solid patterns, longer/curved stacks and physical
solid coverage/bonding remain open. Output remains diagnostic CSV, not firmware.

## Two-layer solid plate

`--object-solid-stack`, or `--stl INPUT.stl --solid-stack`, selects exactly two
flat solid layers. Both are external surfaces, so the existing native Monotonic
Lines configuration produces unconnected bottom and top paths without replacing
native internal-solid patterns or removing connectors. Three or more layers,
curvature and combinations with other path profiles reject.

Use `../kinexis_sim/fixtures/solid-stack-coupon.cfg`: 8 by 4 by 0.4 mm, with a
0.42 mm collision-width envelope. Native solid adjustment produces 23 bottom
lines at about 0.390746 mm width and 11 perpendicular top lines at about
0.406556 mm width: 34 tracks and 3,053 samples. All endpoints, roles, widths,
order and native flow remain intact. A 0.4 mm envelope rejects the upper width.

Upper solid centerlines must be completely covered by the union of preceding
solid-lane support strips, contracted on every side by
`2*position_tolerance + 2e-6` mm (0.020002 mm here). This is a declared planar
support-footprint model, not a physical bead/contact-patch guarantee. It checks
the complete segment, including crossings between lower lanes and both ends.
Gaps, unsupported endpoints and excessive uncertainty reject. Replay repeats
the check using only completed preceding-layer lanes; future geometry is not
support. Ordinary paths retain their original collinear support rule.

JSON adds `solid_stack_profile`, `solid_strip_centerline_support_checked`,
`solid_support_contraction_mm` and `solid_strip_support_checks` (11 in this
fixture). CSV retains the solid roles/widths and layer provenance. Native and
imported plates pass independent fixture-specific interval coverage, per-row
dose, speed and fresh-substrate checks. `physical_bead_support_validated` stays
false. This does not prove support of an entire upper bead footprint or load,
and does not authorize longer internal-solid stacks or curved solid layers.

## Three-layer plate with requested 100% interior density

`--object-solid-volume`, or `--stl INPUT.stl --solid-volume`, selects exactly
three planar layers. The middle uses native rectilinear infill, requested density
100%, 0.38 mm infill width and zero anchors. Native PrusaSlicer labels these paths
`InternalInfill`, not `SolidInfill`; this distinction is preserved as protocol
`solid_role=3`. Roles 1 and 2 retain their existing native solid/top-solid meanings.
Role 3 is allowed only in the middle of a three-layer job, with the region's
requested 100% density checked by the native bridge. It is not a physical density
or void-free coverage certificate. Native flow is not compensated or replaced.

Use `../kinexis_sim/fixtures/solid-volume-coupon.cfg`: 8 by 4 by 0.6 mm, with a
0.42 mm collision envelope and numerical position tolerance 0.002 mm. Native
bottom/interior/top layers contain 23/11/23 independent lines: 57 tracks and
4,640 checked samples. Their roles are 1/3/2; outer adjusted widths are about
0.390746 mm and the interior retains its native 0.38 mm width. Every source
coordinate, direction, lane, width and dose is retained.

The same contracted-strip criterion is checked against each immediately preceding
layer, including the third layer against the middle rather than older material.
Contraction is 0.004002 mm here; 34 upper paths are checked independently during
replay. Increasing the tolerance to 0.005 mm opens gaps in the contracted middle
strips and rejects. The tighter budget is a declared virtual numerical condition,
not measured machine calibration. JSON adds `solid_volume_profile`; CSV retains
the distinct role 3, width, layer and native dose provenance.

Forcing native `solid_infill_every_layers=1` instead invokes adaptive Ensuring
internal-solid geometry. The regression control `--object-solid-adaptive` rejects
the resulting variable-width MultiPath at layer 2. Before rejecting, it now
extracts every native segment with its original width, flow and part index and
checks bounded chain geometry. The current fixture passes this gate with three
parts and 25 segments (13 raster lanes and 12 connectors). Diagnostics distinguish
this geometry result from the pending chronological contact check. It emits no
success/motion output and preserves existing files.
Unsupported polyline connectors likewise reject with bounded vertex diagnostics;
they are never discarded to make this profile pass. Adaptive variable-width
connectors, longer stacks, solid walls and curved solids remain future work.

`tools/kinexis_sim/adaptive.cpp` accepts only a three-layer planar middle solid
chain with 3–100 segments, monotonically ordered native parts, exact continuity,
constant width/flow within each part and turns of at most 120 degrees. Long lanes
must share an axis and progress monotonically; intervening connector arc length
is bounded by the full configured bead width. Native widths must lie between
90% and 100% of that envelope and match native flow. Non-adjacent centerline
intersections reject. The returned local/neighbor contact matrix identifies
candidates only: it does not exempt any material cell or establish support,
clearance, physical bonding or printer safety. Motion generation explicitly
rejects the new adaptive provenance field until replay can validate those
contacts against material deposited so far. No new export mode is enabled.

Adaptive source provenance also includes `adaptive_segment`, the one-based
segment index within each native part. Extraction uses the original vertex-pair
index; validation requires consecutive indices starting at one in every part.
Missing, reused, reordered and nonpositive indices reject rather than being
renumbered. The checked chain retains the exact part/segment pair, coordinates,
width and flow. Either adaptive identity field keeps motion generation blocked.
`Sample` now carries both adaptive identity fields, retained by bed simulation.
`check_adaptive_replay` checks a deposition-only sample sequence against the
original checked chain: every segment endpoint must occur in order, with a
stable positive path identity, consecutive leg identities, original part/segment,
role, width and flow, increasing time and forward progress, and native planar
extrusion dose on every interval. It includes short diagonal connectors and
width changes at continuous joins. An initial layer-2 anchor is required; no
travel/contact permissions are inferred from this check.

The replay fixtures are independently interpolated source geometry, not output
from an enabled adaptive planner. Production generation, landing/departure,
preceding-layer support, material contact and firmware output remain blocked.
The material checker explicitly rejects either adaptive sample marker until
chronological support/contact checks are implemented, including forged inputs.

The adaptive native control also checks source support before reaching that
motion rejection: every lane and short connector must be fully covered by the
immediately preceding extracted layer's contracted native-width strips. The
shared strip clipper now accepts diagonal upper segments; ordinary solid paths
retain their axis-alignment restriction. Native adaptive parts cannot serve as
lower support strips. Missing strips, unsupported connector interiors and excess
position uncertainty reject, with part/segment diagnostics and no output writes.
This is planned source geometry, not a registry of completed deposition. Replay
support integration and adaptive-to-top-layer support remain pending.

Standalone `check_adaptive_completed_support` now replays prior material history
and checks the adaptive deposition span against completed preceding-layer solid
lanes, with fill IDs and completion times retained by the material checker.
The native adaptive extraction control still stops at source support: generator
integration and adaptive contact are not enabled by this standalone gate.

Standalone `check_adaptive_contacts` additionally checks deposited bead history
for a source-validated adaptive deposition span. Its positive control uses an
explicitly smaller 0.1 mm virtual tip radius; the existing 0.2 mm tip rejects an
unresolved edge-connector overlap. Native scene defaults are unchanged. Local
and neighbor candidates do not exempt unrelated or non-neighbor material, and
new cells enter history chronologically. Landing/departure and native generator
integration remain pending; adaptive CSV/firmware output stays blocked.

Standalone `check_adaptive_sequence` now validates supplied fixed-pose vertical
landing, native adaptive deposition and stationary-retract/vertical-lift
departure together. Prior staging must match position, pose and extrusion, with
no outstanding retraction debt. The combined history and sequence are simulated
against machine limits/rates. This does not enable native adaptive planning or
export, and does not close full tool-body/fixture or adaptive top-support gates.

## Generated native adaptive preflight

`--object-adaptive-check`, or `--stl INPUT.stl --adaptive-check`, extracts all
three source layers and generates bottom-layer motion, staged landing, adaptive
middle deposition and retract/lift departure. Use `solid-volume-coupon.cfg` and
the explicit `adaptive-preflight.scene` (0.1 mm virtual tip radius). Optional
`--fit FIT_CONFIG PLANAR_GCODE` validates the actual first interface.

The generator retains all 25 adaptive segments, three native parts, widths,
flow and source coordinates. It retimes bounded straight cells against machine
limits and validates the combined sequence, chronological contact, completed
lower support and static tool/fixture/substrate/material-envelope clearance.
Only the 13 long, completed adaptive raster legs qualify as strips for the 23
top-source paths; connectors are excluded. The top layer is not deposited.

Successful output is JSON preflight evidence with source segments and per-part
deposited volume. `--csv` is rejected before writing; `printer_safe`,
`firmware_exported`, `motion_csv_written` and `top_layer_deposited` stay false.
The existing `--object-solid-adaptive` rejection control and 0.2 mm default tip
remain unchanged. Native and imported fixtures independently verify continuity,
part/segment provenance, native flow, integrated per-part dose and substrate fit.
This bounded virtual diagnostic does not enable production GCodeWriter output,
curved adaptive layers, top-layer motion, calibrated hardware or physical bonding.

## Complete three-layer adaptive preflight

Add `--adaptive-top` to `--object-adaptive-check` or imported `--adaptive-check`
to deposit the native top layer in the bounded software preflight. The original
preflight without this modifier continues to stop after the adaptive middle.
The complete native/imported fixture checks 5,171 samples, including 23 native
top paths and 1,472 top deposition intervals. All three layers retain source
coordinates, order, widths and native dose.

Top replay independently revalidates the actual adaptive predecessor, then seeds
the existing solid-layer checker with its deposited boxes and completed lanes.
Only the 13 long adaptive raster lanes qualify; their part/segment/path/leg
identities remain in the support registry. Connectors and older bottom material
cannot substitute for missing middle support. Top fill IDs continue after the
bottom IDs, and the E state/retraction ledger remains continuous across staging.
All top motion, travel, landing, recovery, retraction and departure is checked
against prior and newly deposited material, native source fidelity, per-interval
dose, completed strip support and machine limits/rates. Static scene checks cover
the combined three-layer sequence. The work budget includes predecessor replay.

JSON adds `top_support_replay_checks`, `top_deposition_intervals`, `source_top`
and `top_path_dose_mm3`. `top_layer_deposited` is true only for this checked
software mode; CSV, firmware output and `printer_safe` remain false. The explicit
0.1 mm tip fixture is unchanged, and the 0.2 mm tip remains a rejection control.


## Checked adaptive diagnostic CSV

For a complete three-layer job, add `--adaptive-top --csv NEW_FILE` to
`--object-adaptive-check` or `--stl INPUT.stl --adaptive-check`, and supply
`--fit FIT_CONFIG PLANAR_GCODE`. The explicit `adaptive-preflight.scene` uses a
0.1 mm virtual tip. The 0.2 mm scene still rejects its unresolved connector
contact; no default or contact policy is relaxed.

Export occurs only after native source/dose validation, chronological support
and contact replay through the top departure, machine limit/rate checks, static
scene clearance and actual first-interface substrate fit pass. Middle-only
preflight cannot export. All 5,171 samples are retained in order, including
staging, landing, retraction, recovery, travel and departure. Adaptive CSV adds
`adaptive_part` and `adaptive_segment` after the existing columns; these are
zero for independent bottom/top paths. The existing non-adaptive CSV schema is
unchanged. Coordinates are in mm, time in seconds, E in filament mm and angles
in degrees, as in the existing diagnostic format.

The writer exclusively creates a new path, preserving existing files even
across competing processes, and removes its partial output on write failure.
Rejected geometry, budgets, support, contact, scene or fit produce no CSV.
JSON sets `motion_csv_written` only after successful export. `printer_safe` and
`firmware_exported` remain false: this file is review data, not firmware G-code,
a physical support/bonding certificate or production GCodeWriter integration.
Earlier sections describe the progression of the gates; this complete-stack
mode supersedes their CSV prohibition only under the requirements above.
