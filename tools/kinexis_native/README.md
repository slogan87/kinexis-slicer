# Native infill-to-transition diagnostic

This opt-in executable links real `libslic3r` and the bounded transition planner.
It generates aligned rectilinear fill for the configured rectangular domain,
with 20% density and disconnected anchors. Every returned two-point path is
passed to the planner in native order and direction, repeated identically over
all configured layers. There is no synthetic-row replacement or path filtering.
Any native polyline with a turn or join rejects the complete run.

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
false. `--connected` deliberately enables native anchor connections for a
rejection control; supported turns are not inferred or silently separated.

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
perimeters, thin paths, native support extrusions and turns reject. Negative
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
longitudinal containment use a 1e-8 mm numerical tolerance; no paths are snapped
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
diagnostics. ASCII STL/3MF, mesh repair, general perimeters, joined infill,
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

Fourteen native cases now include independent checks of every exported row's
world geometry, actuator reconstruction, timing/speed limits, layer/flow data
and integrated extrusion. Controls cover failed preflights/fit, output creation
failure, existing-file preservation and two runs competing for one filename.
Fresh-substrate integration exports the imported taper's complete checked CSV.
