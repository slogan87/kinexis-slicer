# Chronological tip versus deposited material

This model is restricted to straight monotone legs, bounded orthogonal joints
and closing seams, with bounded linear machine-axis interpolation. It is a virtual
local-tangent bead model, not measured bead physics or a general mesh/infill
collision engine. `printer_safe` remains false.

Adaptive samples carry native part/segment identities, but are explicitly
rejected by this checker pending chronological adaptive support/contact rules.
The separate `check_adaptive_replay` source-fidelity gate checks deposition-only
geometry, identities, native width/flow and per-interval dose; it grants no
material-contact exception and does not enable adaptive motion or export.

Adaptive source support uses the same contracted planar strip union for every
upper segment, including short diagonals. Interval clipping checks the full
connector interior, not just its endpoints. Only independent non-adaptive solid
lower strips qualify. The native diagnostic supplies the immediately preceding
extracted layer; this planning check does not establish that it was completed.
The generic material replay still rejects adaptive markers. The bounded adaptive
checker supplies completed-lane continuation only after validating its own
source, support, contact and departure gates.

`MaterialResult.completed_solid_lanes` publishes independent solid support lanes
only after the entire supplied history passes. Each entry retains its actual
geometry, width/flow, layer, fill identity and completion time. Publication occurs
on leaving deposition; even a full endpoint without a following departure is
not a completed lane. Failed histories return no registry.

`check_adaptive_completed_support` validates the adaptive deposition span against
its source, replays the supplied prior history with `check_material`, and uses
only completed immediately preceding-layer lanes. The history must end strictly
before the adaptive anchor. Missing, unfinished, wrong-layer or future support,
bad dose and exhausted material budgets reject. This standalone support gate
does not authorize adaptive contact, connect landing/departure, validate machine
rates or enable the native adaptive planner/export. Completed adaptive lanes
still cannot support a top layer until their own contact replay is validated.

`check_adaptive_contacts` adds a standalone deposition-span contact gate. Prior
material is fully replayed, its conservative deposited boxes are retained, and
completed preceding-layer support stays mandatory. Every adaptive interval is
at most w/4 long. Its tip box uses the full configured numerical position budget;
new bead boxes use the full width envelope and enter history only after checking.
All prior candidates are checked within a shared work budget. Unrelated prior
material receives no exception. Same-leg trailing contact uses the source-checked
monotone run; older adaptive legs require a local/neighbor geometry candidate and
both bounded boxes inside a 2w disk about the current projection onto that leg.
No future/self leg or non-neighbor receives a blanket permission.

The positive fixture uses a declared 0.1 mm virtual tip radius, 0.02 mm margin,
0.002 mm position budget and 2,000 deposition intervals. The existing 0.2 mm tip
model rejects an unresolved edge-connector overlap; its dimensions and acceptance
policy are not changed. Controls reject unrelated same-layer deposition, two
successive narrow rows bringing a non-neighbor into contact, coarse cells, excess
uncertainty and exhausted budgets. This gate excludes landing/departure, tool-body
clearance, machine rates and full-job/native integration. It enables no export.

`check_adaptive_sequence` adds a bounded vertical landing and retract/lift
departure around the deposition span. Landing starts at the actual staged prior
tip/pose/E with fully recovered extrusion, descends at fixed XY/pose with no E
change, and shares the deposition anchor exactly. Departure shares the final
deposition sample, retracts the configured amount at its fixed endpoint, then
lifts monotonically with unchanged E to the declared clearance. Zero-retract
vertical lift is supported. Identity changes, lateral/pose motion, descending
departure, moving/excess retraction, recovery during lift, missing clearance and
phase discontinuities reject. Endpoint-local contact remains bounded; landing
gets no prior-material exemption. All phases share the contact work budget.

The combined prior-history/landing/deposition/departure source sequence also
passes bed simulation, checking XYZ/actuator/E limits and rates under linear
machine-axis interpolation. The positive fixture retains the 0.1 mm virtual tip;
the 0.2 mm overlap rejection is unchanged. This is a standalone supplied-sequence
gate, not an enabled native generator. Complete tool/fixture/body clearance,
top-layer support from adaptive lanes, firmware output and physical calibration
remain open. Samples are bounded before combining the phases.

### Top deposition after a completed adaptive middle

`check_adaptive_top` revalidates the actual middle sequence and constructs its
continuation state internally; mutable cached support/contact results are not
trusted. Long completed adaptive raster lanes retain native part/segment and
path/leg provenance separately from their independent support-strip geometry.
Short connectors never qualify as support. Top landing must begin at the actual
staged predecessor's XYZ/pose/time/E, including its outstanding retraction debt.

The top source/run contract checks every endpoint and run in order, original
width/flow/role, monotone progression and globally fresh fill IDs. The existing
solid checker then validates the suffix against the exact prior bead boxes,
completed immediately preceding-layer strips and new top cells. No prior cell
receives an adjacent-contact exception through an unbound neighbor identity.
The E origin alone is removed for replay; actual global E remains continuous.
Prior and suffix work share the configured material budget. Combined machine
simulation and static scene validation cover the complete generated preflight.

The native/imported `--adaptive-top` control retains the declared 0.1 mm virtual
tip and deposits all 23 top paths. Borrowed bottom support, unfinished or mutated
predecessors, altered source geometry/roles/width/dose, reused IDs, missing runs
and exhausted budgets reject. This closes bounded three-layer software replay,
not general adaptive geometry, calibrated hardware or printer firmware output.

Imported native paths may carry a constant relative volume scale rho in (0,1].
Dose and its integration bound scale by rho; collision envelopes retain full
nominal width/depth. Metadata changes within a track reject. This preserves
native planar dose while retaining a conservative virtual material envelope;
it does not guarantee real bead shape or support coverage at the reduced dose.

## Chronology and bead bounds

Each deposition interval is checked against the **existing** material history.
Its bead cell is added only after the interval passes. Future tracks are absent
from this history; retraction does not remove previously deposited cells.
An XYZ spatial index finds candidate cells, followed by full XYZ interval-box
overlap checks. The tool-tip disk is bounded across the entire interpolated
interval using the coupon's position-error bound and the bed rotation, as in
the static scene checker. It does not rely on endpoints alone.

Let S bound the surface-gradient norm over a deposition interval and e bound
tip chord error. In the stated rectangular local-tangent model, a bead spans
surface width w and normal depth h/sqrt(1+|gradient|²) (h is vertical layer spacing).
Conservative coordinate expansions around its nominal curved centerline are:

```text
XY padding: w/2 + h*S + e
Z below the ideal minimum: h + w*S/2 + e
Z above the ideal maximum: w*S/2 + e
```

The quadratic minimum uses nearest-to-zero coordinate bounds; the convex
maximum lies at an endpoint. The boxes therefore contain the stated bead
model throughout each interval, including path approximation. They can
overestimate occupied material. Ambiguous overlap with unrelated material
rejects the trajectory, even if a more exact future solver could clear it.

The extrusion dose must agree with the declared bead-volume model within its
integration bound and floating-point tolerance. A retraction ledger allows
stationary pressure recovery only up to the outstanding retract amount.
Unmodeled priming/blob deposition and moving recovery reject. Every E delta is
accounted for; deposition requires recovered E and nonzero XY displacement.

## Narrow intended-contact policy

Continuous extrusion intervals form a new track only when they lie on a
configured layer, follow its normal and move along a fixed, positive XY
direction. Reversal, unmarked turning or layer changes within that leg reject.
Contact with earlier cells of **that same active track** is permitted: the
nozzle disk overlaps the freshly deposited trailing bead during forward motion.
Other tracks retain normal collision checks, including prior layers.

After extrusion ends, the same-track exception survives only at the last
deposition endpoint with unchanged bed pose: stationary retraction/hold, then
monotone vertical lift-off. Lateral motion, descent or pose change ends it.
It cannot be reacquired by returning to a completed track. A new extrusion run
does not inherit the old run's exemption. Stationary recovery still needs
retraction debt; it cannot invent an unmodeled blob at a contact point.

Unmarked adjacent infill, resumed seams, wiping on material and arbitrary track
welding reject. Marked joints, wall endpoints and dense parallel rasters use the
additional restricted policies below; other same-layer contacts still reject.

## Bounded orthogonal corners and closing seams

Joined paths carry positive, increasing path identities and consecutive leg
identities. A leg is axis-aligned, monotone and at least 4*w long. Turns must be
90 degrees with unchanged layer and relative flow; source endpoints coincide.
All joined deposition intervals have XY length <=w/4. The planner enforces
these rules, and material replay independently checks the emitted metadata,
direction, length, layer, normal and dose.

The contact radius is R=2*w (0.8 mm for the current fixture). An additional
size gate requires `sqrt(2)*(w/2 + g_max*S + 2*e + tip_radius + margin + w/4)<=R`.
This keeps oversized tools/bounds outside the supported joint model. The full
old bead-cell XY box and full current tip-interval XY box must both fit inside
the radius around the shared vertex before contact with the preceding leg is
permitted. Cells outside that neighborhood retain normal collision checks.

A closing leg additionally permits contact with the first leg only inside the
same bounded neighborhood of the original path start. It must be leg four or
later, finish at the origin, turn orthogonally to the first leg, and end the
path. Closure is checked before success is reported. That local seam allowance
survives only the existing stationary/vertical, unchanged-pose endpoint
departure rule. Returning to a completed path cannot reacquire it.

Every leg gets a distinct material-track identity. Other, non-adjacent legs
retain collision checks even when they belong to the same path. There is no
whole-path collision exemption. Tool bodies retain their separate scene checks.
Counters `permitted_corner_pairs` and `permitted_seam_pairs` record use of the
new exceptions. Tests include missing seam authorization, non-adjacent
self-crossing, invalid identities, short/disconnected legs and oversized tools.

This is a declared virtual fresh-bead contact model, not measured corner
pressure, thermal behavior or bead shape. Acceleration, corner blending and
jerk remain unmodeled; continuous endpoint commands are not printer-ready code.

## Integration and limits

### Completed rectangular wall and independent infill

Explicit wall roles permit one closed, four-leg axis-aligned rectangular wall
per layer, followed by independent straight infill. Replay records a wall only
after closure. Each infill identity must reference that completed same-layer wall,
with both endpoints strictly inside it and perpendicular to different wall legs.
Sparse endpoint projections must be at least R=2*w from either wall corner. Endpoint
distance to the wall centerline lies in [(w-(1-pi/4)*h)/2, w], using the native
rounded-rectangle spacing at nominal height h. With w=0.4 and h=0.2 the lower
bound is about 0.17854 mm; the zero-overlap native fixture emits about 0.19639 mm.
Nominal half-width alone would incorrectly reject these unchanged native paths.

Only the exact referenced wall leg receives contact permission, and only when
the entire current tip XY box and old bead-cell XY box fit within radius R about
the endpoint's projection onto that leg. The same size gate as continuous joints
applies; deposition cells are at most w/4 long. There is no interior wall or
infill exemption. Crossings with previous infill reject.

Replay discovers complete infill runs before evaluating landing contact, but
does not pre-authorize future walls. Landing must be a fixed-pose vertical descent
at the start XY, never below the starting surface; departure must be stationary
retraction or fixed-pose vertical ascent at the ending XY. Printing remains one
monotone straight run with the existing layer, dose and flow checks. Permission
is a contiguous identity and cannot be reacquired after it is dropped. Unrelated
travel and pose changes retain ordinary collision checks. Existing tool-body,
substrate-fit and support checks remain mandatory.

Controls reject missing/forged references, wrong layers, nonvertical landing,
reacquired/interrupted identities, open walls, corner-adjacent or outside/deep
endpoints, and crossings through earlier infill. The supported native profile
uses one wall and 10% straight infill with zero anchors/configured overlap.
This remains a virtual fresh-bead contact assumption; physical wall adhesion,
pressure, heat and load-bearing support have not been established.

### Adjacent parallel raster lanes

A positive `fill_id`, `adjacent=true` and zero wall reference mark an independent dense raster
lane, including its contiguous vertical landing/printing/departure sequence.
The complete straight run is discovered before landing, using the same phase,
layer, normal, dose, cell-length and tool-size checks as wall-contact infill.
The first lane receives no neighbor exception. Only completed lanes enter the
same-layer raster registry; no future or prior-layer material is authorized.

Each subsequent lane must immediately follow the previous completed material
track. Its axis, flow and longitudinal span must match, with 2e-6 mm span allowance
for native scaled-coordinate variation. The signed transverse offset must retain
its direction across the raster and have magnitude in
`[w-(1-pi/4)*h-2e-6, w+2e-6]`. This is the native rounded-rectangle nominal pitch
through nominal width; smaller offsets, skipped lanes, changed spans/flows,
crossings and lane-order reversals reject. Either printing direction is allowed.

For every overlapping cell of the one permitted neighbor, project the current
tip interval midpoint onto that neighbor's centerline, clamped to its endpoints.
Both the entire tip XY box and old cell XY box must fit inside the existing
R=2*w disk about this projection. Contact permission is local to each checked
interval/cell pair, not a blanket exemption for a whole raster. Other cells still
undergo ordinary chronological collision checks. Retraction never removes them.
Permission cannot be reacquired or survive lateral travel/pose changes.

`permitted_adjacent_pairs` counts this declared fresh-bead contact assumption.
Controls reject absent metadata, too-small/large pitch, changed span/flow,
perpendicular crossing and reversed lane order; alternating print direction
passes. The standalone 90% profile remains separate from joint and solid profiles.
Physical bonding, swelling, heat and load-bearing coverage remain open.

### Dense raster inside a completed rectangular wall

A dense lane may also have a positive completed same-layer wall reference. Its
neighbor must reference the same wall, and all prior raster constraints apply.
Wall legs themselves cannot carry an adjacent role. Role markers must agree
through landing, deposition and departure, with no reacquisition after a gap.

Endpoint contacts retain the unique perpendicular-leg and inside-wall tests.
For explicitly dense lanes, the minimum corner projection clearance is the
native nominal pitch `p=w-(1-pi/4)*h`, rather than R=2*w. This permits nearer
corner joins while keeping a full pitch from the parallel wall centerline.
Perpendicular endpoint distance remains in [p/2,w]. Sparse profiles retain R.
The entire tip/cell XY boxes must still fit in the R disk about each endpoint
projection; this does not exempt either full wall or full corner.

For parallel wall legs, transverse separation must lie in [p-2e-6,w+2e-6].
The tip midpoint is projected onto that exact leg, clamped to its endpoints;
both bounded boxes must fit inside the same local R disk. Only cells carrying
that wall identity and leg track can use this allowance. This uses the same
declared virtual fresh-bead assumption as adjacent raster lanes. Unrelated
material and earlier layers retain ordinary checks. `permitted_wall_side_pairs`
counts this subset of wall contacts. Synthetic controls exercise it; the native
8 by 4 mm box clears its parallel side walls without using the exception.

The combined native fixture explicitly allows twenty million work operations;
ten million rejects it. Point/cell/index limits remain unchanged. This is not a
general dense shell/solid solver or a measurement of real wall adhesion.

### Native solid role and adjusted width

An explicitly marked planar lane has role 1 (solid infill), 2 (top solid infill)
or 3 (native internal infill at requested 100% density). Role 3 is distinct from
native solid infill and restricted to the middle of a three-layer job. The native
bridge verifies the requested region density; this does not certify actual
physical density. Each lane has a finite native `source_width` in [h,w]. It must
be independent and adjacent, without a wall reference, in at most three planar layers. Generation
and replay both enforce this restriction. Role and width must remain consistent
through landing/printing/departure and continuous deposition. Zero role requires
zero source width, preventing unbound width overrides.

Native solid patterns can adjust their spacing and width. For an actual source
width u, replay independently checks `rho=(u-(1-pi/4)*h)/w` within 1e-6, and the
existing E integration still applies. Only the minimum adjacent pitch changes:
it uses `max(u_current,u_previous)-(1-pi/4)*h`, with the existing 2e-6 mm grid
allowance. Consecutive solid lanes must share their role, flow, span and direction
of transverse progression. Mixed roles or changed flow within one layer's raster still reject.

All collision boxes, contact-radius size gates and first-interface footprints
retain the configured envelope width w. Width metadata cannot reduce them. The
actual native width must fit inside that envelope; oversized tool and width cases
reject. The local exact-neighbor contact disk is unchanged and no other lanes gain
permission. An absent solid role falls back to the prior nominal-pitch rule.

This validates bounded native solid paths and their dose. It does not prove
physical solid coverage, interlayer load support, solid/sparse boundaries or a
curved solid stack. The explicit native profiles use unconnected monotonic outer
lines and rectilinear full-density interior lines; no connectors are discarded.

### Contracted planar strip support

For a solid upper centerline, each eligible preceding solid lane contributes a
declared rectangular support footprint: actual native width u by source segment
length. This footprint is a virtual support assumption, not an inscribed physical
bead/contact patch. Shrink all four sides by `d=2*position_tolerance+2e-6` mm to
account for both trajectories and native-grid allowance. No end caps or nominal
envelope width are added. For a slightly grid-slanted lower lane, intersect the
transverse endpoint ranges so the retained rectangle lies inside every section
of that virtual strip. Full-leg minor-axis drift is limited to 2e-6 mm.

Clip the complete upper segment against each retained rectangle, giving closed
parameter intervals in [0,1]. Sort and merge them; any gap rejects, allowing only
1e-12 parameter rounding. Checking endpoints or isolated lower-lane crossings
is insufficient. Invalid/overflowing coordinates, empty or overly contracted
strips, unmarked/sparse/unknown roles and more than 100 lower lanes cannot establish
support. Generation checks every upper lane before making motion.

Replay independently rebuilds the support set from completed solid deposition
runs, with their validated role, actual width, flow and geometry. It checks each
upper run once before permitting its landing. Future or merely planned material
is not in this registry. Upper roles cannot be dropped after a solid layer.
`solid_strip_support_checks` counts successful replay checks. No collision
exception is added for lower layers; all existing history and tool checks apply.

The native two-layer plate has 23 vertical lower strips and 11 horizontal upper
lines. At d=0.020002 mm, contracted lower strips still overlap. Increasing the
position tolerance to 0.015 mm opens gaps and rejects. Independent controls cover
missing strips, overhangs, sparse support, excessive uncertainty, future support,
dropped roles, coordinate overflow and native-grid slant. This establishes only
virtual centerline support, not full upper-bead coverage or physical load support.

The three-layer requested-full-density profile extends this same criterion
through roles 1/3/2, preserving native independent rectilinear interior paths.
The interior uses actual native width 0.38 mm, not the larger nominal collision
envelope. At a 0.002 mm position tolerance, contracted middle strips cover all
third-layer centerlines; at 0.005 mm they leave gaps and reject. Replay never
skips a missing middle strip by borrowing support from the first layer. Controls
also reject misplaced role 3 and joined/connected source paths. This adds no new
contact exception and does not authorize adaptive variable-width internal-solid
MultiPaths; those entities reject without flattening or filtering.

### Reporting and resource limits

`kinexis-scene-check` runs this check before writing any substrate artifact.
A pass reports `tip_vs_prior_tracks_checked: true` plus track/cell/candidate
and permitted-contact counts. These counts describe the bounded coupon model,
not a printer safety certificate. Static tool bodies still use the conservative
complete material envelope in addition to these chronological tip checks.

The interval count includes the initial stationary state. The default fixture
has 10 tracks and 2,560 deposited cells. Regression tests
include the same crossing before/after deposition, a mid-segment travel crossing,
an unrelated extrusion crossing, valid fresh contact/lift-off, low lateral drag,
low pose changes, next-layer clearance, revisiting a completed layer, reversal,
overdose, unrecovered E, and resource exhaustion. CLI tests ensure rejected
history checks create no new STL and preserve existing outputs.

Work is capped at two million index/candidate operations, 100,000 cells and
bounded index queries. Exhaustion rejects instead of skipping candidates.
Numerical contact/continuity tolerances are 1e-9 in the model's mm/degree/E
units, used alongside the explicit scene separation margin. This is engineering
floating-point bounding, not a formal interval-arithmetic implementation.

Real bead shape, swelling, cooling, shrinkage, nozzle calibration, arbitrary
meshes/contacts, substrate manufacture, gantry dynamics and firmware execution
remain unvalidated. This implementation exports no nonzero-tilt printer code.

For transitions, h in the envelope formulas is replaced by the maximum local
vertical spacing on the segment; gradients use the current layer fraction.
Explicit layer metadata is checked independently. The default material work
budget is two million operations; the 24-layer fixture explicitly allows ten
million. Exhaustion rejects rather than skipping candidates. See
[TRANSITION_MODEL.md](TRANSITION_MODEL.md).

Explicit source paths retain the same contact rules. Each layer's endpoints,
order and direction are preserved; empty, non-finite, out-of-domain or
zero-length paths reject. Material bounds can reject separated diagonal paths
whose interval boxes overlap. Importing native paths does not grant a contact
exception or bypass the chronological check.

For ordinary paths the planner requires every upper straight centerline to be
contained in one collinear preceding-layer centerline (1e-8 mm numerical
tolerance for independent paths, 2e-6 mm for joined/contact paths to accommodate native
one-micrometre scaled-coordinate variations). Coordinates are never snapped.
This is a restricted virtual support criterion, not a physical
bead-coverage or load proof. It rejects new lanes, extended endpoints and
crossings; nested shrinking paths and removed lanes can pass. Solid paths use
the restricted contracted-strip rule above instead. History remains
chronological and keeps all previously deposited cells when lanes disappear.
