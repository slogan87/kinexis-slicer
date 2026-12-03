# Chronological tip versus deposited material

This model is restricted to straight monotone legs, bounded orthogonal joints
and closing seams, with bounded linear machine-axis interpolation. It is a virtual
local-tangent bead model, not measured bead physics or a general mesh/infill
collision engine. `printer_safe` remains false.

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

This does not authorize adjacent overlapping infill, resumed seams, wiping on
material or arbitrary track welding. Marked orthogonal joints use the additional
restricted policy below; other same-layer contacts still reject.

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

The per-layer planner also requires every upper straight centerline to be
contained in one collinear preceding-layer centerline (1e-8 mm numerical
tolerance for independent paths, 2e-6 mm for joined paths to accommodate native
one-micrometre scaled-coordinate variations). Coordinates are never snapped.
This is a restricted virtual support criterion, not a physical
bead-coverage or load proof. It rejects new lanes, extended endpoints and
crossings; nested shrinking paths and removed lanes can pass. History remains
chronological and keeps all previously deposited cells when lanes disappear.
