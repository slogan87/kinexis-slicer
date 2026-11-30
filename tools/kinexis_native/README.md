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
0.177368–0.247342 mm. Four native regression cases pass locally, including the
stored planar substrate fit and rejection controls. To include a freshly sliced
substrate, configure the separate standalone build with both
`KINEXIS_SLICER_EXECUTABLE` and `KINEXIS_NATIVE_INFILL_EXECUTABLE`; its
`fresh-substrate-assessment` then checks the actual imported footprint too.

This connects the native infill stage to validated motion diagnostics. It does
not yet process a complete Print/PrintObject, model slicing, perimeters, joined
infill, layer-varying patterns, GUI settings or GCodeWriter firmware output.
The fixture remains sparse and uses a virtual bed model. Physical registration,
real linkage calibration and commissioning remain open; `printer_safe` and
`firmware_exported` remain false. Next integration should preserve extrusion
roles and flow through a complete native object toolpath, rejecting unsupported
roles explicitly before adding more contact models.
