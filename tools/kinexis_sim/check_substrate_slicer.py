"""Fresh native substrate generation -> slicing -> replay -> fit assessment."""
import hashlib
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile

slicer, scene, checker, fit = [str(Path(p).resolve()) for p in sys.argv[1:5]]
native = str(Path(sys.argv[5]).resolve()) if len(sys.argv)>5 else None
fixtures = Path(__file__).resolve().parent / "fixtures"
if native:
    sys.path.insert(0,str(fixtures.parent.parent / "kinexis_native"))
    from stl_fixtures import box,binary_stl
with tempfile.TemporaryDirectory(prefix="kinexis-substrate-") as folder:
    folder = Path(folder)
    for name, coupon, expected, extra in (
        ("curved", "supported-coupon.cfg", False, []),
        ("flat", "flat-interface-coupon.cfg", True,
         ["--top-fill-pattern", "rectilinear", "--fill-angle", "0", "--seam-position", "rear",
          "--top-infill-extrusion-width", "0.45"]),
        ("transition", "transition-coupon.cfg", True,
         ["--top-fill-pattern", "rectilinear", "--fill-angle", "0", "--seam-position", "rear",
          "--top-infill-extrusion-width", "0.45"]),
    ):
        mesh = folder / (name + ".stl")
        source = folder / (name + ".gcode")
        subprocess.run([scene, str(fixtures / "virtual-bed.machine"), str(fixtures / coupon),
                        str(fixtures / "coupon.scene"), "--substrate-stl", str(mesh)], check=True, timeout=30)
        subprocess.run([slicer, "--datadir", str(folder / "profile"), "--center", "100,100", "--export-gcode",
                        "--fill-density", "100%", "--fill-pattern", "rectilinear", "--perimeter-generator", "classic",
                        "--layer-height", "0.05", "--first-layer-height", "0.1", "--extrusion-width", "0.45",
                        "--first-layer-extrusion-width", "0.45", "--output", str(source), *extra, str(mesh)],
                       check=True, timeout=90)
        for mode in ("zero", "disabled"):
            identity = folder / (name + "-" + mode + ".gcode")
            args = [checker, str(fixtures / "planar-replay.machine"), str(source), "--home", "0", "0", "0",
                    "--identity-output", str(identity)]
            if mode == "disabled":
                args.append("--disabled")
            subprocess.run(args, check=True, timeout=30)
            if identity.read_bytes() != source.read_bytes():
                raise RuntimeError("substrate byte identity failed")
        result = subprocess.run([fit, str(fixtures / "virtual-bed.machine"), str(fixtures / coupon),
                                 str(fixtures / "substrate-fit.cfg"), str(source)],
                                capture_output=True, text=True, timeout=60)
        if result.returncode != (0 if expected else 1):
            raise RuntimeError(result.stderr or result.stdout)
        report = json.loads(result.stdout)
        if report["fit_passed"] != expected or report["printer_safe"] or report["registration_calibrated"]:
            raise RuntimeError("unexpected fit assessment")
        print(name, "model_fit_passed=" + str(expected), "SHA256=" + hashlib.sha256(source.read_bytes()).hexdigest())
        if name == "transition" and native:
            imported=folder / "imported-taper.stl"
            imported.write_bytes(binary_stl(*box(0.8)))
            imported_box=folder / "imported-box.stl"
            imported_box.write_bytes(binary_stl(*box()))
            points,faces=box()
            dense_box=folder / "dense-box.stl"
            dense_box.write_bytes(binary_stl([(x*0.4,y*0.5,z) for x,y,z in points],faces))
            solid_plate=folder / "solid-plate.stl"
            solid_plate.write_bytes(binary_stl([(x*0.4,y*0.5,z/24) for x,y,z in points],faces))
            solid_stack=folder / "solid-stack.stl"
            solid_stack.write_bytes(binary_stl([(x*0.4,y*0.5,z/12) for x,y,z in points],faces))
            solid_volume=folder / "solid-volume.stl"
            solid_volume.write_bytes(binary_stl([(x*0.4,y*0.5,z/8) for x,y,z in points],faces))
            modes=([],["--object"],["--object-taper"],["--stl",str(imported)],
                   ["--object-outline"],["--object-joined"],["--stl",str(imported_box),"--outline"],
                   ["--stl",str(imported_box),"--joined-infill"],["--object-mixed"],
                   ["--stl",str(imported_box),"--mixed"],["--object-dense"],["--stl",str(dense_box),"--dense"],
                   ["--object-dense-wall"],["--stl",str(dense_box),"--dense-wall"],
                   ["--object-solid"],["--stl",str(solid_plate),"--solid"],
                   ["--object-solid-stack"],["--stl",str(solid_stack),"--solid-stack"],
                   ["--object-solid-volume"],["--stl",str(solid_volume),"--solid-volume"])
            for mode_index,mode in enumerate(modes):
                motion_csv=folder / ("checked-motion-"+str(mode_index)+".csv")
                csv_flags=["--csv",str(motion_csv)] if mode and mode[0] in ("--stl","--object-outline","--object-joined","--object-mixed","--object-dense","--object-dense-wall","--object-solid","--object-solid-stack","--object-solid-volume") else []
                native_coupon=("solid-volume-coupon.cfg" if any(flag in mode for flag in ("--object-solid-volume","--solid-volume")) else
                               "solid-stack-coupon.cfg" if any(flag in mode for flag in ("--object-solid-stack","--solid-stack")) else
                               "solid-coupon.cfg" if any(flag in mode for flag in ("--object-solid","--solid")) else
                               "dense-wall-coupon.cfg" if any(flag in mode for flag in ("--object-dense-wall","--dense-wall")) else
                               "dense-coupon.cfg" if any(flag in mode for flag in ("--object-dense","--dense")) else coupon)
                result = subprocess.run([native, str(fixtures / "virtual-bed.machine"), str(fixtures / native_coupon),
                                         str(fixtures / "coupon.scene"), "--fit",
                                         str(fixtures / "substrate-fit.cfg"), str(source), *mode, *csv_flags],
                                        capture_output=True, text=True, timeout=60)
                if result.returncode:
                    raise RuntimeError(result.stderr or result.stdout)
                report = json.loads(result.stdout)
                if not (report["first_interface_fit_checked"] and report["scene_collision_checked"] and
                        report["tip_vs_prior_tracks_checked"]) or report["printer_safe"] or report["firmware_exported"]:
                    raise RuntimeError("native fresh-substrate checks missing")
                if mode and not report["native_planar_flow_preserved"]:
                    raise RuntimeError("native object flow was lost")
                if not report["centerline_support_checked"] or report["physical_bead_support_validated"]:
                    raise RuntimeError("unexpected path-support claim")
                if mode and mode[0]=="--stl" and (not report["stl_imported"] or report["input_mesh_repaired"]):
                    raise RuntimeError("unexpected imported mesh provenance")
                if csv_flags:
                    if not report["motion_csv_written"]: raise RuntimeError("checked motion CSV was not exported")
                    with motion_csv.open(newline='') as stream:
                        if len(list(csv.DictReader(stream)))!=report["samples"]:
                            raise RuntimeError("checked motion CSV is incomplete")
                print(report["source"], "paths", len(report["source_paths"]), "tracks", report["material_tracks"], "fresh fit passed")
            for mode in (["--object-adaptive-check"],["--stl",str(solid_volume),"--adaptive-check"],
                         ["--object-adaptive-check","--adaptive-top"],["--stl",str(solid_volume),"--adaptive-check","--adaptive-top"]):
                top_expected="--adaptive-top" in mode
                output=folder/("adaptive-"+("imported" if "--stl" in mode else "native")+".csv")
                csv_flags=["--csv",str(output)] if top_expected else []
                result=subprocess.run([native,str(fixtures/"virtual-bed.machine"),str(fixtures/"solid-volume-coupon.cfg"),
                    str(fixtures/"adaptive-preflight.scene"),*mode,"--fit",str(fixtures/"substrate-fit.cfg"),str(source),*csv_flags],
                    capture_output=True,text=True,timeout=60)
                if result.returncode: raise RuntimeError(result.stderr or result.stdout)
                report=json.loads(result.stdout)
                if not report["first_interface_fit_checked"] or report["native_segments"]!=25 or report["top_source_support_checks"]!=23:
                    raise RuntimeError("adaptive fresh-substrate gates missing")
                if report["printer_safe"] or report["firmware_exported"] or report["motion_csv_written"]!=top_expected:
                    raise RuntimeError("adaptive preflight overclaimed acceptance")
                if top_expected:
                    with output.open(newline='') as stream: rows=list(csv.DictReader(stream))
                    if len(rows)!=report["samples"] or not all("adaptive_segment" in row and "adaptive_part" in row for row in rows):
                        raise RuntimeError("adaptive checked CSV incomplete or missing provenance")
                if report["top_layer_deposited"]!=top_expected or report["top_support_replay_checks"]!=(23 if top_expected else 0):
                    raise RuntimeError("adaptive top-deposition gates missing")
                print("adaptive native/imported preflight fresh fit passed",report["samples"])
