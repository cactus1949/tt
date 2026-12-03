"""Removable MG90S power-key fixture for the Rev 7 dock. Dimensions in mm."""
from pathlib import Path
from copy import copy
import math
import sys

from build123d import Color, Compound, Pos, Rot, export_step, export_stl, import_step
import trimesh

OUT = Path(__file__).resolve().parent
CAD = OUT.parent
sys.path[:0] = [str(CAD / "exo_v3_lite"), str(CAD)]
import build_exo_v3_lite as exo
import v41_model as servo_model
import v40_params as sv

B, cyl_x = exo.B, exo.cyl_x
# Local Y = 0 at the dock outer wall, +Y points towards the motor.
# Local Z = 0 at the selected key. Move the complete fixture for the other model.
WALL_Y = exo.EXO_Y_MAX + exo.SLOT_CLR_TOP + exo.DOCK_WALL
KEY_X = exo.DEV_FACE_X - exo.DEV_BTN_FROM_FACE
KEY_Z = [exo.DEV_Z0 + z for z in (exo.DEV_BTN_Z_PRO, exo.DEV_BTN_Z_W3)]
BUTTON_PROJECTION = 0.45  # Rev 7 Pro reference; confirm on each real unit
KEY_FACE = exo.CAV_Y_CENTER + exo.DEV_W / 2 + BUTTON_PROJECTION - WALL_Y
PAD_T = 1.0  # installed thickness incl. adhesive; measure and regenerate if different
MAX_INDENT = 0.30  # bench trial limit below nominal free key face; not a switch spec
PIN_RADIUS = 10.0  # measure selected original horn hole, centre to centre
ANGLE = 34
PIVOT_Y, PIVOT_Z = 26.0, -9.0
EAR_X = 15.6
STEM_HALF = 1.8
GUIDE_CLEAR = 0.25  # per side
GUIDE_END = 12.0
STOP_TIP = KEY_FACE - MAX_INDENT
LUG_PLANE = EAR_X - 5.0
PIN_R = 1.0
SLOT_R = PIN_R + 0.20

def drive_point(deg):
    angle = math.radians(deg)
    return PIVOT_Y - PIN_RADIUS * math.sin(angle), PIVOT_Z + PIN_RADIUS * math.cos(angle)

PIN_STOP, PIN_LOW = drive_point(ANGLE)
_, PIN_HIGH = drive_point(0)
TRAVEL = drive_point(-ANGLE)[0] - PIN_STOP

def make_mount():
    # The two strap lands sit above and below the access window.
    base = B(-7.5, EAR_X, 0, 3.2, -27, 25.5)
    for lo, hi in [(-27, -25.5), (-21.5, -20), (18.5, 20), (24, 25.5)]:
        base += B(-7.5, EAR_X, 3.0, 4.5, lo, hi)
    base += B(-4.0, 4.0, 2.8, GUIDE_END, -4, 4)
    half = STEM_HALF + GUIDE_CLEAR
    base -= B(-half, half, -0.1, GUIDE_END + 0.1, -half, half)
    # Two ears open at the outboard end so both print upright from the datum face.
    zc = PIVOT_Z + sv.SV_L / 2 - sv.SV_SHAFT_OFF
    rail = B(LUG_PLANE, EAR_X, 0, PIVOT_Y + 7, zc - 17.5, zc + 17.5)
    rail -= B(LUG_PLANE - 0.1, EAR_X + 0.1, PIVOT_Y - sv.SV_W / 2 - 0.35,
              PIVOT_Y + 7.1, zc - sv.SV_L / 2 - 0.35, zc + sv.SV_L / 2 + 0.35)
    for hole_z in (zc - sv.SV_HOLE_SPAN / 2, zc + sv.SV_HOLE_SPAN / 2):
        rail -= cyl_x(LUG_PLANE - .1, PIVOT_Y, hole_z, 1.16, 5.2)
    # Clear the lower strap where it passes the side plate.
    rail -= B(LUG_PLANE - .1, EAR_X + .1, 3.2, 5.8, -25.5, -21.5)
    return base + rail

def make_slider():
    w = STEM_HALF
    shaft = B(-w, w, STOP_TIP + PAD_T, PIN_STOP + 2.9, -w, w)
    shaft += B(-w, w, GUIDE_END, GUIDE_END + 2.5, -3.7, 3.7)
    shaft += B(-w, w, PIN_STOP - 3, PIN_STOP + 3, PIN_LOW - 3.0, PIN_HIGH + 3.0)
    slot_lo, slot_hi = PIN_LOW - .25, PIN_HIGH + .25
    slot = B(-w - .1, w + .1, PIN_STOP - SLOT_R, PIN_STOP + SLOT_R, slot_lo, slot_hi)
    for z in (slot_lo, slot_hi):
        slot += cyl_x(-w - .1, PIN_STOP, z, SLOT_R, 2 * w + .2)
    return shaft - slot

def servo_and_drive():
    tr = Pos(EAR_X, PIVOT_Y, PIVOT_Z) * Rot(0, 90, 0) * Pos(0, -sv.CAM_SHAFT_Y, -sv.SERVO_RAIL_TOP_Z)
    servo = tr * servo_model.rear_servo(0)
    # Stock horn envelope; the measured pin radius, rather than the spline, drives the slider.
    horn = cyl_x(2.25, PIVOT_Y, PIVOT_Z, 3.55, 4.6)
    horn += B(2.25, 4.85, PIVOT_Y - 2.8, PIVOT_Y + 2.8, PIVOT_Z, PIVOT_Z + 20.0)
    horn -= cyl_x(2.14, PIVOT_Y, PIVOT_Z, sv.SV_SHAFT_DIA / 2 + .07, 4.82)
    horn -= cyl_x(2.14, PIVOT_Y, PIVOT_Z + PIN_RADIUS, PIN_R, 2.82)
    pin = cyl_x(-3.8, PIVOT_Y, PIVOT_Z + PIN_RADIUS, 1.85, 1.7)
    pin += cyl_x(-2.1, PIVOT_Y, PIVOT_Z + PIN_RADIUS, PIN_R, 10.0)
    pin += cyl_x(4.85, PIVOT_Y, PIVOT_Z + PIN_RADIUS, 2.3, 2.3)
    return servo, horn, pin

def rotate_horn(shape, angle):
    return Pos(0, PIVOT_Y, PIVOT_Z) * Rot(angle, 0, 0) * Pos(0, -PIVOT_Y, -PIVOT_Z) * shape

def clear(a, b, label):
    overlap = a.intersect(b)
    vol = sum(s.volume for s in overlap) if overlap else 0.0
    assert vol < 1e-4, f"{label}: {vol:.5f} mm^3"

def painted(shape, label, color):
    result = copy(shape)
    result.label = label
    result.color = Color(color)
    return result

def export_part(shape, label, rot):
    assert shape.is_valid and len(shape.solids()) == 1, label
    export_step(shape, OUT / (label + ".step"))
    oriented = rot * shape
    bb = oriented.bounding_box()
    flat = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * oriented
    path = OUT / (label + ".stl")
    export_stl(flat, path, tolerance=.035)
    mesh = trimesh.load_mesh(path)
    assert mesh.is_volume and mesh.body_count == 1 and abs(mesh.bounds[0, 2]) < .001

def main():
    mount, slider = make_mount(), make_slider()
    pad = B(-1.75, 1.75, STOP_TIP, STOP_TIP + PAD_T, -1.75, 1.75)
    servo, horn, pin = servo_and_drive()
    refs = [import_step(CAD / "exo_v3_lite" / "step" / f"{name}.step") for name in
            ["03_dock_slot", "01_exo_frame", "05_tpu_inner_sleeve"]]
    assert MAX_INDENT < BUTTON_PROJECTION and TRAVEL > 0
    assert GUIDE_CLEAR >= .20 and SLOT_R - PIN_R >= .19
    insertion_gap = WALL_Y + STOP_TIP + TRAVEL - (exo.EXO_Y_MAX + exo.SLOT_CLR_TOP)
    assert insertion_gap > 1.0, f"Rest clearance to translated exo envelope {insertion_gap:.2f}"
    static = Compound(children=[copy(mount), copy(servo)])
    clear(mount, servo, "Servo body / mount")
    # The moving tip travels on a straight line. Its full through-window envelope
    # includes both sides of the guide clearance and all intermediate positions.
    swept_tip = B(-STEM_HALF-GUIDE_CLEAR, STEM_HALF+GUIDE_CLEAR, STOP_TIP, .1,
                  -STEM_HALF-GUIDE_CLEAR, STEM_HALF+GUIDE_CLEAR)
    for z in KEY_Z:
        tr = Pos(KEY_X, WALL_Y, z)
        for ref in refs:
            clear(tr * swept_tip, ref, f"Window sweep at Z={z:.2f}")
            clear(tr * mount, ref, f"Fixed mount at Z={z:.2f}")
    for ang in range(-ANGLE, ANGLE + 1):
        move = Pos(0, drive_point(ang)[0] - PIN_STOP, 0)
        runner = move * slider
        spinning = rotate_horn(horn, ang)
        follower = rotate_horn(pin, ang)
        clear(static, runner, f"Slider at {ang} deg")
        clear(spinning, runner, f"Horn at {ang} deg")
        clear(servo, spinning, f"Horn / motor case at {ang} deg")
        clear(mount, spinning, f"Horn / mount at {ang} deg")
        clear(runner, follower, f"Follower / slot at {ang} deg")
        clear(static, follower, f"Follower / static at {ang} deg")
    assert slider.distance_to(mount) < 1e-6
    assert (Pos(0, -.2, 0) * slider).intersect(mount)[0].volume > .1
    export_part(mount, "01_servo_mount", Rot(90, 0, 0))
    export_part(slider, "02_key_slider", Rot(0, 90, 0))
    children = [painted(s, label, color) for s, label, color in zip(refs,
                ["REF_dock", "REF_frame", "REF_sleeve"], ["Silver", "LightSteelBlue", "DarkSeaGreen"])]
    wifi = exo.make_reference_parts()[0]
    children.append(painted(wifi, "REF_WiFi_3_Pro", "SlateGray"))
    tr = Pos(KEY_X, WALL_Y, KEY_Z[0])
    rest = Pos(0, TRAVEL, 0)
    for s, label, color in [(mount, "01_servo_mount", "SteelBlue"), (rest * slider, "02_key_slider", "Orange"),
            (rest * pad, "REF_1mm_soft_pad", "SeaGreen"), (servo, "REF_MG90S", "RoyalBlue"),
            (rotate_horn(horn, -ANGLE), "REF_original_horn", "DimGray"),
            (rotate_horn(pin, -ANGLE), "REF_M2_drive_pin", "Silver")]:
        children.append(painted(tr * s, label, color))
    export_step(Compound(label="Pro_at_rest", children=children), OUT / "assembly_at_rest.step")
    section_views(refs, wifi, mount, slider, pad, pin, horn, servo)
    print(f"69 crank positions, both windows, hard stop, insertion gap {insertion_gap:.2f} mm, travel {TRAVEL:.2f} mm")

def section_views(refs, wifi, mount, slider, pad, pin, horn, servo):
    from PIL import Image, ImageDraw, ImageFont
    import numpy as np
    tr = Pos(KEY_X, WALL_Y, KEY_Z[0])
    meshes = []
    colors = ["#54646e", "#8596a3", "#70a28c", "#404851", "#235780", "#d57719", "#27905c", "#7c54a2", "#61597c", "#638cad"]
    for shape in refs + [wifi, tr * mount, tr * slider, tr * pad, tr * rotate_horn(pin, ANGLE), tr * rotate_horn(horn, ANGLE), tr * servo]:
        verts, faces = shape.tessellate(.08)
        meshes.append(trimesh.Trimesh(vertices=[tuple(p) for p in verts], faces=faces, process=False))
    for title, normal, axes, origin, lims in [
        ("YZ", [1,0,0], (1,2), [KEY_X,0,0], (28,87,42,74)),
        ("YZ_horn", [1,0,0], (1,2), [KEY_X + 3.0,0,0], (28,87,42,74)),
        ("XY", [0,0,1], (1,0), [0,0,KEY_Z[0]], (28,87,-10,22))]:
        img = Image.new("RGB", (1000,630), "white")
        draw = ImageDraw.Draw(img)
        font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 18)
        scale = 15
        def project(p):
            return (50+(p[axes[0]]-lims[0])*scale, 545-(p[axes[1]]-lims[2])*scale)
        for idx,(mesh,c) in enumerate(zip(meshes, colors)):
            lines = trimesh.intersections.mesh_plane(mesh, plane_normal=normal, plane_origin=origin)
            for a,b in lines:
                draw.line([project(a),project(b)], fill=c,width=2)
                if idx in (5,6):
                    shift=np.array([0,TRAVEL,0])
                    draw.line([project(a+shift),project(b+shift)],fill="#a6b2b9",width=1)
        draw.rectangle((0,0,1000,53), fill="white")
        draw.rectangle((0,545,1000,630), fill="white")
        section = f"X = {origin[0]:.2f}" if normal[0] else f"Z = {origin[2]:.2f}"
        draw.text((35,16), f"Wi-Fi 3 Pro   /   {title.replace('_', ' ')} section at {section} mm   /   mechanical stop", fill="#25323b", font=font)
        draw.text((35,575),"Blue: guide     Orange: slider at stop     Green: pad     Gray ghost: slider at rest     Scale bar: 10 mm", fill="#25323b", font=font)
        draw.line([(55,553),(55+10*scale,553)],fill="#25323b",width=3)
        img.save(OUT / f"section_{title}.png")

def make_project():
    """Resolve installed Bambu profiles and re-slice the exported project on its own."""
    import json
    import shutil
    import subprocess
    import tempfile
    from xml.etree import ElementTree
    from zipfile import ZipFile

    app = Path("/Applications/BambuStudio.app/Contents")
    profiles = app / "Resources/profiles/BBL"

    def resolved(folder, name):
        config = json.loads((profiles / folder / (name + ".json")).read_text())
        parent = config.pop("inherits", None)
        result = resolved(folder, parent) if parent else {}
        for item in config.pop("include", []):
            result.update(resolved(folder, item))
        result.update(config)
        return result

    machine = resolved("machine", "Bambu Lab X2D 0.4 nozzle")
    process = resolved("process", "0.20mm Standard @BBL X2D")
    filament = resolved("filament", "Generic PETG @BBL X2D 0.4 nozzle")
    # Bambu exports these physical nozzle assignments with the plate.
    with ZipFile(CAD / "exo_v3_lite/exo_v3_lite_X2D.3mf") as base:
        old = json.loads(base.read("Metadata/project_settings.config"))
    assert old["printer_settings_id"] == machine["name"]
    for key in ("extruder_nozzle_count", "extruder_nozzle_slot", "extruder_nozzle_stats",
                "extruder_nozzle_stats_new", "extruder_nozzle_diameter", "extruder_nozzle_volume_type"):
        machine[key] = old[key]
    process.update(wall_loops="3", sparse_infill_density="15%", enable_support="0",
                   curr_bed_type="Textured PEI Plate", brim_type="no_brim")
    project_name = "servo_trial_PETG_X2D.3mf"
    with tempfile.TemporaryDirectory() as scratch:
        tmp = Path(scratch)
        paths = []
        for name, settings in [("machine", machine), ("process", process), ("filament", filament)]:
            path = tmp / (name + ".json")
            path.write_text(json.dumps(settings))
            paths.append(str(path))
        cli = [str(app / "MacOS/BambuStudio"), "--debug", "2", "--outputdir", scratch]
        def bambu(args):
            run = subprocess.run(cli + args, cwd=tmp, capture_output=True, text=True)
            if run.returncode:
                raise RuntimeError(run.stdout + run.stderr)
        bambu(["--load-settings", ";".join(paths[:2]), "--load-filaments", paths[2],
               "--arrange", "1", "--export-3mf", project_name,
               str(OUT / "01_servo_mount.stl"), str(OUT / "02_key_slider.stl")])
        # Give both parts known plate coordinates. Studio's automatic spacing here is 2 mm.
        arranged = tmp / project_name
        proj = tmp / "spaced.3mf"
        with ZipFile(arranged) as original, ZipFile(proj, "w") as spaced:
            for entry in original.infolist():
                data = original.read(entry)
                if entry.filename == "3D/3dmodel.model":
                    from xml.dom import minidom
                    model = minidom.parseString(data)
                    items = model.getElementsByTagName("item")
                    assert len(items) == 2
                    for item, cx in zip(items, (102, 150)):
                        matrix = item.getAttribute("transform").split()
                        matrix[9:11] = [str(cx), "128"]
                        item.setAttribute("transform", " ".join(matrix))
                    data = model.toxml(encoding="utf-8")
                spaced.writestr(entry, data)
        # Normalize project metadata and thumbnails using the installed Studio before final slicing.
        bambu(["--arrange", "0", "--export-3mf", "ready.3mf", str(proj)])
        proj = tmp / "ready.3mf"
        with ZipFile(proj) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
            assert settings["filament_type"] == ["PETG"]
            assert settings["curr_bed_type"] == "Textured PEI Plate"
            assert settings["enable_support"] == "0" and settings["wall_loops"] == "3"
            assert settings["printer_settings_id"] == machine["name"]
            assert settings["filament_settings_id"] == [filament["name"]]
            assert len(settings["machine_start_gcode"]) > 1000
        bambu(["--slice", "1", "--export-3mf", "checked.3mf", str(proj)])
        with ZipFile(tmp / "checked.3mf") as archive:
            assert len(archive.read("Metadata/plate_1.gcode")) > 10000
            info = ElementTree.fromstring(archive.read("Metadata/slice_info.config"))
            metrics = {m.get("key"): m.get("value") for m in info.findall("plate/metadata")}
            assert metrics["outside"] == "false" and metrics["support_used"] == "false"
            assert len(info.findall("plate/object[@skipped='false']")) == 2
            print(f"X2D PETG: {metrics['weight']} g, {metrics['prediction']} s, 2 objects, support off")
        shutil.copyfile(proj, OUT / project_name)

if __name__ == "__main__":
    main()
    make_project()
