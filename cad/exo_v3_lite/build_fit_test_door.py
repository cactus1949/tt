"""Exo v3 Lite Rev 6 — Ultra-Compact 1:1 Corner Door & 4-Step Magnetic-Force Fit-Test (~8.5 g, ~18 min on X2D!)

Crops ONLY the `15.6 x 38.0 x 24.8 mm` UKey-door corner (`Y = +25.0..+40.6, Z = 0..38.0 mm`) from exact Rev 6
geometry so you can test the empty-bay stop, straight slide, flip feel, twin `Ø3x10` pins, and 4 magnetic-gap
levels (`1.15 / 1.95 / 2.15 / 2.85 mm`) in < 20 minutes using ~8.5 g of filament!
"""
from __future__ import annotations

import json
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
import trimesh
from build123d import Color, Compound, Location, Pos, Rot, export_step, export_stl

import build_exo_v3_lite as rev6

TEST_Y_CUT = 25.00        # Only 15.6 mm long in Y (+25.0..+40.6) — open back lets you finger-push to simulate spring!
TEST_Z_CUT = 38.00        # Cleanly clears lower-rear M3 countersink (top=36.65 mm) with 1.35 mm solid rim!
SHIM_EXTRA_DEPTH = 1.80   # Extends Frame Magnet A slot from Y=32.50 back to Y=30.70 (1.20 mm solid wall to weight pocket!)
EXTRA_M2_POS = (27.50, 3.40)  # Extra bottom clamping M2x10 screw so the tiny test cover stays dead-flat around PIN1!

OUT_DIR = Path(__file__).resolve().parent / "fit_test_door"
STEP_DIR = OUT_DIR / "step"
STL_DIR = OUT_DIR / "stl"


def make_fit_test_parts():
    frame_full = rev6.make_exo_frame()
    cover_full = rev6.make_exo_cover()
    door = rev6.make_ukey_door()

    crop_box = rev6.B(
        rev6.EXO_X_MIN - 2.0, rev6.EXO_X_MAX + 2.0,
        TEST_Y_CUT, rev6.EXO_Y_MAX + 2.0,
        -1.0, TEST_Z_CUT,
    )
    t_frame = frame_full & crop_box
    t_cover = cover_full & crop_box

    # Clear tiny local bottom tongue segment around EXTRA_M2_POS so the test cover clamps flat on solid mating face
    my, mz = EXTRA_M2_POS
    t_cover -= rev6.B(rev6.COVER_X1, rev6.PARTING_X + rev6.LIP_DEPTH + 0.5, TEST_Y_CUT - 0.5, 30.0, -0.5, 6.8)
    # Add extra bottom M2x10 clamping hole (tap in frame, countersunk clearance in cover)
    t_frame -= rev6.cyl_x(rev6.PARTING_X - 0.2, my, mz, rev6.M2_TAP_R, 8.2)
    t_cover -= rev6.cyl_x(rev6.EXO_X_MIN - 0.2, my, mz, rev6.M2_CLEAR_R, (rev6.COVER_X1 - rev6.EXO_X_MIN) + 0.6)
    t_cover -= rev6.cone_x(rev6.EXO_X_MIN - 0.1, my, mz, rev6.M2_CSK_R, rev6.M2_CLEAR_R, rev6.M2_CSK_D)

    # Extend Frame Magnet A slot `-1.80 mm` toward `-Y` (`Y = 30.70..35.62`, total `4.92 mm`!)
    t_frame -= rev6.B(
        rev6.UKEY_BAY_X1 - 0.5,
        rev6.MAG_CX + 3.08,
        rev6.MAG_FRAME_Y0 - 0.05 - SHIM_EXTRA_DEPTH,
        rev6.MAG_FRAME_Y0 + rev6.MAG_T + 0.07,
        rev6.MAG_CZ - 3.08,
        rev6.MAG_CZ + 3.08,
    )

    # 3 Precision Drop-In Magnetic-Gap Shims (1 / 2 / 3 corner notches = 0.8 / 1.0 / 1.7 mm)
    def make_shim(thickness: float, notches: int):
        w = 5.90
        s = rev6.B(-w / 2, +w / 2, -w / 2, +w / 2, 0.0, thickness)
        corners = [(+w / 2, +w / 2), (-w / 2, +w / 2), (-w / 2, -w / 2)]
        for i in range(notches):
            cx, cy = corners[i]
            s -= Pos(cx, cy, thickness / 2) * Rot(0, 0, 45) * rev6.B(-0.75, 0.75, -0.75, 0.75, -thickness, thickness)
        return s

    shim_0p8 = make_shim(0.80, 1)
    shim_1p0 = make_shim(1.00, 2)
    shim_1p7 = make_shim(1.70, 3)

    # Corner hardware reference (2x Ø3x10 pins + 2x Ø6x3 magnets)
    pin1 = rev6.cyl_x(rev6.PIN1_X0, rev6.HINGE_Y, rev6.HINGE_Z, rev6.HINGE_PIN_D / 2, rev6.HINGE_PIN_L)
    pin2 = rev6.cyl_x(rev6.PIN2_X0, rev6.HINGE_Y, rev6.HINGE_Z, rev6.HINGE_PIN_D / 2, rev6.HINGE_PIN_L)
    mag_a = rev6.cyl_y(rev6.MAG_CX, rev6.MAG_FRAME_Y0, rev6.MAG_CZ, rev6.MAG_D / 2, rev6.MAG_T)
    mag_b = rev6.cyl_y(rev6.MAG_CX, rev6.MAG_DOOR_Y0, rev6.MAG_CZ, rev6.MAG_D / 2, rev6.MAG_T)
    hw_corner = Compound(children=[pin1, pin2, mag_a, mag_b])

    return t_frame, t_cover, door, shim_0p8, shim_1p0, shim_1p7, hw_corner


def verify_fit_test(t_frame, t_cover, door, shim_0p8, shim_1p0, shim_1p7, hw_corner):
    for name, part in [
        ("T1_mini_frame_corner", t_frame),
        ("T2_mini_cover_corner", t_cover),
        ("T3_ukey_door", door),
        ("T5a_mag_shim_0p8mm", shim_0p8),
        ("T5b_mag_shim_1p0mm", shim_1p0),
        ("T5c_mag_shim_1p7mm", shim_1p7),
    ]:
        assert part.is_valid and len(part.solids()) == 1, f"{name}: valid={part.is_valid}, solids={len(part.solids())}"

    slot_y0 = rev6.MAG_FRAME_Y0 - 0.05 - SHIM_EXTRA_DEPTH
    assert slot_y0 - 29.50 >= 1.15

    for lbl, a, b in [
        ("T1 vs T2", t_frame, t_cover),
        ("T3 door vs T1", door, t_frame),
        ("T3 door vs T2", door, t_cover),
        ("hw vs T1", hw_corner, t_frame),
        ("hw vs T2", hw_corner, t_cover),
        ("hw vs T3", hw_corner, door),
    ]:
        ov = rev6.common_volume(a, b)
        assert ov < 0.05, f"Overlap {lbl}: {ov:.4f} mm³"

    empty_block = rev6.common_volume(
        t_frame,
        Pos(0, rev6.HINGE_Y, rev6.HINGE_Z) * Rot(+3.0, 0, 0) * Pos(0, -rev6.HINGE_Y, -rev6.HINGE_Z) * door,
    )
    assert empty_block > 25.0
    for dz in (0.0, -1.5, -rev6.SLIDE_STROKE):
        d_s = Pos(0, 0, dz) * door
        assert rev6.common_volume(t_frame, d_s) < 0.05
        assert rev6.common_volume(t_cover, d_s) < 0.05
    d_slid = Pos(0, 0, -rev6.SLIDE_STROKE) * door
    for deg in (5.0, 30.0, 75.0, 95.0):
        d_r = Pos(0, rev6.HINGE_Y, rev6.HINGE_Z) * Rot(-deg, 0, 0) * Pos(0, -rev6.HINGE_Y, -rev6.HINGE_Z) * d_slid
        assert rev6.common_volume(t_frame, d_r) < 0.05
        assert rev6.common_volume(t_cover, d_r) < 0.05

    print(f"[PASS] Ultra-Mini Corner Fit-Test ALL CLEAR | Empty-Inward-Stop={empty_block:.1f} mm³ | 4-Step Slot Wall={slot_y0 - 29.50:.2f} mm!")


def pack_3mf(filename: str, layout: list[tuple[str, float, float]]):
    model = ET.Element("model", unit="millimeter", xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    ET.SubElement(model, "metadata", name="Application").text = "BambuStudio-02.09.02.62"
    ET.SubElement(model, "metadata", name="BambuStudio:3mfVersion").text = "1"
    resources, build, config = ET.SubElement(model, "resources"), ET.SubElement(model, "build"), ET.Element("config")
    plate = ET.SubElement(config, "plate")
    ET.SubElement(plate, "metadata", key="plater_id", value="1")

    placed_boxes = []
    for idx, (name, px, py) in enumerate(layout, 1):
        part = trimesh.load_mesh(STL_DIR / f"{name}.stl")
        ext = part.extents
        bx0, bx1, by0, by1 = px - ext[0] / 2, px + ext[0] / 2, py - ext[1] / 2, py + ext[1] / 2
        assert 4.0 <= bx0 and bx1 <= 252.0 and 4.0 <= by0 and by1 <= 252.0, f"OOB: {name}"
        for oname, ox0, ox1, oy0, oy1 in placed_boxes:
            if bx0 < ox1 + 3.0 and bx1 + 3.0 > ox0 and by0 < oy1 + 3.0 and by1 + 3.0 > oy0:
                raise AssertionError(f"Plate overlap: {name} vs {oname}")
        placed_boxes.append((name, bx0, bx1, by0, by1))

        obj = ET.SubElement(resources, "object", id=str(idx), type="model", name=name)
        mesh = ET.SubElement(obj, "mesh")
        verts = ET.SubElement(mesh, "vertices")
        for vx, vy, vz in part.vertices:
            ET.SubElement(verts, "vertex", x=f"{vx:.5f}", y=f"{vy:.5f}", z=f"{vz:.5f}")
        tris = ET.SubElement(mesh, "triangles")
        for i, j, k in part.faces:
            ET.SubElement(tris, "triangle", v1=str(i), v2=str(j), v3=str(k))
        cx, cy, _ = part.bounds.mean(axis=0)
        z0 = part.bounds[0][2]
        ET.SubElement(build, "item", objectid=str(idx), transform=f"1 0 0 0 1 0 0 0 1 {px - cx:.3f} {py - cy:.3f} {-z0:.3f}")
        inst = ET.SubElement(plate, "model_instance")
        for k, v in [("object_id", idx), ("instance_id", 0), ("identify_id", idx + 1)]:
            ET.SubElement(inst, "metadata", key=k, value=str(v))

    baseline = OUT_DIR.parent.parent / "single-slot-mag-latch-v3/fit-test/single-slot-mag-latch-v3-PLA-fit-test.3mf"
    settings = json.loads(ZipFile(baseline).read("Metadata/project_settings.config")) if baseline.exists() else {}
    settings.update(enable_support="0", wall_loops="3", sparse_infill_density="15%")
    with ZipFile(OUT_DIR / filename, "w", ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", '<Types xmlns="http://schemas.openxmlformats.org/package/2015/02"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>'.replace("package/2015/02", "package/2006/content-types"))
        zf.writestr("_rels/.rels", '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        zf.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))
        zf.writestr("Metadata/model_settings.config", ET.tostring(config))
        zf.writestr("Metadata/project_settings.config", json.dumps(settings))


def render_preview(t_frame, t_cover, door, hw_corner):
    from PIL import Image, ImageDraw

    def to_tm(shape):
        verts, faces = shape.tessellate(0.06, 0.12)
        return trimesh.Trimesh(vertices=np.array([[p.X, p.Y, p.Z] for p in verts]), faces=np.array(faces), process=False)

    meshes = [
        ("T1_MiniFrame", to_tm(t_frame), (45, 70, 95)),
        ("T2_MiniCover", to_tm(t_cover), (155, 85, 50)),
        ("T3_Door", to_tm(door), (215, 55, 55)),
        ("2xPin+2xMag", to_tm(hw_corner), (90, 95, 105)),
    ]

    W, H = 960, 760
    img = Image.new("RGB", (W, H), (248, 249, 246))
    draw = ImageDraw.Draw(img)
    bu, bv = (22, 44), (-16, 16)
    pad_px = 70
    scale = min((W - 2 * pad_px) / (bu[1] - bu[0]), (H - 2 * pad_px) / (bv[1] - bv[0]))
    ox, oy = (W - (bu[1] - bu[0]) * scale) / 2 - bu[0] * scale, (H + (bv[1] - bv[0]) * scale) / 2 + bv[0] * scale
    to_px = lambda u, v: (ox + u * scale, oy - v * scale)
    for gu in range(22, 45, 2):
        draw.line([to_px(gu, bv[0]), to_px(gu, bv[1])], fill=(210, 218, 212) if gu % 10 == 0 else (232, 236, 232), width=1)
    for gv in range(-16, 18, 2):
        draw.line([to_px(bu[0], gv), to_px(bu[1], gv)], fill=(210, 218, 212) if gv % 10 == 0 else (232, 236, 232), width=1)

    o_v, n_v, u_v, v_v = np.array([0, 0, rev6.MAG_CZ], float), np.array([0, 0, 1], float), np.array([0, 1, 0], float), np.array([1, 0, 0], float)
    for _, m, col in meshes:
        lines = trimesh.intersections.mesh_plane(m, plane_normal=n_v, plane_origin=o_v)
        if lines is not None and len(lines):
            for p0, p1 in lines:
                draw.line([to_px(float(np.dot(p0, u_v)), float(np.dot(p0, v_v))), to_px(float(np.dot(p1, u_v)), float(np.dot(p1, v_v)))], fill=col, width=3)
    draw.text((24, 16), "Ultra-Mini Corner Fit-Test XY @ Z=22.3 mm (15.6 x 38.0 x 24.8 mm, ~8.5 g, 4-Step Mag Slot!)", fill=(25, 35, 35))
    lx = 24
    for lbl, _, col in meshes:
        draw.rectangle([lx, H - 36, lx + 14, H - 22], fill=col)
        draw.text((lx + 18, H - 35), lbl, fill=(30, 35, 35))
        lx += 160
    img.save(OUT_DIR / "preview_fit_test_xy_mag_slot.png")


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)

    # Clean stale larger-test files
    for old_dir in (STEP_DIR, STL_DIR):
        for f in old_dir.glob("*"):
            f.unlink()

    print("Building Ultra-Compact 1:1 Corner Door & 4-Step Magnet Fit-Test (~8.5 g)...")
    t_frame, t_cover, door, shim_0p8, shim_1p0, shim_1p7, hw_corner = make_fit_test_parts()
    verify_fit_test(t_frame, t_cover, door, shim_0p8, shim_1p0, shim_1p7, hw_corner)

    asm_children = []
    for label, shape, col, offset in [
        ("T1_mini_frame_corner", t_frame, Color(0.24, 0.29, 0.33), (0, 0, 0)),
        ("T2_mini_cover_corner", t_cover, Color(0.35, 0.41, 0.46), (0, 0, 0)),
        ("T3_ukey_door", door, Color(0.84, 0.32, 0.24), (0, 0, 0)),
        ("T5a_mag_shim_0p8mm", shim_0p8, Color(0.20, 0.72, 0.48), (+20.0, 26.0, 0.0)),
        ("T5b_mag_shim_1p0mm", shim_1p0, Color(0.20, 0.62, 0.82), (+20.0, 33.5, 0.0)),
        ("T5c_mag_shim_1p7mm", shim_1p7, Color(0.75, 0.42, 0.85), (+20.0, 41.0, 0.0)),
    ]:
        s = shape.moved(Location())
        s.label = label
        s.color = col
        export_step(s, STEP_DIR / f"{label}.step")
        s_asm = shape.moved(Location(offset))
        s_asm.label = label
        s_asm.color = col
        asm_children.append(s_asm)

    hw_s = hw_corner.moved(Location())
    hw_s.label = "REF_2xPin3x10_2xMag6x3"
    hw_s.color = Color(0.82, 0.85, 0.88, 0.95)
    asm_children.append(hw_s)

    export_step(Compound(label="FitTest_MiniCorner_Rev6", children=asm_children), OUT_DIR / "assembly_fit_test_door.step")

    oriented = [
        ("T1_mini_frame_corner", Rot(0, 90, 0) * t_frame),
        ("T2_mini_cover_corner", Rot(0, -90, 0) * t_cover),
        ("T3_ukey_door", Rot(0, -90, 0) * door),
        ("T5a_mag_shim_0p8mm", shim_0p8),
        ("T5b_mag_shim_1p0mm", shim_1p0),
        ("T5c_mag_shim_1p7mm", shim_1p7),
    ]
    tot_petg, tot_absgf = 0.0, 0.0
    print("--- Ultra-Mini Corner Fit-Test STLs (0-Support, ~18 min on X2D!) ---")
    for name, shape in oriented:
        bb = shape.bounding_box()
        placed = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * shape
        target = STL_DIR / f"{name}.stl"
        export_stl(placed, target, tolerance=0.05, angular_tolerance=0.10)
        mesh = trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split()) == 1, f"Not watertight: {name}"
        vol = mesh.volume / 1000.0
        ext = mesh.extents
        w_petg = vol * 0.65 * 1.27
        w_absgf = vol * 0.65 * 1.08
        tot_petg += w_petg
        tot_absgf += w_absgf
        print(f"  {name:24s} {ext[0]:5.1f}x{ext[1]:5.1f}x{ext[2]:5.1f} mm | {vol:5.2f} cm³ | PETG ≈ {w_petg:4.1f} g | ABS-GF ≈ {w_absgf:4.1f} g")
    print(f"  => Total Ultra-Mini Plate: PETG ≈ {tot_petg:.1f} g | ABS-GF/ASA ≈ {tot_absgf:.1f} g")

    pack_3mf(
        "fit_test_door_X2D.3mf",
        [
            ("T1_mini_frame_corner", 106.0, 128.0),
            ("T2_mini_cover_corner", 154.0, 128.0),
            ("T3_ukey_door",         106.0, 108.0),
            ("T5a_mag_shim_0p8mm",   138.0, 108.0),
            ("T5b_mag_shim_1p0mm",   150.0, 108.0),
            ("T5c_mag_shim_1p7mm",   162.0, 108.0),
        ],
    )
    render_preview(t_frame, t_cover, door, hw_corner)
    print("Done! Open fit_test_door/fit_test_door_X2D.3mf in Bambu Studio.")


if __name__ == "__main__":
    main()
