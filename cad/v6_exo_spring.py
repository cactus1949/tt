"""Pre-assembled captive dual-spring adaptive single-slot variant (25 mm exoskeleton, fits 33 mm 6-slot pitch).

Printing: 3 parts for the exoskeleton (frame + cover-spring + spring-pad), plus slot & plug-holder.
Pre-assembly: snap spring-pad onto cover-spring's 3 captive snap-guide posts with 2x half-cut
0.5x6x15 mm (or 0.6x6x15 mm) springs sandwiched inside -> becomes ONE self-contained spring-loaded
back-cover module! End users only handle 2 parts (frame + spring back-cover) and never touch loose springs.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED

import trimesh
from build123d import Plane, Pos, Rot, RectangleRounded, loft, export_stl

from v40_model import B, cyl_x, cyl_z, cone_x, cone_z, rbox_z, rbox_x
import v6_params as p

OUT = Path(__file__).with_name("v6-exo-spring")
WEB = OUT.parent.parent / "viewer"
Y = 25.0
RAISE = 12.0
FLOOR = p.V6_SLOT_FLOOR_Z + RAISE
SW = p.SW_X_OFF
SW_TOP = p.SW_Z_TOP + p.V6_Z_SHIFT + RAISE
SW_BOTTOM = SW_TOP - p.SW_BODY[2]
HOLE_Z = SW_BOTTOM + p.SW_HOLE_Z_FROM_BOT

EXO_HALF_X = 12.5
DEV_FACE_X = 11.15
PARTING_X = -10.30
COVER_X1 = -10.35

GUIDES = [(-4.5, Y - 17), (-6.3, Y + 17)]
GUIDE_R = 1.8
GUIDE_CYL_H = 5.2
GUIDE_CONE_H = 2.0
CARRIER_SCREWS = [(-5.15, Y + 5.6), (5.15, Y + 5.6)]
COVER_SCREWS = [(14.5, 4.4), (35.5, 4.4)]  # lowered 0.4 mm to give extra wall below lower captive posts
HOOK_YS = [(9.0, 17.5), (32.5, 41.0)]
SPRING_ZS = (20.0, 96.0)  # tucked cleanly into top/bottom solid bands so center window is 100% open!
SPRING_CUP_R = 3.30
SPRING_PIN_R = 2.15

# 3 captive snap-guide posts (1 top-center above WiFi, 2 bottom flanking receptacle below WiFi).
# Each tuple: (y0, y1, z0, z1) of the guide post body extending from COVER_X1 to CAPTIVE_TIP_X.
CAPTIVE_POSTS = [
    (22.2, 27.8, 110.2, 112.4),  # top center, sits in frame top pocket above WiFi (Z>109.5)
    (13.0, 17.0, 7.3, 9.0),      # bottom front, between front guide & receptacle, below WiFi (Z<9.38)
    (33.0, 37.0, 7.3, 9.0),      # bottom rear, between receptacle & rear guide, below WiFi (Z<9.38)
]
CAPTIVE_TIP_X = -1.85  # barb at -2.80..-1.85 catches pad cleanly at 14.0 mm (full 4.3 mm smooth travel!)


def section(z, width, depth, radius):
    return Pos(0, Y, z) * RectangleRounded(width, depth, radius)


def make_body():
    body = rbox_z(-16, 16, Y - 38.4, Y + 38.4, -12.5, 92 + RAISE, 7.4)
    cavity = loft([section(*dims) for dims in [
        (12, 25.8, 66.8, 3.4), (31, 25.8, 66.8, 3.4), (36, 26.6, 67.6, 3.8),
        (84, 26.6, 67.6, 3.8), (92, 29.6, 73.6, 6.0), (93, 29.6, 73.6, 6.0)
    ]], ruled=True)
    body -= Pos(0, 0, RAISE) * cavity
    body -= cyl_z(3.32, -20.5, 97.7, 8.4, 3.4)
    body -= B(-17, 17, -6.6, 34.6, -13, -1.9)
    body -= rbox_x(-17, 17, Y - 17, Y + 17, 24 + RAISE, 78 + RAISE, 7)
    body -= B(SW - 5.6, SW + 5.6, p.SW_Y - 11, p.SW_Y + 11, -13, FLOOR + 1)
    body -= B(-17, 17, -10.5, -5, 2.6, 11.2)
    body -= B(-17, 17, 38, 54, -12.6, -2)
    body -= B(-4.5, 4.5, -10.4, Y + 6, -12.6, 8)
    body -= Pos(0, 0, RAISE) * B(-7.28, 17, Y - 5.75, Y + 7.38, -6.78, 12.15)
    body -= Pos(0, 0, RAISE) * B(-7.28, 17, Y - 7.65, Y + 9.28, 4.86, 7.14)
    body -= B(-7.28, 17, Y - 4.2, Y + 4.2, -12.6, -6.6 + RAISE)
    for sx, sy in CARRIER_SCREWS:
        body -= cyl_z(sx, sy, -3.0, p.M2_CLEAR_R, 10.0)
    for dy in (-p.SW_HOLE_PITCH / 2, p.SW_HOLE_PITCH / 2):
        body -= cyl_x(-17, p.SW_Y + dy, HOLE_Z, 2.8, 34)
    for side in (-1, 1):
        x0 = SW + 3.35 if side > 0 else SW - 4.95
        ear = B(x0, x0 + 1.6, p.SW_Y - 10.6, p.SW_Y + 10.6, RAISE - 1.6, SW_TOP - 2.2)
        for dy in (-p.SW_HOLE_PITCH / 2, p.SW_HOLE_PITCH / 2):
            ear -= cyl_x(x0 - .2, p.SW_Y + dy, HOLE_Z, p.M2_CLEAR_R, 2)
        for dy in (-10.3, 10.3):
            ear += B(x0, x0 + 1.6, p.SW_Y + dy - 1, p.SW_Y + dy + 1, RAISE - 1.6, RAISE + 8.8)
        body += ear
    for x, y in GUIDES:
        body += cyl_z(x, y, FLOOR - .2, GUIDE_R, GUIDE_CYL_H + .2) + cone_z(x, y, FLOOR + GUIDE_CYL_H, GUIDE_R, .65, GUIDE_CONE_H)
    for x0, x1 in [(-11.2, -7.8), (7.8, 11.2)]:
        body -= B(x0, x1, 20.5, 34.5, -13, FLOOR + 1)
    body -= B(1.6, 9.5, 54.8, 65, FLOOR + 23.2, FLOOR + 45.9)
    return body


def make_carrier():
    carrier = B(-7, 7, Y - 5.5, Y + 7.1, -6.5, 11.95)
    carrier += B(-7, 7, Y - 7.4, Y + 9.0, 5, 7)
    carrier -= B(-3.35, 3.35, Y - 10, Y + 5.5, -4.90, 11.35)
    carrier -= B(-1.65, 1.65, Y - 10, Y + 4.5, 11.34, 12.1)
    carrier -= B(-2.55, 2.55, Y - 10, Y + 2.55, -6.6, -4.89)
    for sx, sy in CARRIER_SCREWS:
        carrier -= cyl_z(sx, sy, -6.6, p.M2_TAP_R, 8.5)
    return Pos(0, 0, RAISE) * carrier


def exo_outer():
    return rbox_z(-EXO_HALF_X, EXO_HALF_X, Y - 33, Y + 33, 0, 116, 3.8) & rbox_x(-14, 14, -8, 58, 0, 116, 8)


def make_exoskeleton():
    f = exo_outer() & B(PARTING_X, 14, -10, 60, -1, 117)
    f -= B(-14, DEV_FACE_X + .25, -2.55, 56.8, 9.38, 110.05)
    f -= rbox_x(10.5, 14, .5, 53.6, 15.5, 105, 9)
    # Two deep top hook pockets behind a solid 2.0 mm retaining lip.
    for y0, y1 in HOOK_YS:
        f -= B(PARTING_X - .2, PARTING_X + 4.6, y0 - .25, y1 + .25, 109.7, 112.1)
        f -= B(PARTING_X + 2.0, PARTING_X + 4.6, y0 - .25, y1 + .25, 112.0, 114.8)
    # Clearance pockets in frame top & bottom walls for the 3 captive snap-guide posts + pad ears.
    for y0, y1, z0, z1 in CAPTIVE_POSTS:
        # Leave generous Z clearance (-2.5 mm for hook-slide installation) and X clearance to -1.8.
        z_lo = z0 - 2.6 if z0 > 50 else z0 - 0.35
        z_hi = z1 + 1.8 if z0 > 50 else z1 + 0.50
        f -= B(PARTING_X - .2, CAPTIVE_TIP_X + .7, y0 - 2.0, y1 + 2.0, z_lo, z_hi)
    # Two bottom M3x5x4.5 heat-set insert pockets + screw-tip relief.
    for sy, sz in COVER_SCREWS:
        f -= cyl_x(PARTING_X - .2, sy, sz, p.M3_INSERT_R, 5.7)
        f -= cyl_x(PARTING_X + 5.3, sy, sz, p.M3_CLEAR_R, 3.8)
    # Internal USB-C routing.
    f -= B(-14, 9.9, -6.7, 2, 53.3, 66)
    f -= B(-14, 9.9, -6.7, -2.5, 7.2, 54)
    f -= B(0.5, 9.9, -6.7, 19.8, 7.15, 8.75)
    # Bottom Type-C female receptacle under a solid 2.23 mm roof.
    f -= B(-14, 3.85, Y - 6.45, Y + 6.45, 0.50, 7.15)
    f -= B(0.5, 3.85, Y - 7.5, Y - 5.2, 6.90, 8.75)
    # 45° chamfered pill-shaped power-key opening.
    btn_cut = loft([
        Plane.XZ.offset(-y) * Pos(5.35, 34.55) * RectangleRounded(w, h, r)
        for y, w, h, r in [(54.9, 7.3, 22.5, 3.0), (56.4, 7.3, 22.5, 3.0), (58.0, 10.5, 25.7, 4.6), (59.2, 12.9, 28.1, 5.8)]
    ], ruled=True)
    f -= btn_cut
    f -= rbox_z(-2, 2, Y - 4.85, Y + 4.85, -1, 0.7, 1.65)
    for x, y in GUIDES:
        hr = GUIDE_R + .35
        h_depth = GUIDE_CYL_H + GUIDE_CONE_H + .7
        if y > Y:
            f -= cyl_z(x, y, -.1, hr, h_depth)
        else:
            f -= rbox_z(x - hr, x + hr, y - hr - .45, y + hr + .45, -.1, h_depth, hr - .02)
    return f


def make_back_cover():
    """Minimalist pre-assembled spring back-cover: one clean central window, springs 100% hidden."""
    cover = exo_outer() & B(-14, COVER_X1, -10, 60, -1, 117)
    # One clean, centered, unobstructed cooling window (springs sit cleanly above & below at Z=20/96).
    cover -= rbox_x(-14, -9, 6.0, 44.0, 26.0, 90.0, 7.0)
    # Top hook tongues lock 2.3 mm behind the frame's 2.0 mm lip.
    for y0, y1 in HOOK_YS:
        cover += B(COVER_X1 - .1, COVER_X1 + 4.35, y0, y1, 110.0, 111.8)
        cover += B(COVER_X1 + 2.30, COVER_X1 + 4.35, y0, y1, 111.7, 114.4)
    # Integral pusher block clamps the bottom Type-C receptacle against +3.85.
    cover += B(COVER_X1 - .1, -3.70, Y - 4.5, Y + 4.5, 3.20, 6.50)
    # Two hidden recessed Ø6.6 mm spring cups + Ø4.3 mm anti-buckling guide pins on top/bottom solid bands.
    for sz in SPRING_ZS:
        cover -= cyl_x(-11.30, Y, sz, SPRING_CUP_R, 1.2)
        cover += cyl_x(-11.35, Y, sz, SPRING_PIN_R, 2.75)
    # Three captive snap-guide posts: push spring-pad onto these once to form a permanent 1-piece module!
    for y0, y1, z0, z1 in CAPTIVE_POSTS:
        cover += B(COVER_X1 - .1, CAPTIVE_TIP_X, y0, y1, z0, z1)
        if z0 > 50:
            cover += B(CAPTIVE_TIP_X - .95, CAPTIVE_TIP_X, y0, y1, z1 - .1, z1 + .65)
        elif y0 < Y:
            cover += B(CAPTIVE_TIP_X - .95, CAPTIVE_TIP_X, y1 - .1, y1 + .65, z0, z1)
        else:
            cover += B(CAPTIVE_TIP_X - .95, CAPTIVE_TIP_X, y0 - .65, y0 + .1, z0, z1)
    # Two bottom flush M3 countersunk screw holes.
    for sy, sz in COVER_SCREWS:
        cover -= cyl_x(-12.6, sy, sz, p.M3_CLEAR_R, 2.6)
        cover -= cone_x(-12.55, sy, sz, 3.20, p.M3_CLEAR_R, 1.50)
    return cover


def make_spring_pad():
    """Sturdy floating pressure frame whose inner window is larger than cover's -> 100% hidden from outside!"""
    # Modeled at its WiFi 3 Pro compressed datum (X = -8.53 .. -7.13, thickness 1.40 mm).
    pad = rbox_x(-8.53, -7.13, 1.0, 49.0, 14.0, 102.0, 6.0)
    # Inner window (Y=5..45, Z=25..91) is 1 mm wider all around than cover's window (6..44, 26..90),
    # so the pad never shows ragged double edges through the back window!
    pad -= rbox_x(-9.0, -6.5, 5.0, 45.0, 25.0, 91.0, 7.5)
    # Two 0.50 mm deep Ø6.6 mm spring locating pockets on the -X face (at Z=20 & Z=96).
    for sz in SPRING_ZS:
        pad -= cyl_x(-8.60, Y, sz, SPRING_CUP_R, 0.57)
    # Three captive sliding collar ears that click over cover-spring's 3 snap-guide posts.
    for y0, y1, z0, z1 in CAPTIVE_POSTS:
        if z0 > 50:
            pad += B(-8.53, -7.13, y0 - 1.5, y1 + 1.5, 100.0, z1 + 1.35)
        else:
            pad += B(-8.53, -7.13, y0 - 1.5, y1 + 1.5, z0 - .20, 16.0)
        pad -= B(-9.0, -6.5, y0 - .25, y1 + .25, z0 - .25, z1 + .25)
    return pad


def common_volume(a, b):
    return sum(s.volume for s in (a & b).solids())


def mesh_data(s):
    verts, faces = s.tessellate(.09, .16)
    return {
        "vertices": [[round(v.X, 4), round(v.Z, 4), round(Y - v.Y, 4)] for v in verts],
        "indices": [k for f in faces for k in f],
    }


def pack_trial_plate():
    """One X2D plate with all 5 parts (slot, plug-holder, spring-pad, frame, cover-spring)."""
    model = ET.Element('model', unit='millimeter', xmlns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02')
    ET.SubElement(model, 'metadata', name='Application').text = 'BambuStudio-02.09.02.62'
    ET.SubElement(model, 'metadata', name='BambuStudio:3mfVersion').text = '1'
    resources = ET.SubElement(model, 'resources')
    build = ET.SubElement(model, 'build')
    config = ET.Element('config')
    plate = ET.SubElement(config, 'plate')
    ET.SubElement(plate, 'metadata', key='plater_id', value='1')
    layout = [
        ('plug-holder', 35, 56),
        ('slot', 85, 56),
        ('spring-pad', 188, 56),
        ('frame', 105, 136),
        ('cover-spring', 105, 213),
    ]
    for idx, (name, x, y) in enumerate(layout, 1):
        part = trimesh.load_mesh(OUT / f'{name}.stl')
        obj = ET.SubElement(resources, 'object', id=str(idx), type='model', name=name)
        mesh = ET.SubElement(obj, 'mesh')
        vertices = ET.SubElement(mesh, 'vertices')
        for vx, vy, vz in part.vertices:
            ET.SubElement(vertices, 'vertex', x=f'{vx:.5f}', y=f'{vy:.5f}', z=f'{vz:.5f}')
        triangles = ET.SubElement(mesh, 'triangles')
        for i, j, k in part.faces:
            ET.SubElement(triangles, 'triangle', v1=str(i), v2=str(j), v3=str(k))
        cx, cy, _ = part.bounds.mean(axis=0)
        ET.SubElement(build, 'item', objectid=str(idx), transform=f'1 0 0 0 1 0 0 0 1 {x - cx:.3f} {y - cy:.3f} 0')
        instance = ET.SubElement(plate, 'model_instance')
        for key, value in [('object_id', idx), ('instance_id', 0), ('identify_id', idx + 1)]:
            ET.SubElement(instance, 'metadata', key=key, value=str(value))
    baseline = OUT.parent / 'single-slot-mag-latch-v3/fit-test/single-slot-mag-latch-v3-PLA-fit-test.3mf'
    with ZipFile(baseline) as source:
        settings = json.loads(source.read('Metadata/project_settings.config'))
    settings.update(enable_support='1', support_type='normal(auto)', support_on_build_plate_only='1')
    with ZipFile(OUT / 'single-slot-spring-X2D.3mf', 'w', ZIP_DEFLATED) as package:
        package.writestr('[Content_Types].xml', '<Types xmlns="http://schemas.microsoft.com/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>')
        package.writestr('_rels/.rels', '<Relationships xmlns="http://schemas.microsoft.com/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        package.writestr('3D/3dmodel.model', ET.tostring(model, encoding='utf-8', xml_declaration=True))
        package.writestr('Metadata/model_settings.config', ET.tostring(config))
        package.writestr('Metadata/project_settings.config', json.dumps(settings))


def main():
    body, plug = make_body(), make_carrier()
    exo, cover, pad = make_exoskeleton(), make_back_cover(), make_spring_pad()
    installed = Pos(0, 0, FLOOR) * exo
    assert common_volume(body, installed) < .001, "seated frame"
    assert common_volume(body, Pos(0, 0, FLOOR) * cover) < .001, "seated cover"
    assert common_volume(exo, cover) < .001, "exo vs cover"
    # Verify smooth captive travel of spring-pad from Pro (dx=0) to WiFi 3 (2.08) to Thin (4.28)!
    for dx in (0.0, 2.08, 4.28):
        assert common_volume(exo, Pos(dx, 0, 0) * pad) < .001, ("pad travel exo", dx)
        assert common_volume(cover, Pos(dx, 0, 0) * pad) < .001, ("pad travel cover", dx)
    # Verify cover+pad pre-assembled module clears WiFi 3 Pro body (18.28 mm thick)!
    wifi_pro = rbox_x(DEV_FACE_X - 18.28, DEV_FACE_X, -2.07, 56.27, 9.50, 109.62, 10.0)
    assert common_volume(cover, wifi_pro) < .001, "cover captive posts vs WiFi 3 Pro"
    assert common_volume(pad, wifi_pro) < .001, "pad vs WiFi 3 Pro"
    receptacle = B(-3.6, 3.6, Y - 6.2, Y + 6.2, 0.52, 6.92)
    assert common_volume(exo, receptacle) < .001, "receptacle fit"
    assert common_volume(cover, receptacle) < .001, "cover vs receptacle"
    OUT.mkdir(exist_ok=True)
    parts = [
        ('slot', body, body),
        ('plug-holder', plug, plug),
        ('frame', exo, Rot(0, 90, 0) * exo),
        ('cover-spring', cover, Rot(0, -90, 0) * cover),
        ('spring-pad', pad, Rot(0, -90, 0) * pad),
    ]
    for name, raw, oriented in parts:
        assert raw.is_valid and len(raw.solids()) == 1, (name, len(raw.solids()))
        placed = Pos(0, -Y, -oriented.bounding_box().min.Z) * oriented
        target = OUT / f'{name}.stl'
        export_stl(placed, target, tolerance=.06, angular_tolerance=.12)
        mesh = trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split()) == 1, name
    pack_trial_plate()
    data = {
        'body': mesh_data(body),
        'holder': mesh_data(plug),
        'frame': mesh_data(exo),
        'cover': mesh_data(cover),
        'pad': mesh_data(pad),
    }
    (WEB / 'v6-exo-spring-data.js').write_text('window.V6_SPRING=' + json.dumps(data, separators=(',', ':')) + ';\n')
    print('Validated pre-assembled captive dual-spring module + high-airflow vents (Pro / WiFi 3 / Thin).')


if __name__ == '__main__':
    main()
