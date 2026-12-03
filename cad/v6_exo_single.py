"""Single-slot fit article. X relative to slot centre, V6 assembly Y/Z in mm."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED

import trimesh
from build123d import Plane, Pos, Rot, RectangleRounded, loft, export_stl

from v40_model import B, cyl_x, cyl_z, cone_x, cone_z, rbox_z, rbox_x
import v6_params as p

OUT = Path(__file__).with_name("v6-exo-single")
WEB = OUT.parent.parent / "viewer"
Y = 25.0
RAISE = 12.0  # clear the two original 4010 fans below the cable exit
FLOOR = p.V6_SLOT_FLOOR_Z + RAISE
SW = p.SW_X_OFF
SW_TOP = p.SW_Z_TOP + p.V6_Z_SHIFT + RAISE
SW_BOTTOM = SW_TOP - p.SW_BODY[2]
HOLE_Z = SW_BOTTOM + p.SW_HOLE_Z_FROM_BOT
GUIDES = [(-4.5, Y - 17), (-6.3, Y + 17)]
GUIDE_R = 1.8
GUIDE_CYL_H = 5.2
GUIDE_CONE_H = 2.0
CARRIER_SCREWS = [(-5.15, Y + 5.6), (5.15, Y + 5.6)]
COVER_SCREWS = [(14.5, 4.8), (35.5, 4.8)]
HOOK_YS = [(9.0, 18.0), (32.0, 41.0)]


def section(z, width, depth, radius):
    return Pos(0, Y, z) * RectangleRounded(width, depth, radius)


def make_body():
    body = rbox_z(-16, 16, Y-38.4, Y+38.4, -12.5, 92+RAISE, 7.4)
    cavity = loft([section(*dims) for dims in [
        (12,22.8,66.8,3.4), (31,22.8,66.8,3.4), (36,23.6,67.6,3.8),
        (84,23.6,67.6,3.8), (92,29.6,73.6,6.8), (93,29.6,73.6,6.8)
    ]], ruled=True)
    body -= Pos(0,0,RAISE)*cavity
    body -= cyl_z(3.32,-20.5,97.7,8.4,3.4)  # clearance for the existing HL12C nut
    body -= B(-17,17,-6.6,34.6,-13,-1.9)
    # Remove the thick central spans of the two side walls. Keep the guide
    # corners, a continuous upper rim, and solid lands at the bottom.
    body -= rbox_x(-17,17,Y-17,Y+17,24+RAISE,78+RAISE,7)
    # Clear the switch, bottom wiring terminals and handle sweep.
    body -= B(SW-5.6,SW+5.6,p.SW_Y-11,p.SW_Y+11,-13,FLOOR+1)
    # V6's transverse routes reach both pitch boundaries.
    body -= B(-17,17,-10.5,-5,2.6,11.2)
    body -= B(-17,17,38,54,-12.6,-2)
    # A recessed, open-bottom branch from the bottom of the plug to the front duct.
    body -= B(-4.5,4.5,-10.4,Y+6,-12.6,8)
    # Side-loaded plug carrier, with tight vertical capture and zero front wobble.
    body -= Pos(0,0,RAISE)*B(-7.28,17,Y-5.75,Y+7.38,-6.78,12.15)
    body -= Pos(0,0,RAISE)*B(-7.28,17,Y-7.65,Y+9.28,4.86,7.14)
    body -= B(-7.28,17,Y-4.2,Y+4.2,-12.6,-6.6+RAISE)
    # Bottom M2 locking screw clearance holes to anchor the plug carrier in X and Z.
    for sx, sy in CARRIER_SCREWS:
        body -= cyl_z(sx, sy, -3.0, p.M2_CLEAR_R, 10.0)
    # Tool access, including the screw head and nut, from either side.
    for dy in (-p.SW_HOLE_PITCH/2,p.SW_HOLE_PITCH/2):
        body -= cyl_x(-17,p.SW_Y+dy,HOLE_Z,2.8,34)
    for side in (-1,1):
        x0 = SW+3.35 if side>0 else SW-4.95
        ear = B(x0,x0+1.6,p.SW_Y-10.6,p.SW_Y+10.6,RAISE-1.6,SW_TOP-2.2)
        for dy in (-p.SW_HOLE_PITCH/2,p.SW_HOLE_PITCH/2):
            ear -= cyl_x(x0-.2,p.SW_Y+dy,HOLE_Z,p.M2_CLEAR_R,2)
        # Connect at the ends only so the lateral screw/nut pockets stay open.
        for dy in (-10.3,10.3):
            ear += B(x0,x0+1.6,p.SW_Y+dy-1,p.SW_Y+dy+1,RAISE-1.6,RAISE+8.8)
        body += ear
    for x,y in GUIDES:
        body += cyl_z(x,y,FLOOR-.2,GUIDE_R,GUIDE_CYL_H+.2) + cone_z(x,y,FLOOR+GUIDE_CYL_H,GUIDE_R,.65,GUIDE_CONE_H)
    # Keep the main air inlet open alongside the plug carrier.
    for x0,x1 in [(-11.2,-7.8),(7.8,11.2)]:
        body -= B(x0,x1,20.5,34.5,-13,FLOOR+1)
    body -= B(.1,8,54.8,65,FLOOR+23.2,FLOOR+45.9)
    return body


def make_carrier():
    # Cable overmould 6.2 x 10.5 x 16 from the project's USB-C cable reference.
    # Load cable through front opening, slide to X stop, and lock with 2x M2 screws from below.
    carrier = B(-7,7,Y-5.5,Y+7.1,-6.5,11.95)
    carrier += B(-7,7,Y-7.4,Y+9.0,5,7)
    carrier -= B(-3.35,3.35,Y-10,Y+5.5,-4.90,11.35)
    carrier -= B(-1.65,1.65,Y-10,Y+4.5,11.34,12.1)
    carrier -= B(-2.55,2.55,Y-10,Y+2.55,-6.6,-4.89)
    for sx, sy in CARRIER_SCREWS:
        carrier -= cyl_z(sx, sy, -6.6, p.M2_TAP_R, 8.5)
    return Pos(0,0,RAISE)*carrier


def exo_outer():
    return rbox_z(-11, 11, Y - 33, Y + 33, 0, 116, 3.8) & rbox_x(-12, 12, -8, 58, 0, 116, 8)


def make_exoskeleton():
    # Clean full-perimeter clamshell split at X=-8.80: zero visible screws on the exposed top handle.
    f = exo_outer() & B(-8.80, 12, -10, 60, -1, 117)
    f -= B(-12, 9.9, -2.55, 56.8, 9.38, 110.05)
    f -= rbox_x(9, 12, .5, 53.6, 15.5, 105, 9)
    # Two deep top hook pockets behind a solid 2.0 mm retaining lip (X=-8.8..-6.8, Z=112.1..116.0).
    for y0, y1 in HOOK_YS:
        f -= B(-9.0, -4.2, y0 - .25, y1 + .25, 109.7, 112.1)
        f -= B(-6.8, -4.2, y0 - .25, y1 + .25, 112.0, 114.8)
    # Two bottom M3x5x4.5 heat-set insert pockets + screw-tip relief (hidden inside dock when seated).
    for sy, sz in COVER_SCREWS:
        f -= cyl_x(-9.0, sy, sz, p.M3_INSERT_R, 5.7)
        f -= cyl_x(-3.5, sy, sz, p.M3_CLEAR_R, 3.8)
    # Right-angle USB cable and its bottom receptacle are installed from the open back (-X).
    f -= B(-12, 8.4, -6.7, 2, 53.3, 66)
    f -= B(-12, 8.4, -6.7, -2.5, 7.2, 54)
    # Keep bottom wire channel on +X side so it stays clear of the front guide pin on -X.
    f -= B(0.5, 8.4, -6.7, 19.8, 7.15, 8.75)
    # Side-loading receptacle pocket under a solid 2.23 mm roof (Z=7.15..9.38) to take full plug force.
    f -= B(-12, 3.85, Y - 6.45, Y + 6.45, 0.50, 7.15)
    f -= B(0.5, 3.85, Y - 7.5, Y - 5.2, 6.90, 8.75)
    # Align the power-key opening with both device variants, with a 45° pill-shaped finger chamfer.
    btn_cut = loft([
        Plane.XZ.offset(-y) * Pos(3.85, 34.55) * RectangleRounded(w, h, r)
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


def back_cover(t):
    # Full-width matching back shell (X=-11.0..-8.88) hides all side wiring and forms one clean seam.
    cover = exo_outer() & B(-12, -8.88, -10, 60, -1, 117)
    # Centered unobstructed cooling window.
    cover -= rbox_x(-12, -8, 3.5, 46.5, 16, 102, 7)
    # Two sturdy top hook tongues lock 2.3 mm behind the frame's 2.0 mm top lip.
    for y0, y1 in HOOK_YS:
        cover += B(-8.95, -4.50, y0, y1, 110.0, 111.8)
        cover += B(-6.55, -4.50, y0, y1, 111.7, 114.4)
    # Integral pusher block clamps the bottom Type-C receptacle against +3.85 when screwed shut.
    cover += B(-8.95, -3.70, Y - 4.5, Y + 4.5, 3.20, 6.50)
    # Thickness shim pads sit strictly on the solid top/bottom inner lands so the window stays clean.
    rib_x1 = 9.65 - t - .24
    if rib_x1 > -8.88:
        for z0, z1 in ((12.2, 15.6), (103.5, 108.5)):
            cover += B(-8.95, rib_x1, 6.0, 44.0, z0, z1)
    for sy, sz in COVER_SCREWS:
        cover -= cyl_x(-11.1, sy, sz, p.M3_CLEAR_R, 2.5)
        cover -= cone_x(-11.05, sy, sz, 3.20, p.M3_CLEAR_R, 1.50)
    return cover


def common_volume(a,b):
    return sum(s.volume for s in (a & b).solids())


def mesh_data(s):
    verts,faces=s.tessellate(.09,.16)
    return {"vertices":[[round(v.X,4),round(v.Z,4),round(Y-v.Y,4)] for v in verts],
            "indices":[k for f in faces for k in f]}


def pack_trial_plate():
    """Keep the four independently selectable parts on one X2D plate."""
    model=ET.Element('model',unit='millimeter',xmlns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02')
    ET.SubElement(model,'metadata',name='Application').text='BambuStudio-02.09.02.62'
    ET.SubElement(model,'metadata',name='BambuStudio:3mfVersion').text='1'
    resources=ET.SubElement(model,'resources')
    build=ET.SubElement(model,'build')
    config=ET.Element('config')
    plate=ET.SubElement(config,'plate')
    ET.SubElement(plate,'metadata',key='plater_id',value='1')
    layout=[('slot',100,56),('plug-holder',192,58),('frame',105,136),('cover-pro',104,213)]
    for idx,(name,x,y) in enumerate(layout,1):
        part=trimesh.load_mesh(OUT/f'{name}.stl')
        obj=ET.SubElement(resources,'object',id=str(idx),type='model',name=name)
        mesh=ET.SubElement(obj,'mesh')
        vertices=ET.SubElement(mesh,'vertices')
        for vx,vy,vz in part.vertices:
            ET.SubElement(vertices,'vertex',x=f'{vx:.5f}',y=f'{vy:.5f}',z=f'{vz:.5f}')
        triangles=ET.SubElement(mesh,'triangles')
        for i,j,k in part.faces:
            ET.SubElement(triangles,'triangle',v1=str(i),v2=str(j),v3=str(k))
        cx,cy,_=part.bounds.mean(axis=0)
        ET.SubElement(build,'item',objectid=str(idx),transform=f'1 0 0 0 1 0 0 0 1 {x-cx:.3f} {y-cy:.3f} 0')
        instance=ET.SubElement(plate,'model_instance')
        for key,value in [('object_id',idx),('instance_id',0),('identify_id',idx+1)]:
            ET.SubElement(instance,'metadata',key=key,value=str(value))
    baseline=OUT.parent/'single-slot-mag-latch-v3/fit-test/single-slot-mag-latch-v3-PLA-fit-test.3mf'
    with ZipFile(baseline) as source:
        settings=json.loads(source.read('Metadata/project_settings.config'))
    settings.update(enable_support='1',support_type='normal(auto)',support_on_build_plate_only='1')
    with ZipFile(OUT/'single-slot-pro-X2D.3mf','w',ZIP_DEFLATED) as package:
        package.writestr('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>')
        package.writestr('_rels/.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        package.writestr('3D/3dmodel.model',ET.tostring(model,encoding='utf-8',xml_declaration=True))
        package.writestr('Metadata/model_settings.config',ET.tostring(config))
        package.writestr('Metadata/project_settings.config',json.dumps(settings))


def main():
    body, plug = make_body(), make_carrier()
    exo=make_exoskeleton()
    installed=Pos(0,0,FLOOR)*exo
    assert common_volume(body,installed)<.001, "seated frame"
    # The free end of the reversed 16 mm lever sits under a flat bearing face.
    witness=B(SW-1.8,SW+1.8,p.SW_Y-8.5,p.SW_Y-7.5,FLOOR,FLOOR+.15)
    assert abs(common_volume(installed,witness)-witness.volume)<.001
    assert abs(exo.bounding_box().min.Z)<.001 and abs(exo.bounding_box().max.Z-116)<.001
    switch = B(SW-3.2,SW+3.2,p.SW_Y-10,p.SW_Y+10,SW_BOTTOM,SW_TOP)
    checks = [("4010 fan envelope", B(-16,16,-6,34,-12.5,-2.5)), ("switch body",switch), ("carrier",plug),
              ("transverse charging lane",B(-16,16,-10.5,-5,2.6,11.2)),
              ("signal lane",B(-16,16,38,54,-12,-2))]
    for label, solid in checks:
        overlap=common_volume(body,solid)
        assert overlap<.001,(label,overlap)
    for dx in (1,5,12,22,26):
        assert common_volume(body,Pos(dx,0,0)*plug)<.001
    for dy in (-p.SW_HOLE_PITCH/2,p.SW_HOLE_PITCH/2):
        assert common_volume(body,cyl_x(-17,p.SW_Y+dy,HOLE_Z,1,34))<.001
    for sx, sy in CARRIER_SCREWS:
        assert common_volume(body, cyl_z(sx, sy, -2.0, 1.0, 7.5)) < .001, ("carrier screw", sx, sy)
    # Bottom receptacle (7.2 x 12.4 x 6.4) fits cleanly and sits under a solid roof.
    receptacle = B(-3.6, 3.6, Y - 6.2, Y + 6.2, 0.52, 6.92)
    assert common_volume(exo, receptacle) < .001, "receptacle fit"
    roof_witness = B(-3.5, 3.5, Y - 4.0, Y + 5.5, 7.25, 9.25)
    assert abs(common_volume(exo, roof_witness) - roof_witness.volume) < .001, "receptacle roof"
    # Front guide pin stays completely clear of the +X bottom wire channel.
    wire_lane = Pos(0, 0, FLOOR) * B(0.5, 8.4, -6.7, 26, 7.15, 8.75)
    assert common_volume(body, wire_lane) < .001, "guide pin vs wire lane"
    for shift in (-12,-5,0):
        assert common_volume(body,Pos(0,0,shift)*switch)<.001
    covers={name:back_cover(t) for name,t in [('pro',18.28),('wifi3',16.2),('thin',14.0)]}
    for name,c in covers.items():
        assert common_volume(exo,c)<.001,(name,"cover")
        assert common_volume(c,receptacle)<.001,(name,"cover vs receptacle")
        assert common_volume(body,Pos(0,0,FLOOR)*c)<.001,(name,"installed")
        for dx in (-2,-10,-25):
            assert common_volume(exo,Pos(dx,0,-2.5)*c)<.001,(name,"back-loading cover",dx)
        for sy, sz in COVER_SCREWS:
            assert common_volume(c, cyl_x(-11.1, sy, sz, 1.5, 2.5)) < .001, (name, "cover screw", sy, sz)
    OUT.mkdir(exist_ok=True)
    for name,s in [('slot',body),('plug-holder',plug),('frame',exo)]+[('cover-'+n,c) for n,c in covers.items()]:
        assert s.is_valid and len(s.solids())==1,(name,len(s.solids()))
        part=Rot(0,-90,0)*s if name.startswith('cover-') else (Rot(0,90,0)*s if name=='frame' else s)
        placed=Pos(0,-Y,-part.bounding_box().min.Z)*part
        target=OUT/f'{name}.stl'
        export_stl(placed,target,tolerance=.06,angular_tolerance=.12)
        mesh=trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split())==1,name
    pack_trial_plate()
    data={'body':mesh_data(body),'holder':mesh_data(plug),'frame':mesh_data(exo),'covers':{n:mesh_data(c) for n,c in covers.items()}}
    (WEB/'v6-exo-fixture-data.js').write_text('window.V6_FIXTURE='+json.dumps(data,separators=(',',':'))+';\n')
    print('Validated printable solids, cover travel, seated assembly, switch access, fan envelope and cross-slot lanes.')


if __name__=='__main__':
    main()
