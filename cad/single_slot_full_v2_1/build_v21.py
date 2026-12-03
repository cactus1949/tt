"""Flush side key for the single-slot dock. Geometry in mm; pressing is -Y."""
from itertools import combinations
from pathlib import Path
import sys

from build123d import Compound, Plane, Polygon, Pos, export_step, extrude, fillet, import_step

OUT = Path(__file__).resolve().parent
V2 = OUT.parent / "single_slot_full_v2"
sys.path.insert(0, str(V2))
import build_v2 as v2

B, X, Z = v2.B, v2.X, v2.Z
SKIN = v2.base.exo.EXO_Y_MAX
CAP_Y = SKIN - .18
TIP_Y = CAP_Y + 1.16
TRAVEL = v2.KEY_STROKE
SHOULDER_Y = v2.NOSE_SEAT + 2.86
MAX_NOSE = SHOULDER_Y - v2.NOSE_SEAT
SHOE_R = 6.0
CAP_W, CAP_H, CAP_R = 7.20, 20.00, 3.55
REVEAL = .28
EXTERIOR = ('Frame','Cover','TPU','UKey_door','UKey_sled','Device','Power_button',
            'Bridge','Bridge_pin','Key_return_lower','Key_return_upper','USB_socket_envelope')
FINISH = {**v2.COLORS, 'Frame':'#434b51','Cover':'#434b51','Bridge':'#545f65',
          'TPU':'#343a3d','Device':'#252b2e','UKey_door':'#434b51',
          'UKey_sled':'#343a3d','Power_button':'#41494c'}


def plane_boundary(shape, y, box_width, box_height):
    edges = []
    for edge in shape.edges():
        b = edge.bounding_box()
        if (abs(b.min.Y-y)<1e-5 and abs(b.max.Y-y)<1e-5
                and b.min.X >= X-box_width/2-1e-5 and b.max.X <= X+box_width/2+1e-5
                and b.min.Z >= Z-box_height/2-1e-5 and b.max.Z <= Z+box_height/2+1e-5):
            edges.append(edge)
    assert len(edges) == 8, len(edges)
    return edges


def make_frame(old):
    # Restore the flush parent skin and hide both key spring pockets behind
    # the new cap. The pockets and pocket floor start on the original datums.
    frame = old & B(-20,20,-50,SKIN,-1,150)
    # Fill the full bell mouth of the Rev 7 opening, including its old end
    # chamfers. A patch only as wide as the button leaves two crescent cuts.
    frame += B(X-6.55,X+6.55,v2.CAP_SEAT,SKIN,Z-12.55,Z+12.55)
    frame -= v2.prism(v2.CAP_SEAT,SKIN+.3,CAP_W+2*REVEAL,CAP_H+2*REVEAL,CAP_R+REVEAL)
    frame -= v2.stem(35.85,v2.CAP_SEAT+.01,.22)
    for sign in (-1,1):
        frame -= v2.cy(X,v2.BUTTON_SPR_SEAT,Z+sign*v2.BUTTON_SPR_Z,1.70,4.6)
    # Keep .28 mm clearance at the visible straight wall. Below the lip,
    # provide .38 mm for sliding and a little debris relief.
    frame -= v2.prism(v2.CAP_SEAT,SKIN-.70,CAP_W+.76,CAP_H+.76,CAP_R+.38)
    return fillet(plane_boundary(frame,SKIN,CAP_W+2*REVEAL,CAP_H+2*REVEAL),.14)


def make_key(button_z):
    old = v2.bridge(button_z)
    # Remove the old flange retained by the clipping plane; the two spring
    # pilots and central keyed stem form the intact lower part of the bridge.
    inner = old & B(X-5,X+5,33,v2.CAP_BACK,Z-11,Z+11)
    cap = v2.prism(v2.CAP_BACK,CAP_Y,CAP_W,CAP_H,CAP_R)
    cap = fillet(plane_boundary(cap,CAP_Y,CAP_W,CAP_H),.16)
    # A shallow physical power mark above the dock contact patch.
    mark_z = Z+5.45
    floor = CAP_Y-.16
    ring = v2.cy(X,floor,mark_z,1.45,.38)-v2.cy(X,floor-.02,mark_z,1.00,.42)
    gap = Plane.XZ.offset(-(floor-.02))*Polygon((X,mark_z),(X-1.4,mark_z+2.1),
                                                (X+1.4,mark_z+2.1),align=None)
    ring -= extrude(gap,amount=.42,dir=(0,1,0))
    for sign in (-1,1):
        ring += v2.cy(X+sign*.6795,floor,mark_z+1.0193,.225,.38)
    line = v2.prism(floor,CAP_Y+.20,.45,1.72,.22,z=mark_z+.86)
    return (inner+cap)-ring-line


def make_nose(old):
    tail = old & B(X-6,X+6,SHOULDER_Y,72,Z-8,Z+8)
    tip_outline = v2.prism(TIP_Y-.08,SHOULDER_Y+.12,3.65,9.20,1.80)
    roller_profile = v2.cx(X-2.0,TIP_Y+SHOE_R,Z,SHOE_R,4.0)
    return tail + (tip_outline & roller_profile)


def make_dock(old):
    # Bring the tall raised-key chase back to the original dock contour.
    # Preserve the v2 screw passages, spring seats, rear rail and harness.
    region = B(X-8.7,X+8.7,42.0,50.55,Z-16,126)
    source = import_step(v2.V1/'step/02_dock_body.step')
    dock = (old-region) + (source & region)
    dock += B(X-4.1,X+4.1,v2.base.SLOT_BACK_Y,v2.NOSE_SEAT,Z-6.2,Z+6.2)
    dock -= v2.prism(v2.base.SLOT_BACK_Y-.25,v2.NOSE_SEAT+.005,4.25,9.80,2.10)
    dock -= v2.prism(v2.NOSE_SEAT,65.05,6.70,11.10,2.45)
    return dock


def pose(cam, angle, offset=0):
    drive = v2.cam_advance(cam,angle)
    takeup = TIP_Y-CAP_Y-offset
    nose = min(drive, MAX_NOSE, takeup+TRAVEL)
    key = max(0,nose-takeup)
    return v2.Pose(drive,nose,key,max(0,key-v2.KEY_GAP))


def scene(name):
    return {c.label:c for c in import_step(V2/f'assembly_v2_pro_{name}.step').children}


def at_angle(rest, angle):
    # Reuse the rear drive/optics and solve all five elastic elements from
    # the new contacts; each exported object uses a common assembly origin.
    p = pose(rest['Cam'],angle)
    out = rest.copy()
    for k, stroke in [('Sleeve',p.sleeve),('Cross_pin',p.sleeve),('Nose',p.nose),
                      ('Bridge',p.key),('Power_button',p.button)]:
        out[k] = v2.moved(rest[k],stroke)
    for k in ('Cam','Horn'):
        out[k] = rest[k].rotate(v2.AXIS,-angle)
    out['Buffer_spring'] = v2.helix_spring(X,Z,v2.base.NOSE_STEM_Y1-p.nose,
                                          v2.base.SLEEVE_SPRING_WALL_Y-p.sleeve,6,.5,6)
    for sign, suffix in [(-1,'lower'),(1,'upper')]:
        out['Return_'+suffix] = v2.helix_spring(X,Z+sign*v2.base.RET_Z_OFF,v2.SPRING_SEAT,
                                                v2.base.RET_FLANGE_Y0-p.sleeve,8,.4,6)
        out['Key_return_'+suffix] = v2.helix_spring(X,Z+sign*v2.BUTTON_SPR_Z,v2.BUTTON_SPR_SEAT,
                                                    v2.CAP_BACK-p.key,3,.25,5)
    return out


def export(view, title, path):
    groups = [v2.base.painted(s,n,FINISH.get(n,'#a0a9ac')) for n,s in view.items()]
    assembly = Compound(children=groups)
    assembly.label = title
    assert export_step(assembly, path), path


def check_pose(shapes, loaded):
    for (n,a),(m,b) in combinations(shapes.items(),2):
        aa,bb=a.bounding_box(),b.bounding_box()
        if all(hi>lo2+.0001 and hi2>lo+.0001 for lo,hi,lo2,hi2 in zip(aa.min,aa.max,bb.min,bb.max)):
            v2.clear(a,b,n+'/'+m)
    contacts = [('Nose','Bridge'),('Bridge','Frame'),('Bridge','Power_button'),('Cam','Sleeve')] if loaded else [
        ('Nose','Cross_pin'),('Bridge','Bridge_pin'),('Rail','Sleeve')]
    for a,b in contacts:
        v2.touching(shapes[a],shapes[b],a+'/'+b)


def make_all():
    parts = scene('rest')
    parts['Frame'] = make_frame(parts['Frame'])
    parts['Bridge'] = make_key(v2.base.BTN_Z_PRO)
    parts['Nose'] = make_nose(parts['Nose'])
    parts['Dock'] = make_dock(parts['Dock'])
    return parts


def verify_limits(rest):
    v2.touching(v2.moved(rest['Nose'],MAX_NOSE),rest['Dock'],'forward stop')
    for a,b in [(v2.moved(rest['Nose'],MAX_NOSE+.10),rest['Dock']),
                (v2.moved(rest['Bridge'],TRAVEL+.10),rest['Frame'])]:
        assert v2.volume(a,b)>.01
    for angle in range(181):
        for dy in (-.65,0,.65):
            p=pose(rest['Cam'],angle,dy)
            assert p.sleeve-p.nose<4.15 and p.nose<=MAX_NOSE+.0001
            assert p.key<=TRAVEL+.0001 and p.button<=TRAVEL-v2.KEY_GAP+.0001
            if angle==v2.PRESSED_ANGLE:
                assert abs(p.key-TRAVEL)<.0001
    for angle in [0,30,60,75,90,105,120,135,150,165,180]:
        p=pose(rest['Cam'],angle)
        nose=v2.moved(rest['Nose'],p.nose)
        v2.clear(nose,v2.moved(rest['Sleeve'],p.sleeve),'nose/sleeve')
        v2.clear(nose,rest['Dock'],'nose/guide')
    # Locked cam at maximum lobe. Even with the full seating play the shoe
    # can retreat beyond the entire enclosure, with remaining pin-slot travel.
    nose_stroke=TIP_Y-(SKIN+.65+.10)
    drive=v2.cam_advance(rest['Cam'],150)
    escaped=v2.moved(rest['Nose'],nose_stroke)
    assert rest['Frame'].bounding_box().max.Y<SKIN+.0001
    for k in ('Bridge','Cover','UKey_door','UKey_sled'):
        assert rest[k].bounding_box().max.Y<SKIN+.0001
    for k in ('Cross_pin','Sleeve'):
        v2.clear(escaped,v2.moved(rest[k],drive),'escape/'+k)
    v2.clear(escaped,rest['Dock'],'escape/guide')
    assert 4.15-(drive-nose_stroke)>.70
    print(f'Retraction reserve at max cam and +0.65 mm: {4.15-(drive-nose_stroke):.3f} mm',flush=True)


def main():
    rest=make_all()
    alt=make_key(v2.base.BTN_Z_W3)
    for key in ('Frame','Bridge','Dock','Nose'):
        assert rest[key].is_valid and len(rest[key].solids())==1,key
    assert alt.is_valid and len(alt.solids())==1
    # The second SKU differs only on its device-facing striker.
    v2.touching(v2.moved(alt,TRAVEL),rest['Frame'],'alternate key/stop')
    v2.clear(v2.moved(alt,TRAVEL),rest['TPU'],'alternate key/liner')
    retracted = at_angle(rest,0)
    pressed = at_angle(rest,v2.PRESSED_ANGLE)
    export({k:retracted[k] for k in EXTERIOR},'WiFi_3_Pro_Exoskeleton_V21',OUT/'exoskeleton_v21_pro.step')
    for label,view in [('rest',retracted),('pressed',pressed)]:
        check_pose(view,label=='pressed')
        export(view,'Single_Slot_V21_Pro_'+label,OUT/f'assembly_v21_pro_{label}.step')
        print(label,pose(rest['Cam'],0 if label=='rest' else v2.PRESSED_ANGLE),flush=True)
    verify_limits(rest)
    directory=OUT/'step'
    directory.mkdir(exist_ok=True)
    for label,part in {**{k:rest[k] for k in ('Frame','Bridge','Dock','Nose')},'Bridge_WiFi3':alt}.items():
        assert export_step(v2.base.painted(part,label,FINISH.get(label,'#545f65')),directory/f'{label}.step')
    print('Finished v2.1',flush=True)


if __name__=='__main__':
    main()
