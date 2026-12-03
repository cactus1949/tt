"""Single-slot dock v2. Lengths in mm, press direction -Y, extraction +Z."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
import math
from pathlib import Path
import sys

from build123d import (Axis, Circle, Compound, Helix, Plane, Polygon, Pos, RectangleRounded,
                      RegularPolygon, Rot, export_step, extrude, import_step, loft, sweep)

OUT = Path(__file__).resolve().parent
V1 = OUT.parent / "single_slot_full_v1"
sys.path.insert(0, str(V1))
import build_single_slot_full as base

B, cx, cy, cz = base.B, base.cyl_x, base.cyl_y, base.cyl_z
X, Z = base.BTN_X, base.BTN_Z
FACE = base.WIFI_SIDE_Y
CAP_Y, TIP_Y = 46.00, 47.00
KEY_GAP, KEY_STROKE = 0.65, 0.95
CAP_SEAT = 40.80
CAP_BACK = CAP_SEAT + KEY_STROKE
BUTTON_PIN_Y = 38.80
BUTTON_SPR_Z = 7.65
BUTTON_SPR_SEAT = 37.45
NOSE_SHOULDER, NOSE_SEAT = 50.50, 47.80
MAX_NOSE = NOSE_SHOULDER - NOSE_SEAT
SPRING_SEAT = 60.50
PRESSED_ANGLE = 120
OPT_X, OPT_Y, PCB_TOP = 11.15, 68.10, 65.55
BOARD_HOLES = ((14.30, 63.25), (14.50, 72.15))
AXIS = Axis((X, base.CAM_SHAFT_Y, Z), (0, 0, 1))
SCREW_Y = [base.SW_Y + s * base.v40p.SW_HOLE_PITCH / 2 for s in (-1, 1)]
RAIL_Z0, RAIL_Z1 = base.SERVO_RAIL_BOT_Z, base.SERVO_RAIL_TOP_Z


def section(y, width, height, radius, x=X, z=Z):
    return Plane.XZ.offset(-y) * Pos(x, z) * RectangleRounded(width, height, radius)


def prism(y0, y1, w, h, r, x=X, z=Z):
    return extrude(section(y0, w, h, r, x, z), amount=y1-y0, dir=(0, 1, 0))


def axial_slot(y0, y1, radius):
    return (B(X-6, X+6, y0, y1, Z-radius, Z+radius)
            + cx(X-6, y0, Z, radius, 12) + cx(X-6, y1, Z, radius, 12))


def stem(y0, y1, clearance=0):
    # The off-centre rib keys the bridge against a 180-degree reversal.
    return (prism(y0, y1, 5.5+2*clearance, 10.5+2*clearance, 1.1+clearance)
            + prism(y0, y1, 1.2+2*clearance, 1.9+2*clearance,
                    .3+clearance, x=X+2.7, z=Z+3.0))


def bridge(button_z, projection=0.0):
    key = stem(35.95, CAP_BACK+.1)
    key += prism(CAP_BACK, 43.21, 8.0, 19.6, 1.9)
    key += loft([section(43.19, 8.0, 19.6, 1.9),
                 section(CAP_Y, 5.2, 5.6, 1.5)], ruled=True)
    tip = FACE + projection + KEY_GAP
    key += loft([section(tip, 2.15, 3.25, .82, z=button_z),
                 section(tip+.20, 2.55, 3.70, .97, z=button_z)], ruled=True)
    key += prism(tip+.19, 36.05, 2.55, 3.70, .97, z=button_z)
    for sign in (-1, 1):
        key += cy(X, CAP_BACK-.65, Z+sign*BUTTON_SPR_Z, .99, .80)
    return key - axial_slot(BUTTON_PIN_Y+.1, BUTTON_PIN_Y+KEY_STROKE+.23, 1.10)


def guard(sign):
    x = X + sign*5.15
    return loft([section(43.10,1.65,26.4,.66,x=x),
                 section(46.30,1.35,13.2,.55,x=x)],ruled=True)


def make_frame(old):
    frame = old + B(X-5.45, X+5.45, 36.20, 43.20, Z-11.1, Z+11.1)
    frame -= stem(35.9, 43.5, .22)
    frame -= prism(CAP_SEAT, 43.6, 8.50, 20.10, 2.15)
    for sign in (-1, 1):
        frame -= cy(X, BUTTON_SPR_SEAT, Z+sign*BUTTON_SPR_Z, 1.70, 6.5)
    for sign in (-1,1):
        frame += guard(sign)
    # Insert from the cover seam. Blind far end and closed cover retain the dowel.
    frame -= cx(base.exo.PARTING_X-.2, BUTTON_PIN_Y, Z, 1.08,
                9.10-(base.exo.PARTING_X-.2))
    return frame


def make_nose(old):
    # Rear stem, spring pilot and cross-pin interface carry over from v1.
    nose = old & B(X-5, X+5, 50.60, 70, Z-6, Z+6)
    nose += prism(NOSE_SHOULDER, 50.65, 6.2, 10.6, 2.2)
    nose += prism(TIP_Y+.32, 50.62, 3.65, 4.85, 1.20)
    nose += loft([section(TIP_Y, 3.05, 4.25, .95),
                  section(TIP_Y+.33, 3.65, 4.85, 1.2)], ruled=True)
    nose += cy(X, 55.7, Z, base.NOSE_STEM_R, 8.1)
    # At full extension the 3 mm pin touches the end of this slot exactly.
    return nose - axial_slot(base.PIN_Y_REST-4.00, base.PIN_Y_REST-.15, 1.65)


def hex_x(x0, length, y, z, af):
    sketch = Plane.YZ.offset(x0) * Pos(y, z) * RegularPolygon(af/math.sqrt(3), 6)
    return extrude(sketch, amount=length, dir=(1, 0, 0))


def make_dock(old):
    body = old
    # Restore the original guide material first, then finish all bores and stops.
    body += base.rbox_z(X-8.3, X+8.3, 46.5, 50.45, Z-15, base.DOCK_Z_TOP, 1.2)
    body += B(X-4.1, X+4.1, 46.55, NOSE_SEAT, Z-6.1, Z+6.1)
    body -= prism(43.0, 46.95, 12.4, 175, 1.15, z=Z+76)
    # The keyed side tracks give the fixed protective ribs their own deeper
    # clearance while preserving the load-bearing land around the nose stop.
    for sign in (-1,1):
        x = X + sign*5.15
        body -= B(x-1.8,x+1.8,42.8,47.35,Z-15,base.DOCK_Z_TOP+.25)
    # Bell mouth guides the raised button into the longitudinal recess.
    mouth = loft([Plane.XY.offset(base.DOCK_Z_TOP-5) * Pos(X, 44) * RectangleRounded(12.4, 5.9, .7),
                  Plane.XY.offset(base.DOCK_Z_TOP+.2) * Pos(X, 44) * RectangleRounded(16.4, 8.4, .7)], ruled=True)
    body -= mouth
    body -= prism(46.7, NOSE_SEAT+.01, 4.15, 5.35, 1.45)
    # Through-relief lets the keyed nose enter from the rear of the round
    # sleeve bore during assembly, without relying on its corner clearance.
    body -= prism(NOSE_SEAT, 65.05, 6.70, 11.10, 2.45)
    for sign in (-1, 1):
        z = Z+sign*base.RET_Z_OFF
        body += cy(X, 58.37, z, 4.40, SPRING_SEAT-58.37)
        body += cy(X, SPRING_SEAT-.1, z, 3.12, 1.45)
    for px in base.RAIL_PILLAR_XS:
        register = cz(px, base.RAIL_PILLAR_Y, RAIL_Z0-.05, 3.13, .65)
        bore = cz(px, base.RAIL_PILLAR_Y, RAIL_Z0-.1, 2.43, 1.3)
        body += register - bore
    for y in SCREW_Y:
        # Fill a short length of the access tunnel for a captive hex nut.
        body += cx(2.72, y, base.SW_HOLE_Z, 2.85, 1.87)
        body -= hex_x(2.75, 2.0, y, base.SW_HOLE_Z, 4.20)
        body -= cx(base.OX0-.3, y, base.SW_HOLE_Z, 1.15, base.OX1-base.OX0+.6)
    return body


def make_rail():
    rail = base.rbox_z(-19.65, base.OX1, 74.2, 102.0, RAIL_Z0, RAIL_Z1, 1.45)
    # Shallow body relief over a full-thickness bearing deck for the screw heads.
    xc, sy = base.SERVO_X_C, base.CAM_SHAFT_Y
    rail -= base.rbox_z(xc-11.59, xc+11.59, sy-6.28, sy+6.28, RAIL_Z1-1.46, RAIL_Z1+.3, .16)
    for x, radius in ((X, 6.32), (X-5.5, 3.17)):
        rail -= cz(x, sy, RAIL_Z0-.1, radius, 5.3)
    for sign in (-1, 1):
        rail -= cz(xc+sign*base.v40p.SV_HOLE_SPAN/2, sy, RAIL_Z0-.2, 1.10, 5.4)
    for px in base.RAIL_PILLAR_XS:
        rail -= cz(px, base.RAIL_PILLAR_Y, RAIL_Z0-.2, 1.65, 5.4)
        for dx in ((0,) if px < 0 else (-.18, .18)):
            rail -= cz(px+dx, base.RAIL_PILLAR_Y, RAIL_Z0-.1, 3.27, 1.22)
    # Open-sided C fork: both ears return to the same Y datum. The rail can
    # slide on from the side above its pilots, then drop onto the registers.
    for sign in (-1, 1):
        ze = Z+sign*base.RET_Z_OFF
        rail += B(X-7.6, X+2.8, 71.50, 75.30, ze-1.55, ze+1.55)
    rail += B(X-7.6, X-5.7, 71.50, 75.30, Z-12.65, Z+12.65)
    # Cantilevered shelf for the two-screw home-sensor PCB; leave the solder
    # joints underneath the optical sensor accessible.
    rail += B(12.35,16.75,73.9,75.6,61.70,RAIL_Z0+.35)
    rail += B(12.35,16.75,60.95,75.1,61.70,PCB_TOP-1.0)
    rail -= B(8.0,14.30,65.85,70.32,61.60,PCB_TOP-.93)
    for x,y in BOARD_HOLES:
        rail -= cz(x,y,61.50,1.12,4.0)
    return rail


def with_optical_flag(sleeve):
    # The opaque blade enters the optical beam on advance. Fully returned
    # is light received so dust or a disconnected emitter cannot signal home.
    arm = B(X+2.9,OPT_X+.45,68.64,70.64,72.10,73.50)
    blade = B(OPT_X-.45,OPT_X+.45,OPT_Y+.48,OPT_Y+5.05,68.95,73.35)
    return sleeve + arm + blade


def optical_parts():
    pcb = base.rbox_z(7.95,16.75,60.95,73.75,PCB_TOP-1.00,PCB_TOP,.65)
    pcb -= B(7.5,11.32,60.6,64.88,PCB_TOP-1.2,PCB_TOP+.2)
    for x,y in BOARD_HOLES:
        pcb -= cz(x,y,PCB_TOP-1.2,1.12,1.5)
    # Omron EE-SX1103 official outline. Slot opens +Z, light travels along X.
    top=PCB_TOP+5.2
    sensor=B(OPT_X-2.5,OPT_X+2.5,OPT_Y-2.1,OPT_Y+2.1,PCB_TOP,top)
    sensor-=B(OPT_X-1,OPT_X+1,OPT_Y-2.2,OPT_Y+2.2,top-2.8,top+.1)
    for dx in (-2,2):
        for dy in (-1.25,1.25):
            x,y=OPT_X+dx,OPT_Y+dy
            pcb-=cz(x,y,PCB_TOP-1.2,.45,1.5)
            sensor+=B(x-.1,x+.1,y-.25,y+.25,PCB_TOP-2.05,PCB_TOP+.10)
    return pcb,sensor


def helix_spring(x, z, start, end, od, wire, turns):
    # Round-wire reference with square axial bounding planes. End treatment
    # and spring rate must be confirmed against the chosen supplier parts.
    radius = (od-wire)/2
    rise = end-start-wire
    path = Helix(pitch=rise/turns, height=rise, radius=radius)
    profile = Plane(origin=path@0, z_dir=path%0) * Circle(wire/2)
    coil = sweep(profile, path=path, is_frenet=True)
    return Pos(x, start+wire/2, z) * Rot(-90, 0, 0) * coil


def moved(part, stroke):
    return Pos(0, -stroke, 0) * part


def volume(first, second):
    return sum(shape.volume for shape in first.intersect(second) or [])


def clear(first, second, label):
    common = volume(first, second)
    if common > .001:
        raise ValueError(f"{label}: {common:.5f} mm3 overlap")


def touching(first, second, label):
    clear(first, second, label)
    gap = first.distance_to(second)
    if gap > .001:
        raise ValueError(f"{label}: missing contact, {gap:.5f} mm")


@dataclass(frozen=True)
class Pose:
    sleeve: float
    nose: float
    key: float
    button: float


@lru_cache(maxsize=256)
def cam_advance(cam, angle):
    return max(0.0, base.SLEEVE_TAIL_Y-cam.rotate(AXIS,-angle).bounding_box().min.Y)


def solve(cam, angle, offset=0.0):
    advance = cam_advance(cam, angle)
    takeup = TIP_Y-CAP_Y-offset
    nose = min(advance, MAX_NOSE, takeup+KEY_STROKE)
    key = max(0, nose-takeup)
    return Pose(advance, nose, key, max(0, key-KEY_GAP))


def read_baseline():
    return {c.label: c for c in import_step(V1/'assembly_single_slot_full_v1.step').children}


def build_parts(old):
    p = {
        'Dock': make_dock(old['02_dock_body']),
        'Frame': make_frame(old['REF_Exo_Frame_Rev7']),
        'Bridge': bridge(base.BTN_Z_PRO),
        'Rail': make_rail(),
        'Nose': make_nose(old['05_plunger_nose_NEW']),
        'Sleeve': with_optical_flag(old['06_plunger_sleeve_NEW']),
        'Cam': old['07_eccentric_cam'],
        'Cross_pin': old['REF_CrossPin_3x10'],
        'Bridge_pin': cx(-9.04, BUTTON_PIN_Y, Z, 1.0, 18.0),
        'Plug_holder': old['03_dock_plug_holder'],
        'Cover': old['REF_Exo_Cover_Rev7'],
        'TPU': old['REF_Exo_TPU_Sleeve'],
        'UKey_door': old['REF_Exo_UKey_Door'],
        'UKey_sled': old['REF_Exo_UKey_Sled'],
        'Device': old['REF_WiFi3_Pro']-B(X-1.9, X+1.9, FACE-1.75, FACE+.2, base.BTN_Z_PRO-5.2, base.BTN_Z_PRO+5.2),
        'Power_button': old['REF_WiFi3_PowerBtn'],
        'Panel_button': old['REF_HL12C_GreenCap'],
    }
    p['Home_PCB'],p['Omron_EE_SX1103'] = optical_parts()
    for i,(sx,sy) in enumerate(BOARD_HOLES,1):
        p[f'PCB_M2x8_{i}']=cz(sx,sy,PCB_TOP-8,1,8)+cz(sx,sy,PCB_TOP,1.75,1.50)
        nut=Pos(sx,sy,61.7-1.6)*Rot(0,0,30)*extrude(RegularPolygon(4/math.sqrt(3),6),amount=1.6)
        p[f'PCB_nut_{i}']=nut-cz(sx,sy,59.9,1.02,2)
    p['Panel_body'] = old['REF_HL12C_Body_Nut'] - p['Panel_button']
    p['Servo'] = old['REF_MG90S_Servo']
    p['Horn'] = old['REF_MG90S_Horn'] - cz(X, base.CAM_SHAFT_Y, Z-1.20, base.v40p.SV_SHAFT_DIA/2, 4.78)
    cam_bottom=Z-base.v40p.CAM_H/2
    p['Horn'] -= cz(X,base.CAM_SHAFT_Y,cam_bottom-.05,1.25,4.85)
    p['Servo'] -= cz(X,base.CAM_SHAFT_Y,cam_bottom-.1,1.25,4.85)
    p['Horn_screw'] = cz(X,base.CAM_SHAFT_Y,cam_bottom-1.2,2,1.2)+cz(X,base.CAM_SHAFT_Y,cam_bottom,1.2,4.5)
    for sign in (-1, 1):
        p['Servo'] -= cz(base.SERVO_X_C+sign*base.v40p.SV_HOLE_SPAN/2, base.CAM_SHAFT_Y, RAIL_Z1-.2, 1.10, 3.2)
    sw = old['REF_KW11_Microswitch']
    for y in SCREW_Y:
        sw -= cx(-7.0, y, base.SW_HOLE_Z, 1.10, 9)
    # The reference lever is positioned against the loaded exoskeleton floor.
    lever = max(sw.solids(), key=lambda s: s.bounding_box().max.Z)
    sw = sw - lever
    x0=base.SW_X-1.7
    lever_profile=Plane.YZ.offset(x0)*Polygon((-6.0,-.92),(-5.0,-.96),(10.0,-.27),(10.0,0),
                                               (9.3,0),(-6.0,-.65),align=None)
    lever=extrude(lever_profile,amount=3.4,dir=(1,0,0))
    pivot=cx(x0,-5.65,-.86,.34,3.4)
    p['Presence_switch'] = sw + pivot + lever
    for i,y in enumerate(SCREW_Y, 1):
        p[f'KW11_M2x14_{i}'] = cx(-9.65,y,base.SW_HOLE_Z,1.80,1.90)+cx(-7.75,y,base.SW_HOLE_Z,1,14)
        p[f'KW11_nut_{i}'] = hex_x(2.75,1.6,y,base.SW_HOLE_Z,4.0)-cx(2.65,y,base.SW_HOLE_Z,1.02,2)
    for i,px in enumerate(base.RAIL_PILLAR_XS, 1):
        p[f'Rail_M3x10_{i}'] = cz(px,base.RAIL_PILLAR_Y,RAIL_Z1-10,1.48,10)+cz(px,base.RAIL_PILLAR_Y,RAIL_Z1,2.7,2.6)
    for i,sign in enumerate((-1,1),1):
        sx=base.SERVO_X_C+sign*base.v40p.SV_HOLE_SPAN/2
        ear_top=RAIL_Z1+base.v40p.SV_EAR_T
        p[f'Servo_M2x10_{i}']=cz(sx,base.CAM_SHAFT_Y,ear_top-10,1,10)+cz(sx,base.CAM_SHAFT_Y,ear_top,1.8,1.5)
        nut=Pos(sx,base.CAM_SHAFT_Y,RAIL_Z0-1.6)*Rot(0,0,30)*extrude(RegularPolygon(4/math.sqrt(3),6),amount=1.6)
        p[f'Servo_nut_{i}']=nut-cz(sx,base.CAM_SHAFT_Y,RAIL_Z0-1.7,1.02,2)
    # Recess in the receiving end of the external USB-C reference, mated position.
    e=base.exo
    plug=B(-5.2,5.2,e.RECEP_Y-3,e.RECEP_Y+3,-16.6,-.85)+B(-4.15,4.15,e.RECEP_Y-1.25,e.RECEP_Y+1.25,-.85,e.DOCK_PLUG_TIP_Z)
    recept=B(-5,5,e.RECEP_Y-2.75,e.RECEP_Y+2.75,e.RECEP_Z0+.05,e.RECEP_Z0+19.05)
    p['USB_plug_envelope']=plug
    p['USB_socket_envelope']=recept-B(-4.30,4.30,e.RECEP_Y-1.42,e.RECEP_Y+1.42,.8,7.5)
    return p


def at_angle(p, angle):
    pose = solve(p['Cam'], angle)
    view = p.copy()
    for name, stroke in [('Sleeve', pose.sleeve), ('Cross_pin', pose.sleeve),
                         ('Nose', pose.nose), ('Bridge', pose.key), ('Power_button', pose.button)]:
        view[name] = moved(p[name], stroke)
    for name in ('Cam','Horn'):
        view[name] = p[name].rotate(AXIS,-angle)
    view['Buffer_spring'] = helix_spring(X,Z,base.NOSE_STEM_Y1-pose.nose,base.SLEEVE_SPRING_WALL_Y-pose.sleeve,6,.5,6)
    for sign,suffix in [(-1,'lower'),(1,'upper')]:
        view['Return_'+suffix] = helix_spring(X,Z+sign*base.RET_Z_OFF,SPRING_SEAT,base.RET_FLANGE_Y0-pose.sleeve,8,.4,6)
        view['Key_return_'+suffix] = helix_spring(X,Z+sign*BUTTON_SPR_Z,BUTTON_SPR_SEAT,CAP_BACK-pose.key,3,.25,5)
    return view


COLORS = dict(Dock='#a6b4c1',Frame='#56677a',Cover='#647384',TPU='#30aaa0',Bridge='#00aed0',
              Nose='#f18a35',Sleeve='#e9ae3b',Cam='#8c68ba',Rail='#587187',Device='#313c4c',
              Power_button='#dc5550',Servo='#ba5663',Horn='#373941',Panel_button='#39a366',Home_PCB='#317e64',Omron_EE_SX1103='#252d35')
DETAIL = ('Bridge','Bridge_pin','Key_return_upper','Key_return_lower','Power_button',
          'Nose','Sleeve','Cross_pin','Cam','Horn','Horn_screw','Home_PCB','Omron_EE_SX1103','Buffer_spring','Return_upper','Return_lower','Rail','Servo')


def export(view, label, filename):
    assembly = Compound(children=[base.painted(part,name,COLORS.get(name,'#b1bbc5')) for name,part in view.items()])
    assembly.label = label
    if not export_step(assembly, OUT/filename):
        raise RuntimeError(f'Export failed: {filename}')


def export_detail(view):
    detail={k:view[k] for k in DETAIL}
    # Retain the far half of the fixed supports; the moving parts stay whole.
    for k, bounds in [
        ('Frame',(X-8,X-.03,35.5,43.4,Z-12.5,Z+12.5)),
        ('Dock',(X-8,X-.03,43.0,65.5,Z-16,Z+16)),
        ('Device',(X-7,X-.03,FACE-2.2,FACE+.1,Z-9,Z+9))]:
        label=k+'_cutaway'
        detail[label]=view[k] & B(*bounds)
        COLORS[label]=COLORS[k]
    export(detail,'V2_Power_Key_Cutaway_Pressed','power_key_v2_detail.step')


def run():
    p = build_parts(read_baseline())
    for name in ('Dock','Frame','Bridge','Rail','Nose','Sleeve','Cam'):
        assert p[name].is_valid and len(p[name].solids())==1, name
    for y in SCREW_Y:
        clear(p['Dock'],cx(-17,y,base.SW_HOLE_Z,1,35),'KW11 screw path')
    for ang, suffix in [(0,'rest'),(PRESSED_ANGLE,'pressed')]:
        view = at_angle(p,ang)
        print(suffix, solve(p['Cam'],ang), flush=True)
        for (a,first),(b,second) in combinations(view.items(),2):
            aa,bb=first.bounding_box(),second.bounding_box()
            if all(hi>lo2+.0001 and hi2>lo+.0001 for lo,hi,lo2,hi2 in zip(aa.min,aa.max,bb.min,bb.max)):
                clear(first,second,a+'/'+b)
        if ang:
            for a,b in [('Nose','Bridge'),('Bridge','Power_button'),('Bridge','Frame'),('Cam','Sleeve')]:
                touching(view[a],view[b],a+'/'+b)
        else:
            touching(view['Sleeve'],view['Rail'],'sleeve return stop')
            touching(view['Bridge'],view['Bridge_pin'],'bridge return stop')
            touching(view['Nose'],view['Cross_pin'],'nose pin stop')
        export(view,'Single_Slot_V2_Pro_'+suffix,'assembly_v2_pro_'+suffix+'.step')
        if ang:
            export_detail(view)
    check_motion(p)
    # The alternative key is qualified only against the nominal plain Wi-Fi 3
    # envelope and its separate button height. Fit and button force need a device.
    alt = bridge(base.BTN_Z_W3)
    wifi = base.exo
    shell = wifi.rbox_x(wifi.DEV_W3_BACK_X,wifi.DEV_FACE_X,wifi.CAV_Y_CENTER-wifi.DEV_W/2,FACE,
                        wifi.DEV_Z0,wifi.DEV_Z0+wifi.DEV_L,wifi.DEV_CORNER_R)
    shell -= B(X-1.9,X+1.9,FACE-1.75,FACE+.2,base.BTN_Z_W3-5.2,base.BTN_Z_W3+5.2)
    button = Pos(0,0,base.BTN_Z_W3-base.BTN_Z_PRO)*p['Power_button']
    alt_pressed=moved(alt,KEY_STROKE)
    clear(alt_pressed,shell,'Wi-Fi 3 striker/bezel')
    clear(alt_pressed,p['TPU'],'Wi-Fi 3 bridge/liner')
    touching(alt_pressed,p['Frame'],'Wi-Fi 3 key stop')
    touching(alt_pressed,moved(button,KEY_STROKE-KEY_GAP),'Wi-Fi 3 button')
    (OUT/'step').mkdir(exist_ok=True)
    for label,part in {**{k:p[k] for k in ('Dock','Frame','Rail','Nose','Sleeve','Bridge')},
                       'Bridge_WiFi3':alt}.items():
        assert part.is_valid and len(part.solids())==1,label
        assert export_step(base.painted(part,label,COLORS.get(label,'#00aed0')),OUT/'step'/f'{label}.step')
    print('Geometry checks passed',flush=True)


def check_motion(p):
    for angle in range(181):
        for offset in (-.65,-.35,0,.35,.65):
            pose=solve(p['Cam'],angle,offset)
            assert pose.sleeve-pose.nose < 4.15 and pose.nose <= MAX_NOSE+.00001
            assert pose.key <= KEY_STROKE+.00001 and pose.button <= KEY_STROKE-KEY_GAP+.00001
    # Verify material at the sensor, not just the selected PWM angle.
    zbeam=PCB_TOP+5.2-1.0
    beam=B(OPT_X-1,OPT_X+1,OPT_Y-.2,OPT_Y+.2,zbeam-.6,zbeam+.6)
    clear(beam,p['Sleeve'],'home light path')
    assert volume(beam,moved(p['Sleeve'],.85))>.40
    for angle in list(range(0,181,15))+[79,95,120]:
        pose=solve(p['Cam'],angle)
        barrel=moved(p['Sleeve'],pose.sleeve)
        nose=moved(p['Nose'],pose.nose)
        key=moved(p['Bridge'],pose.key)
        clear(barrel,p['Dock'],'barrel/guide')
        clear(barrel,p['Rail'],'barrel/yoke')
        clear(barrel,p['Omron_EE_SX1103'],'flag/sensor')
        clear(nose,barrel,'nose/sleeve')
        clear(nose,p['Dock'],'nose/guide')
        clear(nose,key,'nose/key')
        clear(key,p['Frame'],'key/guide')
        if pose.sleeve>0:
            touching(p['Cam'].rotate(AXIS,-angle),barrel,'cam/follower')
    # Sleeve can remain stalled at the maximum lobe while the entire released
    # raised key (including full slot play) passes its spring-loaded nose.
    clearance_pose=TIP_Y-(CAP_Y+base.exo.SLOT_CLR_TOP+.10)
    far=solve(p['Cam'],150)
    escaped=moved(p['Nose'],clearance_pose)
    clear(escaped,moved(p['Cross_pin'],far.sleeve),'withdrawal/pin')
    clear(escaped,moved(p['Sleeve'],far.sleeve),'withdrawal/barrel')
    clear(escaped,p['Dock'],'withdrawal/guide')
    assert far.sleeve-clearance_pose < 4.15
    # Install the rail and populated sensor board from above, displaced 14 mm
    # to the rear, translate at +0.8 mm, then drop onto the two pilot collars.
    # Servo, horn and servo screws are fitted after this step.
    for dy in (14,10,6,3,1,0):
        tr=Pos(0,dy,.8)
        clear(tr*p['Rail'],p['Dock'],'rail installation/dock')
        clear(tr*p['Rail'],p['Sleeve'],'rail installation/ear')
        clear(tr*p['Omron_EE_SX1103'],p['Sleeve'],'sensor installation/flag')
        clear(tr*p['Home_PCB'],p['Sleeve'],'board installation/flag')
    # Physical forward stop, independent of the commanded cam angle.
    touching(moved(p['Nose'],MAX_NOSE),p['Dock'],'nose forward stop')
    frame_limit=base.exo.EXO_Y_MAX + base.exo.SLOT_CLR_TOP
    assert TIP_Y-MAX_NOSE-frame_limit > .44
    # Entire non-button shell lies behind this separating plane for any Z lift.
    # The two ribs project past the flat shell but stay outside the narrow
    # nose in X even at full side play. The wide nose shoulder stays behind
    # their rear face in Y at every lift and stroke.
    assert 5.15-1.65/2-.65 > 3.65/2
    assert NOSE_SEAT > 46.30+.65
    for k in ('Cover','UKey_door','UKey_sled'):
        assert p[k].bounding_box().max.Y+base.exo.SLOT_CLR_TOP <= frame_limit+.0001,k
    for offset in (-.65,-.35,0,.35,.65):
        pose=solve(p['Cam'],PRESSED_ANGLE,offset)
        assert abs(pose.key-KEY_STROKE)<.001
        nose=moved(p['Nose'],pose.nose)
        # A fully depressed bridge, moving vertically past a stationary nose,
        # stays behind its tip plane for every lift, including between samples.
        key=Pos(0,offset-pose.key,0)*p['Bridge']
        assert key.bounding_box().max.Y < nose.bounding_box().min.Y+.0001
        for lift in (0,2,6,10,15,40,75):
            clear(nose,Pos(0,0,lift)*key,f'extraction {lift}')
    # Released pad must pass through the whole insertion channel with slot play.
    for dx,dy in [(-.65,.65),(.65,.65)]:
        for lift in (0,15,45,60,70,80):
            tr=Pos(dx,dy,lift)
            clear(p['Dock'],tr*p['Bridge'],'key insertion channel')
            for sign in (-1,1):
                rib=tr*guard(sign)
                clear(p['Dock'],rib,'fixed guard in channel')
                clear(moved(p['Nose'],MAX_NOSE),rib,'fixed guard/nose')
    # Opposite stops would create positive blocking volume beyond each limit.
    for a,b,label in [(moved(p['Nose'],MAX_NOSE+.1),p['Dock'],'nose'),
                      (moved(p['Bridge'],KEY_STROKE+.1),p['Frame'],'bridge'),
                      (Pos(0,.1,0)*p['Sleeve'],p['Rail'],'sleeve')]:
        assert volume(a,b)>.01, label+' missing stop'


if __name__ == '__main__':
    run()
