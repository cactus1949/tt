"""Single-slot press, support, withdraw and lift bench, mm. Run with cad/.venv."""
import argparse
import json
import math
from pathlib import Path

import trimesh
from build123d import Circle, Edge, Wire, Face, Vector, extrude, Helix, Plane, sweep, Color, Compound, Pos, Rot, export_step, export_stl
import mag_latch_v3_single as ref
from export_mag_latch_install import mesh_payload

OUT = Path(__file__).resolve().parent / 'press-lift-trial'
B, cx, cy = ref.B, ref.cyl_x, ref.cyl_y
PIVOT = (-5, 9)
NOSE = (23, 0)
FOLLOWER = (-5.5, 21.2)
PIN_R, ROLLER_R = 1.5, ref.BEARING_R
GROOVE_R = ROLLER_R + .18
DRIVE_FLANK_CLEARANCE = .04
CAP_R = 2.65
# Front is the magnetic-connector end (negative Y).
MAIN_SEAT, MAIN_LENGTH = -28.8, 14.4
HEAD_PIN_Y = -11.4
THUMB_Y = -51
FLOOR = ref.SLOT_FLOOR_Z
REST_ANGLE = math.asin((FLOOR - PIVOT[1] - CAP_R) / NOSE[0])
TAKEUP, WITHDRAW_START, RETRACT, RAISED, BOTTOM = 3, 4, 14, 27, 28
# Nominal free rise above the seated plane for the first contact experiment.
PRELOAD, LIFT = .40, 7.6
SHELL, BLUE, AMBER, GRAPE, METAL = '#899e9c','#268ca9','#e09a39','#765b9e','#526171'


def ramp(depth, start, end):
    t = min(1, max(0, (depth - start) / (end - start)))
    return t*t*(3-2*t)


def state(d):
    closure = ramp(d, 0, TAKEUP)
    travel = min(1, max(0, (d-WITHDRAW_START)/(RETRACT-WITHDRAW_START)))
    back = ref.RETRACT_DIST * (1-math.cos(math.pi*travel))/2
    lift = LIFT * ramp(d, RETRACT, RAISED)
    rest = NOSE[0]*math.sin(REST_ANGLE)
    supported = FLOOR - PIVOT[1] - CAP_R + PRELOAD
    rise = rest + (supported-rest)*closure + lift
    return math.asin(rise / NOSE[0]), back, lift


def rotated(point, angle):
    y, z = point
    return (PIVOT[0]+y*math.cos(angle)-z*math.sin(angle),
            PIVOT[1]+y*math.sin(angle)+z*math.cos(angle))


def groove(path, radius=GROOVE_R):
    # Smooth flanks with true semicircular end caps in the YZ plane.
    plus,minus=[],[]
    tangents=[]
    for i,(y,z) in enumerate(path):
        a,b=path[max(0,i-1)],path[min(len(path)-1,i+1)]
        tangent=Vector(0,b[0]-a[0],b[1]-a[1]).normalized()
        normal=Vector(0,tangent.Z,-tangent.Y)
        centre=Vector(13,y,z)
        plus.append(centre+normal*radius)
        minus.append(centre-normal*radius)
        tangents.append(tangent)
    start=Vector(13,*path[0])
    end=Vector(13,*path[-1])
    forward=Edge.make_spline(plus,tangents=[tangents[0],tangents[-1]])
    reverse=Edge.make_spline(minus[::-1],tangents=[-tangents[-1],-tangents[0]])
    outline=Wire([forward,Edge.make_three_point_arc(plus[-1],end+tangents[-1]*radius,minus[-1]),
                  reverse,Edge.make_three_point_arc(minus[0],start-tangents[0]*radius,plus[0])])
    return extrude(Face(outline),amount=7,dir=(1,0,0))


def export_slot_coupon(entry):
    # Match the plate thickness and lay the broad face on the bed.
    y0,z0=entry[0]
    sample=B(14,19,-6,27,-5,14)
    for i,radius in enumerate((3.12,GROOVE_R,3.25)):
        path=[(10.5*i+y-y0,z-z0) for y,z in entry]
        sample-=groove(path,radius)
    # One clipped corner marks the narrowest slot.
    sample-=ref.extrude_x(13,20,[(-6.1,-5.1),(-2.8,-5.1),(-6.1,-1.8)])
    flat=Pos(Z=-14)*Rot(0,-90,0)*sample
    dest=OUT/'slot_fit_coupon.stl'
    export_stl(flat,dest)
    assert len(sample.solids())==1 and sample.is_valid and trimesh.load_mesh(dest).is_volume


def coil(length,od,wire,turns):
    helix=Helix((length-wire)/turns,length-wire,(od-wire)/2)
    return Pos(Z=wire/2)*sweep(Plane(origin=helix@0,z_dir=helix%0)*Circle(wire/2),path=helix)

def screw_seat_x(x,y,z):
    return cx(x-.1,y,z,1.68,3.3)+ref.cone_x(x+1.45,y,z,1.68,3.1,1.45)

def build():
    OUT.mkdir(exist_ok=True)
    parts = []
    def add(name, motion, shape, color, printable=False):
        shape.label = name
        shape.color = Color(color)
        assert shape.is_valid and len(shape.solids())==1, name
        if printable:
            dest=OUT/(name+'.stl')
            export_stl(shape,dest)
            assert trimesh.load_mesh(dest).is_volume, name
        parts.append((name,motion,shape,color))
        return shape

    depths=[i/4 for i in range(4*BOTTOM+1)]
    rocker_path, head_path = [], []
    for d in depths:
        angle,back,_ = state(d)
        y,z=rotated(FOLLOWER,angle)
        # Place most running clearance on the unloaded side during vertical dwells.
        rocker_path.append((y-(GROOVE_R-ROLLER_R-DRIVE_FLANK_CLEARANCE),z+d))
        head_path.append((HEAD_PIN_Y-back,ref.CAM_PIN_Z+d))

    export_slot_coupon(rocker_path[:4*8+1])

    # Single-sided removable cheek. Both follower pins enter it from the open side.
    plate=B(14,19,-23,8,BOTTOM-4,102)
    # A lowered thumb pad sits on the device centreline in front of the bulkhead.
    # The right-hand web takes the vertical load back into the guided cheek.
    plate+=B(14,19,-50,-19,90,102)
    plate+=B(11,19,-45,-34.5,90,102)
    plate+=B(12,19,-51,-45,75,100)
    plate+=B(ref.SLOT_CX,19,-54,-46,74,80)
    thumb_half_width=10
    plate+=B(ref.SLOT_CX-thumb_half_width,ref.SLOT_CX+thumb_half_width,
             THUMB_Y-6,THUMB_Y+6,74,80)
    for x in (ref.SLOT_CX-thumb_half_width,ref.SLOT_CX+thumb_half_width):
        plate+=ref.cyl_z(x,THUMB_Y,74,6,6)
    plate-=ref.cyl_z(15,-39,98.95,3.12,3.15)
    add('park_magnet_moving','press',ref.cyl_z(15,-39,98.99,3,3),METAL)
    plate-=cx(13,3,54+BOTTOM,2.57,8) # lower stop indexes at world z=54
    for path in (rocker_path,head_path):
        plate-=groove(path)
    add('02_press_plate','press',plate,GRAPE,True)

    floor=B(-20,38,-58,64,-7,0)
    # Separate floor lands set device elevation while the rocker rises between them.
    for y0,y1 in ((23,28),(42,47)):
        floor+=B(-14,-9,y0,y1,-.1,FLOOR)
        floor+=B(2,6,y0,y1,-.1,FLOOR)
    # Guides for Wi-Fi body, with open front around the plug.
    for x0,x1 in ((-16,-13),(6.3,9.3)):
        for y0,y1 in ((15,21),(45,51)):
            floor+=B(x0,x1,y0,y1,-.1,57)
    floor+=B(-14,8,59.2,62,-.1,59)
    floor+=B(-13,-4.5,-3,-.12,-.1,39)
    # A rear bulkhead carries two horizontal metal guide rods.
    floor+=B(-14,12,-34,-28,-.1,80)
    for x in (-8.5,8.5):
        floor+=cy(x,-29,75,3.1,6)
        floor-=cy(x,-27.1,75,1.52,4.3)
    for x0,x1 in ((-10,-6),(11.9,14)):
        floor+=B(x0,x1,PIVOT[0]-5,PIVOT[0]+5,-.1,14)
        floor-=cx(x0-1,*PIVOT,1.53,x1-x0+2)
    # Open-ended cheek guides leave room to insert both follower pins.
    for y0,y1,inner,top in ((-27,-23.28,(-26,-22.2),60),(8.28,12,(6,11),82)):
        floor+=B(11,22,y0,y1,-.1,top)
        for x0,x1 in ((11,13.73),(19.27,22)):
            floor+=B(x0,x1,*inner,0,top)
    # Pocket floor establishes the lower stop at full travel.
    floor-=B(13.8,19.2,-23.2,8.2,-4,.2)
    # Upper parking magnets retain the handle while the horizontal cam dwells.
    floor+=B(22,30,-50,-32,-.1,102.2)
    top_stop=B(10.5,22.15,-43,-35,102.2,108)+B(22,30,-50,-32,102.2,105.2)
    top_stop-=ref.cyl_z(15,-39,102.1,3.12,3.16)
    for y in (-46,-36):
        floor-=ref.cyl_z(26,y,97,1.6,5.4)
        floor-=ref.cyl_z(26,y,97.6,ref.M3_INSERT_R,4.8)
        top_stop-=ref.cyl_z(26,y,102.1,1.68,3.3)
        top_stop-=ref.cone_z(26,y,103.65,1.68,3.1,1.55)
    add('10_upper_stop','fixed',top_stop,SHELL,True)
    add('park_magnet_fixed','fixed',ref.cyl_z(15,-39,102.23,3,3),METAL)
    # The spring is captured in a fixed tube and pushed by the carriage piston.
    floor+=cy(0,-30,76,4.15,9.35)
    floor-=cy(0,MAIN_SEAT,76,3.35,8.3)
    add('return_spring','spring',Pos(0,MAIN_SEAT,76)*Rot(-90,0,0)*coil(MAIN_LENGTH,6,.6,8),METAL)

    # Enclosed spring bolt. Its cover and the pull tab use the same M3 hardware.
    floor+=B(20,34,-6,12,46,62)
    floor-=cx(19.9,3,54,2.48,15)
    floor-=cx(23,3,54,4.45,11.2)
    latch_cap=B(34,37,-6,12,46,62)-cx(33.9,3,54,2.85,3.2)
    for y,z in ((-2.6,48.6),(8.6,59.4)):
        floor-=cx(28.8,y,z,1.6,5.4)
        floor-=cx(29.4,y,z,ref.M3_INSERT_R,4.8)
        latch_cap-=screw_seat_x(34,y,z)
    add('06_latch_cover','fixed',latch_cap,SHELL,True)
    # Coordinates are for the retracted bolt riding on the cheek.
    latch=cx(19.04,3,54,2.35,7.3)+cx(26.22,3,54,4.15,1.88)+cx(28,3,54,2.65,14.5)
    latch+=cx(28,3,54,3.34,5.97)
    latch-=cx(37.3,3,54,1.6,5.3)
    latch-=cx(37.9,3,54,ref.M3_INSERT_R,4.8)
    add('07_latch_bolt','latch',latch,'#b6663a',True)
    knob=cx(42.5,3,54,5.8,3)-screw_seat_x(42.5,3,54)
    add('08_pull_tab','latch',knob,'#b6663a',True)
    add('latch_spring','bolt_spring',Pos(28.1,3,54)*Rot(0,90,0)*coil(5.9,8,.4,8),METAL)

    add('01_frame','frame',floor,SHELL,True)

    # The follower sits on the drive-plate side; the nose supports the device at its centre.
    rocker=ref.extrude_x(-4,4,[(-8,6),(-6,11),(18.5,10),(19,7),(-5,5)])
    rocker+=cx(-4,*PIVOT,4,15.5)
    rocker+=ref.extrude_x(5,10.5,[(-8,7),(-16.2,27),(-15.4,31.4),
                                  (-10.5,31.2),(-1.5,10),(-3,7)])
    rocker-=cx(-5,*PIVOT,1.62,18)
    fy,fz=rotated(FOLLOWER,0)
    rocker+=cx(5,fy,fz,3.8,5.5)
    rocker+=cx(10.4,fy,fz,2.0,3.55)
    rocker-=cx(4,fy,fz,1.48,11)
    ny,nz=rotated(NOSE,0)
    rocker-=B(-5,5,ny-3,ny+3,6,13)
    rocker+=cx(-4,ny,nz,1.55,8)
    rocker+=B(-4,4,ny-4,ny,8,9.6)
    add('03_rocker','rock',rocker,AMBER,True)
    # Glue the split sleeve to the nose. Radius determines initial pad overtravel.
    def pad_for(radius):
        return cx(-4,ny,nz,radius,8)-cx(-5,ny,nz,1.6,10)-B(-5,5,ny-4,ny,7.92,9.68)
    pad=pad_for(CAP_R)
    for label,radius in [('low',2.40),('high',2.90)]:
        dest=OUT/f'04_trial_pad_{label}.stl'
        export_stl(pad_for(radius),dest)
        assert trimesh.load_mesh(dest).is_volume
    add('04_trial_pad','rock',pad,'#36796b',True)
    add('rocker_pin','rock',cx(2,fy,fz,PIN_R,25),METAL)
    add('pivot','fixed',cx(-11.2,*PIVOT,1.5,25),METAL)

    head=ref.ref_240w_adapter_and_plug()
    # Top-entry cradle with a front lip on each side and a plug exit below.
    cradle=B(-11,11,-13.6,-1.5,ref.ADP_Z0-2,80)
    cradle-=B(-6.02,6.02,-9.62,-2.56,ref.ADP_Z0,81)
    cradle-=B(-5.18,5.18,-9.62,-1.4,ref.ADP_Z0-3,ref.ADP_Z0+.1)
    cradle-=B(-4.8,4.8,-2.6,-1.4,ref.ADP_Z0,81)
    for x in (-8.5,8.5):
        cradle-=cy(x,-15,75,1.72,16)
    cradle+=cx(10.9,HEAD_PIN_Y,ref.CAM_PIN_Z,2.0,3.05)
    cradle-=cx(-7,HEAD_PIN_Y,ref.CAM_PIN_Z,1.49,22)
    cradle-=cx(-12,-6.2,71.3,1.48,12)
    cradle+=cy(0,-22,76,5.15,8.55)
    cradle-=cy(0,-22.1,76,4.45,22.1+MAIN_SEAT+MAIN_LENGTH)
    add('05_head_slide','back',cradle,BLUE,True)
    add('head_pin','back',cx(2,HEAD_PIN_Y,ref.CAM_PIN_Z,1.5,25),METAL)
    add('head_keeper','back',cx(-11,-6.2,71.3,1.5,10),METAL)
    for motion,y,z in [('rock',fy,fz),('back',HEAD_PIN_Y,ref.CAM_PIN_Z)]:
        for i in range(2):
            x=14+i*ref.BEARING_W
            bearing=cx(x,y,z,ROLLER_R,ref.BEARING_W)-cx(x-.1,y,z,PIN_R,ref.BEARING_W+.2)
            add(f'{motion}_MR63ZZ_{i+1}',motion,bearing,'#b3bdc1')
        collar=cx(19.10,y,z,2.0,8.9)-cx(19,y,z,1.48,8.2)
        add('11_axle_cap' if motion=='rock' else 'axle_cap_head',motion,collar,GRAPE,motion=='rock')
    # Reference socket for the projecting tip, nominal non-contact envelope.
    head-=B(-3.32,3.32,-3.8,-2.7,ref.PLUG_Z-5.7,ref.PLUG_Z+5.7)
    add('magnetic_head','back',head,'#586c72')
    for x in (-8.5,8.5):
        add('rail_'+str(x),'fixed',cy(x,-27,75,1.5,25),METAL)
    add('wifi','device',Pos(Z=FLOOR)*ref.ref_wifi_device(),'#d9dfdb')

    # Envelope for an installed M3 × 8 countersunk screw and its M3 insert.
    # The brass barrel represents the fitted knurl envelope; threads are omitted.
    barrel=ref.cyl_z(0,0,-4.5,ref.M3_INSERT_R,4.5)-ref.cyl_z(0,0,-4.6,1.51,4.7)
    screw=ref.cyl_z(0,0,-5,1.49,6.65)+ref.cone_z(0,0,1.6,1.49,2.86,1.4)
    fittings=[(34,-2.6,48.6,90,'fixed','fixed'),(34,8.6,59.4,90,'fixed','fixed'),
              (42.5,3,54,90,'latch','latch'),
              (26,-46,102.2,0,'frame','fixed'),(26,-36,102.2,0,'frame','fixed')]
    for i,(x,y,z,angle,insert_group,screw_group) in enumerate(fittings):
        mount=Pos(x,y,z)*Rot(0,angle,0)
        add(f'insert_{i+1}',insert_group,mount*barrel,'#98763a')
        add(f'screw_{i+1}',screw_group,mount*screw,METAL)

    seated_rock = Pos(0,*PIVOT)*Rot(math.degrees(REST_ANGLE),0,0)*Pos(0,-PIVOT[0],-PIVOT[1])
    assembly = [seated_rock*s if motion=='rock' else s for _,motion,s,_ in parts]
    export_step(Compound(children=assembly),OUT/'assembly.step')
    frames=[]
    for d in depths:
        a,b,h=state(d)
        pin_offset=rotated(FOLLOWER,REST_ANGLE)[0]-rotated(FOLLOWER,a)[0]
        pad_compression=max(0,rotated(NOSE,a)[1]+CAP_R-(FLOOR+h))
        frames.append([d,math.degrees(a),b,h,pin_offset,pad_compression])
    view_parts=[[n,m,c,*mesh_payload(s)] for n,m,s,c in parts]
    data={'pivot':PIVOT,'floor':FLOOR,'stages':[TAKEUP,WITHDRAW_START,RETRACT,RAISED],'frames':frames,'parts':view_parts}
    (OUT/'model.js').write_text('window.trial='+json.dumps(data,separators=(',',':'))+';')
    return parts



def verify(parts):
    from itertools import combinations
    # Intersections are measured in mm³. The TPU contact is deliberately compliant.
    samples = (0, .25, .75, 1.5, 2.25, 2.75, TAKEUP, 3.5, WITHDRAW_START, 5, 7, 9, 11.5, RETRACT, 17.5, 19, 21, 23, 26, RAISED, BOTTOM)
    assert len(set(samples)) == len(samples) and max(samples) == BOTTOM
    seat_angle,_,_=state(0)
    held_angle,_,_=state(TAKEUP)
    assert math.isclose(rotated(NOSE,seat_angle)[1]+CAP_R,FLOOR)
    assert math.isclose(rotated(NOSE,held_angle)[1]+CAP_R-FLOOR,PRELOAD)
    for i in range(4*BOTTOM+1):
        depth=i/4
        a,back,lift=state(depth)
        compression=rotated(NOSE,a)[1]+CAP_R-FLOOR-lift
        assert math.isclose(compression, PRELOAD*ramp(depth,0,TAKEUP),abs_tol=1e-8)
        if depth<=WITHDRAW_START:
            assert back==0
        if TAKEUP<=depth<=RETRACT:
            assert a==held_angle and lift==0
    for depth in samples:
        angle, back, lift = state(depth)
        transforms = dict(fixed=Pos(), frame=Pos(), press=Pos(Z=-depth),
                          back=Pos(Y=-back), device=Pos(Z=lift),
                          latch=Pos(X=-3.2 if depth == BOTTOM else 0),
                          rock=Pos(0,*PIVOT)*Rot(math.degrees(angle),0,0)*Pos(0,-PIVOT[0],-PIVOT[1]))
        items = [(n,m,transforms[m]*s) for n,m,s,c in parts if m in transforms]
        main_length=MAIN_LENGTH-back
        main_envelope=cy(0,MAIN_SEAT,76,3,main_length)
        items.append(('main_spring_envelope','main_spring',main_envelope))
        bolt_x=28.1-(3.2 if depth==BOTTOM else 0)
        bolt_envelope=cx(bolt_x,3,54,4,34-bolt_x)-cx(bolt_x-.1,3,54,3.6,34.2-bolt_x)
        items.append(('latch_spring_envelope','bolt_spring',bolt_envelope))
        boxes = {n:s.bounding_box() for n,m,s in items}
        for (n,m,s),(k,g,t) in combinations(items,2):
            if m==g or {m,g}=={'frame','fixed'} or {n,k}=={'wifi','04_trial_pad'}:
                continue
            a,b=boxes[n],boxes[k]
            if any(getattr(a.min,ax)>=getattr(b.max,ax)-1e-6 or
                   getattr(b.min,ax)>=getattr(a.max,ax)-1e-6 for ax in 'XYZ'):
                continue
            common=s & t
            volume=sum(piece.volume for piece in common.solids()) if common else 0
            assert volume<.002,(depth,n,k,volume)
    print(f'{len(samples)} nominal rigid-body positions passed')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    parts=build()
    if args.verify:
        verify(parts)
