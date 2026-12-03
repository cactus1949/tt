"""Externally guided V3.1 prototype. Dimensions and global coordinates in mm."""
import json
from pathlib import Path
from build123d import Compound, Pos, Rot, export_step, export_stl, Color
import trimesh
import mag_latch_v3_single as base
from export_mag_latch_install import mesh_payload

OUT = Path(__file__).resolve().parent / "single-slot-guided"
B, cyl = base.B, base.cyl_z
AXES = (-11.0, 11.0)
GUIDE_Y = -37.0
SEAT = 19.5
SHOULDER = 35.0
HEAD_Z = SEAT + SHOULDER
GRIP_BOTTOM = 39.5
TRAVEL = -base.KEY_MAX_DZ
SHAFT_Z = 78.5
SHAFT_START = -28.45


def guide_panel():
    panel = base.part_02_front_plate()
    for x0,x1 in ((-14.2,-9.5),(9.5,14.2)):
        panel -= B(x0, x1, base.Y_FRONT_INNER-.65, base.Y_FRONT_INNER+.1,
                   base.PLATE_Z0-TRAVEL-.5, base.PLATE_Z1+1)
    # Central rod is trapped between blind sockets when the panel is installed.
    panel -= B(-4.5,4.5,-25.01,-21.6,71.5,78)
    panel += B(-5,5,-28.9,-25,70.3,84)
    panel -= base.cyl_y(0,SHAFT_START-.10,SHAFT_Z,2.08,3.9)
    # A loose blade limits roll; it does not locate the carriage laterally.
    panel += B(5.85,8.55,-25.4,-5.85,73.85,76.15)
    # Spring reaction is taken at the front plate. Gussets support the overhang.
    panel += B(-16, 16, -43, -28.5, 13.0, SEAT)
    for x in AXES:
        panel += base.extrude_x(x - 3, x + 3, [(-42, 13.1), (-28.8, 3.5), (-28.8, 13.1)])
        # Through-bore for M3 thread; top-entry insert sized to existing BOM.
        panel -= cyl(x, GUIDE_Y, 10, 1.65, 11)
        panel -= cyl(x, GUIDE_Y, SEAT - 5.7, base.M3_INSERT_R, 6)
    return panel


def guided_shoe():
    shoe = B(-16, 16, -44, -30.2, GRIP_BOTTOM, HEAD_Z)
    # Slips over the original bare thumb tang. Rods retain the shoe in use.
    shoe -= B(-6.9, 6.9, -40.0, -30.0, base.TANG_Z0 - .18, base.TANG_Z1 + .18)
    for x in AXES:
        # Primary bore sets position; the second bore floats across rod spacing.
        dx = .40 if x > 0 else 0
        hole = cyl(x-dx, GUIDE_Y, GRIP_BOTTOM-1, 2.13, 17)
        if dx:
            hole += cyl(x+dx, GUIDE_Y, GRIP_BOTTOM-1, 2.13, 17)
            hole += B(x-dx, x+dx, GUIDE_Y-2.13, GUIDE_Y+2.13, GRIP_BOTTOM-1, HEAD_Z+1)
        shoe -= hole
    return shoe


def retained_carriage():
    carriage = base.part_03_mag_carriage()
    pin_y = base.ADP_Y_MATED_BACK - base.ADP_T - .2 - 1.5
    pin_z = base.ADP_Z0 + 6
    # A removable cross-pin captures the large adapter behind its solid back.
    # The bottom cable opening and the window at the mating face remain clear.
    for side in (-1, 1):
        outer, inner = side * base.CAR_X, side * (base.ADP_W/2+.35)
        carriage += B(min(outer,inner),max(outer,inner),pin_y-3.2,pin_y+2, pin_z-3, pin_z+3)
    carriage -= base.cyl_x(-10,pin_y,pin_z,1.57,20)
    # Slip fit in one ear and a light press fit in the other.
    carriage += base.cyl_x(6.4,pin_y,pin_z,1.8,2.8)
    carriage -= base.cyl_x(6.3,pin_y,pin_z,1.47,3.1)
    carriage -= B(-5.85, 5.85, -2.65, -.5, base.PLUG_Z-7.9, base.PLUG_Z+7.9)
    pin = base.cyl_x(-9,pin_y,pin_z,1.50,18)
    # Rebuild the upper guide. The purchased sleeve supplies the running surface.
    carriage -= B(-10,10,-20,-4.8,72,86)
    carriage += B(-5.6,5.6,-14.6,-6.55,70.5,SHAFT_Z)
    carriage += B(-5.6,5.6,-17,-6.55,73.0,84)
    carriage += B(4.8,9.2,-14.4,-6.55,71.6,79.0)
    carriage -= B(5.25,10,-18,-5.9,73.48,76.52)
    carriage -= base.cyl_y(0,-17.2,SHAFT_Z,2.35,11)
    carriage -= base.cyl_y(0,-17.2,SHAFT_Z,4.03,10.20)
    carriage -= base.cyl_x(-6,-15.85,SHAFT_Z+3.35,.77,12)
    return carriage,pin


def tip_jaws():
    # Two jaws pinch the exposed non-contact band. Project reference outline
    # is an obround, 6.2 x 11 mm. Actual grip must be verified on the user's tip.
    z = base.PLUG_Z
    blank = B(-5.55,5.55,-2.35,-.15,z-7.55,z+7.55)
    blank += B(-15.4,15.4,-1.25,-.15,z-3.5,z+3.5)
    hardware = []
    for side in (-1,1):
        a,b = sorted((side*9.85,side*15.4))
        blank += B(a,b,-4.9,-.15,z-3.5,z+3.5)
        x,y = side*12.6,-2.55
        blank -= cyl(x,y,z-4,1.12,8)
        # Head and nut envelopes include the protruding end of an M2 x 10 screw.
        hardware.extend([cyl(x,y,z-6.5,.98,10), cyl(x,y,z+3.5,1.9,1.9),
                         cyl(x,y,z-5.1,2.30,1.6)])
    radius = 3.10
    end_offset = 5.50-radius
    inside = B(-radius,radius,-3,.1,z-end_offset,z+end_offset)
    for offset in (-end_offset,end_offset):
        inside += base.cyl_y(0,-3,z+offset,radius,3.1)
    blank -= inside
    top = blank & B(-16,16,-6,1,z+.22,z+8)
    bottom = blank & B(-16,16,-6,1,z-8,z-.22)
    return top,bottom,Compound(hardware)


def housing():
    body = base.part_01_test_housing()
    body -= B(-14.15,14.15,base.Y_FRONT_INNER-.1,base.Y_FRONT_WALL,
              base.PLATE_Z0-TRAVEL-.5,base.PLATE_Z1+.5)
    # Open-top tracks accept the jaw ears. Reinforced stop faces route
    # axial separation load into the housing on both sides of the adapter.
    z0, z1 = base.PLUG_Z-8.1, base.SLOT_TOP_Z+1
    body -= B(-5.9,5.9,-2.65,1,z0,z1)
    body -= B(-15.75,15.75,-1.55,1,z0,z1)
    for side in (-1,1):
        xmin,xmax = sorted((side*13.55,side*16.65))
        body += B(xmin,xmax,-7.4,-4.95,z0,base.SLOT_TOP_Z)
        xmin,xmax = sorted((side*9.55,side*15.75))
        body -= B(xmin,xmax,-5.15,1,z0,z1)
    body += B(-4.8,4.8,-5.85,-3.1,SHAFT_Z-4.5,SHAFT_Z+4.5)
    body -= base.cyl_y(0,-6.05,SHAFT_Z,2.08,SHAFT_START+25.1+6.05)
    return body


def make():
    OUT.mkdir(exist_ok=True)
    panel, shoe, shell = guide_panel(), guided_shoe(), housing()
    frame = Compound([base.part_04a_cam_plate_L(), base.part_04b_cam_plate_R(),
                      base.part_04c_press_bar_center()])
    carriage,adapter_pin = retained_carriage()
    shaft = base.cyl_y(0,SHAFT_START,SHAFT_Z,2,25)
    sleeve = base.cyl_y(0,-15,SHAFT_Z,4,8) - base.cyl_y(0,-15.1,SHAFT_Z,2.01,8.2)
    sleeve_pin = base.cyl_x(-5.5,-15.85,SHAFT_Z+3.35,.75,11)
    top,bottom,tip_bolts = tip_jaws()
    keeper = Compound([top,bottom,tip_bolts])
    pivot = Pos(0, base.SEESAW_PIV_Y, base.SEESAW_PIV_Z)
    down = pivot * Rot(base.SEESAW_DOWN_DEG, 0, 0) * pivot.inverse() * base.part_05_seesaw_chook()
    axes = Compound([cyl(x, GUIDE_Y, SEAT, 2, SHOULDER) for x in AXES])
    # Springs represented by their swept annuli at assembled free position.
    springs = Compound([cyl(x, GUIDE_Y, SEAT, 4, GRIP_BOTTOM-SEAT)
                        - cyl(x, GUIDE_Y, SEAT-.1, 2.5, GRIP_BOTTOM-SEAT+.2) for x in AXES])
    screws = Compound([axes, *[cyl(x, GUIDE_Y, HEAD_Z, 3.5, 3.5) for x in AXES],
                             *[cyl(x, GUIDE_Y, SEAT-5.5, 1.5, 5.5) for x in AXES]])
    for label, part, orient in [('10a_keeper_top',top,(0,0,0)), ('10b_keeper_bottom',bottom,(180,0,0)),
                                ('01_housing', shell, (0,0,0)), ('02_guide_panel', panel,(0,90,0)),
                                ('06_guided_shoe',shoe,(0,0,0)), ('03_retained_carriage',carriage,(180,0,0))]:
        assert part.is_valid and len(part.solids()) == 1, label
        target = OUT / (label + '.stl')
        export_stl(base.lay_flat_z0(part, *orient), str(target))
        mesh = trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split()) == 1, target

    def penetration(a,b):
        intersection = a & b
        return sum(s.volume for s in intersection.solids()) if intersection is not None else 0

    # Contact-free sweep for the guide retrofit; leave actual switch-on forces to bench testing.
    adapter = base.ref_240w_adapter_and_plug()
    assert abs(adapter.distance_to(adapter_pin)-.2) < .001
    assert penetration(Pos(Y=-.5)*adapter,adapter_pin) > .01
    assert abs(keeper.distance_to(shell)-.25)<.01
    assert penetration(Pos(Y=-.45)*keeper,shell) > .1
    # Full straight withdrawal with the connector retracted. Include horizontal guide rods.
    rods = shaft
    for i in range(40):
        lifted = Pos(Z=i*1.5)*keeper
        for fixed in (shell,rods,Pos(Y=-base.RETRACT_DIST)*carriage,Pos(Y=-base.RETRACT_DIST)*adapter):
            assert penetration(lifted,fixed)<.001, ("tip withdrawal",i)
    for idx in range(33):
        depth = TRAVEL * idx/32
        dz = Pos(Z=-depth)
        lift = base.wifi_z_for_seesaw(base.seesaw_angle_for_dz(-depth))-base.SLOT_FLOOR_Z
        for label, a, b in [('shaft/carriage',shaft,Pos(Y=-depth*base.CAM_SLOPE)*carriage),
                            ('shaft/bushing',shaft,Pos(Y=-depth*base.CAM_SLOPE)*sleeve),
                            ('shaft/retainer',shaft,Pos(Y=-depth*base.CAM_SLOPE)*sleeve_pin),
                            ('keeper/carriage',Pos(Z=lift)*keeper,Pos(Y=-depth*base.CAM_SLOPE)*carriage),
                            ('keeper/adapter',Pos(Z=lift)*keeper,Pos(Y=-depth*base.CAM_SLOPE)*adapter),
                            ('shoe/panel',dz*shoe,panel), ('shoe/axes',dz*shoe,axes),
                            ('frame/panel',dz*frame,panel), ('frame/shell',dz*frame,shell),
                            ('shoe/frame',dz*shoe,dz*frame),
                            ('carriage/frame',Pos(Y=-depth*base.CAM_SLOPE)*carriage,dz*frame),
                            ('carriage/panel',Pos(Y=-depth*base.CAM_SLOPE)*carriage,panel),
                            ('carriage/shell',Pos(Y=-depth*base.CAM_SLOPE)*carriage,shell)]:
            assert penetration(a,b) < .001, (depth,label)
    assert GRIP_BOTTOM - TRAVEL - SEAT > 7.8
    # With the hook frozen in its seated pose, remaining still is geometrically
    # impossible at full stroke. With the hook raised, the press foot touches it.
    assert penetration(Pos(Z=-9.4)*frame, down) < .001
    assert penetration(Pos(Z=-TRAVEL)*frame, down) > 10
    raised = base.part_05_seesaw_chook()
    assert (Pos(Z=-TRAVEL)*frame).distance_to(raised) < .03
    hardware = base.ref_metal_hardware(seesaw_rad=base.SEESAW_DOWN_RAD)
    hardware.pop("rods")
    device = Pos(Z=base.SLOT_FLOOR_Z)*base.ref_wifi_device()
    # Replace the old rectangular tip envelope with the nominal obround insert.
    z = base.PLUG_Z
    device -= B(-3.2,3.2,-4.5,base.CLR_Y,z-5.6,z+5.6)
    tip = B(-3.1,3.1,-3.5,.6,z-2.4,z+2.4)
    for offset in (-2.4,2.4):
        tip += base.cyl_y(0,-3.5,z+offset,3.1,4.1)
    device += tip
    assert penetration(device,keeper)<.001
    items = [('Horizontal shaft',shaft,'#9ea4aa'),('Bushing',sleeve,'#a67e3b'),
             ('Bushing stop pin',sleeve_pin,'#9ea4aa'),('Tip jaw upper',top,'#e28a37'),('Tip jaw lower',bottom,'#e28a37'),
             ('Tip jaw fasteners',tip_bolts,'#9ea4aa'),('Housing',shell,'#69767a'), ('Guide plate',panel,'#77868c'),
             ('Thumb shoe',shoe,'#4baea5'), ('Shoulder screws',screws,'#9ea4aa'),
             ('Spring envelopes',springs,'#d3ac55'), ('Press frame',frame,'#8977ab'),
             ('Carriage',carriage,'#398aab'), ('Lift lever',down,'#ce995d'),
             ('Clamp',base.part_08_clamp_slider(),'#4baea5'), ('Bottom cap',base.part_09_clamp_bottom_cap(),'#69767a'),
             ('Device reference',device,'#dddddd'),
             ('Adapter stop pin',adapter_pin,'#9ea4aa'),('Adapter reference',adapter,'#70828a')]
    items.extend((name,part,'#9ea4aa') for name,part in hardware.items())
    for name,part,color in items:
        part.label,part.color=name,Color(color)
    export_step(Compound(children=[part for _,part,_ in items]),str(OUT/'guided_slot.step'))
    replacements = [
        ("device", "WiFi 与子头参考外廓", "#d1d7da", False, device),
        ("shaft", "居中水平光轴", "#abb5bb", False, shaft),
        ("bush", "独立滑动轴套", "#b59555", False, sleeve),
        ("bushPin", "轴套挡销", "#abb5bb", False, sleeve_pin),
        ("keeper", "随设备升降的小子头夹和挡耳", "#d07724", False, keeper),
        ("housing", "加宽主壳", "#69767a", True, shell),
        ("front", "竖向导座前板", "#77868c", True, panel),
        ("carriage", "带挡销的磁头滑块", "#398aab", False, carriage),
        ("shoe", "直导向压帽", "#329888", False, shoe),
        ("shoulders", "两根肩螺钉", "#9ea4aa", False, screws),
        ("adapterPin", "大转接头挡销", "#bc8740", False, adapter_pin),
    ]
    display = dict(parts=[[*row[:-1], *mesh_payload(row[-1])] for row in replacements],
                   springs=[[[x, GUIDE_Y, SEAT], "z", GRIP_BOTTOM-SEAT, 3.65, .35,
                             f"returnSpring{i}", "竖直回位弹簧示意"] for i,x in enumerate(AXES)])
    path = OUT / "guide-data.js"
    path.write_text("window.GUIDED_SLOT=" + json.dumps(display,separators=(",",":")) + ";")
    print(f'6 printable solids; 33 sweep positions; lift contact at full stroke; compressed spring span {GRIP_BOTTOM-TRAVEL-SEAT:.2f} mm',flush=True)


if __name__ == '__main__':
    make()
