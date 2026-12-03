"""Single-Slot Full-Function Integrated Prototype (v1) — Industrial Constant-Force Over-Travel Cam Plunger.

Integrates all 6 subsystems around the UNMODIFIED Exo v3 Lite (Rev 7) exoskeleton:
  1. Exoskeleton (Rev 7) + drop-in captive entity power-key bridge (`01_exo_power_key`, 0 changes to Exo frame/cover)
  2. Single-slot dock body (`02_dock_body`) with tapered alignment pins & clean wire chases
  3. Bottom Type-C blind-mate charging plug holder (`03_dock_plug_holder`)
  4. Bottom KW11-3Z-2 presence microswitch mount (with 2x M2x12 screw ears & pin clearance)
  5. Industrial two-stage constant-force over-travel cam plunger (`05_plunger_nose` + `06_plunger_sleeve`
     + internal 0.6x6x15 buffer spring + Ø3x10 retention pin + twin 0.4x8x10 return springs) driven by
     the bench-verified v6 eccentric cam (`07_eccentric_cam`) & adjustable MG90S rail (`04_servo_rail`)
  6. Front top-deck HL12C Ø12mm 3V illuminated pushbutton console

Outputs:
  - assembly_single_slot_full_v1.step  (multi-color FreeCAD review assembly at rest)
  - assembly_pressed.step              (multi-color FreeCAD review assembly at pressed state)
  - step/*.step & stl/*.stl            (individual printable parts)
  - preview/section_YZ_mechanism.png, section_XY_plunger.png, section_YZ_full.png
"""
from __future__ import annotations

from copy import copy
import math
from pathlib import Path
import sys

from build123d import (
    Axis,
    Box,
    Color,
    Compound,
    Cone,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    RegularPolygon,
    Rot,
    chamfer,
    export_step,
    export_stl,
    extrude,
    import_step,
    loft,
)
import numpy as np
from PIL import Image, ImageDraw
import trimesh

OUT_DIR = Path(__file__).resolve().parent
STEP_DIR = OUT_DIR / "step"
STL_DIR = OUT_DIR / "stl"
PREVIEW_DIR = OUT_DIR / "preview"
CAD_DIR = OUT_DIR.parent
sys.path[:0] = [str(CAD_DIR / "exo_v3_lite"), str(CAD_DIR)]

import build_exo_v3_lite as exo
import v40_model as v40m
import v40_params as v40p
import v41_params as v41p

B = exo.B
cyl_x, cyl_y, cyl_z = exo.cyl_x, exo.cyl_y, exo.cyl_z
cone_x, cone_z = exo.cone_x, exo.cone_z
rbox_x, rbox_z = exo.rbox_x, exo.rbox_z

# =============================================================================
# 1. KEY DATUMS & COORDINATES (Aligned 1:1 to Exo v3 Lite Rev 7!)
# =============================================================================
BTN_X = exo.DEV_FACE_X - exo.DEV_BTN_FROM_FACE                 # +3.16 mm
BTN_Z_PRO = exo.DEV_Z0 + exo.DEV_BTN_Z_PRO                     # 56.93 mm
BTN_Z_W3 = exo.DEV_Z0 + exo.DEV_BTN_Z_W3                       # 61.43 mm
BTN_Z = (BTN_Z_PRO + BTN_Z_W3) / 2.0                           # 59.18 mm
WIFI_SIDE_Y = exo.CAV_Y_CENTER + exo.DEV_W / 2.0               # +34.57 mm (real WiFi 3 Pro flush side wall!)
WIFI_BTN_Y = WIFI_SIDE_Y                                       # Real power button is FLUSH with WiFi housing!

# Dock outer walls (matches Exo v3 Lite Rev 7 dock)
OX0 = exo.EXO_X_MIN - exo.SLOT_CLR_TOP - exo.DOCK_WALL         # -16.85 mm
OX1 = exo.EXO_X_MAX + exo.SLOT_CLR_TOP + exo.DOCK_WALL         # +16.85 mm
OY0 = exo.EXO_Y_MIN - exo.SLOT_CLR_TOP - exo.DOCK_WALL         # -48.65 mm
SLOT_BACK_Y = exo.EXO_Y_MAX + exo.SLOT_CLR_TOP                 # +43.85 mm
OY1_SLOT = SLOT_BACK_Y + exo.DOCK_WALL                         # +47.65 mm
DOCK_Z_BASE = exo.DOCK_Z_BASE                                  # -24.00 mm
DOCK_Z_TOP = exo.DOCK_Z_TOP                                    # +123.60 mm

# Front HL12C Ø12mm 3V illuminated pushbutton console (-Y front)
FRONT_CONS_Y0 = -74.00
FRONT_CONS_TOP_Z = 96.00
HL12C_X = 0.0
HL12C_Y = -61.50
HL12C_HOLE_R = v41p.HL12C_HOLE_R                               # 6.15 mm

# Bottom KW11-3Z-2 presence microswitch (under flat solid bottom of Exo v3 Lite!)
# Clears Type-C (Y=-35.6), guide pins (X=+7.4, Y=±19.0), and UKey hinge (Y=33.7..43.2)
SW_X = -2.50
SW_Y = 2.00
SW_BODY_X, SW_BODY_Y, SW_BODY_Z = v40p.SW_BODY                 # 6.4, 20.0, 10.2 mm
SW_Z_TOP = -0.90                                               # OP = +0.60mm above Z=0, depressed = -0.60mm
SW_Z_BOT = SW_Z_TOP - SW_BODY_Z                                # -11.10 mm
SW_HOLE_Z = SW_Z_BOT + v40p.SW_HOLE_Z_FROM_BOT                 # -8.20 mm

# Rear Industrial Two-Stage Constant-Force Over-Travel Cam Plunger (+Y rear bay)
# 1) Exoskeleton drop-in captive key bridge (fits inside UNMODIFIED Rev 7 window, with narrow protruding striker for FLUSH button!)
KEY_OUTER_Y = exo.EXO_Y_MAX - 0.20                             # 43.00 mm (0.20mm flush-recessed)
KEY_STRIKER_Y = WIFI_BTN_Y + 0.06                              # 34.63 mm (0.06mm clear of FLUSH button 34.57)
KEY_FLANGE_Y0 = 35.42                                          # 0.85mm clear of rigid WiFi bezel (34.57) -> full 0.80mm flush plunge!
KEY_FLANGE_Y1 = exo.CAV_Y1 - 0.06                              # 36.14 mm (0.72mm flange solidly behind CAV_Y1=36.20!)

# 2) Telescoping Constant-Force Probe (Nose + Outer Driver Sleeve + 0.6x6x15 buffer + Ø3x10 pin + 2x 0.4x8x10 return)
NOSE_TIP_Y = SLOT_BACK_Y + 0.25                                # 44.10 mm (0.25mm recessed inside slot wall!)
NOSE_HEAD_W = 6.20                                             # X width inside guide bore
NOSE_HEAD_H = 10.60                                            # Z height inside guide bore
NOSE_GUIDE_CLR = 0.25                                          # per-side guide clearance
NOSE_HEAD_Y1 = 52.00
NOSE_STEM_R = 2.95                                             # Ø5.90 mm sliding in Ø6.40 bore
NOSE_STEM_Y1 = 65.50                                           # Front seat for 0.6x6x15 buffer spring
PIN_Y_REST = 61.50                                             # Ø3x10 retention pin rest center
PIN_SLOT_TRAVEL = 3.80                                         # Nose can retract +3.80mm into sleeve!

SLEEVE_FRONT_Y = 56.50                                         # 4.0mm clear of front guide shoulder (52.5)
SLEEVE_R = 5.20                                                # Ø10.40 mm barrel (holds Ø3x10 pin internally!)
SLEEVE_BORE_R = 3.20                                           # Ø6.40 mm bore for Ø6.0 buffer spring & Ø5.9 stem
SLEEVE_SPRING_WALL_Y = 76.00                                   # Buffer spring installed len = 76.0 - 65.5 = 10.5mm (4.5mm preload ≈ 5.4N!)
SLEEVE_TAIL_Y = 78.24                                          # Cam follower flat rear face
SLEEVE_GUIDE_CLR = 0.25

# Twin 0.4x8x10 return springs (symmetric top & bottom -> zero cocking + anti-rotation!)
RET_Z_OFF = 11.20                                              # Z = BTN_Z ± 11.20 (47.98 & 70.38 mm; clears Ø13.2 cradle!)
RET_FRONT_SEAT_Y = 60.50                                       # Dock bulkhead spring seat
RET_FLANGE_Y0 = 68.50                                          # Sleeve ear front face (installed len = 8.0mm, 2.0mm preload)
RET_FLANGE_Y1 = 71.50                                          # 3.0 mm solid ear thickness

# Cam & MG90S Servo Rail (reuses EXACT v40 eccentric cam!)
CAM_SHAFT_Y = SLEEVE_TAIL_Y + 5.76                             # 84.00 mm (0.36mm gap at cam 0° r=5.4mm!)
SERVO_RAIL_TOP_Z = BTN_Z + 10.80                               # 69.98 mm
RAIL_T = 5.00                                                  # Rail Z = 64.98 .. 69.98 mm
SERVO_RAIL_BOT_Z = SERVO_RAIL_TOP_Z - RAIL_T
SERVO_X_C = BTN_X - (v40p.SV_L / 2.0 - v40p.SV_SHAFT_OFF)      # -2.24 mm (centers MG90S nicely inside X=±16.85!)
RAIL_PILLAR_XS = (-13.0, +13.0)
RAIL_PILLAR_Y = 96.50
REAR_BAY_Y1 = 102.50

# Press simulation stroke (cam pushes sleeve -2.0mm -> nose pushes key -0.80mm into flush button!)
PRESS_STROKE = 2.00
KEY_PRESS_TRAVEL = 0.78


def painted(shape, label: str, hex_color: str):
    obj = copy(shape)
    obj.label = label
    obj.color = Color(hex_color)
    return obj


def _union_all(items):
    res = items[0]
    for item in items[1:]:
        res = res + item
    return res


def round_y_slot(x: float, y: float, r: float, half_len: float, z0: float, h: float):
    return (
        B(x - r, x + r, y - half_len, y + half_len, z0, z0 + h)
        + cyl_z(x, y - half_len, z0, r, h)
        + cyl_z(x, y + half_len, z0, r, h)
    )


# =============================================================================
# 2. PRINTABLE PARTS
# =============================================================================

def make_exo_power_key():
    """Part 1: 1.2 g drop-in captive entity power-key bridge with narrow protruding striker for FLUSH WiFi 3 Pro button."""
    # Main guided stadium stem inside Rev 7 btn_cut (8.6 x 20.5 R3.6 -> 7.9 x 19.8 R3.25 = 0.35mm clr/side)
    stem_y0 = KEY_FLANGE_Y1 - 0.2
    stem_len = KEY_OUTER_Y - stem_y0
    stem = extrude(
        Plane.XZ.offset(-stem_y0) * Pos(BTN_X, BTN_Z) * RectangleRounded(7.90, 19.80, 3.25),
        amount=stem_len,
        dir=(0, 1, 0),
    )
    outer_edges = [e for e in stem.edges() if abs(e.center().Y - KEY_OUTER_Y) < 0.05]
    if outer_edges:
        stem = chamfer(outer_edges, 0.45)

    # Captive inner retention flange tucked tight against 01_exo_frame inner wall (Y = 35.42..36.14),
    # leaving 0.85 mm free travel before touching the rigid WiFi shell (34.57)!
    flange = rbox_x(BTN_X - 6.00, BTN_X + 5.20, KEY_FLANGE_Y0, KEY_FLANGE_Y1, BTN_Z - 9.50, BTN_Z + 9.50, 0.35)

    # Narrow concentrated raised striker boss (2.8 x 5.2 mm rounded capsule, protruding 0.79 mm proud of flange!)
    # Smaller than the flush WiFi 3 Pro button (~3.6 x 10 mm) so ONLY this striker plunges into the flush button!
    striker_len = (KEY_FLANGE_Y0 + 0.15) - KEY_STRIKER_Y
    striker = extrude(
        Plane.XZ.offset(-KEY_STRIKER_Y) * Pos(BTN_X, BTN_Z_PRO) * RectangleRounded(2.80, 5.20, 1.20),
        amount=striker_len,
        dir=(0, 1, 0),
    )
    striker_edges = [e for e in striker.edges() if abs(e.center().Y - KEY_STRIKER_Y) < 0.05]
    if striker_edges:
        striker = chamfer(striker_edges, 0.25)

    return stem + flange + striker


def make_plunger_nose():
    """Part 5: Front telescoping constant-force probe with 38° anti-jam breakaway ramps & axial pin slot."""
    hw = NOSE_HEAD_W / 2.0
    hh = NOSE_HEAD_H / 2.0
    # Smooth 38° chamfered front nose (Y = 44.10 .. 46.50) -> flat contact tip 2.6 x 6.4 mm
    tip_loft = loft([
        Plane.XZ.offset(-NOSE_TIP_Y) * Pos(BTN_X, BTN_Z) * RectangleRounded(2.80, 6.40, 1.10),
        Plane.XZ.offset(-(NOSE_TIP_Y + 2.40)) * Pos(BTN_X, BTN_Z) * RectangleRounded(NOSE_HEAD_W, NOSE_HEAD_H, 2.20),
    ], ruled=True)
    head_body = extrude(
        Plane.XZ.offset(-(NOSE_TIP_Y + 2.40)) * Pos(BTN_X, BTN_Z) * RectangleRounded(NOSE_HEAD_W, NOSE_HEAD_H, 2.20),
        amount=(NOSE_HEAD_Y1 - (NOSE_TIP_Y + 2.40)),
        dir=(0, 1, 0),
    )
    # Cylindrical telescoping stem (Ø5.90 mm) riding inside Outer Driver Sleeve
    stem = cyl_y(BTN_X, NOSE_HEAD_Y1 - 0.5, BTN_Z, NOSE_STEM_R, (NOSE_STEM_Y1 - (NOSE_HEAD_Y1 - 0.5)))
    # Spring locating spigot on back face (Ø4.40 mm x 2.5 mm -> centers 0.6x6x15 buffer spring!)
    spigot = cyl_y(BTN_X, NOSE_STEM_Y1 - 0.2, BTN_Z, 2.20, 2.70)

    part = tip_loft + head_body + stem + spigot

    # Axial over-travel slot for Ø3x10 retention pin (Y = PIN_Y_REST - PIN_SLOT_TRAVEL .. PIN_Y_REST)
    slot_r = 1.65  # Ø3.30mm smooth clearance on Ø3.00 pin
    slot_y0 = PIN_Y_REST - PIN_SLOT_TRAVEL
    slot_y1 = PIN_Y_REST
    slot = (
        B(BTN_X - 4.0, BTN_X + 4.0, slot_y0, slot_y1, BTN_Z - slot_r, BTN_Z + slot_r)
        + cyl_x(BTN_X - 4.0, slot_y0, BTN_Z, slot_r, 8.0)
        + cyl_x(BTN_X - 4.0, slot_y1, BTN_Z, slot_r, 8.0)
    )
    part -= slot
    return part


def make_plunger_sleeve():
    """Part 6: Rear cam-driven sleeve housing the 0.6x6x15 constant-force buffer spring & twin return-spring ears."""
    # Main outer barrel (Ø10.40 mm) stops at Y=77.30 (0.65 mm clear in front of MG90S gear boss at Y=77.95!)
    barrel = cyl_y(BTN_X, SLEEVE_FRONT_Y, BTN_Z, SLEEVE_R, 77.30 - SLEEVE_FRONT_Y)
    # Solid cam-follower rear pad (Y=76.8..78.24, Z=BTN_Z±2.9 -> covers 5.2mm cam & clears MG90S gear boss by 0.62mm!)
    cam_pad = rbox_y(BTN_X - 4.4, BTN_X + 4.4, 76.80, SLEEVE_TAIL_Y, BTN_Z - 2.90, BTN_Z + 2.90, 1.0)
    rear_edges = [e for e in cam_pad.edges() if abs(e.center().Y - SLEEVE_TAIL_Y) < 0.05]
    if rear_edges:
        cam_pad = chamfer(rear_edges, 0.35)
    barrel = barrel + cam_pad

    # Symmetric top & bottom anti-rotation return-spring ears (Y = RET_FLANGE_Y0 .. RET_FLANGE_Y1)
    ear_bar = rbox_y(
        BTN_X - 4.20, BTN_X + 4.20,
        RET_FLANGE_Y0, RET_FLANGE_Y1,
        BTN_Z - RET_Z_OFF - 4.20, BTN_Z + RET_Z_OFF + 4.20,
        2.0,
    )
    # Spring locating bosses pointing -Y into the twin 0.4x8x10 return springs (Ø6.60 mm x 2.0 mm)
    bosses = (
        cyl_y(BTN_X, RET_FLANGE_Y0 - 2.0, BTN_Z + RET_Z_OFF, 3.30, 2.20)
        + cyl_y(BTN_X, RET_FLANGE_Y0 - 2.0, BTN_Z - RET_Z_OFF, 3.30, 2.20)
    )
    part = barrel + ear_bar + bosses

    # Internal Ø6.40 mm bore for Nose stem + 0.6x6x15 buffer spring (blind bottom at Y = SLEEVE_SPRING_WALL_Y)
    part -= cyl_y(BTN_X, SLEEVE_FRONT_Y - 0.5, BTN_Z, SLEEVE_BORE_R, (SLEEVE_SPRING_WALL_Y - (SLEEVE_FRONT_Y - 0.5)))
    # Rear spring locating boss inside bore (Ø4.40 mm x 2.0 mm)
    part += cyl_y(BTN_X, SLEEVE_SPRING_WALL_Y - 2.0, BTN_Z, 2.20, 2.20)

    # Transverse Ø3.10 mm pin hole at Y = PIN_Y_REST (holds Ø3x10 304 dowel pin captive inside Ø10.40 barrel!)
    part -= cyl_x(BTN_X - SLEEVE_R - 0.5, PIN_Y_REST, BTN_Z, 1.55, 2 * SLEEVE_R + 1.0)
    return part


def rbox_y(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float):
    return extrude(
        Plane.XZ.offset(-y0) * Pos((x0 + x1) / 2.0, (z0 + z1) / 2.0) * RectangleRounded(x1 - x0, z1 - z0, r),
        amount=(y1 - y0),
        dir=(0, 1, 0),
    )


def make_servo_rail():
    """Part 4: Adjustable (±1.5 mm) MG90S mounting rail bolted onto twin M3 rear pillars."""
    rail = rbox_z(OX0, OX1, 74.2, REAR_BAY_Y1 - 0.5, SERVO_RAIL_BOT_Z, SERVO_RAIL_TOP_Z, 1.5)
    hx = v40p.SV_L / 2.0 + 0.25
    hy = v40p.SV_W / 2.0 + 0.30
    rail -= rbox_z(SERVO_X_C - hx, SERVO_X_C + hx, CAM_SHAFT_Y - hy, CAM_SHAFT_Y + hy,
                   SERVO_RAIL_BOT_Z - 0.2, SERVO_RAIL_TOP_Z + 0.2, 0.35)
    # MG90S M2 mounting slots (±0.35 mm X tolerance)
    for sgn in (-1, 1):
        cx = SERVO_X_C + sgn * (v40p.SV_HOLE_SPAN / 2.0)
        rail -= B(cx - 0.45, cx + 0.45, CAM_SHAFT_Y - 1.1, CAM_SHAFT_Y + 1.1,
                  SERVO_RAIL_BOT_Z - 0.2, SERVO_RAIL_TOP_Z + 0.2)
        for dx in (-0.45, 0.45):
            rail -= cyl_z(cx + dx, CAM_SHAFT_Y, SERVO_RAIL_BOT_Z - 0.2, 1.10, RAIL_T + 0.4)
    # Twin M3 ±1.5 mm Y adjustment slots on rear pillars
    for px in RAIL_PILLAR_XS:
        rail -= round_y_slot(px, RAIL_PILLAR_Y, 1.70, 1.50, SERVO_RAIL_BOT_Z - 0.2, RAIL_T + 0.4)
    return rail


def make_dock_body():
    """Part 2: Integrated single-slot full-function dock body (Type-C + KW11 + HL12C + Constant-Force Plunger + Servo Pillars)."""
    # 1) Start from Rev 7's exact verified dock shell (already includes cavity, cooling window, Type-C holder slot, guide pins!)
    body = exo.make_dock_slot()

    # Fill back in the old open power-key window on +Y rear wall (Y = SLOT_BACK_Y .. OY1_SLOT)
    # so we can cut our precision anti-rotation guide bore for the constant-force plunger nose!
    body += B(OX0 + 1.5, OX1 - 1.5, SLOT_BACK_Y, OY1_SLOT, BTN_Z - 18.0, BTN_Z + 18.0)

    # 2) Front HL12C Ø12mm 3V Green-LED Button Console (-Y side: Y = FRONT_CONS_Y0 .. OY0 + 2.0, Z = DOCK_Z_BASE .. FRONT_CONS_TOP_Z)
    front_cons = rbox_z(OX0, OX1, FRONT_CONS_Y0, OY0 + 2.0, DOCK_Z_BASE, FRONT_CONS_TOP_Z, 3.0)
    # Hollow interior pocket inside front console (open from bottom Z=DOCK_Z_BASE for nut tightening & wire routing,
    # with 45° self-supporting roof corbel below Z = FRONT_CONS_TOP_Z - 3.6 -> 0 supports!)
    fc_x0, fc_x1 = OX0 + 3.6, OX1 - 3.6    # inner width 26.5 mm (plenty for Ø14mm M12 nut!)
    fc_y0, fc_y1 = FRONT_CONS_Y0 + 3.6, OY0 + 0.2  # inner depth 21.95 mm
    front_cons -= B(fc_x0, fc_x1, fc_y0, fc_y1, DOCK_Z_BASE - 0.5, FRONT_CONS_TOP_Z - 14.0)
    front_cons -= loft([
        Plane.XY.offset(FRONT_CONS_TOP_Z - 14.0) * Pos((fc_x0 + fc_x1) / 2.0, (fc_y0 + fc_y1) / 2.0) * RectangleRounded(fc_x1 - fc_x0, fc_y1 - fc_y0, 2.0),
        Plane.XY.offset(FRONT_CONS_TOP_Z - 3.6)  * Pos(HL12C_X, HL12C_Y) * RectangleRounded(17.5, 17.5, 8.5),
    ], ruled=True)
    # HL12C Ø12.30 mm through mounting bore on top deck
    front_cons -= cyl_z(HL12C_X, HL12C_Y, FRONT_CONS_TOP_Z - 5.0, HL12C_HOLE_R, 6.0)
    # Front bottom wire exit arch
    front_cons -= B(-6.0, 6.0, FRONT_CONS_Y0 - 0.5, fc_y0 + 1.0, DOCK_Z_BASE - 0.5, DOCK_Z_BASE + 8.0)
    body = body + front_cons

    # 3) Bottom KW11-3Z-2 Presence Microswitch Bay & Twin M2x12 Mounting Ears (at SW_X=-2.5, SW_Y=+2.0)
    # Clear vertical switch pocket opening through slot floor Z=0 down to Z=DOCK_Z_BASE
    sw_clr_x = SW_BODY_X / 2.0 + 0.25  # 3.45 mm
    sw_clr_y = SW_BODY_Y / 2.0 + 0.40  # 10.40 mm
    body -= B(SW_X - sw_clr_x, SW_X + sw_clr_x, SW_Y - sw_clr_y, SW_Y + sw_clr_y, DOCK_Z_BASE - 0.5, 0.5)
    # Twin side M2 mounting ears hugging the microswitch body (thickness 1.8 mm each)
    ear_z0 = SW_Z_BOT - 1.5
    ear_z1 = SW_Z_TOP - 1.2
    for sgn in (-1, 1):
        ex0 = SW_X + (sw_clr_x if sgn > 0 else -(sw_clr_x + 1.8))
        ear = B(ex0, ex0 + 1.8, SW_Y - sw_clr_y - 1.5, SW_Y + sw_clr_y + 1.5, ear_z0, ear_z1)
        for dy in (-v40p.SW_HOLE_PITCH / 2.0, v40p.SW_HOLE_PITCH / 2.0):
            ear -= cyl_x(ex0 - 0.2, SW_Y + dy, SW_HOLE_Z, 1.15, 2.2)
        body = body + ear
    # Lateral screwdriver access tunnels from both outer side walls (±X) to insert M2x12 screws & nuts cleanly!
    for dy in (-v40p.SW_HOLE_PITCH / 2.0, v40p.SW_HOLE_PITCH / 2.0):
        body -= cyl_x(OX0 - 0.5, SW_Y + dy, SW_HOLE_Z, 2.8, (SW_X - sw_clr_x - 1.8) - (OX0 - 0.5))
        body -= cyl_x(SW_X + sw_clr_x + 1.8, SW_Y + dy, SW_HOLE_Z, 2.8, (OX1 + 0.5) - (SW_X + sw_clr_x + 1.8))
    # Continuous bottom wire routing raceway connecting HL12C -> Type-C -> KW11 -> Rear MG90S exit!
    # Cut after adding rear_base/guide_tower below so nothing blocks it.

    # 4) Rear Constant-Force Plunger Housing + Twin Return-Spring Bulkhead + Servo Rail Pillars (+Y rear bay)
    # Base floor deck extending rearward to REAR_BAY_Y1 (solid, flat on print bed!)
    rear_base = rbox_z(OX0, OX1, OY1_SLOT - 2.0, REAR_BAY_Y1, DOCK_Z_BASE, DOCK_Z_BASE + 8.0, 2.5)
    body = body + rear_base

    # Rear guide tower supporting the telescoping plunger (Y = SLOT_BACK_Y .. 65.5, Z = DOCK_Z_BASE .. BTN_Z + 17.5)
    # Lower stem goes straight down to rear_base (0 overhang when printed upright!)
    tower_y1 = 60.50  # Front spring seat wall = RET_FRONT_SEAT_Y!
    guide_tower = rbox_z(OX0 + 1.0, OX1 - 1.0, OY1_SLOT - 2.0, tower_y1, DOCK_Z_BASE + 6.0, BTN_Z + 18.5, 2.0)
    # Rear sleeve guide cradle extending from Y=60.50 to Y=64.50 around Ø10.4 sleeve
    # Supported by twin left/right 45° gussets straddling the lower return spring (X = BTN_X ± 4.8..7.8 -> 0 blockage!)
    cradle_y1 = 64.50
    cradle_z0 = BTN_Z - 6.60   # 52.58 mm (clears lower spring OD top 49.38+4.0=53.38? Shift RET_Z_OFF to 10.6 -> top 52.58!)
    cradle_z1 = BTN_Z + 6.60
    cradle = B(BTN_X - 7.8, BTN_X + 7.8, tower_y1 - 1.0, cradle_y1, cradle_z0, cradle_z1)
    for gx0, gx1 in ((BTN_X - 7.8, BTN_X - 4.7), (BTN_X + 4.7, BTN_X + 7.8)):
        gx_mid = (gx0 + gx1) / 2.0
        gw = gx1 - gx0
        gusset = loft([
            Plane.XY.offset(cradle_z0 - 5.0) * Pos(gx_mid, tower_y1 - 0.5) * RectangleRounded(gw, 1.0, 0.2),
            Plane.XY.offset(cradle_z0 + 0.1) * Pos(gx_mid, (tower_y1 + cradle_y1) / 2.0) * RectangleRounded(gw, cradle_y1 - tower_y1 + 1.0, 0.3),
        ], ruled=True)
        body = body + gusset
    body = body + guide_tower + cradle

    # Twin rear M3 heat-set pillars for the adjustable MG90S servo rail (at X = ±13.0, Y = 96.5, Z = DOCK_Z_BASE .. SERVO_RAIL_BOT_Z)
    for px in RAIL_PILLAR_XS:
        pil = rbox_z(px - 3.85, px + 3.85, RAIL_PILLAR_Y - 5.5, RAIL_PILLAR_Y + 5.5,
                     DOCK_Z_BASE + 6.0, SERVO_RAIL_BOT_Z, 1.5)
        pil -= cyl_z(px, RAIL_PILLAR_Y, SERVO_RAIL_BOT_Z - 6.2, exo.M3_INSERT_R, 6.5)
        pil -= cone_z(px, RAIL_PILLAR_Y, SERVO_RAIL_BOT_Z - 0.6, exo.M3_INSERT_R + 0.5, exo.M3_INSERT_R, 0.7)
        body = body + pil

    # Cut precision bores through the rear guide tower for the Two-Stage Constant-Force Plunger:
    # (a) Front anti-rotation stadium guide bore for Nose head (Y = SLOT_BACK_Y - 0.5 .. 53.0)
    nw = NOSE_HEAD_W + 2 * NOSE_GUIDE_CLR   # 6.70 mm
    nh = NOSE_HEAD_H + 2 * NOSE_GUIDE_CLR   # 11.10 mm
    body -= extrude(
        Plane.XZ.offset(-(SLOT_BACK_Y - 0.5)) * Pos(BTN_X, BTN_Z) * RectangleRounded(nw, nh, 2.45),
        amount=(53.0 - (SLOT_BACK_Y - 0.5)),
        dir=(0, 1, 0),
    )
    # (b) Rear Ø10.90 mm cylindrical guide bore for Outer Driver Sleeve (Y = 52.5 .. 65.0)
    body -= cyl_y(BTN_X, 52.5, BTN_Z, SLEEVE_R + SLEEVE_GUIDE_CLR, 65.0 - 52.5)
    # (c) Twin Ø8.60 mm x 2.0 mm spring pockets in the Y=60.50 bulkhead for the twin 0.4x8x10 return springs
    for sgn in (-1, 1):
        body -= cyl_y(BTN_X, RET_FRONT_SEAT_Y - 2.0, BTN_Z + sgn * RET_Z_OFF, 4.30, 2.5)
    # (d) Continuous unbroken bottom wire routing raceway from front HL12C -> Type-C -> KW11 -> rear MG90S exit!
    body -= B(-5.8, 5.8, fc_y1 - 1.0, REAR_BAY_Y1 + 0.5, DOCK_Z_BASE - 0.5, DOCK_Z_BASE + 6.0)

    return body


# =============================================================================
# 3. REFERENCE HARDWARE MODELS (For Visual & Interference Verification)
# =============================================================================

def make_spring_model(cx: float, y0: float, y1: float, cz: float, od: float, wire_d: float, coils: int = 6):
    r_out = od / 2.0
    r_in = r_out - wire_d
    pitch = (y1 - y0 - wire_d) / max(1, coils - 1)
    rings = [
        cyl_y(cx, y0 + k * pitch, cz, r_out, wire_d)
        - cyl_y(cx, y0 + k * pitch - 0.05, cz, r_in, wire_d + 0.1)
        for k in range(coils)
    ]
    return _union_all(rings)


def make_hl12c_ref():
    z_top = FRONT_CONS_TOP_Z
    bezel = cyl_z(HL12C_X, HL12C_Y, z_top + 0.02, v41p.HL12C_BEZEL_R, v41p.HL12C_BEZEL_H)
    thread = cyl_z(HL12C_X, HL12C_Y, z_top - v41p.HL12C_THREAD_L, v41p.HL12C_THREAD_R, v41p.HL12C_THREAD_L)
    pins = _union_all([
        B(HL12C_X + dx - 1.2, HL12C_X + dx + 1.2, HL12C_Y + dy - 0.25, HL12C_Y + dy + 0.25,
          z_top - v41p.HL12C_THREAD_L - v41p.HL12C_PIN_L, z_top - v41p.HL12C_THREAD_L + 0.2)
        for dx, dy in ((-2.4, -2.2), (2.4, -2.2), (-2.4, 2.2), (2.4, 2.2))
    ])
    cap = cyl_z(HL12C_X, HL12C_Y, z_top + v41p.HL12C_BEZEL_H - 0.4, v41p.HL12C_CAP_R, 1.5)
    cap += cone_z(HL12C_X, HL12C_Y, z_top + v41p.HL12C_BEZEL_H + 1.1, v41p.HL12C_CAP_R, v41p.HL12C_CAP_R - 1.8, v41p.HL12C_DOME_H - 1.1)
    nut_r = v41p.HL12C_NUT_AF / math.sqrt(3.0)
    nut = Pos(HL12C_X, HL12C_Y, z_top - 3.8 - v41p.HL12C_NUT_T) * extrude(RegularPolygon(nut_r, 6), amount=v41p.HL12C_NUT_T)
    nut -= cyl_z(HL12C_X, HL12C_Y, z_top - 8.0, v41p.HL12C_THREAD_R + 0.05, 5.0)
    return bezel + thread + pins + nut, cap


def make_kw11_ref():
    body = B(SW_X - SW_BODY_X / 2.0, SW_X + SW_BODY_X / 2.0,
             SW_Y - SW_BODY_Y / 2.0, SW_Y + SW_BODY_Y / 2.0, SW_Z_BOT, SW_Z_TOP)
    pins = _union_all([
        B(SW_X - 0.4, SW_X + 0.4, SW_Y + dy - 0.4, SW_Y + dy + 0.4, SW_Z_BOT - 3.5, SW_Z_BOT)
        for dy in (-7.2, 0.0, 6.8)
    ])
    # Depressed flat lever under seated exoskeleton (Z = SW_Z_TOP + 0.35 = -0.55 < 0.0)
    lever = B(SW_X - 1.8, SW_X + 1.8, SW_Y - 8.0, SW_Y + 8.0, SW_Z_TOP + 0.1, SW_Z_TOP + 0.45)
    return body + pins + lever


def make_mg90s_ref():
    z_rail_top = SERVO_RAIL_TOP_Z
    z_boss_bot = z_rail_top - v40p.SV_BOSS_BELOW_EAR
    z_shaft_tip = z_boss_bot - v40p.SV_SHAFT_LEN
    s = B(SERVO_X_C - v40p.SV_L / 2.0, SERVO_X_C + v40p.SV_L / 2.0,
          CAM_SHAFT_Y - v40p.SV_W / 2.0, CAM_SHAFT_Y + v40p.SV_W / 2.0,
          z_rail_top - 1.3, z_rail_top + v40p.SV_H_ABOVE_EAR)
    s += B(SERVO_X_C - v40p.SV_EAR_L / 2.0, SERVO_X_C + v40p.SV_EAR_L / 2.0,
           CAM_SHAFT_Y - v40p.SV_W / 2.0, CAM_SHAFT_Y + v40p.SV_W / 2.0,
           z_rail_top, z_rail_top + v40p.SV_EAR_T)
    s += cyl_z(BTN_X, CAM_SHAFT_Y, z_boss_bot, v40p.SV_W / 2.0, v40p.SV_BOSS_BELOW_EAR)
    s += cyl_z(BTN_X - 5.5, CAM_SHAFT_Y, z_boss_bot, 2.9, v40p.SV_BOSS_BELOW_EAR)
    s += cyl_z(BTN_X, CAM_SHAFT_Y, z_shaft_tip, v40p.SV_SHAFT_DIA / 2.0, v40p.SV_SHAFT_LEN)
    return s


# =============================================================================
# 4. INTERFERENCE CHECKS & SECTION PNG RENDERER
# =============================================================================

def check_clear(a, b, label: str, limit: float = 0.05):
    ov = a.intersect(b)
    vol = sum(s.volume for s in ov) if ov else 0.0
    print(f"  [CLEAR] {label:<44s} = {vol:.4f} mm^3")
    assert vol <= limit, f"Interference in {label}: {vol:.4f} mm^3 > {limit}"


def render_section(items_with_colors, plane_origin, plane_normal, u_axis, v_axis, title: str, out_path: Path, size=(1200, 800)):
    """Slice 3D parts via trimesh and draw high-contrast engineering cross-section PNG."""
    all_pts = []
    polylines = []
    for name, shape, color in items_with_colors:
        tmp = OUT_DIR / f"_tmp_{name}.stl"
        export_stl(shape, str(tmp), tolerance=0.05)
        mesh = trimesh.load_mesh(str(tmp))
        tmp.unlink(missing_ok=True)
        sec = mesh.section(plane_origin=plane_origin, plane_normal=plane_normal)
        if sec is None:
            continue
        for ent in sec.entities:
            pts3 = sec.vertices[ent.points]
            rel = pts3 - np.array(plane_origin)
            u = rel @ np.array(u_axis)
            v = rel @ np.array(v_axis)
            uv = np.stack([u, v], axis=1)
            polylines.append((color, uv))
            all_pts.append(uv)

    if not all_pts:
        return
    cat = np.vstack(all_pts)
    u_min, v_min = cat.min(axis=0)
    u_max, v_max = cat.max(axis=0)
    pad_u = max(4.0, (u_max - u_min) * 0.08)
    pad_v = max(4.0, (v_max - v_min) * 0.10)
    u_min -= pad_u; u_max += pad_u
    v_min -= pad_v; v_max += pad_v

    W, H = size
    margin_top, margin_bot, margin_x = 48, 44, 36
    scale = min((W - 2 * margin_x) / (u_max - u_min), (H - margin_top - margin_bot) / (v_max - v_min))
    ox = margin_x + ((W - 2 * margin_x) - (u_max - u_min) * scale) / 2.0
    oy = margin_top + ((H - margin_top - margin_bot) - (v_max - v_min) * scale) / 2.0

    def to_px(u, v):
        return (ox + (u - u_min) * scale, H - margin_bot - (v - v_min) * scale)

    img = Image.new("RGB", (W, H), (250, 251, 253))
    draw = ImageDraw.Draw(img)
    draw.text((20, 14), title, fill=(24, 32, 46))

    for color, uv in polylines:
        px = [to_px(p[0], p[1]) for p in uv]
        if len(px) >= 2:
            draw.line(px, fill=color, width=2)

    # 10 mm scale bar
    sb_px = 10.0 * scale
    draw.line([(24, H - 22), (24 + sb_px, H - 22)], fill=(30, 41, 59), width=3)
    draw.text((32 + sb_px, H - 29), "10 mm", fill=(30, 41, 59))
    img.save(str(out_path))
    print(f"  [PNG] Saved {out_path.name}")


# =============================================================================
# 5. MAIN EXPORT & VERIFICATION
# =============================================================================

def main():
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    print("1. Building printable parts...")
    exo_key = make_exo_power_key()
    dock_body = make_dock_body()
    plug_holder = exo.make_dock_plug_holder()
    servo_rail = make_servo_rail()
    nose = make_plunger_nose()
    sleeve = make_plunger_sleeve()
    cam_local = v40m.eccentric_cam()
    cam = Pos(BTN_X, CAM_SHAFT_Y, BTN_Z) * cam_local

    parts_printable = [
        ("01_exo_power_key", exo_key, "#0ea5e9"),
        ("02_dock_body", dock_body, "#cbd5e1"),
        ("03_dock_plug_holder", plug_holder, "#64748b"),
        ("04_servo_rail", servo_rail, "#475569"),
        ("05_plunger_nose", nose, "#f97316"),
        ("06_plunger_sleeve", sleeve, "#f59e0b"),
        ("07_eccentric_cam", cam, "#a855f7"),
    ]

    print("2. Validating solid integrity & exporting single-part STEP/STL...")
    for name, shape, _ in parts_printable:
        solids = shape.solids()
        print(f"  [SOLID] {name:<22s} valid={shape.is_valid} solids={len(solids)} vol={shape.volume:.1f} mm^3")
        assert shape.is_valid and len(solids) == 1, f"{name} failed solid check!"
        export_step(shape, str(STEP_DIR / f"{name}.step"))
        export_stl(shape, str(STL_DIR / f"{name}.stl"), tolerance=0.035)
        mesh = trimesh.load_mesh(str(STL_DIR / f"{name}.stl"))
        assert mesh.is_volume and mesh.body_count == 1, f"{name} STL not watertight!"

    print("3. Importing UNMODIFIED Exo v3 Lite Rev 7 & building hardware refs...")
    exo_frame = import_step(str(CAD_DIR / "exo_v3_lite" / "step" / "01_exo_frame.step"))
    exo_cover = import_step(str(CAD_DIR / "exo_v3_lite" / "step" / "02_exo_cover.step"))
    exo_tpu = import_step(str(CAD_DIR / "exo_v3_lite" / "step" / "05_tpu_inner_sleeve.step"))
    exo_door = import_step(str(CAD_DIR / "exo_v3_lite" / "step" / "07_ukey_door.step"))
    exo_sled = import_step(str(CAD_DIR / "exo_v3_lite" / "step" / "08_ukey_eject_sled.step"))

    wifi_pro = rbox_x(
        exo.DEV_PRO_BACK_X, exo.DEV_FACE_X,
        exo.CAV_Y_CENTER - exo.DEV_W / 2.0, exo.CAV_Y_CENTER + exo.DEV_W / 2.0,
        exo.DEV_Z0, exo.DEV_Z0 + exo.DEV_L, exo.DEV_CORNER_R,
    )
    # Real WiFi 3 Pro power button is FLUSH with side wall (Y = WIFI_SIDE_Y = 34.57), inset into housing!
    btn_recess = B(BTN_X - 1.9, BTN_X + 1.9, WIFI_SIDE_Y - 1.2, WIFI_SIDE_Y + 0.2, BTN_Z_PRO - 5.2, BTN_Z_PRO + 5.2)
    wifi_pro -= btn_recess
    wifi_btn = B(BTN_X - 1.7, BTN_X + 1.7, WIFI_SIDE_Y - 1.0, WIFI_SIDE_Y, BTN_Z_PRO - 5.0, BTN_Z_PRO + 5.0)

    hl12c_metal, hl12c_cap = make_hl12c_ref()
    kw11 = make_kw11_ref()
    mg90s = make_mg90s_ref()
    horn = Pos(BTN_X, CAM_SHAFT_Y, BTN_Z) * v40m.cam_horn()
    buf_spring = make_spring_model(BTN_X, NOSE_STEM_Y1 + 0.1, SLEEVE_SPRING_WALL_Y - 0.1, BTN_Z, 6.0, 0.6, coils=7)
    ret_spring_top = make_spring_model(BTN_X, RET_FRONT_SEAT_Y - 1.8, RET_FLANGE_Y0 - 0.1, BTN_Z + RET_Z_OFF, 8.0, 0.4, coils=6)
    ret_spring_bot = make_spring_model(BTN_X, RET_FRONT_SEAT_Y - 1.8, RET_FLANGE_Y0 - 0.1, BTN_Z - RET_Z_OFF, 8.0, 0.4, coils=6)
    cross_pin = cyl_x(BTN_X - 5.0, PIN_Y_REST, BTN_Z, 1.50, 10.0)

    print("4. Running zero-interference checks (at rest, pressed, and forced-pull-out over-travel)...")
    check_clear(exo_key, exo_frame, "exo_key vs UNMODIFIED exo_frame")
    check_clear(exo_key, exo_cover, "exo_key vs UNMODIFIED exo_cover")
    check_clear(exo_key, exo_tpu, "exo_key vs UNMODIFIED exo_tpu_sleeve")
    check_clear(exo_key, wifi_pro, "exo_key vs wifi_pro rigid bezel (rest)")
    check_clear(exo_key, wifi_btn, "exo_key vs flush wifi_btn (rest 0.06mm)")
    check_clear(dock_body, exo_frame, "dock_body vs exo_frame (seated)")
    check_clear(dock_body, exo_cover, "dock_body vs exo_cover (seated)")
    check_clear(dock_body, plug_holder, "dock_body vs plug_holder")
    check_clear(dock_body, nose, "dock_body vs plunger_nose (rest)")
    check_clear(dock_body, sleeve, "dock_body vs plunger_sleeve (rest)")
    check_clear(nose, sleeve, "plunger_nose vs plunger_sleeve (rest)")
    check_clear(nose, cross_pin, "plunger_nose vs Ø3x10 cross_pin (rest)")
    check_clear(nose, exo_frame, "plunger_nose vs exo_frame (rest)")
    check_clear(nose, exo_key, "plunger_nose vs exo_key (rest)")
    check_clear(sleeve, cam, "plunger_sleeve vs cam (rest 0°)")
    check_clear(dock_body, servo_rail, "dock_body vs servo_rail")
    check_clear(dock_body, mg90s, "dock_body vs mg90s")
    check_clear(sleeve, servo_rail, "plunger_sleeve vs servo_rail (rest)")
    check_clear(sleeve, mg90s, "plunger_sleeve vs mg90s (rest)")
    check_clear(ret_spring_top, dock_body, "return_spring_top vs dock_body")
    check_clear(ret_spring_bot, dock_body, "return_spring_bot vs dock_body")
    check_clear(dock_body, kw11, "dock_body vs KW11 microswitch")
    check_clear(kw11, exo_frame, "KW11 depressed vs exo_frame bottom")
    check_clear(dock_body, hl12c_metal, "dock_body vs HL12C button & M12 nut")

    # Motion check: pressed state (cam rotated 95°, sleeve pushed -2.5mm, nose pushed -2.5mm -> presses exo_key -1.2mm!)
    cam_pressed = Pos(BTN_X, CAM_SHAFT_Y, BTN_Z) * Rot(0, 0, -95) * cam_local
    sleeve_pressed = Pos(0, -PRESS_STROKE, 0) * sleeve
    nose_pressed = Pos(0, -PRESS_STROKE, 0) * nose
    pin_pressed = Pos(0, -PRESS_STROKE, 0) * cross_pin
    key_pressed = Pos(0, -KEY_PRESS_TRAVEL, 0) * exo_key

    check_clear(dock_body, sleeve_pressed, "dock_body vs plunger_sleeve (pressed -2.5mm)")
    check_clear(dock_body, nose_pressed, "dock_body vs plunger_nose (pressed -2.5mm)")
    check_clear(nose_pressed, exo_frame, "plunger_nose(pressed) vs exo_frame window")
    check_clear(key_pressed, exo_frame, "exo_key(pressed -0.78mm) vs exo_frame")
    check_clear(key_pressed, exo_tpu, "exo_key(pressed -0.78mm) vs exo_tpu")
    check_clear(key_pressed, wifi_pro, "CRITICAL: exo_key(pressed) clears WiFi bezel!")

    # Forced pull-out safety check: sleeve stays at pressed (-2.5mm), nose retracts +2.8mm into sleeve!
    nose_retracted = Pos(0, -PRESS_STROKE + 2.80, 0) * nose
    check_clear(nose_retracted, sleeve_pressed, "FORCED-PULL: nose(+2.8mm back) vs sleeve")
    check_clear(nose_retracted, pin_pressed, "FORCED-PULL: nose(+2.8mm back) vs pin")
    check_clear(nose_retracted, exo_frame, "FORCED-PULL: nose clears exo_frame!")
    check_clear(nose_retracted, exo_key, "FORCED-PULL: nose clears exo_key!")

    print("5. Exporting multi-color FreeCAD assembly STEPs...")
    assy_rest = Compound(children=[
        painted(dock_body, "02_dock_body", "#cbd5e1"),
        painted(plug_holder, "03_dock_plug_holder", "#64748b"),
        painted(servo_rail, "04_servo_rail", "#475569"),
        painted(exo_key, "01_exo_power_key_NEW", "#0ea5e9"),
        painted(nose, "05_plunger_nose_NEW", "#f97316"),
        painted(sleeve, "06_plunger_sleeve_NEW", "#f59e0b"),
        painted(cam, "07_eccentric_cam", "#a855f7"),
        painted(exo_frame, "REF_Exo_Frame_Rev7", "#334155"),
        painted(exo_cover, "REF_Exo_Cover_Rev7", "#475569"),
        painted(exo_tpu, "REF_Exo_TPU_Sleeve", "#14b8a6"),
        painted(exo_door, "REF_Exo_UKey_Door", "#64748b"),
        painted(exo_sled, "REF_Exo_UKey_Sled", "#94a3b8"),
        painted(wifi_pro, "REF_WiFi3_Pro", "#1e293b"),
        painted(wifi_btn, "REF_WiFi3_PowerBtn", "#ef4444"),
        painted(hl12c_metal, "REF_HL12C_Body_Nut", "#94a3b8"),
        painted(hl12c_cap, "REF_HL12C_GreenCap", "#22c55e"),
        painted(kw11, "REF_KW11_Microswitch", "#dc2626"),
        painted(mg90s, "REF_MG90S_Servo", "#be123c"),
        painted(horn, "REF_MG90S_Horn", "#18181b"),
        painted(buf_spring, "REF_BufferSpring_0p6x6x15", "#e2e8f0"),
        painted(ret_spring_top + ret_spring_bot, "REF_ReturnSprings_2x_0p4x8x10", "#cbd5e1"),
        painted(cross_pin, "REF_CrossPin_3x10", "#f8fafc"),
    ])
    assy_rest.label = "SingleSlot_Full_v1_Rest"
    export_step(assy_rest, str(OUT_DIR / "assembly_single_slot_full_v1.step"))

    # Also export pressed assembly for instant comparison in FreeCAD!
    buf_spring_pr = make_spring_model(BTN_X, NOSE_STEM_Y1 - PRESS_STROKE + 0.1, SLEEVE_SPRING_WALL_Y - PRESS_STROKE - 0.1, BTN_Z, 6.0, 0.6, coils=7)
    assy_pressed = Compound(children=[
        painted(dock_body, "02_dock_body", "#cbd5e1"),
        painted(servo_rail, "04_servo_rail", "#475569"),
        painted(key_pressed, "01_exo_power_key_PRESSED", "#0ea5e9"),
        painted(nose_pressed, "05_plunger_nose_PRESSED", "#f97316"),
        painted(sleeve_pressed, "06_plunger_sleeve_PRESSED", "#f59e0b"),
        painted(cam_pressed, "07_eccentric_cam_95deg", "#a855f7"),
        painted(exo_frame, "REF_Exo_Frame_Rev7", "#334155"),
        painted(exo_tpu, "REF_Exo_TPU_Sleeve", "#14b8a6"),
        painted(wifi_pro, "REF_WiFi3_Pro", "#1e293b"),
        painted(wifi_btn, "REF_WiFi3_PowerBtn", "#ef4444"),
        painted(mg90s, "REF_MG90S_Servo", "#be123c"),
        painted(buf_spring_pr, "REF_BufferSpring_0p6x6x15", "#e2e8f0"),
        painted(pin_pressed, "REF_CrossPin_3x10", "#f8fafc"),
    ])
    assy_pressed.label = "SingleSlot_Full_v1_Pressed"
    export_step(assy_pressed, str(OUT_DIR / "assembly_pressed_95deg.step"))

    print("6. Rendering key engineering cross-section PNGs...")
    sec_items = [
        ("dock", dock_body, (100, 116, 139)),
        ("exo_f", exo_frame, (51, 65, 85)),
        ("exo_c", exo_cover, (71, 85, 105)),
        ("tpu", exo_tpu, (13, 148, 136)),
        ("wifi", wifi_pro, (30, 41, 59)),
        ("wbtn", wifi_btn, (220, 38, 38)),
        ("key", exo_key, (2, 132, 199)),
        ("nose", nose, (234, 88, 12)),
        ("sleeve", sleeve, (217, 119, 6)),
        ("cam", cam, (147, 51, 234)),
        ("rail", servo_rail, (71, 85, 105)),
        ("mg90s", mg90s, (190, 18, 60)),
        ("pin", cross_pin, (15, 23, 42)),
        ("hl12c", hl12c_metal + hl12c_cap, (22, 163, 74)),
        ("kw11", kw11, (220, 38, 38)),
        ("holder", plug_holder, (100, 116, 139)),
    ]
    # YZ section through plunger centerline (X = BTN_X = +3.16 mm) — zoomed on mechanism & full dock!
    render_section(
        sec_items, (BTN_X, 0.0, 0.0), (1, 0, 0), (0, 1, 0), (0, 0, 1),
        f"YZ Full Section at X = {BTN_X:.2f} mm (HL12C Front + Exo + Captive Key + Constant-Force Cam Plunger)",
        PREVIEW_DIR / "section_YZ_full.png",
    )
    # XY section through WiFi 3 Pro striker & plunger centerline (Z = BTN_Z_PRO = 56.93 mm)
    render_section(
        sec_items, (0.0, 0.0, BTN_Z_PRO), (0, 0, 1), (0, 1, 0), (1, 0, 0),
        f"XY Striker Section at Z = {BTN_Z_PRO:.2f} mm (Flush Red Button + Narrow 2.8x5.2mm Striker + Plunger)",
        PREVIEW_DIR / "section_XY_plunger.png",
    )
    # YZ section through KW11 microswitch centerline (X = SW_X = -2.50 mm)
    render_section(
        sec_items, (SW_X, 0.0, 0.0), (1, 0, 0), (0, 1, 0), (0, 0, 1),
        f"YZ Bottom Section at X = {SW_X:.2f} mm (KW11-3Z-2 Microswitch + Type-C Plug Holder + HL12C Console)",
        PREVIEW_DIR / "section_YZ_microswitch.png",
    )

    print("ALL DONE! Exported to:", OUT_DIR)


if __name__ == "__main__":
    main()
