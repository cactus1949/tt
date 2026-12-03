"""Exo v3 Lite (Rev 7 — Ultra-Compact 24.8x87.4x143.6 mm Packaging for Capped NETCA UKey + Tested 2.85 mm Magnet!)

Space-maximized upgrade fitting the real photo-calibrated CAPPED NETCA UKey (~62.5 x 20.8 x 10.6 mm) with:
- ZERO thickness increase (`24.8 mm` unchanged!),
- ZERO height increase (`143.6 mm` unchanged! Reclaims 1.8 mm from top header + 0.35 mm floor -> 22.35 mm bay height!),
- ONLY `+3.6 mm` width (`83.8 -> 87.4 mm`, by tucking Type-C socket & spring cup tighter to `-Y` -> full 63.30 mm box past hinge barrel!),
- 100% preserves the user's real-print verified Level 4 (`2.85 mm` pole gap / `2.58 mm` solid rabbet stop wall)
  coaxial `2x Ø6x3 mm` magnetic Slide-then-Flip camera door, twin uncut `Ø3x10` pins, and 12 mm linear ejector piston!
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
import trimesh
from build123d import (
    Box,
    Color,
    Compound,
    Cone,
    Cylinder,
    Location,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    Rot,
    export_step,
    export_stl,
    extrude,
    loft,
)

# =============================================================================
# 1. TOP-LEVEL PARAMETRIC DIMENSIONS (Edit capped UKey dims after caliper check!)
# =============================================================================

# --- Verified real Huawei WiFi 3 Pro & WiFi 3 dimensions (mm) ---
DEV_L = 100.12
DEV_W = 58.34
DEV_T_PRO = 18.28       # Native zero-pad fit!
DEV_T_W3 = 16.20        # Uses snap-in compressible TPU spring pad (`06_optional_wifi3_spring_pad`)
DEV_CORNER_R = 10.5

DEV_PLUG_FROM_FACE = 5.82
DEV_PLUG_Z_REL = 50.20
DEV_BTN_FROM_FACE = 6.14
DEV_BTN_Z_PRO = 22.50
DEV_BTN_Z_W3 = 27.00

# --- Photo-Calibrated CAPPED NETCA (`F324033277`) UKey Dimensions (mm) ---
UKEY_TOTAL_L = 62.5     # Bare ~59 mm / Capped ~62.0-62.5 mm (bay clears 62.85 mm at L-hook & 64.10 mm below Z=27.0!)
UKEY_W = 20.8           # Calibrated ~20.5 mm (bay clear exit height = 22.35 mm -> fits up to ~21.6 mm smoothly!)
UKEY_T = 10.6           # Calibrated ~10.4 mm (bay clear thickness to cover = 11.70 mm -> fits up to ~11.2 mm!)

# --- User's Purchased 304 Stainless Hardware + N52 Magnets ---
HINGE_PIN_D = 3.00      # 2x stock uncut 304 GB119 dowel pins Ø3 x 10 mm end-to-end!
HINGE_PIN_L = 10.00
EJECT_SPR_OD = 6.00     # 1x 304 compression spring 0.5x6x15 (or 0.6x6x15)
EJECT_SPR_ID = 4.80
MAG_D = 6.00            # 2x user's Ø6 x 3 mm neodymium magnets (tested 2.85 mm gap!)
MAG_T = 3.00

# --- Full-Wrap TPU 95A HF Anti-Drop Shock Sleeve (`05_tpu_inner_sleeve`) ---
SLEEVE_WALL_YZ = 1.30
SLEEVE_FRONT_T = 0.90
SLEEVE_DEV_CLR = 0.10
SLEEVE_OUTER_CLR = 0.23
SLEEVE_DEPTH_X = 18.20

# --- Space-Maximized Exoskeleton Envelope (24.8 x 87.4 x 143.6 mm -> +0.0 mm thick, +0.0 mm tall, only +3.6 mm wide!) ---
EXO_X_MIN = -12.40
EXO_X_MAX = +12.40
EXO_Y_MIN = -44.20
EXO_Y_MAX = +43.20
EXO_Z_MIN = 0.00
EXO_Z_MAX = 143.60

FRONT_CHAMFER = 5.00
REAR_CORNER_R = 1.50

# --- X-Axis Native WiFi 3 Pro Stackup ---
FRONT_WALL_T = 2.20
PARTING_X = -9.15
SEAM_GAP = 0.15
COVER_X1 = PARTING_X - SEAM_GAP             # -9.30 mm (Cover solid wall = 3.10 mm!)

SLEEVE_FRONT_X1 = EXO_X_MAX - FRONT_WALL_T  # +10.20 mm
DEV_FACE_X = SLEEVE_FRONT_X1 - SLEEVE_FRONT_T  # +9.30 mm
DEV_PRO_BACK_X = DEV_FACE_X - DEV_T_PRO     # -8.98 mm (0.32 mm snug native fit!)
DEV_W3_BACK_X = DEV_FACE_X - DEV_T_W3       # -6.90 mm
SLEEVE_BACK_X0 = SLEEVE_FRONT_X1 - SLEEVE_DEPTH_X  # -8.00 mm

# --- Rigid Cavity & WiFi Placement (reclaims 1.80 mm from top header -> ZERO height growth!) ---
CAV_Y0 = -25.40
CAV_Y1 = +36.20
CAV_Y_CENTER = (CAV_Y0 + CAV_Y1) / 2.0      # +5.40 mm
CAV_Z0 = 32.80
CAV_Z1 = 136.20                             # Still 7.40 mm solid top header under EXO_Z_MAX=143.60!

SLEEVE_Y0 = CAV_Y0 + SLEEVE_OUTER_CLR
SLEEVE_Y1 = CAV_Y1 - SLEEVE_OUTER_CLR
SLEEVE_Z0 = CAV_Z0 + SLEEVE_OUTER_CLR
SLEEVE_Z1 = CAV_Z1 - SLEEVE_OUTER_CLR
DEV_Z0 = SLEEVE_Z0 + SLEEVE_WALL_YZ + SLEEVE_DEV_CLR  # 34.43 mm

# --- Back Cover Cooling Window & Shifted 45° Snap-Lock Catch Ridge (ZERO poke-out even at 1.5 mm compression!) ---
COVER_WIN_Y0 = CAV_Y_CENTER - 20.0
COVER_WIN_Y1 = CAV_Y_CENTER + 20.0
COVER_WIN_Z0 = CAV_Z0 + 21.80
COVER_WIN_Z1 = CAV_Z0 + 81.80
WIN_RIDGE_X1 = -9.40
WIN_RIDGE_PEAK = -9.95
WIN_RIDGE_X0 = -10.50
WIN_RIDGE_PROTRUDE = 0.55

PAD_Y0 = CAV_Y_CENTER - 25.5
PAD_Y1 = CAV_Y_CENTER + 25.5
PAD_Z0 = CAV_Z0 + 5.0
PAD_Z1 = CAV_Z1 - 5.0
PAD_PLATE_T = 0.95
PAD_FREE_X1 = -6.05
PAD_FREE_X0 = PAD_FREE_X1 - PAD_PLATE_T

# --- Tight-Tucked Bottom Type-C Female Socket (`Y = -35.60 mm`, Straight Under -Y Cable Spine!) ---
RECEP_Y = -35.60
RECEP_X_W = 10.30
RECEP_Y_L = 5.80
RECEP_Z0 = 1.00
RECEP_Z1 = 20.20
PORT_MOUTH_X = 9.20
PORT_MOUTH_Y = 3.80
RIBBON_SLOT_X = 8.80
RIBBON_SLOT_Y = 2.40

WIRE_CH_X1 = +8.20
WIRE_CH_Y0 = -38.00                         # Roomy 12.20 mm wide cable-slack folding chamber (`-38.0..-25.8`)!
WIRE_CH_Y1 = CAV_Y0
BOT_WIRE_Z0 = 26.00                         # Clears lower-front M2 screw (`Z=23.8`) with solid 1.3 mm wall!

# --- Bottom Space-Maximized Capped-NETCA UKey Bay (63.30 mm clear past barrel x 22.35 x 11.70 mm, 0 Supports!) ---
UKEY_BAY_X0 = PARTING_X                     # -9.15 mm (clear to cover -9.30 -> 11.70 mm!)
UKEY_BAY_X1 = +2.40
UKEY_BAY_Y0 = -28.70
UKEY_BAY_Y1 = EXO_Y_MAX                     # +43.20 mm
UKEY_BAY_Z0 = 6.45                          # Clears open hinge barrel (6.25 mm) by 0.20 mm!
UKEY_BAY_Z1 = 28.80                         # FULL 22.35 mm clear exit height!

EJECT_CUP_Y0 = -31.50                       # 1.20 mm solid wall to Type-C socket (-32.70)!
EJECT_CUP_R = 3.45
EJECT_CUP_X = -3.40
EJECT_CUP_Z = 17.60

SLED_FACE_T = 1.40
SLED_COMPRESSED_Y1 = -26.10                 # Compressed spring (-31.5..-27.6 = 3.9 mm) + 1.4 mm face!
SLED_RAIL_LEN = 12.00
SLED_TRACK_Y1 = -4.50                       # Allows +11.0 mm linear eject travel!

# --- REAL-CAMERA Rabbet-Stop + Tested 2.85 mm Magnetic Slide-then-Flip Door (`07_ukey_door`) ---
SLIDE_STROKE = 3.10
DOOR_OUTER_Y0 = 41.20                       # Solid 2.00 mm main door skin (`Y = 41.20..43.20`)
DOOR_OUTER_Y1 = EXO_Y_MAX
HINGE_Y = 40.15                             # Locked barrel back = 37.20 -> full 63.30 mm straight box from -26.10!
HINGE_Z = 3.30
HINGE_BARREL_R = 2.95                       # 1.33 mm radial wall around Ø3.24 slot = 3.5 closed in-plane loops!
HINGE_BORE_R = 1.62
HINGE_PRESS_R = 1.56
PIN1_X0, PIN1_X1 = -11.10, -1.10            # 10.00 mm stock pin in cover (1.80 mm) + door (7.80 mm)
PIN2_X0, PIN2_X1 = -0.85, +9.15             # 10.00 mm stock pin in door (2.95 mm) + frame (6.75 mm)

# Clean, sleek top L-hook catch bridge (ZERO jagged top tooth! Pure 1-axis linear slide!)
BRIDGE_Y0 = 40.40                           # Solid top catch bridge: Y = 40.40..43.20 (2.80 mm), Z = 28.80..32.80 (4.00 mm)!
BRIDGE_Z0 = 28.80
HOOK_POCKET_Y0 = 37.70                      # Clean snug pocket for smooth 2.10 mm L-hook (Y = 38.05..40.15)
HOOK_POCKET_Z1 = 31.15                      # Leaves 1.65 mm under CAV_Z0 (32.80) & 1.95 mm below lower-rear M3!

# Recessed +X Doorframe Inward Stop Rabbet & Coaxial Ø6x3 mm Magnetic Detent Pair!
# Real-Print Verified Level 4 (`1.7 mm` shim): exact `2.85 mm` pole gap & `2.58 mm` solid rabbet stop wall!
RABBET_Y = 39.10                            # Solid flat doorframe stop face (`Y = 39.10`) -> empty door NEVER falls inward!
RABBET_X1 = +10.40                          # Leaves 2.00 mm solid unbroken +X front skin (`+10.40..+12.40`)!
RABBET_Z0 = 15.60                           # Clears door wing (`Z = 19.4..28.5`) through full -3.10 mm slide (`16.3`) & 95° flip!
RABBET_Z1 = 28.80                           # Aligns flush with UKEY_BAY_Z1!
WING_Z0 = 19.40                             # Door +X seating wing Z-range (`19.40..28.50`, 9.10 mm tall!)
WING_Z1 = 28.50
MAG_CX = +6.00                              # Coaxial magnet center X (inside +2.40..+10.20 wing!)
MAG_CZ = 24.10                              # Coaxial magnet center Z (coaxial at locked dz=0; shears 3.1 mm when unlocked!)
MAG_FRAME_Y0 = 33.45                        # Frame Magnet A: Y = 33.45..36.45 (slot 33.40..36.52 -> exact 2.58 mm solid stop wall!)
MAG_DOOR_Y0 = 39.30                         # Door Magnet B:  Y = 39.30..42.30 flush on -Y face (0.82 mm outer skin -> exact 2.85 mm gap!)

# --- 360° Tongue-and-Groove (子母止口) ---
LIP_DEPTH = 1.60
LIP_OUTER_RIM = 2.00
LIP_WIDTH = 1.60
LIP_CLR = 0.22

# --- 7 Flush Countersunk Fasteners (verified clear of every pocket, wire channel, and bevel!) ---
M3_INSERT_R = 2.10
M3_CLEAR_R = 1.70
M3_CSK_R = 3.25
M3_CSK_D = 1.75
M2_TAP_R = 0.90
M2_CLEAR_R = 1.15
M2_CSK_R = 2.10
M2_CSK_D = 1.25

EXO_M3_SCREWS = [
    (-31.5, 138.0),     # Top front: deep in corner, 8.0 mm from WiFi cavity, 100% flat CSK below C2.2 top bevel!
    (+35.0, 138.0),     # Top rear: 3.4 mm from WiFi cavity, 4.95 mm inside EXO_Y_MAX, 100% flat CSK!
    (+38.4, 35.2),      # Lower rear: 1.95 mm above hook pocket roof (31.15), 2.3 mm from WiFi cavity, 100% flat CSK!
]
EXO_M2_SCREWS = [
    (-30.6, 3.8),       # Bottom front: solid pillar below UKey bay (6.45) & right of Type-C socket (-32.7)!
    (-30.6, 23.8),      # Lower front: solid pillar above spring cup (21.05), below wire bay (26.0), left of bay (-28.7)!
    (-36.2, 121.0),     # Upper front: 8.3 mm above wire channel top (112.6)!
    (+39.4, 95.0),      # Mid rear: solid 7.0 mm rear spine!
]

# --- Bottom Tapered Alignment Pins (X = +7.40 mm) ---
GUIDE_PINS = [
    (+7.40, -19.0),
    (+7.40, +19.0),
]
GUIDE_PIN_R = 1.90
GUIDE_CYL_H = 5.00
GUIDE_CONE_H = 2.50
GUIDE_HOLE_CLR = 0.35

# --- Pure Single-Slot Test Dock ---
SLOT_CLR_BOT = 0.45
SLOT_CLR_TOP = 0.65
SLOT_FUNNEL_H = 4.50
SLOT_FUNNEL_EX = 2.50
DOCK_WALL = 3.80
DOCK_Z_BASE = -24.00
DOCK_Z_TOP = 123.60

DOCK_PLUG_X = 10.80
DOCK_PLUG_Y = 6.40
DOCK_PLUG_TIP_Z = 6.20
HOLDER_SCREWS = [(-6.8, RECEP_Y + 5.4), (+6.8, RECEP_Y + 5.4)]

OUT_DIR = Path(__file__).resolve().parent
STEP_DIR = OUT_DIR / "step"
STL_DIR = OUT_DIR / "stl"
PREVIEW_DIR = OUT_DIR / "preview"


# =============================================================================
# 2. GEOMETRY PRIMITIVES
# =============================================================================

def B(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(x0: float, cy: float, cz: float, r: float, length: float):
    return Pos(x0 + length / 2, cy, cz) * Rot(0, 90, 0) * Cylinder(r, length)


def cyl_y(cx: float, y0: float, cz: float, r: float, length: float):
    return Pos(cx, y0 + length / 2, cz) * Rot(-90, 0, 0) * Cylinder(r, length)


def cyl_z(cx: float, cy: float, z0: float, r: float, height: float):
    return Pos(cx, cy, z0 + height / 2) * Cylinder(r, height)


def cone_x(x0: float, cy: float, cz: float, r_start: float, r_end: float, length: float):
    return Pos(x0 + length / 2, cy, cz) * Rot(0, 90, 0) * Cone(r_start, r_end, length)


def cone_z(cx: float, cy: float, z0: float, r_bot: float, r_top: float, height: float):
    return Pos(cx, cy, z0 + height / 2) * Cone(r_bot, r_top, height)


def rbox_x(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float):
    w, h = y1 - y0, z1 - z0
    r = min(r, w / 2 - 0.05, h / 2 - 0.05)
    sk = Plane.YZ.offset(x0) * Pos((y0 + y1) / 2, (z0 + z1) / 2) * RectangleRounded(w, h, r)
    return extrude(sk, x1 - x0, dir=(1, 0, 0))


def rbox_z(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float):
    w, h = x1 - x0, y1 - y0
    r = min(r, w / 2 - 0.05, h / 2 - 0.05)
    sk = Plane.XY.offset(z0) * Pos((x0 + x1) / 2, (y0 + y1) / 2) * RectangleRounded(w, h, r)
    return extrude(sk, z1 - z0, dir=(0, 0, 1))


def asym_profile_pts(
    x0: float, x1: float, y0: float, y1: float, front_chamfer: float, rear_r: float, arc_segs: int = 8
) -> list[tuple[float, float]]:
    c = max(0.2, min(front_chamfer, (x1 - x0) / 2 - 0.2, (y1 - y0) / 2 - 0.2))
    r = max(0.2, min(rear_r, (x1 - x0) / 2 - 0.2, (y1 - y0) / 2 - 0.2))
    pts = [(x0 + c, y0), (x1 - c, y0), (x1, y0 + c)]
    for i in range(arc_segs + 1):
        a = (math.pi / 2) * i / arc_segs
        pts.append((x1 - r + r * math.cos(a), y1 - r + r * math.sin(a)))
    for i in range(arc_segs + 1):
        a = (math.pi / 2) + (math.pi / 2) * i / arc_segs
        pts.append((x0 + r + r * math.cos(a), y1 - r + r * math.sin(a)))
    pts.append((x0, y0 + c))
    return pts


def asym_prism_z(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, fc: float, rr: float):
    return extrude(Plane.XY.offset(z0) * Polygon(*asym_profile_pts(x0, x1, y0, y1, fc, rr), align=None), z1 - z0, dir=(0, 0, 1))


def asym_loft_z(sections):
    faces = [
        Plane.XY.offset(z) * Polygon(*asym_profile_pts(x0, x1, y0, y1, fc, rr), align=None)
        for z, x0, x1, y0, y1, fc, rr in sections
    ]
    return loft(faces, ruled=True)


def exo_outer_envelope():
    """Slim, dead-level flat-top exoskeleton outer shell with bold C5.0 front bevels & 3 tactile grip grooves."""
    s = asym_prism_z(EXO_X_MIN, EXO_X_MAX, EXO_Y_MIN, EXO_Y_MAX, EXO_Z_MIN, EXO_Z_MAX + 2.0, FRONT_CHAMFER, REAR_CORNER_R)
    c_bot, c_top = 1.5, 2.2
    yz_pts = [
        (EXO_Y_MIN + c_bot, EXO_Z_MIN),
        (EXO_Y_MAX - c_bot, EXO_Z_MIN),
        (EXO_Y_MAX, EXO_Z_MIN + c_bot),
        (EXO_Y_MAX, EXO_Z_MAX - c_top),
        (EXO_Y_MAX - c_top, EXO_Z_MAX),
        (EXO_Y_MIN + c_top, EXO_Z_MAX),
        (EXO_Y_MIN, EXO_Z_MAX - c_top),
        (EXO_Y_MIN, EXO_Z_MIN + c_bot),
    ]
    yz_clip = extrude(Plane.YZ.offset(EXO_X_MIN - 2.0) * Polygon(*yz_pts, align=None), (EXO_X_MAX - EXO_X_MIN) + 4.0, dir=(1, 0, 0))
    s = s & yz_clip

    c_x = 0.80
    xz_pts = [
        (EXO_X_MIN + c_x, EXO_Z_MIN),
        (EXO_X_MAX - c_x, EXO_Z_MIN),
        (EXO_X_MAX, EXO_Z_MIN + c_x),
        (EXO_X_MAX, EXO_Z_MAX + 2.0),
        (EXO_X_MIN, EXO_Z_MAX + 2.0),
        (EXO_X_MIN, EXO_Z_MIN + c_x),
    ]
    xz_clip = extrude(Plane.XZ.offset(-(EXO_Y_MIN - 2.0)) * Polygon(*xz_pts, align=None), (EXO_Y_MAX - EXO_Y_MIN) + 4.0, dir=(0, 1, 0))
    s = s & xz_clip

    for gz in (129.1, 132.6, 136.1):
        s -= rbox_x(EXO_X_MIN + 6.5, EXO_X_MAX - 6.5, EXO_Y_MIN - 0.5, EXO_Y_MIN + 1.0, gz - 0.70, gz + 0.70, 0.65)
    return s


def make_tongue_or_groove(x0: float, x1: float, inset: float, width: float):
    def yz_loop(m: float):
        return [
            (EXO_Y_MIN + m, EXO_Z_MIN + m),
            (EXO_Y_MAX - m, EXO_Z_MIN + m),
            (EXO_Y_MAX - m, EXO_Z_MAX - m - 0.5),
            (EXO_Y_MIN + m, EXO_Z_MAX - m - 0.5),
        ]

    outer = extrude(Plane.YZ.offset(x0) * Polygon(*yz_loop(inset), align=None), x1 - x0, dir=(1, 0, 0))
    inner = extrude(Plane.YZ.offset(x0 - 0.2) * Polygon(*yz_loop(inset + width), align=None), (x1 - x0) + 0.4, dir=(1, 0, 0))
    return outer - inner


def screw_keepouts(x0: float, x1: float, m3_r: float = 4.6, m2_r: float = 3.2):
    ko = None
    for sy, sz in EXO_M3_SCREWS:
        c = cyl_x(x0, sy, sz, m3_r, x1 - x0)
        ko = c if ko is None else (ko + c)
    for sy, sz in EXO_M2_SCREWS:
        ko = ko + cyl_x(x0, sy, sz, m2_r, x1 - x0)
    return ko


# =============================================================================
# 3. INDUSTRIAL-GRADE ZERO-SUPPORT PARTS
# =============================================================================

def make_exo_frame():
    """Part 1: Seamless-front exoskeleton frame with:
    - Solid +X recessed DOORFRAME INWARD STOP (`Y = 36.80 mm`) so empty door NEVER falls inward!,
    - Concealed press-fit `Ø6 x 3 mm` Magnet A bay directly behind the rabbet stop (open to -X -> 0 supports!),
    - Clean straight-face top L-hook catch bridge (NO jagged detent tooth!),
    - Twin-pin blind Ø3x10 mm hinge socket + 12 mm anti-jam linear piston track + shifted Type-C slack chamber!
    """
    f = exo_outer_envelope() & B(PARTING_X, EXO_X_MAX + 1.0, EXO_Y_MIN - 1.0, EXO_Y_MAX + 1.0, -1.0, EXO_Z_MAX + 2.0)

    # 1) Main cavity receiving `05_tpu_inner_sleeve`
    f -= rbox_x(PARTING_X - 1.0, SLEEVE_FRONT_X1, CAV_Y0, CAV_Y1, CAV_Z0, CAV_Z1, 11.6)

    # 2) Front (+X) cooling & LED window
    fw_y0, fw_y1 = CAV_Y_CENTER - 21.0, CAV_Y_CENTER + 21.0
    fw_z0, fw_z1 = DEV_Z0 + 11.5, DEV_Z0 + DEV_L - 11.5
    f -= rbox_x(SLEEVE_FRONT_X1 - 0.5, EXO_X_MAX + 1.0, fw_y0, fw_y1, fw_z0, fw_z1, 7.0)
    f -= loft([
        Plane.YZ.offset(EXO_X_MAX - 0.9) * Pos(CAV_Y_CENTER, (fw_z0 + fw_z1) / 2) * RectangleRounded(fw_y1 - fw_y0, fw_z1 - fw_z0, 7.0),
        Plane.YZ.offset(EXO_X_MAX + 0.2) * Pos(CAV_Y_CENTER, (fw_z0 + fw_z1) / 2) * RectangleRounded(fw_y1 - fw_y0 + 2.2, fw_z1 - fw_z0 + 2.2, 8.1),
    ], ruled=True)

    # 3) Shifted bottom 19 mm Type-C female socket cradle at Y = -33.60 mm (4-way rock-solid lock!)
    ry0, ry1 = RECEP_Y - RECEP_Y_L / 2, RECEP_Y + RECEP_Y_L / 2
    f -= B(PARTING_X - 1.0, RECEP_X_W / 2, ry0, ry1, RECEP_Z0, RECEP_Z1)
    for gz in (6.5, 14.5):
        f -= B(-RECEP_X_W / 2, RECEP_X_W / 2 + 0.40, ry0 - 0.40, ry1 + 0.40, gz - 1.25, gz + 1.25)
    f -= rbox_z(-PORT_MOUTH_X / 2, +PORT_MOUTH_X / 2, RECEP_Y - PORT_MOUTH_Y / 2, RECEP_Y + PORT_MOUTH_Y / 2, -1.0, RECEP_Z0 + 0.3, 1.55)
    f -= loft([
        Plane.XY.offset(-0.2) * Pos(0, RECEP_Y) * RectangleRounded(PORT_MOUTH_X + 1.2, PORT_MOUTH_Y + 1.2, 2.0),
        Plane.XY.offset(0.6) * Pos(0, RECEP_Y) * RectangleRounded(PORT_MOUTH_X, PORT_MOUTH_Y, 1.55),
    ], ruled=True)
    f -= B(PARTING_X - 1.0, +RIBBON_SLOT_X / 2, RECEP_Y - RIBBON_SLOT_Y / 2, RECEP_Y + RIBBON_SLOT_Y / 2, RECEP_Z1 - 0.2, BOT_WIRE_Z0 + 1.0)
    for sign in (-1, +1):
        ye = RECEP_Y + sign * RIBBON_SLOT_Y / 2
        bpts = [(ye, BOT_WIRE_Z0 - 0.7), (ye + sign * 0.7, BOT_WIRE_Z0), (ye, BOT_WIRE_Z0 + 0.2)]
        f -= extrude(Plane.YZ.offset(PARTING_X - 1.0) * Polygon(*bpts, align=None), (+RIBBON_SLOT_X / 2) - (PARTING_X - 1.0), dir=(1, 0, 0))

    # 4) Generous Open-to--X Drop-In + Cable-Slack Folding Chamber (Z = 23.0 .. 110.5 mm along -Y spine!)
    plug_z = DEV_Z0 + DEV_PLUG_Z_REL
    f -= B(PARTING_X - 1.0, WIRE_CH_X1, WIRE_CH_Y0, WIRE_CH_Y1 + 0.5, BOT_WIRE_Z0, plug_z + 28.0)
    f -= B(PARTING_X - 1.0, WIRE_CH_X1, WIRE_CH_Y0, CAV_Y0 + 2.0, plug_z - 19.0, plug_z + 8.5)

    # 5) Bottom Slide-then-Flip UKey Bay (FULL 20.20 mm clear exit height, 100% open to -X -> 0 supports!)
    f -= B(UKEY_BAY_X0 - 1.0, UKEY_BAY_X1, UKEY_BAY_Y0, EXO_Y_MAX + 1.0, UKEY_BAY_Z0, UKEY_BAY_Z1)

    # Clean, smooth top L-hook catch pocket behind solid 2.8 x 4.0 mm upper catch bridge (`Y=37.80..40.60, Z=27.00..31.00`)
    f -= B(UKEY_BAY_X0 - 1.0, UKEY_BAY_X1, HOOK_POCKET_Y0, BRIDGE_Y0, BRIDGE_Z0 - 0.2, HOOK_POCKET_Z1)

    # 5b) Solid +X Recessed DOORFRAME INWARD STOP RABBET (`X = +2.40..+10.40, Y = 36.50..40.60, Z = 13.80..27.00`)
    #     Empty door wing seats DEAD-FLAT on `Y = 36.50` -> IMPOSSIBLE to fall inward! (100% open to -X -> 0 supports!)
    f -= B(UKEY_BAY_X1 - 0.5, RABBET_X1, RABBET_Y, EXO_Y_MAX + 1.0, RABBET_Z0, RABBET_Z1)
    # Concealed press-fit slot for Frame Magnet A (`Ø6 x 3 mm` at `Y = 30.85..33.85`, `2.58 mm` solid wall behind `Y = 36.50`!)
    # Matches user's real-print tested Level 4 (`1.7 mm` shim -> `2.85 mm` total pole gap). Opens straight UP to `-X` -> 0 supports!
    f -= B(UKEY_BAY_X1 - 0.5, MAG_CX + 3.08, MAG_FRAME_Y0 - 0.05, MAG_FRAME_Y0 + MAG_T + 0.07, MAG_CZ - 3.08, MAG_CZ + 3.08)

    # Recessed Ø6.9 mm spring cup for user's 0.5x6x15 / 0.6x6x15 304 stainless spring (`Y = -29.10..-26.30`)
    f -= cyl_y(EJECT_CUP_X, EJECT_CUP_Y0, EJECT_CUP_Z, EJECT_CUP_R, (UKEY_BAY_Y0 - EJECT_CUP_Y0) + 1.0)

    # Anti-jam precision linear guide track beneath UKey bay floor (`X = +2.40..+4.60`)
    f -= B(UKEY_BAY_X1 - 0.4, +4.60, SLED_COMPRESSED_Y1 - SLED_FACE_T - 0.60, SLED_TRACK_Y1, UKEY_BAY_Z0 + 0.10, UKEY_BAY_Z0 + 5.50)

    # Hidden stepped weight-reduction pockets in +X front wall (stops cleanly at Y=+31.0 -> 2.40 mm solid wall to Magnet A!)
    for py0, py1 in [(-26.5, -4.0), (0.0, +31.0)]:
        f -= rbox_x(UKEY_BAY_X1 - 0.5, EXO_X_MAX - 2.60, py0, py1, 14.2, 27.2, 2.2)

    # 6) Full-Width Twin-Pin Slide-then-Flip Hinge Pocket (`X = -9.15 .. +2.40`, ZERO intruding ears!)
    f -= B(UKEY_BAY_X0 - 1.0, UKEY_BAY_X1, HINGE_Y - 6.45, EXO_Y_MAX + 1.0, -0.2, UKEY_BAY_Z0 + 0.2)
    f -= cyl_x(UKEY_BAY_X1 - 0.30, HINGE_Y, HINGE_Z, HINGE_PRESS_R, (PIN2_X1 + 0.15) - (UKEY_BAY_X1 - 0.30))

    # 7) Sturdy 6.60 mm Power-button access window
    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    btn_cut = loft([
        Plane.XZ.offset(-(CAV_Y1 - 0.5)) * Pos(btn_x, btn_z_mid) * RectangleRounded(8.6, 20.5, 3.6),
        Plane.XZ.offset(-(EXO_Y_MAX - 1.6)) * Pos(btn_x, btn_z_mid) * RectangleRounded(8.6, 20.5, 3.6),
        Plane.XZ.offset(-(EXO_Y_MAX + 0.4)) * Pos(btn_x, btn_z_mid) * RectangleRounded(12.6, 24.5, 5.4),
    ], ruled=True)
    f -= btn_cut

    # 8) 360° Tongue-and-groove RECEIVING GROOVE
    groove = make_tongue_or_groove(PARTING_X - 0.2, PARTING_X + LIP_DEPTH + 0.30, LIP_OUTER_RIM - LIP_CLR, LIP_WIDTH + 2 * LIP_CLR)
    groove -= screw_keepouts(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, m3_r=4.6, m2_r=3.2)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, EXO_Y_MIN - 1.0, EXO_Y_MIN + 5.0, -1.0, EXO_Z_MAX + 2.0)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, -1.0, 37.0)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, btn_z_mid - 13.5, btn_z_mid + 13.5)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, EXO_Y_MIN - 1.0, -26.5, -1.0, 7.0)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, +31.3, EXO_Y_MAX + 1.0, -1.0, 7.0)
    front_groove = B(PARTING_X - 0.2, PARTING_X + LIP_DEPTH + 0.30, -41.2 - LIP_CLR, -39.6 + LIP_CLR, 7.0, 130.1)
    front_groove -= screw_keepouts(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, m3_r=4.6, m2_r=3.4)
    groove = groove + front_groove
    f -= groove

    # 9) 3x M3x5x4.5 heat-set inserts + 4x M2x10 self-tapping pilot holes
    for sy, sz in EXO_M3_SCREWS:
        f -= cyl_x(PARTING_X - 0.2, sy, sz, M3_INSERT_R, 5.6)
        f -= cyl_x(PARTING_X + 5.2, sy, sz, M3_CLEAR_R, 2.5)
    for sy, sz in EXO_M2_SCREWS:
        f -= cyl_x(PARTING_X - 0.2, sy, sz, M2_TAP_R, 8.2)

    # 10) Dual bottom tapered alignment pin holes (X = +7.40 mm)
    h_r = GUIDE_PIN_R + GUIDE_HOLE_CLR
    h_depth = GUIDE_CYL_H + GUIDE_CONE_H + 1.0
    for gx, gy in GUIDE_PINS:
        if gy > 0:
            f -= cyl_z(gx, gy, -0.2, h_r, h_depth + 0.2)
            f -= cone_z(gx, gy, -0.2, h_r + 0.9, h_r, 1.1)
        else:
            f -= rbox_z(gx - h_r, gx + h_r, gy - h_r - 0.45, gy + h_r + 0.45, -0.2, h_depth + 0.2, h_r - 0.05)
            f -= loft([
                Plane.XY.offset(-0.2) * Pos(gx, gy) * RectangleRounded(2 * (h_r + 0.9), 2 * (h_r + 1.35), h_r + 0.8),
                Plane.XY.offset(0.9) * Pos(gx, gy) * RectangleRounded(2 * h_r, 2 * (h_r + 0.45), h_r - 0.05),
            ], ruled=True)

    return f


def make_exo_cover():
    """Part 2: 3.10 mm monolithic back cover with shifted 45° catch ridge, socket clamping ram, and direct blind Ø3 pin socket."""
    c = exo_outer_envelope() & B(EXO_X_MIN - 1.0, COVER_X1, EXO_Y_MIN - 1.0, EXO_Y_MAX + 1.0, -1.0, EXO_Z_MAX + 2.0)

    tongue = make_tongue_or_groove(COVER_X1 - 0.2, PARTING_X + LIP_DEPTH, LIP_OUTER_RIM, LIP_WIDTH)
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    tongue -= screw_keepouts(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, m3_r=4.6, m2_r=3.2)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, EXO_Y_MIN - 1.0, EXO_Y_MIN + 5.0, -1.0, EXO_Z_MAX + 2.0)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, -1.0, 37.3)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, btn_z_mid - 13.5, btn_z_mid + 13.5)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, EXO_Y_MIN - 1.0, -26.2, -1.0, 7.0)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, +31.0, EXO_Y_MAX + 1.0, -1.0, 7.0)
    front_tongue = B(COVER_X1 - 0.2, PARTING_X + LIP_DEPTH, -41.2, -39.6, 7.3, 129.8)
    front_tongue -= screw_keepouts(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, m3_r=4.6, m2_r=3.4)
    tongue = tongue + front_tongue
    c = c + (tongue & exo_outer_envelope())

    w_cy = (COVER_WIN_Y0 + COVER_WIN_Y1) / 2.0
    w_cz = (COVER_WIN_Z0 + COVER_WIN_Z1) / 2.0
    w_w = COVER_WIN_Y1 - COVER_WIN_Y0
    w_h = COVER_WIN_Z1 - COVER_WIN_Z0
    win_cut = loft([
        Plane.YZ.offset(EXO_X_MIN - 0.2) * Pos(w_cy, w_cz) * RectangleRounded(w_w + 2.2, w_h + 2.2, 8.1),
        Plane.YZ.offset(EXO_X_MIN + 0.9) * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(WIN_RIDGE_X0)    * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(WIN_RIDGE_PEAK)  * Pos(w_cy, w_cz) * RectangleRounded(w_w - 2 * WIN_RIDGE_PROTRUDE, w_h - 2 * WIN_RIDGE_PROTRUDE, 7.0 - WIN_RIDGE_PROTRUDE),
        Plane.YZ.offset(WIN_RIDGE_X1)    * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(COVER_X1 + 0.5)  * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
    ], ruled=True)
    c -= win_cut

    ry0, ry1 = RECEP_Y - RECEP_Y_L / 2 + 0.20, RECEP_Y + RECEP_Y_L / 2 - 0.20
    c += B(COVER_X1 - 0.2, -RECEP_X_W / 2, ry0, ry1, 1.40, RECEP_Z1 - 0.30)

    c -= cyl_x(PIN1_X0 - 0.05, HINGE_Y, HINGE_Z, HINGE_PRESS_R, (COVER_X1 + 0.30) - (PIN1_X0 - 0.05))

    for sy, sz in EXO_M3_SCREWS:
        c -= cyl_x(EXO_X_MIN - 0.2, sy, sz, M3_CLEAR_R, (COVER_X1 - EXO_X_MIN) + 0.6)
        c -= cone_x(EXO_X_MIN - 0.1, sy, sz, M3_CSK_R, M3_CLEAR_R, M3_CSK_D)
    for sy, sz in EXO_M2_SCREWS:
        c -= cyl_x(EXO_X_MIN - 0.2, sy, sz, M2_CLEAR_R, (COVER_X1 - EXO_X_MIN) + 0.6)
        c -= cone_x(EXO_X_MIN - 0.1, sy, sz, M2_CSK_R, M2_CLEAR_R, M2_CSK_D)

    return c


def make_tpu_inner_sleeve():
    """Part 5: Slim 1.30 mm full-wrap TPU 95A HF shock sleeve (0° straight walls -> 0 supports!)."""
    s = rbox_x(SLEEVE_BACK_X0, SLEEVE_FRONT_X1, SLEEVE_Y0, SLEEVE_Y1, SLEEVE_Z0, SLEEVE_Z1, DEV_CORNER_R + SLEEVE_WALL_YZ - 0.4)
    in_y0 = CAV_Y_CENTER - (DEV_W / 2.0 + SLEEVE_DEV_CLR)
    in_y1 = CAV_Y_CENTER + (DEV_W / 2.0 + SLEEVE_DEV_CLR)
    in_z0 = DEV_Z0
    in_z1 = DEV_Z0 + DEV_L + 2 * SLEEVE_DEV_CLR
    s -= rbox_x(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X, in_y0, in_y1, in_z0, in_z1, DEV_CORNER_R)

    fw_y0, fw_y1 = CAV_Y_CENTER - 21.5, CAV_Y_CENTER + 21.5
    fw_z0, fw_z1 = DEV_Z0 + 11.0, DEV_Z0 + DEV_L - 11.0
    s -= rbox_x(DEV_FACE_X - 0.5, SLEEVE_FRONT_X1 + 0.5, fw_y0, fw_y1, fw_z0, fw_z1, 7.2)

    plug_z = DEV_Z0 + DEV_PLUG_Z_REL
    s -= B(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X + 0.2, SLEEVE_Y0 - 0.5, in_y0 + 1.0, plug_z - 19.0, plug_z + 8.5)

    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    s -= B(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X + 0.2, in_y1 - 1.0, SLEEVE_Y1 + 0.5, btn_z_mid - 10.5, btn_z_mid + 10.5)
    return s


def make_optional_wifi3_spring_pad():
    """Part 6 (OPTIONAL — ONLY for WiFi 3 / thinner ~15.3..17.3 mm models; NOT needed for WiFi 3 Pro!):
    Self-locking compressible TPU 95A HF spring pad (0 supports, ZERO poke-out even at 1.50 mm compression!).
    """
    pad = rbox_x(PAD_FREE_X0, PAD_FREE_X1, PAD_Y0, PAD_Y1, PAD_Z0, PAD_Z1, 7.0)
    pad -= rbox_x(PAD_FREE_X0 - 0.5, PAD_FREE_X1 + 0.5, COVER_WIN_Y0 + 2.05, COVER_WIN_Y1 - 2.05, COVER_WIN_Z0 + 2.05, COVER_WIN_Z1 - 2.05, 5.0)

    dx = PAD_FREE_X0 - (COVER_X1 + 0.05)
    blade_t = 1.05
    for z_base, z_dir in [
        (PAD_Z0 + 4.5, +1), (PAD_Z0 + 12.0, -1),
        (PAD_Z1 - 4.5, -1), (PAD_Z1 - 12.0, +1),
    ]:
        for y0, y1 in [(PAD_Y0 + 4.5, CAV_Y_CENTER - 4.0), (CAV_Y_CENTER + 4.0, PAD_Y1 - 4.5)]:
            pts = [
                (PAD_FREE_X0 + 0.20, z_base - blade_t / 2),
                (PAD_FREE_X0 + 0.20, z_base + blade_t / 2),
                (PAD_FREE_X0 - dx,   z_base + z_dir * dx + blade_t / 2),
                (PAD_FREE_X0 - dx,   z_base + z_dir * dx - blade_t / 2),
            ]
            blade = extrude(Plane.XZ.offset(-y0) * Polygon(*pts, align=None), y1 - y0, dir=(0, 1, 0))
            pad = pad + blade

    claw_t = 1.15
    stem_inset = WIN_RIDGE_PROTRUDE + 0.20
    barb_inset = 0.20
    barb_in_x = -10.05
    barb_peak_x = -10.55
    tip_x = -10.85

    for y_wall, sign in [(COVER_WIN_Y0, -1), (COVER_WIN_Y1, +1)]:
        y_out = y_wall - sign * stem_inset
        y_in = y_out - sign * claw_t
        y_barb = y_wall - sign * barb_inset
        pts_xy = [
            (PAD_FREE_X0 + 0.20, y_in),
            (PAD_FREE_X0 + 0.20, y_out),
            (barb_in_x,          y_out),
            (barb_peak_x,        y_barb),
            (tip_x,              y_out + sign * 0.25),
            (tip_x,              y_in),
        ]
        cz0, cz1 = (COVER_WIN_Z0 + COVER_WIN_Z1) / 2 - 8.0, (COVER_WIN_Z0 + COVER_WIN_Z1) / 2 + 8.0
        claw = extrude(Plane.XY.offset(cz0) * Polygon(*pts_xy, align=None), cz1 - cz0, dir=(0, 0, 1))
        pad = pad + claw

    for z_wall, sign in [(COVER_WIN_Z0, -1), (COVER_WIN_Z1, +1)]:
        z_out = z_wall - sign * stem_inset
        z_in = z_out - sign * claw_t
        z_barb = z_wall - sign * barb_inset
        pts_xz = [
            (PAD_FREE_X0 + 0.20, z_in),
            (PAD_FREE_X0 + 0.20, z_out),
            (barb_in_x,          z_out),
            (barb_peak_x,        z_barb),
            (tip_x,              z_out + sign * 0.25),
            (tip_x,              z_in),
        ]
        cy0, cy1 = (COVER_WIN_Y0 + COVER_WIN_Y1) / 2 - 7.0, (COVER_WIN_Y0 + COVER_WIN_Y1) / 2 + 7.0
        claw = extrude(Plane.XZ.offset(-cy0) * Polygon(*pts_xz, align=None), cy1 - cy0, dir=(0, 1, 0))
        pad = pad + claw

    return pad


def make_ukey_door():
    """Part 7: REAL-CAMERA Rabbet-Stop + Magnetic-Detent Slide-then-Flip Door (`07_ukey_door`, flat-on-X 0-support!).
    - Clean, textbook smooth L-hook at top (NO jagged detent tooth! Pure 1-axis linear -3.10 mm slide!),
    - Heavy-duty `1.33 mm` radial barrel wall around `Ø3.24` elongated slot riding on 2x stock `Ø3 x 10 mm` 304 pins,
    - Integrated flush `+X` seating wing (`X = +2.10..+9.35, Z = 18.0..26.7, Y = 37.00..40.60`):
        * Closes DEAD-FLAT onto frame's solid `Y = 36.80 mm` doorframe inward stop -> EMPTY door NEVER falls inward!
        * Houses press-fit `Ø6 x 3 mm` Magnet B (`Y = 37.30..40.30`) coaxial with Frame Magnet A -> snaps empty door
          tightly shut & UP into L-hook lock with ZERO plastic creep!
    """
    dx0, dx1 = -8.90, +2.10  # Full 11.00 mm main door covering UKey bay

    # 1) Heavy-duty elongated hinge barrel (`R = 2.95 mm` -> `1.33 mm` solid hoop wall!)
    barrel = (
        cyl_x(dx0, HINGE_Y, HINGE_Z, HINGE_BARREL_R, dx1 - dx0)
        + cyl_x(dx0, HINGE_Y, HINGE_Z + SLIDE_STROKE, HINGE_BARREL_R, dx1 - dx0)
        + B(dx0, dx1, HINGE_Y - HINGE_BARREL_R, HINGE_Y + HINGE_BARREL_R, HINGE_Z, HINGE_Z + SLIDE_STROKE)
    )

    # 2) Clean, textbook smooth L-hook profile (100% parametric from BRIDGE_Y0/Z0, continuous in-plane fibers!)
    hook_y_out = BRIDGE_Y0 - 0.25          # 39.35 mm (0.25 mm clear of bridge inner wall 39.60!)
    hook_y_in = hook_y_out - 2.10          # 37.25 mm (thick 2.10 mm solid L-hook crown!)
    profile_yz = [
        (DOOR_OUTER_Y1,        HINGE_Z),               # Joins outer edge of R=2.95 barrel smoothly
        (DOOR_OUTER_Y1,        BRIDGE_Z0 - 0.30),      # Flush top of door (0.30 mm crisp seam below catch bridge!)
        (hook_y_out,           BRIDGE_Z0 - 0.30),
        (hook_y_out,           BRIDGE_Z0 + 2.10),      # Clean straight 90° mechanical lock face (2.10 mm engagement!)
        (hook_y_in,            BRIDGE_Z0 + 2.10),      # Slides -3.10 mm -> drops to BRIDGE_Z0 - 1.00!
        (hook_y_in,            BRIDGE_Z0 - 0.50),
        (DOOR_OUTER_Y0,        BRIDGE_Z0 - 3.65),      # 45° internal structural gusset
        (DOOR_OUTER_Y0,        HINGE_Z + SLIDE_STROKE),
        (HINGE_Y,              HINGE_Z),
    ]
    body = extrude(Plane.YZ.offset(dx0) * Polygon(*profile_yz, align=None), dx1 - dx0, dir=(1, 0, 0))

    # 3) Flush `+X` Doorframe-Stop Seating Wing housing Door Magnet B (`Ø6 x 3 mm` in enclosed 45° teardrop cradle!)
    #    45° self-supporting underside bevel (`X = +0.50 -> +2.40`, ramping `Y = 38.60 -> 36.70`) transitions smoothly into
    #    the full-thickness wing (`X = +2.40..+10.20, Y = 36.70..40.60, Z = 17.60..26.70`, `0.20 mm` clear of frame rabbet!).
    wing_x1 = RABBET_X1 - 0.20
    wing_y0 = RABBET_Y + 0.20  # 36.70 mm (wing thickness = 3.90 mm -> 0.82 mm solid outer skin behind 3.0 mm magnet!)
    wing_bevel = loft([
        Plane.YZ.offset(+0.50) * Pos((DOOR_OUTER_Y0 + DOOR_OUTER_Y1) / 2, (WING_Z0 + WING_Z1) / 2) * RectangleRounded(DOOR_OUTER_Y1 - DOOR_OUTER_Y0, WING_Z1 - WING_Z0, 0.2),
        Plane.YZ.offset(+2.42) * Pos((wing_y0 + DOOR_OUTER_Y1) / 2, (WING_Z0 + WING_Z1) / 2) * RectangleRounded(DOOR_OUTER_Y1 - wing_y0, WING_Z1 - WING_Z0, 0.2),
    ], ruled=True)
    wing = B(+2.40, wing_x1, wing_y0, DOOR_OUTER_Y1, WING_Z0, WING_Z1) + wing_bevel
    door = (barrel + body + wing) & exo_outer_envelope()

    # Enclosed 45° flat-top teardrop magnet socket on `-Y` inner face of wing (`Y = 36.60..39.78` -> `0.82 mm` solid +Y skin!):
    # Every side (+X = 0.84 mm, +Y = 0.82 mm, +Z = 1.32 mm, -Z = 1.62 mm) is solid enclosed plastic, max bridge = 2.0 mm!
    r_mag = MAG_D / 2.0 + 0.08  # 3.08 mm snug fit
    flat_half = 1.00
    d45 = r_mag * math.sqrt(0.5)
    x_roof = MAG_CX + d45 + (d45 - flat_half)  # 9.356 mm -> 0.844 mm solid top wall to wing_x1 = 10.20!
    td_pts = []
    for k in range(25):
        ang = math.radians(45.0 + 270.0 * k / 24.0)
        td_pts.append((MAG_CX + r_mag * math.cos(ang), MAG_CZ + r_mag * math.sin(ang)))
    td_pts.extend([(x_roof, MAG_CZ - flat_half), (x_roof, MAG_CZ + flat_half)])
    mag_b_pocket = extrude(
        Plane.XZ.offset(-(wing_y0 - 0.15)) * Polygon(*td_pts, align=None),
        (MAG_DOOR_Y0 + MAG_T + 0.08) - (wing_y0 - 0.15),
        dir=(0, 1, 0),
    )
    door -= mag_b_pocket

    # 4) Elongated vertical hinge slot (`Ø3.24 mm` x `3.10 mm` stroke) straight through barrel (0°!)
    slot = (
        cyl_x(dx0 - 0.5, HINGE_Y, HINGE_Z, HINGE_BORE_R, (dx1 - dx0) + 1.0)
        + cyl_x(dx0 - 0.5, HINGE_Y, HINGE_Z + SLIDE_STROKE, HINGE_BORE_R, (dx1 - dx0) + 1.0)
        + B(dx0 - 0.5, dx1 + 0.5, HINGE_Y - HINGE_BORE_R, HINGE_Y + HINGE_BORE_R, HINGE_Z, HINGE_Z + SLIDE_STROKE)
    )
    door -= slot

    # 5) Classic Camera-Door Tactile Thumb-Slide V-Grooves (strictly below WING_Z0=19.40 -> 0 step, 1.55 mm wall!)
    for gz in (9.6, 11.6, 13.6, 15.6, 17.6):
        vg = extrude(
            Plane.YZ.offset(dx0 - 0.2) * Polygon(
                (DOOR_OUTER_Y1 + 0.1, gz - 0.55),
                (DOOR_OUTER_Y1 - 0.45, gz),
                (DOOR_OUTER_Y1 + 0.1, gz + 0.55),
                align=None,
            ),
            (dx1 - dx0) + 0.4,
            dir=(1, 0, 0),
        )
        door -= vg

    return door


def make_ukey_eject_sled():
    """Part 8: Anti-Jam Linear-Bearing Ejector Piston (`08_ukey_eject_sled`, prints flat on Z=7.10 -> 0 SUPPORTS!)."""
    sx0 = UKEY_BAY_X0 + 0.30
    sx1 = UKEY_BAY_X1 - 0.30
    sz0 = UKEY_BAY_Z0 + 0.30
    sz1 = UKEY_BAY_Z1 - 0.30
    y_back = SLED_COMPRESSED_Y1 - SLED_FACE_T
    y_front = SLED_COMPRESSED_Y1

    sled = B(sx0, sx1, y_back, y_front, sz0, sz1)
    # Recessed 12 mm linear guide rail sits cleanly inside `+X` track (`X=+2.20..+4.35`) -> ZERO intrusion into 11.4 mm UKey space!
    sled += B(sx1 - 0.30, +4.35, y_back, y_front, sz0, sz0 + 5.00)
    sled += B(sx1 + 0.10, +4.35, y_back, y_back + SLED_RAIL_LEN, sz0, sz0 + 5.00)
    pin = cyl_y(EJECT_CUP_X, y_back - 3.20, EJECT_CUP_Z, 2.10, 3.30)
    pin_rib = extrude(
        Plane.YZ.offset(EJECT_CUP_X - 1.20) * Polygon(
            (y_back + 0.1, EJECT_CUP_Z - 5.20),
            (y_back + 0.1, EJECT_CUP_Z),
            (y_back - 3.20, EJECT_CUP_Z - 1.90),
            align=None,
        ),
        2.40,
        dir=(1, 0, 0),
    )
    pin_rib = pin_rib & cyl_y(EJECT_CUP_X, y_back - 3.30, EJECT_CUP_Z, 2.10, 3.50)
    sled = sled + pin + pin_rib
    return sled


def make_dummy_ukey_open():
    """Part 9 (Test Proxy): Open-top hollow 1:1 Capped NETCA UKey dummy (`62.5 x 20.8 x 10.6 mm`, 0° walls, 0 supports!).
    - Prints flat on its 20.8 x 62.5 mm bottom face with 1.2 mm floor & 1.2 mm walls, 100% open top (~4 g, ~5 min!).
    - Lets you test spring compression, door locking, and loaded pop-out immediately (drop 2-3 spare M3 screws inside
      the open cavity if you want to match the ~9 g real UKey mass!).
    """
    wall = 1.20
    outer = rbox_z(-UKEY_W / 2, +UKEY_W / 2, -UKEY_TOTAL_L / 2, +UKEY_TOTAL_L / 2, 0.0, UKEY_T, 1.20)
    inner = rbox_z(-UKEY_W / 2 + wall, +UKEY_W / 2 - wall, -UKEY_TOTAL_L / 2 + wall, +UKEY_TOTAL_L / 2 - wall, wall, UKEY_T + 1.0, 0.60)
    return outer - inner


def make_dock_slot():
    """Part 3: Pure microswitch-free test dock matching 24.8 x 83.8 x 143.6 mm exoskeleton."""
    ox0 = EXO_X_MIN - SLOT_CLR_TOP - DOCK_WALL
    ox1 = EXO_X_MAX + SLOT_CLR_TOP + DOCK_WALL
    oy0 = EXO_Y_MIN - SLOT_CLR_TOP - DOCK_WALL
    oy1 = EXO_Y_MAX + SLOT_CLR_TOP + DOCK_WALL

    body = asym_prism_z(ox0, ox1, oy0, oy1, DOCK_Z_BASE, DOCK_Z_TOP, FRONT_CHAMFER + 2.2, REAR_CORNER_R + 3.0)
    bot_chamf = asym_loft_z([
        (DOCK_Z_BASE - 0.1, ox0 + 1.0, ox1 - 1.0, oy0 + 1.0, oy1 - 1.0, FRONT_CHAMFER + 1.8, REAR_CORNER_R + 2.6),
        (DOCK_Z_BASE + 1.0, ox0, ox1, oy0, oy1, FRONT_CHAMFER + 2.2, REAR_CORNER_R + 3.0),
        (DOCK_Z_TOP + 1.0, ox0, ox1, oy0, oy1, FRONT_CHAMFER + 2.2, REAR_CORNER_R + 3.0),
    ])
    body = body & bot_chamf

    c_bot, c_top, c_fun = SLOT_CLR_BOT, SLOT_CLR_TOP, SLOT_CLR_TOP + SLOT_FUNNEL_EX
    cavity = asym_loft_z([
        (0.0,                        EXO_X_MIN - c_bot, EXO_X_MAX + c_bot, EXO_Y_MIN - c_bot, EXO_Y_MAX + c_bot, FRONT_CHAMFER - 0.15, REAR_CORNER_R + 0.35),
        (22.0,                       EXO_X_MIN - c_bot, EXO_X_MAX + c_bot, EXO_Y_MIN - c_bot, EXO_Y_MAX + c_bot, FRONT_CHAMFER - 0.15, REAR_CORNER_R + 0.35),
        (30.0,                       EXO_X_MIN - c_top, EXO_X_MAX + c_top, EXO_Y_MIN - c_top, EXO_Y_MAX + c_top, FRONT_CHAMFER - 0.10, REAR_CORNER_R + 0.45),
        (DOCK_Z_TOP - SLOT_FUNNEL_H, EXO_X_MIN - c_top, EXO_X_MAX + c_top, EXO_Y_MIN - c_top, EXO_Y_MAX + c_top, FRONT_CHAMFER - 0.10, REAR_CORNER_R + 0.45),
        (DOCK_Z_TOP + 0.2,           EXO_X_MIN - c_fun, EXO_X_MAX + c_fun, EXO_Y_MIN - c_fun, EXO_Y_MAX + c_fun, FRONT_CHAMFER + 0.80, REAR_CORNER_R + 1.20),
    ])
    body -= cavity

    win_pts = [
        (COVER_WIN_Y0 + 0.5, COVER_WIN_Z0 - 6.0), (COVER_WIN_Y1 - 0.5, COVER_WIN_Z0 - 6.0),
        (COVER_WIN_Y1 - 0.5, COVER_WIN_Z1 - 8.0), (COVER_WIN_Y1 - 10.5, COVER_WIN_Z1 + 2.0),
        (COVER_WIN_Y0 + 10.5, COVER_WIN_Z1 + 2.0), (COVER_WIN_Y0 + 0.5, COVER_WIN_Z1 - 8.0),
    ]
    body -= extrude(Plane.YZ.offset(ox0 - 1.0) * Polygon(*win_pts, align=None), (ox1 - ox0) + 2.0, dir=(1, 0, 0))

    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    pw_w = 13.0
    pw_pts = [
        (btn_x - pw_w / 2, btn_z_mid - 13.0), (btn_x + pw_w / 2, btn_z_mid - 13.0),
        (btn_x + pw_w / 2, btn_z_mid + 11.0), (btn_x + 2.0, btn_z_mid + 15.5),
        (btn_x - 2.0, btn_z_mid + 15.5),      (btn_x - pw_w / 2, btn_z_mid + 11.0),
    ]
    body -= extrude(Plane.XZ.offset(-(EXO_Y_MAX - 1.0)) * Polygon(*pw_pts, align=None), DOCK_WALL + 4.0, dir=(0, 1, 0))

    body -= B(-8.90, ox1 + 1.0, RECEP_Y - 5.80, RECEP_Y + 7.30, -18.50, +0.20)
    body -= B(-8.90, ox1 + 1.0, RECEP_Y - 7.80, RECEP_Y + 9.30, -7.20, -4.80)
    body -= B(-4.50, +4.50, oy0 - 1.0, RECEP_Y + 4.50, DOCK_Z_BASE - 1.0, -17.0)
    body -= B(-4.50, +4.50, RECEP_Y - 4.50, RECEP_Y + 4.50, -19.0, -15.0)
    for sx, sy in HOLDER_SCREWS:
        body -= cyl_z(sx, sy, DOCK_Z_BASE - 0.5, M2_CLEAR_R, 9.0)
        body -= cyl_z(sx, sy, DOCK_Z_BASE - 0.2, M2_CSK_R, 0.55)
        body -= cone_z(sx, sy, DOCK_Z_BASE + 0.30, M2_CSK_R, M2_CLEAR_R, M2_CSK_D)

    for x0, x1 in [(-11.5, -8.5), (+9.6, +12.2)]:
        body -= B(x0, x1, -12.0, +16.0, DOCK_Z_BASE - 0.5, +0.5)

    for gx, gy in GUIDE_PINS:
        body += cyl_z(gx, gy, -0.3, GUIDE_PIN_R, GUIDE_CYL_H + 0.3)
        body += cone_z(gx, gy, GUIDE_CYL_H, GUIDE_PIN_R, 0.75, GUIDE_CONE_H)

    return body


def make_dock_plug_holder():
    """Part 4: Shifted side-loaded Type-C male plug carrier centered at Y = RECEP_Y (-33.60 mm)."""
    h = B(-8.60, +8.60, RECEP_Y - 5.50, RECEP_Y + 7.00, -18.20, -0.10)
    h += B(-8.60, +8.60, RECEP_Y - 7.50, RECEP_Y + 9.00, -6.95, -5.05)
    h -= B(-DOCK_PLUG_X / 2, +DOCK_PLUG_X / 2, RECEP_Y - 8.0, RECEP_Y + DOCK_PLUG_Y / 2, -16.80, -0.80)
    h -= B(-4.50, +4.50, RECEP_Y - 8.0, RECEP_Y + 1.75, -0.85, +0.20)
    h -= B(-2.60, +2.60, RECEP_Y - 8.0, RECEP_Y + 2.60, -18.40, -16.70)
    for sx, sy in HOLDER_SCREWS:
        h -= cyl_z(sx, sy, -18.40, M2_TAP_R, 9.0)
    return h


# =============================================================================
# 4. REFERENCE PARTS & FULL EMPTY-BAY + LOADED KINEMATIC PROOFS
# =============================================================================

def make_reference_parts():
    wifi_pro = rbox_x(DEV_PRO_BACK_X, DEV_FACE_X, CAV_Y_CENTER - DEV_W / 2, CAV_Y_CENTER + DEV_W / 2, DEV_Z0, DEV_Z0 + DEV_L, DEV_CORNER_R)
    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE
    btn_nub = B(btn_x - 2.6, btn_x + 2.6, CAV_Y_CENTER + DEV_W / 2 - 0.1, CAV_Y_CENTER + DEV_W / 2 + 0.45, DEV_Z0 + DEV_BTN_Z_PRO - 5.5, DEV_Z0 + DEV_BTN_Z_PRO + 5.5)
    wifi_pro = wifi_pro + btn_nub

    wifi_w3 = rbox_x(DEV_W3_BACK_X, DEV_FACE_X, CAV_Y_CENTER - DEV_W / 2, CAV_Y_CENTER + DEV_W / 2, DEV_Z0, DEV_Z0 + DEV_L, DEV_CORNER_R)

    recep = B(-5.0, +5.0, RECEP_Y - 2.75, RECEP_Y + 2.75, RECEP_Z0 + 0.05, RECEP_Z0 + 19.05)
    dock_plug = B(-5.2, +5.2, RECEP_Y - 3.0, RECEP_Y + 3.0, -16.6, -0.85) + B(-4.15, +4.15, RECEP_Y - 1.25, RECEP_Y + 1.25, -0.85, DOCK_PLUG_TIP_Z)
    plug_x = DEV_FACE_X - DEV_PLUG_FROM_FACE
    plug_z = DEV_Z0 + DEV_PLUG_Z_REL
    side_plug = B(plug_x - 2.0, plug_x + 2.0, CAV_Y_CENTER - DEV_W / 2 - 10.0, CAV_Y_CENTER - DEV_W / 2, plug_z - 17.5, plug_z + 6.5)
    ribbon_v_exit = B(-4.0, +4.0, RECEP_Y - 0.75, RECEP_Y + 0.75, RECEP_Z0 + 19.0, BOT_WIRE_Z0 + 1.8)
    ribbon_spine = B(plug_x - 1.0, plug_x + 1.0, RECEP_Y - 0.75, CAV_Y0 - 0.30, BOT_WIRE_Z0 + 1.0, plug_z - 17.4)
    exo_cable = Compound(children=[recep, ribbon_v_exit, ribbon_spine, side_plug])
    usbc = Compound(children=[recep, dock_plug, side_plug, ribbon_v_exit, ribbon_spine])

    uk_cx = (UKEY_BAY_X0 + UKEY_BAY_X1) / 2.0
    uk_cz = (UKEY_BAY_Z0 + UKEY_BAY_Z1) / 2.0
    uk_y0 = SLED_COMPRESSED_Y1 + 0.25          # -23.35 .. +34.15 mm
    uk_cap = B(uk_cx - UKEY_T / 2, uk_cx + UKEY_T / 2, uk_y0, uk_y0 + 14.0, uk_cz - UKEY_W / 2, uk_cz + UKEY_W / 2)
    uk_body = B(uk_cx - UKEY_T / 2, uk_cx + UKEY_T / 2, uk_y0 + 14.3, uk_y0 + UKEY_TOTAL_L, uk_cz - UKEY_W / 2, uk_cz + UKEY_W / 2)
    ukey_ref = Compound(children=[uk_cap, uk_body])

    # User's Exact 304 Stainless Hardware + 2x Ø6x3 mm Neodymium Magnets!
    pin1 = cyl_x(PIN1_X0, HINGE_Y, HINGE_Z, HINGE_PIN_D / 2, HINGE_PIN_L)
    pin2 = cyl_x(PIN2_X0, HINGE_Y, HINGE_Z, HINGE_PIN_D / 2, HINGE_PIN_L)
    hinge_pins = Compound(children=[pin1, pin2])
    eject_spr = cyl_y(EJECT_CUP_X, EJECT_CUP_Y0 + 0.05, EJECT_CUP_Z, EJECT_SPR_OD / 2, 3.90) - cyl_y(EJECT_CUP_X, EJECT_CUP_Y0, EJECT_CUP_Z, EJECT_SPR_ID / 2, 4.10)
    mag_frame = cyl_y(MAG_CX, MAG_FRAME_Y0, MAG_CZ, MAG_D / 2, MAG_T)
    mag_door = cyl_y(MAG_CX, MAG_DOOR_Y0, MAG_CZ, MAG_D / 2, MAG_T)
    hw_304 = Compound(children=[pin1, pin2, eject_spr, mag_frame, mag_door])

    return wifi_pro, wifi_w3, usbc, exo_cable, ukey_ref, hw_304, hinge_pins


def common_volume(a, b) -> float:
    inter = a & b
    return sum(s.volume for s in inter.solids())


def verify_all(frame, cover, dock, holder, sleeve, spring_pad, door, sled, dummy_ukey, wifi_pro, wifi_w3, exo_cable, ukey_ref, hw_304, hinge_pins):
    for name, part in [
        ("01_exo_frame", frame), ("02_exo_cover", cover), ("03_dock_slot", dock),
        ("04_dock_plug_holder", holder), ("05_tpu_inner_sleeve", sleeve),
        ("06_optional_wifi3_spring_pad", spring_pad), ("07_ukey_door", door),
        ("08_ukey_eject_sled", sled), ("09_dummy_ukey_open", dummy_ukey),
    ]:
        assert part.is_valid and len(part.solids()) == 1, f"{name}: valid={part.is_valid}, solids={len(part.solids())}"

    # Verify open-top dummy UKey fits inside bay & pulls cleanly out with zero interference!
    uk_cx = (UKEY_BAY_X0 + UKEY_BAY_X1) / 2.0
    uk_cy = SLED_COMPRESSED_Y1 + 0.25 + UKEY_TOTAL_L / 2.0
    uk_cz = (UKEY_BAY_Z0 + UKEY_BAY_Z1) / 2.0
    dummy_in_bay = Pos(uk_cx, uk_cy, uk_cz) * Rot(0, 90, 0) * Pos(0, 0, -UKEY_T / 2.0) * dummy_ukey
    for lbl, other in [("frame", frame), ("cover", cover), ("door", door), ("sled", sled)]:
        ov = common_volume(dummy_in_bay, other)
        assert ov < 0.05, f"Dummy UKey overlap vs {lbl}: {ov:.4f} mm³"
    for dy in (0.0, 10.0, 30.0, 62.0):
        assert common_volume(frame, Pos(0, dy, 0) * dummy_in_bay) < 0.001, f"Dummy UKey blocked at dy={dy}"
        assert common_volume(cover, Pos(0, dy, 0) * dummy_in_bay) < 0.001, f"Dummy UKey blocked by cover at dy={dy}"

    # --- INDUSTRIAL DFM HARD WALL & CLEARANCE GUARDS ---
    assert HINGE_BARREL_R - HINGE_BORE_R >= 1.30
    assert (PIN1_X0 - EXO_X_MIN) >= 1.25
    assert (HINGE_Z - HINGE_PRESS_R) >= 1.70
    m3_lr_y, m3_lr_z = EXO_M3_SCREWS[2]
    assert (m3_lr_z - M3_INSERT_R) - HOOK_POCKET_Z1 >= 1.90
    assert math.hypot(m3_lr_y - (CAV_Y1 - 11.6), m3_lr_z - (CAV_Z0 + 11.6)) - 11.6 - M3_INSERT_R >= 1.90
    assert (SLED_RAIL_LEN / 5.0) >= 2.0
    sp_bb = spring_pad.bounding_box()
    assert sp_bb.min.X - 1.50 >= EXO_X_MIN + 0.04
    # Every wall around BOTH Ø6x3 mm magnets >= 0.80 mm (2+ full 0.4 mm nozzle perimeters!)
    assert RABBET_Y - (MAG_FRAME_Y0 + MAG_T + 0.07) >= 2.50, "Frame rabbet wall over Magnet A too thin!"
    assert (MAG_FRAME_Y0 - 0.05) - 31.00 >= 2.35, "Rear wall between Magnet A and weight pocket too thin!"
    assert DOOR_OUTER_Y1 - (MAG_DOOR_Y0 + MAG_T + 0.08) >= 0.80, "Door outer wall over Magnet B too thin!"
    assert (RABBET_X1 - 0.20) - (MAG_CX + 3.08 * math.sqrt(0.5) * 2 - 1.00) >= 0.80, "Door wing +X cap over Magnet B too thin!"
    assert (EXO_X_MAX - RABBET_X1) >= 2.00, "Frame +X front skin over rabbet too thin!"
    assert (WING_Z1 - (MAG_CZ + 3.08)) >= 1.25 and ((MAG_CZ - 3.08) - WING_Z0) >= 1.50, "Door wing Z walls around Magnet B too thin!"

    # 1) Zero interference across full assembled state (including 2x Ø3x10 pins, 0.5x6x15 spring, & 2x Ø6x3 magnets!)
    for label, a, b in [
        ("frame vs cover", frame, cover), ("frame vs dock", frame, dock), ("cover vs dock", cover, dock),
        ("dock vs holder", dock, holder), ("frame vs sleeve", frame, sleeve), ("cover vs sleeve", cover, sleeve),
        ("sleeve vs WiFi3Pro", sleeve, wifi_pro), ("frame vs WiFi3Pro", frame, wifi_pro), ("cover vs WiFi3Pro", cover, wifi_pro),
        ("cover vs exo_cable", cover, exo_cable),
        ("door vs frame", door, frame), ("door vs cover", door, cover), ("door vs dock", door, dock),
        ("sled vs frame", sled, frame), ("sled vs cover", sled, cover),
        ("UKey vs frame", ukey_ref, frame), ("UKey vs cover", ukey_ref, cover),
        ("UKey vs door", ukey_ref, door), ("UKey vs sled", ukey_ref, sled),
        ("hw_304 vs frame", hw_304, frame), ("hw_304 vs cover", hw_304, cover),
        ("hw_304 vs door", hw_304, door), ("hw_304 vs sled", hw_304, sled),
        ("spring_pad vs frame", spring_pad, frame), ("spring_pad vs sleeve", spring_pad, sleeve),
        ("spring_pad vs cover", spring_pad, cover),
    ]:
        ov = common_volume(a, b)
        assert ov < 0.05, f"Overlap {label}: {ov:.4f} mm³"

    # 2) REAL-CAMERA EMPTY-BAY + LOADED KINEMATIC PROOFS!
    # 2a) EMPTY-BAY INWARD STOP PROOF: pushing closed door inward (Rot(+3.0°) around hinge) MUST hard-hit doorframe rabbet!
    empty_inward_block = common_volume(frame, Pos(0, HINGE_Y, HINGE_Z) * Rot(+3.0, 0, 0) * Pos(0, -HINGE_Y, -HINGE_Z) * door)
    assert empty_inward_block > 25.0, f"Empty door can fall inward into bay! block={empty_inward_block:.2f} mm³"

    # 2b) OUTWARD PULL-LOCK PROOF: trying to pull closed door outward (+Y = 1.5 mm) MUST hard-hit top catch bridge!
    pull_block = common_volume(frame, Pos(0, +1.5, 0) * door)
    assert pull_block > 25.0, f"Top L-hook pull-lock too weak: {pull_block:.2f} mm³"

    # 2c) PURE STRAIGHT 1-AXIS LINEAR SLIDE PROOF (`0.0°` tilt — ZERO inward press needed!):
    for dz in (0.0, -0.8, -1.6, -2.4, -SLIDE_STROKE):
        d_slid = Pos(0, 0, dz) * door
        assert common_volume(frame, d_slid) < 0.05, f"Pure straight slide blocked by frame at dz={dz}"
        assert common_volume(cover, d_slid) < 0.05, f"Pure straight slide blocked by cover at dz={dz}"
        assert common_volume(hinge_pins, d_slid) < 0.05, f"Pure straight slide blocked by pins at dz={dz}"

    # 2d) FULL 0°..95° FLIP-OPEN PROOF from slid-down state!
    door_slid = Pos(0, 0, -SLIDE_STROKE) * door
    for deg in (2.0, 8.0, 20.0, 40.0, 65.0, 95.0):
        d_rot = Pos(0, HINGE_Y, HINGE_Z) * Rot(-deg, 0, 0) * Pos(0, -HINGE_Y, -HINGE_Z) * door_slid
        assert common_volume(frame, d_rot) < 0.05, f"Slid door hit frame during flip at {deg}°"
        assert common_volume(cover, d_rot) < 0.05, f"Slid door hit cover during flip at {deg}°"
        assert common_volume(hinge_pins, d_rot) < 0.05, f"Slid door hit pins during flip at {deg}°"

    # 3) Capped UKey pull-out & anti-jam linear piston eject stroke (+11.0 mm) + hard stop!
    for dy in (0.0, 5.0, 15.0, 35.0, 62.0):
        assert common_volume(frame, Pos(0, dy, 0) * ukey_ref) < 0.001, f"UKey pull-out blocked at dy={dy}"
        assert common_volume(cover, Pos(0, dy, 0) * ukey_ref) < 0.001, f"UKey pull-out blocked by cover at dy={dy}"
    for dy in (0.0, 4.0, 8.0, 10.9):
        assert common_volume(frame, Pos(0, dy, 0) * sled) < 0.001, f"Guided sled blocked at dy={dy}"
    assert common_volume(frame, Pos(0, 13.0, 0) * sled) > 5.0, "Guided sled hard stop failed!"

    # 4) Full -X kinematic cable drop-in proof!
    for dx in (0.0, -1.0, -3.0, -6.0, -10.0, -16.0, -24.0, -32.0):
        assert common_volume(frame, Pos(dx, 0, 0) * exo_cable) < 0.001, f"DFA cable blocked at dx={dx}"
        assert common_volume(frame, Pos(dx, 0, 0) * wifi_pro) < 0.001, f"DFA wifi blocked at dx={dx}"
        assert common_volume(frame, Pos(dx, 0, 0) * sleeve) < 0.001, f"DFA sleeve blocked at dx={dx}"

    # 5) Anti-reversal + socket push-in stops + dock lift-out!
    exo_y_mid = (EXO_Y_MIN + EXO_Y_MAX) / 2.0
    exo_flipped = Pos(0, exo_y_mid, 0) * Rot(0, 0, 180) * Pos(0, -exo_y_mid, 0) * (frame + cover)
    flip_ov = common_volume(dock, Pos(0, 0, DOCK_Z_TOP - 10.0) * exo_flipped)
    assert flip_ov > 60.0

    stop_pos_y = B(-4.0, +4.0, RECEP_Y + 1.35, RECEP_Y + 2.75, RECEP_Z1 + 0.1, BOT_WIRE_Z0 - 0.8)
    stop_neg_y = B(-4.0, +4.0, RECEP_Y - 2.75, RECEP_Y - 1.35, RECEP_Z1 + 0.1, BOT_WIRE_Z0 - 0.8)
    assert common_volume(frame, stop_pos_y) / stop_pos_y.volume > 0.999
    assert common_volume(frame, stop_neg_y) / stop_neg_y.volume > 0.999

    for dx in (2.0, 8.0, 16.0, 26.0):
        assert common_volume(dock, Pos(dx, 0, 0) * holder) < 0.001
    for dz in (1.0, 15.0, 50.0, 95.0):
        assert common_volume(dock, Pos(0, 0, dz) * frame) < 0.001
        assert common_volume(dock, Pos(0, 0, dz) * cover) < 0.001
        assert common_volume(dock, Pos(0, 0, dz) * door) < 0.001

    print(f"[PASS] REV 7 ALL CLEAR | 24.8x87.4x143.6 mm | UKey Bay 63.30x22.35x11.70 mm | Empty-Stop={empty_inward_block:.1f} mm³ | Pull-Lock={pull_block:.1f} mm³ | Tested 2.85 mm Magnet Gap!")


def export_all(frame, cover, dock, holder, sleeve, spring_pad, door, sled, dummy_ukey, wifi_pro, usbc, ukey_ref, hw_304):
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)

    parts = [
        ("01_exo_frame", frame, Color(0.24, 0.29, 0.33)),
        ("02_exo_cover", cover, Color(0.35, 0.41, 0.46)),
        ("03_dock_slot", dock, Color(0.76, 0.78, 0.77)),
        ("04_dock_plug_holder", holder, Color(0.28, 0.50, 0.46)),
        ("05_tpu_inner_sleeve", sleeve, Color(0.14, 0.17, 0.20)),
        ("06_optional_wifi3_spring_pad", spring_pad, Color(0.90, 0.46, 0.14)),
        ("07_ukey_door", door, Color(0.84, 0.32, 0.24)),
        ("08_ukey_eject_sled", sled, Color(0.85, 0.68, 0.20)),
    ]
    asm_children = []
    for label, shape, col in parts:
        s = shape.moved(Location())
        s.label = label
        s.color = col
        export_step(s, STEP_DIR / f"{label}.step")
        if label == "06_optional_wifi3_spring_pad":
            s_asm = shape.moved(Location((-38.0, 0, 0)))
            s_asm.label = "OPT_06_wifi3_spring_pad"
            s_asm.color = col
            asm_children.append(s_asm)
        else:
            asm_children.append(s)

    # Export open-top dummy UKey STEP standalone (not cluttering assembly)
    s_dum = dummy_ukey.moved(Location())
    s_dum.label = "09_dummy_ukey_open"
    s_dum.color = Color(0.22, 0.62, 0.86)
    export_step(s_dum, STEP_DIR / "09_dummy_ukey_open.step")

    for label, shape, col in [
        ("REF_WiFi3_Pro_18p28mm", wifi_pro, Color(0.18, 0.36, 0.56, 0.75)),
        ("REF_TypeC_Hardware", usbc, Color(0.72, 0.46, 0.24, 0.90)),
        ("REF_UKey_NETCA_Capped_62p5x20p8x10p6", ukey_ref, Color(0.22, 0.56, 0.80, 0.85)),
        ("REF_304_2xPin3x10_Spring_2xMag6x3", hw_304, Color(0.82, 0.85, 0.88, 0.95)),
    ]:
        s = shape.moved(Location())
        s.label = label
        s.color = col
        asm_children.append(s)

    export_step(Compound(label="ExoV3_Lite_Assembly", children=asm_children), OUT_DIR / "assembly_exo_v3_lite.step")

    oriented_map = [
        ("01_exo_frame", Rot(0, 90, 0) * frame),
        ("02_exo_cover", Rot(0, -90, 0) * cover),
        ("03_dock_slot", dock),
        ("04_dock_plug_holder", Rot(0, 90, 0) * holder),
        ("05_tpu_inner_sleeve", Rot(0, 90, 0) * sleeve),
        ("06_optional_wifi3_spring_pad", Rot(0, 90, 0) * spring_pad),
        ("07_ukey_door", Rot(0, -90, 0) * door),                       # FLAT ON X=-8.90 -> 45° bevel wing, 0 supports!
        ("08_ukey_eject_sled", sled),
        ("09_dummy_ukey_open", dummy_ukey),                            # Open-top 1:1 proxy (0° walls, 0 supports!)
    ]

    print("--- Exported STLs & Weight Estimates (3 walls 15% infill rigid / 96% thin TPU) ---")
    tot_exo_absgf = 0.0
    tot_exo_petg = 0.0
    for name, oriented in oriented_map:
        bb = oriented.bounding_box()
        placed = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * oriented
        target = STL_DIR / f"{name}.stl"
        export_stl(placed, target, tolerance=0.05, angular_tolerance=0.10)
        mesh = trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split()) == 1, f"Not watertight: {name}"
        vol = mesh.volume / 1000.0
        ext = mesh.extents
        if "tpu" in name or "spring_pad" in name:
            wt = vol * 0.96 * 1.22
            print(f"  {name:30s} {ext[0]:5.1f}x{ext[1]:5.1f}x{ext[2]:5.1f} mm | {vol:5.1f} cm³ | TPU 95A HF ≈ {wt:4.1f} g")
            if name == "05_tpu_inner_sleeve":
                tot_exo_absgf += wt
                tot_exo_petg += wt
        else:
            w_petg = vol * 0.65 * 1.27
            w_absgf = vol * 0.65 * 1.08
            if name == "09_dummy_ukey_open":
                w_petg = vol * 0.96 * 1.27
                w_absgf = vol * 0.96 * 1.08
            print(f"  {name:30s} {ext[0]:5.1f}x{ext[1]:5.1f}x{ext[2]:5.1f} mm | {vol:5.1f} cm³ | PETG ≈ {w_petg:5.1f} g | ABS-GF/ASA ≈ {w_absgf:5.1f} g")
            if name in ("01_exo_frame", "02_exo_cover", "07_ukey_door", "08_ukey_eject_sled"):
                tot_exo_absgf += w_absgf
                tot_exo_petg += w_petg
    print(f"  => Full Exoskeleton (Frame + Cover + Rabbet-Mag Door + Linear Sled + TPU Sleeve): PETG ≈ {tot_exo_petg:.0f} g | ABS-GF/ASA ≈ {tot_exo_absgf:.0f} g")

    # Plate 1 (Rigid All-in-One + Open-Top Dummy UKey, 0 Supports)
    pack_x2d_3mf(
        "exo_v3_lite_X2D.3mf",
        [
            ("03_dock_slot", 34.0, 58.0),
            ("09_dummy_ukey_open", 34.0, 152.0),
            ("04_dock_plug_holder", 96.0, 26.0),
            ("07_ukey_door", 136.0, 26.0),
            ("08_ukey_eject_sled", 174.0, 26.0),
            ("01_exo_frame", 156.0, 108.0),
            ("02_exo_cover", 156.0, 202.0),
        ],
    )
    # Plate 2 (TPU 95A HF Sleeve + Optional WiFi 3 Spring Pad, 0 Supports)
    pack_x2d_3mf(
        "exo_v3_lite_tpu_X2D.3mf",
        [
            ("05_tpu_inner_sleeve", 128.0, 90.0),
            ("06_optional_wifi3_spring_pad", 128.0, 160.0),
        ],
    )


def pack_x2d_3mf(filename: str, layout: list[tuple[str, float, float]]):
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

    baseline = OUT_DIR.parent / "single-slot-mag-latch-v3/fit-test/single-slot-mag-latch-v3-PLA-fit-test.3mf"
    settings = json.loads(ZipFile(baseline).read("Metadata/project_settings.config")) if baseline.exists() else {}
    settings.update(enable_support="0", wall_loops="3", sparse_infill_density="15%")
    with ZipFile(OUT_DIR / filename, "w", ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>')
        zf.writestr("_rels/.rels", '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        zf.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))
        zf.writestr("Metadata/model_settings.config", ET.tostring(config))
        zf.writestr("Metadata/project_settings.config", json.dumps(settings))


def render_sections(frame, cover, dock, holder, sleeve, spring_pad, door, sled, ukey_ref, hw_304):
    from PIL import Image, ImageDraw

    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    def to_tm(shape):
        verts, faces = shape.tessellate(0.08, 0.15)
        return trimesh.Trimesh(vertices=np.array([[p.X, p.Y, p.Z] for p in verts]), faces=np.array(faces), process=False)

    door_open75 = Pos(0, HINGE_Y, HINGE_Z) * Rot(-75.0, 0, 0) * Pos(0, -HINGE_Y, -HINGE_Z) * (Pos(0, 0, -SLIDE_STROKE) * door)

    meshes = [
        ("Dock", to_tm(dock), (175, 182, 178)),
        ("PlugHolder", to_tm(holder), (65, 135, 120)),
        ("ExoFrame", to_tm(frame), (45, 70, 95)),
        ("ExoCover", to_tm(cover), (155, 85, 50)),
        ("TPU_Sleeve", to_tm(sleeve), (35, 145, 95)),
        ("SpringPad", to_tm(spring_pad), (235, 120, 25)),
        ("DoorClosed", to_tm(door), (215, 55, 55)),
        ("DoorOpen75", to_tm(door_open75), (230, 140, 140)),
        ("EjectSled", to_tm(sled), (210, 165, 30)),
        ("UKeyCap", to_tm(ukey_ref), (50, 145, 215)),
        ("304+Mag6x3", to_tm(hw_304), (90, 95, 105)),
    ]

    def draw_sec(title, fname, origin, normal, u_ax, v_ax, bu, bv):
        W, H = 1280, 920
        img = Image.new("RGB", (W, H), (248, 249, 246))
        draw = ImageDraw.Draw(img)
        pad_px = 75
        scale = min((W - 2 * pad_px) / (bu[1] - bu[0]), (H - 2 * pad_px) / (bv[1] - bv[0]))
        ox, oy = (W - (bu[1] - bu[0]) * scale) / 2 - bu[0] * scale, (H + (bv[1] - bv[0]) * scale) / 2 + bv[0] * scale
        to_px = lambda u, v: (ox + u * scale, oy - v * scale)
        for gu in range(int(math.floor(bu[0] / 5) * 5), int(math.ceil(bu[1] / 5) * 5) + 1, 5):
            draw.line([to_px(gu, bv[0]), to_px(gu, bv[1])], fill=(210, 218, 212) if gu % 10 == 0 else (232, 236, 232), width=1)
        for gv in range(int(math.floor(bv[0] / 5) * 5), int(math.ceil(bv[1] / 5) * 5) + 1, 5):
            draw.line([to_px(bu[0], gv), to_px(bu[1], gv)], fill=(210, 218, 212) if gv % 10 == 0 else (232, 236, 232), width=1)
        u_v, v_v, n_v, o_v = map(lambda x: np.array(x, float), (u_ax, v_ax, normal, origin))
        for _, m, col in meshes:
            lines = trimesh.intersections.mesh_plane(m, plane_normal=n_v, plane_origin=o_v)
            if lines is not None and len(lines):
                for p0, p1 in lines:
                    draw.line([to_px(float(np.dot(p0, u_v)), float(np.dot(p0, v_v))), to_px(float(np.dot(p1, u_v)), float(np.dot(p1, v_v)))], fill=col, width=3)
        draw.text((24, 16), title, fill=(25, 35, 35))
        lx = 16
        for lbl, _, col in meshes:
            draw.rectangle([lx, H - 36, lx + 14, H - 22], fill=col)
            draw.text((lx + 18, H - 35), lbl, fill=(30, 35, 35))
            lx += 113
        img.save(PREVIEW_DIR / fname)

    draw_sec("Rev7 YZ @ X=-3.4 mm (Capped NETCA 62.5x20.8 mm Bay + Smooth L-Hook + Straight -3.1 mm Slide + 75 deg Flip)", "sec_yz_slide_flip_zoom.png", [-3.4, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], (-40, 72), (-8, 42))
    draw_sec("Rev7 XY @ Z=24.1 mm (Compact 87.4 mm Shell + Tested 2.85 mm Magnet Gap + 2.58 mm Solid Stop Wall)", "sec_xy_rabbet_magnet.png", [0, 0, MAG_CZ], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-24, 24))
    draw_sec("Rev7 XY @ Z=9.2 mm (Anti-Jam 12 mm Linear Piston Rail L/W=2.40 + Tight-Tucked Socket + Seamless Front)", "sec_xy_linear_piston.png", [0, 0, 9.2], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-24, 24))
    draw_sec("Rev7 XY @ Z=3.3 mm (Twin Uncut D3x10 mm 304 Stainless Pins Inside Solid Cover & Frame)", "sec_xy_twin_hinge_pins.png", [0, 0, 3.3], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-24, 24))


def main():
    print("Building Exo v3 Lite Rev 7 (Ultra-Compact 24.8x87.4x143.6 mm for Capped NETCA UKey + Tested 2.85 mm Magnet)...")
    frame = make_exo_frame()
    cover = make_exo_cover()
    dock = make_dock_slot()
    holder = make_dock_plug_holder()
    sleeve = make_tpu_inner_sleeve()
    spring_pad = make_optional_wifi3_spring_pad()
    door = make_ukey_door()
    sled = make_ukey_eject_sled()
    dummy_ukey = make_dummy_ukey_open()
    wifi_pro, wifi_w3, usbc, exo_cable, ukey_ref, hw_304, hinge_pins = make_reference_parts()

    verify_all(frame, cover, dock, holder, sleeve, spring_pad, door, sled, dummy_ukey, wifi_pro, wifi_w3, exo_cable, ukey_ref, hw_304, hinge_pins)
    export_all(frame, cover, dock, holder, sleeve, spring_pad, door, sled, dummy_ukey, wifi_pro, usbc, ukey_ref, hw_304)
    render_sections(frame, cover, dock, holder, sleeve, spring_pad, door, sled, ukey_ref, hw_304)
    print("Done! Open cad/exo_v3_lite/assembly_exo_v3_lite.step directly in FreeCAD.")


if __name__ == "__main__":
    main()
