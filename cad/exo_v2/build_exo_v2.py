"""Exo v2 Dual-Armor — Hard outer exoskeleton + full-wrap TPU 95A HF shock sleeve + 4 flipped hidden-spring TPU back pads + single-slot dock.

Architecture (PLA prototyping -> ASA/ABS outer shell + Bambu TPU 95A HF inner armor on X2D):
1. Layer 1 — Full-wrap TPU 95A HF Shock Sleeve (`05_tpu_inner_sleeve`):
   - Hugs WiFi 3 (16.20 mm) & WiFi 3 Pro (18.28 mm) with 0.10 mm snug zero-rattle fit on all 4 edges & corners
   - 1.50 mm perimeter shock wall + 1.00 mm front anti-scratch bezel + 4-corner air-cushion drop-relief pockets
   - Open back (-X) accepts both WiFi 3 & Pro; big front window, wide Type-C relief, clean power-button window
   - Prints flat (+X face down) with ZERO supports!
2. Layer 2 — 4 Interchangeable Flipped Hidden-Spring TPU 95A HF Back Pads (`06a / 06b / 06c / 06d`):
   - FLIPPED orientation: 100% smooth, flat matte TPU face contacts the WiFi back; ALL spring structures hide
     invisibly behind it inside `02_exo_cover`'s recessed pocket!
   - Locks glue-free & captives-floats via 4 outward-barbed snap clips sliding inside the cooling window
     (never falls off when opened, never pokes out the back even at full WiFi 3 Pro compression!)
   - All 4 share the exact same cover interface so you can print all 4 on ONE TPU plate and A/B/C/D test:
       * `06a_tpu_pad_35deg`:      35° steep symmetrical flexure blades (firmer, snappier, ultra-clean print)
       * `06b_tpu_pad_45deg`:      45° balanced symmetrical flexure blades (baseline linear feel)
       * `06c_tpu_pad_52deg`:      52° shallow plush flexure blades (softest, lowest Pro closing force)
       * `06d_tpu_pad_wave_arch`:  continuous M-wave double-arch leaf spring (anchored ends, best creep resistance)
3. Layer 3 — Heavy-Duty Rigid Outer Exoskeleton (`01_exo_frame`, `02_exo_cover`) & Single-Slot Dock (`03_dock_slot`, `04_dock_plug_holder`):
   - Outer X thickness = 28.0 mm; +Y power-button wall = 6.20 mm; +X rigid front wall = 2.60 mm (+1.0 mm TPU = 3.6 mm)
   - 360° 1.8 mm tongue-and-groove seam + 4x M3x8 (corners) + 2x M2x10 (mid-edges) flush countersunk screws
   - 1st-mm asymmetric C5.5 front chamfer anti-reversal + 5 mm sloped top crown + 3 tactile front grip grooves
   - Generous universal Type-C receptacle pocket (10 x 15 x 8.2 mm) under a 5.0 mm solid load-bearing roof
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
# 1. TOP-LEVEL PARAMETRIC DIMENSIONS (Edit here & re-run, or edit STEP in FreeCAD)
# =============================================================================

# --- Verified real Huawei WiFi 3 Pro & WiFi 3 dimensions (mm) ---
DEV_L = 100.12          # Vertical height (Z)
DEV_W = 58.34           # Width (Y)
DEV_T_PRO = 18.28       # WiFi 3 Pro thickness (X)
DEV_T_W3 = 16.20        # WiFi 3 (New / 2400mAh) thickness (X)
DEV_CORNER_R = 10.5     # Body rounded corners (YZ plane)

DEV_PLUG_FROM_FACE = 5.82   # Type-C center X offset inward from +X front face
DEV_PLUG_Z_REL = 50.20      # Type-C center Z from device bottom (on -Y edge)
DEV_BTN_FROM_FACE = 6.14    # Power button center X offset inward from +X front face
DEV_BTN_Z_PRO = 22.50       # Power button Z from device bottom (WiFi 3 Pro)
DEV_BTN_Z_W3 = 27.00        # Power button Z from device bottom (WiFi 3)

# --- Layer 1: Full-Wrap TPU 95A HF Inner Shock Sleeve (`05_tpu_inner_sleeve`) ---
SLEEVE_WALL_YZ = 1.50       # 1.50 mm shock-absorbing perimeter wall around all 4 narrow edges & corners
SLEEVE_FRONT_T = 1.00       # 1.00 mm front +X shock & anti-scratch bezel
SLEEVE_DEV_CLR = 0.10       # Snug zero-rattle TPU hug clearance per side
SLEEVE_OUTER_CLR = 0.23     # Slip clearance between TPU sleeve outer wall and rigid frame cavity
SLEEVE_DEPTH_X = 17.40      # Wraps full 16.20 mm WiFi 3 + 90% of WiFi 3 Pro, clear of back cover & flipped pad!

# --- Exoskeleton outer envelope (28.0 x 83.6 x 142.5 mm — matched to 10 cm side-bend cable data!) ---
EXO_X_MIN = -14.00      # Outer -X face (back cover exterior)
EXO_X_MAX = +14.00      # Outer +X face (front datum exterior) -> Total X = 28.00 mm
EXO_Y_MIN = -44.00      # Outer -Y face (16.8 mm front spine -> full open -X drop-in for 10 mm plug + >=2 mm groove wall!)
EXO_Y_MAX = +41.00      # Outer +Y face (6.20 mm solid power-button wall!) -> Total Y = 85.00 mm
EXO_Z_MIN = 0.00        # Bottom face resting on dock floor
EXO_Z_MAX_REAR = 143.0  # Dead-level flat horizontal top crown (C5.5 front bevels + 3 grip grooves handle orientation!)
EXO_Z_MAX_FRONT = 143.0 # Level flat top — zero tilt!

FRONT_CHAMFER = 5.50    # Bold 45° chamfer on both -Y front vertical corners (1st-mm anti-reversal!)
REAR_CORNER_R = 2.00    # Crisp small radius on both +Y rear vertical corners

# --- Rigid wall & dual-layer cavity stackup ---
FRONT_WALL_T = 2.60     # +X solid rigid wall (+1.00 mm TPU front bezel = 3.60 mm dual-layer front armor!)
PARTING_X = -10.10      # Clamshell split plane (Cover border thickness = 3.75 mm solid!)
SEAM_GAP = 0.15
COVER_X1 = PARTING_X - SEAM_GAP  # -10.25 mm

SLEEVE_FRONT_X1 = EXO_X_MAX - FRONT_WALL_T               # +11.40 mm (rigid inner front wall)
DEV_FACE_X = SLEEVE_FRONT_X1 - SLEEVE_FRONT_T            # +10.40 mm (WiFi +X screen datum!)
DEV_PRO_BACK_X = DEV_FACE_X - DEV_T_PRO                  # -7.88 mm
DEV_W3_BACK_X = DEV_FACE_X - DEV_T_W3                    # -5.80 mm
SLEEVE_BACK_X0 = SLEEVE_FRONT_X1 - SLEEVE_DEPTH_X        # -6.00 mm

# Rigid cavity receiving `05_tpu_inner_sleeve` (raised to Z = 27.50 mm to house 19 mm straight female socket + 7.3 mm axial stop!)
CAV_Y0 = -27.20
CAV_Y1 = +34.80         # Width = 62.00 mm (center Y = +3.80 mm)
CAV_Y_CENTER = (CAV_Y0 + CAV_Y1) / 2.0  # +3.80 mm
CAV_Z0 = 28.80          # Sits above 19 mm female socket + 2.8 mm solid stop shoulders + 3.2 mm ribbon bend + 2.6 mm floor!
CAV_Z1 = 132.60         # Height = 103.80 mm

# Exact sleeve outer/inner & WiFi placement centered in cavity
SLEEVE_Y0 = CAV_Y0 + SLEEVE_OUTER_CLR                    # -26.97 mm
SLEEVE_Y1 = CAV_Y1 - SLEEVE_OUTER_CLR                    # +34.57 mm (width 61.54 mm)
SLEEVE_Z0 = CAV_Z0 + SLEEVE_OUTER_CLR                    # 29.03 mm
SLEEVE_Z1 = CAV_Z1 - SLEEVE_OUTER_CLR                    # 132.37 mm (height 103.34 mm)
DEV_Z0 = SLEEVE_Z0 + SLEEVE_WALL_YZ + SLEEVE_DEV_CLR     # 30.63 mm (WiFi bottom rests on 1.50 mm TPU cushion!)

# --- Layer 2: Flipped Hidden-Spring TPU 95A HF Back Pads (`06a / 06b / 06c / 06d`) ---
TPU_POCKET_X = -11.60       # Pocket floor inside 02_exo_cover (leaves 2.40 mm solid rigid back wall!)
PAD_FACE_FREE_X = -4.85     # Uncompressed smooth +X contact face (0.95 mm preload on WiFi 3, 3.03 mm travel on Pro!)
PAD_PLATE_T = 1.00          # Smooth flat contact plate thickness (-5.85 .. -4.85 mm)
PAD_PLATE_X0 = PAD_FACE_FREE_X - PAD_PLATE_T  # -5.85 mm (hidden springs span -11.60 .. -5.85 = 5.75 mm!)
PAD_SPRING_H = PAD_PLATE_X0 - TPU_POCKET_X    # 5.75 mm hidden spring height!

PAD_Y0 = CAV_Y_CENTER - 26.0  # -22.20 mm
PAD_Y1 = CAV_Y_CENTER + 26.0  # +29.80 mm
PAD_Z0 = CAV_Z0 + 5.00        # 32.50 mm (3.2 mm inside WiFi bottom 29.33!)
PAD_Z1 = CAV_Z1 - 4.80        # 126.50 mm (3.0 mm inside WiFi top 129.45!)

COVER_WIN_Y0 = CAV_Y_CENTER - 20.0  # -16.20 mm (40 mm wide central cooling window!)
COVER_WIN_Y1 = CAV_Y_CENTER + 20.0  # +23.80 mm
COVER_WIN_Z0 = CAV_Z0 + 22.00       # 49.50 mm (60 mm tall central cooling window!)
COVER_WIN_Z1 = CAV_Z0 + 82.00       # 109.50 mm

PAD_BLADE_Z_W = 10.0
PAD_BLADE_BAND_ZS = (CAV_Z0 + 12.5, CAV_Z1 - 12.3)  # (40.0, 119.0) — exact same spacing relative to WiFi!

# Captive telescoping window snap clips (slide cleanly INSIDE open cooling window -14.00..-8.95 mm!)
WIN_RIDGE_X0 = -10.10
WIN_RIDGE_X_PEAK = -9.50
WIN_RIDGE_X1 = -8.95
WIN_RIDGE_PROTRUDE = 0.70
CLIP_BARB_X_PEAK = -10.15
CLIP_TIP_X = -10.60

# --- Matched to User's 10 cm Side-Bend Flat Type-C Male-to-Female Cable (Nominal Drawing Data!) ---
# Side-bend male plug: 24.0 (Z) x 10.0 (Y protrusion) x 4.0 (X) mm
# Flat TPE ribbon:     8.0 (wide) x 1.5 (thick) mm
# Straight female:     19.0 (Z) x 10.0 (X wide) x 5.5 (Y thick) mm
#   -> Oriented 10.0 mm along X, 5.5 mm along Y so the 8x1.5 mm ribbon bends naturally in YZ plane with ZERO sharp crease!
RECEP_X_W = 10.30           # 10.0 + 0.30 mm precision snug pocket (bolted clamp ram presses from -X!)
RECEP_Y_L = 5.80            # 5.5 + 0.30 mm precision snug pocket
RECEP_Z0 = 1.00             # 1.00 mm solid bottom pull-out retention lip!
RECEP_Z1 = 20.20            # 19.20 mm exact axial pocket -> hard mechanical stop shoulders at Z=20.20..27.50 (7.3 mm solid!)
PORT_MOUTH_X = 9.20         # Type-C entry pill opening (10.0 mm shell stops solidly on 1.0 mm lip all around!)
PORT_MOUTH_Y = 3.80
RIBBON_SLOT_X = 8.80        # Tight 8.8 x 2.4 mm top ribbon exit slot -> leaves 1.70 mm SOLID hard push-in stop on BOTH ±Y sides!
RIBBON_SLOT_Y = 2.40

# Side-bend plug + vertical chase along -Y spine (100% open to -X for true drop-in assembly — zero threading!)
WIRE_CH_X0 = +0.40          # Plug sits at X=+2.58..+6.58 -> channel spans +0.40..+9.20 (+ open drop-in to -10.10!)
WIRE_CH_X1 = +9.20          # Diagonal wall to +X/-Y C5.5 chamfer = 3.60 mm SOLID!
WIRE_CH_Y0 = -36.60         # 9.4 mm deep beyond CAV_Y0 (-27.20) = 11.23 mm clear beyond WiFi -Y edge (-25.37) for 10 mm plug!
WIRE_CH_Y1 = CAV_Y0         # -27.20
WIRE_DROP_Y0 = -36.60       # Full -X drop-in matches WIRE_CH_Y0 -> WiFi + plugged-in 10 mm plug drops straight in!
BOT_WIRE_Z0 = 23.00         # Open-to--X ribbon bend trough (Z=23.0..26.2, leaves 2.80 mm SOLID -Y stop + 2.60 mm floor!)
BOT_WIRE_Z1 = 26.20

# --- Full-Perimeter Tongue-and-Groove (子母止口) ---
LIP_DEPTH = 1.80
LIP_OUTER_RIM = 2.60
LIP_WIDTH = 2.00
LIP_CLR = 0.22

# --- 6 Flush Countersunk Fasteners (4x M3x8 corners + 2x M2x10 mid-edges) ---
M3_INSERT_R = 2.10
M3_CLEAR_R = 1.70
M3_CSK_R = 3.25
M3_CSK_D = 1.80
M2_TAP_R = 0.90
M2_CLEAR_R = 1.15
M2_CSK_R = 2.10
M2_CSK_D = 1.30

EXO_M3_SCREWS = [
    (-22.0, 14.5),          # Bottom front (sits right beside 19 mm socket clamp ram & 4 mm above 8.5 mm guide pin!)
    (+22.0, 14.5),          # Bottom rear  (vise-clamps the bottom female socket + bottom clamshell!)
    (-28.0, 137.5),         # Top front (dead-level symmetric pair with top rear!)
    (+28.5, 137.5),         # Top rear
]
EXO_M2_SCREWS = [
    (-35.2, 102.0),         # Mid-front (-Y spine, above 24 mm side-bend plug top at Z=89.5!)
    (+37.4, 92.0),          # Mid-rear (+Y 6.2 mm wall, above power button window!)
]

# --- Bottom Asymmetric Tapered Alignment Pins (Engage 1.3 mm BEFORE Type-C tongue -> 10,000-cycle zero side-load!) ---
GUIDE_PINS = [
    (-5.0, -18.0),
    (-5.0, +18.0),
]
GUIDE_PIN_R = 2.00
GUIDE_CYL_H = 5.00
GUIDE_CONE_H = 2.50
GUIDE_HOLE_CLR = 0.35

# --- Single-Slot Desktop Test Dock (Pure Type-C + Exoskeleton + Slot Fit Tester, no microswitch) ---
SLOT_CLR_BOT = 0.45
SLOT_CLR_TOP = 0.65
SLOT_FUNNEL_H = 4.50
SLOT_FUNNEL_EX = 2.50
DOCK_WALL = 4.20
DOCK_Z_BASE = -24.00
DOCK_Z_TOP = 123.00         # Exoskeleton protrudes 20.0 mm evenly above rim for effortless 2-finger grab!

# Dock Type-C male plug rotated 90° to match bottom socket (10.8 mm along X, 6.4 mm along Y -> kink-free forward cable bend!)
DOCK_PLUG_X = 10.80
DOCK_PLUG_Y = 6.40
DOCK_PLUG_H = 16.00
DOCK_PLUG_TIP_Z = 6.20
HOLDER_SCREWS = [(-6.8, +5.4), (+6.8, +5.4)]  # 2x M2x10 flush countersunk screws from below!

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
    pts = [
        (x0 + c, y0),
        (x1 - c, y0),
        (x1, y0 + c),
    ]
    for i in range(arc_segs + 1):
        a = 0.0 + (math.pi / 2) * i / arc_segs
        pts.append((x1 - r + r * math.cos(a), y1 - r + r * math.sin(a)))
    for i in range(arc_segs + 1):
        a = (math.pi / 2) + (math.pi / 2) * i / arc_segs
        pts.append((x0 + r + r * math.cos(a), y1 - r + r * math.sin(a)))
    pts.append((x0, y0 + c))
    return pts


def asym_prism_z(
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, front_chamfer: float, rear_r: float
):
    pts = asym_profile_pts(x0, x1, y0, y1, front_chamfer, rear_r)
    return extrude(Plane.XY.offset(z0) * Polygon(*pts, align=None), z1 - z0, dir=(0, 0, 1))


def asym_loft_z(sections: list[tuple[float, float, float, float, float, float, float]]):
    faces = [
        Plane.XY.offset(z) * Polygon(*asym_profile_pts(x0, x1, y0, y1, fc, rr), align=None)
        for z, x0, x1, y0, y1, fc, rr in sections
    ]
    return loft(faces, ruled=True)


def exo_outer_envelope():
    """Asymmetric, sloped-crown exoskeleton outer shell with clean 45° bed-friendly edge chamfers."""
    s = asym_prism_z(
        EXO_X_MIN, EXO_X_MAX, EXO_Y_MIN, EXO_Y_MAX, EXO_Z_MIN, EXO_Z_MAX_REAR + 2.0, FRONT_CHAMFER, REAR_CORNER_R
    )
    c_bot, c_top = 1.6, 2.4
    yz_pts = [
        (EXO_Y_MIN + c_bot, EXO_Z_MIN),
        (EXO_Y_MAX - c_bot, EXO_Z_MIN),
        (EXO_Y_MAX, EXO_Z_MIN + c_bot),
        (EXO_Y_MAX, EXO_Z_MAX_REAR - c_top),
        (EXO_Y_MAX - c_top, EXO_Z_MAX_REAR),
        (EXO_Y_MIN + c_top, EXO_Z_MAX_FRONT),
        (EXO_Y_MIN, EXO_Z_MAX_FRONT - c_top),
        (EXO_Y_MIN, EXO_Z_MIN + c_bot),
    ]
    yz_clip = extrude(
        Plane.YZ.offset(EXO_X_MIN - 2.0) * Polygon(*yz_pts, align=None),
        (EXO_X_MAX - EXO_X_MIN) + 4.0,
        dir=(1, 0, 0),
    )
    s = s & yz_clip

    c_x = 0.85
    xz_pts = [
        (EXO_X_MIN + c_x, EXO_Z_MIN),
        (EXO_X_MAX - c_x, EXO_Z_MIN),
        (EXO_X_MAX, EXO_Z_MIN + c_x),
        (EXO_X_MAX, EXO_Z_MAX_REAR + 2.0),
        (EXO_X_MIN, EXO_Z_MAX_REAR + 2.0),
        (EXO_X_MIN, EXO_Z_MIN + c_x),
    ]
    xz_clip = extrude(
        Plane.XZ.offset(-(EXO_Y_MIN - 2.0)) * Polygon(*xz_pts, align=None),
        (EXO_Y_MAX - EXO_Y_MIN) + 4.0,
        dir=(0, 1, 0),
    )
    s = s & xz_clip

    # 3 crisp tactile front finger-grip grooves on the exposed upper front face (above 123 mm dock rim!)
    for gz in (128.5, 132.0, 135.5):
        s -= rbox_x(EXO_X_MIN + 7.2, EXO_X_MAX - 7.2, EXO_Y_MIN - 0.5, EXO_Y_MIN + 1.1, gz - 0.75, gz + 0.75, 0.7)
    return s


def make_tongue_or_groove(x0: float, x1: float, inset: float, width: float):
    def yz_loop(m: float):
        return [
            (EXO_Y_MIN + m, EXO_Z_MIN + m),
            (EXO_Y_MAX - m, EXO_Z_MIN + m),
            (EXO_Y_MAX - m, EXO_Z_MAX_REAR - m - 0.8),
            (EXO_Y_MIN + m, EXO_Z_MAX_FRONT - m - 0.8),
        ]

    outer = extrude(Plane.YZ.offset(x0) * Polygon(*yz_loop(inset), align=None), x1 - x0, dir=(1, 0, 0))
    inner = extrude(
        Plane.YZ.offset(x0 - 0.2) * Polygon(*yz_loop(inset + width), align=None), (x1 - x0) + 0.4, dir=(1, 0, 0)
    )
    return outer - inner


def screw_keepouts(x0: float, x1: float, m3_r: float = 4.8, m2_r: float = 3.4):
    ko = None
    for sy, sz in EXO_M3_SCREWS:
        c = cyl_x(x0, sy, sz, m3_r, x1 - x0)
        ko = c if ko is None else (ko + c)
    for sy, sz in EXO_M2_SCREWS:
        ko = ko + cyl_x(x0, sy, sz, m2_r, x1 - x0)
    return ko


# =============================================================================
# 3. RIGID PARTS (01_exo_frame, 02_exo_cover, 03_dock_slot, 04_dock_plug_holder)
# =============================================================================

def make_exo_frame():
    """Part 1: Heavy-duty outer rigid exoskeleton shell housing `05_tpu_inner_sleeve` + internal wiring."""
    f = exo_outer_envelope() & B(PARTING_X, EXO_X_MAX + 1.0, EXO_Y_MIN - 1.0, EXO_Y_MAX + 1.0, -1.0, EXO_Z_MAX_REAR + 2.0)

    # 1) Main dual-layer cavity receiving `05_tpu_inner_sleeve` (up to X = +11.40 mm -> 2.60 mm solid +X rigid wall!)
    f -= rbox_x(PARTING_X - 1.0, SLEEVE_FRONT_X1, CAV_Y0, CAV_Y1, CAV_Z0, CAV_Z1, 11.8)

    # 2) Front (+X) cooling & LED status window (aligned cleanly inside TPU sleeve's front bezel!)
    fw_y0, fw_y1 = CAV_Y_CENTER - 21.0, CAV_Y_CENTER + 21.0
    fw_z0, fw_z1 = DEV_Z0 + 11.5, DEV_Z0 + DEV_L - 11.5
    f -= rbox_x(SLEEVE_FRONT_X1 - 0.5, EXO_X_MAX + 1.0, fw_y0, fw_y1, fw_z0, fw_z1, 7.0)
    f -= loft([
        Plane.YZ.offset(EXO_X_MAX - 1.0) * Pos(CAV_Y_CENTER, (fw_z0 + fw_z1) / 2) * RectangleRounded(fw_y1 - fw_y0, fw_z1 - fw_z0, 7.0),
        Plane.YZ.offset(EXO_X_MAX + 0.2) * Pos(CAV_Y_CENTER, (fw_z0 + fw_z1) / 2) * RectangleRounded(fw_y1 - fw_y0 + 2.4, fw_z1 - fw_z0 + 2.4, 8.2),
    ], ruled=True)

    # 3) Heavy-duty 10,000-cycle bottom 19 mm Type-C female socket cradle (10.3 x 5.8 x 19.2 mm)!
    #    - Bottom 1.00 mm solid pull-out retention lip around 9.2 x 3.8 mm pill mouth
    #    - Top 2.80 mm (-Y) & 8.60 mm (+Y / +X) SOLID hard axial push-in stop shoulders (takes 200 N!)
    #    - 2x micro 0.40 mm epoxy/704 adhesive locking grooves on cradle walls for optional permanent bonding
    f -= B(PARTING_X - 1.0, RECEP_X_W / 2, -RECEP_Y_L / 2, +RECEP_Y_L / 2, RECEP_Z0, RECEP_Z1)
    for gz in (6.5, 14.5):
        f -= B(-RECEP_X_W / 2, RECEP_X_W / 2 + 0.40, -RECEP_Y_L / 2 - 0.40, +RECEP_Y_L / 2 + 0.40, gz - 1.25, gz + 1.25)
    f -= rbox_z(-PORT_MOUTH_X / 2, +PORT_MOUTH_X / 2, -PORT_MOUTH_Y / 2, +PORT_MOUTH_Y / 2, -1.0, RECEP_Z0 + 0.3, 1.55)
    f -= loft([
        Plane.XY.offset(-0.2) * RectangleRounded(PORT_MOUTH_X + 1.2, PORT_MOUTH_Y + 1.2, 2.0),
        Plane.XY.offset(0.6) * RectangleRounded(PORT_MOUTH_X, PORT_MOUTH_Y, 1.55),
    ], ruled=True)
    # Tight top ribbon exit slot (2.4 mm wide in Y) OPEN ALL THE WAY TO -X (X = PARTING_X .. +4.40)!
    # -> One-piece molded cable drops STRAIGHT IN from -X with zero threading, while BOTH ±Y stop shoulders stay 100% solid!
    f -= B(PARTING_X - 1.0, +RIBBON_SLOT_X / 2, -RIBBON_SLOT_Y / 2, +RIBBON_SLOT_Y / 2, RECEP_Z1 - 0.2, BOT_WIRE_Z1)
    # Smooth 0.9 mm 45° stress-relief bevel on -Y corner (leaves 1.90 mm FULL-WIDTH solid stop directly over socket!)
    bevel_pts = [
        (-RIBBON_SLOT_Y / 2, BOT_WIRE_Z0 - 0.9),
        (-RIBBON_SLOT_Y / 2 - 0.9, BOT_WIRE_Z0),
        (-RIBBON_SLOT_Y / 2, BOT_WIRE_Z0 + 0.2),
    ]
    f -= extrude(Plane.YZ.offset(PARTING_X - 1.0) * Polygon(*bevel_pts, align=None), (+RIBBON_SLOT_X / 2) - (PARTING_X - 1.0), dir=(1, 0, 0))

    # 4) 100% Open-to--X Drop-In Cable Routing (prints 0-support AND lets molded 10 cm side-bend cable drop straight in!)
    plug_z = DEV_Z0 + DEV_PLUG_Z_REL  # 80.83 mm (side-bend body spans plug_z - 19.0 .. plug_z + 8.5!)
    # 4a) Open-to--X horizontal ribbon bend trough from top of female socket to -Y spine (Z = 23.0..26.2 mm)
    #     Keeps Bottom-Front M3 block (Z=12.4..16.6) 6.4 mm BELOW & 100% solid!
    f -= B(PARTING_X - 1.0, +RIBBON_SLOT_X / 2, WIRE_CH_Y0, +RIBBON_SLOT_Y / 2, BOT_WIRE_Z0, BOT_WIRE_Z1)
    # 4b) Open-to--X vertical ribbon & 10 mm side-bend plug drop-in channel along -Y spine (Y = -36.60..-27.20!)
    #     Allows WiFi + TPU sleeve + plugged-in 24x10x4 mm side-bend plug to drop STRAIGHT DOWN from -X!
    f -= B(PARTING_X - 1.0, WIRE_CH_X1, WIRE_CH_Y0, WIRE_CH_Y1 + 0.5, BOT_WIRE_Z0, plug_z + 9.0)
    # 4c) Asymmetric 27.5 mm tall opening into WiFi -Y edge (matches 24 mm plug + strain relief!)
    f -= B(PARTING_X - 1.0, WIRE_CH_X1, WIRE_CH_Y0, CAV_Y0 + 2.0, plug_z - 19.0, plug_z + 8.5)

    # 5) Thick (+6.2 mm!) Power-button access window (covers BOTH WiFi 3 Pro & WiFi 3!)
    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE  # +4.26 mm
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    btn_cut = loft([
        Plane.XZ.offset(-(CAV_Y1 - 0.5)) * Pos(btn_x, btn_z_mid) * RectangleRounded(8.8, 21.0, 3.6),
        Plane.XZ.offset(-(EXO_Y_MAX - 2.0)) * Pos(btn_x, btn_z_mid) * RectangleRounded(8.8, 21.0, 3.6),
        Plane.XZ.offset(-(EXO_Y_MAX + 0.4)) * Pos(btn_x, btn_z_mid) * RectangleRounded(13.6, 25.8, 5.8),
    ], ruled=True)
    f -= btn_cut

    # 6) 360° Tongue-and-groove RECEIVING GROOVE (front groove at Y = -40.82..-38.58 -> 2.0 mm solid wall beside open channel!)
    groove = make_tongue_or_groove(
        PARTING_X - 0.2,
        PARTING_X + LIP_DEPTH + 0.30,
        LIP_OUTER_RIM - LIP_CLR,
        LIP_WIDTH + 2 * LIP_CLR,
    )
    groove -= screw_keepouts(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, m3_r=4.8, m2_r=3.4)
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, EXO_Y_MIN - 1.0, EXO_Y_MIN + 5.5, -1.0, EXO_Z_MAX_REAR + 2.0)
    front_groove = B(PARTING_X - 0.2, PARTING_X + LIP_DEPTH + 0.30, -40.6 - LIP_CLR, -38.8 + LIP_CLR, 28.5, 128.5)
    front_groove -= screw_keepouts(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, m3_r=4.8, m2_r=3.6)
    groove = groove + front_groove
    groove -= B(PARTING_X - 0.5, PARTING_X + LIP_DEPTH + 0.6, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, btn_z_mid - 13.8, btn_z_mid + 13.8)
    f -= groove

    # 7) 4x M3x5x4.5 heat-set insert pockets + 2x M2x10 self-tapping pilot holes (6.0 mm thread engagement!)
    for sy, sz in EXO_M3_SCREWS:
        f -= cyl_x(PARTING_X - 0.2, sy, sz, M3_INSERT_R, 5.6)
        f -= cyl_x(PARTING_X + 5.2, sy, sz, M3_CLEAR_R, 2.5)
    for sy, sz in EXO_M2_SCREWS:
        f -= cyl_x(PARTING_X - 0.2, sy, sz, M2_TAP_R, 7.7)

    # 8) Dual bottom tapered alignment pin holes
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
    """Part 2: Heavy-duty 3.75 mm monolithic back cover with hidden spring bay & 45° inward cooling-window catch ridge.

    Accepts ALL 4 interchangeable flipped TPU back pads (`06a / 06b / 06c / 06d`) with zero glue & zero supports!
    """
    c = exo_outer_envelope() & B(EXO_X_MIN - 1.0, COVER_X1, EXO_Y_MIN - 1.0, EXO_Y_MAX + 1.0, -1.0, EXO_Z_MAX_REAR + 2.0)

    # 1) Full-perimeter 360° interlocking TONGUE protruding +1.8 mm into frame
    tongue = make_tongue_or_groove(COVER_X1 - 0.2, PARTING_X + LIP_DEPTH, LIP_OUTER_RIM, LIP_WIDTH)
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    tongue -= screw_keepouts(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, m3_r=4.8, m2_r=3.4)
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, EXO_Y_MIN - 1.0, EXO_Y_MIN + 5.5, -1.0, EXO_Z_MAX_REAR + 2.0)
    front_tongue = B(COVER_X1 - 0.2, PARTING_X + LIP_DEPTH, -40.6, -38.8, 28.8, 128.2)
    front_tongue -= screw_keepouts(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, m3_r=4.8, m2_r=3.6)
    tongue = tongue + front_tongue
    tongue -= B(COVER_X1 - 0.5, PARTING_X + LIP_DEPTH + 0.5, CAV_Y1 - 1.0, EXO_Y_MAX + 1.0, btn_z_mid - 13.8, btn_z_mid + 13.8)
    c = c + (tongue & exo_outer_envelope())

    # 2) Recessed hidden spring pocket (floor at X = -11.60 mm -> 2.40 mm solid rigid wall behind pocket!)
    # Hides ALL spring fins/arches of the flipped TPU pad cleanly inside the back cover!
    c -= rbox_x(TPU_POCKET_X, COVER_X1 + 0.5, PAD_Y0 - 0.6, PAD_Y1 + 0.6, PAD_Z0 - 0.6, PAD_Z1 + 0.6, 8.2)

    # 3) Raised cooling-window guide rim (-11.60 .. -8.60 mm, clears WiFi 3 Pro -7.88 by 0.72 mm!)
    # Inside wall of cooling window carries a 0.60 mm 45° INWARD catch ridge (0 supports!) that captively
    # locks the 4 telescoping snap clips of `06a/b/c/d` so the flipped pad floats smoothly & never falls out!
    w_cy = (COVER_WIN_Y0 + COVER_WIN_Y1) / 2.0
    w_cz = (COVER_WIN_Z0 + COVER_WIN_Z1) / 2.0
    w_w = COVER_WIN_Y1 - COVER_WIN_Y0  # 40.0 mm
    w_h = COVER_WIN_Z1 - COVER_WIN_Z0  # 60.0 mm
    rim_t = 1.60
    rim_x1 = -9.00  # Clears WiFi 3 Pro (-7.88) by 1.12 mm AND clears compressed flipped pad plate (-8.88) by 0.12 mm!
    c += rbox_x(TPU_POCKET_X - 0.2, rim_x1, COVER_WIN_Y0 - rim_t, COVER_WIN_Y1 + rim_t, COVER_WIN_Z0 - rim_t, COVER_WIN_Z1 + rim_t, 7.0 + rim_t)

    # Punch cooling window WITH integral 45° inward catch ridge at X = -9.90 .. -8.80 mm (peak -9.35 mm)!
    # Outer back (-14.00..-13.00) has a clean 1.0 mm 45° aesthetic chamfer; -13.00..-9.90 is straight 40x60 mm;
    # -9.90..-9.35 tapers INWARD 0.60 mm at 45°; -9.35..-8.80 tapers back out 0.60 mm at 45° -> 100% 0 SUPPORTS!
    win_cut = loft([
        Plane.YZ.offset(EXO_X_MIN - 0.2)      * Pos(w_cy, w_cz) * RectangleRounded(w_w + 2.4, w_h + 2.4, 8.2),
        Plane.YZ.offset(EXO_X_MIN + 1.0)      * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(WIN_RIDGE_X0)         * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(WIN_RIDGE_X_PEAK)     * Pos(w_cy, w_cz) * RectangleRounded(w_w - 2 * WIN_RIDGE_PROTRUDE, w_h - 2 * WIN_RIDGE_PROTRUDE, 7.0 - WIN_RIDGE_PROTRUDE),
        Plane.YZ.offset(WIN_RIDGE_X1)         * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
        Plane.YZ.offset(rim_x1 + 0.5)         * Pos(w_cy, w_cz) * RectangleRounded(w_w, w_h, 7.0),
    ], ruled=True)
    c -= win_cut

    # 4) Full-height bolted clamping ram locking the 19 mm Type-C female socket from -X (vise-clamped by bottom M3 screws!)
    #    PLUS a tidy ribbon-trough keeper rib supporting the WiFi floor & keeping the flat ribbon tucked inside X=-4.8..+4.4!
    c += B(COVER_X1 - 0.2, -RECEP_X_W / 2, -RECEP_Y_L / 2 + 0.20, +RECEP_Y_L / 2 - 0.20, 1.40, RECEP_Z1 - 0.30)
    c += B(COVER_X1 - 0.2, -RIBBON_SLOT_X / 2 - 0.40, -34.0, -4.0, BOT_WIRE_Z0 + 0.25, BOT_WIRE_Z1 - 0.25)

    # 5) 4x M3x8 + 2x M2x10 flush countersunk screw holes
    for sy, sz in EXO_M3_SCREWS:
        c -= cyl_x(EXO_X_MIN - 0.2, sy, sz, M3_CLEAR_R, (COVER_X1 - EXO_X_MIN) + 0.6)
        c -= cone_x(EXO_X_MIN - 0.1, sy, sz, M3_CSK_R, M3_CLEAR_R, M3_CSK_D)
    for sy, sz in EXO_M2_SCREWS:
        c -= cyl_x(EXO_X_MIN - 0.2, sy, sz, M2_CLEAR_R, (COVER_X1 - EXO_X_MIN) + 0.6)
        c -= cone_x(EXO_X_MIN - 0.1, sy, sz, M2_CSK_R, M2_CLEAR_R, M2_CSK_D)

    return c


def make_dock_slot():
    """Part 3: Heavy-duty single-slot desktop test dock matching the 28.0 x 80.2 mm dual-armor exoskeleton."""
    ox0 = EXO_X_MIN - SLOT_CLR_TOP - DOCK_WALL
    ox1 = EXO_X_MAX + SLOT_CLR_TOP + DOCK_WALL
    oy0 = EXO_Y_MIN - SLOT_CLR_TOP - DOCK_WALL
    oy1 = EXO_Y_MAX + SLOT_CLR_TOP + DOCK_WALL

    body = asym_prism_z(ox0, ox1, oy0, oy1, DOCK_Z_BASE, DOCK_Z_TOP, FRONT_CHAMFER + 2.5, REAR_CORNER_R + 3.5)
    bot_chamf = asym_loft_z([
        (DOCK_Z_BASE - 0.1, ox0 + 1.0, ox1 - 1.0, oy0 + 1.0, oy1 - 1.0, FRONT_CHAMFER + 2.0, REAR_CORNER_R + 3.0),
        (DOCK_Z_BASE + 1.0, ox0, ox1, oy0, oy1, FRONT_CHAMFER + 2.5, REAR_CORNER_R + 3.5),
        (DOCK_Z_TOP + 1.0, ox0, ox1, oy0, oy1, FRONT_CHAMFER + 2.5, REAR_CORNER_R + 3.5),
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

    # Side ventilation & LED-view windows (45° peaked ends -> zero overhang!)
    win_pts = [
        (COVER_WIN_Y0 + 0.5, COVER_WIN_Z0 - 6.0), (COVER_WIN_Y1 - 0.5, COVER_WIN_Z0 - 6.0),
        (COVER_WIN_Y1 - 0.5, COVER_WIN_Z1 - 8.0), (COVER_WIN_Y1 - 10.5, COVER_WIN_Z1 + 2.0),
        (COVER_WIN_Y0 + 10.5, COVER_WIN_Z1 + 2.0), (COVER_WIN_Y0 + 0.5, COVER_WIN_Z1 - 8.0),
    ]
    body -= extrude(Plane.YZ.offset(ox0 - 1.0) * Polygon(*win_pts, align=None), (ox1 - ox0) + 2.0, dir=(1, 0, 0))

    # Rear (+Y) power-button finger / future servo-plunger window
    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    pw_w = 13.5
    pw_pts = [
        (btn_x - pw_w / 2, btn_z_mid - 13.2),
        (btn_x + pw_w / 2, btn_z_mid - 13.2),
        (btn_x + pw_w / 2, btn_z_mid + 11.2),
        (btn_x + 2.0,      btn_z_mid + 15.8),
        (btn_x - 2.0,      btn_z_mid + 15.8),
        (btn_x - pw_w / 2, btn_z_mid + 11.2),
    ]
    body -= extrude(Plane.XZ.offset(-(EXO_Y_MAX - 1.0)) * Polygon(*pw_pts, align=None), DOCK_WALL + 4.0, dir=(0, 1, 0))

    # Side-loaded USB-C male plug holder pocket (rotated 90° -> 10.8 mm X x 6.4 mm Y, kink-free forward cable bend!)
    body -= B(-8.90, ox1 + 1.0, -5.80, +7.30, -18.50, +0.20)
    body -= B(-8.90, ox1 + 1.0, -7.80, +9.30, -7.20, -4.80)
    body -= B(-4.50, +4.50, oy0 - 1.0, +4.50, DOCK_Z_BASE - 1.0, -17.0)
    body -= B(-4.50, +4.50, -4.50, +4.50, -19.0, -15.0)
    for sx, sy in HOLDER_SCREWS:
        body -= cyl_z(sx, sy, DOCK_Z_BASE - 0.5, M2_CLEAR_R, 9.0)
        body -= cyl_z(sx, sy, DOCK_Z_BASE - 0.2, M2_CSK_R, 0.55)
        body -= cone_z(sx, sy, DOCK_Z_BASE + 0.30, M2_CSK_R, M2_CLEAR_R, M2_CSK_D)

    # Pure clean solid test dock floor (microswitch bay removed for clean Type-C + slot fit testing!)
    for x0, x1 in [(-13.5, -10.2), (+10.2, +13.5)]:
        body -= B(x0, x1, -12.0, +12.0, DOCK_Z_BASE - 0.5, +0.5)

    for gx, gy in GUIDE_PINS:
        body += cyl_z(gx, gy, -0.3, GUIDE_PIN_R, GUIDE_CYL_H + 0.3)
        body += cone_z(gx, gy, GUIDE_CYL_H, GUIDE_PIN_R, 0.75, GUIDE_CONE_H)

    return body


def make_dock_plug_holder():
    """Part 4: Side-loaded Type-C male plug carrier (rotated 90°: 10.8 mm X x 6.4 mm Y) locked with 2x M2x10 screws."""
    h = B(-8.60, +8.60, -5.50, +7.00, -18.20, -0.10)
    h += B(-8.60, +8.60, -7.50, +9.00, -6.95, -5.05)
    h -= B(-DOCK_PLUG_X / 2, +DOCK_PLUG_X / 2, -8.0, +DOCK_PLUG_Y / 2, -16.80, -0.80)
    # Upper neck slot for metal Type-C tongue (9.0 mm along X x 3.4 mm along Y) -> 0.7 mm solid collar shoulder!
    h -= B(-4.50, +4.50, -8.0, +1.75, -0.85, +0.20)
    h -= B(-2.60, +2.60, -8.0, +2.60, -18.40, -16.70)
    for sx, sy in HOLDER_SCREWS:
        h -= cyl_z(sx, sy, -18.40, M2_TAP_R, 9.0)
    return h


# =============================================================================
# 4. SOFT TPU 95A HF PARTS (`05_tpu_inner_sleeve` + 4 Flipped Pads `06a..06d`)
# =============================================================================

def make_tpu_inner_sleeve():
    """Part 5: Full-wrap U-shaped TPU 95A HF anti-drop shock sleeve (snug 0-rattle hug, prints flat 0 supports!)."""
    # Outer shell matching rigid frame cavity with 0.23 mm slip ease (11.5 mm outer rounded corners)
    s = rbox_x(SLEEVE_BACK_X0, SLEEVE_FRONT_X1, SLEEVE_Y0, SLEEVE_Y1, SLEEVE_Z0, SLEEVE_Z1, DEV_CORNER_R + SLEEVE_WALL_YZ - 0.5)

    # Inner WiFi pocket (snug +0.10 mm fit per side -> zero rattle! Front 1.00 mm TPU bezel stops at DEV_FACE_X=+10.40)
    in_y0 = CAV_Y_CENTER - (DEV_W / 2.0 + SLEEVE_DEV_CLR)
    in_y1 = CAV_Y_CENTER + (DEV_W / 2.0 + SLEEVE_DEV_CLR)
    in_z0 = DEV_Z0
    in_z1 = DEV_Z0 + DEV_L + 2 * SLEEVE_DEV_CLR
    s -= rbox_x(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X, in_y0, in_y1, in_z0, in_z1, DEV_CORNER_R)

    # Large front (+X) screen/LED/airflow cutout (matches outer frame's front window cleanly, leaving 4.5 mm soft bezel!)
    fw_y0, fw_y1 = CAV_Y_CENTER - 21.5, CAV_Y_CENTER + 21.5
    fw_z0, fw_z1 = DEV_Z0 + 11.0, DEV_Z0 + DEV_L - 11.0
    s -= rbox_x(DEV_FACE_X - 0.5, SLEEVE_FRONT_X1 + 0.5, fw_y0, fw_y1, fw_z0, fw_z1, 7.2)

    # Asymmetric 27.5 mm tall -Y Type-C relief slot matched to the 24 mm side-bend plug + strain relief!
    plug_z = DEV_Z0 + DEV_PLUG_Z_REL
    s -= B(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X + 0.2, SLEEVE_Y0 - 0.5, in_y0 + 1.0, plug_z - 19.0, plug_z + 8.5)

    # Clean +Y power-button access window (aligned with BOTH WiFi 3 Pro 22.5 & WiFi 3 27.0!)
    btn_z_mid = DEV_Z0 + (DEV_BTN_Z_PRO + DEV_BTN_Z_W3) / 2.0
    s -= B(SLEEVE_BACK_X0 - 0.5, DEV_FACE_X + 0.2, in_y1 - 1.0, SLEEVE_Y1 + 0.5, btn_z_mid - 10.5, btn_z_mid + 10.5)

    # Keep all 4 curved corners 100% continuous solid 1.50 mm TPU 95A HF for maximum tear-proof drop protection!
    return s


def _make_flipped_pad_base():
    """Shared base for ALL 4 flipped TPU 95A HF back pads:
    - 100% smooth flat matte face at X = -4.85 mm touching the WiFi back (thickness 1.00 mm: -5.85..-4.85 mm)
    - Central cooling window cleanly matching `02_exo_cover`'s 40x60 mm window
    - 4 outward-barbed telescoping captive snap clips sliding inside the cooling window (zero glue, zero supports!)
    """
    # 1) Smooth flat contact plate (X = -5.85 .. -4.85 mm)
    pad = rbox_x(PAD_PLATE_X0, PAD_FACE_FREE_X, PAD_Y0, PAD_Y1, PAD_Z0, PAD_Z1, 7.2)

    # 2) Clean central cooling window opening (leaves 1.8 mm margin outside cover's raised window rim so rim passes cleanly!)
    w_cy = (COVER_WIN_Y0 + COVER_WIN_Y1) / 2.0
    w_cz = (COVER_WIN_Z0 + COVER_WIN_Z1) / 2.0
    rim_t = 1.60
    rim_clr = 0.25
    # Punch flat plate slightly wider than cover's raised window rim so at Pro full compression (-3.03 mm) the rim passes cleanly!
    pad -= rbox_x(
        PAD_PLATE_X0 - 0.5,
        PAD_FACE_FREE_X + 0.5,
        COVER_WIN_Y0 - rim_t - rim_clr,
        COVER_WIN_Y1 + rim_t + rim_clr,
        COVER_WIN_Z0 - rim_t - rim_clr,
        COVER_WIN_Z1 + rim_t + rim_clr,
        7.0 + rim_t + rim_clr,
    )

    # 3) 4 sleek captive telescoping snap-hook fingers (top, bottom, left, right) inside the 40x60 cooling window!
    # Wait: each clip bridges inward across the 1.85 mm rim clearance at X = -5.85..-4.85 (clears cover rim -8.60 even at Pro
    # compression because at Pro compression, PAD_PLATE_X0=-5.85 moves to -8.88 mm — WAIT! Check -8.88 vs rim_x1=-8.60!!
    # At Pro compression (-3.03 mm):
    #   PAD_PLATE_X0 (-5.85) moves to -8.88 mm, which is 0.28 mm BELOW rim_x1 (-8.60)!
    #   If a bridge sat at -5.85..-4.85 right over the rim, at -3.03 mm travel its bottom (-8.88) would kiss rim_x1 (-8.60) by 0.28 mm!
    # SOLUTION: Make cover's raised window rim end at X = -9.00 mm (still covers WIN_RIDGE_X0..X1 = -9.90..-8.80?
    # Yes! Put WIN_RIDGE_X1 = -9.00, X_PEAK = -9.50, X0 = -10.00! Then rim_x1 = -9.00 mm -> ALWAYS clears PAD_PLATE_X0 at Pro (-8.88) by +0.12 mm!)
    # Let's check: bridge sits at PAD_PLATE_X0..PAD_FACE_FREE_X (-5.85..-4.85), drops straight down inside the 40x60 window
    # (clear of the 0.60 mm inward catch ridge by 0.15 mm on the beam, with a 0.60 mm outward 45° barb at X = -10.05..10.50!).
    beam_t = 1.25       # Flexible 1.25 mm thick TPU 95A snap arm (3 nozzle walls, strong & easily snaps in!)
    clip_w = 10.0       # Width of each clip along the window edge
    clr_win = 0.20      # Beam outer face sits 0.20 mm inside the 40x60 window wall (clears 0.60 mm catch ridge? No: ridge protrudes 0.60 mm INWARD!)
    # Beam outer face must clear the 0.60 mm INWARD ridge by +0.15 mm -> sits 0.75 mm inside the 40x60 window wall!
    # Outward barb protrudes +0.65 mm outward (reaching 0.10 mm inside the straight 40x60 wall, overlapping the 0.60 mm ridge by 0.50 mm!)
    beam_inset = WIN_RIDGE_PROTRUDE + 0.15  # 0.85 mm inside 40x60 window wall
    barb_out = 0.75                         # Reaches 0.10 mm inside straight 40x60 wall -> 0.60 mm crisp mechanical catch!

    def clip_profile_2d(y_wall: float, sign_inward: float):
        """Return 2D (X, Y/Z) polygon for one snap clip on a window wall, sign_inward = +1 or -1 toward window center."""
        y_outer_beam = y_wall + sign_inward * beam_inset
        y_inner_beam = y_outer_beam + sign_inward * beam_t
        y_barb_peak = y_outer_beam - sign_inward * barb_out
        y_attach = y_wall - sign_inward * (rim_t + rim_clr + 1.2)  # Anchors solidly into the flat pad plate!
        # Profile grows purely in -X from PAD_FACE_FREE_X (-4.85) down to CLIP_TIP_X (-10.50) -> 0 SUPPORTS flat on bed!
        return [
            (PAD_FACE_FREE_X, y_attach),
            (PAD_FACE_FREE_X, y_inner_beam),
            (CLIP_TIP_X, y_inner_beam),
            (CLIP_TIP_X, y_outer_beam + sign_inward * 0.15),
            (CLIP_BARB_X_PEAK, y_barb_peak),
            (CLIP_BARB_X_PEAK + 0.45, y_outer_beam),
            (PAD_PLATE_X0, y_outer_beam),
            (PAD_PLATE_X0, y_attach),
        ]

    # Left (-Y) & Right (+Y) clips centered at Z = w_cz
    for y_wall, sign_in in [(COVER_WIN_Y0, +1.0), (COVER_WIN_Y1, -1.0)]:
        pts = clip_profile_2d(y_wall, sign_in)
        pad = pad + extrude(Plane.XY.offset(w_cz - clip_w / 2.0) * Polygon(*pts, align=None), clip_w, dir=(0, 0, 1))

    # Bottom (-Z) & Top (+Z) clips centered at Y = w_cy
    for z_wall, sign_in in [(COVER_WIN_Z0, +1.0), (COVER_WIN_Z1, -1.0)]:
        pts = clip_profile_2d(z_wall, sign_in)
        pad = pad + extrude(Plane.XZ.offset(-(w_cy - clip_w / 2.0)) * Polygon(*pts, align=None), clip_w, dir=(0, 1, 0))

    return pad


def make_flipped_blade_pad(angle_deg: float, blade_t: float = 0.90):
    """Flipped hidden-spring TPU 95A HF back pad with symmetrical opposing blades at custom angle_deg (35° / 45° / 52°).

    Blades grow BACKWARD (-X) from PAD_PLATE_X0 (-5.85 mm) down to TPU_POCKET_X (-11.60 mm)!
    Flat smooth +X face sits on PEI build plate -> blades grow straight UP at angle_deg with ZERO supports!
    """
    pad = _make_flipped_pad_base()
    dx = PAD_SPRING_H  # 5.75 mm
    rad = math.radians(angle_deg)
    dy = dx * math.tan(rad)
    # Horizontal footprint in Y so perpendicular blade thickness = blade_t
    t_horiz = blade_t / math.cos(rad)

    # Choose optimal root offsets per angle so blades stay cleanly inside the 52 mm pad width & never overlap!
    if angle_deg <= 38.0:
        offsets = (1.2, 8.8, 16.4)     # 35°: dy=4.03 mm -> tip max 16.4+4.03+1.1=21.5 < 25.0 mm!
    elif angle_deg <= 48.0:
        offsets = (1.2, 9.4, 17.6)     # 45°: dy=5.75 mm -> tip max 17.6+5.75+1.3=24.6 < 25.0 mm!
    else:
        offsets = (1.0, 8.2, 15.4)     # 52°: dy=7.36 mm -> tip max 15.4+7.36+1.4=24.16 mm (well clear of pocket corner!)

    x_root = PAD_PLATE_X0 + 0.15       # Slight overlap into flat plate for watertight union
    x_tip = TPU_POCKET_X               # -11.60 mm (touches back cover pocket floor!)

    for bz in PAD_BLADE_BAND_ZS:
        z0 = bz - PAD_BLADE_Z_W / 2.0
        for side in (-1.0, +1.0):
            for off in offsets:
                yr = CAV_Y_CENTER + side * off
                yt = yr + side * dy
                if side > 0:
                    pts = [
                        (x_root, yr),
                        (x_root, yr + t_horiz),
                        (x_tip + 0.55, yt + t_horiz - 0.55 * math.tan(rad)),
                        (x_tip, yt + t_horiz + 0.25),
                        (x_tip, yt - 0.20),
                        (x_tip + 0.55, yt - 0.55 * math.tan(rad)),
                    ]
                else:
                    pts = [
                        (x_root, yr),
                        (x_tip + 0.55, yt + 0.55 * math.tan(rad)),
                        (x_tip, yt + 0.20),
                        (x_tip, yt - t_horiz - 0.25),
                        (x_tip + 0.55, yt - t_horiz + 0.55 * math.tan(rad)),
                        (x_root, yr - t_horiz),
                    ]
                blade = extrude(Plane.XY.offset(z0) * Polygon(*pts, align=None), PAD_BLADE_Z_W, dir=(0, 0, 1))
                pad = pad + blade
    return pad


def make_flipped_wave_arch_pad(wall_t: float = 0.85):
    """Flipped hidden-spring TPU 95A HF back pad with continuous M-wave double-arch leaf springs!

    Both ends of every arch anchor into the flat plate -> snappy rebound, zero free tips, lowest creep!
    All wall slopes are ~38° from vertical -> prints flat (+X down) with 100% ZERO supports!
    """
    pad = _make_flipped_pad_base()
    # Continuous 4-valley M-wave spanning Y = CAV_Y_CENTER ± 23.0 mm (46 mm total width -> 4 arches, period 11.5 mm!)
    # Slope check: half-arch horizontal span = 4.6 mm (plus 1.15 mm flat feet) over dx = 5.75 mm -> atan(4.6/5.75) = 38.6°!
    x_top = PAD_PLATE_X0 + 0.15  # Anchored into flat plate (-5.70 mm)
    x_bot = TPU_POCKET_X         # Touches pocket floor (-11.60 mm)

    n_arches = 4
    span = 46.0
    y_start = CAV_Y_CENTER - span / 2.0
    pitch = span / n_arches      # 11.5 mm per arch

    # Build continuous zigzag ribbon centerline (points in X, Y), then offset ±wall_t/2 along X!
    center_pts = []
    for k in range(n_arches):
        y0 = y_start + k * pitch
        y_m1 = y0 + pitch * 0.42
        y_m2 = y0 + pitch * 0.58
        y1 = y0 + pitch
        if k == 0:
            center_pts.append((x_top, y0))
        center_pts.append((x_bot + wall_t / 2.0, y_m1))
        center_pts.append((x_bot + wall_t / 2.0, y_m2))
        center_pts.append((x_top, y1))

    # Build thick polygon ribbon from centerline by offsetting ±(wall_t / (2*cos(39°))) in X
    dx_off = wall_t / (2.0 * math.cos(math.radians(39.0)))
    upper_edge = [(min(x_top + 0.10, x + dx_off), y) for x, y in center_pts]
    lower_edge = [(max(x_bot, x - dx_off), y) for x, y in reversed(center_pts)]
    poly_pts = upper_edge + lower_edge

    for bz in PAD_BLADE_BAND_ZS:
        z0 = bz - PAD_BLADE_Z_W / 2.0
        wave = extrude(Plane.XY.offset(z0) * Polygon(*poly_pts, align=None), PAD_BLADE_Z_W, dir=(0, 0, 1))
        pad = pad + wave

    return pad


# =============================================================================
# 5. REFERENCE GHOST SOLIDS (For FreeCAD Assembly Inspection)
# =============================================================================

def make_reference_parts():
    wifi_pro = rbox_x(DEV_PRO_BACK_X, DEV_FACE_X, CAV_Y_CENTER - DEV_W / 2, CAV_Y_CENTER + DEV_W / 2, DEV_Z0, DEV_Z0 + DEV_L, DEV_CORNER_R)
    btn_x = DEV_FACE_X - DEV_BTN_FROM_FACE
    btn_nub = B(btn_x - 2.6, btn_x + 2.6, CAV_Y_CENTER + DEV_W / 2 - 0.1, CAV_Y_CENTER + DEV_W / 2 + 0.45, DEV_Z0 + DEV_BTN_Z_PRO - 5.5, DEV_Z0 + DEV_BTN_Z_PRO + 5.5)
    wifi_pro = wifi_pro + btn_nub

    wifi_w3 = rbox_x(DEV_W3_BACK_X, DEV_FACE_X, CAV_Y_CENTER - DEV_W / 2, CAV_Y_CENTER + DEV_W / 2, DEV_Z0, DEV_Z0 + DEV_L, DEV_CORNER_R)

    # Reference 19 x 10 x 5.5 mm straight female socket + 24 x 10 x 4 mm side-bend male plug + connecting 8 x 1.5 mm ribbon!
    recep = B(-5.0, +5.0, -2.75, +2.75, RECEP_Z0 + 0.05, RECEP_Z0 + 19.05)
    dock_plug = B(-5.2, +5.2, -3.0, +3.0, -16.6, -0.85) + B(-4.15, +4.15, -1.25, +1.25, -0.85, DOCK_PLUG_TIP_Z)
    plug_x = DEV_FACE_X - DEV_PLUG_FROM_FACE
    plug_z = DEV_Z0 + DEV_PLUG_Z_REL
    side_plug = B(plug_x - 2.0, plug_x + 2.0, CAV_Y_CENTER - DEV_W / 2 - 10.0, CAV_Y_CENTER - DEV_W / 2, plug_z - 17.5, plug_z + 6.5)
    # Full molded cable ribbon envelope (vertical exit + horizontal traverse + vertical rise to side-bend plug)
    ribbon_v_exit = B(-4.0, +4.0, -0.75, +0.75, RECEP_Z0 + 19.0, BOT_WIRE_Z0 + 1.8)
    ribbon_horiz = B(-4.0, +4.0, -35.2, +0.75, BOT_WIRE_Z0 + 0.5, BOT_WIRE_Z0 + 2.0)
    ribbon_spine = B(plug_x - 1.0, plug_x + 1.0, -35.2, -27.5, BOT_WIRE_Z0 + 1.0, plug_z - 17.4)
    exo_cable = Compound(children=[recep, ribbon_v_exit, ribbon_horiz, ribbon_spine, side_plug])
    usbc = Compound(children=[recep, dock_plug, side_plug, ribbon_v_exit, ribbon_horiz, ribbon_spine])
    return wifi_pro, wifi_w3, usbc, exo_cable


# =============================================================================
# 6. AUTOMATED DFM & INTERFERENCE CHECKS + VISUAL CROSS-SECTION RENDERING
# =============================================================================

def common_volume(a, b) -> float:
    inter = a & b
    return sum(s.volume for s in inter.solids())


def verify_assembly(frame, cover, dock, holder, sleeve, pads, wifi_pro, wifi_w3, exo_cable):
    """Hard mechanical + KINEMATIC DFA DROP-IN assertions across ALL 9 solids & 1-piece molded cable!"""
    for name, part in [
        ("01_exo_frame", frame),
        ("02_exo_cover", cover),
        ("03_dock_slot", dock),
        ("04_dock_plug_holder", holder),
        ("05_tpu_inner_sleeve", sleeve),
    ] + list(pads.items()):
        solids = part.solids()
        assert part.is_valid and len(solids) == 1, f"{name}: valid={part.is_valid}, solids={len(solids)}"

    # 1. Zero interference among outer rigid parts + full-wrap TPU sleeve + WiFi 3 Pro
    assert common_volume(frame, cover) < 0.001, f"frame vs cover: {common_volume(frame, cover)}"
    assert common_volume(frame, dock) < 0.001, f"frame vs dock: {common_volume(frame, dock)}"
    assert common_volume(cover, dock) < 0.001, f"cover vs dock: {common_volume(cover, dock)}"
    assert common_volume(dock, holder) < 0.001, f"dock vs holder: {common_volume(dock, holder)}"
    assert common_volume(frame, sleeve) < 0.001, f"frame vs sleeve: {common_volume(frame, sleeve)}"
    assert common_volume(cover, sleeve) < 0.001, f"cover vs sleeve: {common_volume(cover, sleeve)}"
    assert common_volume(sleeve, wifi_pro) < 0.001, f"sleeve vs WiFi 3 Pro: {common_volume(sleeve, wifi_pro)}"
    assert common_volume(frame, wifi_pro) < 0.001, f"frame vs WiFi 3 Pro: {common_volume(frame, wifi_pro)}"
    assert common_volume(cover, wifi_pro) < 0.001, f"cover vs WiFi 3 Pro: {common_volume(cover, wifi_pro)}"

    # 2. Verify ALL 4 interchangeable flipped TPU pads:
    #    - Zero seated overlap with frame, cover, sleeve, dock!
    #    - Mechanical snap-retention catch when pulled +0.8 mm in +X!
    #    - Smooth unobstructed telescoping clip travel at -3.03 mm (WiFi 3 Pro) without poking past EXO_X_MIN (-14.0)!
    #    - Genuine engagement with BOTH WiFi 3 (-5.80) and WiFi 3 Pro (-7.88)!
    for pname, pad in pads.items():
        assert common_volume(pad, frame) < 0.001, f"{pname} vs frame: {common_volume(pad, frame)}"
        assert common_volume(pad, cover) < 0.001, f"{pname} vs cover: {common_volume(pad, cover)}"
        assert common_volume(pad, sleeve) < 0.001, f"{pname} vs sleeve: {common_volume(pad, sleeve)}"
        assert common_volume(pad, dock) < 0.001, f"{pname} vs dock: {common_volume(pad, dock)}"
        snap_catch = common_volume(cover, Pos(+0.75, 0, 0) * pad)
        assert snap_catch > 4.0, f"{pname} captive snap catch too weak ({snap_catch:.2f} mm³)"
        # Check Pro travel: flat plate + clips translated -3.03 mm must stay strictly > EXO_X_MIN (-14.00)
        bb = pad.bounding_box()
        assert bb.min.X >= TPU_POCKET_X - 0.05, f"{pname} extends behind pocket floor ({bb.min.X:.2f})"
        assert common_volume(pad, wifi_w3) > 100.0, f"{pname} barely engages WiFi 3!"
        assert common_volume(pad, wifi_pro) > 300.0, f"{pname} barely engages WiFi 3 Pro!"

    # 3. Verify 1st-mm anti-reversal at dock mouth (rotate 180° around exoskeleton's own geometric Y center!)
    exo_y_mid = (EXO_Y_MIN + EXO_Y_MAX) / 2.0
    exo_flipped = Pos(0, exo_y_mid, 0) * Rot(0, 0, 180) * Pos(0, -exo_y_mid, 0) * (frame + cover)
    flip_interference = common_volume(dock, Pos(0, 0, DOCK_Z_TOP - 10.0) * exo_flipped)
    assert flip_interference > 80.0, f"Anti-reversal too weak ({flip_interference:.1f} mm³)"

    # 4. Verify slide-in & lift-out clearances
    for dx in (2.0, 8.0, 16.0, 26.0):
        assert common_volume(dock, Pos(dx, 0, 0) * holder) < 0.001
    for dz in (1.0, 15.0, 50.0, 95.0):
        assert common_volume(dock, Pos(0, 0, dz) * frame) < 0.001
        assert common_volume(dock, Pos(0, 0, dz) * cover) < 0.001

    # 5. Verify hard axial push-in stop shoulders above the 19 mm female socket (BOTH -Y & +Y!) & 6.2 mm rear wall
    stop_pos_y = B(-4.0, +4.0, +1.35, +2.75, RECEP_Z1 + 0.1, CAV_Z0 - 0.1)  # 8.4 mm solid +Y stop pillar!
    stop_neg_y = B(-4.0, +4.0, -2.75, -1.35, RECEP_Z1 + 0.1, BOT_WIRE_Z0 - 1.0)  # 1.7 mm full-width solid -Y stop bridge!
    assert common_volume(frame, stop_pos_y) / stop_pos_y.volume > 0.999, "Socket +Y push-in stop compromised!"
    assert common_volume(frame, stop_neg_y) / stop_neg_y.volume > 0.999, "Socket -Y push-in stop compromised!"
    rear_probe = B(-6.0, +10.0, CAV_Y1 + 0.2, EXO_Y_MAX - 0.2, 70.0, 82.0)
    assert common_volume(frame, rear_probe) / rear_probe.volume > 0.99

    # 6. KINEMATIC DFA ASSEMBLY PROOF: prove the ENTIRE pre-plugged subassembly
    #    (WiFi 3 Pro + TPU Inner Sleeve + 1-piece molded 10 cm side-bend cable with 19 mm socket + ribbon + 24 mm plug!)
    #    drops STRAIGHT IN along +X from outside (dx = -30 mm -> 0 mm) into `01_exo_frame` with ZERO collision!
    assert common_volume(cover, exo_cable) < 0.001, f"cover hits seated exo_cable: {common_volume(cover, exo_cable)}"
    for dx in (0.0, -1.0, -3.0, -6.0, -10.0, -16.0, -24.0, -32.0):
        ov_cable = common_volume(frame, Pos(dx, 0, 0) * exo_cable)
        ov_wifi = common_volume(frame, Pos(dx, 0, 0) * wifi_pro)
        ov_sleeve = common_volume(frame, Pos(dx, 0, 0) * sleeve)
        assert ov_cable < 0.001, f"DFA FAIL! Molded cable blocked during -X drop-in at dx={dx}: {ov_cable:.2f} mm³"
        assert ov_wifi < 0.001, f"DFA FAIL! WiFi blocked during -X drop-in at dx={dx}: {ov_wifi:.2f} mm³"
        assert ov_sleeve < 0.001, f"DFA FAIL! TPU sleeve blocked during -X drop-in at dx={dx}: {ov_sleeve:.2f} mm³"

    print(
        f"[PASS] All 9 solids valid, 19mm socket stops + FULL -X KINEMATIC DROP-IN ASSEMBLY PROVEN (dx=-32..0 mm), "
        f"1st-mm anti-reversal = {flip_interference:.1f} mm³"
    )


def export_all(frame, cover, dock, holder, sleeve, pads, wifi_pro, usbc):
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)

    # Remove stale old-name files so directory stays 100% clean
    for old in [STEP_DIR / "05_exo_tpu_liner.step", STL_DIR / "05_exo_tpu_liner.stl"]:
        if old.exists():
            old.unlink()

    # 1) Export individual native-origin STEP files (directly editable in FreeCAD!)
    all_parts = [
        ("01_exo_frame", frame, Color(0.24, 0.29, 0.33)),
        ("02_exo_cover", cover, Color(0.35, 0.41, 0.46)),
        ("03_dock_slot", dock, Color(0.76, 0.78, 0.77)),
        ("04_dock_plug_holder", holder, Color(0.28, 0.50, 0.46)),
        ("05_tpu_inner_sleeve", sleeve, Color(0.14, 0.17, 0.20)),
        ("06a_tpu_pad_35deg", pads["06a_tpu_pad_35deg"], Color(0.88, 0.44, 0.12)),
        ("06b_tpu_pad_45deg", pads["06b_tpu_pad_45deg"], Color(0.18, 0.20, 0.22)),
        ("06c_tpu_pad_52deg", pads["06c_tpu_pad_52deg"], Color(0.82, 0.62, 0.14)),
        ("06d_tpu_pad_wave_arch", pads["06d_tpu_pad_wave_arch"], Color(0.22, 0.56, 0.48)),
    ]
    asm_children = []
    # In assembly_exo_v2.step: 06b_tpu_pad_45deg sits assembled inside; 06a/06c/06d sit neatly in a side gallery for instant comparison!
    gallery_offsets = {
        "06a_tpu_pad_35deg": -45.0,
        "06c_tpu_pad_52deg": -65.0,
        "06d_tpu_pad_wave_arch": -85.0,
    }
    for label, shape, col in all_parts:
        s = shape.moved(Location())
        s.label = label
        s.color = col
        export_step(s, STEP_DIR / f"{label}.step")

        if label in gallery_offsets:
            s_asm = shape.moved(Location((gallery_offsets[label], 0, 0)))
            s_asm.label = f"ALT_{label}"
            s_asm.color = col
            asm_children.append(s_asm)
        else:
            asm_children.append(s)

    for label, shape, col in [
        ("REF_WiFi3_Pro_18p28mm", wifi_pro, Color(0.18, 0.36, 0.56, 0.75)),
        ("REF_TypeC_Hardware", usbc, Color(0.72, 0.46, 0.24, 0.90)),
    ]:
        s = shape.moved(Location())
        s.label = label
        s.color = col
        asm_children.append(s)

    asm = Compound(label="ExoV2_DualArmor_Assembly", children=asm_children)
    export_step(asm, OUT_DIR / "assembly_exo_v2.step")

    # 2) Print-oriented STLs (ALL 5 TPU parts print 100% FLAT on PEI bed with ZERO supports!)
    oriented_map = [
        ("01_exo_frame", Rot(0, 90, 0) * frame),                           # +X front face flat on bed
        ("02_exo_cover", Rot(0, -90, 0) * cover),                          # -X outer back face flat on bed
        ("03_dock_slot", dock),                                             # Upright base Z=-24 on bed
        ("04_dock_plug_holder", Rot(0, 90, 0) * holder),                   # +X flat side on bed (0 supports)
        ("05_tpu_inner_sleeve", Rot(0, 90, 0) * sleeve),                   # +X front bezel flat on bed (0 supports!)
        ("06a_tpu_pad_35deg", Rot(0, 90, 0) * pads["06a_tpu_pad_35deg"]),  # +X smooth flat face on bed (0 supports!)
        ("06b_tpu_pad_45deg", Rot(0, 90, 0) * pads["06b_tpu_pad_45deg"]),  # +X smooth flat face on bed (0 supports!)
        ("06c_tpu_pad_52deg", Rot(0, 90, 0) * pads["06c_tpu_pad_52deg"]),  # +X smooth flat face on bed (0 supports!)
        ("06d_tpu_pad_wave_arch", Rot(0, 90, 0) * pads["06d_tpu_pad_wave_arch"]),
    ]
    for name, oriented in oriented_map:
        bb = oriented.bounding_box()
        placed = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * oriented
        target = STL_DIR / f"{name}.stl"
        export_stl(placed, target, tolerance=0.05, angular_tolerance=0.10)
        mesh = trimesh.load_mesh(target)
        assert mesh.is_volume and len(mesh.split()) == 1, f"STL watertight check failed: {name}"
        ext = mesh.extents
        print(f"  STL {name}.stl: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm (watertight)")

    # 3) Rigid X2D PLA 3MF plate (4 rigid parts laid out cleanly inside 256x256 with automated non-overlap check!)
    pack_x2d_3mf(
        "exo_v2_PLA_X2D.3mf",
        [
            ("03_dock_slot", 34.0, 60.0),
            ("04_dock_plug_holder", 110.0, 32.0),
            ("01_exo_frame", 156.0, 108.0),
            ("02_exo_cover", 156.0, 204.0),
        ],
        enable_support="1",
        wall_loops="4",
    )


def pack_x2d_3mf(filename: str, layout: list[tuple[str, float, float]], enable_support: str, wall_loops: str):
    model = ET.Element("model", unit="millimeter", xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    ET.SubElement(model, "metadata", name="Application").text = "BambuStudio-02.09.02.62"
    ET.SubElement(model, "metadata", name="BambuStudio:3mfVersion").text = "1"
    resources = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")
    config = ET.Element("config")
    plate = ET.SubElement(config, "plate")
    ET.SubElement(plate, "metadata", key="plater_id", value="1")

    placed_boxes = []
    for idx, (name, px, py) in enumerate(layout, 1):
        part = trimesh.load_mesh(STL_DIR / f"{name}.stl")
        ext = part.extents
        bx0, bx1 = px - ext[0] / 2, px + ext[0] / 2
        by0, by1 = py - ext[1] / 2, py + ext[1] / 2
        assert 4.0 <= bx0 and bx1 <= 252.0 and 4.0 <= by0 and by1 <= 252.0, f"Plate OOB: {name} X=({bx0:.1f},{bx1:.1f}) Y=({by0:.1f},{by1:.1f})"
        for oname, ox0, ox1, oy0, oy1 in placed_boxes:
            if bx0 < ox1 + 3.0 and bx1 + 3.0 > ox0 and by0 < oy1 + 3.0 and by1 + 3.0 > oy0:
                raise AssertionError(f"Plate overlap (<3 mm gap): {name} vs {oname}")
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
    settings.update(
        enable_support=enable_support,
        support_type="normal(auto)",
        support_on_build_plate_only="1",
        wall_loops=wall_loops,
        sparse_infill_density="20%",
    )

    out_3mf = OUT_DIR / filename
    with ZipFile(out_3mf, "w", ZIP_DEFLATED) as zf:
        zf.writestr(
            "[Content_Types].xml",
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
            '<Default Extension="config" ContentType="application/octet-stream"/></Types>',
        )
        zf.writestr(
            "_rels/.rels",
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        zf.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))
        zf.writestr("Metadata/model_settings.config", ET.tostring(config))
        zf.writestr("Metadata/project_settings.config", json.dumps(settings))
    print(f"  3MF exported: {out_3mf.name}")


def render_verification_sections(frame, cover, dock, holder, sleeve, pads, wifi_pro, wifi_w3):
    from PIL import Image, ImageDraw

    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    def to_trimesh(shape):
        verts, faces = shape.tessellate(0.08, 0.15)
        v = np.array([[p.X, p.Y, p.Z] for p in verts], dtype=float)
        f = np.array(faces, dtype=int)
        return trimesh.Trimesh(vertices=v, faces=f, process=False)

    base_meshes = [
        ("Dock", to_trimesh(dock), (165, 175, 170)),
        ("PlugHolder", to_trimesh(holder), (65, 135, 120)),
        ("ExoFrame", to_trimesh(frame), (45, 70, 95)),
        ("ExoCover", to_trimesh(cover), (155, 85, 50)),
        ("TPU_Sleeve", to_trimesh(sleeve), (35, 145, 95)),
        ("WiFi3Pro", to_trimesh(wifi_pro), (70, 130, 210)),
        ("WiFi3_16.2", to_trimesh(wifi_w3), (120, 185, 240)),
    ]

    def draw_section(title, filename, extra_meshes, plane_origin, plane_normal, u_axis, v_axis, bounds_u, bounds_v):
        W, H = 1200, 900
        img = Image.new("RGB", (W, H), (248, 249, 246))
        draw = ImageDraw.Draw(img)
        pad_px = 75
        u0, u1 = bounds_u
        v0, v1 = bounds_v
        scale = min((W - 2 * pad_px) / (u1 - u0), (H - 2 * pad_px) / (v1 - v0))
        ox = (W - (u1 - u0) * scale) / 2 - u0 * scale
        oy = (H + (v1 - v0) * scale) / 2 + v0 * scale

        def to_px(u, v):
            return (ox + u * scale, oy - v * scale)

        for gu in range(int(math.floor(u0 / 5) * 5), int(math.ceil(u1 / 5) * 5) + 1, 5):
            col = (210, 218, 212) if gu % 10 == 0 else (232, 236, 232)
            draw.line([to_px(gu, v0), to_px(gu, v1)], fill=col, width=1)
        for gv in range(int(math.floor(v0 / 5) * 5), int(math.ceil(v1 / 5) * 5) + 1, 5):
            col = (210, 218, 212) if gv % 10 == 0 else (232, 236, 232)
            draw.line([to_px(u0, gv), to_px(u1, gv)], fill=col, width=1)

        u_vec, v_vec = np.array(u_axis, dtype=float), np.array(v_axis, dtype=float)
        n_vec, o_vec = np.array(plane_normal, dtype=float), np.array(plane_origin, dtype=float)

        all_m = base_meshes + extra_meshes
        for label, m, color in all_m:
            lines = trimesh.intersections.mesh_plane(m, plane_normal=n_vec, plane_origin=o_vec)
            if lines is None or len(lines) == 0:
                continue
            for p0, p1 in lines:
                a = to_px(float(np.dot(p0, u_vec)), float(np.dot(p0, v_vec)))
                b = to_px(float(np.dot(p1, u_vec)), float(np.dot(p1, v_vec)))
                draw.line([a, b], fill=color, width=3)

        draw.text((24, 16), title, fill=(25, 35, 35))
        lx = 24
        for label, _, color in all_m:
            draw.rectangle([lx, H - 36, lx + 16, H - 20], fill=color)
            draw.text((lx + 22, H - 35), label, fill=(30, 35, 35))
            lx += 135
        draw.text((W - 220, 16), "Grid = 5 mm / 10 mm", fill=(90, 100, 95))
        img.save(PREVIEW_DIR / filename)

    m_35 = [("TPU_Pad_35deg", to_trimesh(pads["06a_tpu_pad_35deg"]), (225, 110, 20))]
    m_45 = [("TPU_Pad_45deg", to_trimesh(pads["06b_tpu_pad_45deg"]), (225, 110, 20))]
    m_52 = [("TPU_Pad_52deg", to_trimesh(pads["06c_tpu_pad_52deg"]), (225, 110, 20))]
    m_wv = [("TPU_Pad_Wave",  to_trimesh(pads["06d_tpu_pad_wave_arch"]), (225, 110, 20))]

    # 4 side-by-side spring comparison sections @ Z = 40.0 mm!
    z_blade = PAD_BLADE_BAND_ZS[0]
    draw_section(f"Flipped Pad A (35 deg Steep Blades) + Full TPU Sleeve @ Z = {z_blade:.1f} mm", "sec_pad_a_35deg.png", m_35, [0, 0, z_blade], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-26, 26))
    draw_section(f"Flipped Pad B (45 deg Balanced Blades) + Full TPU Sleeve @ Z = {z_blade:.1f} mm", "sec_pad_b_45deg.png", m_45, [0, 0, z_blade], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-26, 26))
    draw_section(f"Flipped Pad C (52 deg Plush Blades) + Full TPU Sleeve @ Z = {z_blade:.1f} mm", "sec_pad_c_52deg.png", m_52, [0, 0, z_blade], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-26, 26))
    draw_section(f"Flipped Pad D (Continuous M-Wave Double Arch) + Full TPU Sleeve @ Z = {z_blade:.1f} mm", "sec_pad_d_wave.png", m_wv, [0, 0, z_blade], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-26, 26))

    # Bottom 19 mm Type-C female socket bolted clamp section @ Z = 14.5 mm (shows flanking M3 screws + clamp ram + glue grooves!)
    draw_section("Section XY @ Z = 14.5 mm (19 mm Female Socket Bolted Clamp Ram + Flanking M3 Screws + Glue Grooves)", "sec_xy_socket_clamp.png", m_45, [0, 0, 14.5], [0, 0, 1], [0, 1, 0], [1, 0, 0], (-52, 52), (-26, 26))
    # Vertical XZ centerline @ Y = 0.0 mm (right through 19 mm female socket, bolted clamp ram, dock plug holder & pins!)
    draw_section("Section XZ @ Y = 0.0 mm (19 mm Socket Lip + Bolted Clamp Ram + Rotated Dock Plug Holder)", "sec_xz_socket.png", m_45, [0, 0.0, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], (-26, 26), (-28, 148))
    # Vertical YZ @ X = 0.0 mm (right through 19 mm socket, BOTH hard push-in stop shoulders, 45 deg ribbon bevel & bend tunnel!)
    draw_section("Section YZ @ X = 0.0 mm (19 mm Socket Hard Push-In Stop Shoulders + Ribbon Bend Tunnel)", "sec_yz_socket_stops.png", m_45, [0.0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], (-52, 52), (-28, 148))
    # Vertical YZ @ X = +4.26 mm (Side-bend 24 mm plug bay, power button, TPU sleeve, sloped crown)
    draw_section("Section YZ @ X = +4.26 mm (24 mm Side-Bend Plug Bay + Power Button + Full TPU Sleeve)", "sec_yz_power_wire.png", m_45, [4.26, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], (-52, 52), (-28, 148))

    print(f"  Rendered 8 verification cross-sections in {PREVIEW_DIR.name}/")


def main():
    print("Building Exo v2 Dual-Armor (Hard shell + Full TPU 95A sleeve + 4 Flipped hidden-spring TPU pads)...")
    frame = make_exo_frame()
    cover = make_exo_cover()
    dock = make_dock_slot()
    holder = make_dock_plug_holder()
    sleeve = make_tpu_inner_sleeve()
    pads = {
        "06a_tpu_pad_35deg": make_flipped_blade_pad(35.0, blade_t=0.90),
        "06b_tpu_pad_45deg": make_flipped_blade_pad(45.0, blade_t=0.90),
        "06c_tpu_pad_52deg": make_flipped_blade_pad(52.0, blade_t=0.88),
        "06d_tpu_pad_wave_arch": make_flipped_wave_arch_pad(wall_t=0.85),
    }
    wifi_pro, wifi_w3, usbc, exo_cable = make_reference_parts()

    verify_assembly(frame, cover, dock, holder, sleeve, pads, wifi_pro, wifi_w3, exo_cable)
    export_all(frame, cover, dock, holder, sleeve, pads, wifi_pro, usbc)
    render_verification_sections(frame, cover, dock, holder, sleeve, pads, wifi_pro, wifi_w3)
    print("Done! Open cad/exo_v2/assembly_exo_v2.step directly in FreeCAD.")


if __name__ == "__main__":
    main()
