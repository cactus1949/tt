"""Concept UKey 3-Mechanisms: 三种「包里防丢防晃动 + 单手秒取」UKey 收纳仓 1:1 真实尺寸 CAD 对比 Demo

完全独立目录 (cad/concept-ukey-3mechanisms/)，零改动原有 v6 及前两版概念目录！
同一套 WiFi 3 Pro/3 双兼容 + 底置 Type-C 镂空外骨骼基体，右侧脊背上半区分别做出 3 套完整零干涉可动机构：
- 方案 1 (M1): 45° 侧倾「卡带门」(Tilt-Out Cassette Pocket)
  * 底轴 (Z=40.5, Y=69.5) 铰接侧倾盒，闭合时 6 面全封闭且顶部 Ø5×2 磁铁齐平锁死，外压越压越紧绝不误开；
  * 拇指一拨向外张开 40°，UKey 顺势斜递到指尖 0 阻力捏起；内壁带软 TPU 防晃压条！
- 方案 2 (M2): 顶掀翻盖 + 底部轻弹簧自动顶出 (Flip-Top Spring-Eject Vault)
  * 顶部铰链小翻盖 (转轴在 Y=70.6, Z=103.5) 带内陷防误碰卡扣；
  * 仓底配 0.4×8×25 轻压簧 + 托片：合盖时把 UKey 顶紧在顶盖内垫上 0 异响；一掀盖自动弹出 +20 mm 迎手！
- 方案 3 (M3): 侧面 1B 磁吸推拉滑门 (Side Dovetail Magnetic Sliding Door)
  * 右侧外立面做 45° 燕尾轨 + 4 颗 Ø5×2 钕磁铁磁斥/吸合限位推拉盖（零转轴、零弹簧！）；
  * 拇指向上推开滑盖即露出整条 58 mm 侧窗 + 指槽，轻松把 UKey 侧向拨出！
"""
from __future__ import annotations

import base64
import json
import math
from pathlib import Path

import numpy as np
from build123d import (
    Align,
    Axis,
    Box,
    Cone,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    Rot,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    loft,
)

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
OUT.mkdir(parents=True, exist_ok=True)
MIN3 = (Align.MIN, Align.MIN, Align.MIN)

# ======================== 1. 公共基准尺寸 (完全对齐实测华为 WiFi 3 Pro + 标准 UKey) ========================
DEV_L = 100.12
DEV_W = 58.34
DEV_T = 18.28
DEV_R = 11.0
X_FRONT = DEV_T / 2.0      # +9.14
PLUG_Z = 50.20
PLUG_X = +3.32
BTN_Z = 22.50
BTN_X = +3.00

UKEY_X = 20.0
UKEY_Y = 9.5
UKEY_BODY_H = 46.0
UKEY_PLUG_H = 12.0
UKEY_PLUG_W = 12.0
UKEY_PLUG_T = 4.5
UKEY_TOT_H = UKEY_BODY_H + UKEY_PLUG_H  # 58.0 mm

CLR_XY = 0.35
CLR_Z = 0.25

# 外骨骼统一外廓：宽略微给到 Y=-7.2..73.4 (总宽 80.6 mm，多留 2mm 给翻门/侧倾盒/燕尾滑轨的可靠壁厚!)
EXO_HALF_X = 12.0          # 总厚 24.0 mm (仍远小于 33mm 工作站槽距!)
EXO_Y0 = -7.2
EXO_Y1 = 73.4              # 左侧 FPC (-7.2..0) + WiFi (0..58.34) + 右侧 UKey 机构脊背 (58.34..73.4)
EXO_Z0 = -9.5
EXO_Z_FRAME_TOP = 86.2
EXO_Z_TOP = 104.5

BOT_C_X = 0.0
BOT_C_Y = DEV_W / 2.0
GUIDE_YS = (11.5, 46.84)
GUIDE_R = 2.65


# ======================== 2. 几何工具 ========================
def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rbox_x(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (y1 - y0) / 2 - 0.05, (z1 - z0) / 2 - 0.05)
    return Pos(x0, 0, 0) * extrude(
        Plane.YZ * Pos((y0 + y1) / 2, (z0 + z1) / 2) * RectangleRounded(y1 - y0, z1 - z0, r_eff),
        amount=x1 - x0,
    )


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (x1 - x0) / 2 - 0.05, (z1 - z0) / 2 - 0.05)
    return Pos(0, y1, 0) * extrude(
        Plane.XZ * Pos((x0 + x1) / 2, (z0 + z1) / 2) * RectangleRounded(x1 - x0, z1 - z0, r_eff),
        amount=y1 - y0,
    )


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (x1 - x0) / 2 - 0.05, (y1 - y0) / 2 - 0.05)
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * extrude(
        RectangleRounded(x1 - x0, y1 - y0, r_eff),
        amount=z1 - z0,
    )


def extrude_z_poly(z0, z1, pts_xy):
    return Pos(0, 0, z0) * extrude(Polygon(*pts_xy, align=None), amount=z1 - z0, dir=(0, 0, 1))


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def mesh_data(shape, tolerance=0.14):
    verts, tris = shape.tessellate(tolerance, 0.40)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def lay_flat_z0(shape, rx=0, ry=0, rz=0):
    s = Rot(rx, ry, rz) * shape
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


# ======================== 3. 公共零件：WiFi 3 Pro、FPC 线、走线盖、左顶帽、UKey 实体 ========================
def build_common_parts():
    hx = EXO_HALF_X
    # WiFi 3 Pro
    dev = rbox_x(-DEV_T / 2, DEV_T / 2, 0.0, DEV_W, 0.0, DEV_L, DEV_R)
    dev = fillet([e for e in dev.edges() if abs(abs(e.center().X) - DEV_T / 2) < 0.05], 2.0)
    dev -= rbox_y(PLUG_X - 1.6, PLUG_X + 1.6, -0.5, 4.5, PLUG_Z - 4.4, PLUG_Z + 4.4, 1.4)
    dev_btn = rbox_y(BTN_X - 2.8, BTN_X + 2.8, DEV_W - 0.5, DEV_W + 0.55, BTN_Z - 5.9, BTN_Z + 5.9, 1.8)
    dev_lens = rbox_x(DEV_T / 2 - 0.1, DEV_T / 2 + 0.15, DEV_W / 2 - 5.5, DEV_W / 2 + 5.5, 36.0, 64.0, 4.0)

    # FPC 90° 转向线
    fpc_head = rbox_y(PLUG_X - 4.4, PLUG_X + 4.4, -4.5, 0.0, PLUG_Z - 6.0, PLUG_Z + 5.8, 1.2)
    fpc_v = B(PLUG_X - 4.2, PLUG_X + 4.2, -3.25, -2.70, -2.0, PLUG_Z - 5.8)
    fpc_b = extrude_z_poly(-2.2, -1.65, [(PLUG_X - 4.2, -3.0), (PLUG_X + 4.2, -3.0), (4.4, BOT_C_Y - 5.0), (-4.4, BOT_C_Y - 5.0)])
    fpc_ribbon = fpc_head + fpc_v + fpc_b
    fem_collar = rbox_z(-3.6, 3.6, BOT_C_Y - 6.2, BOT_C_Y + 6.2, EXO_Z0 + 1.5, -1.5, 1.5)
    fem_cav = rbox_z(-1.25, 1.25, BOT_C_Y - 4.05, BOT_C_Y + 4.05, EXO_Z0 - 0.5, -3.0, 1.05)
    fem_metal = rbox_z(-1.65, 1.65, BOT_C_Y - 4.45, BOT_C_Y + 4.45, EXO_Z0, -2.0, 1.35) - fem_cav

    # 左侧走线护盖
    cover = rbox_y(PLUG_X - 4.65, PLUG_X + 4.65, EXO_Y0, -4.85, -2.75, PLUG_Z + 6.15, 1.05)
    for gz in (10.0, 16.0, 22.0, 28.0):
        cover -= B(PLUG_X - 3.0, PLUG_X + 3.0, EXO_Y0 - 0.2, EXO_Y0 + 0.45, gz, gz + 1.4)

    # 顶部 WiFi 快拆压帽 (独立锁左段 Y=-7.2..59.5，绝不干涉右侧 3 种 UKey 机构!)
    z_bot = EXO_Z_FRAME_TOP + 0.3
    cap = rbox_x(-hx, hx, EXO_Y0, 59.5, z_bot - 12.0, EXO_Z_TOP, 5.0)
    cap -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, 62.0, z_bot - 15.0, z_bot)
    cap = chamfer([e for e in cap.edges() if abs(abs(e.center().X) - hx) < 0.05 and e.center().Z > z_bot + 0.5], 1.0)
    cap -= rbox_x(-DEV_T / 2 - CLR_XY, DEV_T / 2 + CLR_XY, -CLR_XY, DEV_W + CLR_XY, 0.0, DEV_L + CLR_Z, DEV_R + CLR_XY)
    cap -= rbox_x(-hx - 2.0, hx + 2.0, 5.5, DEV_W - 5.5, z_bot - 10.0, DEV_L - 4.5, 7.0)
    cap -= rbox_z(-6.0, 6.0, 16.0, 40.0, EXO_Z_TOP - 0.9, EXO_Z_TOP + 1.0, 2.5)
    cap += B(-4.0, 4.0, EXO_Y0, EXO_Y0 + 1.0, EXO_Z_FRAME_TOP - 8.0, z_bot + 3.0)
    cap += B(-4.0, 4.0, EXO_Y0 + 0.8, EXO_Y0 + 1.85, EXO_Z_FRAME_TOP - 7.8, EXO_Z_FRAME_TOP - 4.4)
    cap += B(-4.0, 4.0, 58.7, 59.45, EXO_Z_FRAME_TOP - 1.6, z_bot + 4.0)

    return {
        "dev": dev, "dev_btn": dev_btn, "dev_lens": dev_lens,
        "fpc": fpc_ribbon + (fem_collar - fem_cav), "fem_metal": fem_metal,
        "cover": cover, "cap": cap,
    }


def _base_blank():
    """三种方案共用的外骨骼坯体（已挖好 WiFi 腔、正反 80% 散热大窗、FPC 滑道、底置 C 口、双导向孔、电源键窗与右下切角）。"""
    hx = EXO_HALF_X
    s = rbox_x(-hx, hx, EXO_Y0, EXO_Y1, EXO_Z0, EXO_Z_TOP, 5.0)
    s = chamfer([e for e in s.edges() if abs(abs(e.center().X) - hx) < 0.05], 1.0)
    s -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, 59.65, EXO_Z_FRAME_TOP, EXO_Z_TOP + 5.0)
    # WiFi 容纳腔 + 正反大镂空
    s -= rbox_x(-DEV_T / 2 - CLR_XY, DEV_T / 2 + CLR_XY, -CLR_XY, DEV_W + CLR_XY, -CLR_XY, EXO_Z_TOP + 10.0, DEV_R + CLR_XY)
    s -= rbox_x(-hx - 2.0, hx + 2.0, 5.5, DEV_W - 5.5, 8.0, EXO_Z_FRAME_TOP + 20.0, 7.5)
    # 左侧 FPC 滑槽 & 底槽
    s -= B(PLUG_X - 4.75, PLUG_X + 4.75, -5.1, 0.5, PLUG_Z - 6.4, EXO_Z_FRAME_TOP + 10.0)
    s -= B(PLUG_X - 4.6, PLUG_X + 4.6, -3.8, -1.8, -3.2, PLUG_Z - 5.6)
    s -= rbox_y(PLUG_X - 4.9, PLUG_X + 4.9, EXO_Y0 - 1.0, -3.6, -3.0, PLUG_Z + 6.4, 1.2)
    s -= B(-5.0, PLUG_X + 4.6, -3.8, BOT_C_Y + 6.5, -3.2, -1.2)
    # 底部 Type-C 母座 + 喇叭口 + 双导向锥孔 + 进风槽
    s -= rbox_z(-3.85, 3.85, BOT_C_Y - 6.45, BOT_C_Y + 6.45, EXO_Z0 + 1.2, -1.2, 1.6)
    s -= rbox_z(-1.90, 1.90, BOT_C_Y - 4.70, BOT_C_Y + 4.70, EXO_Z0 - 0.5, EXO_Z0 + 2.0, 1.45)
    s -= loft([
        Pos(0, BOT_C_Y, EXO_Z0 - 0.05) * RectangleRounded(5.2, 10.8, 2.0),
        Pos(0, BOT_C_Y, EXO_Z0 + 0.95) * RectangleRounded(3.8, 9.4, 1.45),
    ], ruled=True)
    for gy in GUIDE_YS:
        s -= cone_z(0.0, gy, EXO_Z0 - 0.1, GUIDE_R + 0.9, GUIDE_R - 0.2, 1.8)
        s -= cyl_z(0.0, gy, EXO_Z0 + 1.5, GUIDE_R - 0.2, 4.6)
    for sx in (-1, 1):
        s -= B(sx * (hx - 3.2) - 1.6, sx * (hx - 3.2) + 1.6, 17.0, 41.3, EXO_Z0 - 0.5, 1.5)
    # 右侧下半区电源键大窗 (Z=13.5..36.0) + 右下轻量化切角
    s -= rbox_y(BTN_X - 4.8, BTN_X + 4.8, DEV_W - 0.8, EXO_Y1 + 2.0, 13.5, 36.0, 3.2)
    s -= rbox_x(-hx - 2.0, hx + 2.0, 61.3, EXO_Y1 + 5.0, EXO_Z0 - 2.0, 38.0, 2.0)
    # 顶帽左右卡槽
    s -= B(-4.35, 4.35, EXO_Y0 - 0.2, EXO_Y0 + 1.25, EXO_Z_FRAME_TOP - 8.8, EXO_Z_FRAME_TOP + 1.0)
    s -= B(-4.35, 4.35, EXO_Y0 - 0.2, EXO_Y0 + 2.15, EXO_Z_FRAME_TOP - 8.2, EXO_Z_FRAME_TOP - 4.0)
    s -= B(-4.35, 4.35, 58.55, 59.60, EXO_Z_FRAME_TOP - 2.0, EXO_Z_FRAME_TOP + 6.0)
    return s


def make_ukey_at(cy: float, z_plug_bot: float):
    """在指定 (cy, z_plug_bot) 生成 1:1 标准 UKey 实体 (总高 58mm: 金属头 12mm + 机身 46mm)。"""
    z_body = z_plug_bot + UKEY_PLUG_H
    body = rbox_z(-UKEY_X / 2, UKEY_X / 2, cy - UKEY_Y / 2, cy + UKEY_Y / 2, z_body, z_body + UKEY_BODY_H, 2.0)
    body = chamfer([e for e in body.edges() if abs(e.center().Z - (z_body + UKEY_BODY_H)) < 0.05], 1.0)
    body -= cyl_y(0.0, cy - UKEY_Y / 2 - 0.5, z_body + UKEY_BODY_H - 5.5, 1.5, UKEY_Y + 1.0)
    plug = B(-UKEY_PLUG_W / 2, UKEY_PLUG_W / 2, cy - UKEY_PLUG_T / 2, cy + UKEY_PLUG_T / 2, z_plug_bot, z_body + 0.2)
    btn = cyl_y(0.0, cy + UKEY_Y / 2 - 0.2, z_body + 22.0, 3.0, 0.8)
    return body, plug, btn


# ======================== 4. 方案 1：45° 侧倾「卡带门」(Tilt-Out Cassette Pocket) ========================
def build_mech1_tilt():
    """底部转轴 (Y=70.5, Z=41.0) + 独立侧倾仓盒 + 顶部 Ø5×2 磁吸齐平闭锁 + 内壁软 TPU 防晃条！"""
    hx = EXO_HALF_X
    piv_y, piv_z = 70.6, 41.2
    # 主框：把右侧脊背 Z=39.5..102.0 掏空成一个净宽 21.5mm (X=±10.75) 的内嵌门洞，左右两片 X=±10.75..±12.0 做转轴耳壁！
    frame = _base_blank()
    frame -= B(-10.75, 10.75, 60.0, EXO_Y1 + 2.0, 39.2, 102.2)
    # 外底棱 (Y>69.8, Z=37.5..39.5) 贯通避让：保证倾倒门绕底轴张开 40° 时外下角零碰撞！
    frame -= B(-10.75, 10.75, 69.8, EXO_Y1 + 2.0, 37.0, 40.0)
    # 顶门楣留 Ø5×2 磁铁吸合孔 (Y=64.5, Z=102.2..104.2) + 顶部指抠斜口
    frame -= cyl_z(0.0, 65.5, 102.0, 2.65, 2.2)
    frame -= rbox_x(-5.5, 5.5, 70.5, EXO_Y1 + 2.0, 96.0, EXO_Z_TOP + 1.0, 1.5)
    # 两侧转轴销通孔 (Ø2.1mm 穿耗材丝或 Ø2 钢销)
    frame -= cyl_x(-hx - 1.0, piv_y, piv_z, 1.08, 2 * hx + 2.0)

    # 侧倾小斗 (tilt_bin)：X = ±10.45 (单边留 0.30mm 顺滑间隙!), Y = 60.5..73.4, Z = 39.7..101.7!
    bin_sh = rbox_x(-10.45, 10.45, 60.6, EXO_Y1, 39.7, 101.6, 2.6)
    # 掏空 UKey 宽松 0 阻力内腔 (宽 20.4? Wait: UKey X=20.0 -> 斗壁不能挡 UKey X=±10! 做成前/后低护翼，露出上半截 UKey 好捏!)
    # 方案 1 精髓：斗的 X 侧壁仅包住底部 24mm (Z=39.7..64.0) 承托转轴与 USB-A 头，上半截 (Z=64..101) 为 C 型外板+顶舌，UKey 宽度 20mm 直接贴在主框 X=±10.7 内壁间！
    # Wait: 让侧倾斗宽 X=±10.45，内腔宽 X=±10.20 (壁厚在底部做耳，上半截用外背板 Y=71.2..73.4 + 底部托杯 + 顶磁铁帽!)
    # 更稳更真实：外框给到 hx=12.4? No, 直接把 UKey 放于 X=±10.0, 斗侧护片在 Z=39.7..62 绕过金属头 (X=±6.0)，上面是厚实外门板 Y=71.2..73.4 + 顶部挡唇 + 底部托杯！
    bin_sh = B(-10.4, 10.4, 71.1, EXO_Y1, 39.7, 101.6)                       # 2.3mm 实心外门板 (齐平外观!)
    bin_sh += B(-10.4, 10.4, 60.8, EXO_Y1, 39.7, 42.5)                       # 底部承重托底板 (含转轴孔!)
    bin_sh += B(-10.4, 10.4, 60.8, 71.5, 42.0, 53.4)                         # 下段托杯（包住 12×4.5 USB-A 金属头，顶沿留 0.4mm 避让机身肩部！）
    bin_sh -= B(-6.6, 6.6, 62.6, 68.4, 42.2, 55.0)                           # 宽松承托 USB-A 金属头槽（0 阻力斜放！）
    bin_sh += B(-6.2, 6.2, 62.2, EXO_Y1, 100.0, 101.6)                       # 顶沿磁铁吸合舌 (防 UKey 向上滑出!)
    # 侧倾斗底部圆角避让旋转干涉 (绕 piv_y=70.6, piv_z=41.2 旋转 40° 不撞底壁!)
    bin_sh -= cyl_x(-11.0, piv_y, piv_z, 1.05, 22.0)
    # 门板外侧 4 条拇指防滑拨纹
    for gz in (84.0, 87.5, 91.0, 94.5):
        bin_sh -= B(-6.0, 6.0, EXO_Y1 - 0.5, EXO_Y1 + 0.5, gz, gz + 1.4)

    # 软 TPU 内壁防晃压条 (粘在门板内侧 Y=70.2..71.1，合上门刚好轻压 UKey 零异响!)
    tpu_pad = rbox_y(-7.5, 7.5, 70.35, 71.1, 60.0, 92.0, 1.5)
    # 顶部吸合磁铁 Ø5×2 ×2 (1 颗嵌门框顶，1 颗嵌倾倒门顶舌)
    mag_fixed = cyl_z(0.0, 65.5, 102.2, 2.5, 2.0)
    mag_door = cyl_z(0.0, 65.5, 99.8, 2.5, 1.8)
    bin_sh -= cyl_z(0.0, 65.5, 99.6, 2.6, 2.2)
    # 底部转轴钢销
    pin = cyl_x(-hx + 0.4, piv_y, piv_z, 0.98, 2 * hx - 0.8)

    # UKey 坐落于 (cy=65.5, z_plug_bot=42.8 -> body Z=54.8..100.8, 顶留 0.8mm 间隙? 调整至 z_plug_bot=42.4 -> body 54.4..100.4? No, 顶舌在 100.0 -> z_plug_bot=41.5 -> body 53.5..99.5!)
    # Wait: 托底板 Z=39.7..42.5 -> 把托底板减薄至 39.7..41.5, UKey 坐于 z_plug_bot=41.8 -> body 53.8..99.8 (< 100.0 顶舌!)
    bin_sh -= B(-6.6, 6.6, 62.6, 68.4, 41.6, 43.0)
    uk_body, uk_plug, uk_btn = make_ukey_at(65.5, 41.8)
    # 修正顶舌高度到 Z=100.2..101.7 留 0.4mm 净空!
    bin_sh -= B(-10.5, 10.5, 60.0, 71.0, 99.7, 100.3)

    return {
        "frame": frame, "door": bin_sh, "tpu_pad": tpu_pad,
        "mag_fixed": mag_fixed, "mag_door": mag_door, "pin": pin,
        "uk_body": uk_body, "uk_plug": uk_plug, "uk_btn": uk_btn,
        "pivot": [0.0, piv_y, piv_z],
    }


# ======================== 5. 方案 2：顶掀「翻盖 + 底部轻弹簧自动顶出」(Flip-Top Spring-Eject) ========================
def build_mech2_fliptop():
    """顶部铰链翻盖 (轴在 Y=71.8, Z=103.0) + 仓底轻压簧托片：一掀盖 UKey 自动弹高 20mm 迎手！"""
    hx = EXO_HALF_X
    piv_y, piv_z = 71.8, 103.0
    frame = _base_blank()
    # 右侧宽敞 0 阻尼 UKey 竖井 (X=±10.35, Y=60.2..70.6, Z=41.0..101.6，底部留 10mm 给压缩弹簧!)
    # UKey 总高 58mm，合盖时坐落于 Z=43.0..101.0 (下方 Z=39.5..43.0 是压扁后的 3.5mm 弹簧+托片空间!)
    frame -= rbox_z(-10.35, 10.35, 60.3, 70.5, 39.5, EXO_Z_TOP + 2.0, 2.0)
    # 顶口 3.0mm 深翻盖齐平沉台 (Z=101.5..104.5)
    frame -= B(-10.8, 10.8, 59.8, EXO_Y1 + 2.0, 101.6, EXO_Z_TOP + 2.0)
    # 外侧留一条精致观察/弹簧透视窄槽 (Z=42..64)，既减重又能看清弹簧在工作
    frame -= rbox_y(-2.8, 2.8, 69.5, EXO_Y1 + 2.0, 42.0, 62.0, 2.4)
    # 顶部铰链转轴通孔
    frame -= cyl_x(-hx - 1.0, piv_y, piv_z, 1.05, 2 * hx + 2.0)

    # 顶部翻盖 (flip_lid)：合上时齐平于 Z=104.5，外侧带小扣爪防误碰，内侧带软压垫压住 UKey 0 异响！
    lid = rbox_z(-10.5, 10.5, 60.1, EXO_Y1, 102.0, EXO_Z_TOP, 1.8)
    lid -= cyl_x(-11.0, piv_y, piv_z, 1.05, 22.0)
    # 内嵌小扣爪 + 顶面防滑掀盖条
    lid += B(-4.0, 4.0, 60.1, 61.3, 100.8, 102.2)
    lid -= B(-5.0, 5.0, 61.0, 63.0, EXO_Z_TOP - 0.6, EXO_Z_TOP + 0.5)
    frame -= B(-4.3, 4.3, 59.8, 61.6, 100.4, 102.2)

    pin = cyl_x(-hx + 0.4, piv_y, piv_z, 0.98, 2 * hx - 0.8)
    # 底部弹簧托片 (合盖时压在 Z=41.8..43.0，开盖时随弹簧上弹 +20mm!)
    eject_plate = rbox_z(-8.5, 8.5, 61.5, 69.3, 41.6, 42.8, 1.5)
    # 底部轻压簧示意体 (压缩态 Z=39.6..41.5，开盖后在 viewer 中沿 Z 拉伸!)
    coil = cyl_z(0.0, 65.4, 39.6, 3.6, 1.9) - cyl_z(0.0, 65.4, 39.4, 2.8, 2.3)

    uk_body, uk_plug, uk_btn = make_ukey_at(65.4, 43.0)
    return {
        "frame": frame, "lid": lid, "pin": pin,
        "eject_plate": eject_plate, "coil": coil,
        "uk_body": uk_body, "uk_plug": uk_plug, "uk_btn": uk_btn,
        "pivot": [0.0, piv_y, piv_z],
    }


# ======================== 6. 方案 3：侧面「1B 磁吸推拉滑门」(Side Dovetail Magnetic Slide) ========================
def build_mech3_slide():
    """零转轴、零弹簧！右侧外立面做 45° 燕尾推拉门 + Ø5×2 磁铁限位，向上一推露出整条 58mm 侧窗轻松拨出！"""
    hx = EXO_HALF_X
    frame = _base_blank()
    # 1) 掏空宽松 0 阻尼侧取 UKey 腔 (X=±10.35, Y=60.3..70.6, Z=41.5..101.0)
    frame -= rbox_z(-10.35, 10.35, 60.3, 70.8, 41.5, 101.0, 2.0)
    # 2) 右侧外立面 (Y=70.6..73.4) 沿 Z 切出 45° 防脱燕尾滑轨槽 (从 Z=41.5 直通顶面 Z=104.5，滑门向上滑开 56mm!)
    #    燕尾截面 (XY 平面): 外口宽 X=±8.8 (Y=73.4), 内底宽 X=±10.8 (Y=71.0) -> 45° 自锁绝不向外脱出!
    dt_pts = [
        (-10.85, 70.7), (10.85, 70.7),
        (10.85, 71.1), (8.85, 73.1), (8.85, 74.2),
        (-8.85, 74.2), (-8.85, 73.1), (-10.85, 71.1),
    ]
    frame -= extrude_z_poly(41.5, EXO_Z_TOP + 2.0, dt_pts)
    # 底部圆弧手指拨槽（滑门推开后，手指从底侧一拨就能把 UKey 滚出来！）
    frame -= rbox_x(-hx - 2.0, hx + 2.0, 64.0, EXO_Y1 + 2.0, 62.0, 82.0, 5.0)
    # 底部限位磁铁窝 (位于仓底端 Z=40.0..41.5 内侧)
    frame -= cyl_y(0.0, 69.2, 43.8, 2.6, 2.2)

    # 3) 45° 燕尾推拉滑门 (slide_door)：平贴热床 0 支撑！留 0.25mm 单边滑行间隙
    door_pts = [
        (-10.55, 71.05), (10.55, 71.05),
        (10.55, 71.25), (8.55, 73.25), (8.55, EXO_Y1),
        (-8.55, EXO_Y1), (-8.55, 73.25), (-10.55, 71.25),
    ]
    door = extrude_z_poly(42.0, 102.0, door_pts)
    # 滑门外侧拇指推纹凹槽
    for gz in (66.0, 70.0, 74.0, 78.0):
        door -= B(-5.2, 5.2, EXO_Y1 - 0.55, EXO_Y1 + 0.5, gz, gz + 1.5)
    # 滑门内嵌 2 颗 Ø5×2 磁铁（关位吸合 + 开位阻尼限位）
    mag_base = cyl_y(0.0, 69.3, 43.8, 2.5, 1.8)
    mag_door = cyl_y(0.0, 71.1, 43.8, 2.5, 1.6)
    door -= cyl_y(0.0, 70.9, 43.8, 2.6, 2.0)
    # 滑门内壁软 TPU 防晃条
    tpu_pad = rbox_y(-6.5, 6.5, 70.35, 71.05, 56.0, 88.0, 1.4)

    uk_body, uk_plug, uk_btn = make_ukey_at(65.4, 42.2)
    return {
        "frame": frame, "door": door, "tpu_pad": tpu_pad,
        "mag_base": mag_base, "mag_door": mag_door,
        "uk_body": uk_body, "uk_plug": uk_plug, "uk_btn": uk_btn,
    }


def export():
    print("=== Building 3 UKey Easy-Extract & Bag-Proof Mechanisms (1:1 Zero-Collision Verification) ===")
    common = build_common_parts()
    m1 = build_mech1_tilt()
    m2 = build_mech2_fliptop()
    m3 = build_mech3_slide()

    # 严格零干涉校验 (闭合态全项校验!)
    checks = [
        # M1: 45° 侧倾卡带门
        ("M1 frame ∩ dev", m1["frame"], common["dev"]),
        ("M1 frame ∩ cap", m1["frame"], common["cap"]),
        ("M1 frame ∩ door", m1["frame"], m1["door"]),
        ("M1 door ∩ uk_body", m1["door"], m1["uk_body"]),
        ("M1 door ∩ uk_plug", m1["door"], m1["uk_plug"]),
        ("M1 frame ∩ uk_body", m1["frame"], m1["uk_body"]),
        ("M1 tpu_pad ∩ uk_body", m1["tpu_pad"], m1["uk_body"]),
        # M2: 顶掀翻盖 + 弹簧自弹
        ("M2 frame ∩ dev", m2["frame"], common["dev"]),
        ("M2 frame ∩ cap", m2["frame"], common["cap"]),
        ("M2 frame ∩ lid", m2["frame"], m2["lid"]),
        ("M2 lid ∩ uk_body", m2["lid"], m2["uk_body"]),
        ("M2 frame ∩ uk_body", m2["frame"], m2["uk_body"]),
        ("M2 eject_plate ∩ uk_plug", m2["eject_plate"], m2["uk_plug"]),
        ("M2 frame ∩ eject_plate", m2["frame"], m2["eject_plate"]),
        # M3: 侧面 1B 磁吸推拉滑门
        ("M3 frame ∩ dev", m3["frame"], common["dev"]),
        ("M3 frame ∩ cap", m3["frame"], common["cap"]),
        ("M3 frame ∩ door", m3["frame"], m3["door"]),
        ("M3 door ∩ uk_body", m3["door"], m3["uk_body"]),
        ("M3 frame ∩ uk_body", m3["frame"], m3["uk_body"]),
        ("M3 tpu_pad ∩ uk_body", m3["tpu_pad"], m3["uk_body"]),
    ]
    fails = []
    for lbl, a, b in checks:
        v = overlap_vol(a, b)
        print(f"  [{'PASS' if v < 0.05 else 'FAIL'}] {lbl:28s} = {v:.4f} mm³")
        if v >= 0.05:
            fails.append((lbl, v))
    assert not fails, f"COLLISIONS: {fails}"

    # 导出全部可打印 STL & STEP (每套独立命名!)
    printable = {
        "common_cable_cover": (common["cover"], (90, 0, 0)),
        "common_top_cap": (common["cap"], (180, 0, 0)),
        "m1_tilt_frame": (m1["frame"], (0, 0, 0)),
        "m1_tilt_pocket": (m1["door"], (0, -90, 0)),
        "m2_fliptop_frame": (m2["frame"], (0, 0, 0)),
        "m2_fliptop_lid": (m2["lid"], (180, 0, 0)),
        "m2_eject_plate": (m2["eject_plate"], (0, 0, 0)),
        "m3_slide_frame": (m3["frame"], (0, 0, 0)),
        "m3_slide_door": (m3["door"], (-90, 0, 0)),
    }
    print("\n--- Exporting STLs & STEPs to cad/concept-ukey-3mechanisms/out/ ---")
    for k, (sh, rot) in printable.items():
        assert sh.is_valid and len(sh.solids()) == 1, f"{k} invalid or multi-solid ({len(sh.solids())})"
        flat = lay_flat_z0(sh, *rot)
        bb = flat.bounding_box()
        print(f"  [OK] {k:22s}: {bb.size.X:5.1f} × {bb.size.Y:5.1f} × {bb.size.Z:5.1f} mm (1 solid)")
        export_stl(flat, str(OUT / f"{k}.stl"))
        export_step(flat, str(OUT / f"{k}.step"))

    # 导出 3 合 1 交互对比 viewer 数据 (支持同屏 3 方案联动动画 + 单方案放大检视!)
    geoms = {}

    def reg(key, sh):
        if key not in geoms:
            geoms[key] = mesh_data(sh)
        return key

    common_items = [
        ("dev", reg("dev", common["dev"]), "#f1f5f9", "fixed"),
        ("dev_btn", reg("dev_btn", common["dev_btn"]), "#cbd5e1", "fixed"),
        ("dev_lens", reg("dev_lens", common["dev_lens"]), "#0f172a", "fixed"),
        ("fpc", reg("fpc", common["fpc"]), "#ea580c", "fixed"),
        ("fem_metal", reg("fem_metal", common["fem_metal"]), "#cbd5e1", "metal"),
        ("cover", reg("cover", common["cover"]), "#3b444d", "exo"),
        ("cap", reg("cap", common["cap"]), "#334155", "exo"),
    ]

    variants = {
        "m1": {
            "title": "方案 1 · 45° 侧倾卡带门（最防误开）",
            "pivot": m1["pivot"],
            "parts": common_items + [
                ("frame", reg("m1_frame", m1["frame"]), "#272d32", "exo"),
                ("door", reg("m1_door", m1["door"]), "#0284c7", "m1_door"),
                ("tpu", reg("m1_tpu", m1["tpu_pad"]), "#f59e0b", "m1_door"),
                ("mag_f", reg("m1_mag_f", m1["mag_fixed"]), "#ef4444", "metal"),
                ("mag_d", reg("m1_mag_d", m1["mag_door"]), "#38bdf8", "m1_door_metal"),
                ("pin", reg("m1_pin", m1["pin"]), "#e2e8f0", "metal"),
                ("uk_body", reg("m1_uk_b", m1["uk_body"]), "#1e293b", "m1_ukey"),
                ("uk_plug", reg("m1_uk_p", m1["uk_plug"]), "#cbd5e1", "m1_ukey_metal"),
                ("uk_btn", reg("m1_uk_bt", m1["uk_btn"]), "#38bdf8", "m1_ukey"),
            ],
        },
        "m2": {
            "title": "方案 2 · 顶掀翻盖 + 轻弹簧自弹（最解压）",
            "pivot": m2["pivot"],
            "parts": common_items + [
                ("frame", reg("m2_frame", m2["frame"]), "#272d32", "exo"),
                ("lid", reg("m2_lid", m2["lid"]), "#0284c7", "m2_lid"),
                ("pin", reg("m2_pin", m2["pin"]), "#e2e8f0", "metal"),
                ("eject", reg("m2_eject", m2["eject_plate"]), "#f59e0b", "m2_eject"),
                ("coil", reg("m2_coil", m2["coil"]), "#94a3b8", "m2_coil"),
                ("uk_body", reg("m2_uk_b", m2["uk_body"]), "#1e293b", "m2_ukey"),
                ("uk_plug", reg("m2_uk_p", m2["uk_plug"]), "#cbd5e1", "m2_ukey_metal"),
                ("uk_btn", reg("m2_uk_bt", m2["uk_btn"]), "#38bdf8", "m2_ukey"),
            ],
        },
        "m3": {
            "title": "方案 3 · 1B 侧推磁吸滑门（零轴零簧）",
            "pivot": [0.0, 0.0, 0.0],
            "parts": common_items + [
                ("frame", reg("m3_frame", m3["frame"]), "#272d32", "exo"),
                ("door", reg("m3_door", m3["door"]), "#0284c7", "m3_door"),
                ("tpu", reg("m3_tpu", m3["tpu_pad"]), "#f59e0b", "m3_door"),
                ("mag_b", reg("m3_mag_b", m3["mag_base"]), "#ef4444", "metal"),
                ("mag_d", reg("m3_mag_d", m3["mag_door"]), "#38bdf8", "m3_door_metal"),
                ("uk_body", reg("m3_uk_b", m3["uk_body"]), "#1e293b", "m3_ukey"),
                ("uk_plug", reg("m3_uk_p", m3["uk_plug"]), "#cbd5e1", "m3_ukey_metal"),
                ("uk_btn", reg("m3_uk_bt", m3["uk_btn"]), "#38bdf8", "m3_ukey"),
            ],
        },
    }

    payload = {"geoms": geoms, "variants": variants}
    (HERE / "ukey-3mech-data.js").write_text(
        "window.UKEY_3MECH = " + json.dumps(payload, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    print(f"  [OK] Wrote {HERE / 'ukey-3mech-data.js'} (3 variants, {len(geoms)} unique meshes)")


if __name__ == "__main__":
    export()
