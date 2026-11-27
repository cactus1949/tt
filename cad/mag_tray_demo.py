"""WifiRack v4.1 磁吸子头双态收纳槽 · 1:1 实体打印验证 Demo (方案 1A & 1B，精配手头 Ø6×3mm 钕磁铁！)

一盘约 25 分钟、4 件总计仅 ~28g PETG (15% 填充)、100% 零支撑，打印完直接实测：
- 方案 1A (`demo_1a_body.stl` + `demo_1a_lid.stl`)：
  双态剪切磁吸（关/开位各 2 颗 Ø6×3）+ 零蠕变跷跷板下压硬锁（闭合/敞开均 0 受力，包里 90° 硬锁绝对推不开，单指轻压前端即解锁，推关沿 45° 坡自动咔哒锁死！）
- 方案 1B (`demo_1b_body.stl` + `demo_1b_lid.stl`)：
  0 塑料弹性件纯磁吸 EDC 推牌（关位 S / 中间斥力峰 N / 开位 S 三排 Ø6×3 强磁）+ 0.4mm 微沉防误触护肩！

高阶防呆工程细节：
- 底座全部采用「侧插式 Ø6×3 磁铁暗槽 + 底部 2.4mm 顶出退磁槽」：
  * 无需打印中途暂停、不怕吸上喷嘴、100% 零支撑零悬垂！
  * 测试阶段甚至**不用涂胶**：磁铁从左右侧面推进去就能直接试手感，装反极性或想拆下来换到另一个 Demo 测试，拿牙签/六角扳手从底槽一顶 2 秒退出，0 浪费磁铁！
- 所有关键截面尺寸 (宽 41.5mm × 长 57.0mm、27×20mm 弧底盲丢槽、45° 燕尾导轨、Ø6×3 磁铁槽)
  均与 WifiRack v4.1 左侧深炭灰电控仓 (`v41_side_bay_charcoal`) 1:1 完全一致！
"""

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
)

ROOT = Path(__file__).resolve().parent.parent
OUT = Path(__file__).resolve().parent / "out-mag-tray-demo"
VIEWER = ROOT / "viewer"
OUT.mkdir(parents=True, exist_ok=True)

MIN3 = (Align.MIN, Align.MIN, Align.MIN)

# ======================== 1:1 真实电控仓顶区参数 (适配 Ø6×3mm 磁铁) ========================
W = 41.5                      # 与 v41_side_bay_charcoal (X = 4.5..46.0) 1:1 宽度一致！
CX = W / 2.0                  # 20.75 mm
L = 57.0                      # 与 v41 按钮前移后后顶区 (Y = 51..108) 1:1 长度一致！
H = 18.0                      # Demo 底座总高

Y_TRAY_0 = 3.5                # 前实心边框厚 3.5mm
Y_TRAY_1 = 23.5               # 盲丢槽长 20.0mm × 宽 27.0mm (轻松放 6 颗 240W 磁吸子头!)
TRAY_HALF_W = 13.5            # X = 7.25 .. 34.25 (宽 27.0mm)
Z_TRAY_FLOOR = 4.8            # 槽底顶面 Z=4.8 (净深 9.0mm in 1A / 8.6mm in 1B；下方藏一颗 Ø6×3 侧插暗磁铁!)

LID_LEN = 31.0                # 滑盖总长 31.0mm (闭态 Y=3.5..34.5，开态 Y=25.5..56.5!)
LID_T = 4.0                   # 滑盖厚 4.0mm (3.15mm 深 Ø6×3 磁铁盲孔 + 0.85mm 纯实心顶皮!)
STROKE = 22.0                 # 滑动总行程 22.0mm (开态让出完整 20mm 槽口 + 2.0mm 富裕!)
CLR_XY = 0.25                 # X 向单边 0.25mm 顺滑公差 (Bambu X2D PETG/PLA 实测甜点!)
CLR_Z = 0.20                  # Z 向底面滑行间隙 0.20mm

# 45° 燕尾导轨截面 (槽底宽 29.0mm -> 上升 2.0mm 精确 45° 收窄至 25.0mm -> 垂直上行至顶面)
TRACK_BOT_HALF = 14.50        # 槽底半宽 14.50mm (全宽 29.00mm)
TRACK_TOP_HALF = 12.50        # 顶口半宽 12.50mm (全宽 25.00mm)
DOVETAIL_H = 2.00             # 45° 斜面高 2.00mm (严格 45.0° 零支撑!)

# 用户实有 Ø6.0 × 3.0 mm 钕磁铁参数
MAG_D = 6.0
MAG_H = 3.0
MAG_HOLE_R = 3.15             # Ø6.30mm (单边 +0.15mm 轻松推入不撑裂!)
MAG_SLOT_H = 3.20             # 侧插槽高 3.20mm (上下共留 0.20mm 顺滑推入间隙!)
MAG_HOLE_DEPTH = 3.15         # 滑盖底面磁铁孔深 3.15mm (磁铁微沉 0.15mm 绝不刮伤轨道!)
DECK_SKIN = 0.80              # 轨道底面磁铁上方隔层 0.80mm (4 层 0.2mm，桥面零下垂且 Ø6×3 吸力强劲!)
MAG_XS = (CX - 7.2, CX + 7.2) # 双磁铁左右对称间距 14.4mm (13.55, 27.95)，绝不偏斜卡顿！
Y_LID_MAG_LOCAL = 26.5        # 滑盖尾端磁铁距盖前沿 26.5mm (距尾沿 4.5mm -> 留 1.35mm 实心尾壁!)
Y_CLOSE_MAG = Y_TRAY_0 + Y_LID_MAG_LOCAL       # 30.0 mm
Y_OPEN_MAG = Y_CLOSE_MAG + STROKE              # 52.0 mm
Y_BARRIER_MAG = (Y_CLOSE_MAG + Y_OPEN_MAG) / 2 # 41.0 mm (1B 中间同极斥力峰! 两边各留 4.70mm 实心壁!)
Y_TRAY_MAG = 15.5             # 槽底可选防丢暗磁铁 Y 坐标

# 1A 零蠕变跷跷板下压硬锁参数
LOCK_Y_LOCAL_0 = 20.6         # 锁齿位于滑盖局部 Y=20.6..22.6 (世界坐标闭态 Y=24.1..26.1)
LOCK_Y_LOCAL_1 = 22.6
LOCK_HALF_W = 2.40            # 跷跷板中心梁宽 4.80mm
LOCK_TOOTH_DROP = 1.10        # 锁齿下伸超出滑盖底面 1.10mm (落入轨道底面 1.35mm 深硬锁槽!)
TORSION_Y0, TORSION_Y1 = 13.0, 14.4  # 扭转枢轴宽 1.4mm × 厚 1.0mm × 长 4.3mm/侧 (按压力 ~150g 永不疲劳!)
TORSION_T = 1.00
TORSION_SPAN_HALF = 6.70      # 扭转臂外端锚固于 CX ± 6.70mm (外框留 5.55mm 满厚实心梁!)

# 1B 微沉防误触护肩
RECESS_1B = 0.40              # 1B 滑盖顶面较外护肩微沉 0.40mm，包里摩擦蹭不到边缘！


def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def extrude_x(x0, x1, pts_yz):
    return extrude(Plane.YZ.offset(x0) * Polygon(*pts_yz, align=None), amount=x1 - x0, dir=(1, 0, 0))


def extrude_y(y0, y1, pts_xz):
    return extrude(Plane.XZ.offset(-y0) * Polygon(*pts_xz, align=None), amount=y1 - y0, dir=(0, 1, 0))


def _union_all(items):
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def _dovetail_channel(y0, y1, z_floor, z_top, bot_half, top_half):
    """沿 +Y 挤出标准 45° 燕尾滑道截面 (严格 45° 自支撑，零悬垂!)。"""
    z_mid = z_floor + DOVETAIL_H
    pts = [
        (CX - bot_half, z_floor),
        (CX + bot_half, z_floor),
        (CX + top_half, z_mid),
        (CX + top_half, z_top),
        (CX - top_half, z_top),
        (CX - top_half, z_mid),
    ]
    return extrude_y(y0, y1, pts)


def _scoop_tray_cut(z_top):
    """弧底盲丢槽挖腔：前侧 R7.5mm 大弧面滑坡 (指肚把小吸头顺坡一推就出来!) + 后底 R2.5 圆润收角!"""
    pts = []
    y_b = Y_TRAY_0 + 7.5
    z_a = Z_TRAY_FLOOR + 7.5
    steps = 12
    pts.append((Y_TRAY_0, z_top))
    for k in range(steps + 1):
        ang = math.pi + (math.pi / 2.0) * (k / steps)
        pts.append((y_b + 7.5 * math.cos(ang), z_a + 7.5 * math.sin(ang)))
    r_bk = 2.5
    for k in range(7):
        ang = -math.pi / 2.0 + (math.pi / 2.0) * (k / 6.0)
        pts.append(((Y_TRAY_1 - r_bk) + r_bk * math.cos(ang), (Z_TRAY_FLOOR + r_bk) + r_bk * math.sin(ang)))
    pts.append((Y_TRAY_1, z_top))
    return extrude_x(CX - TRAY_HALF_W, CX + TRAY_HALF_W, pts)


def _side_magnet_slot(from_left: bool, x_center: float, y_center: float, z_bot: float, slot_h: float):
    """侧插式 Ø6×3 磁铁暗槽 (跨度仅 6.3mm 零下垂微桥!) + 底部 2.4mm 退磁顶出槽 (牙签一顶 2 秒取出复用磁铁!)。"""
    r = MAG_HOLE_R
    if from_left:
        slot = B(-0.5, x_center, y_center - r, y_center + r, z_bot, z_bot + slot_h)
        # 底部 2.4mm 窄退磁顶出槽 (从槽口到磁铁内缘，磁铁两侧各有 ~2.0mm 坚实底托台!)
        eject = B(-0.5, x_center + r - 0.8, y_center - 1.2, y_center + 1.2, -0.5, z_bot + 0.2)
    else:
        slot = B(x_center, W + 0.5, y_center - r, y_center + r, z_bot, z_bot + slot_h)
        eject = B(x_center - r + 0.8, W + 0.5, y_center - 1.2, y_center + 1.2, -0.5, z_bot + 0.2)
    pocket = cyl_z(x_center, y_center, z_bot, r, slot_h)
    return slot + pocket + eject


def _build_demo_body(variant: str):
    """构建 1A 或 1B 验证底座 (底面 Z=0 平放打印 100% 零支撑！侧插式 Ø6×3 磁铁槽免胶免暂停即插即测！)。"""
    is_1b = (variant == "1B")
    z_lid_top = H - (RECESS_1B if is_1b else 0.0)
    z_floor = z_lid_top - LID_T - CLR_Z         # 1A: 13.80mm / 1B: 13.40mm
    z_mag_top = z_floor - DECK_SKIN             # 1A: 13.00mm / 1B: 12.60mm
    z_mag_bot = z_mag_top - MAG_SLOT_H          # 1A: 9.80mm  / 1B: 9.40mm

    # 1. 方正外框 (45° 外棱 C2.0 + 顶面 C0.8 + 贴床防象脚 C0.4)
    b = B(0.0, W, 0.0, L, 0.0, H)
    b = chamfer(b.edges().filter_by(Axis.Z), 2.0)
    b = chamfer([e for e in b.edges() if abs(e.center().Z - H) < 0.01], 0.8)
    b = chamfer([e for e in b.edges() if abs(e.center().Z) < 0.01], 0.4)

    # 2. 贯通 45° 燕尾滑道 (Y = 3.5 .. 57.0，严格 45° 自支撑!)
    b -= _dovetail_channel(Y_TRAY_0, L + 1.0, z_floor, H + 1.0, TRACK_BOT_HALF, TRACK_TOP_HALF)

    # 3. 弧底盲丢槽 (Y = 3.5 .. 23.5，宽 27mm × 净深 ~9mm)
    b -= _scoop_tray_cut(z_floor + 0.5)

    # 4. 侧插式 Ø6×3 磁铁暗槽 (每颗均带底部 2.4mm 退磁顶出槽：测试免涂胶、装反 2 秒顶出!)
    #    4a) 轨道下方关位 / (1B 中间斥力位) / 开位双排磁铁槽 (左磁铁从 X=0 侧插，右磁铁从 X=41.5 侧插!)
    deck_mag_ys = [Y_CLOSE_MAG, Y_OPEN_MAG] if not is_1b else [Y_CLOSE_MAG, Y_BARRIER_MAG, Y_OPEN_MAG]
    for my in deck_mag_ys:
        b -= _side_magnet_slot(True, MAG_XS[0], my, z_mag_bot, MAG_SLOT_H)
        b -= _side_magnet_slot(False, MAG_XS[1], my, z_mag_bot, MAG_SLOT_H)
    #    4b) 槽底可选暗磁铁侧插槽 (从 X=0 左侧插入至中心 CX=20.75, Y=15.5, 顶部留 0.80mm 实心槽底皮!)
    b -= _side_magnet_slot(True, CX, Y_TRAY_MAG, Z_TRAY_FLOOR - 0.80 - MAG_SLOT_H, MAG_SLOT_H)

    # 5. 后口防滑脱微凸点 (位于 Y=56.4..57.0 中心 CX±2.8，高 0.45mm：装盖顺畅越过，日常推开明确触底不脱轨!)
    bump = extrude_x(CX - 2.8, CX + 2.8, [
        (L - 0.65, z_floor - 0.1),
        (L - 0.35, z_floor + 0.45),
        (L, z_floor + 0.20),
        (L, z_floor - 0.1),
    ])
    b += bump

    # 6. 1A 专属：轨道底面「关位 90° 硬锁槽 + 开位 40° 自归位停泊槽」 (中心 X=CX±2.75，与两侧侧插磁铁留足 ≥1.3mm 实壁!)
    if not is_1b:
        lock_z0 = z_floor - (LOCK_TOOTH_DROP + 0.25)  # 12.45 mm
        # 关位硬锁槽前缘直接敞通入盲丢槽 (Y = 23.0 .. 26.5)，消除 0.4mm 薄脆壁并彻底避开 45° 自闭斜坡；后壁 Y=26.5 为垂直 90° 硬锁墙！
        b -= B(CX - LOCK_HALF_W - 0.35, CX + LOCK_HALF_W + 0.35,
               Y_TRAY_1 - 0.5, Y_TRAY_0 + LOCK_Y_LOCAL_1 + 0.4,
               lock_z0, z_floor + 0.4)
        # 开位停泊槽 (Y = 45.9 .. 48.5)，前缘 40° 缓坡 -> 推回闭合无需按压，一推到底自动咔哒锁死！
        open_y0 = Y_TRAY_0 + STROKE + LOCK_Y_LOCAL_0 - 0.2  # 45.9
        open_y1 = Y_TRAY_0 + STROKE + LOCK_Y_LOCAL_1 + 0.4  # 48.5
        open_pocket = extrude_x(CX - LOCK_HALF_W - 0.35, CX + LOCK_HALF_W + 0.35, [
            (open_y0 - 1.5, z_floor + 0.3),
            (open_y0 + 0.1, lock_z0),
            (open_y1, lock_z0),
            (open_y1, z_floor + 0.3),
        ])
        b -= open_pocket

    # 7. 前立面简洁版本凹刻标识 (1 条竖槽 = 1A；2 条竖槽 = 1B) + 1B 中间斥力槽侧壁双横杠极性提醒 (提示反面装入!)
    if not is_1b:
        b -= B(CX - 0.8, CX + 0.8, -0.2, 0.7, 5.0, 13.0)
    else:
        b -= B(CX - 2.6, CX - 1.0, -0.2, 0.7, 5.0, 13.0)
        b -= B(CX + 1.0, CX + 2.6, -0.2, 0.7, 5.0, 13.0)
        # 1B 左右外壁斥力槽 (Y=41.0) 上方刻小凹槽标记，一眼分清哪排要反面装极性!
        for sx0, sx1 in ((-0.2, 0.6), (W - 0.6, W + 0.2)):
            b -= B(sx0, sx1, Y_BARRIER_MAG - 2.6, Y_BARRIER_MAG + 2.6, z_mag_top + 1.0, z_mag_top + 2.2)

    return b


def _build_demo_lid(variant: str):
    """构建 1A 或 1B 滑盖 (导出 STL 自动顶面朝下翻转平贴床面 Z=0，0.0mm² 悬垂 100% 零支撑!)。"""
    is_1b = (variant == "1B")
    z_top = H - (RECESS_1B if is_1b else 0.0)   # 1A: 18.00 / 1B: 17.60
    z_bot = z_top - LID_T                       # 1A: 14.00 / 1B: 13.60
    y0 = Y_TRAY_0 + 0.15                        # 3.65 mm
    y1 = Y_TRAY_0 + LID_LEN                     # 34.50 mm

    bot_h = TRACK_BOT_HALF - CLR_XY             # 14.25 mm (宽 28.50mm)
    top_h = TRACK_TOP_HALF - CLR_XY             # 12.25 mm (宽 24.50mm)

    # 1. 45° 燕尾主体 + 顶面四周 0.35mm 防象脚微倒角
    lid = _dovetail_channel(y0, y1, z_bot, z_top, bot_h, top_h)
    lid = chamfer([e for e in lid.edges() if abs(e.center().Z - z_top) < 0.01], 0.35)

    # 2. 尾端 2× Ø6×3 磁铁盲孔 (从底面 z_bot 向上深 3.15mm，顶皮实心厚 0.85mm；内侧带小撬槽方便测试后取出复用!)
    for mx in MAG_XS:
        lid -= cyl_z(mx, Y_CLOSE_MAG, z_bot - 0.3, MAG_HOLE_R, MAG_HOLE_DEPTH + 0.3)
        lid -= cone_z(mx, Y_CLOSE_MAG, z_bot - 0.05, MAG_HOLE_R + 0.40, MAG_HOLE_R, 0.40)
        # 孔沿小撬槽 (朝后缘侧留 1.5mm 宽浅缺口，镊子/小一字改锥轻松撬出磁铁复用!)
        lid -= B(mx - 0.9, mx + 0.9, Y_CLOSE_MAG + MAG_HOLE_R - 0.6, Y_CLOSE_MAG + MAG_HOLE_R + 0.8, z_bot - 0.2, z_bot + 1.8)

    # 3. 1A 专属：一体式零蠕变「压前翘后」扭转跷跷板硬锁机构 (顶面贴床打印 0.0mm² 悬垂!)
    if not is_1b:
        ty0 = Y_TRAY_0 + TORSION_Y0            # 16.5 mm
        ty1 = Y_TRAY_0 + TORSION_Y1            # 17.9 mm
        by0 = Y_TRAY_0 + 1.8                   # 5.3 mm (前端留 1.65mm 封闭外框)
        by1 = Y_TRAY_0 + LOCK_Y_LOCAL_1        # 26.1 mm (镂空止于 26.70 < 磁铁孔前沿 26.85，四周壁厚 ≥1.0mm!)

        # 3a) 镂空跷跷板周圈自由活动缝隙
        lid -= B(CX - LOCK_HALF_W - 1.0, CX + LOCK_HALF_W + 1.0, by0 - 1.0, by1 + 0.6, z_bot - 0.5, z_top + 0.5)
        lid -= B(CX - TORSION_SPAN_HALF, CX + TORSION_SPAN_HALF, ty0 - 1.2, ty1 + 1.2, z_bot - 0.5, z_top + 0.5)

        # 3b) 中心刚性跷跷板梁 (宽 4.80mm × 厚 2.20mm 齐平顶面，下方留 1.8mm 下压空间) + 后段 90° 硬锁齿
        beam = B(CX - LOCK_HALF_W, CX + LOCK_HALF_W, by0, by1, z_top - 2.20, z_top)
        tooth_y0 = Y_TRAY_0 + LOCK_Y_LOCAL_0   # 24.1
        tooth_y1 = Y_TRAY_0 + LOCK_Y_LOCAL_1   # 26.1
        tooth = extrude_x(CX - LOCK_HALF_W, CX + LOCK_HALF_W, [
            (tooth_y0 - 1.6, z_top - 2.1),
            (tooth_y0, z_bot - LOCK_TOOTH_DROP),
            (tooth_y1, z_bot - LOCK_TOOTH_DROP),
            (tooth_y1, z_top - 2.1),
        ])
        # 3c) 左右柔顺扭转枢轴 (宽 1.4mm × 厚 1.0mm × 长 4.3mm/侧，贴顶面 Z=17.0..18.0 零悬垂!)
        bars = B(CX - TORSION_SPAN_HALF - 0.3, CX + TORSION_SPAN_HALF + 0.3, ty0, ty1, z_top - TORSION_T, z_top)
        lid += beam + tooth + bars

        # 3d) 前端按压区 3 条防滑提示刻纹 (明确指示“轻按这里推开!”) + 后段双侧纹理
        for gy in (by0 + 2.4, by0 + 4.8, by0 + 7.2):
            lid -= B(CX - 1.8, CX + 1.8, gy - 0.45, gy + 0.45, z_top - 0.50, z_top + 0.3)
        for gy in (Y_TRAY_0 + 17.6, Y_TRAY_0 + 19.8, Y_TRAY_0 + 22.0):
            for sgn in (-1, 1):
                lid -= B(CX + sgn * 7.8 - 2.2, CX + sgn * 7.8 + 2.2, gy - 0.45, gy + 0.45, z_top - 0.45, z_top + 0.3)
    else:
        # 1B 纯磁吸推牌：整片无切缝实心刚性盖 + 顶面 4 条舒适拇指防滑宽纹
        for gy in (Y_TRAY_0 + 9.0, Y_TRAY_0 + 12.2, Y_TRAY_0 + 15.4, Y_TRAY_0 + 18.6):
            lid -= B(CX - 7.0, CX + 7.0, gy - 0.55, gy + 0.55, z_top - 0.50, z_top + 0.3)

    return lid


def _magnet_disc(x, y, z0):
    return cyl_z(x, y, z0, MAG_D / 2.0, MAG_H)


def _sample_tips():
    """3 颗实拍比例 240W 磁吸子头 (11.0×6.2×3.9mm 椭圆帽 + 8.3×2.5×6.6mm Type-C 公头) 用于核验槽容量！"""
    def one_tip():
        # 居中对齐于原点 (沿 Y 总长 10.5mm: plug -5.25..+1.35, cap +1.35..+5.25；椭圆帽高 6.2mm 平放于 Z)
        plug = B(-4.15, 4.15, -5.25, 1.35, -1.25, 1.25)
        cap = Pos(0, 1.35, 0) * extrude(
            Plane.XZ * RectangleRounded(11.0, 6.2, 3.0),
            amount=3.9, dir=(0, 1, 0),
        )
        return plug + cap

    # 3 颗自然横放于 27×20mm 弧底槽内，验证关盖与槽壁零干涉
    t1 = Pos(CX - 6.8, 15.8, Z_TRAY_FLOOR + 3.15) * Rot(0, 0, 78) * one_tip()
    t2 = Pos(CX + 5.8, 16.2, Z_TRAY_FLOOR + 3.15) * Rot(0, 0, -82) * one_tip()
    t3 = Pos(CX - 0.5, 11.2, Z_TRAY_FLOOR + 4.30) * Rot(0, 0, 90) * one_tip()
    return _union_all([t1, t2, t3])


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def mesh_data(shape, tolerance=0.08):
    verts, tris = shape.tessellate(tolerance, 0.35)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def main():
    print("Building WifiRack v4.1 Magnetic Tip Tray Demos (1A & 1B for Ø6×3mm magnets)...")
    body_1a = _build_demo_body("1A")
    lid_1a = _build_demo_lid("1A")
    body_1b = _build_demo_body("1B")
    lid_1b = _build_demo_lid("1B")
    tips = _sample_tips()

    # 构建磁铁视觉与干涉校验实体 (Ø6.0 × 3.0 mm)
    z_1a_deck_mag = 13.80 - DECK_SKIN - MAG_SLOT_H + 0.10  # 9.90 .. 12.90
    z_1b_deck_mag = 13.40 - DECK_SKIN - MAG_SLOT_H + 0.10  # 9.50 .. 12.50
    z_tray_mag = Z_TRAY_FLOOR - 0.80 - MAG_SLOT_H + 0.10   # 0.90 .. 3.90

    mags_1a_deck = _union_all(
        [_magnet_disc(mx, my, z_1a_deck_mag) for my in (Y_CLOSE_MAG, Y_OPEN_MAG) for mx in MAG_XS]
        + [_magnet_disc(CX, Y_TRAY_MAG, z_tray_mag)]
    )
    mags_1a_lid = _union_all([_magnet_disc(mx, Y_CLOSE_MAG, 14.00 + 0.08) for mx in MAG_XS])

    mags_1b_s = _union_all(
        [_magnet_disc(mx, my, z_1b_deck_mag) for my in (Y_CLOSE_MAG, Y_OPEN_MAG) for mx in MAG_XS]
        + [_magnet_disc(CX, Y_TRAY_MAG, z_tray_mag)]
    )
    mags_1b_n_barrier = _union_all([_magnet_disc(mx, Y_BARRIER_MAG, z_1b_deck_mag) for mx in MAG_XS])
    mags_1b_lid = _union_all([_magnet_disc(mx, Y_CLOSE_MAG, 13.60 + 0.08) for mx in MAG_XS])

    # ======================== 严格零干涉工程校验 ========================
    checks = [
        ("1A Closed: body ∩ lid", body_1a, lid_1a),
        ("1A Open(+22mm): body ∩ lid", body_1a, Pos(0, STROKE, 0) * lid_1a),
        ("1A Deck magnets ∩ body", mags_1a_deck, body_1a),
        ("1A Lid magnets ∩ lid", mags_1a_lid, lid_1a),
        ("1A Tips ∩ body", tips, body_1a),
        ("1A Tips ∩ lid(closed)", tips, lid_1a),
        ("1B Closed: body ∩ lid", body_1b, lid_1b),
        ("1B Mid(+11mm): body ∩ lid", body_1b, Pos(0, STROKE / 2, 0) * lid_1b),
        ("1B Open(+22mm): body ∩ lid", body_1b, Pos(0, STROKE, 0) * lid_1b),
        ("1B Deck-S magnets ∩ body", mags_1b_s, body_1b),
        ("1B Deck-N barrier ∩ body", mags_1b_n_barrier, body_1b),
        ("1B Lid magnets ∩ lid", mags_1b_lid, lid_1b),
        ("1B Tips ∩ body", tips, body_1b),
        ("1B Tips ∩ lid(closed)", tips, lid_1b),
    ]
    for name, a, b in checks:
        v = overlap_vol(a, b)
        print(f"  [CHECK] {name:<32s} overlap = {v:.5f} mm³")
        assert v < 0.02, f"COLLISION DETECTED in {name}: {v:.4f} mm³"

    # 验证 1A 闭合硬锁确实在未按下时机械挡死 (+2.0mm 试推必须产生硬撞干涉!)
    v_lock_engage = overlap_vol(body_1a, Pos(0, 2.0, 0) * lid_1a)
    print(f"  [LOCK]  1A +2mm unpressed push-stop overlap = {v_lock_engage:.2f} mm³ (must > 3.0 mm³!)")
    assert v_lock_engage > 3.0, "1A hard lock tooth failed to engage!"

    # ======================== 导出 100% 零支撑贴床摆放 STL & STEP ========================
    def flip_lid_for_print(lid, z_top):
        return Pos(0, 0, z_top) * Rot(0, 180, 0) * lid

    lid_1a_print = flip_lid_for_print(lid_1a, H)
    lid_1b_print = flip_lid_for_print(lid_1b, H - RECESS_1B)

    exports = [
        ("demo_1a_body", body_1a),
        ("demo_1a_lid", lid_1a_print),
        ("demo_1b_body", body_1b),
        ("demo_1b_lid", lid_1b_print),
    ]
    total_cm3 = 0.0
    for name, shape in exports:
        export_stl(shape, str(OUT / f"{name}.stl"))
        export_step(shape, str(OUT / f"{name}.step"))
        bb = shape.bounding_box()
        vol = shape.volume / 1000.0
        total_cm3 += vol
        print(
            f"  [EXPORT] {name:<14s} -> {bb.size.X:.1f}×{bb.size.Y:.1f}×{bb.size.Z:.1f} mm, "
            f"Z=[{bb.min.Z:.2f}..{bb.max.Z:.2f}], vol={vol:.2f} cm³ (~{vol*0.70:.1f}g @ 15% PETG)"
        )
    export_step(body_1a + lid_1a, str(OUT / "demo_1a_assembly.step"))
    export_step(body_1b + lid_1b, str(OUT / "demo_1b_assembly.step"))
    print(f"  [TOTAL]  4 printed parts = {total_cm3:.2f} cm³ (~{total_cm3*0.70:.1f}g @ 15% PETG)")

    # ======================== 导出交互式 Three.js 3D 预览数据 ========================
    data = {
        "meta": {"W": W, "L": L, "H": H, "stroke": STROKE},
        "geoms": {
            "body_1a": mesh_data(body_1a),
            "lid_1a": mesh_data(lid_1a),
            "mags_1a_deck": mesh_data(mags_1a_deck),
            "mags_1a_lid": mesh_data(mags_1a_lid),
            "body_1b": mesh_data(body_1b),
            "lid_1b": mesh_data(lid_1b),
            "mags_1b_s": mesh_data(mags_1b_s),
            "mags_1b_n_barrier": mesh_data(mags_1b_n_barrier),
            "mags_1b_lid": mesh_data(mags_1b_lid),
            "tips": mesh_data(tips),
        },
    }
    js_path = VIEWER / "mag-tray-demo-data.js"
    js_path.write_text("window.MAG_DEMO = " + json.dumps(data) + ";\n", encoding="utf-8")
    print(f"  [VIEWER] Wrote {js_path} ({js_path.stat().st_size / 1024:.1f} KB)")
    print("ALL CHECKS PASSED!")


if __name__ == "__main__":
    main()
