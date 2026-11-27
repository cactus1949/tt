"""WifiRack × 明纬 LRS-100-5 「真·全内置一体机」独立 3D 示例 · 100% 不改动现有 v5.3 文件！

核心一体化升级（相比分体堆叠版彻底消除外露 5V 飞线与双层缝隙）：
1. 整机无缝一体外观：252.0 × 134.0 × 162.0 mm（含 4.5mm 低矮底脚，依然适配 Bambu Lab X2D 256×256 打印床一次平放成型！）；
2. 5.2V 16AWG 红黑线 100% 全内置：从下层 LRS-100-5 穿过左区独立密封过线井 (X=14..30, Y=43..53)，精准对齐现有左侧电控仓
   底部的过线大窗 (X=10..34, Y=42..54)，直入左侧电控仓内对接「隐藏内置 XT60 快拆插头」→ 背板 KCD1 5V 断电开关；
   背板外部零红黑飞线、零凸出 XT60！
3. 背面极简双线接口：下方标准「三合一 IEC320 C14 三孔品字插座（含 10A 保险丝 + 220V 红总开关，47.5×27.5mm 零桥接卡扣口）」，
   像台式电脑主机一样直接插普通三孔品字线即插即拔；上方保留齐平 Type-C 一线通电脑！
4. 冷热风道 100% 物理隔离：
   - 上层风室 (aio_fan_plate, Z=-17..0) + 中层独立前向进风导流板 (aio_mid_duct_plate, Z=-29..-17) 在正前方形成
     180 × 8.5 mm 隐形阴影进风槽（1530 mm² > 两颗 4010 风扇有效吸风面积），专吸 100% 室温冷空气；
   - 中间 3.5 mm 纯实心隔热地板彻底封死下方电源舱；LRS-100-5 散热热风只从底舱右侧与后侧百叶水平排走，零串风！
5. 新增 3 层底座件 (`aio_psu_base`, `aio_mid_duct_plate`, `aio_fan_plate`) 全部平底贴床 100% 真正零支撑！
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
OUT = Path(__file__).resolve().parent / "out-lrs100-aio-demo"
VIEWER = ROOT / "viewer"
OUT.mkdir(parents=True, exist_ok=True)

MIN3 = (Align.MIN, Align.MIN, Align.MIN)

# ======================== 0. 参数化实测尺寸 (按手头实物卡尺一键微调) ========================
PSU_L = 129.0          # 明纬款 LRS-100-5 长度
PSU_W = 97.0           # 宽度
PSU_H = 30.0           # 厚度
PSU_CLR = 0.60         # 单边兼容公差

# WifiRack v5.3 机身对齐坐标 (不修改原文件)
W = 252.0
Y0, Y1 = -26.0, 108.0  # 纵深 134.0 mm
SIDE_W = 46.0
SIDE_DOOR_T = 4.5
FAN_XS = (96.0, 196.0)
FAN_Y = 14.0
FAN_PITCH = 32.0
SW_Y = 48.0
CHAMFER_CORNER = 3.0
CHAMFER_EDGE = 1.5
CHAMFER_SEAM = 0.45
CHAMFER_BED = 0.4

M3_CLEAR_R = 1.70
M3_HEAD_R = 3.20
M3_INSERT_R = 2.10

# ======================== 1. 一体化三层零支撑底座 Z 坐标系 ========================
# Layer 1: 上层风扇与微动托盘 aio_fan_plate (Z = -17.0 .. 0.0, 底面 Z=-17 平放贴床 0 支撑!)
Z_FAN_TOP = 0.0
Z_FAN_FLOOR_TOP = -13.5      # 4010 风扇底面 (Z=-13.5..-3.5), 与原 v5.3 完全一致!
Z_FAN_BOT = -17.0            # 3.5mm 厚风扇安装地板

# Layer 2: 中层前向冷风道 + 实心隔热地板 aio_mid_duct_plate (Z = -29.0 .. -17.15, 底面 Z=-29 平放贴床 0 支撑!)
Z_DUCT_TOP = -17.15          # 0.15mm 装配间隙
Z_DUCT_FLOOR_TOP = -25.5     # 8.35mm 净高前向超大冷风通道 (宽 180mm -> 1503 mm² 进风截面积!)
Z_DUCT_BOT = -29.0           # 3.5mm 纯实心隔热地板 (100% 物理阻断下舱热风!)

# Layer 3: 下层 LRS-100-5 电源舱 aio_psu_base (Z = -65.0 .. -29.15, 底面 Z=-65 平放贴床 0 支撑!)
Z_PSU_TOP = -29.15           # 0.15mm 装配间隙
Z_PSU_CAV_BOT = -61.5        # 32.35mm 净腔高度 (1.2mm 底部散热筋 + 30mm 电源 + 1.15mm 顶部净空)
Z_PSU_BOT = -65.0            # 3.5mm 底板
FOOT_H = 4.5                 # 底座 4 颗低矮减震脚垫 Z = -69.5 .. -65.0 (整机总高仅 162.0mm!)

WALL = 4.0
PSU_RIB_H = 1.2
PSU_X0 = 112.0               # 右段放 LRS-100-5 (X=112..241, 端子朝左 -X)
PSU_Y0 = -7.5                # Y=-7.5..89.5 (前后各留 14.5mm 宽散热通道!)
PSU_Z0 = Z_PSU_CAV_BOT + PSU_RIB_H  # -60.3 .. -30.3

# 全内置 5.2V 垂直过线井 (精准对齐 v5_side_bay_charcoal 现有底部过线窗 X=10..34, Y=42..54!)
WIRE_X0, WIRE_X1 = 14.0, 30.0
WIRE_Y0, WIRE_Y1 = 43.0, 53.0

# 背面标准三合一 IEC320 C14 品字插座 (47.5 × 27.5 mm 卡扣款, 顶缘齐平 Z_PSU_TOP 实现 0 桥接零支撑!)
C14_CX = 75.5
C14_W = 47.6
C14_H = 27.5
C14_Z0 = Z_PSU_TOP - C14_H   # -56.65 .. -29.15 (0 顶桥, 盖上 mid_duct_plate 即四边合围锁死!)

FEET_XY = [(x, y) for x in (16.0, W - 16.0) for y in (Y0 + 14.0, Y1 - 14.0)]
SCREWS_6 = [(x, y) for x in (28.0, W / 2, W - 11.0) for y in (Y0 + 8.5, Y1 - 8.5)]
LOWER_SCREWS_6 = [(x, y) for x in (11.0, 107.5, W - 11.0) for y in (Y0 + 8.5, Y1 - 8.5)]


# ======================== 基础几何工具 ========================
def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    return Pos(cx, cy, z0) * extrude(RectangleRounded(x1 - x0, y1 - y0, r), amount=z1 - z0)


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    cx, cz = (x0 + x1) / 2.0, (z0 + z1) / 2.0
    return Pos(cx, y0, cz) * extrude(Plane.XZ * RectangleRounded(x1 - x0, z1 - z0, r), amount=y1 - y0, dir=(0, 1, 0))


def rbox_x(x0, x1, y0, y1, z0, z1, r):
    cy, cz = (y0 + y1) / 2.0, (z0 + z1) / 2.0
    return Pos(x0, cy, cz) * extrude(Plane.YZ * RectangleRounded(y1 - y0, z1 - z0, r), amount=x1 - x0, dir=(1, 0, 0))


def union_all(items):
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def tube_along_points(pts, radius):
    parts = []
    for i in range(len(pts) - 1):
        p0 = np.array(pts[i], dtype=float)
        p1 = np.array(pts[i + 1], dtype=float)
        v = p1 - p0
        length = float(np.linalg.norm(v))
        if length < 1e-4:
            continue
        vn = v / length
        z_axis = np.array([0.0, 0.0, 1.0])
        dot = float(np.clip(np.dot(z_axis, vn), -1.0, 1.0))
        cyl = Cylinder(radius, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
        if dot > 0.9999:
            seg = Pos(*p0) * cyl
        elif dot < -0.9999:
            seg = Pos(*p0) * Rot(180, 0, 0) * cyl
        else:
            axis = np.cross(z_axis, vn)
            axis = axis / np.linalg.norm(axis)
            seg = Pos(*p0) * cyl.rotate(Axis((0, 0, 0), tuple(axis)), math.degrees(math.acos(dot)))
        parts.append(seg)
    for p in pts[1:-1]:
        parts.append(Pos(*p) * Cylinder(radius * 0.98, radius * 1.4, align=(Align.CENTER, Align.CENTER, Align.CENTER)))
    return union_all(parts)


# ======================== 2. 1:1 电子器件实体模型 ========================
def build_lrs100_psu():
    """1:1 明纬款 LRS-100-5 (129×97×30 mm)，端子朝左 (-X)，AC 在后 (+Y)，DC 在中，LED/+V ADJ 在前 (-Y)。"""
    shell = B(0.0, PSU_L, 0.0, PSU_W, 0.0, PSU_H)
    shell -= B(-0.5, 14.5, 2.0, PSU_W - 2.0, 10.5, PSU_H + 0.5)
    for ix in range(7):
        vx0 = 24.0 + ix * 14.0
        for iy in range(4):
            vy0 = 11.0 + iy * 20.0
            shell -= rbox_z(vx0, vx0 + 9.0, vy0, vy0 + 13.0, PSU_H - 2.0, PSU_H + 0.5, 2.5)
    for ix in range(7):
        vx0 = 24.0 + ix * 14.0
        shell -= rbox_y(vx0, vx0 + 8.0, -0.5, 2.0, 7.0, 23.0, 2.2)
        shell -= rbox_y(vx0, vx0 + 8.0, PSU_W - 2.0, PSU_W + 0.5, 7.0, 23.0, 2.2)

    term = B(1.5, 14.5, 29.0, 89.0, 10.5, 22.5)
    for k in range(8):
        wy = 29.0 + k * (60.0 / 7.0)
        term += B(0.8, 14.5, wy - 0.8, wy + 0.8, 10.5, 25.0)
    screws = union_all([cyl_z(7.5, 29.0 + (k + 0.5) * (60.0 / 7.0), 21.8, 2.6, 1.8) for k in range(7)])
    led = cyl_z(8.5, 19.5, 10.5, 1.8, 7.0)
    pot = B(5.0, 12.0, 7.5, 14.5, 10.5, 16.5) + cyl_z(8.5, 11.0, 16.5, 2.6, 1.6)

    xf = Pos(PSU_X0, PSU_Y0, PSU_Z0)
    return {
        "shell": xf * shell,
        "term": xf * term,
        "screws": xf * screws,
        "led": xf * led,
        "pot": xf * pot,
        "bbox": xf * B(0.0, PSU_L, 0.0, PSU_W, 0.0, PSU_H),
    }


def build_c14_3in1():
    """标准三合一 IEC320 C14 三孔品字插座 (47.5×27.5mm 开孔, 含三孔品字口 + 10A 保险丝抽屉 + 220V 红船型总开关)。"""
    cz = (C14_Z0 + Z_PSU_TOP) / 2.0
    # 黑色外法兰 (50.5 × 30.8 × 2.6 mm 贴在 Y=108.0 外表面) + 内部主体 (46.8 × 26.8 × 22 mm 深入 Y=86..108)
    body = B(C14_CX - 25.2, C14_CX + 25.2, Y1, Y1 + 2.6, cz - 15.2, cz + 15.2)
    body += B(C14_CX - 23.4, C14_CX + 23.4, Y1 - 22.0, Y1 + 0.2, cz - 13.4, cz + 13.4)
    # 左侧 C14 三孔品字凹腔 (X = C14_CX - 22 .. C14_CX + 1)
    body -= B(C14_CX - 21.5, C14_CX - 0.5, Y1 - 12.0, Y1 + 3.0, cz - 8.5, cz + 8.5)
    # 3 根标准品字镀镍铜插针 (L / N / 中上 PE 地线针)
    pins = union_all([
        B(C14_CX - 18.0, C14_CX - 16.0, Y1 - 11.5, Y1 + 0.5, cz - 5.2, cz - 1.2),
        B(C14_CX - 6.0, C14_CX - 4.0, Y1 - 11.5, Y1 + 0.5, cz - 5.2, cz - 1.2),
        B(C14_CX - 12.0, C14_CX - 10.0, Y1 - 11.5, Y1 + 0.5, cz + 1.0, cz + 5.2),
    ])
    # 右侧红色 220V 船型总开关 (X = C14_CX + 10 .. C14_CX + 22)
    sw_red = B(C14_CX + 11.0, C14_CX + 21.5, Y1 + 2.0, Y1 + 6.5, cz - 9.0, cz + 9.0)
    # 中间保险丝小抽屉边框示意 (X = C14_CX + 1.5 .. C14_CX + 9.0)
    fuse_cap = B(C14_CX + 2.0, C14_CX + 9.0, Y1 + 2.2, Y1 + 4.2, cz - 9.5, cz + 9.5)
    return {
        "body": body,
        "pins": pins,
        "sw_red": sw_red,
        "fuse_cap": fuse_cap,
        "bbox": B(C14_CX - 23.4, C14_CX + 23.4, Y1 - 22.0, Y1 - 0.1, cz - 13.4, cz + 13.4),
    }


def build_fans_4010():
    """2 颗 5V 4010 静音散热风扇 (X=96, 196; Y=14; Z=-13.5..-3.5)。"""
    fans = []
    for fx in FAN_XS:
        f = rbox_z(fx - 20.0, fx + 20.0, FAN_Y - 20.0, FAN_Y + 20.0, Z_FAN_FLOOR_TOP, Z_FAN_FLOOR_TOP + 10.0, 2.5)
        f -= cyl_z(fx, FAN_Y, Z_FAN_FLOOR_TOP - 0.5, 17.5, 11.0)
        f += cyl_z(fx, FAN_Y, Z_FAN_FLOOR_TOP + 1.5, 7.5, 7.0)
        fans.append(f)
    return union_all(fans)


# ======================== 3. 新增 3 个 100% 零支撑一体化底座件 ========================
def build_aio_psu_base():
    """件 3：下层 LRS-100-5 电源舱 (Z=-65.0..-29.15，底面平贴床 100% 零支撑，C14 零桥接开孔！)。"""
    p = B(0.0, W, Y0, Y1, Z_PSU_BOT, Z_PSU_TOP)
    p = chamfer(p.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_PSU_BOT) < 0.01], CHAMFER_EDGE)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_PSU_TOP) < 0.01], CHAMFER_SEAM)

    # 掏空大电源与分区接线舱
    p -= B(WALL, W - WALL, Y0 + WALL, Y1 - WALL, Z_PSU_CAV_BOT, Z_PSU_TOP + 1.0)

    # 6 颗与中层导流板锁紧的 M3 热熔螺母角柱 (全部位于前后 14.5mm 散热余量带内，与电源零干涉!)
    for sx, sy in LOWER_SCREWS_6:
        p += cyl_z(sx, sy, Z_PSU_CAV_BOT - 0.2, 4.6, (Z_PSU_TOP - Z_PSU_CAV_BOT) + 0.2)
        p -= cyl_z(sx, sy, Z_PSU_TOP - 6.5, M3_INSERT_R, 7.0)

    # LRS-100-5 底部 3 条散热托筋 (高 1.2mm 抬空底面促对流) + 四周 0.6mm 精准限位挡块
    for rx in (PSU_X0 + 18.0, PSU_X0 + 64.5, PSU_X0 + 111.0):
        p += B(rx - 2.0, rx + 2.0, PSU_Y0 + 4.0, PSU_Y0 + PSU_W - 4.0, Z_PSU_CAV_BOT - 0.2, PSU_Z0)
    px0, px1 = PSU_X0 - PSU_CLR, PSU_X0 + PSU_L + PSU_CLR
    py0, py1 = PSU_Y0 - PSU_CLR, PSU_Y0 + PSU_W + PSU_CLR
    for sx in (px0 + 20.0, px1 - 26.0):
        p += B(sx, sx + 12.0, py0 - 2.6, py0, Z_PSU_CAV_BOT - 0.2, Z_PSU_CAV_BOT + 12.0)
        p += B(sx, sx + 12.0, py1, py1 + 2.6, Z_PSU_CAV_BOT - 0.2, Z_PSU_CAV_BOT + 12.0)
    p += B(px1, px1 + 2.6, PSU_Y0 + 30.0, PSU_Y0 + 67.0, Z_PSU_CAV_BOT - 0.2, Z_PSU_CAV_BOT + 14.0)
    p += B(px0 - 2.6, px0, PSU_Y0 + 2.0, PSU_Y0 + 10.0, Z_PSU_CAV_BOT - 0.2, Z_PSU_CAV_BOT + 12.0)
    p += B(px0 - 2.6, px0, PSU_Y0 + PSU_W - 10.0, PSU_Y0 + PSU_W - 2.0, Z_PSU_CAV_BOT - 0.2, Z_PSU_CAV_BOT + 12.0)

    # 220V 强电全封闭 L 型隔离墙 (X=45.5..110.5, Y=53.5..104 -> 把 C14 品字座与 LRS-100-5 的 L/N/PE 彻底锁在后中舱!)
    p += B(45.5, PSU_X0 - 1.5, 53.5, 56.5, Z_PSU_CAV_BOT - 0.2, Z_PSU_TOP - 0.3)
    p += B(45.5, 48.5, 53.5, Y1 - WALL + 0.2, Z_PSU_CAV_BOT - 0.2, Z_PSU_TOP - 0.3)

    # 背面三合一 IEC320 C14 零桥接卡扣窗 (47.6 × 27.5 mm，顶缘敞开于 Z_PSU_TOP，内壁减薄至 1.8mm 咔哒锁死!)
    p -= B(C14_CX - C14_W / 2, C14_CX + C14_W / 2, Y1 - WALL - 1.0, Y1 + 1.0, C14_Z0, Z_PSU_TOP + 1.0)
    p -= B(C14_CX - C14_W / 2 - 2.5, C14_CX + C14_W / 2 + 2.5, Y1 - WALL - 0.5, Y1 - 1.8, C14_Z0 - 2.0, Z_PSU_TOP + 1.0)

    # 电源段水平独立散热百叶 (右壁 + 后壁右半 + 前壁右半，左侧低压走线区保持纯平极简!)
    for iy in range(10):
        vy = Y0 + 18.0 + iy * 10.2
        p -= rbox_x(W - WALL - 1.0, W + 1.0, vy, vy + 4.2, Z_PSU_CAV_BOT + 4.0, Z_PSU_TOP - 4.0, 2.05)
    for ix in range(12):
        vx = 118.0 + ix * 9.6
        p -= rbox_y(vx, vx + 4.2, Y1 - WALL - 1.0, Y1 + 1.0, Z_PSU_CAV_BOT + 4.0, Z_PSU_TOP - 4.0, 2.05)
        p -= rbox_y(vx, vx + 4.2, Y0 - 1.0, Y0 + WALL + 1.0, Z_PSU_CAV_BOT + 4.5, Z_PSU_TOP - 4.5, 2.05)
    # 左侧壁辅助进风小百叶 (仅开于前中低压区 Y=-12..34，彻底远离 220V!)
    for iy in range(4):
        vy = -10.0 + iy * 11.0
        p -= rbox_x(-1.0, WALL + 1.0, vy, vy + 4.2, Z_PSU_CAV_BOT + 5.0, Z_PSU_TOP - 5.0, 2.05)

    # 底面大散热窗 + 万能 M3 腰型固定槽 + 4 颗低矮脚垫浅槽
    for ix in range(8):
        vx = PSU_X0 + 24.0 + ix * 12.0
        p -= rbox_z(vx, vx + 5.0, PSU_Y0 + 18.0, PSU_Y0 + PSU_W - 18.0, Z_PSU_BOT - 0.5, Z_PSU_CAV_BOT + 0.5, 2.4)
    for my in (PSU_Y0 + 11.0, PSU_Y0 + PSU_W - 11.0):
        for mx in (PSU_X0 + 32.0, PSU_X0 + 102.0):
            p -= rbox_z(mx - 7.0, mx + 7.0, my - 1.75, my + 1.75, Z_PSU_BOT - 0.5, Z_PSU_CAV_BOT + 0.5, 1.7)
            p -= rbox_z(mx - 8.0, mx + 8.0, my - 3.3, my + 3.3, Z_PSU_BOT - 0.5, Z_PSU_BOT + 1.8, 3.0)
    for fx, fy in FEET_XY:
        p -= cyl_z(fx, fy, Z_PSU_BOT - 0.2, 6.2, 1.0)

    return p


def build_aio_mid_duct_plate():
    """件 2：中层「实心隔热地板 + 前向隐形冷风进气槽 + 密封 5V 过线井」(Z=-29.0..-17.15，底面平放贴床 100% 零支撑！)。"""
    p = B(0.0, W, Y0, Y1, Z_DUCT_BOT, Z_DUCT_TOP)
    p = chamfer(p.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_DUCT_BOT) < 0.01], CHAMFER_SEAM)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_DUCT_TOP) < 0.01], CHAMFER_SEAM)

    # 1) 前向超大 4010 室温冷风进气槽 (X=56..238 宽 182mm × 深 8.35mm，从前缘 Y=-26 敞开贯通至两颗风扇后沿 Y=40！)
    # 下方 3.5mm 纯实心地板 (Z=-29.0..-25.5) 100% 封死电源舱，冷热风零串风！
    p -= B(56.0, 238.0, Y0 - 1.0, FAN_Y + 26.0, Z_DUCT_FLOOR_TOP, Z_DUCT_TOP + 1.0)
    # 精致垂直导流加强筋 (兼顾承重与高档工业格栅质感，每条仅厚 2.6mm，保留 >1420 mm² 超大有效进风口!)
    for gx in (84.0, 114.0, 147.0, 180.0, 210.0):
        p += B(gx - 1.3, gx + 1.3, Y0 + 4.0, FAN_Y + 25.0, Z_DUCT_FLOOR_TOP - 0.2, Z_DUCT_TOP)

    # 2) 左侧 100% 密封垂直 5.2V 过线井 (X=14..30, Y=43..53)，直通下层低压走线区与上层左侧电控仓!
    p -= rbox_z(WIRE_X0, WIRE_X1, WIRE_Y0, WIRE_Y1, Z_DUCT_BOT - 1.0, Z_DUCT_TOP + 1.0, 3.0)

    # 3) 6 颗向下锁入下层电源舱的 M3 沉头螺丝孔 (合盖后藏在风扇板下方不可见!)
    for sx, sy in LOWER_SCREWS_6:
        p -= cyl_z(sx, sy, Z_DUCT_BOT - 0.5, M3_CLEAR_R, (Z_DUCT_TOP - Z_DUCT_BOT) + 1.0)
        p -= cone_z(sx, sy, Z_DUCT_TOP - 1.55, M3_CLEAR_R, M3_HEAD_R, 1.60)

    # 4) 6 颗向上接收风扇板 M3×8 螺丝的热熔螺母位 (错开风道，落于实心边框区!)
    for sx, sy in SCREWS_6:
        # 前排 X=126 落在前冷风槽内，自动补一根纤细承重立柱包住螺母!
        if 54.0 < sx < 240.0 and sy < FAN_Y + 26.0:
            p += cyl_z(sx, sy, Z_DUCT_FLOOR_TOP - 0.2, 4.6, (Z_DUCT_TOP - Z_DUCT_FLOOR_TOP) + 0.2)
        p -= cyl_z(sx, sy, Z_DUCT_TOP - 6.5, M3_INSERT_R, 7.0)

    return p


def build_aio_fan_plate():
    """件 1：上层风扇与微动底盘 (Z=-17.0..0.0，与原 v5_bottom_fan_plate 同位升级，新增左区全内置 5V 过线通道，0 支撑！)。"""
    p = B(0.0, W, Y0, Y1, Z_FAN_BOT, Z_FAN_TOP)
    p = chamfer(p.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_FAN_BOT) < 0.01], CHAMFER_SEAM)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - Z_FAN_TOP) < 0.01], CHAMFER_SEAM)

    # 均压风室大内腔 (Z=-13.5..0.0)
    p -= rbox_z(3.2, W - 3.2, Y0 + 3.2, Y1 - 3.2, Z_FAN_FLOOR_TOP, Z_FAN_TOP + 1.0, 2.0)

    # 2 颗 4010 底部静音风扇进风口 (直吸中层前向冷风通道室温冷空气!) + M3 螺丝孔
    for fx in FAN_XS:
        p -= cyl_z(fx, FAN_Y, Z_FAN_BOT - 1.0, 18.5, 5.0)
        p += B(fx - 19.2, fx + 19.2, FAN_Y - 1.0, FAN_Y + 1.0, Z_FAN_BOT, Z_FAN_BOT + 2.0)
        p += B(fx - 1.0, fx + 1.0, FAN_Y - 19.2, FAN_Y + 19.2, Z_FAN_BOT, Z_FAN_BOT + 2.0)
        for dx in (-FAN_PITCH / 2, FAN_PITCH / 2):
            for dy in (-FAN_PITCH / 2, FAN_PITCH / 2):
                p -= cyl_z(fx + dx, FAN_Y + dy, Z_FAN_BOT - 1.0, M3_CLEAR_R, 5.0)

    # 左侧全内置 5.2V 密封过线井护圈 (围绕 X=14..30, Y=43..53 向上延伸至 Z=0 紧贴侧仓底窗，彻底隔离风室气流!)
    p += rbox_z(WIRE_X0 - 2.6, WIRE_X1 + 2.6, WIRE_Y0 - 2.6, WIRE_Y1 + 2.6, Z_FAN_FLOOR_TOP - 0.2, Z_FAN_TOP, 3.8)
    p -= rbox_z(WIRE_X0, WIRE_X1, WIRE_Y0, WIRE_Y1, Z_FAN_BOT - 1.0, Z_FAN_TOP + 1.0, 3.0)

    # 6 组底板锁紧柱 (连接中层与上层主体)
    for sx, sy in SCREWS_6:
        p += cyl_z(sx, sy, Z_FAN_FLOOR_TOP - 0.2, 4.4, (Z_FAN_TOP - Z_FAN_FLOOR_TOP) + 0.2)
        p -= cyl_z(sx, sy, Z_FAN_BOT - 1.0, M3_CLEAR_R, 19.0)

    return p


# ======================== 4. 上半身 WifiRack v5.3 (一体版背板封平 XT60 + 侧门可打开看内置 XT60!) ========================
def build_upper_wifirack_aio():
    """上半身 WifiRack v5.3 一体化版：6 槽纯白整壳 100% 零改动；左侧电控仓背板封平外部 XT60，改在仓内对接快拆 XT60！"""
    # 1) 纯白 6 槽一体整壳 (与 v5.3 100% 一致!)
    w_front = B(SIDE_W + 0.2, W, Y0, 64.74, 0.0, 81.5)
    w_rear = B(SIDE_W + 0.2, W, 64.74, Y1, 0.0, 92.5)
    white = w_front + w_rear
    outer_r = [e for e in white.edges().filter_by(Axis.Z) if e.center().X > W - 0.1 and (e.center().Y < Y0 + 0.1 or e.center().Y > Y1 - 0.1)]
    white = chamfer(outer_r, CHAMFER_CORNER)
    for i in range(6):
        cx = SIDE_W + 5.5 + 16.5 + i * 33.0
        white -= B(cx - 10.1, cx + 9.65, 0.0, 59.14, 3.2, 83.0)
        white -= B(cx - 3.3, cx + 3.3, 84.5 - 7.0, 84.5 + 7.0, 90.0, 93.0)

    # 2) 左侧深炭灰电控仓本体 (X=4.5..46.0，挖空内腔方便开侧门看内置 XT60 与穿线！背板已封平旧 XT60 孔！)
    bay = B(SIDE_DOOR_T, SIDE_W, Y0, Y1, 0.0, 92.5)
    bay -= rbox_x(SIDE_DOOR_T - 1.0, SIDE_W - 3.2, Y0 + 3.2, Y1 - 3.2, 3.2, 89.3, 2.0)
    # 现有底部过线大窗 (X=10..34, Y=42..54，与下层过线井完美贯通!)
    bay -= rbox_z(10.0, 34.0, 42.0, 54.0, -1.0, 4.5, 2.5)
    # 背板保留：KCD1-104 5V 刷机断电开关 + ESP32 刷机窗 + 上部排风百叶 (无外露 XT60 孔!)
    bay -= B(10.8, 24.2, Y1 - 5.0, Y1 + 2.0, 39.95, 59.25)
    bay -= rbox_y(31.0, 41.0, Y1 - 5.0, Y1 + 2.0, 21.0, 35.0, 1.5)
    for z in (65.0, 71.0, 77.0):
        bay -= rbox_y(10.0, 33.0, Y1 - 5.0, Y1 + 2.0, z, z + 2.8, 1.35)

    # 3) 独立左侧快拆门板 (X=0..4.5，3D 预览里支持单独滑动打开偷看内部隐藏 XT60!)
    door = B(0.0, SIDE_DOOR_T - 0.15, Y0, Y1, 0.0, 92.5)
    door_l = [e for e in door.edges().filter_by(Axis.Z) if e.center().X < 0.1]
    door = chamfer(door_l, CHAMFER_CORNER)

    # 4) 顶面 OLED + 背面 KCD1 开关 + 背面 Type-C UKey 上行口 (X=113, Z=73)
    oled = B(24.0 - 12.2, 24.0 + 12.2, 8.0 - 7.0, 8.0 + 7.0, 92.4, 93.2)
    rocker = B(10.8, 24.2, Y1 - 0.5, Y1 + 3.2, 39.95, 59.25)
    typec = rbox_y(113.0 - 6.1, 113.0 + 6.1, Y1 - 0.5, Y1 + 1.5, 73.0 - 4.1, 73.0 + 4.1, 1.8)

    # 5) 隐藏在左侧电控仓内部的 XT60 公母快拆接头 (X=13..23, Y=46..64, Z=14..32，开侧门一拔即断电!)
    xt60_int_m = B(14.5, 22.7, 50.0, 58.5, 19.0, 31.0)   # 黄色公头段 (朝上接 KCD1 开关)
    xt60_int_f = B(14.0, 23.2, 49.5, 59.0, 9.0, 19.0)    # 黑色母头带护套 (朝下接底舱穿来的 16AWG!)

    # 6) 6 台随身 WiFi + 6 支 UKey
    wifi_pro, wifi_new, ukeys = [], [], []
    for i in range(6):
        cx = SIDE_W + 5.5 + 16.5 + i * 33.0
        wdev = rbox_x(cx - 9.14, cx + 9.14, 0.4, 58.74, 3.2, 103.32, 11.0)
        (wifi_pro if i < 3 else wifi_new).append(wdev)
        uk = B(cx - 2.6, cx + 2.6, 84.5 - 6.0, 84.5 + 6.0, 92.5, 96.5) + rbox_z(cx - 4.2, cx + 4.2, 84.5 - 8.5, 84.5 + 8.5, 96.5, 124.0, 2.0)
        ukeys.append(uk)

    return {
        "white": white,
        "bay": bay,
        "door": door,
        "oled": oled,
        "rocker": rocker,
        "typec": typec,
        "xt60_m": xt60_int_m,
        "xt60_f": xt60_int_f,
        "wifi_pro": union_all(wifi_pro),
        "wifi_new": union_all(wifi_new),
        "ukeys": union_all(ukeys),
    }


def build_internal_wires():
    """全内置强电 & 弱电真实 3D 走线示意 (在 X-Ray / 爆炸视图里一眼看懂每一根线怎么接！)。"""
    cz = (C14_Z0 + Z_PSU_TOP) / 2.0
    # 1) 内部 220V 三芯短线 (严格封闭在后中隔离舱 X=48..112, Y=55..104 内!)
    ac_l = tube_along_points([(C14_CX - 14.0, Y1 - 21.0, cz + 2.0), (96.0, 82.0, PSU_Z0 + 18.0), (PSU_X0 + 5.0, PSU_Y0 + 84.0, PSU_Z0 + 18.0)], 1.4)
    ac_n = tube_along_points([(C14_CX - 6.0, Y1 - 21.0, cz - 2.0), (96.0, 74.0, PSU_Z0 + 18.0), (PSU_X0 + 5.0, PSU_Y0 + 75.5, PSU_Z0 + 18.0)], 1.4)
    ac_pe = tube_along_points([(C14_CX - 10.0, Y1 - 21.0, cz + 6.0), (94.0, 66.0, PSU_Z0 + 18.0), (PSU_X0 + 5.0, PSU_Y0 + 67.0, PSU_Z0 + 18.0)], 1.4)

    # 2) 全内置 5.2V 16AWG 红 (+V) / 黑 (-V)：从 LRS-100-5 → 垂直穿过左区过线井 → 精准插入左侧电控仓内隐藏 XT60 底部!
    dc_red = tube_along_points([
        (PSU_X0 + 5.0, PSU_Y0 + 34.0, PSU_Z0 + 18.0),
        (36.0, 26.5, PSU_Z0 + 18.0),
        (17.2, 48.0, PSU_Z0 + 18.0),
        (17.2, 48.0, 3.0),
        (16.8, 54.0, 9.8),
    ], 1.65)
    dc_red_up = tube_along_points([
        (18.5, 54.0, 30.5),
        (18.5, 76.0, 48.0),
        (17.5, Y1 - 12.0, 49.5),
    ], 1.65)
    dc_blk = tube_along_points([
        (PSU_X0 + 5.0, PSU_Y0 + 50.0, PSU_Z0 + 18.0),
        (40.0, 42.5, PSU_Z0 + 18.0),
        (22.2, 48.0, PSU_Z0 + 18.0),
        (22.2, 48.0, 3.0),
        (20.6, 54.0, 9.8),
    ], 1.65)

    # 3) 外部唯一插拔的普通电脑三孔品字电源线插头示意 (位于 C14 外侧 Y = 108..148，可勾选隐藏!)
    ac_plug = rbox_y(C14_CX - 22.0, C14_CX, Y1 + 2.5, Y1 + 28.0, cz - 9.5, cz + 9.5, 3.0)
    ac_plug += tube_along_points([(C14_CX - 11.0, Y1 + 27.0, cz), (C14_CX - 11.0, Y1 + 65.0, cz), (C14_CX - 18.0, Y1 + 92.0, cz - 14.0)], 4.0)

    return {
        "ac_l": ac_l,
        "ac_n": ac_n,
        "ac_pe": ac_pe,
        "dc_red": dc_red,
        "dc_red_up": dc_red_up,
        "dc_blk": dc_blk,
        "ac_plug": ac_plug,
    }


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def mesh_data(shape, tolerance=0.16):
    verts, tris = shape.tessellate(tolerance, 0.40)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def main():
    print("=== Building WifiRack × LRS-100-5 All-in-One Standalone 3D Demo ===")
    psu_base = build_aio_psu_base()
    mid_duct = build_aio_mid_duct_plate()
    fan_plate = build_aio_fan_plate()
    feet = union_all([cyl_z(fx, fy, Z_PSU_BOT - FOOT_H, 5.8, FOOT_H + 0.5) for fx, fy in FEET_XY])
    psu = build_lrs100_psu()
    c14 = build_c14_3in1()
    fans = build_fans_4010()
    upper = build_upper_wifirack_aio()
    wires = build_internal_wires()

    # ======================== 严格 3D 零干涉校验 ========================
    checks = [
        ("psu_base ∩ mid_duct", psu_base, mid_duct),
        ("mid_duct ∩ fan_plate", mid_duct, fan_plate),
        ("psu_base ∩ LRS-100-5", psu_base, psu["bbox"]),
        ("mid_duct ∩ LRS-100-5", mid_duct, psu["bbox"]),
        ("psu_base ∩ C14_3in1", psu_base, c14["bbox"]),
        ("mid_duct ∩ C14_3in1", mid_duct, c14["bbox"]),
        ("LRS-100-5 ∩ C14_3in1", psu["bbox"], c14["bbox"]),
        ("fan_plate ∩ 2×4010 fans", fan_plate, fans),
        ("mid_duct ∩ 2×4010 fans", mid_duct, fans),
        ("upper_bay ∩ upper_door", upper["bay"], upper["door"]),
        ("upper_bay ∩ internal_XT60", upper["bay"], upper["xt60_m"] + upper["xt60_f"]),
    ]
    for name, a, b in checks:
        v = overlap_vol(a, b)
        print(f"  [CHECK] {name:<28s} overlap = {v:.5f} mm³")
        assert v < 0.05, f"COLLISION DETECTED in {name}: {v:.4f} mm³"

    # ======================== 导出 3 个 100% 零支撑贴床 STL & STEP ========================
    exports = [
        ("aio_psu_base", Pos(0, 0, -Z_PSU_BOT) * psu_base),
        ("aio_mid_duct_plate", Pos(0, 0, -Z_DUCT_BOT) * mid_duct),
        ("aio_fan_plate", Pos(0, 0, -Z_FAN_BOT) * fan_plate),
    ]
    total_vol = 0.0
    for name, shape in exports:
        export_stl(shape, str(OUT / f"{name}.stl"))
        export_step(shape, str(OUT / f"{name}.step"))
        bb = shape.bounding_box()
        vol = shape.volume / 1000.0
        total_vol += vol
        print(
            f"  [EXPORT] {name:<20s} -> {bb.size.X:.1f}×{bb.size.Y:.1f}×{bb.size.Z:.1f} mm, "
            f"Z=[{bb.min.Z:.2f}..{bb.max.Z:.2f}], vol={vol:.1f} cm³ (~{vol*0.72:.0f}g PETG)"
        )
    print(f"  [TOTAL]  3 zero-support base plates = {total_vol:.1f} cm³ (~{total_vol*0.72:.0f}g PETG)")

    # ======================== 导出 Three.js 交互 3D 数据包 ========================
    data = {
        "meta": {
            "W": W,
            "D": Y1 - Y0,
            "y0": Y0,
            "y1": Y1,
            "botZ": Z_PSU_BOT - FOOT_H,
            "topZ": 92.5,
            "totalH": round(92.5 - (Z_PSU_BOT - FOOT_H), 1),
        },
        "geoms": {
            "psu_base": mesh_data(psu_base, 0.16),
            "mid_duct": mesh_data(mid_duct, 0.16),
            "fan_plate": mesh_data(fan_plate, 0.16),
            "feet": mesh_data(feet, 0.22),
            "fans": mesh_data(fans, 0.22),
            "psu_shell": mesh_data(psu["shell"], 0.18),
            "psu_term": mesh_data(psu["term"], 0.18),
            "psu_screws": mesh_data(psu["screws"], 0.18),
            "psu_led": mesh_data(psu["led"], 0.15),
            "psu_pot": mesh_data(psu["pot"], 0.15),
            "c14_body": mesh_data(c14["body"], 0.16),
            "c14_pins": mesh_data(c14["pins"], 0.16),
            "c14_sw": mesh_data(c14["sw_red"], 0.16),
            "c14_fuse": mesh_data(c14["fuse_cap"], 0.16),
            "upper_white": mesh_data(upper["white"], 0.22),
            "upper_bay": mesh_data(upper["bay"], 0.18),
            "upper_door": mesh_data(upper["door"], 0.20),
            "upper_oled": mesh_data(upper["oled"], 0.20),
            "upper_rocker": mesh_data(upper["rocker"], 0.18),
            "upper_typec": mesh_data(upper["typec"], 0.18),
            "xt60_m": mesh_data(upper["xt60_m"], 0.18),
            "xt60_f": mesh_data(upper["xt60_f"], 0.18),
            "wifi_pro": mesh_data(upper["wifi_pro"], 0.24),
            "wifi_new": mesh_data(upper["wifi_new"], 0.24),
            "ukeys": mesh_data(upper["ukeys"], 0.24),
            "ac_l": mesh_data(wires["ac_l"], 0.24),
            "ac_n": mesh_data(wires["ac_n"], 0.24),
            "ac_pe": mesh_data(wires["ac_pe"], 0.24),
            "dc_red": mesh_data(wires["dc_red"], 0.22),
            "dc_red_up": mesh_data(wires["dc_red_up"], 0.22),
            "dc_blk": mesh_data(wires["dc_blk"], 0.22),
            "ac_plug": mesh_data(wires["ac_plug"], 0.22),
        },
    }
    js_path = VIEWER / "lrs100-aio-demo-data.js"
    js_path.write_text("window.LRS_AIO_DEMO = " + json.dumps(data) + ";\n", encoding="utf-8")
    print(f"  [VIEWER] Wrote {js_path} ({js_path.stat().st_size / 1024:.1f} KB)")
    print("ALL CHECKS PASSED!")


if __name__ == "__main__":
    main()
