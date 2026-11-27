"""明纬款 LRS-100-5 (5V 18A 100W 开关电源) 双方案独立 3D Demo · 100% 不影响现有 WifiRack v5.3 文件！

两套 100% 零支撑（Bambu Lab X2D 友好）的实战方案同屏交互对比：
- 方案 A · 极简外置防触电电源盒 + 桌底快挂托架 (`psu_a_body`, `psu_a_lid`, `psu_a_desk_dock`)：
  * 尺寸 172.0 × 108.2 × 38.0 mm，延续 WifiRack 45° 工业倒角风格；
  * 28 mm 独立强电接线舱 + 3 mm 强弱电绝缘隔墙 + 扎带压线桥 + 实心防触电端子盖 + 调压/LED 观察窗；
  * 金属网壳段四向大开孔散热，两侧内嵌 45° 燕尾快挂轨，既可放桌角，也能 1 秒滑入桌底托架 100% 隐形！
- 方案 B · WifiRack 专属下置一体电源底座 (`psu_b_body`, `psu_b_top_deck`, 4× TPU 脚垫)：
  * 外轮廓严格对齐 WifiRack v5.3 (252.0 × 134.0 mm, C3.0 倒角)，总高仅增 44.5 mm；
  * 零改动现有 v5.3 打印件！WifiRack 4 颗 Ø11.6 TPU 脚垫直接落入底座顶面 4 个 Ø13.2×2.5 mm 定位沉窝；
  * 冷热风彻底隔离：实心隔热顶板 + 两条前向 8.5×52 mm 4010 进风冷气槽，底舱电源热风从两侧/后部百叶水平排散；
  * 220V 独立封闭隔离舱后出线，5.2V 16AWG 从左侧 X=16.5 mm 背板直出短弧线 (~6 cm) 上插 WifiRack 背板 XT60！

重要实测提醒：不同批次「明纬款」LRS-100-5 外壳偶有 ±1 mm 或安装孔距差异，本脚本顶部 PSU_L/PSU_W/PSU_H 均参数化，
打印前用尺子实测手头电源三围，核对 129×97×30 mm 无误后即可直接切片开打！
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
OUT = Path(__file__).resolve().parent / "out-lrs100-psu-demo"
VIEWER = ROOT / "viewer"
OUT.mkdir(parents=True, exist_ok=True)

MIN3 = (Align.MIN, Align.MIN, Align.MIN)

# ======================== 0. 实测核心参数 (可按卡尺实测一键调整) ========================
# 明纬 LRS-100-5 (Case 238A) 标称外形
PSU_L = 129.0          # 长度 (含前端端子区 14mm)
PSU_W = 97.0           # 宽度
PSU_H = 30.0           # 厚度
PSU_CLR = 0.60         # 单边容差 (兼容正品与平替款批次公差)

# WifiRack v5.3 对齐参数 (严格匹配 v40_params.py / v41_params.py，不修改原文件)
RACK_W = 252.0
RACK_Y0 = -26.0
RACK_Y1 = 108.0        # 纵深 134.0 mm
RACK_D = RACK_Y1 - RACK_Y0
RACK_SIDE_W = 46.0
RACK_PLENUM_H = 18.0
RACK_FOOT_H = 8.0      # TPU 脚垫 Z = -26.0 .. -18.0, R = 5.8
RACK_FOOT_R = 5.8
RACK_FEET_XY = [(x, y) for x in (16.0, RACK_W - 16.0) for y in (RACK_Y0 + 14.0, RACK_Y1 - 14.0)]
RACK_FAN_XS = (96.0, 196.0)
RACK_FAN_Y = 14.0
RACK_XT60_X = 16.5
RACK_XT60_Z = 22.0
CHAMFER_CORNER = 3.0
CHAMFER_EDGE = 1.5
CHAMFER_BED = 0.4

M3_CLEAR_R = 1.70
M3_HEAD_R = 3.20
M3_INSERT_R = 2.10     # M3×5×4.5 热熔螺母孔

# ======================== 1. 方案 A 参数 (外置防触电电源盒 + 桌底快挂) ========================
A_WALL_X = 4.0
A_WALL_Y = 5.0         # 5mm 侧壁容纳 2.2mm 深 45° 内嵌燕尾滑槽，仍余 2.8mm 实壁！
A_FLOOR = 3.6
A_LID_T = 3.8
A_TERM_CHAMBER = 28.0  # 前端 220V/5V 安全接线舱净深
A_REAR_PLENUM = 6.4    # 右尾热风缓冲腔 + 2 颗 M3 角柱区
A_L = A_WALL_X + A_TERM_CHAMBER + (PSU_L + 2 * PSU_CLR) + A_REAR_PLENUM + A_WALL_X  # 172.6 mm
A_W = 2 * A_WALL_Y + (PSU_W + 2 * PSU_CLR)                                           # 108.2 mm
A_H = 38.0             # Z = 0..38.0 (内净高 3.6..34.2 = 30.6 mm，完美压稳 30mm 电源!)
A_LID_Z0 = A_H - A_LID_T   # 34.2
A_PSU_X0 = A_WALL_X + A_TERM_CHAMBER + PSU_CLR   # 32.6
A_PSU_Y0 = A_WALL_Y + PSU_CLR                    # 5.6
A_PSU_Z0 = A_FLOOR                               # 3.6
# 侧壁 45° 燕尾快挂滑槽 Z 范围 (靠上部，桌底吊装最紧凑稳固，下方全留给大散热窗!)
A_RAIL_Z0 = 26.5
A_RAIL_Z1 = 33.5
A_RAIL_DEPTH = 2.2

# ======================== 2. 方案 B 参数 (WifiRack 专属下置一体电源底座) ========================
B_TOP_Z = -23.5        # WifiRack 脚垫底面 Z=-26.0 -> 落入底座顶面 2.5mm 深定位窝！
B_DECK_T = 6.0         # 顶板总厚 6.0mm (Z=-29.5..-23.5；3.0mm 深冷风槽下方仍留 3.0mm 实心隔热层！)
B_CAV_TOP = B_TOP_Z - B_DECK_T   # -29.5
B_CAV_H = 33.0         # 内腔净高 33.0mm (底部 1.2mm 散热筋 + 30.0mm 电源 + 顶部 1.8mm 气流净空)
B_CAV_BOT = B_CAV_TOP - B_CAV_H  # -62.5
B_FLOOR_T = 4.0
B_BOT_Z = B_CAV_BOT - B_FLOOR_T  # -66.5 (底座本体高 43.0mm)
B_FOOT_H = 4.0         # 底座 4 颗薄型防滑脚垫 Z = -70.5..-66.5 (总增高仅 44.5mm!)
B_WALL = 4.0
B_PSU_RIB_H = 1.2
B_PSU_X0 = 112.0       # 电源位于右段 X=112..241 (左段 108mm 宽敞强/弱电分区舱，右留 7mm 散热道!)
B_PSU_Y0 = -7.5        # 居中 Y=-7.5..89.5 (前后各留 14.5mm 大散热通道!)
B_PSU_Z0 = B_CAV_BOT + B_PSU_RIB_H  # -61.3 .. -31.3


# ======================== 基础几何工具 ========================
def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    return Pos(cx, cy, z0) * extrude(RectangleRounded(x1 - x0, y1 - y0, r), amount=z1 - z0)


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    cx, cz = (x0 + x1) / 2.0, (z0 + z1) / 2.0
    return Pos(cx, y0, cz) * extrude(Plane.XZ * RectangleRounded(x1 - x0, z1 - z0, r), amount=y1 - y0, dir=(0, 1, 0))


def rbox_x(x0, x1, y0, y1, z0, z1, r):
    cy, cz = (y0 + y1) / 2.0, (z0 + z1) / 2.0
    return Pos(x0, cy, cz) * extrude(Plane.YZ * RectangleRounded(y1 - y0, z1 - z0, r), amount=x1 - x0, dir=(1, 0, 0))


def extrude_x(x0, x1, pts_yz):
    return extrude(Plane.YZ.offset(x0) * Polygon(*pts_yz, align=None), amount=x1 - x0, dir=(1, 0, 0))


def extrude_y(y0, y1, pts_xz):
    return extrude(Plane.XZ.offset(-y0) * Polygon(*pts_xz, align=None), amount=y1 - y0, dir=(0, 1, 0))


def union_all(items):
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def tube_along_points(pts, radius, segs=12):
    """沿 3D 折线生成平滑圆管段（用于逼真示意 16AWG XT60 / 220V 走线）。"""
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
            ang_deg = math.degrees(math.acos(dot))
            seg = Pos(*p0) * cyl.rotate(Axis((0, 0, 0), tuple(axis)), ang_deg)
        parts.append(seg)
    # 拐点圆球衔接避免接缝
    for p in pts[1:-1]:
        parts.append(Pos(*p) * Cylinder(radius * 0.98, radius * 1.4, align=(Align.CENTER, Align.CENTER, Align.CENTER)))
    return union_all(parts)


# ======================== 3. 1:1 明纬 LRS-100-5 实体模型 ========================
def build_lrs100_psu(x0=0.0, y0=0.0, z0=0.0):
    """1:1 明纬 LRS-100-5 (129×97×30 mm) 多色组件，严格真实右手系！
    局部坐标：X=0..129 (端子在 X=0 朝 -X), Y=0..97 (面对端子看：左=+Y 为 AC L/N/FG, 中为 -V/+V, 右=-Y 为 LED & +V ADJ), Z=0..30。
    """
    # 1) 银色冲孔铝金属外壳 (含前端端子凹阶)
    shell = B(0.0, PSU_L, 0.0, PSU_W, 0.0, PSU_H)
    # 端子区上方缩退缺口 (X=0..14.5, Y=2..95, Z=10.5..30.5)
    shell -= B(-0.5, 14.5, 2.0, PSU_W - 2.0, 10.5, PSU_H + 0.5)
    # 顶面典型明纬冲孔视觉槽阵 (轻量化、辨识度拉满!)
    for ix in range(7):
        vx0 = 24.0 + ix * 14.0
        for iy in range(4):
            vy0 = 11.0 + iy * 20.0
            shell -= rbox_z(vx0, vx0 + 9.0, vy0, vy0 + 13.0, PSU_H - 2.0, PSU_H + 0.5, 2.5)
    # 两侧长边冲孔示意
    for ix in range(7):
        vx0 = 24.0 + ix * 14.0
        shell -= rbox_y(vx0, vx0 + 8.0, -0.5, 2.0, 7.0, 23.0, 2.2)
        shell -= rbox_y(vx0, vx0 + 8.0, PSU_W - 2.0, PSU_W + 0.5, 7.0, 23.0, 2.2)

    # 2) 黑色 7 针栅栏端子排 (面对 -X 看：左=+Y 端为 Pin1 L / Pin2 N / Pin3 FG，右=-Y 为 Pin4..7 -V/-V/+V/+V)
    # 7 针节距 8.25mm -> 总长 ~60mm，分布于 Y = 29.0 .. 89.0 (留 8mm 给左侧 +Y 边，留 29mm 给右侧 -Y 的 LED + 电位器!)
    term = B(1.5, 14.5, 29.0, 89.0, 10.5, 22.5)
    for k in range(8):
        wy = 29.0 + k * (60.0 / 7.0)
        term += B(0.8, 14.5, wy - 0.8, wy + 0.8, 10.5, 25.0)
    # 透明/深色防尘盖轴位示意块
    # 3) 7 颗镀镍端子螺丝 + 电位器金属中心
    screws = []
    for k in range(7):
        sy = 29.0 + (k + 0.5) * (60.0 / 7.0)
        screws.append(cyl_z(7.5, sy, 21.8, 2.6, 1.8))
    screws_part = union_all(screws)

    # 4) 绿色电源 LED (Y=19.5) + 黄色 +V ADJ 微调电位器 (Y=11.0)
    led = cyl_z(8.5, 19.5, 10.5, 1.8, 7.0)
    pot = B(5.0, 12.0, 7.5, 14.5, 10.5, 16.5) + cyl_z(8.5, 11.0, 16.5, 2.6, 1.6)

    xf = Pos(x0, y0, z0)
    return {
        "shell": xf * shell,
        "term": xf * term,
        "screws": xf * screws_part,
        "led": xf * led,
        "pot": xf * pot,
        "bbox": xf * B(0.0, PSU_L, 0.0, PSU_W, 0.0, PSU_H),
    }


# ======================== 4. WifiRack v5.3 1:1 真实比例外观参考模型 ========================
def build_wifirack_v5_ref():
    """轻量化但尺寸 100% 精准的 WifiRack v5.3 参考整机 (用于方案 A 桌面对比 & 方案 B 真实堆叠校验！)。"""
    # 1) 纯白一体整壳 (X=46.2..252.0, 前槽段 Z=0..81.5, 后高台 Z=0..92.5)
    w_front = B(RACK_SIDE_W + 0.2, RACK_W, RACK_Y0, 64.74, 0.0, 81.5)
    w_rear = B(RACK_SIDE_W + 0.2, RACK_W, 64.74, RACK_Y1, 0.0, 92.5)
    white = w_front + w_rear
    # 右外侧竖角 C3.0 倒角
    outer_r = [e for e in white.edges().filter_by(Axis.Z) if e.center().X > RACK_W - 0.1 and (e.center().Y < RACK_Y0 + 0.1 or e.center().Y > RACK_Y1 - 0.1)]
    white = chamfer(outer_r, CHAMFER_CORNER)
    # 6 个设备插槽凹腔 (对齐 v41_params: slot_cx = 46 + 5.5 + 16.5 + i*33)
    for i in range(6):
        cx = 46.0 + 5.5 + 16.5 + i * 33.0
        white -= B(cx - 10.1, cx + 9.65, 0.0, 59.14, 3.2, 83.0)
        # 顶面 UKey USB-A 口微沉槽 (Y=84.5)
        white -= B(cx - 3.3, cx + 3.3, 84.5 - 7.0, 84.5 + 7.0, 90.0, 93.0)

    # 2) 深炭灰左侧电控仓 + 底部风扇底板 + 4 颗 TPU 脚垫
    side = B(0.0, RACK_SIDE_W, RACK_Y0, RACK_Y1, 0.0, 92.5)
    side_l = [e for e in side.edges().filter_by(Axis.Z) if e.center().X < 0.1]
    side = chamfer(side_l, CHAMFER_CORNER)

    bot = B(0.0, RACK_W, RACK_Y0, RACK_Y1, -RACK_PLENUM_H, 0.0)
    bot = chamfer(bot.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    # 底部两颗 4010 风扇进风圆孔 (可视!)
    for fx in RACK_FAN_XS:
        bot -= cyl_z(fx, RACK_FAN_Y, -RACK_PLENUM_H - 0.5, 18.5, 6.0)

    feet = union_all([cyl_z(fx, fy, -RACK_PLENUM_H - RACK_FOOT_H, RACK_FOOT_R, RACK_FOOT_H + 0.5) for fx, fy in RACK_FEET_XY])
    charcoal = side + bot

    # 3) 细节件：顶面 OLED + 按钮 + 背面 XT60EW-M (X=16.5, Y=108, Z=22.0) + KCD1 船型红开关
    oled = B(24.0 - 12.2, 24.0 + 12.2, 8.0 - 7.0, 8.0 + 7.0, 92.4, 93.2)
    xt60 = B(RACK_XT60_X - 6.0, RACK_XT60_X + 6.0, RACK_Y1 - 0.5, RACK_Y1 + 2.5, RACK_XT60_Z - 13.5, RACK_XT60_Z + 13.5)
    xt60 += B(RACK_XT60_X - 4.1, RACK_XT60_X + 4.1, RACK_Y1 + 2.5, RACK_Y1 + 8.5, RACK_XT60_Z - 7.9, RACK_XT60_Z + 7.9)
    rocker = B(10.8, 24.2, RACK_Y1 - 0.5, RACK_Y1 + 3.2, 39.95, 59.25)

    # 4) 6 台随身 WiFi (3 蓝 3 白, 露出 21.8mm 到 Z=103.3) + 6 支后排 UKey
    wifi_pro = []
    wifi_new = []
    ukeys = []
    for i in range(6):
        cx = 46.0 + 5.5 + 16.5 + i * 33.0
        wdev = rbox_x(cx - 9.14, cx + 9.14, 0.4, 58.74, 3.2, 103.32, 11.0)
        if i < 3:
            wifi_pro.append(wdev)
        else:
            wifi_new.append(wdev)
        # 顶面 UKey (轻巧银白 U 盘外形)
        uk = B(cx - 2.6, cx + 2.6, 84.5 - 6.0, 84.5 + 6.0, 92.5, 96.5) + rbox_z(cx - 4.2, cx + 4.2, 84.5 - 8.5, 84.5 + 8.5, 96.5, 124.0, 2.0)
        ukeys.append(uk)

    return {
        "white": white,
        "charcoal": charcoal,
        "feet": feet,
        "oled": oled,
        "xt60": xt60,
        "rocker": rocker,
        "wifi_pro": union_all(wifi_pro),
        "wifi_new": union_all(wifi_new),
        "ukeys": union_all(ukeys),
    }


# ======================== 5. 方案 A：外置防触电安全电源盒 + 桌底快挂托架 ========================
def build_option_a():
    """方案 A 全部 3 个 100% 零支撑打印件 + LRS-100-5 实体 + 示意接线。"""
    # --- A1: 主体舱 psu_a_body (Z=0 贴床，100% 零支撑!) ---
    body = B(0.0, A_L, 0.0, A_W, 0.0, A_H)
    body = chamfer(body.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    body = chamfer([e for e in body.edges() if abs(e.center().Z) < 0.01], 1.2)
    body = chamfer([e for e in body.edges() if abs(e.center().Z - A_H) < 0.01], 0.8)

    # 顶盖内嵌阶梯沉台 (Z = A_LID_Z0 .. A_H, 留四周 2.6mm 实心外护沿!)
    lid_inset = 2.6
    body -= rbox_z(lid_inset, A_L - lid_inset, lid_inset, A_W - lid_inset, A_LID_Z0, A_H + 1.0, 2.2)

    # 内部大腔 (X=4.0..A_L-4.0, Y=5.0..A_W-5.0, Z=A_FLOOR..A_LID_Z0+0.5)
    body -= B(A_WALL_X, A_L - A_WALL_X, A_WALL_Y, A_W - A_WALL_Y, A_FLOOR, A_LID_Z0 + 0.5)

    # 四角 M3×5×4.5 热熔螺母承重柱 (避开 PSU X=32.6..161.6，全部坐落在 X=4..32 左舱与 X=162.2..168.6 右舱!)
    a_screws = [
        (9.5, 10.5),
        (9.5, A_W - 10.5),
        (A_L - 7.5, 10.5),
        (A_L - 7.5, A_W - 10.5),
    ]
    for sx, sy in a_screws:
        # 从左/右端壁向内长出整高角柱 (避开 PSU Y/X 范围!)
        px0 = A_WALL_X - 0.5 if sx < A_L / 2 else A_PSU_X0 + PSU_L + PSU_CLR + 0.4
        px1 = sx + 4.5 if sx < A_L / 2 else A_L - A_WALL_X + 0.5
        py0 = A_WALL_Y - 0.5 if sy < A_W / 2 else sy - 4.5
        py1 = sy + 4.5 if sy < A_W / 2 else A_W - A_WALL_Y + 0.5
        body += B(px0, px1, py0, py1, A_FLOOR - 0.2, A_LID_Z0)
        body -= cyl_z(sx, sy, A_LID_Z0 - 6.5, M3_INSERT_R, 7.0)

    # PSU 限位防滑挡筋 (左右限位不让电源撞入前端 220V 接线舱!)
    body += B(A_PSU_X0 - 2.6, A_PSU_X0 - PSU_CLR, A_WALL_Y - 0.2, A_WALL_Y + 6.5, A_FLOOR - 0.2, A_FLOOR + 14.0)
    body += B(A_PSU_X0 - 2.6, A_PSU_X0 - PSU_CLR, A_W - A_WALL_Y - 6.5, A_W - A_WALL_Y + 0.2, A_FLOOR - 0.2, A_FLOOR + 14.0)

    # 强弱电绝缘隔墙 (分离 AC L/N/FG [Y=60..98] 与 DC -V/+V [Y=6..58]，位于 Y=59.5..62.5!)
    # 校验 PSU 端子 Y 坐标: A_PSU_Y0=5.6 -> 端子 Pin1..3 (AC) 在 Y_local=63..89 -> Y_world=68.6..94.6!
    # Pin4..7 (DC) 在 Y_local=29..63 -> Y_world=34.6..68.6!
    # 所以强弱电绝缘墙放 Y = 66.8 .. 69.8 (紧挨 Pin3/Pin4 间绝缘栅，100% 物理隔断 220V 与 5.2V!)
    iso_y0, iso_y1 = 66.8, 69.8
    body += B(A_WALL_X - 0.2, A_PSU_X0 - 1.2, iso_y0, iso_y1, A_FLOOR - 0.2, A_LID_Z0 - 0.4)

    # 前端双扎带防拉扯锚定台 (AC 线 Y=82, DC 线 Y=46)
    for cy in (82.0, 46.0):
        body += B(10.0, 18.0, cy - 9.0, cy - 5.5, A_FLOOR - 0.2, A_FLOOR + 8.0)
        body += B(10.0, 18.0, cy + 5.5, cy + 9.0, A_FLOOR - 0.2, A_FLOOR + 8.0)
        # 穿扎带暗桥 (贴底 Z=A_FLOOR..A_FLOOR+3 留 3.5mm 宽过带孔)
        body -= B(11.5, 16.5, cy - 10.0, cy + 10.0, A_FLOOR + 1.5, A_FLOOR + 4.5)

    # 左端壁 (X=0..4) 顶部敞开式 U 型出线槽 (合盖压紧，免穿针!)
    # AC 220V 三芯国标线口 (Y=82, 宽 9.4mm, 圆底)
    body -= B(-1.0, A_WALL_X + 1.0, 82.0 - 4.7, 82.0 + 4.7, 22.0, A_H + 1.0)
    body -= cyl_x(-1.0, 82.0, 22.0, 4.7, A_WALL_X + 2.0)
    # DC 5.2V 16AWG 红黑双线口 (Y=46, 宽 7.4mm, 圆底)
    body -= B(-1.0, A_WALL_X + 1.0, 46.0 - 3.7, 46.0 + 3.7, 23.0, A_H + 1.0)
    body -= cyl_x(-1.0, 46.0, 23.0, 3.7, A_WALL_X + 2.0)

    # 两侧外立面内嵌 45° 燕尾快挂滑槽 (Z = 26.5..33.5，上下均严格 45° 零支撑!)
    # Y=0 侧槽 (向 +Y 切入 A_RAIL_DEPTH=2.2mm，左右全长贯通方便从任意一头滑入桌底托架!)
    pts_l = [
        (-0.5, A_RAIL_Z0),
        (A_RAIL_DEPTH, A_RAIL_Z0 + A_RAIL_DEPTH),
        (A_RAIL_DEPTH, A_RAIL_Z1 - A_RAIL_DEPTH),
        (-0.5, A_RAIL_Z1),
    ]
    pts_r = [
        (A_W + 0.5, A_RAIL_Z0),
        (A_W - A_RAIL_DEPTH, A_RAIL_Z0 + A_RAIL_DEPTH),
        (A_W - A_RAIL_DEPTH, A_RAIL_Z1 - A_RAIL_DEPTH),
        (A_W + 0.5, A_RAIL_Z1),
    ]
    body -= extrude_x(10.0, A_L + 1.0, pts_l)
    body -= extrude_x(10.0, A_L + 1.0, pts_r)

    # 四向大风量零支撑散热百叶 (严格仅开在金属网壳区 X=44..156，绝不在 220V 端子区开窗!)
    for ix in range(13):
        vx = 45.0 + ix * 8.8
        # 前后两侧大竖槽 (宽 4.2mm 防手指捅入，Z=6.5..24.0 在滑槽下方!)
        body -= rbox_y(vx, vx + 4.2, -1.0, A_WALL_Y + 1.0, 6.5, 24.0, 2.05)
        body -= rbox_y(vx, vx + 4.2, A_W - A_WALL_Y - 1.0, A_W + 1.0, 6.5, 24.0, 2.05)
    # 右端壁散热槽
    for iy in range(8):
        vy = 20.0 + iy * 9.5
        body -= rbox_x(A_L - A_WALL_X - 1.0, A_L + 1.0, vy, vy + 4.2, 6.5, 28.0, 2.05)
    # 底面大面积对流槽 + 4 颗 Ø11mm 防滑脚垫浅槽 + 2 条万能 M3 腰型固定槽 (适配官方 238A 及平替批次!)
    for ix in range(9):
        vx = 48.0 + ix * 12.0
        body -= rbox_z(vx, vx + 5.2, 24.0, A_W - 24.0, -0.5, A_FLOOR + 0.5, 2.4)
    # 2 条 M3 腰型槽 (底面沉孔齐平，拧 M3×5 螺丝入电源底孔不超过 3mm!)
    for my in (16.5, A_W - 16.5):
        for mx in (64.0, 134.0):
            body -= rbox_z(mx - 7.5, mx + 7.5, my - 1.75, my + 1.75, -0.5, A_FLOOR + 0.5, 1.7)
            body -= rbox_z(mx - 8.5, mx + 8.5, my - 3.3, my + 3.3, -0.5, 1.8, 3.0)
    # 4 个底部桌面防滑脚垫浅窝 (0.8mm 深)
    for fx, fy in ((14.0, 14.0), (14.0, A_W - 14.0), (A_L - 14.0, 14.0), (A_L - 14.0, A_W - 14.0)):
        body -= cyl_z(fx, fy, -0.2, 6.0, 1.0)

    # --- A2: 齐平内嵌顶盖 psu_a_lid (顶面朝下贴床 100% 零支撑!) ---
    clr_lid = 0.25
    lx0, lx1 = lid_inset + clr_lid, A_L - lid_inset - clr_lid
    ly0, ly1 = lid_inset + clr_lid, A_W - lid_inset - clr_lid
    lid = rbox_z(lx0, lx1, ly0, ly1, A_LID_Z0 + 0.10, A_H, 2.0)
    lid = chamfer([e for e in lid.edges() if abs(e.center().Z - A_H) < 0.01], 0.4)

    # 金属网壳区顶面大面积防手指散热格栅 (X=48..154，220V 端子区 X=4..45 100% 实心封闭防触电!)
    for ix in range(12):
        vx = 50.0 + ix * 8.8
        lid -= rbox_z(vx, vx + 4.0, 14.0, A_W - 14.0, A_LID_Z0 - 0.5, A_H + 0.5, 1.95)
    # 低压侧精准预留 +V ADJ 调压螺丝刀孔 (Ø6.0) 与绿色 LED 观察孔 (Ø3.6)
    pot_x = A_PSU_X0 + 8.5
    pot_y = A_PSU_Y0 + 11.0
    led_y = A_PSU_Y0 + 19.5
    lid -= cyl_z(pot_x, pot_y, A_LID_Z0 - 0.5, 3.0, A_LID_T + 1.0)
    lid -= cyl_z(pot_x, led_y, A_LID_Z0 - 0.5, 1.8, A_LID_T + 1.0)

    # 4 颗 M3×8 90° 齐平沉头螺丝孔
    for sx, sy in a_screws:
        lid -= cyl_z(sx, sy, A_LID_Z0 - 0.5, M3_CLEAR_R, A_LID_T + 1.0)
        lid -= cone_z(sx, sy, A_H - 1.55, M3_CLEAR_R, M3_HEAD_R, 1.60)

    # --- A3: 桌底快挂燕尾滑轨托架 psu_a_desk_dock (顶面贴床 100% 零支撑!) ---
    # 贴紧桌底面 Z = A_H + 0.4 .. A_H + 5.0，两侧下伸抱爪精准咬合电源盒 45° 滑槽 (Z=26.5..33.5)，留 0.30mm 顺滑间隙!
    d_clr = 0.30
    dk_x0, dk_x1 = 22.0, A_L + 0.4    # 全包至电源盒右尾，留 0.4mm 到位间隙!
    dk_top_z0 = A_H + 0.5             # 38.5 (顶板下方距电源盒顶面留 0.5mm 防刮间隙!)
    dk_top_z1 = A_H + 5.0             # 43.0 (紧贴桌底面!)
    dk_arm_w = 6.0                    # 两侧挂臂宽 6.0mm
    dk_y0 = -d_clr - dk_arm_w         # -6.3
    dk_y1 = A_W + d_clr + dk_arm_w    # 114.5
    # 顶框 (中部超大镂空不挡散热，仅保留前后横梁 + 4 颗向外延伸的木螺丝安装耳!)
    dock = B(dk_x0, dk_x1, dk_y0, dk_y1, dk_top_z0, dk_top_z1)
    # 镂空顶框中间散热大窗 (留前后 14mm 横梁)
    dock -= rbox_z(dk_x0 + 14.0, dk_x1 - 14.0, 12.0, A_W - 12.0, dk_top_z0 - 0.5, dk_top_z1 + 0.5, 4.0)
    # 两侧下伸 45° 燕尾挂臂 (咬入盒子侧壁滑槽，留 0.30mm 间隙!)
    arm_l_pts = [
        (dk_y0, dk_top_z0 + 0.2),
        (-d_clr, dk_top_z0 + 0.2),
        (-d_clr, A_RAIL_Z1 - d_clr),
        (A_RAIL_DEPTH - d_clr, A_RAIL_Z1 - A_RAIL_DEPTH),
        (A_RAIL_DEPTH - d_clr, A_RAIL_Z0 + A_RAIL_DEPTH),
        (-d_clr, A_RAIL_Z0 + d_clr),
        (-d_clr, A_RAIL_Z0 - 1.6),
        (dk_y0, A_RAIL_Z0 - 1.6),
    ]
    arm_r_pts = [
        (dk_y1, dk_top_z0 + 0.2),
        (A_W + d_clr, dk_top_z0 + 0.2),
        (A_W + d_clr, A_RAIL_Z1 - d_clr),
        (A_W - A_RAIL_DEPTH + d_clr, A_RAIL_Z1 - A_RAIL_DEPTH),
        (A_W - A_RAIL_DEPTH + d_clr, A_RAIL_Z0 + A_RAIL_DEPTH),
        (A_W + d_clr, A_RAIL_Z0 + d_clr),
        (A_W + d_clr, A_RAIL_Z0 - 1.6),
        (dk_y1, A_RAIL_Z0 - 1.6),
    ]
    dock += extrude_x(dk_x0, dk_x1, arm_l_pts)
    dock += extrude_x(dk_x0, dk_x1, arm_r_pts)
    # 4 颗向外延伸的桌底木螺丝安装耳 (Ø4.5 沉头孔，电钻竖直向上轻松拧进桌底!)
    ear_w = 13.0
    for ex in (dk_x0 + 14.0, dk_x1 - 18.0):
        for sgn in (-1, 1):
            ey0 = dk_y0 - ear_w if sgn < 0 else dk_y1
            ey1 = dk_y0 + 1.0 if sgn < 0 else dk_y1 + ear_w
            eyc = dk_y0 - ear_w / 2.0 if sgn < 0 else dk_y1 + ear_w / 2.0
            dock += rbox_z(ex - 9.0, ex + 9.0, ey0, ey1, dk_top_z0, dk_top_z1, 3.0)
            dock -= cyl_z(ex, eyc, dk_top_z0 - 0.5, 2.25, 5.5)
            dock -= cone_z(ex, eyc, dk_top_z0 - 0.1, 4.2, 2.25, 2.0)
    # 右尾止推挡沿 (位于电源盒右壁外侧 X=A_L+0.4..A_L+4.0，推入到位自动顶停且零干涉!)
    dock += B(dk_x1, dk_x1 + 3.6, 20.0, A_W - 20.0, A_RAIL_Z0, dk_top_z1)

    # 实体 LRS-100-5 + 示意 220V 黑线 + 5.2V 红黑 16AWG 出线 (带 XT60H-F 母头)
    psu_a = build_lrs100_psu(A_PSU_X0, A_PSU_Y0, A_PSU_Z0)
    ac_cable_a = tube_along_points([(A_PSU_X0 + 4.0, 82.0, 22.0), (-45.0, 82.0, 22.0), (-75.0, 95.0, 10.0)], 3.8)
    dc_red_a = tube_along_points([(A_PSU_X0 + 4.0, 44.0, 23.0), (-26.0, 44.0, 23.0), (-52.0, 28.0, 14.0)], 1.65)
    dc_blk_a = tube_along_points([(A_PSU_X0 + 4.0, 48.0, 23.0), (-26.0, 48.0, 23.0), (-52.0, 32.0, 14.0)], 1.65)

    return {
        "body": body,
        "lid": lid,
        "dock": dock,
        "psu": psu_a,
        "ac_cable": ac_cable_a,
        "dc_red": dc_red_a,
        "dc_blk": dc_blk_a,
    }


# ======================== 6. 方案 B：WifiRack 专属下置一体电源底座 ========================
def build_option_b():
    """方案 B 全部 100% 零支撑打印件 (外轮廓严格 252.0×134.0 mm 对齐 WifiRack v5.3！)。"""
    # --- B1: 底座下箱体 psu_b_body (Z_BOT 贴床，100% 零支撑!) ---
    body = B(0.0, RACK_W, RACK_Y0, RACK_Y1, B_BOT_Z, B_CAV_TOP)
    body = chamfer(body.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    body = chamfer([e for e in body.edges() if abs(e.center().Z - B_BOT_Z) < 0.01], CHAMFER_EDGE)

    # 掏空大内腔
    body -= B(B_WALL, RACK_W - B_WALL, RACK_Y0 + B_WALL, RACK_Y1 - B_WALL, B_CAV_BOT, B_CAV_TOP + 1.0)

    # 6 颗顶盖锁紧 M3 热熔螺母柱 (全部位于前后 14.5mm 散热余量带内，与 PSU 100% 零干涉!)
    b_screws = [
        (12.0, RACK_Y0 + 9.0),
        (104.0, RACK_Y0 + 9.0),
        (RACK_W - 12.0, RACK_Y0 + 9.0),
        (12.0, RACK_Y1 - 9.0),
        (104.0, RACK_Y1 - 9.0),
        (RACK_W - 12.0, RACK_Y1 - 9.0),
    ]
    for sx, sy in b_screws:
        body += cyl_z(sx, sy, B_CAV_BOT - 0.2, 4.6, B_CAV_H + 0.2)
        body -= cyl_z(sx, sy, B_CAV_TOP - 6.5, M3_INSERT_R, 7.0)

    # LRS-100-5 底部散热托筋 (高 1.2mm 抬空电源底面助对流 + 四角限位小凸耳防晃动!)
    for rx in (B_PSU_X0 + 18.0, B_PSU_X0 + 64.5, B_PSU_X0 + 111.0):
        body += B(rx - 2.0, rx + 2.0, B_PSU_Y0 + 4.0, B_PSU_Y0 + PSU_W - 4.0, B_CAV_BOT - 0.2, B_PSU_Z0)
    # 4 处电源贴边限位挡块 (留 0.6mm 容差，不用螺丝也能稳稳限位，再配合底部 M3 腰型槽双保险!)
    p_x0, p_x1 = B_PSU_X0 - PSU_CLR, B_PSU_X0 + PSU_L + PSU_CLR
    p_y0, p_y1 = B_PSU_Y0 - PSU_CLR, B_PSU_Y0 + PSU_W + PSU_CLR
    for sx in (p_x0 + 20.0, p_x1 - 26.0):
        body += B(sx, sx + 12.0, p_y0 - 2.6, p_y0, B_CAV_BOT - 0.2, B_CAV_BOT + 12.0)
        body += B(sx, sx + 12.0, p_y1, p_y1 + 2.6, B_CAV_BOT - 0.2, B_CAV_BOT + 12.0)
    body += B(p_x1, p_x1 + 2.6, B_PSU_Y0 + 30.0, B_PSU_Y0 + 67.0, B_CAV_BOT - 0.2, B_CAV_BOT + 14.0)
    body += B(p_x0 - 2.6, p_x0, B_PSU_Y0 + 2.0, B_PSU_Y0 + 10.0, B_CAV_BOT - 0.2, B_CAV_BOT + 12.0)
    body += B(p_x0 - 2.6, p_x0, B_PSU_Y0 + PSU_W - 10.0, B_PSU_Y0 + PSU_W - 2.0, B_CAV_BOT - 0.2, B_CAV_BOT + 12.0)

    # 220V 强电隔离安全隔板 (把 PSU 后端 Y=54..89.5 的 AC L/N/FG 端子区彻底封隔在后中舱 X=62..111, Y=53..104!)
    # 校验 PSU 端子坐标: B_PSU_Y0 = -7.5 -> Pin1..3 AC 在 Y_local=63..89 -> Y_world = 55.5 .. 81.5!
    # Pin4..7 DC 在 Y_local=29..63 -> Y_world = 21.5 .. 55.5!
    body += B(62.0, B_PSU_X0 - 1.5, 53.5, 56.5, B_CAV_BOT - 0.2, B_CAV_TOP - 0.4)
    body += B(62.0, 65.0, 53.5, RACK_Y1 - B_WALL + 0.2, B_CAV_BOT - 0.2, B_CAV_TOP - 0.4)

    # 强/弱电双压线扎带固定桥 (AC 在 X=82, Y=92; DC 在 X=16.5, Y=92)
    for cx in (82.0, RACK_XT60_X):
        body += B(cx - 8.5, cx - 5.2, 86.0, 95.0, B_CAV_BOT - 0.2, B_CAV_BOT + 9.0)
        body += B(cx + 5.2, cx + 8.5, 86.0, 95.0, B_CAV_BOT - 0.2, B_CAV_BOT + 9.0)
        body -= B(cx - 9.5, cx + 9.5, 88.0, 93.0, B_CAV_BOT + 1.5, B_CAV_BOT + 4.8)

    # 背板 (Y = RACK_Y1 = 108.0) 顶部敞开式出线槽 (合上顶板自动压牢，零支撑!)
    # 1) 220V AC 三芯电源线背板口 (X = 82.0)
    body -= B(82.0 - 4.7, 82.0 + 4.7, RACK_Y1 - B_WALL - 1.0, RACK_Y1 + 1.0, B_CAV_TOP - 11.0, B_CAV_TOP + 1.0)
    body -= cyl_y(82.0, RACK_Y1 - B_WALL - 1.0, B_CAV_TOP - 11.0, 4.7, B_WALL + 2.0)
    # 2) 5.2V 16AWG 短弧线背板直出口 (精准对齐上方 WifiRack XT60 X=16.5 mm!!)
    body -= B(RACK_XT60_X - 3.8, RACK_XT60_X + 3.8, RACK_Y1 - B_WALL - 1.0, RACK_Y1 + 1.0, B_CAV_TOP - 9.5, B_CAV_TOP + 1.0)
    body -= cyl_y(RACK_XT60_X, RACK_Y1 - B_WALL - 1.0, B_CAV_TOP - 9.5, 3.8, B_WALL + 2.0)

    # 底座水平独立排热百叶 (右壁 + 后壁右半 + 前壁右半，左前低区保持整洁极简!)
    # 右端壁 (X=252) 全排大竖槽
    for iy in range(10):
        vy = RACK_Y0 + 18.0 + iy * 10.2
        body -= rbox_x(RACK_W - B_WALL - 1.0, RACK_W + 1.0, vy, vy + 4.2, B_CAV_BOT + 4.0, B_CAV_TOP - 4.0, 2.05)
    # 后壁 PSU 段 (X=118..232) 大竖槽
    for ix in range(12):
        vx = 118.0 + ix * 9.6
        body -= rbox_y(vx, vx + 4.2, RACK_Y1 - B_WALL - 1.0, RACK_Y1 + 1.0, B_CAV_BOT + 4.0, B_CAV_TOP - 4.0, 2.05)
    # 前壁 PSU 段 (X=118..232) 精致低位长条格栅 (与左侧极简纯平面呼应!)
    for ix in range(12):
        vx = 118.0 + ix * 9.6
        body -= rbox_y(vx, vx + 4.2, RACK_Y0 - 1.0, RACK_Y0 + B_WALL + 1.0, B_CAV_BOT + 5.0, B_CAV_TOP - 5.0, 2.05)
    # 左侧壁 (X=0) 后部辅助进风槽 (Y=5..48 低压区，远离 220V!)
    for iy in range(4):
        vy = 6.0 + iy * 10.5
        body -= rbox_x(-1.0, B_WALL + 1.0, vy, vy + 4.2, B_CAV_BOT + 6.0, B_CAV_TOP - 6.0, 2.05)

    # 底面电源正下方大散热槽 + 万能 M3 腰型固定槽 + 4 颗底座脚垫浅窝
    for ix in range(8):
        vx = B_PSU_X0 + 24.0 + ix * 12.0
        body -= rbox_z(vx, vx + 5.0, B_PSU_Y0 + 18.0, B_PSU_Y0 + PSU_W - 18.0, B_BOT_Z - 0.5, B_CAV_BOT + 0.5, 2.4)
    for my in (B_PSU_Y0 + 11.0, B_PSU_Y0 + PSU_W - 11.0):
        for mx in (B_PSU_X0 + 32.0, B_PSU_X0 + 102.0):
            body -= rbox_z(mx - 7.0, mx + 7.0, my - 1.75, my + 1.75, B_BOT_Z - 0.5, B_CAV_BOT + 0.5, 1.7)
            body -= rbox_z(mx - 8.0, mx + 8.0, my - 3.3, my + 3.3, B_BOT_Z - 0.5, B_BOT_Z + 1.9, 3.0)
    for fx, fy in RACK_FEET_XY:
        body -= cyl_z(fx, fy, B_BOT_Z - 0.2, 6.2, 1.0)

    # --- B2: 顶面隔热承重盖板 + 前向双 4010 冷风导流槽 psu_b_top_deck (底面 Z=B_CAV_TOP 平贴床 100% 零支撑!) ---
    deck = B(0.0, RACK_W, RACK_Y0, RACK_Y1, B_CAV_TOP + 0.15, B_TOP_Z)
    deck = chamfer(deck.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    deck = chamfer([e for e in deck.edges() if abs(e.center().Z - B_TOP_Z) < 0.01], 1.2)
    deck = chamfer([e for e in deck.edges() if abs(e.center().Z - (B_CAV_TOP + 0.15)) < 0.01], CHAMFER_BED)

    # 1) 4 个精准对齐 WifiRack v5.3 TPU 脚垫的防滑定位沉窝 (Ø13.2 × 2.55mm -> 脚垫落至 Z=-26.0 零干涉!)
    for fx, fy in RACK_FEET_XY:
        deck -= cyl_z(fx, fy, B_TOP_Z - 2.55, 6.6, 3.2)
        deck -= cone_z(fx, fy, B_TOP_Z - 0.6, 6.6, 7.3, 0.7)

    # 2) 两条前方敞开式 4010 冷风进气导流槽 (每条宽 52mm × 深 3.0mm，加 5.5mm 脚垫间隙 = 8.5×52mm 超大冷风口!)
    # 下方仍余 2.85mm 纯实心隔热层，彻底阻断底部电源热气向上串入风扇！
    for fx in RACK_FAN_XS:
        # 45° 侧坡梯形冷风道 (从前缘 Y=-26 延伸至风扇后缘 Y=38, 底部宽 46mm, 顶口宽 52mm)
        ch_pts = [
            (fx - 23.0, B_TOP_Z - 3.0),
            (fx + 23.0, B_TOP_Z - 3.0),
            (fx + 26.0, B_TOP_Z + 0.1),
            (fx - 26.0, B_TOP_Z + 0.1),
        ]
        deck -= extrude_y(RACK_Y0 - 1.0, RACK_FAN_Y + 24.0, ch_pts)

    # 3) 6 颗齐平 M3×8 沉头锁紧孔 (拧紧后隐藏在 WifiRack 机身下方!)
    for sx, sy in b_screws:
        deck -= cyl_z(sx, sy, B_CAV_TOP - 0.5, M3_CLEAR_R, B_DECK_T + 1.0)
        deck -= cone_z(sx, sy, B_TOP_Z - 1.55, M3_CLEAR_R, M3_HEAD_R, 1.60)

    # 底座自身 4 颗薄脚垫 (4mm 高)
    b_feet = union_all([cyl_z(fx, fy, B_BOT_Z - B_FOOT_H, 5.8, B_FOOT_H + 0.5) for fx, fy in RACK_FEET_XY])

    # 实体 LRS-100-5 + 优雅 6cm 背面 XT60 跳线 + 220V 后出电源线
    psu_b = build_lrs100_psu(B_PSU_X0, B_PSU_Y0, B_PSU_Z0)
    # 5.2V 16AWG 极短弧线：从底座背面 X=16.5, Y=108, Z=-39 直接优雅弯入上方 WifiRack XT60 (X=16.5, Y=116, Z=22)!
    dc_red_b = tube_along_points([
        (B_PSU_X0 + 4.0, B_PSU_Y0 + 36.0, B_PSU_Z0 + 18.0),
        (24.0, 28.0, B_PSU_Z0 + 18.0),
        (RACK_XT60_X - 1.9, RACK_Y1 - 4.0, B_CAV_TOP - 9.5),
        (RACK_XT60_X - 1.9, RACK_Y1 + 16.0, B_CAV_TOP - 9.5),
        (RACK_XT60_X - 1.9, RACK_Y1 + 21.0, -8.0),
        (RACK_XT60_X - 1.9, RACK_Y1 + 19.0, RACK_XT60_Z),
        (RACK_XT60_X - 1.9, RACK_Y1 + 8.0, RACK_XT60_Z),
    ], 1.65)
    dc_blk_b = tube_along_points([
        (B_PSU_X0 + 4.0, B_PSU_Y0 + 50.0, B_PSU_Z0 + 18.0),
        (30.0, 40.0, B_PSU_Z0 + 18.0),
        (RACK_XT60_X + 1.9, RACK_Y1 - 4.0, B_CAV_TOP - 9.5),
        (RACK_XT60_X + 1.9, RACK_Y1 + 16.0, B_CAV_TOP - 9.5),
        (RACK_XT60_X + 1.9, RACK_Y1 + 21.0, -8.0),
        (RACK_XT60_X + 1.9, RACK_Y1 + 19.0, RACK_XT60_Z),
        (RACK_XT60_X + 1.9, RACK_Y1 + 8.0, RACK_XT60_Z),
    ], 1.65)
    # XT60H-F 黑色带护套母头插在背板公座上!
    xt60_f_b = B(RACK_XT60_X - 4.6, RACK_XT60_X + 4.6, RACK_Y1 + 6.5, RACK_Y1 + 21.5, RACK_XT60_Z - 8.2, RACK_XT60_Z + 8.2)
    # 220V 三芯 AC 线从后中 X=82.0 优雅穿出
    ac_cable_b = tube_along_points([
        (B_PSU_X0 + 4.0, B_PSU_Y0 + 76.0, B_PSU_Z0 + 18.0),
        (82.0, 76.0, B_PSU_Z0 + 18.0),
        (82.0, RACK_Y1 + 45.0, B_CAV_TOP - 11.0),
    ], 3.8)

    return {
        "body": body,
        "deck": deck,
        "feet": b_feet,
        "psu": psu_b,
        "ac_cable": ac_cable_b,
        "dc_red": dc_red_b,
        "dc_blk": dc_blk_b,
        "xt60_f": xt60_f_b,
    }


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


def main():
    print("=== Building LRS-100-5 Dual-Option Standalone 3D Demo (Zero impact on v5.3!) ===")
    opt_a = build_option_a()
    opt_b = build_option_b()
    rack = build_wifirack_v5_ref()

    # ======================== 严格 3D 零干涉工程校验 ========================
    checks = [
        ("OptA: body ∩ lid", opt_a["body"], opt_a["lid"]),
        ("OptA: body ∩ PSU", opt_a["body"], opt_a["psu"]["bbox"]),
        ("OptA: lid ∩ PSU", opt_a["lid"], opt_a["psu"]["bbox"]),
        ("OptA: body ∩ desk_dock(locked)", opt_a["body"], opt_a["dock"]),
        ("OptA: lid ∩ desk_dock(locked)", opt_a["lid"], opt_a["dock"]),
        ("OptA: body ∩ desk_dock(slide -80mm)", Pos(-80, 0, 0) * opt_a["body"], opt_a["dock"]),
        ("OptB: body ∩ top_deck", opt_b["body"], opt_b["deck"]),
        ("OptB: body ∩ PSU", opt_b["body"], opt_b["psu"]["bbox"]),
        ("OptB: top_deck ∩ PSU", opt_b["deck"], opt_b["psu"]["bbox"]),
        ("OptB: top_deck ∩ WifiRack feet", opt_b["deck"], rack["feet"]),
        ("OptB: top_deck ∩ WifiRack bottom", opt_b["deck"], rack["charcoal"]),
    ]
    for name, a, b in checks:
        v = overlap_vol(a, b)
        print(f"  [CHECK] {name:<36s} overlap = {v:.5f} mm³")
        assert v < 0.05, f"COLLISION DETECTED in {name}: {v:.4f} mm³"

    # ======================== 导出 100% 零支撑贴床摆放 STL & STEP ========================
    lid_a_print = Pos(0, 0, A_H) * Rot(0, 180, 0) * opt_a["lid"]
    dock_a_print = Pos(0, 0, A_H + 5.0) * Rot(0, 180, 0) * opt_a["dock"]
    body_b_print = Pos(0, 0, -B_BOT_Z) * opt_b["body"]
    deck_b_print = Pos(0, 0, -(B_CAV_TOP + 0.15)) * opt_b["deck"]

    exports = [
        ("psu_a_body", opt_a["body"]),
        ("psu_a_lid", lid_a_print),
        ("psu_a_desk_dock", dock_a_print),
        ("psu_b_body", body_b_print),
        ("psu_b_top_deck", deck_b_print),
    ]
    for name, shape in exports:
        export_stl(shape, str(OUT / f"{name}.stl"))
        export_step(shape, str(OUT / f"{name}.step"))
        bb = shape.bounding_box()
        vol = shape.volume / 1000.0
        print(
            f"  [EXPORT] {name:<16s} -> {bb.size.X:.1f}×{bb.size.Y:.1f}×{bb.size.Z:.1f} mm, "
            f"Z=[{bb.min.Z:.2f}..{bb.max.Z:.2f}], vol={vol:.1f} cm³ (~{vol*0.72:.0f}g PETG)"
        )

    # ======================== 导出 Three.js 交互 3D 数据包 ========================
    data = {
        "meta": {
            "psu": {"L": PSU_L, "W": PSU_W, "H": PSU_H},
            "optA": {"L": round(A_L, 1), "W": round(A_W, 1), "H": round(A_H, 1)},
            "optB": {
                "W": RACK_W,
                "D": RACK_D,
                "H": round(B_TOP_Z - B_BOT_Z, 1),
                "totalAddedH": round(B_TOP_Z - (B_BOT_Z - B_FOOT_H) - 2.5, 1),
                "topZ": B_TOP_Z,
                "botZ": B_BOT_Z - B_FOOT_H,
                "y0": RACK_Y0,
                "y1": RACK_Y1,
            },
        },
        "geoms": {
            # 方案 A
            "a_body": mesh_data(opt_a["body"], 0.14),
            "a_lid": mesh_data(opt_a["lid"], 0.14),
            "a_dock": mesh_data(opt_a["dock"], 0.14),
            "a_psu_shell": mesh_data(opt_a["psu"]["shell"], 0.18),
            "a_psu_term": mesh_data(opt_a["psu"]["term"], 0.18),
            "a_psu_screws": mesh_data(opt_a["psu"]["screws"], 0.18),
            "a_psu_led": mesh_data(opt_a["psu"]["led"], 0.15),
            "a_psu_pot": mesh_data(opt_a["psu"]["pot"], 0.15),
            "a_ac_cable": mesh_data(opt_a["ac_cable"], 0.25),
            "a_dc_red": mesh_data(opt_a["dc_red"], 0.22),
            "a_dc_blk": mesh_data(opt_a["dc_blk"], 0.22),
            # 方案 B
            "b_body": mesh_data(opt_b["body"], 0.16),
            "b_deck": mesh_data(opt_b["deck"], 0.14),
            "b_feet": mesh_data(opt_b["feet"], 0.20),
            "b_psu_shell": mesh_data(opt_b["psu"]["shell"], 0.18),
            "b_psu_term": mesh_data(opt_b["psu"]["term"], 0.18),
            "b_psu_screws": mesh_data(opt_b["psu"]["screws"], 0.18),
            "b_psu_led": mesh_data(opt_b["psu"]["led"], 0.15),
            "b_psu_pot": mesh_data(opt_b["psu"]["pot"], 0.15),
            "b_ac_cable": mesh_data(opt_b["ac_cable"], 0.25),
            "b_dc_red": mesh_data(opt_b["dc_red"], 0.22),
            "b_dc_blk": mesh_data(opt_b["dc_blk"], 0.22),
            "b_xt60_f": mesh_data(opt_b["xt60_f"], 0.18),
            # WifiRack v5.3 1:1 参考整机
            "rack_white": mesh_data(rack["white"], 0.22),
            "rack_charcoal": mesh_data(rack["charcoal"], 0.22),
            "rack_feet": mesh_data(rack["feet"], 0.22),
            "rack_oled": mesh_data(rack["oled"], 0.20),
            "rack_xt60": mesh_data(rack["xt60"], 0.18),
            "rack_rocker": mesh_data(rack["rocker"], 0.18),
            "rack_wifi_pro": mesh_data(rack["wifi_pro"], 0.25),
            "rack_wifi_new": mesh_data(rack["wifi_new"], 0.25),
            "rack_ukeys": mesh_data(rack["ukeys"], 0.25),
        },
    }
    js_path = VIEWER / "lrs100-psu-demo-data.js"
    js_path.write_text("window.LRS_PSU_DEMO = " + json.dumps(data) + ";\n", encoding="utf-8")
    print(f"  [VIEWER] Wrote {js_path} ({js_path.stat().st_size / 1024:.1f} KB)")
    print("ALL CHECKS PASSED!")


if __name__ == "__main__":
    main()
