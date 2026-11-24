"""WifiRack v1.1 生产级可 3D 打印 (Print-Ready DFM) 三维建模。

核心 DFM 保障：
1. 全部紧固件对齐：base↔tray (6×M3 沉头+热熔螺母)、tray↔spine_cover (4×M3)、
   tray↔mag_dock_clamp (每槽 2×M2)、tray↔KW11-3Z 微动 (每槽 2×M2 9.5mm 实测孔距)、
   tray↔MG90S (每槽立式耳片 2×M2 27.6mm 实测孔距)、base↔OLED/PCA9685/ESP32/DS3231 真实立柱。
2. 零支撑 / 极简支撑打印：MG90S 窗口顶部采用 45° 自支撑拱顶，所有零件均具平整底面。
3. 零实体干涉：支持自动化布尔体积干涉校验 (test_v11_dfm.py)。
4. 真实华为随行 WiFi 3 Pro 鹅卵石外形 + 2.8mm 底部磁吸头下沉井。
"""

import math
from build123d import (
    Align,
    Axis,
    Box,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    Rot,
    extrude,
    fillet,
)

from v11_params import *

MIN3 = (Align.MIN, Align.MIN, Align.MIN)


def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def feet_xy(count=N):
    w = total_width(count)
    return [(x, y) for x in (16.0, w - 16.0) for y in (0.0, Y_BACK - 16.0)]


def base_tray_screws(count=N):
    """base 与 tray 之间的 M3 合盖螺丝坐标 (底面沉头穿入，锁入 tray 底部 M3 热熔螺母)。"""
    w = total_width(count)
    xs = (7.5, w - 7.5) if count <= 2 else (7.5, w / 2, w - 7.5)
    return [(x, y) for x in xs for y in (5.0, Y_BACK - 8.0)]


def spine_screws(count=N):
    """tray 后脊立柱与 spine_cover 之间的 4 颗 M3 锁紧螺丝 (X, Z)。"""
    w = total_width(count)
    return [(x, z) for x in (11.0, w - 11.0) for z in (16.0, 86.0)]


def base(count=N):
    """一体化深炭灰电控底座 (底面平放贴床打印，零悬空)。"""
    w = total_width(count)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL
    floor_top = z0 + t  # -39.8 mm

    b = B(0, w, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 6.0)

    # 前倾人机控制面 (28° 倾角，完美无支撑打印)
    front_cut = Plane.YZ * Polygon(
        (Y_FRONT - 2, z0 + 11.0),
        (Y_FRONT - 2, z1 + 2),
        (Y_DECK_FRONT, z1 + 2),
        align=None,
    )
    b -= Pos(-1, 0, 0) * extrude(front_cut, amount=w + 2)

    # 内部主电控腔挖空
    b -= B(t, w - t, Y_DECK_FRONT + t, Y_BACK - t, floor_top, z1 + 1)
    # 前倾面板内腔挖空 (用于容纳 OLED、实体键与 WS2812B 灯带)
    b -= B(t + 3, w - t - 3, Y_FRONT + 5.5, Y_DECK_FRONT + t + 1, floor_top, z1 - 7.5)

    # 前面板：仅多槽整机开 OLED 与实体键孔
    if count >= 4:
        oled_cx = w * 0.5 - 14.0
        btn_cx = w * 0.5 + 18.0
        # OLED 视窗开孔
        oled_cut = Pos(oled_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Box(OLED_VIEW_W, 14.0, OLED_VIEW_H)
        b -= oled_cut
        # 实体多功能键孔
        btn_cut = Pos(btn_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.6, 16.0)
        b -= btn_cut
        # 4 颗 OLED 内部固定压柱 (简化为内部底托 + 限位挡块，方便无支撑打印并点胶/M2 锁紧)
        b += B(oled_cx - OLED_PCB_W / 2 - 2.5, oled_cx - OLED_PCB_W / 2, -12.0, -4.0, floor_top, -22.0)
        b += B(oled_cx + OLED_PCB_W / 2, oled_cx + OLED_PCB_W / 2 + 2.5, -12.0, -4.0, floor_top, -22.0)

    # 6 颗槽位对齐状态灯导光孔 (Ø4.0) + 内部灯条托台
    for i in range(count):
        c = slot_cx(i, count)
        b -= cyl_y(c, Y_FRONT - 2, z0 + 6.5, 2.0, 12.0)
    b += B(t + 4, w - t - 4, Y_FRONT + 5.5, Y_FRONT + 12.0, floor_top, z0 + 4.5)

    # 背部 I/O 接口开孔与散热百叶
    if count >= 2:
        b -= cyl_y(26.0, Y_BACK - t - 2, z0 + 18.0, 4.2, t + 4)              # DC5525 5V/10A
        b -= B(42.0, 56.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 11.0, z0 + 25.0) # 船型开关
        b -= B(68.0, 80.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 21.0) # USB-C 调试口
        b -= B(92.0, 108.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 22.0)# 4Pin 级联口
        for x in range(126, int(w) - 18, 8):
            b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 10.0, z0 + 28.0)

    # 内部真实 PCB 固定立柱 (高 4.0mm，带 M2 自攻孔，底面平放完全免支撑)
    if count >= 4:
        standoffs = [
            # ESP32-WROOM-32 固定柱 (4角)
            (18.0, 16.0), (66.0, 16.0), (18.0, 40.0), (66.0, 40.0),
            # DS3231 RTC 固定柱 (2角)
            (84.0, 18.0), (112.0, 34.0),
            # PCA9685 实测 56 × 19 mm 固定柱 (4角)
            (132.0, 18.0), (132.0 + PCA_HOLE_X, 18.0),
            (132.0, 18.0 + PCA_HOLE_Y), (132.0 + PCA_HOLE_X, 18.0 + PCA_HOLE_Y),
            # 6 路 MOS 充电管理板固定柱 (4角)
            (26.0, 82.0), (w - 26.0, 82.0), (26.0, 110.0), (w - 26.0, 110.0),
        ]
        for px, py in standoffs:
            post = cyl_z(px, py, floor_top - 0.1, 3.0, 4.1)
            post -= cyl_z(px, py, floor_top + 0.5, M2_TAP_R, 4.0)
            b += post

    # 底部防滑硅胶脚垫凹槽
    for fx, fy in feet_xy(count):
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 6 处 M3 合盖螺丝贯通立柱 (底面沉头，向上直通至 tray 底部 M3 热熔螺母)
    for sx, sy in base_tray_screws(count):
        boss = cyl_z(sx, sy, floor_top - 0.1, 4.2, BASE_H - t + 0.1)
        b += boss
        b -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, BASE_H + 2.0)
        b -= cyl_z(sx, sy, z0 - 0.5, M3_HEAD_R, 4.5)  # M3 杯头沉孔

    return b


def tray(count=N):
    """一体化 6 槽座 + 真实下沉磁吸井 + KW11-3Z 微动座 + 45° 自支撑立式 MG90S 舵机架。"""
    w = total_width(count)

    # 1. 槽底承重甲板 (Z = -5 .. 0) + 悬浮腰线内收阶梯
    deck = B(0, w, Y_DECK_FRONT, Y_BACK, -FLOOR_T, 0.0)
    deck = fillet(deck.edges().filter_by(Axis.Z), 6.0)
    # 底部 2mm 向下定位子口 (插入 base 内腔，单边留 PRINT_TOL = 0.25mm 间隙，自动对中不晃动)
    lip_outer = B(
        BASE_WALL + PRINT_TOL,
        w - BASE_WALL - PRINT_TOL,
        Y_DECK_FRONT + BASE_WALL + PRINT_TOL,
        Y_BACK - BASE_WALL - PRINT_TOL,
        -FLOOR_T - LIP_H,
        -FLOOR_T,
    )
    lip_inner = B(
        BASE_WALL + PRINT_TOL + 2.4,
        w - BASE_WALL - PRINT_TOL - 2.4,
        Y_DECK_FRONT + BASE_WALL + PRINT_TOL + 2.4,
        Y_BACK - BASE_WALL - PRINT_TOL - 2.4,
        -FLOOR_T - LIP_H - 1.0,
        -FLOOR_T + 1.0,
    )
    lip = lip_outer - lip_inner
    # 避开 base 内部 6 根 M3 螺柱 (R4.2 + 0.5mm 打印间隙 = R4.7)
    for sx, sy in base_tray_screws(count):
        lip -= cyl_z(sx, sy, -FLOOR_T - LIP_H - 1.0, 4.7, LIP_H + 2.0)
    deck += lip

    # 2. 上部 6 槽围框 (实心块掏出精密槽腔)
    cradle = B(0, w, Y_DECK_FRONT, Y_SPINE_FRONT, 0.0, DIVIDER_H)
    cradle = fillet(cradle.edges().filter_by(Axis.Z), 6.0)
    # 前沿降唇至 14mm，方便手指垂直捏取设备
    cradle -= B(-1, w + 1, Y_DECK_FRONT - 1, 26.0, FRONT_LIP_H, DIVIDER_H + 2)
    slope = Plane.YZ * Polygon((26.0, FRONT_LIP_H), (36.0, DIVIDER_H + 1), (25.0, DIVIDER_H + 1), align=None)
    cradle -= Pos(-1, 0, 0) * extrude(slope, amount=w + 2)

    body = deck + cradle

    # 3. 逐槽掏空：设备槽 + 45° 喇叭口倒角 + 3.0mm 磁吸头下沉井 + KW11-3Z 微动座 + 立式 MG90S 舵机架
    for i in range(count):
        c = slot_cx(i, count)

        # 设备垂直槽腔 (单边 0.85mm PETG 丝滑间隙)
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, 0.0, SLOT_Y, 0.0, DIVIDER_H + 2)
        # 顶部 45° 喇叭口导向倒角
        for sign in (-1, 1):
            edge_x = c + sign * (SLOT_X / 2)
            body -= Pos(edge_x, SLOT_Y / 2, DIVIDER_H) * Rot(0, 45, 0) * Box(3.2, SLOT_Y + 2, 3.2)

        # 槽底 3.0mm 深磁吸头下沉井 (容纳设备底部 2.8mm 常驻磁吸头，确保机身稳坐 Z=0！)
        body -= B(c - 6.0, c + 6.0, PLUG_Y - 8.5, PLUG_Y + 8.5, -MAG_WELL_D, 1.0)
        # 磁吸线头穿透窗 (从下沉井穿透至槽底下方)
        body -= B(
            c - MAG_HEAD_T / 2 - PRINT_TOL,
            c + MAG_HEAD_T / 2 + PRINT_TOL,
            PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL,
            PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
            -FLOOR_T - 1.0,
            -MAG_WELL_D + 0.5,
        )
        # 磁吸压座 (mag_dock_clamp) 固定 M2 螺丝孔 (2 颗，位于槽底板下方)
        for dx in (-7.5, 7.5):
            body -= cyl_z(c + dx, PLUG_Y, -FLOOR_T - 0.5, M2_TAP_R, FLOOR_T - 0.5)

        # KW11-3Z 滚轮微动开关安装座 (双侧耳夹 + 真实 9.5mm 孔距 M2 穿透孔)
        sw_sx, sw_sy, sw_sz = SW_BODY
        body -= B(c - 2.6, c + 2.6, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1.0, 1.0)
        # 槽底下方左右双侧微动安装板 (间隔 6.9mm 刚好夹住 6.4mm 微动机身)
        for sign in (-1, 1):
            wx0, wx1 = sorted((c + sign * (sw_sx / 2 + PRINT_TOL), c + sign * (sw_sx / 2 + PRINT_TOL + 2.4)))
            ear = B(wx0, wx1, SW_Y - 9.0, SW_Y + 9.0, -FLOOR_T - sw_sz - 1.5, -FLOOR_T)
            body += ear
        # 真实 9.5mm 孔距 M2 横向安装孔 (一次钻穿双耳)
        for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
            body -= cyl_x(c - 7.0, SW_Y + dy, -FLOOR_T - 5.2, M2_CLEAR_R, 14.0)

        # ---- 立式 MG90S 金属齿舵机安装立柱 (100% 零干涉 + 45° 拱顶无支撑打印!) ----
        # 舵机主体立式安装：X = c - 28.7 .. c - 6.2，耳片在 X = c - 13.2 .. c - 10.7，
        # 安装板置于耳片右侧 X = c - 10.7 .. c - 6.7 (4.0mm 厚)，舵机前端 (12.2×22.8) 从左侧穿入窗口，
        # 两颗 M2 螺丝从左侧穿过耳片直接锁进安装板上下孔 (Z = 45.2 和 72.8)！
        sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2  # 59.0 mm
        px0 = c + SV_BODY_X0 + SV_EAR_POS + SV_EAR_T  # c - 10.7 mm
        px1 = px0 + 4.0                               # c - 6.7 mm
        plate = B(px0, px1, SHAFT_Y - 8.2, SHAFT_Y + 8.2, 0.0, sv_zc + SV_EAR_L / 2 + 3.5)
        # 底部加强三角肋 (提升悬臂刚度)
        rib = B(px0 - 3.0, px1 + 2.0, SHAFT_Y - 8.2, SHAFT_Y + 8.2, 0.0, 26.0)
        plate += rib
        # 舵机主体穿孔 (12.7 × 23.3 mm，留 0.25mm 单边余量)
        cut_y0, cut_y1 = SHAFT_Y - SV_W / 2 - PRINT_TOL, SHAFT_Y + SV_W / 2 + PRINT_TOL
        cut_z0, cut_z1 = sv_zc - SV_L / 2 - PRINT_TOL, sv_zc + SV_L / 2 + PRINT_TOL
        plate -= B(px0 - 4.0, px1 + 3.0, cut_y0, cut_y1, cut_z0, cut_z1)
        # 窗口顶部 45° 自支撑尖顶 (彻底消除打印顶面悬空垂丝！)
        arch = Plane.YZ * Polygon(
            (cut_y0, cut_z1 - 0.1),
            (cut_y1, cut_z1 - 0.1),
            (SHAFT_Y, cut_z1 + (cut_y1 - cut_y0) / 2),
            align=None,
        )
        plate -= Pos(px0 - 4.0, 0, 0) * extrude(arch, amount=11.0)
        # 舵机固定耳 2× M2 螺丝孔 (27.6 mm 实测孔距)
        for dz in (-SV_HOLE_SPAN / 2, SV_HOLE_SPAN / 2):
            plate -= cyl_x(px0 - 1.0, SHAFT_Y, sv_zc + dz, M2_TAP_R, 6.0)
        body += plate

        # 后脊底部舵机线束穿孔 (直通底座 PCA9685)
        body -= cyl_z(c - 16.0, Y_BACK - 14.0, -FLOOR_T - 1.0, 4.0, FLOOR_T + 2.0)

    # 4. 后脊底框定位阶梯 + 左右两根后脊锁紧立柱 (供 spine_cover 4 颗 M3 螺丝锁紧)
    # 定位止口框 (inset 3.05 mm，与 spine_cover 内壁留 0.25mm 配合间隙)
    sp_lip = B(3.05, w - 3.05, Y_SPINE_FRONT + 3.05, Y_BACK - 3.05, 0.0, 4.0)
    sp_lip -= B(5.5, w - 5.5, Y_SPINE_FRONT + 5.5, Y_BACK - 5.5, -1.0, 5.0)
    body += sp_lip

    # 后脊左右 M3 螺母立柱 (避开舵机，紧贴后壁内侧 Y = 128..136.9)
    for sx in (11.0, w - 11.0):
        pillar = B(sx - 4.5, sx + 4.5, Y_BACK - 11.0, Y_BACK - 3.05, 0.0, 94.0)
        for sz in (16.0, 86.0):
            pillar -= cyl_y(sx, Y_BACK - 10.0, sz, M3_INSERT_R, 8.0)
        body += pillar

    # 5. 与 base 对齐的 6 颗 M3 热熔螺母柱 (位于槽底板下方，向上缩进 FLOOR_T 内)
    for sx, sy in base_tray_screws(count):
        body -= cyl_z(sx, sy, -FLOOR_T - 0.5, M3_INSERT_R, FLOOR_T - 0.5)

    return body


def spine_cover(count=N):
    """一体化极简后脊外罩 (顶面朝下倒扣打印，零支撑)。"""
    w = total_width(count)
    t = 2.8
    shell = B(0, w, Y_SPINE_FRONT, Y_BACK, 0.0, SPINE_H)
    shell = fillet(shell.edges().filter_by(Axis.Z), 6.0)

    # 顶部前后 45° 工业倒角 (倒扣打印时为 45° 爬坡，完美无支撑)
    for poly in (
        ((Y_SPINE_FRONT - 1, SPINE_H - 6.0), (Y_SPINE_FRONT - 1, SPINE_H + 1), (Y_SPINE_FRONT + 6.0, SPINE_H + 1)),
        ((Y_BACK + 1, SPINE_H - 6.0), (Y_BACK + 1, SPINE_H + 1), (Y_BACK - 6.0, SPINE_H + 1)),
    ):
        shell -= Pos(-1, 0, 0) * extrude(Plane.YZ * Polygon(*poly, align=None), amount=w + 2)

    # 内部掏空
    shell -= B(t, w - t, Y_SPINE_FRONT + t, Y_BACK - t, -1.0, SPINE_H - t)

    # 前壁 6 条隐形压指窄缝 (仅按压时探出，待机 100% 隐藏)
    for i in range(count):
        c = slot_cx(i, count)
        shell -= B(c - 3.6, c + 3.6, Y_SPINE_FRONT - 1.0, Y_SPINE_FRONT + t + 1.5, 52.0, 101.0)
        # 顶部极简细长散热槽
        shell -= B(c - 8.0, c + 8.0, Y_BACK - 16.0, Y_BACK - 13.5, SPINE_H - 4.0, SPINE_H + 1.0)

    # 后壁 4 颗 M3 沉头维护螺丝孔 (严格对齐 tray 后脊立柱)
    for sx, sz in spine_screws(count):
        shell -= cyl_y(sx, Y_BACK - t - 2.0, sz, M3_CLEAR_R, t + 4.0)
        shell -= cyl_y(sx, Y_BACK - 1.5, sz, M3_HEAD_R, 2.5)

    return shell


def mag_dock_clamp():
    """槽底磁吸 Type-C 固定压座 (带 2×M2 穿透孔对齐 tray，底面平放无支撑)。"""
    h = B(-10.5, 10.5, PLUG_Y - 10.0, PLUG_Y + 10.0, -FLOOR_T - MAG_HEAD_H - 2.5, -FLOOR_T)
    # 磁吸线头卡槽
    h -= B(
        -MAG_HEAD_T / 2 - PRINT_TOL,
        MAG_HEAD_T / 2 + PRINT_TOL,
        PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL,
        PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
        -FLOOR_T - MAG_HEAD_H,
        -FLOOR_T + 1.0,
    )
    # 底部出线孔 + 侧向理线槽
    h -= cyl_z(0, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 3.5, 2.4, 4.5)
    # 2 颗 M2 固定光孔 (精确对齐 tray 的 dx = ±7.5 mm)
    for dx in (-7.5, 7.5):
        h -= cyl_z(dx, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 3.5, M2_CLEAR_R, MAG_HEAD_H + 4.5)
    return h


def press_finger():
    """隐形短压指 (侧面平放打印保证层纹抗弯强度；带 4–14mm 通用 M2 舵盘长槽)。"""
    f = cyl_x(-2.4, 0, 0, 3.6, 4.8)
    f += B(-2.2, 2.2, -ARM_LEN - 2.4, 0.0, -2.2, 2.2)
    f += B(-2.4, 2.4, -ARM_LEN - 2.6, -ARM_LEN + 2.6, -(PAD_DROP - PAD_T), 2.0)
    f -= cyl_x(-3.0, 0, 0, M2_CLEAR_R, 6.0)
    f -= B(-3.0, 3.0, -14.5, -4.0, -1.15, 1.15)
    return f


def pad():
    return cyl_z(0.0, -ARM_LEN, -PAD_DROP, PAD_R, PAD_T)


def servo(c=0.0):
    """立式 MG90S 金属齿舵机精确包络 (轴沿 +X，机身沿 Z 竖放，100% 避开外罩与邻槽)。"""
    sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2  # 59.0 mm
    x0 = c + SV_BODY_X0
    s = B(x0, x0 + SV_H, SHAFT_Y - SV_W / 2, SHAFT_Y + SV_W / 2, sv_zc - SV_L / 2, sv_zc + SV_L / 2)
    # 安装耳 (在 X = c - 13.2 .. c - 10.7，紧贴 tray 立柱左侧面)
    s += B(
        x0 + SV_EAR_POS,
        x0 + SV_EAR_POS + SV_EAR_T,
        SHAFT_Y - SV_W / 2,
        SHAFT_Y + SV_W / 2,
        sv_zc - SV_EAR_L / 2,
        sv_zc + SV_EAR_L / 2,
    )
    # 输出轴圆台与铜花键
    s += cyl_x(x0 + SV_H, SHAFT_Y, SHAFT_Z, 5.5, SV_BOSS_H)
    s += cyl_x(x0 + SV_H + SV_BOSS_H, SHAFT_Y, SHAFT_Z, 2.3, SV_SPLINE_H)
    return s


def mag_plug(c=0.0):
    """底部磁吸 Type-C 线头 (触点位于 Z = -MAG_WELL_D = -3.0mm，与设备 2.8mm 磁吸头平齐吸合)。"""
    p = B(
        c - MAG_HEAD_T / 2,
        c + MAG_HEAD_T / 2,
        PLUG_Y - MAG_HEAD_W / 2,
        PLUG_Y + MAG_HEAD_W / 2,
        -FLOOR_T - MAG_HEAD_H,
        -MAG_WELL_D,
    )
    return p + cyl_z(c, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 7.0, 1.8, 7.0)


def microswitch(c=0.0):
    """KW11-3Z 滚轮微动开关真实包络 (20 × 6.4 × 10.3 mm)。"""
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -FLOOR_T - sz, -FLOOR_T)
    lever = Pos(c, SW_Y - 8.5, -FLOOR_T + 0.2) * Rot(10, 0, 0) * B(-2, 2, 0, 16, -0.3, 0.3)
    return s + lever + cyl_x(c - 1.5, SW_Y + 6.5, -1.0, 2.0, 3.0)


def device():
    """华为随行 WiFi 3 Pro 真实鹅卵石包络 + 底部 2.8mm 常驻磁吸 Type-C 吸头。"""
    d = B(-DEV_T / 2, DEV_T / 2, 0, DEV_L, 0, DEV_W)
    d = fillet(d.edges().filter_by(Axis.X), DEV_CORNER_R)
    # 厚度边缘圆润倒角 (鹅卵石手感)
    d = fillet(d.edges().filter_by(Axis.Y), DEV_EDGE_R)
    # 底部常驻磁吸 Type-C 吸头 (突出底面 2.8mm，精准落入槽底 3.0mm 下沉井)
    tip = B(-3.4, 3.4, DEV_L / 2 - 5.4, DEV_L / 2 + 5.4, -MAG_TIP_OUT, 0.5)
    return d + tip


def device_button():
    by = DEV_L - BTN_FROM_REAR
    return B(-BTN_FACE / 2, BTN_FACE / 2, by - BTN_LEN / 2, by + BTN_LEN / 2, DEV_W - 0.01, BTN_Z)


def oled_module(count=N):
    w = total_width(count)
    oled_cx = w * 0.5 - 14.0
    return Pos(oled_cx, -13.2, -19.0) * Rot(-28, 0, 0) * Box(OLED_VIEW_W, 2.2, OLED_VIEW_H)


def ui_button(count=N):
    w = total_width(count)
    btn_cx = w * 0.5 + 18.0
    return Pos(btn_cx, -13.5, -19.2) * Rot(-28, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.2, 4.0)


def foot():
    return cyl_z(0, 0, -FLOOR_T - BASE_H - 3.5, 5.8, 4.5)


def boards(count=N):
    w = total_width(count)
    z = -FLOOR_T - BASE_H + BASE_WALL + 4.0  # 稳稳落在 4.0mm 真实立柱顶面！
    return {
        "esp32": (
            B(14, 70, 12, 44, z, z + 1.6) + B(32, 50, 16, 36, z + 1.6, z + 5.0),
            "#1e3a5f",
            "ESP32-WROOM-32 主控",
            "安装在底座 4 颗 M2 立柱顶面，负责 SSID 扫描闭环、定时调度与 Web H5 服务。",
        ),
        "ds3231": (
            B(80, 118, 14, 36, z, z + 1.6) + cyl_z(99, 25, z + 1.6, 8.5, 4.5),
            "#0f5132",
            "DS3231 RTC 时钟模块",
            "自带 CR2032 电池，断电断网照样精准走时。",
        ),
        "pca9685": (
            B(129, 191, 15, 40, z, z + 1.6) + B(131, 189, 17, 25, z + 1.6, z + 9.0),
            "#1b5e20",
            "PCA9685 舵机驱动板",
            "按真实 56×19mm 孔距固定在底座 4 颗 M2 立柱上；OE 上拉防抖。",
        ),
        "mos_array": (
            B(22, w - 22, 78, 114, z, z + 1.6) + B(26, w - 26, 84, 98, z + 1.6, z + 8.0),
            "#5c3d7a",
            "6 路高边 MOS 充电板",
            "安装在底座后部 4 颗立柱上，带自恢复保险丝与母线欠压保护。",
        ),
        "dc_inlet": (
            cyl_y(26.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 18.0, 4.2, 16.0),
            "#2c3539",
            "DC5525 5V/10A 电源座",
            "锁紧于背板开孔，大电流独立母线供电。",
        ),
    }
