"""WifiRack v6.0 终极定型版核心 CAD 模型：
1. charcoal_frame_v6()   : 左侧全高打通无缝 L 型深炭灰主框架 (249.5×137×176 mm, 一体集成电控仓 + 电源舱 + 隔热冷风道 + 风扇/微动平台!)
2. side_door_full_v6()   : 一整块全高纯平无横缝左侧快拆门板 (137×176×4.5 mm, 平贴 PEI 0 支撑!)
3. psu_bottom_tray_v6()  : 底部平放 0 支撑电源快拆托盘 (装好 LRS-100-5 调压后 6×M3 齐平锁入!)
4. slots_body_v6()       : 纯白 6 槽一体整壳 Unibody + 6 套路线 A (mag_latch_test v2.0) 法向退磁机构腔!
5. front_panel_v6()      : 纯平内嵌前板 (6× 路线 A TPU 压柄竖槽 + 12× 钢导杆前盲孔 + 6× 弹簧座 + 6×M3 沉头!)
6. back_cover_v6()       : 纯平内嵌后板 (纯 2 Hub + AX900 + Type-C + 6×M3 沉头!)
7. servo_rail_v6()       : 抬高至 Z=45.3 的刀片式 6 舵机横梁 + 抬高滑块 clamp_slider_v6()
8. 路线 A 6 槽全套机构件 : mag_carriage_v6, cam_plate_L_v6, cam_plate_R_v6, press_bar_center_v6, seesaw_chook_v6, tpu_tab_sleeve_v6 + 金属五金参考体
"""
import math
import numpy as np
from build123d import *  # noqa: F401, F403
import v41_model as M
from v41_model import (
    B,
    _asym_slot_profile as asym_slot_profile,
    _slot_clamp_pocket,
    _stadium_xz,
    _teardrop_pocket_z,
    _union_all,
    cone_x,
    cone_y,
    cone_z,
    cyl_x,
    cyl_y,
    cyl_z,
    extrude_x,
    extrude_y,
    rbox_x,
    rbox_y,
    rbox_z,
)
from v6_params import *  # noqa: F401, F403


def _stadium_yz(y0, z0, y1, z1, r, x0, x1):
    dy, dz = y1 - y0, z1 - z0
    L = math.hypot(dy, dz)
    ny, nz = -dz / L, dy / L
    a0 = math.atan2(nz, ny)
    pts = []
    for i in range(15):
        a = a0 + math.pi * (i / 14.0)
        pts.append((y0 + r * math.cos(a), z0 + r * math.sin(a)))
    for i in range(15):
        a = a0 + math.pi + math.pi * (i / 14.0)
        pts.append((y1 + r * math.cos(a), z1 + r * math.sin(a)))
    return extrude_x(x0, x1, pts)


def _tube_along_points(pts, radius):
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
    return _union_all(parts)


def _scoop_tray_cut_v6():
    z_floor = MAG_TRAY_FLOOR_Z + V6_TOP_SHIFT
    z_track = MAG_TRACK_FLOOR_Z + V6_TOP_SHIFT
    bowl = rbox_z(
        V6_MAG_TRAY_CX - MAG_TRAY_HALF_W,
        V6_MAG_TRAY_CX + MAG_TRAY_HALF_W,
        MAG_TRAY_Y0,
        MAG_TRAY_Y1,
        z_floor,
        z_track + 0.6,
        6.0,
    )
    bot_edges = [e for e in bowl.edges() if abs(e.center().Z - z_floor) < 0.05]
    return fillet(bot_edges, 6.0)


# ======================== 1. 一体 L 型深炭灰主框架 (左侧全高打通 + 无缝底舱 + 单一 C14 总开关!) ========================
def charcoal_frame_v6():
    """249.5 × 137.0 × 176.0 mm，一体成型零外部横缝（内腔顶壁自动树状支撑，所有可见外立面 0 支撑痕迹！）。"""
    # 1) 外轮廓 L 型实体：左侧全高塔 (X=4.5..44.5, Z=-64..112) + 右下无缝底座 (X=44.0..254, Z=-64..0)
    tower = B(V6_SIDE_DOOR_T, V6_SIDE_W, V6_Y_FRONT, V6_Y_BACK, V6_PSU_Z0, V6_BODY_TOP_Z)
    plinth = B(V6_SIDE_W - 0.5, V6_W, V6_Y_FRONT, V6_Y_BACK, V6_PSU_Z0, V6_SPLIT_Z)
    s = tower + plinth

    # 统一外棱 45° 工业倒角 (右外竖角 C3.0 + 左塔顶棱 C1.5 + 底棱 C1.5!)
    right_z = [e for e in s.edges().filter_by(Axis.Z) if e.center().X > V6_W - 0.2]
    s = chamfer(right_z, CHAMFER_CORNER)
    top_l = [e for e in s.edges().filter_by(Axis.X) if abs(e.center().Z - V6_BODY_TOP_Z) < 0.02]
    s = chamfer(top_l, CHAMFER_TOP)
    bot_e = [e for e in s.edges() if abs(e.center().Z - V6_PSU_Z0) < 0.02 and e.center().X > V6_SIDE_DOOR_T + 0.1]
    s = chamfer(bot_e, CHAMFER_BOT)

    # 2) 【全高打通左侧电控仓】：Z = -60.5 .. +108.8 一通到底，拆下全高左侧门一览无余、接线空间翻倍！
    s -= rbox_x(
        V6_SIDE_DOOR_T - 1.0, V6_SIDE_W - 3.2,
        V6_Y_FRONT + 3.2, V6_Y_BACK - 3.2,
        V6_TRAY_TOP, V6_BODY_TOP_Z - 3.2,
        2.0,
    )

    # 3) 左侧塔顶面：0.96" OLED + PBS-110 按钮 + 1B 磁吸推拉吸头仓 (同步上移至 Z=112.0!)
    z_top = V6_BODY_TOP_Z
    ox0, ox1 = V6_OLED_CX - OLED_PCB_H / 2 - 2.2, V6_OLED_CX + OLED_PCB_H / 2 + 2.2
    oy0, oy1 = V6_OLED_CY - OLED_PCB_W / 2 - 2.2, V6_OLED_CY + OLED_PCB_W / 2 + 2.2
    s += B(ox0, ox1, oy0, oy1, z_top - 5.4, z_top - 3.0)
    s -= B(V6_OLED_CX - OLED_PCB_H / 2, V6_OLED_CX + OLED_PCB_H / 2, V6_OLED_CY - OLED_PCB_W / 2, V6_OLED_CY + OLED_PCB_W / 2, z_top - 5.6, z_top - 1.6)
    s -= B(V6_OLED_CX - OLED_VIEW_H / 2, V6_OLED_CX + OLED_VIEW_H / 2, V6_OLED_CY - OLED_VIEW_W / 2, V6_OLED_CY + OLED_VIEW_W / 2, z_top - 2.2, z_top + 2.0)
    s -= extrude(Pos(V6_OLED_CX, V6_OLED_CY, z_top - 0.6) * RectangleRounded(OLED_VIEW_H, OLED_VIEW_W, 0.4), amount=0.8, taper=-45)
    for ox in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
        for oy in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
            oboss = cyl_z(V6_OLED_CX + ox, V6_OLED_CY + oy, z_top - 3.9, 1.85, 2.5)
            oboss -= cyl_z(V6_OLED_CX + ox, V6_OLED_CY + oy, z_top - 4.1, M2_TAP_R, 2.8)
            s += oboss

    s -= cyl_z(V6_BTN_UI_CX, V6_BTN_UI_CY, z_top - 5.0, 3.6, 7.0)
    s -= cone_z(V6_BTN_UI_CX, V6_BTN_UI_CY, z_top - 0.5, 3.6, 4.3, 0.7)

    # 1B 纯磁吸推拉仓 (Z 上移 V6_TOP_SHIFT=+19.5mm)
    z_tr_fl = MAG_TRACK_FLOOR_Z + V6_TOP_SHIFT
    z_lid_bot = MAG_LID_Z_BOT + V6_TOP_SHIFT
    z_mag_top = z_tr_fl - MAG_DECK_SKIN
    z_mag_bot = z_mag_top - MAG_POCKET_DEPTH
    z_tray_mag_top = (MAG_TRAY_FLOOR_Z + V6_TOP_SHIFT) - MAG_DECK_SKIN
    z_tray_bot = z_tray_mag_top - MAG_POCKET_DEPTH

    s += B(V6_SIDE_DOOR_T, V6_SIDE_W - 3.1, MAG_TRAY_Y1 - 0.4, V6_Y_BACK - 3.0, z_mag_bot, z_top - 3.0)
    s += B(V6_SIDE_DOOR_T, V6_SIDE_W - 3.1, MAG_TRAY_Y0 - 1.4, MAG_TRAY_Y1 + 0.4, z_tray_bot, z_top - 3.0)
    track_pts = [
        (V6_SIDE_DOOR_T - 0.5, z_tr_fl),
        (V6_MAG_TRAY_CX + MAG_TRACK_BOT_HALF, z_tr_fl),
        (V6_MAG_TRAY_CX + MAG_TRACK_BOT_HALF, z_lid_bot),
        (V6_MAG_TRAY_CX + MAG_TRACK_TOP_HALF, z_lid_bot + MAG_DOVETAIL_H),
        (V6_MAG_TRAY_CX + MAG_TRACK_TOP_HALF, z_top + 1.0),
        (V6_SIDE_DOOR_T - 0.5, z_top + 1.0),
    ]
    s -= extrude_y(MAG_TRAY_Y0, MAG_TRACK_Y1, track_pts)
    s -= _scoop_tray_cut_v6()
    for my in (MAG_CLOSE_Y, MAG_BARRIER_Y, MAG_OPEN_Y):
        for mx in (V6_MAG_TRAY_CX - 7.5, V6_MAG_TRAY_CX + 7.5):
            s -= _teardrop_pocket_z(mx, my, z_mag_bot - 0.4, z_mag_top, MAG_POCKET_R)
    s -= _teardrop_pocket_z(V6_MAG_TRAY_CX, MAG_TRAY_MAG_Y, z_tray_bot - 0.4, z_tray_mag_top, MAG_POCKET_R)

    # 4) 左侧塔极简背板 (仅保留 ESP32 刷机窗 + 上排散热百叶；彻底消除旧 XT60 与旧冗余开关!)
    s -= rbox_y(29.5, 39.5, V6_Y_BACK - 5.0, V6_Y_BACK + 2.0, 30.0, 44.0, 1.5)
    for z in (66.0, 72.0, 78.0, 84.0, 90.0):
        s -= rbox_y(13.0, 35.0, V6_Y_BACK - 5.0, V6_Y_BACK + 2.0, z, z + 2.8, 1.35)

    # 5) 左侧塔右内壁 (X=41.3..44.5) 四处大过线走廊 + 全部 PCB 立柱 (带 45° 底部斜撑)
    # 5a) 底部 5.2V 16AWG 低压过线拱窗 (Y=18..36, Z=-58..-42 -> 直连电源输出端，彻底远离后中 220V!)
    s -= rbox_x(V6_SIDE_W - 4.0, V6_SIDE_W + 1.0, V6_PWR_ARCH_Y0, V6_PWR_ARCH_Y1, V6_PWR_ARCH_Z0, V6_PWR_ARCH_Z1, 3.0)
    # 5b) 中部风扇 & 6 微动汇聚窗 (Y=38..54, Z=-12..-2)
    s -= rbox_x(V6_SIDE_W - 4.0, V6_SIDE_W + 1.0, 38.0, 54.0, -12.0, -2.0, 2.0)
    # 5c) 上前磁吸线 & HL12C 按钮走线窗 (Y=-24..-17, Z=12..86)
    s -= rbox_x(V6_SIDE_W - 4.0, V6_SIDE_W + 1.0, -24.0, -17.0, 12.0, 86.0, 2.0)
    # 5d) 上后舵机排线走廊窗 (Y=66..94, Z=82..98)
    s -= rbox_x(V6_SIDE_W - 4.0, V6_SIDE_W + 1.0, 66.0, 94.0, 82.0, 98.0, 2.0)
    # 上部隐藏 M3 连接孔 (锁入 6 槽纯白主体左壁!)
    for jy, jz in ((12.0, 86.0), (96.0, 96.0)):
        s -= cyl_x(V6_SIDE_W - 4.0, jy, jz, M3_CLEAR_R, 5.0)

    # 全高左侧门 6 颗 M3 热熔螺母座 (上 2 + 中 2 + 下 2)
    for sy, sz in V6_SIDE_DOOR_SCREWS:
        is_front = sy < (V6_Y_FRONT + V6_Y_BACK) / 2
        y0 = V6_Y_FRONT + 3.0 if is_front else sy - 4.2
        y1 = sy + 4.2 if is_front else V6_Y_BACK - 3.0
        boss = B(V6_SIDE_DOOR_T, V6_SIDE_DOOR_T + 8.0, y0, y1, sz - 4.2, sz + 4.2)
        boss -= cyl_x(V6_SIDE_DOOR_T - 0.5, sy, sz, M3_INSERT_R, 8.0)
        boss -= cone_x(V6_SIDE_DOOR_T - 0.2, sy, sz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)
        s += boss

    # 内部 PCB 固定立柱 (上区 + 打通后的下区 MCP23017 & DS3231!)
    x_w = V6_SIDE_W - 3.2  # 41.3
    for py, pz in (
        # 6× LR7843 后排 (Z = 14..47 -> 孔 Z = 44.5)
        (-6.0, 44.5), (2.0, 44.5), (11.5, 44.5), (19.5, 44.5), (29.0, 44.5), (37.0, 44.5),
        # PCA9685 (Z = 59..84 -> 孔 Z = 62, 81)
        (47.0, 62.0), (101.0, 62.0), (47.0, 81.0), (101.0, 81.0),
        # 2× INA3221 (Z = 55..93 -> 3 孔 L 型)
        (17.0, 58.0), (-1.2, 58.0), (-1.2, 90.0),
        # MCP23017 (移入打通后的左前下区 Y=-19..7, Z=-32.5..-11.5!)
        (-16.5, -30.0), (4.5, -30.0), (-16.5, -14.0), (4.5, -14.0),
        # DS3231 (移至中下区后墙 Y=65..103, Z=-20..+1!)
        (71.0, -17.0), (96.5, -17.0), (71.0, 0.5), (96.5, 0.5),
    ):
        post = cyl_x(x_w - 3.5, py, pz, 2.4, 3.6)
        post -= cyl_x(x_w - 4.0, py, pz, M2_TAP_R, 4.0)
        s += post
    # ESP32 6mm 增高立柱 (对齐背板刷机窗 Z=30..44!)
    for py, pz in ((55.5, 25.5), (101.9, 25.5), (55.5, 48.8), (101.9, 48.8)):
        epost = cyl_x(x_w - 6.0, py, pz, 2.4, 6.1)
        epost -= cyl_x(x_w - 6.5, py, pz, M2_TAP_R, 5.5)
        s += epost
    # 桥板 2 根立柱 (支撑前排 3×LR7843)
    for py, pz in ((-13.2, 30.5), (44.2, 30.5)):
        mpost = cyl_x(23.0, py, pz, 2.5, x_w - 22.9)
        mpost -= cyl_x(22.5, py, pz, M2_TAP_R, 6.0)
        s += mpost

    # 6) 【右下无缝电源底舱】：X=44.5..250.0, Y=-25.0..104.0, Z=-64.5..-28.0 (底面敞开接快拆托盘!)
    s -= B(V6_SIDE_W, V6_W - V6_WALL, V6_Y_FRONT + V6_WALL, V6_Y_BACK - V6_WALL, V6_PSU_Z0 - 0.5, V6_THERMAL_BOT)
    # 托盘外沿 3.5mm 齐平嵌入台阶 (留 0.25mm 容差，锁紧后底面完全平齐!)
    s -= B(V6_SIDE_W, V6_W - V6_WALL + 0.5, V6_Y_FRONT + V6_WALL - 0.5, V6_Y_BACK - V6_WALL + 0.5, V6_PSU_Z0 - 0.5, V6_TRAY_TOP)

    # 6a) 220V 全封闭 L 型安全隔离墙 (X=49..112.5, Y=53.5..104 -> 把 C14 与电源 L/N/PE 彻底封死!)
    s += B(49.0, V6_PSU_X0 - 1.5, 53.5, 56.5, V6_TRAY_TOP + 0.2, V6_THERMAL_BOT + 0.2)
    s += B(49.0, 52.0, 53.5, V6_Y_BACK - V6_WALL + 0.2, V6_TRAY_TOP + 0.2, V6_THERMAL_BOT + 0.2)

    # 6b) 背面分体 220V 双件：左侧已购 KCD1-104 (竖装 13.6×19.5mm) + 右侧纯 IEC320 C14 (27.6×20.2mm，兼容 AC-01 双耳 M3 & 纯卡扣!)
    # (1) KCD1-104 船型开关卡扣窗 + 上下 1.8mm 减薄卡唇 (精准满足图纸 t=1.0~2.0mm!)
    s -= B(V6_KCD1_CX - V6_KCD1_CUT_W / 2, V6_KCD1_CX + V6_KCD1_CUT_W / 2, V6_Y_BACK - V6_WALL - 1.0, V6_Y_BACK + 1.0, V6_KCD1_CZ - V6_KCD1_CUT_H / 2, V6_KCD1_CZ + V6_KCD1_CUT_H / 2)
    s -= B(V6_KCD1_CX - V6_KCD1_CUT_W / 2 - 1.2, V6_KCD1_CX + V6_KCD1_CUT_W / 2 + 1.2, V6_Y_BACK - V6_WALL - 0.5, V6_Y_BACK - 1.8, V6_KCD1_CZ - V6_KCD1_CUT_H / 2 - 2.6, V6_KCD1_CZ + V6_KCD1_CUT_H / 2 + 2.6)
    # (2) 纯 IEC320 C14 品字座窗口 + 上下 1.8mm 卡扣台阶 + 左右 40.0mm 孔距 M3 热熔螺母座 (双耳 AC-01 / 纯卡扣两用!)
    s -= B(V6_C14_CX - V6_C14_CUT_W / 2, V6_C14_CX + V6_C14_CUT_W / 2, V6_Y_BACK - V6_WALL - 1.0, V6_Y_BACK + 1.0, V6_C14_CZ - V6_C14_CUT_H / 2, V6_C14_CZ + V6_C14_CUT_H / 2)
    s -= B(V6_C14_CX - V6_C14_CUT_W / 2 - 1.0, V6_C14_CX + V6_C14_CUT_W / 2 + 1.0, V6_Y_BACK - V6_WALL - 0.5, V6_Y_BACK - 1.8, V6_C14_CZ - V6_C14_CUT_H / 2 - 2.2, V6_C14_CZ + V6_C14_CUT_H / 2 + 2.2)
    for sx_c14 in (V6_C14_CX - V6_C14_SCREW_PITCH / 2, V6_C14_CX + V6_C14_SCREW_PITCH / 2):
        s += cyl_y(sx_c14, V6_Y_BACK - V6_WALL - 5.0, V6_C14_CZ, 3.8, 5.2)
        s -= cyl_y(sx_c14, V6_Y_BACK - V6_WALL - 5.5, V6_C14_CZ, M3_INSERT_R, 6.5)
        s -= cyl_y(sx_c14, V6_Y_BACK - V6_WALL - 0.5, V6_C14_CZ, M3_CLEAR_R, V6_WALL + 1.5)

    # 6c) 底部托盘 6 颗 M3 热熔螺母座 (全部位于前后 15mm 余量带内，与 PSU & KCD1 & C14 零干涉!)
    for sx, sy in V6_TRAY_SCREWS:
        s += cyl_z(sx, sy, V6_TRAY_TOP + 0.1, 4.6, 8.5)
        s -= cyl_z(sx, sy, V6_TRAY_TOP - 0.3, M3_INSERT_R, 7.0)

    # 6d) 电源舱水平散热百叶 (右壁 + 后壁右半避让 C14 右耳 + 前壁右半)
    for iy in range(10):
        vy = V6_Y_FRONT + 20.0 + iy * 10.2
        s -= rbox_x(V6_W - V6_WALL - 1.0, V6_W + 1.0, vy, vy + 4.2, V6_TRAY_TOP + 4.5, V6_THERMAL_BOT - 3.5, 2.05)
    for ix in range(11):
        vx = 128.0 + ix * 9.8
        s -= rbox_y(vx, vx + 4.2, V6_Y_BACK - V6_WALL - 1.0, V6_Y_BACK + 1.0, V6_TRAY_TOP + 4.5, V6_THERMAL_BOT - 3.5, 2.05)
    for ix in range(12):
        vx = 118.0 + ix * 9.8
        s -= rbox_y(vx, vx + 4.2, V6_Y_FRONT - 1.0, V6_Y_FRONT + V6_WALL + 1.0, V6_TRAY_TOP + 5.0, V6_THERMAL_BOT - 4.0, 2.05)

    # 7) 【前向隐形冷风进气通道】：X=56..240, Y=-30..40, Z=-24.5..-16.0 (下有 3.5mm 实心隔热地板彻底隔断热风!)
    s -= B(56.0, 240.0, V6_Y_FRONT - 1.0, V6_FAN_Y + 26.0, V6_THERMAL_TOP, V6_DUCT_TOP)
    for gx in (86.0, 118.0, 150.0, 182.0, 214.0):
        s += B(gx - 1.3, gx + 1.3, V6_Y_FRONT + 4.0, V6_FAN_Y + 25.0, V6_THERMAL_TOP - 0.2, V6_DUCT_TOP + 0.2)

    # 8) 【顶层风扇与 6 微动开放风室】：X=44.5..250.8, Y=-25.8..104.8, Z=-12.5..0.0 (从上方敞开轻松装风扇与微动!)
    s -= rbox_z(V6_SIDE_W, V6_W - 3.2, V6_Y_FRONT + 3.2, V6_Y_BACK - 3.2, V6_FAN_FLOOR_TOP, V6_SPLIT_Z + 1.0, 2.0)

    # 双 4010 风扇吸风口 (直通下方冷风通道!) + 十字护筋 + M3 孔
    for fx in V6_FAN_XS:
        s -= cyl_z(fx, V6_FAN_Y, V6_DUCT_TOP - 0.5, 18.5, 4.5)
        s += B(fx - 19.0, fx + 19.0, V6_FAN_Y - 1.0, V6_FAN_Y + 1.0, V6_DUCT_TOP, V6_DUCT_TOP + 2.0)
        s += B(fx - 1.0, fx + 1.0, V6_FAN_Y - 19.0, V6_FAN_Y + 19.0, V6_DUCT_TOP, V6_DUCT_TOP + 2.0)
        for dx in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
            for dy in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
                s -= cyl_z(fx + dx, V6_FAN_Y + dy, V6_DUCT_TOP - 0.5, M3_CLEAR_R, 4.5)

    # 6 组加高 KW11-3Z-2 微动双耳卡座 (触发杠杆抬升至 Z=12.6mm 精准匹配 SLOT_FLOOR_Z=12.0!) + 6 组滑块防脱立柱
    sw_x_sz, sw_y_sz, sw_z_sz = SW_BODY
    sw_z_top = SW_Z_TOP + V6_Z_SHIFT   # 11.1 mm (OP=+12.6 > 12.0!)
    sw_z_bot = sw_z_top - sw_z_sz      # 0.9 mm
    sw_hole_z = sw_z_bot + SW_HOLE_Z_FROM_BOT
    for i in range(N):
        c = v6_sw_x(i)
        for sgn in (-1, 1):
            ex0 = c + (sw_x_sz / 2 + 0.15 if sgn > 0 else -(sw_x_sz / 2 + 0.15 + 1.6))
            ear = B(ex0, ex0 + 1.6, SW_Y - sw_y_sz / 2 - 0.6, SW_Y + sw_y_sz / 2 + 0.6, V6_FAN_FLOOR_TOP - 0.2, sw_z_top - 2.2)
            for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
                ear -= cyl_x(ex0 - 0.5, SW_Y + dy, sw_hole_z, M2_CLEAR_R, 2.6)
            s += ear
        s += B(c - 4.95, c + 4.95, SW_Y - sw_y_sz / 2 - 0.6, SW_Y - sw_y_sz / 2 + 1.0, V6_FAN_FLOOR_TOP - 0.2, sw_z_bot)
        s += B(c - 4.95, c + 4.95, SW_Y + sw_y_sz / 2 - 1.0, SW_Y + sw_y_sz / 2 + 0.6, V6_FAN_FLOOR_TOP - 0.2, sw_z_bot)
        # 左侧双弹簧滑块防脱止退立柱
        scx = v6_slot_cx(i)
        s += B(scx - CLAMP_PKT_X1 + 0.6, scx - CLAMP_DT_X0 - 0.4, CLAMP_STOP_POST_Y0, CLAMP_STOP_POST_Y1, V6_FAN_FLOOR_TOP - 0.2, -0.15)

    # 上下主体对接 4 颗 M3 热熔螺母座 (Z=0 平台)
    for ux, uy in V6_UPPER_JOIN_SCREWS:
        s += cyl_z(ux, uy, V6_FAN_FLOOR_TOP - 0.2, 4.4, -V6_FAN_FLOOR_TOP + 0.2)
        s -= cyl_z(ux, uy, -7.2, M3_INSERT_R, 7.6)

    # 左下两颗 4.5mm TPU 脚垫浅窝 (位于左侧塔实心底面 X=16.0, Z=-64.0)
    for fx, fy in v6_feet_xy():
        if fx < V6_SIDE_W:
            s -= cyl_z(fx, fy, V6_PSU_Z0 - 0.5, 6.2, 1.3)
            s -= cone_z(fx, fy, V6_PSU_Z0 - 0.1, 6.6, 6.2, 0.4)

    return s


# ======================== 2. 一整块全高纯平无横缝左侧快拆门板 (137×176×4.5mm, 0 支撑!) ========================
def side_door_full_v6():
    """外立面 X=0 平贴 PEI 热床 100% 零支撑，一整片从底到顶彻底零横缝！"""
    d = B(0.0, V6_SIDE_DOOR_T - 0.15, V6_Y_FRONT, V6_Y_BACK, V6_PSU_Z0, V6_BODY_TOP_Z)
    d = chamfer([e for e in d.edges().filter_by(Axis.Z) if e.center().X < 0.5], CHAMFER_CORNER)
    d = chamfer([e for e in d.edges() if abs(e.center().Z - V6_BODY_TOP_Z) < 0.02 and e.center().X < 2.8], 1.2)
    d = chamfer([e for e in d.edges() if abs(e.center().Z - V6_PSU_Z0) < 0.02 and e.center().X < 2.8], 1.2)

    # 顶沿内侧自带 1B 磁吸推拉仓左侧 45° 燕尾锁轨 (合上门即四边全封闭顶面!)
    z_tr_fl = MAG_TRACK_FLOOR_Z + V6_TOP_SHIFT
    z_lid_bot = MAG_LID_Z_BOT + V6_TOP_SHIFT
    rail_pts = [
        (V6_SIDE_DOOR_T - 0.2, z_tr_fl),
        (V6_MAG_TRAY_CX - MAG_TRACK_BOT_HALF, z_tr_fl),
        (V6_MAG_TRAY_CX - MAG_TRACK_BOT_HALF, z_lid_bot),
        (V6_MAG_TRAY_CX - MAG_TRACK_TOP_HALF, z_lid_bot + MAG_DOVETAIL_H),
        (V6_MAG_TRAY_CX - MAG_TRACK_TOP_HALF, V6_BODY_TOP_Z),
        (V6_SIDE_DOOR_T - 0.2, V6_BODY_TOP_Z),
    ]
    d += extrude_y(MAG_TRAY_Y0 + 0.15, MAG_TRACK_Y1 - 0.15, rail_pts)

    # 6 颗齐平 M3×8 沉头螺丝过孔
    for sy, sz in V6_SIDE_DOOR_SCREWS:
        d -= cyl_x(-0.5, sy, sz, M3_CLEAR_R, V6_SIDE_DOOR_T + 1.0)
        d -= cone_x(-0.05, sy, sz, M3_HEAD_R, M3_CLEAR_R, 1.55)
    return d


# ======================== 3. 底部平放 0 支撑电源快拆托盘 ========================
def psu_bottom_tray_v6():
    """齐平嵌入炭灰框架底沿 (Z=-64.0..-60.5)，桌面装好电源调完 5.20V 后 6 颗 M3×8 齐平锁入，0 支撑！"""
    clr = 0.25
    x0, x1 = V6_SIDE_W + clr, V6_W - V6_WALL + 0.5 - clr
    y0, y1 = V6_Y_FRONT + V6_WALL - 0.5 + clr, V6_Y_BACK - V6_WALL + 0.5 - clr
    t = B(x0, x1, y0, y1, V6_PSU_Z0, V6_TRAY_TOP - 0.10)
    t = chamfer([e for e in t.edges() if abs(e.center().Z - V6_PSU_Z0) < 0.02], CHAMFER_BED)

    # 3 条 1.0mm 散热托筋 + 四周 0.6mm 电源限位挡块
    for rx in (V6_PSU_X0 + 18.0, V6_PSU_X0 + 64.5, V6_PSU_X0 + 111.0):
        t += B(rx - 2.0, rx + 2.0, V6_PSU_Y0 + 4.0, V6_PSU_Y0 + PSU_W - 4.0, V6_TRAY_TOP - 0.3, V6_PSU_Z_BASE)
    px0, px1 = V6_PSU_X0 - PSU_CLR, V6_PSU_X0 + PSU_L + PSU_CLR
    py0, py1 = V6_PSU_Y0 - PSU_CLR, V6_PSU_Y0 + PSU_W + PSU_CLR
    for sx in (px0 + 20.0, px1 - 26.0):
        t += B(sx, sx + 12.0, py0 - 2.4, py0, V6_TRAY_TOP - 0.3, V6_TRAY_TOP + 8.0)
        t += B(sx, sx + 12.0, py1, py1 + 2.4, V6_TRAY_TOP - 0.3, V6_TRAY_TOP + 8.0)
    t += B(px1, px1 + 2.4, V6_PSU_Y0 + 30.0, V6_PSU_Y0 + 67.0, V6_TRAY_TOP - 0.3, V6_TRAY_TOP + 10.0)
    t += B(px0 - 2.4, px0, V6_PSU_Y0 + 2.0, V6_PSU_Y0 + 10.0, V6_TRAY_TOP - 0.3, V6_TRAY_TOP + 8.0)
    t += B(px0 - 2.4, px0, V6_PSU_Y0 + PSU_W - 10.0, V6_PSU_Y0 + PSU_W - 2.0, V6_TRAY_TOP - 0.3, V6_TRAY_TOP + 8.0)

    # 底部电源大散热槽 + 万能 M3 腰型固定槽
    for ix in range(8):
        vx = V6_PSU_X0 + 24.0 + ix * 12.0
        t -= rbox_z(vx, vx + 5.0, V6_PSU_Y0 + 18.0, V6_PSU_Y0 + PSU_W - 18.0, V6_PSU_Z0 - 0.5, V6_TRAY_TOP + 0.5, 2.4)
    for my in (V6_PSU_Y0 + 11.0, V6_PSU_Y0 + PSU_W - 11.0):
        for mx in (V6_PSU_X0 + 32.0, V6_PSU_X0 + 102.0):
            t -= rbox_z(mx - 7.0, mx + 7.0, my - 1.75, my + 1.75, V6_PSU_Z0 - 0.5, V6_TRAY_TOP + 0.5, 1.7)
            t -= rbox_z(mx - 8.0, mx + 8.0, my - 3.3, my + 3.3, V6_PSU_Z0 - 0.5, V6_PSU_Z0 + 1.8, 3.0)

    # 6 颗齐平沉头 M3×8 螺丝过孔 + 右侧 2 颗 TPU 脚垫浅窝
    for sx, sy in V6_TRAY_SCREWS:
        t -= cyl_z(sx, sy, V6_PSU_Z0 - 0.5, M3_CLEAR_R, 5.0)
        t -= cone_z(sx, sy, V6_PSU_Z0 - 0.05, M3_HEAD_R, M3_CLEAR_R, 1.55)
    for fx, fy in v6_feet_xy():
        if fx >= V6_SIDE_W:
            t -= cyl_z(fx, fy, V6_PSU_Z0 - 0.5, 6.2, 1.3)
            t -= cone_z(fx, fy, V6_PSU_Z0 - 0.1, 6.6, 6.2, 0.4)
    return t


# ======================== 4. 纯白 6 槽一体整壳 Unibody + 6 套路线 A 机构腔 ========================
def slots_body_v6():
    """纯白 6 槽一体整壳 (209.3×137×112 mm)：顶面与右侧面零拼缝，前排集成 6 套路线 A 法向退磁机构腔！"""
    x_left = V6_SIDE_W + SEAM_GAP  # 44.7 mm
    rail_z0 = V6_SERVO_RAIL_TOP_Z - RAIL_T  # 40.3 mm

    # 1) 外轮廓一体块：前槽段 (Z=0..104) + 后高台段 (Z=0..112)
    b_front = B(x_left, V6_W, V6_Y_FRONT, V6_Y_CAM_WALL, 0.0, V6_SLOT_TOP_Z)
    b_rear = B(x_left, V6_W, V6_Y_CAM_WALL - 1.0, V6_Y_BACK, 0.0, V6_BODY_TOP_Z)
    body = b_front + b_rear
    outer_z = [e for e in body.edges().filter_by(Axis.Z) if e.center().X > V6_W - 0.2 and (e.center().Y < V6_Y_FRONT + 0.2 or e.center().Y > V6_Y_BACK - 0.2)]
    body = chamfer(outer_z, CHAMFER_CORNER)
    top_r = [e for e in body.edges().filter_by(Axis.Y) if e.center().X > V6_W - 0.2 and (abs(e.center().Z - V6_SLOT_TOP_Z) < 0.02 or abs(e.center().Z - V6_BODY_TOP_Z) < 0.02)]
    body = chamfer(top_r, CHAMFER_TOP)

    # 2) 前/后内嵌纯平盖板大窗口 (四边全包实体框 + 内止口!)
    body -= B(V6_FRONT_WIN_X0, V6_FRONT_WIN_X1, V6_Y_FRONT - 1.0, V6_Y_FRONT_INNER + 0.2, V6_FRONT_WIN_Z0, V6_FRONT_WIN_Z1)
    body -= B(V6_BACK_WIN_X0, V6_BACK_WIN_X1, V6_Y_BACK_INNER - 0.2, V6_Y_BACK + 1.0, V6_BACK_WIN_Z0, V6_BACK_WIN_Z1)
    # 掏空后舱 (Y=64.74..104.2, Z=3.2..108.8)
    body -= B(x_left + 2.6, V6_W - 3.6, V6_Y_CAM_WALL, V6_Y_BACK_INNER + 0.5, 3.2, V6_BODY_TOP_Z - 3.2)

    # 3) 6 套独立槽位 + 6 套路线 A 前机械舱 + 左侧双弹簧防脱滑块腔 + 后壁胶囊顶针钥匙孔!
    for i in range(N):
        cx = v6_slot_cx(i)
        px = v6_plug_x(i)
        bx = v6_btn_x(i)
        sx = v6_sw_x(i)

        # 3a) WiFi 实尺寸设备槽 (Z = 12.0 .. 104.0) + 顶口 45° 喇叭口
        prof = asym_slot_profile(cx, V6_Y_SLOT_FRONT, V6_Y_SLOT_BACK, SLOT_HALF_POS_MID, SLOT_HALF_POS_END, SLOT_HALF_NEG_MID, SLOT_HALF_NEG_END, 3.0)
        body -= Pos(0, 0, V6_SLOT_FLOOR_Z) * extrude(prof, amount=V6_SLOT_TOP_Z + 2.0 - V6_SLOT_FLOOR_Z, dir=(0, 0, 1))
        f_bot = Pos(0, 0, V6_SLOT_TOP_Z - 1.4) * prof
        f_top = Pos(0, 0, V6_SLOT_TOP_Z + 0.2) * asym_slot_profile(
            cx, V6_Y_SLOT_FRONT - 1.5, V6_Y_SLOT_BACK + 1.5,
            SLOT_HALF_POS_MID + 1.5, SLOT_HALF_POS_END + 1.5,
            SLOT_HALF_NEG_MID + 1.5, SLOT_HALF_NEG_END + 1.5, 4.5,
        )
        body -= loft([f_bot, f_top], ruled=True)

        # 3b) 槽底微动探入窗 (Y=38..58, Z=-1..12.2) + 底部双侧进风散热槽 (Y=20..36, 避开跷跷板 Y≤15!)
        body -= B(sx - 5.6, sx + 5.6, SW_Y - 11.0, SW_Y + 11.0, -0.5, V6_SLOT_FLOOR_Z + 0.5)
        body -= rbox_z(cx - 8.0, cx + 8.0, 21.0, 35.0, -0.5, V6_SLOT_FLOOR_Z + 0.5, 2.5)

        # 3c) 【路线 A 前机械舱】居中于 px = plug_x(i)!
        body -= B(px - RA_CAV_HALF_X, px + RA_CAV_HALF_X, V6_Y_FRONT_INNER - 0.5, V6_Y_FRONT_WALL, 2.4, V6_SLOT_TOP_Z - 3.2)
        # 磁吸子头前壁垂直贯通槽 (宽 8.2mm, Z=54.5..104.0)
        body -= B(px - 4.1, px + 4.1, V6_Y_FRONT_WALL - 0.8, 1.0, V6_PLUG_Z - 7.7, V6_SLOT_TOP_Z + 2.0)
        # 滑车前端进出窗 (顶部 45° 斜坡避开导杆盲孔)
        win_pts = [(V6_Y_FRONT_WALL - 0.5, 48.0), (-1.2, 48.0), (-1.2, 70.5), (V6_Y_FRONT_WALL - 0.5, 74.1)]
        body -= extrude_x(px - 9.55, px + 9.55, win_pts)
        # 底部 C 钩跷跷板穿槽通道 (宽 10.8mm, Y=-5.5..19.0, Z=2.4..30.0)
        body -= B(px - 5.4, px + 5.4, V6_Y_FRONT_WALL - 0.6, 19.0, 2.4, 30.0)
        # 双 Ø3 钢导杆后盲孔 (X = px ± 7.2, Z = 76.2)
        for sgn in (-1, 1):
            body -= cyl_y(px + sgn * RA_ROD_X, V6_Y_FRONT_WALL - 0.3, RA_ROD_Z, 1.56, 3.3)
        # 顶面 1:1 HL12C Ø12.3mm 绿灯按钮孔
        body -= cyl_z(px, RA_HL12C_Y, V6_SLOT_TOP_Z - 4.0, HL12C_HOLE_R, 5.5)
        body -= cone_z(px, RA_HL12C_Y, V6_SLOT_TOP_Z - 0.5, HL12C_HOLE_R, HL12C_HOLE_R + 0.5, 0.6)

        # 3d) 左侧 (-X) 双弹簧防脱滑块燕尾腔 (复用 v41 严格 45° 零支撑燕尾腔，向下延至 Z=0 装入、顶升至 Z=76.7!)
        body -= _slot_clamp_pocket(cx)
        body -= Pos(0, 0, 11.7) * _slot_clamp_pocket(cx)

        # 3e) 后壁右偏 (+3.00mm) 防旋转钥匙孔导向套筒 (精确复用 v41 胶囊顶针孔与弹簧座, Z = V6_BTN_Z = 34.5mm!)
        key_r = PAD_CAP_W / 2.0 + 0.35
        key_top_zc = V6_BTN_Z + PAD_CAP_Z_TOP - PAD_CAP_W / 2.0 + 0.30
        boss_r = key_r + 2.35
        body += cyl_y(bx, V6_Y_CAM_WALL - 0.5, V6_BTN_Z, 5.6, 5.5)
        body += B(bx - 3.5, bx + 3.5, V6_Y_CAM_WALL - 0.2, V6_Y_CAM_WALL + 5.0, 3.0, V6_BTN_Z)
        body += Pos(bx, 0, 0) * _stadium_xz(2 * boss_r, V6_BTN_Z - boss_r, key_top_zc + boss_r, V6_Y_CAM_WALL - 0.5, V6_Y_CAM_WALL + 5.0)
        bore_r = PLUNGER_R + PRINT_TOL
        body -= cyl_y(bx, V6_Y_SLOT_BACK - 1.0, V6_BTN_Z, bore_r, 12.6)
        body -= cone_y(bx, V6_Y_SLOT_BACK - 0.2, V6_BTN_Z, bore_r + 0.7, bore_r, 0.7)
        body -= B(bx - key_r, bx + key_r, V6_Y_SLOT_BACK - 1.0, V6_Y_CAM_WALL + 5.6, V6_BTN_Z, key_top_zc)
        body -= cyl_y(bx, V6_Y_SLOT_BACK - 1.0, key_top_zc, key_r, 12.6)
        body -= cone_y(bx, V6_Y_SLOT_BACK - 0.2, key_top_zc, key_r + 0.6, key_r, 0.6)
        body -= cyl_y(bx, V6_Y_CAM_WALL + 3.8, V6_BTN_Z, 4.5, 1.6)
        body -= cone_y(bx, V6_Y_CAM_WALL + 3.8, V6_BTN_Z, 4.5, 5.3, 1.4)

        # 3f) 后排顶面 6 组全隐藏域能 USB-A 藏耳槽 (Z = 112.0!)
        body -= B(cx - USBA_SLOT_X / 2, cx + USBA_SLOT_X / 2, UKEY_Y - USBA_SLOT_Y / 2, UKEY_Y + USBA_SLOT_Y / 2, V6_BODY_TOP_Z - 3.5, V6_BODY_TOP_Z + 1.0)
        body -= B(cx - USBA_POCKET_X / 2, cx + USBA_POCKET_X / 2, USBA_POCKET_Y0, USBA_POCKET_Y1, V6_BODY_TOP_Z - 3.5, V6_BODY_TOP_Z - USBA_SKIN_T)
        for dy in (-USBA_EAR_CY, USBA_EAR_CY):
            body -= cyl_z(cx, UKEY_Y + dy, V6_BODY_TOP_Z - 4.0, USBA_EAR_R, 5.0)
            body -= cone_z(cx, UKEY_Y + dy, V6_BODY_TOP_Z - 1.5, USBA_EAR_R, 3.15, 1.55)

    # 4) 贯通 6 槽的统一 Ø3.4mm 跷跷板钢轴通孔 (Y=-15.5, Z=12.5，一根 Ø3×205mm 钢轴从左侧一次串起全部 6 个 C 钩!)
    body -= cyl_x(x_left - 0.5, RA_SEESAW_PIV_Y, RA_SEESAW_PIV_Z, 1.72, V6_W - x_left - 2.0)

    # 5) 底部横穿充电线束槽 (让 6 路 Type-C 硅胶线在 Z=2.4..11.5 底走廊自由汇总到左壁出线窗!)
    body -= B(x_left - 0.5, v6_plug_x(5) + 8.0, -10.5, -5.0, 2.6, 11.2)

    # 6) 刀片舵机梁 3 颗支撑墩 (Z=3.0..rail_z0, X=52 / 152 / 218 全部避开 6 个凸轮!)
    for rx in (52.5, 152.1, 218.5):
        body += B(rx - 3.5, rx + 3.5, 74.5, 96.5, 3.0, rail_z0)
        body -= cyl_z(rx, 92.0, rail_z0 - 6.5, M3_INSERT_R, 7.0)

    # 7) 前/后纯平内嵌板 6+6 颗 M3 热熔螺母座 (全部实心连接顶/底边框成单一实体，且完全避开路线 A 运动件!)
    for fx, fz in V6_FRONT_SCREWS:
        z_lo = 2.2 if fz < 50.0 else fz - 3.8
        z_hi = fz + 3.8 if fz < 50.0 else V6_FRONT_WIN_Z1 + 0.5
        body += B(fx - 3.8, fx + 3.8, V6_Y_FRONT_INNER, V6_Y_FRONT_INNER + 6.2, z_lo, z_hi)
        body -= cyl_y(fx, V6_Y_FRONT_INNER - 0.3, fz, M3_INSERT_R, 6.2)
    for bx, bz in V6_BACK_SCREWS:
        z_lo = 2.8 if bz < 50.0 else bz - 3.8
        z_hi = bz + 3.8 if bz < 50.0 else V6_BACK_WIN_Z1 + 0.5
        body += B(bx - 3.8, bx + 3.8, V6_Y_BACK_INNER - 6.2, V6_Y_BACK_INNER, z_lo, z_hi)
        body -= cyl_y(bx, V6_Y_BACK_INNER - 6.2, bz, M3_INSERT_R, 6.5)

    # 8) 与左侧塔连接 2 颗隐藏 M3 热熔螺母 + 与炭灰底盘连接 4 颗 M3 过孔
    for jy, jz in ((12.0, 86.0), (96.0, 96.0)):
        body -= cyl_x(x_left - 0.3, jy, jz, M3_INSERT_R, 6.5)
    for ux, uy in V6_UPPER_JOIN_SCREWS:
        body -= cyl_z(ux, uy, -0.5, M3_CLEAR_R, 4.5)
    return body


# ======================== 5. 纯平内嵌前/后板 + 舵机梁 + 双弹簧滑块 ========================
def front_panel_v6():
    """纯平 4mm 内嵌前板 (外表面 Y=-29 平贴 PEI 100% 零支撑！含 6× 路线 A TPU 压柄竖槽 + 12× 导杆前盲孔 + 6× 弹簧座！)。"""
    p = B(V6_FRONT_WIN_X0 + PLATE_CLR, V6_FRONT_WIN_X1 - PLATE_CLR, V6_Y_FRONT, V6_Y_FRONT_INNER, V6_FRONT_WIN_Z0 + PLATE_CLR, V6_FRONT_WIN_Z1 - PLATE_CLR)
    p = chamfer([e for e in p.edges() if abs(e.center().Y - V6_Y_FRONT) < 0.02], CHAMFER_BED)

    for i in range(N):
        px = v6_plug_x(i)
        # 1) 前下 TPU 压柄竖直导向槽 (Z=20.8..39.8)
        slot_cut = B(px - RA_TANG_HALF_X - 0.5, px + RA_TANG_HALF_X + 0.5, V6_Y_FRONT - 0.5, V6_Y_FRONT_INNER + 0.5, 20.8, 39.8)
        slot_cut = fillet(slot_cut.edges().filter_by(Axis.Y), 1.2)
        p -= slot_cut
        # 2) 双 Ø3 钢导杆前定位盲孔 (深 2.2mm)
        for sgn in (-1, 1):
            p -= cyl_y(px + sgn * RA_ROD_X, V6_Y_FRONT_INNER - 2.2, RA_ROD_Z, 1.56, 2.5)
        # 3) 中央 Ø8.7mm 通用压簧定位沉孔 + Ø4.0 防弯导向短柱
        p -= cyl_y(px, V6_Y_FRONT_INNER - 1.8, RA_SPRING_Z, 4.35, 2.2)
        p += cyl_y(px, V6_Y_FRONT_INNER - 1.8, RA_SPRING_Z, 2.0, 4.2)

    for fx, fz in V6_FRONT_SCREWS:
        p -= cyl_y(fx, V6_Y_FRONT - 0.5, fz, M3_CLEAR_R, 5.5)
        p -= cone_y(fx, V6_Y_FRONT - 0.05, fz, M3_HEAD_R, M3_CLEAR_R, 1.55)
    return p


def back_cover_v6():
    """纯平 4mm 内嵌后检修板 (外表面 Y=108 平贴 PEI 100% 零支撑！含 Type-C 隐藏沉台 + 2 Hub/AX900 托沿！)。"""
    p = B(V6_BACK_WIN_X0 + PLATE_CLR, V6_BACK_WIN_X1 - PLATE_CLR, V6_Y_BACK_INNER, V6_Y_BACK, V6_BACK_WIN_Z0 + PLATE_CLR, V6_BACK_WIN_Z1 - PLATE_CLR)
    p = chamfer([e for e in p.edges() if abs(e.center().Y - V6_Y_BACK) < 0.02], CHAMFER_BED)

    # 背板全隐藏 Type-C 上行口 (Z 随顶面微抬至 88.0mm)
    uz = UPLINK_Z + 16.0  # 88.0 mm
    p -= rbox_y(UPLINK_X - UPLINK_SLOT_W / 2, UPLINK_X + UPLINK_SLOT_W / 2, V6_Y_BACK_INNER - 0.5, V6_Y_BACK + 1.0, uz - UPLINK_SLOT_H / 2, uz + UPLINK_SLOT_H / 2, 1.8)
    p -= B(UPLINK_X - UPLINK_POCKET_W / 2, UPLINK_X + UPLINK_POCKET_W / 2, V6_Y_BACK_INNER - 0.5, V6_Y_BACK - UPLINK_SKIN_T, uz - UPLINK_POCKET_H / 2, uz + UPLINK_POCKET_H / 2)
    for dx in (-UPLINK_EAR_CX, UPLINK_EAR_CX):
        p -= cyl_y(UPLINK_X + dx, V6_Y_BACK_INNER - 0.5, uz, UPLINK_EAR_R, 5.5)
        p -= cone_y(UPLINK_X + dx, V6_Y_BACK - 1.1, uz, UPLINK_EAR_R, 2.2, 1.15)

    for bx, bz in V6_BACK_SCREWS:
        p -= cyl_y(bx, V6_Y_BACK_INNER - 0.5, bz, M3_CLEAR_R, 5.5)
        p -= cone_y(bx, V6_Y_BACK - 1.50, bz, M3_CLEAR_R, M3_HEAD_R, 1.55)
    return p


def servo_rail_v6():
    """抬高 +8.8mm (Z=40.3..45.3) 的刀片式 6 舵机横梁，桌面预装 MG90S+凸轮从后窗平推滑入，0 支撑！"""
    z0, z1 = V6_SERVO_RAIL_TOP_Z - RAIL_T, V6_SERVO_RAIL_TOP_Z
    x0, x1 = V6_SIDE_W + SEAM_GAP + 2.6, V6_W - 3.8
    r = B(x0, x1, 75.5, 95.5, z0, z1)
    for i in range(N):
        bx = v6_btn_x(i)
        r -= B(bx - 11.7, bx + 11.7, 78.8, 91.2, z0 - 1.0, z1 + 1.0)
        for dx in (-SV_HOLE_SPAN / 2, SV_HOLE_SPAN / 2):
            r -= rbox_z(bx + dx - 1.4, bx + dx + 1.4, 85.0 - 1.15, 85.0 + 1.15, z0 - 1.0, z1 + 1.0, 1.1)
    for rx in (52.5, 152.1, 218.5):
        r -= rbox_z(rx - 1.7, rx + 1.7, 92.0 - 1.5, 92.0 + 1.5, z0 - 1.0, z1 + 1.0, 1.65)
    return r


def clamp_slider_v6():
    """平移 +11.7mm 的大弧度 R32.4mm 双弹簧压紧滑块 (槽心局部坐标 X=0)。"""
    base = M.clamp_slider()
    # 把原滑块底部延展至 Z=0.5 便于从 Z=0 装入并由底盘防脱立柱锁死
    ext = Pos(0, 0, 11.7) * base
    foot = B(-CLAMP_DT_X1 + 0.4, -CLAMP_NOSE_X_NOM, CLAMP_Y_CENTER - CLAMP_WIN_HALF_Y + 0.4, CLAMP_Y_CENTER + CLAMP_WIN_HALF_Y - 0.4, 0.5, 13.0)
    return ext + foot


# ======================== 6. 路线 A (mag_latch_test v2.0) 6 槽通用机构件 (单槽局部 X=0 中心) ========================
def mag_carriage_v6():
    """紧凑无悬臂蓝滑块 (倒扣贴床 100% 零支撑，免胶 10 秒快换 240W 竖弯磁吸头！)。"""
    prof_yz = [
        (RA_CAR_Y_REAR, RA_CAR_Z0),
        (RA_CAR_Y_FRONT, RA_CAR_Z0),
        (RA_CAR_Y_FRONT, 70.4),
        (-5.05, 73.85),
        (-5.05, RA_CAR_Z1),
        (RA_CAR_Y_REAR, RA_CAR_Z1),
    ]
    c = extrude_x(-RA_CAR_X, RA_CAR_X, prof_yz)
    c -= B(-RA_ADP_W / 2 - 0.30, RA_ADP_W / 2 + 0.30, RA_CAR_Y_REAR - 0.5, RA_ADP_Y_MATED, RA_ADP_Z0 - 0.30, RA_ADP_Z1 + 0.30)
    c -= B(-5.2, 5.2, -10.5, RA_ADP_Y_MATED, RA_CAR_Z0 - 0.5, RA_ADP_Z0 + 0.2)
    win = Pos(0, -3.5, V6_PLUG_Z) * extrude(Plane.XZ * RectangleRounded(8.4, 13.8, 3.6), amount=3.0, dir=(0, 1, 0))
    c -= win
    c -= cyl_x(-RA_CAR_X - 0.5, RA_CAM_PIN_Y0, RA_CAM_PIN_Z, 1.54, 2 * RA_CAR_X + 1.0)
    for sgn in (-1, 1):
        c -= cyl_y(sgn * RA_ROD_X, RA_CAR_Y_REAR - 0.5, RA_ROD_Z, 1.68, 10.0)
    c -= cyl_y(0.0, RA_CAR_Y_REAR - 0.5, RA_SPRING_Z, 4.35, 1.5)
    return c


def _cam_plate_v6(side: int):
    """纯平 3.4mm 刚性斜槽滑板 (内侧面贴床 100% 零支撑，平头沉头 M3×8 齐平零剐蹭!)。"""
    x0, x1 = (-RA_PLATE_X1, -RA_PLATE_X0) if side < 0 else (RA_PLATE_X0, RA_PLATE_X1)
    p0y, p0z = RA_CAM_PIN_Y0, RA_CAM_PIN_Z
    p1y = RA_CAM_PIN_Y0 + RA_CAM_SLOPE * RA_KEY_MAX_DZ
    p1z = RA_CAM_PIN_Z - RA_KEY_MAX_DZ
    plate_pts = [
        (RA_PLATE_Y0, RA_PLATE_Z0), (-12.0, RA_PLATE_Z0), (-12.0, 48.0),
        (RA_PLATE_Y1, 48.0), (RA_PLATE_Y1, 59.5), (-14.0, RA_PLATE_Z1), (RA_PLATE_Y0, RA_PLATE_Z1),
    ]
    plate = extrude_x(x0, x1, plate_pts)
    plate -= _stadium_yz(p0y, p0z, p1y, p1z, RA_SLOT_R, x0 - 0.5, x1 + 0.5)
    plate -= cyl_x(x0 - 0.5, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, M3_CLEAR_R, (x1 - x0) + 1.0)
    if side < 0:
        plate -= cone_x(x0 - 0.05, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, 3.15, M3_CLEAR_R, 1.55)
    else:
        plate -= cone_x(x1 - 1.50, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, M3_CLEAR_R, 3.15, 1.55)
    plate -= cyl_x(x0 - 0.5, RA_LOCK_ROLL_Y, RA_LOCK_ROLL_Z0, 1.54, (x1 - x0) + 1.0)
    return plate


def cam_plate_L_v6():
    return _cam_plate_v6(-1)


def cam_plate_R_v6():
    return _cam_plate_v6(+1)


def press_bar_center_v6():
    """一体无接缝中心压块 + 压柄芯 + 下压足 + 双耳叉 (顶面 Z=38.6 倒扣贴床 100% 零支撑!)。"""
    c = B(-RA_BAR_HALF_X, RA_BAR_HALF_X, RA_BAR_Y0, RA_BAR_Y1, RA_BAR_Z0, RA_BAR_Z1)
    tang = B(-RA_TANG_HALF_X, RA_TANG_HALF_X, RA_TANG_Y0, RA_BAR_Y0 + 0.5, RA_TANG_Z0, RA_TANG_Z1)
    tang = chamfer([e for e in tang.edges() if abs(e.center().Y - RA_TANG_Y0) < 0.02], 0.8)
    c += tang
    c += B(-4.2, 4.2, -22.2, -18.5, RA_FOOT_Z0, RA_BAR_Z1)
    c += B(-RA_BAR_HALF_X, -RA_CLEVIS_INNER_X, RA_CLEVIS_Y0, RA_CLEVIS_Y1, RA_CLEVIS_Z0, RA_BAR_Z1)
    c += B(RA_CLEVIS_INNER_X, RA_BAR_HALF_X, RA_CLEVIS_Y0, RA_CLEVIS_Y1, RA_CLEVIS_Z0, RA_BAR_Z1)
    c -= cyl_x(-RA_BAR_HALF_X - 0.5, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, M3_CLEAR_R, 2 * RA_BAR_HALF_X + 1.0)
    c -= cyl_x(-RA_BAR_HALF_X - 0.3, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, M3_INSERT_R, 5.5)
    c -= cyl_x(RA_BAR_HALF_X - 5.2, RA_CROSS_BOLT_Y, RA_CROSS_BOLT_Z, M3_INSERT_R, 5.5)
    c -= cyl_x(-RA_BAR_HALF_X - 0.5, RA_LOCK_ROLL_Y, RA_LOCK_ROLL_Z0, 1.58, 2 * RA_BAR_HALF_X + 1.0)
    return c


def seesaw_chook_v6():
    """一体钢滚钢自锁 C 钩跷跷板 (宽 8.8mm，侧躺贴床 100% 零支撑！转轴双 MR63ZZ + 钩尖 Ø3×10 钢销！)。"""
    pts_local = [
        (-5.5, -2.0), (-5.5, 3.5), (-2.8, 3.5), (-2.0, 4.4), (3.8, 4.4),
        (4.6, 6.2), (4.6, 14.2), (2.4, 15.15), (-2.5, 15.15), (-2.5, 17.6),
        (-1.2, 18.7), (3.2, 18.7), (8.8, 15.2), (9.4, 5.2), (24.0, 5.2),
        (26.8, 11.75), (30.5, 11.75), (30.5, 6.8), (10.0, 0.2), (3.2, -3.8), (-2.8, -3.8),
    ]
    pts_world = [(RA_SEESAW_PIV_Y + y, RA_SEESAW_PIV_Z + z) for y, z in pts_local]
    s = extrude_x(-4.4, 4.4, pts_world)
    s -= cyl_x(-5.0, RA_SEESAW_PIV_Y, RA_SEESAW_PIV_Z, 1.70, 10.0)
    s -= cyl_x(-4.8, RA_SEESAW_PIV_Y, RA_SEESAW_PIV_Z, 3.06, 2.8)
    s -= cyl_x(2.0, RA_SEESAW_PIV_Y, RA_SEESAW_PIV_Z, 3.06, 2.8)
    s -= cyl_x(-5.0, RA_SEESAW_PIV_Y + RA_WEAR_PIN_LY, RA_SEESAW_PIV_Z + RA_WEAR_PIN_LZ, 1.54, 10.0)
    return s


def tpu_tab_sleeve_v6():
    """配套 TPU 95A 软胶压柄套 (后开口面贴床立打 100% 零支撑，触感温润防滑！)。"""
    wall = 1.6
    ix = RA_TANG_HALF_X + 0.05
    iz0, iz1 = RA_TANG_Z0 - 0.05, RA_TANG_Z1 + 0.05
    y_back = V6_Y_FRONT - 0.5
    outer = B(-ix - wall, ix + wall, RA_TANG_Y0 - wall, y_back, iz0 - wall, iz1 + wall)
    outer = fillet([e for e in outer.edges().filter_by(Axis.Y)], 1.2)
    outer = fillet([e for e in outer.edges() if e.center().Y < RA_TANG_Y0 - 0.5], 1.2)
    inner = B(-ix, ix, RA_TANG_Y0 - 0.1, y_back + 0.5, iz0, iz1)
    return outer - inner


def route_a_hardware_v6():
    """单槽路线 A 红色标准金属五金示意体 (双 Ø3 导杆 + 滚轮轴承 + 钩尖钢销)。"""
    rods = cyl_y(-RA_ROD_X, -27.0, RA_ROD_Z, 1.50, 25.0) + cyl_y(RA_ROD_X, -27.0, RA_ROD_Z, 1.50, 25.0)
    cam_pin = cyl_x(-12.2, RA_CAM_PIN_Y0, RA_CAM_PIN_Z, 1.48, 24.4)
    cam_b = cyl_x(-12.2, RA_CAM_PIN_Y0, RA_CAM_PIN_Z, RA_BEARING_R, RA_BEARING_W) + cyl_x(9.7, RA_CAM_PIN_Y0, RA_CAM_PIN_Z, RA_BEARING_R, RA_BEARING_W)
    lock_pin = cyl_x(-12.2, RA_LOCK_ROLL_Y, RA_LOCK_ROLL_Z0, 1.48, 24.4) + cyl_x(-3.75, RA_LOCK_ROLL_Y, RA_LOCK_ROLL_Z0, RA_BEARING_R, 7.5)
    wear_pin = cyl_x(-4.6, RA_SEESAW_PIV_Y + RA_WEAR_PIN_LY, RA_SEESAW_PIV_Z + RA_WEAR_PIN_LZ, 1.50, 9.2)
    adp = B(-RA_ADP_W / 2, RA_ADP_W / 2, RA_ADP_Y_MATED - RA_ADP_T, RA_ADP_Y_MATED, RA_ADP_Z0, RA_ADP_Z1)
    ym = RA_ADP_Y_MATED - RA_ADP_T / 2
    adp += B(-4.8, 4.8, ym - 2.9, ym + 2.9, RA_ADP_Z0 - 16.0, RA_ADP_Z0)
    return {"rods": rods, "cam_hw": cam_pin + cam_b, "lock_hw": lock_pin, "wear_pin": wear_pin, "adapter": adp}


# ======================== 7. 电子件、五金、电源与全内置线束 3D 参考模型 ========================
def tpu_foot_v6_printable():
    body = cyl_z(0, 0, 0.0, 6.0, V6_FOOT_H)
    body = chamfer([e for e in body.edges() if abs(e.center().Z) < 0.01], 0.40)
    boss = cyl_z(0, 0, V6_FOOT_H - 0.10, 5.90, 0.85)
    boss = chamfer([e for e in boss.edges() if abs(e.center().Z - (V6_FOOT_H + 0.75)) < 0.01], 0.35)
    return body + boss - cyl_z(0, 0, -0.10, 2.60, 0.60) - cone_z(0, 0, 0.45, 2.60, 0.05, 1.80)


def foot_v6():
    return cyl_z(0, 0, V6_GROUND_Z, 5.8, V6_FOOT_H + 0.8)


def lrs100_psu_v6():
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
    screws = _union_all([cyl_z(7.5, 29.0 + (k + 0.5) * (60.0 / 7.0), 21.8, 2.6, 1.8) for k in range(7)])
    led = cyl_z(8.5, 19.5, 10.5, 1.8, 7.0)
    pot = B(5.0, 12.0, 7.5, 14.5, 10.5, 16.5) + cyl_z(8.5, 11.0, 16.5, 2.6, 1.6)
    xf = Pos(V6_PSU_X0, V6_PSU_Y0, V6_PSU_Z_BASE)
    return {"shell": xf * shell, "term": xf * term, "screws": xf * screws, "led": xf * led, "pot": xf * pot, "bbox": xf * B(0, PSU_L, 0, PSU_W, 0, PSU_H)}


def ac_inlet_split_v6():
    """背面分体 220V 实体：
    1) 左侧：实购 KCD1-104 4 脚双刀 6A 250V AC 黑色船型开关 (竖装 15×21mm 外框，主体 13.0×18.4×16.2mm，含 4.8mm 焊片总深 24.3mm)；
    2) 右侧：纯 IEC320 C14 无开关三孔品字插座 (AC-01 双耳 50×22.5mm，孔距 40mm，本体 27.0×19.5×21.5mm，同样兼容纯卡扣款)。
    """
    kx, kz = V6_KCD1_CX, V6_KCD1_CZ
    k_body = B(kx - 7.5, kx + 7.5, V6_Y_BACK, V6_Y_BACK + 2.0, kz - 10.5, kz + 10.5)
    k_body += B(kx - 6.5, kx + 6.5, V6_Y_BACK - 16.2, V6_Y_BACK + 0.1, kz - 9.2, kz + 9.2)
    k_rocker = Pos(kx, V6_Y_BACK + 3.2, kz) * Rot(14, 0, 0) * B(-5.1, 5.1, -1.6, 2.4, -7.2, 7.2)
    k_pins = _union_all([
        B(kx + dx - 0.4, kx + dx + 0.4, V6_Y_BACK - 24.3, V6_Y_BACK - 16.2, kz + dz - 2.4, kz + dz + 2.4)
        for dx in (-2.5, 2.5) for dz in (-4.0, 4.0)
    ])
    k_bbox = B(kx - 6.5, kx + 6.5, V6_Y_BACK - 24.3, V6_Y_BACK - 0.1, kz - 9.2, kz + 9.2)

    cx, cz = V6_C14_CX, V6_C14_CZ
    c_flange = rbox_y(cx - 25.0, cx + 25.0, V6_Y_BACK, V6_Y_BACK + 2.4, cz - 11.2, cz + 11.2, 2.5)
    for sx in (cx - V6_C14_SCREW_PITCH / 2, cx + V6_C14_SCREW_PITCH / 2):
        c_flange -= cyl_y(sx, V6_Y_BACK - 0.2, cz, 1.7, 3.0)
    c_body = c_flange + B(cx - 13.5, cx + 13.5, V6_Y_BACK - 21.5, V6_Y_BACK + 0.1, cz - 9.75, cz + 9.75)
    c_body -= B(cx - 11.2, cx + 11.2, V6_Y_BACK - 12.0, V6_Y_BACK + 3.0, cz - 7.5, cz + 7.5)
    c_pins = _union_all([
        B(cx - 7.8, cx - 5.8, V6_Y_BACK - 11.5, V6_Y_BACK + 0.5, cz - 4.8, cz - 1.0),
        B(cx + 5.8, cx + 7.8, V6_Y_BACK - 11.5, V6_Y_BACK + 0.5, cz - 4.8, cz - 1.0),
        B(cx - 1.0, cx + 1.0, V6_Y_BACK - 11.5, V6_Y_BACK + 0.5, cz + 1.2, cz + 5.2),
    ])
    c_screws = _union_all([
        cyl_y(sx, V6_Y_BACK + 2.4, cz, 2.7, 1.8) + cyl_y(sx, V6_Y_BACK - 5.6, cz, 1.4, 8.0)
        for sx in (cx - V6_C14_SCREW_PITCH / 2, cx + V6_C14_SCREW_PITCH / 2)
    ])
    c_bbox = B(cx - 13.5, cx + 13.5, V6_Y_BACK - 21.5, V6_Y_BACK - 0.1, cz - 9.75, cz + 9.75)
    return {
        "c14_body": c_body, "c14_pins": c_pins, "c14_screws": c_screws, "c14_bbox": c_bbox,
        "kcd1_body": k_body, "kcd1_rocker": k_rocker, "kcd1_pins": k_pins, "kcd1_bbox": k_bbox,
    }


def internal_xt60_v6():
    cx, cy, zs = V6_INT_XT60_CX, V6_INT_XT60_CY, V6_INT_XT60_Z_SPLIT
    return rbox_z(cx - 4.1, cx + 4.1, cy - 5.8, cy + 5.8, zs, zs + 11.0, 1.0), rbox_z(cx - 4.3, cx + 4.3, cy - 6.2, cy + 6.2, zs - 11.0, zs, 1.0)


def side_boards_v6():
    """打通后的全高左侧电控仓全套板卡实体 (ESP32, 6×LR7843, PCA9685, 2×INA3221, DS3231, MCP23017)。"""
    x_pcb = V6_SIDE_W - 3.2 - 3.5 - 1.6  # 36.2..37.8
    x_esp = V6_SIDE_W - 3.2 - 6.0 - 1.6  # 33.7..35.3
    x_mos_f = 20.0 - 1.6                 # 18.4..20.0
    mos = _union_all([B(xp, xp + 1.6, yc - 8.0, yc + 8.0, 14.0, 47.0) for xp in (x_pcb, x_mos_f) for yc in (-2.0, 15.5, 33.0)])
    esp = B(x_esp, x_esp + 1.6, 53.0, 104.4, 23.0, 51.3)
    pca = B(x_pcb, x_pcb + 1.6, 44.0, 104.0, 59.0, 84.0)
    ina = B(x_pcb, x_pcb + 1.6, -12.0, 20.0, 55.0, 93.0) + B(x_pcb - 12.0, x_pcb - 10.4, -12.0, 20.0, 55.0, 93.0)
    ds = B(x_pcb, x_pcb + 1.6, 65.0, 103.5, -19.5, 2.0)
    mcp = B(x_pcb, x_pcb + 1.6, V6_MCP_CY - 13.0, V6_MCP_CY + 13.0, V6_MCP_CZ - 10.5, V6_MCP_CZ + 10.5)
    return {"mos": mos, "esp": esp, "pca": pca, "ina": ina, "ds": ds, "mcp": mcp}


def internal_wires_v6():
    """v6.0 分体双刀 220V 三芯短线 (C14 → 4脚双刀 KCD1-104 同断火零线 → 明纬 L/N，PE 直连 ⏚) + 5.2V 16AWG 经底部拱窗直进左仓！"""
    cz = V6_C14_CZ
    kx, kz = V6_KCD1_CX, V6_KCD1_CZ
    cx, cy, zs = V6_INT_XT60_CX, V6_INT_XT60_CY, V6_INT_XT60_Z_SPLIT
    # 火线 L (棕): C14 L -> KCD1 进1 -> KCD1 出1 -> PSU L
    ac_l = _tube_along_points([(V6_C14_CX - 6.8, V6_Y_BACK - 21.5, cz - 2.0), (80.0, 82.0, kz + 4.0), (kx + 2.5, V6_Y_BACK - 24.3, kz + 4.0)], 1.3)
    ac_l += _tube_along_points([(kx - 2.5, V6_Y_BACK - 24.3, kz + 4.0), (82.0, 74.0, V6_PSU_Z_BASE + 19.0), (V6_PSU_X0 + 5.0, V6_PSU_Y0 + 84.0, V6_PSU_Z_BASE + 18.0)], 1.3)
    # 零线 N (蓝): C14 N -> KCD1 进2 -> KCD1 出2 -> PSU N (4脚双刀同时切断火线+零线，比单刀更安全!)
    ac_n = _tube_along_points([(V6_C14_CX + 6.8, V6_Y_BACK - 21.5, cz - 2.0), (82.0, 81.0, kz - 4.0), (kx + 2.5, V6_Y_BACK - 24.3, kz - 4.0)], 1.3)
    ac_n += _tube_along_points([(kx - 2.5, V6_Y_BACK - 24.3, kz - 4.0), (84.0, 68.0, V6_PSU_Z_BASE + 17.0), (V6_PSU_X0 + 5.0, V6_PSU_Y0 + 75.5, V6_PSU_Z_BASE + 18.0)], 1.3)
    # 地线 PE (黄绿): C14 中间脚直连 PSU ⏚ (绝不进开关!)
    ac_pe = _tube_along_points([(V6_C14_CX, V6_Y_BACK - 21.5, cz + 3.5), (104.0, 70.0, V6_PSU_Z_BASE + 20.0), (V6_PSU_X0 + 5.0, V6_PSU_Y0 + 67.0, V6_PSU_Z_BASE + 18.0)], 1.35)
    dc_red = _tube_along_points([
        (V6_PSU_X0 + 5.0, V6_PSU_Y0 + 34.0, V6_PSU_Z_BASE + 18.0),
        (56.0, 26.0, -48.0),
        (24.0, 26.0, -48.0),
        (cx, cy - 2.5, zs - 10.5),
    ], 1.65)
    dc_blk = _tube_along_points([
        (V6_PSU_X0 + 5.0, V6_PSU_Y0 + 50.0, V6_PSU_Z_BASE + 18.0),
        (56.0, 32.0, -52.0),
        (28.0, 32.0, -52.0),
        (cx, cy + 2.5, zs - 10.5),
    ], 1.65)
    return {"ac_l": ac_l, "ac_n": ac_n, "ac_pe": ac_pe, "dc_red": dc_red, "dc_blk": dc_blk}


def hl12c_buttons_v6():
    """6× 顶面 HL12C Ø12mm 3V 绿灯按钮 (精准坐落于 Z=104.0, X=v6_plug_x(i), Y=-16.5)。"""
    metals, caps, nuts = [], [], []
    for i in range(N):
        px = v6_plug_x(i)
        metals.append(cyl_z(px, RA_HL12C_Y, V6_SLOT_TOP_Z + 0.05, HL12C_BEZEL_R, HL12C_BEZEL_H) + cyl_z(px, RA_HL12C_Y, V6_SLOT_TOP_Z - HL12C_THREAD_L, HL12C_THREAD_R, HL12C_THREAD_L))
        caps.append(cyl_z(px, RA_HL12C_Y, V6_SLOT_TOP_Z + HL12C_BEZEL_H, HL12C_CAP_R, HL12C_DOME_H))
        nuts.append(Pos(px, RA_HL12C_Y, V6_SLOT_TOP_Z - 6.0) * extrude(RegularPolygon(HL12C_NUT_AF / math.sqrt(3.0), 6), amount=HL12C_NUT_T))
    return _union_all(metals), _union_all(caps), _union_all(nuts)
