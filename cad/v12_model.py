"""WifiRack v1.2 实拍标定 (±0.3mm) 生产级可 3D 打印建模。

解决 v1.1 的全部核心缺陷：
1. 严格按实拍正交图偏心标定：Type-C 偏正面 -3.32mm，电源键偏正面 -3.00mm (距后端 22.5mm)，
   并在设备模型上还原真实偏心与正面黑灯条防呆标识 (正面朝左)。
2. 彻底消除正面难看的穿通大槽与露出的蓝色舵机：
   - 舵机凸台止于 fx - 4.2mm，外罩窄缝仅 5.4mm (fx ± 2.7mm)，从正面 100% 看不到舵机机身与凸台；
   - 压指后方内置一体式遮光背板，正面看过去是干净的深色暗槽，绝不透光。
3. 1:1 真实建模白色 MG90S 单臂舵盘 + M2 中心轴螺丝 + M2 臂杆螺丝 + M3 合盖/背板螺丝，零悬空件！
"""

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

from v12_params import *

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
    return [(x, y) for x in (18.0, w - 18.0) for y in (0.0, Y_BACK - 18.0)]


def base_tray_screws(count=N):
    w = total_width(count)
    xs = (8.0, w - 8.0) if count <= 2 else (8.0, w / 2, w - 8.0)
    return [(x, y) for x in xs for y in (5.0, Y_BACK - 8.0)]


def spine_screws(count=N):
    w = total_width(count)
    return [(x, z) for x in (11.0, w - 11.0) for z in (16.0, 90.0)]


def base(count=N):
    """一体化深炭灰电控底座 (底面平放，零支撑打印)。"""
    w = total_width(count)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL
    floor_top = z0 + t

    b = B(0, w, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 6.0)

    # 28° 前倾控制面板
    front_cut = Plane.YZ * Polygon(
        (Y_FRONT - 2, z0 + 11.0),
        (Y_FRONT - 2, z1 + 2),
        (Y_DECK_FRONT, z1 + 2),
        align=None,
    )
    b -= Pos(-1, 0, 0) * extrude(front_cut, amount=w + 2)

    # 内部挖空
    b -= B(t, w - t, Y_DECK_FRONT + t, Y_BACK - t, floor_top, z1 + 1)
    b -= B(t + 3, w - t - 3, Y_FRONT + 5.5, Y_DECK_FRONT + t + 1, floor_top, z1 - 7.5)

    # 前倾面板 0.96" OLED 窗口 + 实体键
    if count >= 4:
        oled_cx = w * 0.5 - 14.0
        btn_cx = w * 0.5 + 18.0
        b -= Pos(oled_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Box(OLED_VIEW_W, 14.0, OLED_VIEW_H)
        b -= Pos(btn_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.6, 16.0)
        b += B(oled_cx - OLED_PCB_W / 2 - 2.5, oled_cx - OLED_PCB_W / 2, -12.0, -4.0, floor_top, -22.0)
        b += B(oled_cx + OLED_PCB_W / 2, oled_cx + OLED_PCB_W / 2 + 2.5, -12.0, -4.0, floor_top, -22.0)

    # 6 颗槽位对齐状态灯孔 + 灯条托台
    for i in range(count):
        b -= cyl_y(slot_cx(i, count), Y_FRONT - 2, z0 + 6.5, 2.0, 12.0)
    b += B(t + 4, w - t - 4, Y_FRONT + 5.5, Y_FRONT + 12.0, floor_top, z0 + 4.5)

    # 背部 I/O 开孔与百叶散热
    if count >= 2:
        b -= cyl_y(26.0, Y_BACK - t - 2, z0 + 18.0, 4.2, t + 4)
        b -= B(42.0, 56.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 11.0, z0 + 25.0)
        b -= B(68.0, 80.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 21.0)
        b -= B(92.0, 108.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 22.0)
        for x in range(128, int(w) - 18, 8):
            b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 10.0, z0 + 28.0)

    # 内部 4 块电路板真实 M2 安装立柱 (4.0mm 高)
    if count >= 4:
        standoffs = [
            (20.0, 16.0), (68.0, 16.0), (20.0, 40.0), (68.0, 40.0),
            (88.0, 18.0), (116.0, 34.0),
            (138.0, 18.0), (138.0 + PCA_HOLE_X, 18.0),
            (138.0, 18.0 + PCA_HOLE_Y), (138.0 + PCA_HOLE_X, 18.0 + PCA_HOLE_Y),
            (28.0, 84.0), (w - 28.0, 84.0), (28.0, 112.0), (w - 28.0, 112.0),
        ]
        for px, py in standoffs:
            post = cyl_z(px, py, floor_top - 0.1, 3.0, 4.1)
            post -= cyl_z(px, py, floor_top + 0.5, M2_TAP_R, 4.0)
            b += post

    # 底部脚垫凹槽
    for fx, fy in feet_xy(count):
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 6 颗 M3 杯头合盖沉孔立柱
    for sx, sy in base_tray_screws(count):
        b += cyl_z(sx, sy, floor_top - 0.1, 4.2, BASE_H - t + 0.1)
        b -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, BASE_H + 2.0)
        b -= cyl_z(sx, sy, z0 - 0.5, M3_HEAD_R, 4.5)

    return b


def tray(count=N):
    """一体化 6 槽座 + 实拍偏心 (-3.32mm) 磁吸下沉井 + KW11-3Z 微动座 + 遮光防透立式舵机架。"""
    w = total_width(count)

    deck = B(0, w, Y_DECK_FRONT, Y_BACK, -FLOOR_T, 0.0)
    deck = fillet(deck.edges().filter_by(Axis.Z), 6.0)

    # 向下 2mm 定位子口 (避让 base 6 根 M3 螺柱)
    lip_outer = B(
        BASE_WALL + PRINT_TOL, w - BASE_WALL - PRINT_TOL,
        Y_DECK_FRONT + BASE_WALL + PRINT_TOL, Y_BACK - BASE_WALL - PRINT_TOL,
        -FLOOR_T - LIP_H, -FLOOR_T,
    )
    lip_inner = B(
        BASE_WALL + PRINT_TOL + 2.4, w - BASE_WALL - PRINT_TOL - 2.4,
        Y_DECK_FRONT + BASE_WALL + PRINT_TOL + 2.4, Y_BACK - BASE_WALL - PRINT_TOL - 2.4,
        -FLOOR_T - LIP_H - 1.0, -FLOOR_T + 1.0,
    )
    lip = lip_outer - lip_inner
    for sx, sy in base_tray_screws(count):
        lip -= cyl_z(sx, sy, -FLOOR_T - LIP_H - 1.0, 4.7, LIP_H + 2.0)
    deck += lip

    cradle = B(0, w, Y_DECK_FRONT, Y_SPINE_FRONT, 0.0, DIVIDER_H)
    cradle = fillet(cradle.edges().filter_by(Axis.Z), 6.0)
    cradle -= B(-1, w + 1, Y_DECK_FRONT - 1, 26.0, FRONT_LIP_H, DIVIDER_H + 2)
    slope = Plane.YZ * Polygon((26.0, FRONT_LIP_H), (36.0, DIVIDER_H + 1), (25.0, DIVIDER_H + 1), align=None)
    cradle -= Pos(-1, 0, 0) * extrude(slope, amount=w + 2)

    body = deck + cradle

    for i in range(count):
        c = slot_cx(i, count)
        px = plug_x(i, count)   # 真实偏心 -3.32mm 的 Type-C 轴线
        fx = finger_x(i, count) # 真实偏心 -3.00mm 的电源键/压指轴线

        # 槽腔 + 顶部 45° 喇叭口导向倒角
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, 0.0, SLOT_Y, 0.0, DIVIDER_H + 2)
        for sign in (-1, 1):
            body -= Pos(c + sign * (SLOT_X / 2), SLOT_Y / 2, DIVIDER_H) * Rot(0, 45, 0) * Box(3.2, SLOT_Y + 2, 3.2)

        # ---- 偏心磁吸 Type-C 下沉井 (居中于 px = c - 3.32mm！) ----
        body -= B(px - 5.6, px + 5.6, PLUG_Y - 8.5, PLUG_Y + 8.5, -MAG_WELL_D, 1.0)
        body -= B(
            px - MAG_HEAD_T / 2 - PRINT_TOL, px + MAG_HEAD_T / 2 + PRINT_TOL,
            PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL, PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
            -FLOOR_T - 1.0, -MAG_WELL_D + 0.5,
        )
        # 磁吸压座 2×M2 固定孔 (跟随 px 偏心)
        for dx in (-7.5, 7.5):
            body -= cyl_z(px + dx, PLUG_Y, -FLOOR_T - 0.5, M2_TAP_R, FLOOR_T - 0.5)

        # ---- KW11-3Z 微动开关安装双耳 (按 9.5mm 实测孔距) ----
        sw_sx, sw_sy, sw_sz = SW_BODY
        body -= B(c - 2.6, c + 2.6, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1.0, 1.0)
        for sign in (-1, 1):
            wx0, wx1 = sorted((c + sign * (sw_sx / 2 + PRINT_TOL), c + sign * (sw_sx / 2 + PRINT_TOL + 2.4)))
            body += B(wx0, wx1, SW_Y - 9.0, SW_Y + 9.0, -FLOOR_T - sw_sz - 1.5, -FLOOR_T)
        for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
            body -= cyl_x(c - 7.0, SW_Y + dy, -FLOOR_T - 5.2, M2_CLEAR_R, 14.0)

        # ---- 立式 MG90S 舵机架 (对齐偏心压指 fx = c - 3.00mm，45° 拱顶无支撑打印) ----
        sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2  # 59.5 mm
        pl_x0 = fx + SV_REL_X0 + SV_EAR_POS + SV_EAR_T  # fx - 12.7 mm
        pl_x1 = pl_x0 + 4.0                             # fx - 8.7 mm
        plate = B(pl_x0, pl_x1, SHAFT_Y - 8.2, SHAFT_Y + 8.2, 0.0, sv_zc + SV_EAR_L / 2 + 3.5)
        plate += B(pl_x0 - 3.0, pl_x1 + 2.0, SHAFT_Y - 8.2, SHAFT_Y + 8.2, 0.0, 26.0)
        cut_y0, cut_y1 = SHAFT_Y - SV_W / 2 - PRINT_TOL, SHAFT_Y + SV_W / 2 + PRINT_TOL
        cut_z0, cut_z1 = sv_zc - SV_L / 2 - PRINT_TOL, sv_zc + SV_L / 2 + PRINT_TOL
        plate -= B(pl_x0 - 4.0, pl_x1 + 3.0, cut_y0, cut_y1, cut_z0, cut_z1)
        arch = Plane.YZ * Polygon(
            (cut_y0, cut_z1 - 0.1), (cut_y1, cut_z1 - 0.1),
            (SHAFT_Y, cut_z1 + (cut_y1 - cut_y0) / 2), align=None,
        )
        plate -= Pos(pl_x0 - 4.0, 0, 0) * extrude(arch, amount=11.0)
        for dz in (-SV_HOLE_SPAN / 2, SV_HOLE_SPAN / 2):
            plate -= cyl_x(pl_x0 - 1.0, SHAFT_Y, sv_zc + dz, M2_TAP_R, 6.0)
        body += plate

        # 压指后方一体式遮光背板 (彻底消除从前缝看穿机身的问题！位于 Y = 124.5..126.5)
        body += B(fx - 4.5, fx + 4.5, 124.5, 126.5, 0.0, 106.0)

        # 舵机走线穿孔
        body -= cyl_z(fx - 18.0, Y_BACK - 14.0, -FLOOR_T - 1.0, 4.0, FLOOR_T + 2.0)

    # 后脊定位止口 + 左右 2 根 M3 热熔螺母立柱
    sp_lip = B(3.05, w - 3.05, Y_SPINE_FRONT + 3.05, Y_BACK - 3.05, 0.0, 4.0)
    sp_lip -= B(5.5, w - 5.5, Y_SPINE_FRONT + 5.5, Y_BACK - 5.5, -1.0, 5.0)
    body += sp_lip

    for sx in (11.0, w - 11.0):
        pillar = B(sx - 4.5, sx + 4.5, Y_BACK - 11.0, Y_BACK - 3.05, 0.0, 98.0)
        for sz in (16.0, 90.0):
            pillar -= cyl_y(sx, Y_BACK - 10.0, sz, M3_INSERT_R, 8.0)
        body += pillar

    # 6 颗 M3 合盖热熔螺母孔
    for sx, sy in base_tray_screws(count):
        body -= cyl_z(sx, sy, -FLOOR_T - 0.5, M3_INSERT_R, FLOOR_T - 0.5)

    return body


def spine_cover(count=N):
    """一体化极简后脊外罩 (顶面朝下倒扣零支撑打印；前壁仅开 5.4mm 极窄暗槽，100% 隐藏舵机)。"""
    w = total_width(count)
    t = 2.8
    shell = B(0, w, Y_SPINE_FRONT, Y_BACK, 0.0, SPINE_H)
    shell = fillet(shell.edges().filter_by(Axis.Z), 6.0)

    for poly in (
        ((Y_SPINE_FRONT - 1, SPINE_H - 6.0), (Y_SPINE_FRONT - 1, SPINE_H + 1), (Y_SPINE_FRONT + 6.0, SPINE_H + 1)),
        ((Y_BACK + 1, SPINE_H - 6.0), (Y_BACK + 1, SPINE_H + 1), (Y_BACK - 6.0, SPINE_H + 1)),
    ):
        shell -= Pos(-1, 0, 0) * extrude(Plane.YZ * Polygon(*poly, align=None), amount=w + 2)

    shell -= B(t, w - t, Y_SPINE_FRONT + t, Y_BACK - t, -1.0, SPINE_H - t)

    # 前壁仅开 5.4mm 极窄压指暗槽 (精确对准偏心 fx，且从 Z=58 开始，彻底遮盖舵机凸台！)
    for i in range(count):
        fx = finger_x(i, count)
        shell -= B(fx - 2.7, fx + 2.7, Y_SPINE_FRONT - 1.0, Y_SPINE_FRONT + t + 1.5, 58.0, 105.0)
        # 顶部极简细长散热缝
        c = slot_cx(i, count)
        shell -= B(c - 8.0, c + 8.0, Y_BACK - 16.0, Y_BACK - 13.5, SPINE_H - 4.0, SPINE_H + 1.0)

    for sx, sz in spine_screws(count):
        shell -= cyl_y(sx, Y_BACK - t - 2.0, sz, M3_CLEAR_R, t + 4.0)
        shell -= cyl_y(sx, Y_BACK - 1.5, sz, M3_HEAD_R, 2.5)

    return shell


def mag_dock_clamp():
    """槽底偏心磁吸 Type-C 压座 (2×M2 螺丝锁入 tray 下方)。"""
    h = B(-10.5, 10.5, PLUG_Y - 10.0, PLUG_Y + 10.0, -FLOOR_T - MAG_HEAD_H - 2.5, -FLOOR_T)
    h -= B(
        -MAG_HEAD_T / 2 - PRINT_TOL, MAG_HEAD_T / 2 + PRINT_TOL,
        PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL, PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
        -FLOOR_T - MAG_HEAD_H, -FLOOR_T + 1.0,
    )
    h -= cyl_z(0, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 3.5, 2.4, 4.5)
    for dx in (-7.5, 7.5):
        h -= cyl_z(dx, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 3.5, M2_CLEAR_R, MAG_HEAD_H + 4.5)
    return h


def press_finger():
    """隐形短压指 (X = -2.2..+2.2，背面直接贴合真实白色 MG90S 舵盘，侧面平放打印)。"""
    f = cyl_x(-2.2, 0, 0, 3.6, 4.4)
    f += B(-2.1, 2.1, -ARM_LEN - 2.4, 0.0, -2.2, 2.2)
    f += B(-2.2, 2.2, -ARM_LEN - 2.5, -ARM_LEN + 2.5, -(PAD_DROP - PAD_T), 2.0)
    # 中心 M2 过孔 + 4–14mm 通用 M2 舵盘锁紧长槽
    f -= cyl_x(-3.0, 0, 0, M2_CLEAR_R, 6.0)
    f -= B(-3.0, 3.0, -14.5, -4.0, -1.15, 1.15)
    return f


def servo_horn():
    """真实 MG90S 白色单臂塑料舵盘 (紧贴压指左侧 X = -4.2..-2.2，彻底消除悬空感！)。"""
    h = cyl_x(-4.2, 0, 0, 3.8, 2.0)
    h += B(-4.2, -2.2, -16.0, 0.0, -2.0, 2.0)
    h -= cyl_x(-4.5, 0, 0, 1.1, 3.0)
    return h


def finger_screws():
    """压指与白色舵盘之间的 2 颗真实不锈钢 M2 锁紧螺丝 (中心轴 M2×3 + 臂杆 M2×6)。"""
    s1 = cyl_x(-4.8, 0, 0, 1.0, 7.4) + cyl_x(2.2, 0, 0, 1.9, 1.4)
    s2 = cyl_x(-4.8, -10.0, 0, 1.0, 7.4) + cyl_x(2.2, -10.0, 0, 1.9, 1.4)
    return s1 + s2


def pad():
    return cyl_z(0.0, -ARM_LEN, -PAD_DROP, PAD_R, PAD_T)


def servo(fx=0.0):
    """立式 MG90S 金属齿舵机精确包络 (轴心在 fx，机身止于 fx - 8.2，完全藏在窄缝左侧后方！)。"""
    sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
    x0 = fx + SV_REL_X0
    s = B(x0, x0 + SV_H, SHAFT_Y - SV_W / 2, SHAFT_Y + SV_W / 2, sv_zc - SV_L / 2, sv_zc + SV_L / 2)
    s += B(
        x0 + SV_EAR_POS, x0 + SV_EAR_POS + SV_EAR_T,
        SHAFT_Y - SV_W / 2, SHAFT_Y + SV_W / 2,
        sv_zc - SV_EAR_L / 2, sv_zc + SV_EAR_L / 2,
    )
    # 输出轴圆台 (fx - 8.2 .. fx - 4.2) 与铜花键 (fx - 4.2 .. fx - 2.0，直接插入白色舵盘！)
    s += cyl_x(x0 + SV_H, SHAFT_Y, SHAFT_Z, 5.5, SV_BOSS_H)
    s += cyl_x(x0 + SV_H + SV_BOSS_H, SHAFT_Y, SHAFT_Z, 2.3, SV_SPLINE_H)
    return s


def mag_plug(px=0.0):
    """偏心底部磁吸 Type-C 线头 (居中于 px = c - 3.32mm)。"""
    p = B(
        px - MAG_HEAD_T / 2, px + MAG_HEAD_T / 2,
        PLUG_Y - MAG_HEAD_W / 2, PLUG_Y + MAG_HEAD_W / 2,
        -FLOOR_T - MAG_HEAD_H, -MAG_WELL_D,
    )
    return p + cyl_z(px, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 7.0, 1.8, 7.0)


def microswitch(c=0.0):
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -FLOOR_T - sz, -FLOOR_T)
    lever = Pos(c, SW_Y - 8.5, -FLOOR_T + 0.2) * Rot(10, 0, 0) * B(-2, 2, 0, 16, -0.3, 0.3)
    return s + lever + cyl_x(c - 1.5, SW_Y + 6.5, -1.0, 2.0, 3.0)


def device():
    """华为随行 WiFi 3 Pro 实拍标定 1:1 模型 (含正面朝左灯条、底部偏心 -3.32mm 磁吸头)。"""
    d = B(-DEV_T / 2, DEV_T / 2, 0, DEV_L, 0, DEV_W)
    d = fillet(d.edges().filter_by(Axis.X), DEV_CORNER_R)
    d = fillet(d.edges().filter_by(Axis.Y), DEV_EDGE_R)
    # 底部偏心 -3.32mm 常驻磁吸 Type-C 吸头 (突出 2.8mm)
    tip = B(PLUG_X_OFF - 3.4, PLUG_X_OFF + 3.4, PLUG_FROM_END - 5.4, PLUG_FROM_END + 5.4, -MAG_TIP_OUT, 0.5)
    return d + tip


def device_led_strip():
    """正面 (-X) 标志性黑色亮面信号/电量指示灯条 (防呆方向标识：正面朝左)。"""
    return B(-DEV_T / 2 - 0.15, -DEV_T / 2 + 0.3, 0.5, 68.0, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2)


def device_button():
    """顶边偏心 (-3.00mm，距后端 22.5mm) 实拍标定电源键。"""
    by = DEV_L - BTN_FROM_REAR
    return B(BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2, by - BTN_LEN / 2, by + BTN_LEN / 2, DEV_W - 0.01, BTN_Z)


def oled_module(count=N):
    w = total_width(count)
    return Pos(w * 0.5 - 14.0, -13.2, -19.0) * Rot(-28, 0, 0) * Box(OLED_VIEW_W, 2.2, OLED_VIEW_H)


def ui_button(count=N):
    w = total_width(count)
    return Pos(w * 0.5 + 18.0, -13.5, -19.2) * Rot(-28, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.2, 4.0)


def foot():
    return cyl_z(0, 0, -FLOOR_T - BASE_H - 3.5, 5.8, 4.5)


def case_screws(count=N):
    """全部 10 颗真实外部 M3 不锈钢锁紧螺丝 (底部 6 颗 M3×12 + 背板 4 颗 M3×10)。"""
    parts = []
    z0 = -FLOOR_T - BASE_H
    for sx, sy in base_tray_screws(count):
        parts.append(cyl_z(sx, sy, z0 + 0.5, 2.7, 3.0) + cyl_z(sx, sy, z0 + 3.5, 1.5, 10.0))
    for sx, sz in spine_screws(count):
        parts.append(cyl_y(sx, Y_BACK - 1.5, sz, 2.7, 2.0) + cyl_y(sx, Y_BACK - 10.0, sz, 1.5, 8.5))
    out = parts[0]
    for p in parts[1:]:
        out += p
    return out


def boards(count=N):
    w = total_width(count)
    z = -FLOOR_T - BASE_H + BASE_WALL + 4.0
    return {
        "esp32": (
            B(16, 72, 12, 44, z, z + 1.6) + B(34, 52, 16, 36, z + 1.6, z + 5.0),
            "#1e3a5f", "ESP32-WROOM-32 主控",
            "锁于底座左前 4 颗 M2 立柱上；负责 SSID 扫描闭环、定时调度与 Web H5 服务。",
        ),
        "ds3231": (
            B(84, 122, 14, 36, z, z + 1.6) + cyl_z(103, 25, z + 1.6, 8.5, 4.5),
            "#0f5132", "DS3231 RTC 时钟模块",
            "锁于底座中前 2 颗 M2 立柱上；带 CR2032 纽扣电池，断电断网精准保时。",
        ),
        "pca9685": (
            B(135, 197, 15, 40, z, z + 1.6) + B(137, 195, 17, 25, z + 1.6, z + 9.0),
            "#1b5e20", "PCA9685 舵机驱动板",
            "按 56×19mm 实测孔距锁于底座右前 4 颗立柱；OE 接 GPIO5+10k 上拉防抖。",
        ),
        "mos_array": (
            B(24, w - 24, 80, 116, z, z + 1.6) + B(28, w - 28, 86, 100, z + 1.6, z + 8.0),
            "#5c3d7a", "6 路高边 MOS 充电板",
            "锁于底座后部 4 颗立柱，带 PPTC 自恢复保险丝与 4.75V 欠压卸载保护。",
        ),
        "dc_inlet": (
            cyl_y(26.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 18.0, 4.2, 16.0),
            "#2c3539", "DC5525 5V/10A 电源座",
            "锁紧于背板开孔，独立 5V 大电流母线输入。",
        ),
    }
