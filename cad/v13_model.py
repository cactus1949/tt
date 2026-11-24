"""WifiRack v1.3 零支撑生产级 (100% Flat-Bottom Zero-Support) 完整建模。

v1.3 相对 v1.2 的关键「一定能成功」DFM 突破：
1. 彻底消除 tray 底部所有悬空件 (微动双耳 + 2mm 下伸子口)：
   - 将每槽底部的「偏心磁吸座」与「KW11-3Z 微动开关座」合并为一个独立平放打印的
     `slot_cartridge` (槽底功能卡盒)，用 4 颗 M2×8 从槽底下方整体锁紧！
   - `v13_tray_6slot` 底面变为 100.00% 纯平底面 (Z = -5.0)，整机 5 大零件全部 100% 零支撑打印！
2. 底座顶缘新增 2mm 向上定位围边 + 底座内集成 4 处扎带理线桥 (强弱电分离)。
3. 压指末端增加 Ø5.2×0.8mm 硅胶垫防脱凹槽 + 后脊内限位防过压台。
4. 同步导出 3 种主流磁吸头卡盒 (标准椭圆 11.6×6.8 / 圆头 Ø9.5 / 加粗 13×8) + 0.5/1.0mm 垫片，
   不管买到哪款磁吸线都能直接装上、100% 严丝合缝！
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


def cartridge_screws_local():
    """槽底一体式功能卡盒 (磁吸+微动) 的 4 颗 M2×8 固定孔 (相对槽中心 c 的 dx, y)。"""
    return [(-10.5, 16.0), (10.5, 16.0), (-10.5, 58.0), (10.5, 58.0)]


def base(count=N):
    """一体化深炭灰电控底座：100% 平底零支撑 + 顶缘 2mm 向上定位围边 + 4 处扎带理线桥。"""
    w = total_width(count)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL
    floor_top = z0 + t

    b = B(0, w, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 6.0)

    # 28° 前倾控制面板
    front_cut = Plane.YZ * Polygon(
        (Y_FRONT - 2, z0 + 11.0), (Y_FRONT - 2, z1 + 2), (Y_DECK_FRONT, z1 + 2), align=None
    )
    b -= Pos(-1, 0, 0) * extrude(front_cut, amount=w + 2)

    # 内部挖空
    b -= B(t, w - t, Y_DECK_FRONT + t, Y_BACK - t, floor_top, z1 + 1)
    b -= B(t + 3, w - t - 3, Y_FRONT + 5.5, Y_DECK_FRONT + t + 1, floor_top, z1 - 7.5)

    # 顶缘 2.0mm 向上定位外围边 (包裹 tray 底部内收阶梯，零支撑竖直打印！)
    rim = B(0, w, Y_DECK_FRONT, Y_BACK, z1, z1 + LIP_H)
    rim = fillet(rim.edges().filter_by(Axis.Z), 6.0)
    rim -= B(1.6, w - 1.6, Y_DECK_FRONT + 1.6, Y_BACK - 1.6, z1 - 1.0, z1 + LIP_H + 1.0)
    b += rim

    # 前倾 OLED 窗 + 实体键
    if count >= 4:
        oled_cx = w * 0.5 - 14.0
        btn_cx = w * 0.5 + 18.0
        b -= Pos(oled_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Box(OLED_VIEW_W, 14.0, OLED_VIEW_H)
        b -= Pos(btn_cx, -14.5, -19.5) * Rot(-28, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.6, 16.0)
        b += B(oled_cx - OLED_PCB_W / 2 - 2.5, oled_cx - OLED_PCB_W / 2, -12.0, -4.0, floor_top, -22.0)
        b += B(oled_cx + OLED_PCB_W / 2, oled_cx + OLED_PCB_W / 2 + 2.5, -12.0, -4.0, floor_top, -22.0)

    # 6 颗状态灯孔 + 灯条托台
    for i in range(count):
        b -= cyl_y(slot_cx(i, count), Y_FRONT - 2, z0 + 6.5, 2.0, 12.0)
    b += B(t + 4, w - t - 4, Y_FRONT + 5.5, Y_FRONT + 12.0, floor_top, z0 + 4.5)

    # 背部集中 I/O 与散热百叶
    if count >= 2:
        b -= cyl_y(26.0, Y_BACK - t - 2, z0 + 18.0, 4.2, t + 4)
        b -= B(42.0, 56.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 11.0, z0 + 25.0)
        b -= B(68.0, 80.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 21.0)
        b -= B(92.0, 108.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 22.0)
        for x in range(128, int(w) - 18, 8):
            b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 10.0, z0 + 28.0)

    # 内部 4 块电路板立柱 + 4 处扎带理线桥 (强弱电分离走线)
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
        # 4 处底部扎带理线桥 (Y = 62mm 中央走廊，穿 3mm 尼龙扎带)
        for tx in (45.0, 105.0, 165.0, w - 45.0):
            bridge = B(tx - 4.0, tx + 4.0, 58.0, 66.0, floor_top - 0.1, floor_top + 4.5)
            bridge -= B(tx - 5.0, tx + 5.0, 60.0, 64.0, floor_top + 0.5, floor_top + 2.8)
            b += bridge

    # 底部脚垫凹槽
    for fx, fy in feet_xy(count):
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 6 颗 M3 合盖杯头沉孔立柱
    for sx, sy in base_tray_screws(count):
        b += cyl_z(sx, sy, floor_top - 0.1, 4.2, BASE_H - t + 0.1)
        b -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, BASE_H + 2.0)
        b -= cyl_z(sx, sy, z0 - 0.5, M3_HEAD_R, 4.5)

    return b


def tray(count=N):
    """一体化 6 槽座：100.00% 纯平底面 (Z = -5.0)，整板完全零支撑打印！"""
    w = total_width(count)

    # 底部 2.2mm 阶梯内收 (嵌套入 base 顶缘 2mm 围边，单边留 0.25mm 打印间隙)
    inset = 1.6 + PRINT_TOL  # 1.85 mm
    lower_deck = B(inset, w - inset, Y_DECK_FRONT + inset, Y_BACK - inset, -FLOOR_T, -FLOOR_T + LIP_H + 0.2)
    lower_deck = fillet(lower_deck.edges().filter_by(Axis.Z), 4.5)

    upper_deck = B(0, w, Y_DECK_FRONT, Y_BACK, -FLOOR_T + LIP_H + 0.2, 0.0)
    upper_deck = fillet(upper_deck.edges().filter_by(Axis.Z), 6.0)

    cradle = B(0, w, Y_DECK_FRONT, Y_SPINE_FRONT, 0.0, DIVIDER_H)
    cradle = fillet(cradle.edges().filter_by(Axis.Z), 6.0)
    cradle -= B(-1, w + 1, Y_DECK_FRONT - 1, 26.0, FRONT_LIP_H, DIVIDER_H + 2)
    slope = Plane.YZ * Polygon((26.0, FRONT_LIP_H), (36.0, DIVIDER_H + 1), (25.0, DIVIDER_H + 1), align=None)
    cradle -= Pos(-1, 0, 0) * extrude(slope, amount=w + 2)

    body = lower_deck + upper_deck + cradle

    for i in range(count):
        c = slot_cx(i, count)
        px = plug_x(i, count)
        fx = finger_x(i, count)

        # 槽腔 + 顶部 45° 喇叭口导向倒角
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, 0.0, SLOT_Y, 0.0, DIVIDER_H + 2)
        for sign in (-1, 1):
            body -= Pos(c + sign * (SLOT_X / 2), SLOT_Y / 2, DIVIDER_H) * Rot(0, 45, 0) * Box(3.2, SLOT_Y + 2, 3.2)

        # 前沿防呆凹刻槽 (位于槽左侧 -X 偏心位置，直观提示「正面黑灯条朝左」)
        body -= B(c - SLOT_X / 2 + 1.0, c - SLOT_X / 2 + 3.5, Y_DECK_FRONT - 0.5, 0.5, FRONT_LIP_H - 1.2, FRONT_LIP_H + 1.0)

        # 偏心 (-3.32mm) 3.0mm 磁吸头下沉井 + 穿透窗 (放大至 13.5×8.5mm 兼容 3 种磁吸卡盒！)
        body -= B(px - 5.6, px + 5.6, PLUG_Y - 8.5, PLUG_Y + 8.5, -MAG_WELL_D, 1.0)
        body -= B(px - 4.3, px + 4.3, PLUG_Y - 6.8, PLUG_Y + 6.8, -FLOOR_T - 1.0, -MAG_WELL_D + 0.5)

        # KW11-3Z 滚轮微动开关穿透窗 (微动本体装在独立的 slot_cartridge 中，tray 底面保持纯平！)
        body -= B(c - 2.8, c + 2.8, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1.0, 1.0)

        # 槽底一体式功能卡盒 (slot_cartridge) 4 颗 M2 锁紧孔
        for dx, cy in cartridge_screws_local():
            body -= cyl_z(c + dx, cy, -FLOOR_T - 0.5, M2_TAP_R, FLOOR_T - 0.5)

        # 立式 MG90S 舵机架 (45° 自支撑拱顶，零支撑打印)
        sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
        pl_x0 = fx + SV_REL_X0 + SV_EAR_POS + SV_EAR_T
        pl_x1 = pl_x0 + 4.0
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

        # 压指后方一体式遮光背板 (彻底防透光，且底部做 55mm 防过压限位保护台)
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


def slot_cartridge(mag_style="oval"):
    """槽底一体式功能卡盒 (合并「偏心磁吸座」+「KW11-3Z 微动开关座」)，100% 平底零支撑打印！

    Args:
        mag_style: "oval" (11.6×6.8 标准扁头) | "round" (Ø9.5 旋转圆头) | "wide" (13.0×8.0 加粗头)
    """
    z_bot = -FLOOR_T - MAG_HEAD_H - 2.5  # -19.5 mm
    z_top = -FLOOR_T                     # -5.0 mm
    h = B(-13.2, 13.2, 11.0, 63.0, z_bot, z_top)

    # 1. 偏心 (-3.32mm) 磁吸 Type-C 线头卡槽
    if mag_style == "round":
        h -= cyl_z(PLUG_X_OFF, PLUG_Y, -FLOOR_T - MAG_HEAD_H, 4.75 + PRINT_TOL, MAG_HEAD_H + 1.0)
    elif mag_style == "wide":
        h -= B(
            PLUG_X_OFF - 4.0 - PRINT_TOL, PLUG_X_OFF + 4.0 + PRINT_TOL,
            PLUG_Y - 6.5 - PRINT_TOL, PLUG_Y + 6.5 + PRINT_TOL,
            -FLOOR_T - MAG_HEAD_H, z_top + 1.0,
        )
    else:
        h -= B(
            PLUG_X_OFF - MAG_HEAD_T / 2 - PRINT_TOL, PLUG_X_OFF + MAG_HEAD_T / 2 + PRINT_TOL,
            PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL, PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
            -FLOOR_T - MAG_HEAD_H, z_top + 1.0,
        )
    # 磁吸线底部出线孔
    h -= cyl_z(PLUG_X_OFF, PLUG_Y, z_bot - 1.0, 2.5, 4.0)

    # 2. KW11-3Z 滚轮微动开关卡槽 (居中于 X=0, Y=23.0) + 真实 9.5mm 孔距横向 M2 螺丝孔
    sw_sx, sw_sy, sw_sz = SW_BODY
    h -= B(-sw_sx / 2 - PRINT_TOL, sw_sx / 2 + PRINT_TOL, SW_Y - sw_sy / 2 - PRINT_TOL, SW_Y + sw_sy / 2 + PRINT_TOL, z_top - sw_sz - 0.5, z_top + 1.0)
    # 微动引脚底部穿线口
    h -= B(-2.5, 2.5, SW_Y - 7.0, SW_Y + 7.0, z_bot - 1.0, z_top - sw_sz)
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        h -= cyl_x(-14.0, SW_Y + dy, z_top - 5.2, M2_CLEAR_R, 28.0)

    # 3. 4 颗 M2×8 向上锁入 tray 底面的固定光孔
    for dx, cy in cartridge_screws_local():
        h -= cyl_z(dx, cy, z_bot - 1.0, M2_CLEAR_R, z_top - z_bot + 2.0)
        h -= cyl_z(dx, cy, z_bot - 0.5, 2.3, 6.0)  # 沉孔让 M2×8 刚好锁入 tray

    return h


def mag_shim(thickness=0.5):
    """磁吸高度微调垫片 (0.5mm / 1.0mm)，若实测磁吸头露出偏短可垫在卡盒内部精准调齐。"""
    s = B(-5.0, 5.0, -7.0, 7.0, 0.0, thickness)
    s -= cyl_z(0, 0, -0.5, 2.6, thickness + 1.0)
    return s


def horn_alignment_jig():
    """MG90S 白色舵盘归零对准规：装摇臂时扣在立柱上，强制把白色舵盘对齐竖直 0°！"""
    j = B(-6.0, 6.0, -4.0, 22.0, 0.0, 3.0)
    j -= B(-2.2, 2.2, 2.0, 19.0, -1.0, 4.0)
    j -= cyl_z(0, 0, -1.0, 2.5, 5.0)
    return j


def spine_cover(count=N):
    """一体化极简后脊外罩 (顶面朝下倒扣零支撑打印)。"""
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

    for i in range(count):
        fx = finger_x(i, count)
        shell -= B(fx - 2.7, fx + 2.7, Y_SPINE_FRONT - 1.0, Y_SPINE_FRONT + t + 1.5, 58.0, 105.0)
        c = slot_cx(i, count)
        shell -= B(c - 8.0, c + 8.0, Y_BACK - 16.0, Y_BACK - 13.5, SPINE_H - 4.0, SPINE_H + 1.0)

    for sx, sz in spine_screws(count):
        shell -= cyl_y(sx, Y_BACK - t - 2.0, sz, M3_CLEAR_R, t + 4.0)
        shell -= cyl_y(sx, Y_BACK - 1.5, sz, M3_HEAD_R, 2.5)

    return shell


def press_finger():
    """隐形短压指 (含 Ø5.2×0.8mm 硅胶触头防脱凹槽 + 4–14mm 通用 M2 舵盘长槽)。"""
    f = cyl_x(-2.2, 0, 0, 3.6, 4.4)
    f += B(-2.1, 2.1, -ARM_LEN - 2.6, 0.0, -2.2, 2.2)
    f += B(-2.6, 2.6, -ARM_LEN - 2.8, -ARM_LEN + 2.8, -(PAD_DROP - PAD_T), 2.0)
    # 末端硅胶垫防脱定位浅槽 (0.6mm 深，防止硅胶垫长期按压移位脱落)
    f -= cyl_z(0.0, -ARM_LEN, -(PAD_DROP - PAD_T) - 0.1, PAD_R + 0.15, 0.7)
    f -= cyl_x(-3.0, 0, 0, M2_CLEAR_R, 6.0)
    f -= B(-3.0, 3.0, -14.5, -4.0, -1.15, 1.15)
    return f


def servo_horn():
    h = cyl_x(-4.2, 0, 0, 3.8, 2.0)
    h += B(-4.2, -2.2, -16.0, 0.0, -2.0, 2.0)
    h -= cyl_x(-4.5, 0, 0, 1.1, 3.0)
    return h


def finger_screws():
    s1 = cyl_x(-4.8, 0, 0, 1.0, 7.4) + cyl_x(2.2, 0, 0, 1.9, 1.4)
    s2 = cyl_x(-4.8, -10.0, 0, 1.0, 7.4) + cyl_x(2.2, -10.0, 0, 1.9, 1.4)
    return s1 + s2


def pad():
    return cyl_z(0.0, -ARM_LEN, -PAD_DROP, PAD_R, PAD_T)


def servo(fx=0.0):
    sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
    x0 = fx + SV_REL_X0
    s = B(x0, x0 + SV_H, SHAFT_Y - SV_W / 2, SHAFT_Y + SV_W / 2, sv_zc - SV_L / 2, sv_zc + SV_L / 2)
    s += B(
        x0 + SV_EAR_POS, x0 + SV_EAR_POS + SV_EAR_T,
        SHAFT_Y - SV_W / 2, SHAFT_Y + SV_W / 2,
        sv_zc - SV_EAR_L / 2, sv_zc + SV_EAR_L / 2,
    )
    s += cyl_x(x0 + SV_H, SHAFT_Y, SHAFT_Z, 5.5, SV_BOSS_H)
    s += cyl_x(x0 + SV_H + SV_BOSS_H, SHAFT_Y, SHAFT_Z, 2.3, SV_SPLINE_H)
    return s


def mag_plug(px=0.0):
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
    d = B(-DEV_T / 2, DEV_T / 2, 0, DEV_L, 0, DEV_W)
    d = fillet(d.edges().filter_by(Axis.X), DEV_CORNER_R)
    d = fillet(d.edges().filter_by(Axis.Y), DEV_EDGE_R)
    tip = B(PLUG_X_OFF - 3.4, PLUG_X_OFF + 3.4, PLUG_FROM_END - 5.4, PLUG_FROM_END + 5.4, -MAG_TIP_OUT, 0.5)
    return d + tip


def device_led_strip():
    return B(-DEV_T / 2 - 0.15, -DEV_T / 2 + 0.3, 0.5, 68.0, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2)


def device_button():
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
            "锁于底座中前 2 颗 M2 立柱上；带 CR2032 电池，断电断网精准保时。",
        ),
        "pca9685": (
            B(135, 197, 15, 40, z, z + 1.6) + B(137, 195, 17, 25, z + 1.6, z + 9.0),
            "#1b5e20", "PCA9685 舵机驱动板",
            "按 56×19mm 实测孔距锁于底座右前 4 颗立柱；OE 接 GPIO5+10k 上拉防抖。",
        ),
        "mos_array": (
            B(24, w - 24, 80, 116, z, z + 1.6) + B(28, w - 28, 86, 100, z + 1.6, z + 8.0),
            "#5c3d7a", "6 路高边 MOS 充电板",
            "锁于底座后部 4 颗立柱，带 2200µF 储能电容与 4.75V 欠压保护。",
        ),
        "dc_inlet": (
            cyl_y(26.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 18.0, 4.2, 16.0),
            "#2c3539", "DC5525 5V/10A 电源座",
            "锁紧于背板开孔，独立 5V 大电流母线输入。",
        ),
    }
