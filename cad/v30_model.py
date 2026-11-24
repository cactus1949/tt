"""WifiRack v3.0 纯方正极简立式 6 槽工作站 3D 建模 (100% 零支撑 + 纯垂直外露 OLED + 后置全隐藏凸轮)。"""

from build123d import (
    Align,
    Axis,
    Box,
    Cylinder,
    Pos,
    Rot,
    fillet,
)

from v30_params import *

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
    return [(x, y) for x in (18.0, w - 18.0) for y in (Y_FRONT + 16.0, Y_BACK - 16.0)]


def base_body_screws(count=N):
    w = total_width(count)
    xs = (7.5, w - 7.5) if count <= 2 else (7.5, w / 2, w - 7.5)
    return [(x, y) for x in xs for y in (Y_FRONT + 8.0, Y_BACK - 8.0)]


def back_cover_screws(count=N):
    """后盖 4 颗 M3×10 螺丝 (X, Z)，拆下后盖即可维护全部 6 颗舵机与偏心凸轮。"""
    w = total_width(count)
    return [(x, z) for x in (10.0, w - 10.0) for z in (10.0, BODY_TOP_Z - 10.0)]


def pcb_standoffs_xy(count=N):
    w = total_width(count)
    if count < 4:
        return []
    return [
        # 后排无遮挡宽敞区 (Y = 48..98，放 ESP32 / DS3231 / PCA9685)
        (20.0, 56.0), (68.0, 56.0), (20.0, 80.0), (68.0, 80.0),
        (86.0, 58.0), (114.0, 74.0),
        (134.0, 56.0), (134.0 + PCA_HOLE_X, 56.0),
        (134.0, 56.0 + PCA_HOLE_Y), (134.0 + PCA_HOLE_X, 56.0 + PCA_HOLE_Y),
        # 前排低矮区 (Y = -8..16，放超薄 6 路 MOS 充电条)
        (26.0, -6.0), (w - 26.0, -6.0), (26.0, 14.0), (w - 26.0, 14.0),
    ]


def base(count=N):
    """纯方正深炭灰电控底座 (232×126×46mm，纯垂直前脸外露 OLED + 实体键 + 6 颗状态灯，100% 零支撑！)。"""
    w = total_width(count)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL  # -51.0 .. -5.0
    floor_top = z0 + t

    b = B(0, w, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 5.0)
    b -= B(t, w - t, Y_FRONT + t, Y_BACK - t, floor_top, z1 + 1.0)

    # 顶缘 2.0mm 向上定位围边
    rim = B(0, w, Y_FRONT, Y_BACK, z1, z1 + LIP_H)
    rim = fillet(rim.edges().filter_by(Axis.Z), 5.0)
    rim -= B(1.6, w - 1.6, Y_FRONT + 1.6, Y_BACK - 1.6, z1 - 1.0, z1 + LIP_H + 1.0)
    b += rim

    # 纯净极简无孔前脸 (OLED、按键与 6 颗状态灯全部移至顶部俯视面板，底座前脸保持一体纯黑美学！)

    # 背部集中 I/O 与散热百叶
    if count >= 2:
        b -= cyl_y(26.0, Y_BACK - t - 2, z0 + 22.0, 4.2, t + 4)
        b -= B(42.0, 56.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 15.0, z0 + 29.0)
        b -= B(68.0, 80.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 18.0, z0 + 25.0)
        for x in range(104, int(w) - 18, 8):
            b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 32.0)

    # 14 颗真实 PCB 立柱 + 3 处扎带理线桥
    for px, py in pcb_standoffs_xy(count):
        post = cyl_z(px, py, floor_top - 0.1, 3.0, 4.1)
        post -= cyl_z(px, py, floor_top + 0.5, M2_TAP_R, 4.0)
        b += post
    if count >= 4:
        for tx in (55.0, w / 2, w - 55.0):
            br = B(tx - 4.0, tx + 4.0, 34.0, 42.0, floor_top - 0.1, floor_top + 4.5)
            br -= B(tx - 5.0, tx + 5.0, 36.0, 40.0, floor_top + 0.5, floor_top + 2.8)
            b += br

    for fx, fy in feet_xy(count):
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 6 处深沉孔 M3×12 合盖立柱 (沉台直达 Z = -11.0，顶留 6mm 法兰)
    for sx, sy in base_body_screws(count):
        b += cyl_z(sx, sy, floor_top - 0.1, 4.8, BASE_H - t + 0.1)
        b -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, BASE_H + 2.0)
        b -= cyl_z(sx, sy, z0 - 0.5, 3.2, BASE_H - 5.5)

    return b


def tower_body(count=N):
    """纯方正立式 6 槽主体 (232×126×87mm，100% 纯平底面零支撑！顶部垂直插拔 + 后舱隐藏凸轮)。"""
    w = total_width(count)
    inset = 1.6 + PRINT_TOL

    lower = B(inset, w - inset, Y_FRONT + inset, Y_BACK - inset, -FLOOR_T, -FLOOR_T + LIP_H + 0.2)
    lower = fillet(lower.edges().filter_by(Axis.Z), 4.0)

    upper = B(0, w, Y_FRONT, Y_BACK - 4.0, -FLOOR_T + LIP_H + 0.2, BODY_TOP_Z)
    upper = fillet(upper.edges().filter_by(Axis.Z), 5.0)
    body = lower + upper

    # 掏空后置凸轮/舵机暗舱 (Y = Y_CAM_WALL = 65.14 .. Y_BACK - 4.0，顶面封闭，仅背面开口由后盖封死！)
    body -= B(3.2, w - 3.2, Y_CAM_WALL, Y_BACK, 0.0, BODY_TOP_Z - 3.2)
    # 暗舱底部直通底座后区的舵机走线长槽
    body -= B(16.0, w - 16.0, Y_BACK - 18.0, Y_BACK - 8.0, -FLOOR_T - 1.0, 2.0)

    # 掏空前壁内侧磁吸线束 + 顶部灯珠走线暗腔 (Y = Y_FRONT + 3.2 .. -3.5，直通底座与顶面！)
    body -= B(12.0, w - 12.0, Y_FRONT + 3.2, -3.5, -FLOOR_T - 1.0, BODY_TOP_Z - 3.2)

    # 顶面后区开窗：0.96" OLED 屏 + 实体多功能按键 (俯视查看最顺手！)
    if count >= 4:
        oled_cx = w * 0.5 - 16.0
        btn_cx = w * 0.5 + 18.0
        body -= B(oled_cx - OLED_VIEW_W / 2, oled_cx + OLED_VIEW_W / 2, OLED_CY - OLED_VIEW_H / 2, OLED_CY + OLED_VIEW_H / 2, BODY_TOP_Z - 5.0, BODY_TOP_Z + 2.0)
        body -= cyl_z(btn_cx, OLED_CY, BODY_TOP_Z - 5.0, 3.6, 7.0)

    for i in range(count):
        c = slot_cx(i, count)
        px = plug_x(i, count)
        bx = btn_x(i, count)

        # 1. 顶部垂直插入槽腔 (宽 20.08mm 适配微隆起机身，深 60.14mm，从顶面 Z=82 直到底面 Z=0)
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, Y_SLOT_FRONT, Y_SLOT_BACK, 0.0, BODY_TOP_Z + 2.0)
        # 槽口顶部 45° 喇叭口导向倒角 (一放即入)
        for sign in (-1, 1):
            body -= Pos(c + sign * (SLOT_X / 2), Y_SLOT_BACK / 2, BODY_TOP_Z) * Rot(0, 45, 0) * Box(3.2, SLOT_Y + 2, 3.2)
        # 槽口左侧防呆凹刻 (提示黑灯条朝左) + 槽口正前方顶面状态灯导光孔 (俯视直看！)
        body -= B(c - SLOT_X / 2 + 1.0, c - SLOT_X / 2 + 3.5, Y_SLOT_FRONT - 4.0, Y_SLOT_FRONT + 1.0, BODY_TOP_Z - 1.2, BODY_TOP_Z + 1.0)
        body -= cyl_z(c, LED_TOP_Y, BODY_TOP_Z - 5.0, 2.0, 7.0)

        # 2. 前壁 3.2mm 深纵向磁吸滑槽 (从顶面 Z=82 直通 Z=43，2.8mm 磁吸头垂直滑落自动吸合！)
        body -= B(px - 5.2, px + 5.2, -MAG_GROOVE_D, 1.0, PLUG_Z - 7.0, BODY_TOP_Z + 2.0)
        # 偏心磁吸线头安装穿透窗 (在 Z = PLUG_Z = 50.2mm 处，从前壁内腔装入卡座！)
        body -= B(px - MAG_HEAD_T / 2 - PRINT_TOL, px + MAG_HEAD_T / 2 + PRINT_TOL, -12.0, -MAG_GROOVE_D + 0.5, PLUG_Z - MAG_HEAD_W / 2 - PRINT_TOL, PLUG_Z + MAG_HEAD_W / 2 + PRINT_TOL)

        # 3. 槽底正中滚轮微动开关穿透窗 (Y = 30.0) + 微动卡盒 2×M2 孔
        body -= B(c - 2.8, c + 2.8, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1.0, 1.0)
        for dx in (-8.0, 8.0):
            body -= cyl_z(c + dx, SW_Y, -FLOOR_T - 0.5, M2_TAP_R, FLOOR_T - 0.5)

        # 4. 后壁 5mm 厚水平顶针精密导向套筒 (精确对准 Z=22.5, X=bx=-3.00mm 偏心电源键！)
        body -= cyl_y(bx, Y_SLOT_BACK - 1.0, BTN_Z, PLUNGER_R + PRINT_TOL, Y_CAM_WALL - Y_SLOT_BACK + 2.0)

        # 5. 后舱内：立式 MG90S 舵机固定座 (位于顶针正上方 Z=34..56，轴竖直向下驱动 Z=22.5 偏心凸轮！)
        sv_z0 = BTN_Z + 9.5  # 32.0 mm
        for sgn in (-1, 1):
            ear_x = bx + sgn * (SV_HOLE_SPAN / 2)
            post = B(ear_x - 3.2, ear_x + 3.2, Y_CAM_WALL - 0.1, CAM_SHAFT_Y + 4.0, sv_z0, sv_z0 + 10.0)
            post -= cyl_z(ear_x, CAM_SHAFT_Y, sv_z0 - 0.5, M2_TAP_R, 11.0)
            body += post

    # 背面四角 4 颗 M3 热熔螺母立柱 (供纯平后盖 4×M3×10 锁紧)
    for sx, sz in back_cover_screws(count):
        p = B(sx - 4.5, sx + 4.5, Y_BACK - 11.0, Y_BACK - 4.0, sz - 4.5, sz + 4.5)
        p -= cyl_y(sx, Y_BACK - 10.2, sz, M3_INSERT_R, 6.8)
        body += p

    # 底部 6 颗 M3×5×4.5 热熔螺母盲孔 (全部位于四周厚壁下方，绝不顶穿！)
    for sx, sy in base_body_screws(count):
        body -= cyl_z(sx, sy, -FLOOR_T - 0.5, M3_INSERT_R, 6.7)

    return body


def back_cover(count=N):
    """纯平方正后背板 (平放零支撑打印；4×M3×10 螺丝锁紧，拆下即可维护全部 6 颗舵机与凸轮)。"""
    w = total_width(count)
    c = B(0, w, Y_BACK - 4.0, Y_BACK, -FLOOR_T + LIP_H + 0.2, BODY_TOP_Z)
    c = fillet(c.edges().filter_by(Axis.Z), 1.8)
    # 四角 4 颗 M3 沉头螺丝孔
    for sx, sz in back_cover_screws(count):
        c -= cyl_y(sx, Y_BACK - 5.0, sz, M3_CLEAR_R, 6.0)
        c -= cyl_y(sx, Y_BACK - 2.2, sz, M3_HEAD_R, 3.0)
    return c


def sw_cartridge():
    """槽底微动开关独立卡盒 (100% 平底零支撑，2×M2×8 从底部锁紧，随时可拆)。"""
    z_bot, z_top = -FLOOR_T - 13.0, -FLOOR_T
    h = B(-11.0, 11.0, SW_Y - 12.0, SW_Y + 12.0, z_bot, z_top)
    sx, sy, sz = SW_BODY
    h -= B(-sx / 2 - PRINT_TOL, sx / 2 + PRINT_TOL, SW_Y - sy / 2 - PRINT_TOL, SW_Y + sy / 2 + PRINT_TOL, z_top - sz - 0.5, z_top + 1.0)
    h -= B(-2.5, 2.5, SW_Y - 7.0, SW_Y + 7.0, z_bot - 1.0, z_top - sz)
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        h -= cyl_x(-12.0, SW_Y + dy, z_top - 5.2, M2_CLEAR_R, 24.0)
    for dx in (-8.0, 8.0):
        h -= cyl_z(dx, SW_Y, z_bot - 1.0, M2_CLEAR_R, 15.0)
        h -= cyl_z(dx, SW_Y, z_bot - 0.5, 2.3, 5.0)
    return h


def plunger():
    """2.4mm 水平直线导向顶针 (局部坐标：前端在 Y=0，后端大帽在 Y=PLUNGER_LEN)。"""
    p = cyl_y(0, 0.0, 0, PLUNGER_R, PLUNGER_LEN)
    p += cyl_y(0, PLUNGER_LEN - 2.5, 0, 5.2, 2.5)
    p -= cyl_y(0, -0.1, 0, 2.55, 0.7)
    return p


def plunger_pad():
    return cyl_y(0, -1.2, 0, 2.4, 1.4)


def eccentric_cam():
    """2.6mm 水平偏心凸轮 (局部坐标：轴心在原点，绕 Z 轴旋转；0° 待机，90° 凸桃朝前直推顶针 2.4mm！)。"""
    c = cyl_z(0, 0, -2.5, CAM_R_MIN, 5.0)
    c += cyl_z(2.6, 0, -2.5, CAM_R_MIN, 5.0)
    return c - cyl_z(0, 0, -3.5, M2_CLEAR_R, 7.0)


def cam_horn():
    h = cyl_z(0, 0, 2.5, 3.8, 2.0) + B(-2.0, 9.5, -2.0, 2.0, 2.5, 4.5)
    return h - cyl_z(0, 0, 2.0, 1.1, 3.0)


def cam_screws():
    return (cyl_z(0, 0, -3.5, 1.8, 1.4) + cyl_z(0, 0, -2.1, 1.0, 7.0)
            + cyl_z(5.5, 0, -3.5, 1.8, 1.4) + cyl_z(5.5, 0, -2.1, 1.0, 7.0))


def rear_servo(bx=0.0):
    """后舱立式 MG90S 舵机 (轴竖直向下指向 -Z，直接驱动 Z=22.5 水平偏心凸轮！)。"""
    z_bot = BTN_Z + 9.5  # 32.0 mm
    x_c = bx + (SV_L / 2 - SV_SHAFT_OFF)
    s = B(x_c - SV_L / 2, x_c + SV_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_bot, z_bot + SV_H)
    s += B(x_c - SV_EAR_L / 2, x_c + SV_EAR_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_bot + 4.5, z_bot + 4.5 + SV_EAR_T)
    s += cyl_z(bx, CAM_SHAFT_Y, z_bot - 4.0, 5.5, 4.0)
    s += cyl_z(bx, CAM_SHAFT_Y, z_bot - 6.2, 2.3, 2.2)
    return s


def rear_servo_screws(bx=0.0):
    z_bot = BTN_Z + 9.5
    items = []
    for sgn in (-1, 1):
        ex = bx + sgn * (SV_HOLE_SPAN / 2)
        items.append(cyl_z(ex, CAM_SHAFT_Y, z_bot + 7.0, 1.8, 1.5) + cyl_z(ex, CAM_SHAFT_Y, z_bot - 1.0, 1.0, 8.0))
    return items[0] + items[1]


def front_mag_plug(px=0.0):
    """前壁偏心 (-3.32mm, Z=50.2mm) 磁吸 Type-C 线头 (触点朝后 +Y，与垂直落下的设备自动吸合)。"""
    p = B(px - MAG_HEAD_T / 2, px + MAG_HEAD_T / 2, -MAG_GROOVE_D - MAG_HEAD_H, -MAG_GROOVE_D, PLUG_Z - MAG_HEAD_W / 2, PLUG_Z + MAG_HEAD_W / 2)
    return p + cyl_z(px, -MAG_GROOVE_D - MAG_HEAD_H / 2, -FLOOR_T - 8.0, 1.8, PLUG_Z - MAG_HEAD_W / 2 + FLOOR_T + 8.0)


def microswitch(c=0.0):
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -FLOOR_T - sz, -FLOOR_T)
    lever = Pos(c, SW_Y - 8.5, -FLOOR_T + 0.2) * Rot(10, 0, 0) * B(-2, 2, 0, 16, -0.3, 0.3)
    return s + lever + cyl_x(c - 1.5, SW_Y + 6.5, -1.0, 2.0, 3.0)


def device():
    """华为随行 WiFi 3 Pro 竖立姿态 (中间微隆起鹅卵石 + 前立面偏心 -3.32mm 磁吸头)。"""
    core = B(-8.2, 8.2, 0, DEV_W, 0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), 4.5)
    belly = B(-DEV_T / 2, DEV_T / 2, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), 5.5)
    # 前立面 (Y = 0) Z = 50.2 处常驻磁吸头 (向前突出 2.8mm，顺着前壁 3.2mm 滑槽直落吸合！)
    tip = B(PLUG_X_OFF - 3.4, PLUG_X_OFF + 3.4, -MAG_TIP_OUT, 0.5, PLUG_Z - 5.4, PLUG_Z + 5.4)
    return core + belly + tip


def device_led_strip():
    return B(-DEV_T / 2 - 0.1, -DEV_T / 2 + 0.4, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2, 30.0, DEV_L - 2.0)


def device_button():
    return B(BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2, DEV_W - 0.01, DEV_W + BTN_PROTRUDE, BTN_Z - BTN_LEN / 2, BTN_Z + BTN_LEN / 2)


def wiring_harness(count=N):
    w = total_width(count)
    z_bus = -FLOOR_T - BASE_H + BASE_WALL + 8.0
    trunk = B(24.0, w - 24.0, 36.0, 40.0, z_bus, z_bus + 3.0)
    riser = B(w * 0.5 - 8.0, w * 0.5 + 8.0, Y_BACK - 16.0, Y_BACK - 11.0, z_bus, 28.0)
    return trunk + riser


def brass_inserts_all(count=N):
    items = []
    for sx, sy in base_body_screws(count):
        items.append(cyl_z(sx, sy, -FLOOR_T, 2.25, 5.0) - cyl_z(sx, sy, -FLOOR_T - 0.5, 1.5, 6.0))
    for sx, sz in back_cover_screws(count):
        items.append(cyl_y(sx, Y_BACK - 9.2, sz, 2.25, 5.0) - cyl_y(sx, Y_BACK - 9.6, sz, 1.5, 6.0))
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def pcb_screws_all(count=N):
    pts = pcb_standoffs_xy(count)
    if not pts:
        return None
    z_top = -FLOOR_T - BASE_H + BASE_WALL + 4.0 + 1.6
    items = [cyl_z(px, py, z_top - 4.0, 1.0, 4.0) + cyl_z(px, py, z_top, 1.8, 1.4) for px, py in pts]
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def sw_cart_screws():
    z_bot = -FLOOR_T - 13.0
    items = [cyl_z(dx, SW_Y, z_bot + 3.0, 1.9, 1.6) + cyl_z(dx, SW_Y, z_bot + 4.6, 1.0, 10.0) for dx in (-8.0, 8.0)]
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        items.append(cyl_x(-11.5, SW_Y + dy, -FLOOR_T - 5.2, 1.0, 23.0))
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def bottom_case_screws(count=N):
    items = [cyl_z(sx, sy, -14.0, 2.7, 3.0) + cyl_z(sx, sy, -11.0, 1.5, 12.0) for sx, sy in base_body_screws(count)]
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def back_case_screws(count=N):
    items = [cyl_y(sx, Y_BACK - 2.0, sz, 2.7, 2.2) + cyl_y(sx, Y_BACK - 9.5, sz, 1.5, 8.0) for sx, sz in back_cover_screws(count)]
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def oled_module(count=N):
    """顶面朝上外露 0.96" OLED 模块 (平嵌于顶面后区 Z = BODY_TOP_Z = 82.0，俯视极其清晰！)。"""
    w = total_width(count)
    return Pos(w * 0.5 - 16.0, OLED_CY, BODY_TOP_Z - 1.1) * Box(OLED_VIEW_W - 0.6, OLED_VIEW_H - 0.6, 2.2)


def ui_button(count=N):
    """顶面多功能实体轻触按键 (位于 OLED 右侧，短按切屏、长按 2 秒一键唤醒全部 6 槽)。"""
    w = total_width(count)
    return Pos(w * 0.5 + 18.0, OLED_CY, BODY_TOP_Z - 1.0) * Cylinder(3.2, 3.2)


def foot():
    return cyl_z(0, 0, -FLOOR_T - BASE_H - 3.5, 5.8, 4.5)


def boards(count=N):
    w = total_width(count)
    z = -FLOOR_T - BASE_H + BASE_WALL + 4.0
    return {
        "esp32": (
            B(16, 72, 52, 84, z, z + 1.6) + B(34, 52, 56, 76, z + 1.6, z + 5.0),
            "#1e3a5f", "ESP32-WROOM-32 主控",
            "固定在底座后排宽敞区 (上方净空 40mm)，4×M2×5 锁紧。",
        ),
        "ds3231": (
            B(82, 120, 54, 78, z, z + 1.6) + cyl_z(101, 66, z + 1.6, 8.5, 4.5),
            "#0f5132", "DS3231 RTC 时钟",
            "带 CR2032 电池，断电断网精准保时。",
        ),
        "pca9685": (
            B(131, 193, 53, 78, z, z + 1.6) + B(133, 191, 55, 63, z + 1.6, z + 9.0),
            "#1b5e20", "PCA9685 舵机驱动板",
            "正对后舱舵机走线槽！56×19mm 孔距 4×M2×5 锁紧。",
        ),
        "mos_array": (
            B(22, w - 22, -10, 18, z, z + 1.6) + B(26, w - 26, -4, 10, z + 1.6, z + 6.5),
            "#5c3d7a", "6 路低矮 MOS 充电条",
            "紧邻前壁磁吸线走线暗腔，4×M2×5 锁紧。",
        ),
        "dc_inlet": (
            cyl_y(26.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 22.0, 4.2, 16.0),
            "#2c3539", "DC5525 5V/10A 电源座",
            "独立 5V 大电流母线输入。",
        ),
    }
