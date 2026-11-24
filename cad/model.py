import math

from build123d import Align, Axis, Box, Cylinder, Plane, Polygon, Pos, RegularPolygon, Rot, extrude, fillet

from params import *

MIN3 = (Align.MIN, Align.MIN, Align.MIN)


def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def screw_xy(count, controller=False):
    width = module_width(count, controller)
    return [(x, y) for x in (7.0, width - 7.0) for y in (6.0, 70.0, 133.0)]


def tray(count, controller=False):
    width = module_width(count, controller)
    body = fillet(B(SEAM, width - SEAM, Y_FRONT, Y_BACK, -FLOOR_T, 0).edges().filter_by(Axis.Z), 1)
    lip = B(SEAM, width - SEAM, Y_FRONT, 0, 0, FRONT_H)
    body += fillet(lip.edges().filter_by(Axis.X), 1)
    body += B(SEAM, width - SEAM, SLOT_Y, SLOT_Y + REAR_T, 0, REAR_H)
    if controller:
        body += B(SEAM, CTRL_W - 0.5, 0, SLOT_Y, 0, 3)
    for c in cell_centres(count, controller):
        for s in (-1, 1):
            inner = c + s * SLOT_X / 2
            x0, x1 = sorted((inner, inner + s * SIDE_T))
            wall = B(x0, x1, 0, SLOT_Y, 0, SIDE_H)
            wall -= Pos(inner, SLOT_Y / 2, SIDE_H) * Rot(0, 45, 0) * Box(2.4, SLOT_Y + 2, 2.4)
            body += wall
        axis_x = c + SHAFT_DX
        sv_zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
        plate_y0, plate_y1 = SHAFT_Y - 22.5, SHAFT_Y - 16.5
        bracket = B(axis_x - 6.6, axis_x + 6.2, plate_y0, plate_y1, 0, 77.3)
        bracket -= B(axis_x - SV_W / 2 - 0.3, axis_x + SV_W / 2 + 0.3,
                     plate_y0 - 1, plate_y1 + 1, sv_zc - SV_L / 2 - 0.3, sv_zc + SV_L / 2 + 0.3)
        for dz in (-SV_HOLE_HALF, SV_HOLE_HALF):
            bracket -= cyl_y(axis_x, plate_y0 - 1, sv_zc + dz, 1.1, 8)
        bracket -= B(axis_x - 3, axis_x + 3, plate_y0 - 1, plate_y1 + 1, 10, 36)
        body += bracket
        stop_x = axis_x + 5
        stop = B(axis_x, axis_x + 8.5, SHAFT_Y - 4, SHAFT_Y + 4, 0, 55)
        stop -= cyl_z(stop_x, SHAFT_Y, 43, 1.7, 20)
        stop -= Pos(stop_x, SHAFT_Y, 50) * extrude(RegularPolygon(3.3, 6), amount=2.6)
        stop -= B(stop_x - 3.3, stop_x + 3.3, SHAFT_Y - 5, SHAFT_Y, 50, 52.6)
        body += stop
        seat_x = c - CELL_CX + 2
        body += B(seat_x - 1.5, seat_x + 1.5, 59, 62, 0, 32.5)
        body -= B(c - OM_T / 2 - PLUG_FLOAT, c + OM_T / 2 + PLUG_FLOAT,
                  PLUG_Y - OM_W / 2 - PLUG_FLOAT, PLUG_Y + OM_W / 2 + PLUG_FLOAT, -5, 1)
        body -= B(c - 2.5, c + 2.5, SW_Y - 11, SW_Y + 11, -5, 1)
        body -= B(axis_x - 3, axis_x + 3, SHAFT_Y - 11.5, SHAFT_Y - 5.5, -5, 1)
        for dx in (-7.5, 7.5):
            for y in (40.0, 60.0):
                body -= cyl_z(c + dx, y, -5, 0.85, 4.5)
    for x, y in screw_xy(count, controller):
        top = 3 if controller and x < CTRL_W else 0
        body -= cyl_z(x, y, -5, 1.7, top + 6)
        if y != 133:
            body -= cyl_z(x, y, top - 1.8, 3.0, 3)
    return body


def base(count, controller=False):
    width = module_width(count, controller)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL
    b = B(SEAM, width - SEAM, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 2)
    b -= B(t, width - t, Y_FRONT + t, Y_BACK - t, z0 + t, z1 + 1)
    for x, y in feet_xy(count, controller):
        b -= cyl_z(x, y, z0 - 1, 5.3, 1.6)
    for x, y in screw_xy(count, controller):
        boss = cyl_z(x, y, z0 + t - 0.1, 3.5, BASE_H - t + 0.1)
        boss -= cyl_z(x, y, z0 + t + 3, 1.25, BASE_H)
        b += boss
    for x in (6.0, width - 6.0):
        for y in (12.0, 122.0):
            b += cyl_z(x, y, z0 + t - 0.1, 4.5, 4.1)
    for x0, x1, hx in ((SEAM, 10.0, -1.0), (width - 10.0, width - SEAM, width - 8.0)):
        for y in (8.0, 128.0):
            b += B(x0, x1, y - 4, y + 4, z0 + t - 0.1, -22)
            b -= cyl_x(hx, y, -31, 1.65, 9)
    for c in cell_centres(count, controller):
        b -= cyl_y(c, Y_FRONT - 1, z0 + 13, 2.6, t + 2)
        for x in (c - 4, c + 4):
            b -= B(x, x + 2.5, 72, 111, z0 - 1, z0 + t + 1)
        b += B(c - 7, c + 7, Y_FRONT + t, Y_FRONT + t + 6, z0 + t, z0 + 9)
        for x in (c - 7, c + 7):
            for y in (82, 102):
                post = cyl_z(x, y, z0 + t - 0.1, 2.8, 5.1)
                post -= cyl_z(x, y, z0 + t + 1, 0.9, 6)
                b += post
    for y in (84, 96):
        post = cyl_z(7, y, z0 + t - 0.1, 2.5, 7.1)
        post -= cyl_z(7, y, -43, 0.85, 5)
        b += post
    for x0, x1 in ((-1, t + 1), (width - t - 1, width + 1)):
        b -= B(x0, x1, 82, 100, -28, -18)
    if controller:
        b -= B(-1, t + 1, 12, 28, -40, -31)
        b -= cyl_y(23, Y_BACK - t - 1, -23, 4.0, t + 2)
        b -= B(50, 62, Y_BACK - t - 1, Y_BACK + 1, -39, -32)
        for x in (10, 60):
            for y in (12, 36, 65, 86):
                post = cyl_z(x, y, z0 + t - 0.1, 2.8, 5.1)
                post -= cyl_z(x, y, z0 + t + 1, 0.9, 6)
                b += post
    for x in (6.0, width - 6.0):
        for y in (12.0, 122.0):
            b -= Pos(x, y, -44.5) * extrude(RegularPolygon(3.4, 6), amount=3)
            b -= cyl_z(x, y, z0 - 1, 1.7, 12)
    return b


def cover_seats(count, controller=False):
    return [(c - CELL_CX + 2, 60.5) for c in cell_centres(count, controller)]


def cover(count, controller=False):
    width = module_width(count, controller)
    shell = B(0.5, width - 0.5, 101.5, 130, 0.5, COVER_H)
    shell = fillet(shell.edges().filter_by(Axis.Z), 2)
    shell -= B(3, width - 3, 104, 127.5, -1, COVER_H - 2.5)
    for c in cell_centres(count, controller):
        x0 = c - CELL_CX + 0.5
        pod = B(x0, x0 + 18.5, SHAFT_Y - 35, 104, SIDE_H + 0.5, COVER_H)
        pod = fillet(pod.edges().filter_by(Axis.X), 1.5)
        slope = Plane.YZ * Polygon((SHAFT_Y - 36.5, 67), (SHAFT_Y - 25.5, 88), (SHAFT_Y - 25.5, 95), (SHAFT_Y - 36.5, 95), align=None)
        pod -= Pos(x0 - 1, 0, 0) * extrude(slope, amount=21)
        pod -= B(x0 + 2, x0 + 16.5, SHAFT_Y - 33, 105, SIDE_H - 1, COVER_H - 2.5)
        pod -= B(x0 + 16.4, x0 + 20, BTN_Y - 4.5, BTN_Y + 4.5, 30, 85)
        pod -= B(x0 - 0.1, x0 + 3.1, 58.9, 62.1, SIDE_H - 1, 32.8)
        pod += B(x0, x0 + 3, 58.5, 62.5, 32.8, 35)
        shell += pod
    for x, y in screw_xy(count, controller):
        if y == 133:
            shell += B(x - 4, x + 4, 127, 136, 0.5, 3)
            shell -= cyl_z(x, y, -1, 1.7, 5)
    if controller:
        lid = B(0.5, CTRL_W - 1, 0.5, 130, 3.5, 6)
        lid += B(0.5, 3, 98, 128, 3.5, REAR_H + 4)
        for y in range(20, 87, 8):
            lid -= B(16, 52, y, y + 2, 3, 7)
        shell += lid
    return shell - B(-1, width + 1, 100, 104.1, -1, REAR_H + 0.5)


def slot_module(c=0):
    m = B(c - MOD_HALF_X, c + MOD_HALF_X, MOD_Y0, MOD_Y1, MOD_Z0, -6)
    bottom = OM_TOP_Z - OM_L
    m -= B(c - OM_T / 2 - PLUG_FLOAT, c + OM_T / 2 + PLUG_FLOAT,
           PLUG_Y - OM_W / 2 - PLUG_FLOAT, PLUG_Y + OM_W / 2 + PLUG_FLOAT, bottom, 0)
    m -= cyl_z(c, PLUG_Y, MOD_Z0 - 1, 2.4, bottom - MOD_Z0 + 1.1)
    m -= B(c - MOD_HALF_X - 1, c + MOD_HALF_X + 1, PLUG_Y - 2, PLUG_Y + 2, MOD_Z0 - 0.1, MOD_Z0 + 2)
    sx, sy, sz = SW_BODY
    m -= B(c - sx / 2 - 0.3, c + sx / 2 + 0.3, SW_Y - sy / 2 - 0.3, SW_Y + sy / 2 + 0.3, -6 - sz - 0.3, 0)
    for dy in (-4.75, 4.75):
        m -= cyl_x(c - MOD_HALF_X - 1, SW_Y + dy, -6 - sz / 2, 1.1, 2 * MOD_HALF_X + 2)
    for dx in (-7.5, 7.5):
        for y in (40, 60):
            m -= cyl_z(c + dx, y, MOD_Z0 - 1, 1.1, 30)
            m -= cyl_z(c + dx, y, MOD_Z0 - 1, 2.1, 3)
    return m


def usb_cap(c=0):
    cap = B(c - 10, c + 10, 38, 62, -6, -4)
    cap -= B(c - 2.4, c + 2.4, PLUG_Y - 5.3, PLUG_Y + 5.3, -7, -3)
    for dx in (-7.5, 7.5):
        for y in (40, 60):
            cap -= cyl_z(c + dx, y, -7, 1.1, 4)
    return cap


def press_head():
    h = cyl_y(0, -1.5, 0, 3, 3)
    h += B(0, PAD_X + 2.5, -1.5, 1.5, -2, 2)
    h += B(PAD_X - 2.5, PAD_X + 2.5, -2.5, 2.5, PAD_TOP, 2)
    for x in (0, 5, 10):
        h -= cyl_y(x, -4, 0, 1.1 if x == 0 else 0.85, 8)
    return h


def horn():
    h = cyl_y(0, -3.5, 0, 3.5, 2)
    h += B(0, 12, -3.5, -1.5, -2, 2)
    h -= cyl_y(0, -4, 0, 1.1, 3)
    return h


def stop_screw(c=0):
    return cyl_z(c + SHAFT_DX + 5, SHAFT_Y, 44.77, 1.5, 16)


def stop_nut(c=0):
    x = c + SHAFT_DX + 5
    nut = Pos(x, SHAFT_Y, 50.1) * extrude(RegularPolygon(3.1, 6), amount=2.4)
    return nut - cyl_z(x, SHAFT_Y, 49, 1.5, 5)


def pad():
    return cyl_z(PAD_X, 0, PAD_TOP - PAD_T, PAD_R, PAD_T)


def direct_servo(c):
    x = c + SHAFT_DX
    zc = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
    s = B(x - SV_W / 2, x + SV_W / 2, SHAFT_Y - 32, SHAFT_Y - 32 + SV_H,
          zc - SV_L / 2, zc + SV_L / 2)
    s += B(x - SV_W / 2, x + SV_W / 2, SHAFT_Y - 32 + SV_EAR_POS,
           SHAFT_Y - 32 + SV_EAR_POS + SV_EAR_T, zc - SV_EAR_L / 2, zc + SV_EAR_L / 2)
    for dz in (-SV_HOLE_HALF, SV_HOLE_HALF):
        s -= cyl_y(x, SHAFT_Y - 32 + SV_EAR_POS - 1, zc + dz, 1.1, SV_EAR_T + 2)
    s += cyl_y(x, SHAFT_Y - 9.5, SHAFT_Z, 5.9, SV_BOSS_H)
    s += cyl_y(x, SHAFT_Y - 5.5, SHAFT_Z, 2.4, SV_SPLINE_H)
    return s


def moving_parts(progress, slot):
    angle = REST_DEG + (PRESS_DEG - REST_DEG) * progress
    transform = Pos(slot_cx(slot) + SHAFT_DX, SHAFT_Y, SHAFT_Z) * Rot(0, angle, 0)
    return {"head": transform * press_head(), "horn": transform * horn(), "pad": transform * pad()}


def pad_compression(progress):
    angle = math.radians(REST_DEG + (PRESS_DEG - REST_DEG) * progress)
    cosine = math.cos(angle)
    bottom = SHAFT_Z - PAD_X * math.sin(angle) + (PAD_TOP - PAD_T) * cosine
    return max(0, (BTN_Z - bottom) / cosine) if cosine > 1e-9 else 0


def device():
    d = B(-DEV_T / 2, DEV_T / 2, 0, DEV_L, 0, DEV_W)
    # 正面照片的圆角大约 11 mm，沿厚度方向的四条棱。
    d = fillet(d.edges().filter_by(Axis.X), 11)
    d -= B(-2, 2, DEV_L / 2 - 5, DEV_L / 2 + 5, -1, 7.5)
    return d


def device_button():
    by = DEV_L - BTN_FROM_REAR
    return B(-BTN_FACE / 2, BTN_FACE / 2, by - BTN_LEN / 2, by + BTN_LEN / 2, DEV_W - 0.01, BTN_Z)


def plug(c):
    sx, sy, sz = PLUG_SHELL
    return B(c - sx / 2, c + sx / 2, PLUG_Y - sy / 2, PLUG_Y + sy / 2, OM_TOP_Z, OM_TOP_Z + sz)


def plug_overmold(c):
    o = B(c - OM_T / 2, c + OM_T / 2, PLUG_Y - OM_W / 2, PLUG_Y + OM_W / 2, OM_TOP_Z - OM_L, -6.1)
    o += B(c - 2.1, c + 2.1, PLUG_Y - 5, PLUG_Y + 5, -6.1, OM_TOP_Z)
    return o + cyl_z(c, PLUG_Y, MOD_Z0 - 12, 1.8, OM_TOP_Z - OM_L - MOD_Z0 + 12)


def microswitch(c):
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -6 - sz, -6)
    lever = Pos(c, SW_Y - 9, -5.8) * Rot(12, 0, 0) * B(-2, 2, 0, 17, -0.3, 0.3)
    s += lever
    return s + cyl_x(c - 1.5, SW_Y + 7, -2.4, 2.4, 3)


def wire_clip():
    clip = B(-6, 12, -4, 4, -39, -37)
    clip += B(-1, 7, -4, 4, -37, -31)
    clip -= cyl_y(3, -5, -31, 2.3, 10)
    for x in (-3, 9):
        clip -= cyl_z(x, 0, -40, 1.1, 4)
    clip -= B(-1.1, 0, -1, 1, -36, -30)
    clip -= B(6, 7.1, -1, 1, -36, -30)
    return Rot(0, 0, 90) * clip


def feet_xy(count, controller=False):
    width = module_width(count, controller)
    return [(x, y) for x in (9, width - 9) for y in (32, 104)]


def foot(x=0, y=0):
    return cyl_z(x, y, -54, 5, 5.4)


def join_plate():
    p = B(-11, 11, -9, 9, -51, -49)
    for x in (-6, 6):
        p -= cyl_z(x, 0, -52, 1.7, 4)
    return p


def locating_pin():
    return cyl_x(-6, 0, -31, 1.5, 12)


def boards():
    z = -41
    return {
        "esp32": (B(12, 68, 10, 40, z, z + 1.6) + B(30, 48, 14, 32, z + 1.6, z + 5), "#1e3a5f", "ESP32 主控占位", "主控尺寸及固定孔需按购买板件复测；模型未实现电气连接。"),
        "pca9685": (B(35, 62, 41, 103, z, z + 1.6) + B(37, 60, 41, 49, z + 1.6, z + 10), "#1b5e20", "舵机 PWM 板占位", "独立通道控制每槽舵机；供电和启动状态需由电路及固件保障。"),
        "wago": (B(12, 28, 94, 130, z, z + 9), "#ff8f00", "电源分配端子占位", "主机与扩展使用独立电源线束；线径和连接器额定电流待确认。"),
        "ttl": (B(48, 66, 106, 130, z, z + 1.6), "#b71c1c", "USB 串口板占位", "后续只接 TX/RX/GND，避免与外部 5V 供电互灌。"),
        "dc": (cyl_y(23, Y_BACK - 14, -23, 4, 14), "#424242", "低压电源插座占位", "外接合规低压适配器，功率预算仍限制同时充电槽数。"),
    }


def charging_board(c):
    return B(c - 10, c + 10, 78, 106, -41, -39.4) + B(c - 8, c + 8, 80, 90, -39.4, -31)
