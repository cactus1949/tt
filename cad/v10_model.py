"""WifiRack v1.0 极简一体化 6 槽定时唤醒工作站 — build123d 参数化三维建模。"""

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

from v10_params import *

MIN3 = (Align.MIN, Align.MIN, Align.MIN)


def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def feet_xy():
    return [(x, y) for x in (18.0, W - 18.0) for y in (0.0, Y_BACK - 18.0)]


def screw_xy():
    return [(x, y) for x in (8.0, W / 2, W - 8.0) for y in (8.0, Y_BACK - 8.0)]


def base():
    """一体化深炭灰电控底座：含前倾 OLED 控制面板、6 颗对齐状态灯孔、背部 I/O 凹槽与散热格栅。"""
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL
    # 主体包络 + 大圆角
    b = B(0, W, Y_FRONT, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 6.0)

    # 前倾人机控制面切斜 (从底部 Y=-24, Z=-42 斜向上至 Y=-6, Z=-4)
    front_cut = Plane.YZ * Polygon(
        (Y_FRONT - 2, z0 + 10),
        (Y_FRONT - 2, z1 + 2),
        (-5.0, z1 + 2),
        align=None,
    )
    b -= Pos(-1, 0, 0) * extrude(front_cut, amount=W + 2)

    # 内部挖空 (保留前倾面板壁厚与四周壁厚)
    cavity = B(t, W - t, -2.0, Y_BACK - t, z0 + t, z1 + 1)
    b -= cavity
    # 前部 OLED 与灯带走线腔
    front_cav = B(t + 4, W - t - 4, Y_FRONT + 5, 0.0, z0 + t, z1 - 8)
    b -= front_cav

    # 0.96" OLED 前倾视窗开孔 (法向朝斜前上方)
    oled_cut = (
        Pos(OLED_CX, -14.5, -19.5)
        * Rot(-28, 0, 0)
        * Box(OLED_W + 1.0, 14.0, OLED_H + 1.0)
    )
    b -= oled_cut
    # 实体多功能轻触键开孔 (OLED 右侧)
    btn_cut = (
        Pos(BTN_UI_CX, -14.5, -19.5)
        * Rot(-28, 0, 0)
        * Rot(-90, 0, 0)
        * Cylinder(3.6, 16.0)
    )
    b -= btn_cut

    # 6 颗前部状态 LED 导光孔 (正对每个槽位中心，位于前下垂直面)
    for i in range(N):
        c = slot_cx(i)
        b -= cyl_y(c, Y_FRONT - 2, z0 + 6.5, 2.0, 12.0)

    # 背面集中 I/O 接口凹槽：DC5525 5V/10A、船型开关、USB-C 调试口、4Pin 扩展级联口
    b -= cyl_y(28.0, Y_BACK - t - 2, z0 + 18.0, 4.2, t + 4)          # DC5525 圆口电源
    b -= B(44.0, 58.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 11.0, z0 + 25.0)  # 电源开关
    b -= B(70.0, 82.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 21.0)  # USB-C 刷机口
    b -= B(94.0, 110.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 22.0) # 级联扩展口
    # 背部百叶散热孔
    for x in range(132, int(W) - 18, 8):
        b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 10.0, z0 + 28.0)

    # 底部脚垫凹槽
    for fx, fy in feet_xy():
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 内部合盖螺柱 (M3 热熔螺母柱)
    for sx, sy in screw_xy():
        boss = cyl_z(sx, sy, z0 + t - 0.1, 3.8, BASE_H - t + 0.1)
        boss -= cyl_z(sx, sy, z0 + t + 4.0, 1.6, BASE_H)
        b += boss

    return b


def waist_trim():
    """悬浮腰线装饰环：底座与上槽座之间的内收深色过渡线。"""
    outer = B(1.5, W - 1.5, -5.5, Y_BACK - 1.5, -FLOOR_T - 0.5, -FLOOR_T + 1.8)
    outer = fillet(outer.edges().filter_by(Axis.Z), 5.0)
    inner = B(4.5, W - 4.5, -2.5, Y_BACK - 4.5, -FLOOR_T - 1.0, -FLOOR_T + 2.5)
    return outer - inner


def tray():
    """一体化浅灰 6 槽座 + 磁吸 Type-C 口袋 + 喇叭口导向倒角 + 隐藏舵机安装架。"""
    # 底板与四周托盘主体 (前端止于 Y=-5.0，与前倾控制面完美衔接)
    deck = B(0, W, -5.0, Y_BACK, -FLOOR_T, 0.0)
    deck = fillet(deck.edges().filter_by(Axis.Z), 6.0)

    # 上部 6 槽围框 (实心块掏出 6 个精密槽腔，一体感最强)
    cradle = B(0, W, -5.0, Y_SPINE_FRONT, 0.0, DIVIDER_H)
    cradle = fillet(cradle.edges().filter_by(Axis.Z), 6.0)

    # 前端降唇切面：正面降到 FRONT_LIP_H，方便双指捏取 Wi-Fi 机身
    front_drop = B(-1, W + 1, -6.0, 26.0, FRONT_LIP_H, DIVIDER_H + 2)
    cradle -= front_drop
    # 两侧保有一点阶梯美学，把前缘做斜坡过渡
    slope = Plane.YZ * Polygon((26.0, FRONT_LIP_H), (36.0, DIVIDER_H + 1), (25.0, DIVIDER_H + 1), align=None)
    cradle -= Pos(-1, 0, 0) * extrude(slope, amount=W + 2)

    body = deck + cradle

    # 掏出 6 个垂直设备槽 + 顶部 2.5mm 45° 喇叭口导向倒角 + 槽底磁吸口 & 微动开关口
    for i in range(N):
        c = slot_cx(i)
        # 主槽腔 (0.8mm 单边间隙)
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, 0.0, SLOT_Y, 0.0, DIVIDER_H + 2)
        # 顶部喇叭口导向倒角 (45° 棱柱，落座自动居中)
        for sign in (-1, 1):
            edge_x = c + sign * (SLOT_X / 2)
            chamf = Pos(edge_x, SLOT_Y / 2, DIVIDER_H) * Rot(0, 45, 0) * Box(3.2, SLOT_Y + 2, 3.2)
            body -= chamf
        # 槽底磁吸 Type-C 穿透窗 (带防呆阶梯)
        body -= B(
            c - MAG_HEAD_T / 2 - 0.3,
            c + MAG_HEAD_T / 2 + 0.3,
            PLUG_Y - MAG_HEAD_W / 2 - 0.3,
            PLUG_Y + MAG_HEAD_W / 2 + 0.3,
            -FLOOR_T - 1,
            1.0,
        )
        # 滚轮微动开关穿透窗
        body -= B(c - 2.6, c + 2.6, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1, 1.0)

        # 后脊内部：每槽独立 MG90S 舵机安装立柱 (隐藏在后脊外罩内)
        # 舵机轴位于 (c, SHAFT_Y, SHAFT_Z)，轴沿 X 方向，舵机机身偏在轴的左侧 (-X)
        sx0 = c - 14.5
        sx1 = c - 6.0
        mount = B(sx0, sx1, SHAFT_Y - 10.0, SHAFT_Y + 18.0, 0.0, SHAFT_Z + 12.0)
        # 舵机主体让位槽
        mount -= B(sx0 - 1, sx1 + 1, SHAFT_Y - 6.0, SHAFT_Y + 17.0, SHAFT_Z - 6.5, SHAFT_Z + 6.5)
        # 舵机固定耳 M2 螺丝孔
        for dy in (-SV_SHAFT_OFF - 4.5, SV_L - SV_SHAFT_OFF + 4.5):
            mount -= cyl_x(sx0 - 1, SHAFT_Y + dy, SHAFT_Z, 1.0, 12.0)
        body += mount

        # 后脊内走线穿孔 (舵机线直通到底座 PCA9685)
        body -= cyl_z(c - 10.0, Y_BACK - 12.0, -FLOOR_T - 1, 3.5, FLOOR_T + 2)

    # 后脊底框定位阶梯
    body += B(3.0, W - 3.0, Y_SPINE_FRONT, Y_BACK - 3.0, 0.0, 4.0)

    return body


def spine_cover():
    """一体化极简后脊外罩：完全隐藏 6 颗舵机与待机压指，消除 v0.5 的突兀烟囱。"""
    shell = B(0, W, Y_SPINE_FRONT, Y_BACK, 0.0, SPINE_H)
    shell = fillet(shell.edges().filter_by(Axis.Z), 6.0)

    # 顶部前后轻微倒角切斜，增加极简工业雕塑感
    top_front_bevel = Plane.YZ * Polygon(
        (Y_SPINE_FRONT - 1, SPINE_H - 6.0),
        (Y_SPINE_FRONT - 1, SPINE_H + 1),
        (Y_SPINE_FRONT + 6.0, SPINE_H + 1),
        align=None,
    )
    top_back_bevel = Plane.YZ * Polygon(
        (Y_BACK + 1, SPINE_H - 6.0),
        (Y_BACK + 1, SPINE_H + 1),
        (Y_BACK - 6.0, SPINE_H + 1),
        align=None,
    )
    shell -= Pos(-1, 0, 0) * extrude(top_front_bevel, amount=W + 2)
    shell -= Pos(-1, 0, 0) * extrude(top_back_bevel, amount=W + 2)

    # 内部掏空 (壁厚 2.8 mm)
    shell -= B(2.8, W - 2.8, Y_SPINE_FRONT + 2.8, Y_BACK - 2.8, -1.0, SPINE_H - 2.8)

    # 前壁 6 条窄缝：平时压指完全藏在里面，仅按压时探出
    for i in range(N):
        c = slot_cx(i)
        shell -= B(c - 3.6, c + 3.6, Y_SPINE_FRONT - 1.0, Y_SPINE_FRONT + 4.5, 52.0, 99.0)

    # 顶部极简细长散热装饰槽
    for i in range(N):
        c = slot_cx(i)
        shell -= B(c - 8.0, c + 8.0, Y_BACK - 16.0, Y_BACK - 13.5, SPINE_H - 4.0, SPINE_H + 1.0)

    # 后侧 4 颗隐藏维护螺丝孔
    for sx in (14.0, W - 14.0):
        for sz in (14.0, SPINE_H - 18.0):
            shell -= cyl_y(sx, Y_BACK - 4.0, sz, 1.6, 6.0)

    return shell


def mag_dock_clamp():
    """槽底磁吸 Type-C 固定压座 (紧固磁吸线头 + 底部理线槽)。"""
    h = B(-9.5, 9.5, PLUG_Y - 11.0, PLUG_Y + 11.0, -FLOOR_T - MAG_HEAD_H - 3.0, -FLOOR_T)
    # 磁吸头卡槽
    h -= B(
        -MAG_HEAD_T / 2 - 0.2,
        MAG_HEAD_T / 2 + 0.2,
        PLUG_Y - MAG_HEAD_W / 2 - 0.2,
        PLUG_Y + MAG_HEAD_W / 2 + 0.2,
        -FLOOR_T - MAG_HEAD_H,
        -FLOOR_T + 1.0,
    )
    # 底部出线孔
    h -= cyl_z(0, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 4.0, 2.5, 5.0)
    # 两颗 M2 固定孔
    for dx in (-7.0, 7.0):
        h -= cyl_z(dx, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 4.0, 1.1, MAG_HEAD_H + 5.0)
    return h


def press_finger():
    """隐形短压指 (局部坐标：轴心在原点，绕 X 轴旋转；PRESS_DEG=0° 时沿 -Y 伸出至按键正上方)。"""
    # 轴毂
    f = cyl_x(-2.4, 0, 0, 3.6, 4.8)
    # 主悬臂 (从 y=0 沿 -Y 伸至 y=-ARM_LEN)
    f += B(-2.2, 2.2, -ARM_LEN - 2.4, 0.0, -2.2, 2.2)
    # 末端下压指头 (下探至硅胶垫安装面)
    f += B(-2.4, 2.4, -ARM_LEN - 2.6, -ARM_LEN + 2.6, -(PAD_DROP - PAD_T), 2.0)
    # 舵盘适配长槽 (4-14mm 通用 M2 固定槽，兼容任意 MG90S 舵盘孔距)
    f -= cyl_x(-3.0, 0, 0, 1.15, 6.0)
    f -= B(-3.0, 3.0, -14.5, -4.0, -1.1, 1.1)
    return f


def pad():
    """压指末端柔性硅胶触头。"""
    return cyl_z(0.0, -ARM_LEN, -PAD_DROP, PAD_R, PAD_T)


def servo(c=0.0):
    """MG90S 金属齿舵机包络 (轴心在 (c, SHAFT_Y, SHAFT_Z)，输出轴指向 +X)。"""
    # 舵机主体位于轴左侧 X = c - 28 .. c - 5.5
    x0 = c - SV_H - 5.5
    y0 = SHAFT_Y - SV_SHAFT_OFF
    s = B(x0, x0 + SV_H, y0, y0 + SV_L, SHAFT_Z - SV_W / 2, SHAFT_Z + SV_W / 2)
    # 安装耳
    s += B(x0 + SV_EAR_POS, x0 + SV_EAR_POS + SV_EAR_T, y0 - 4.85, y0 + SV_L + 4.85, SHAFT_Z - SV_W / 2, SHAFT_Z + SV_W / 2)
    # 输出轴凸台与花键
    s += cyl_x(x0 + SV_H, SHAFT_Y, SHAFT_Z, 5.5, 3.5)
    s += cyl_x(x0 + SV_H + 3.5, SHAFT_Y, SHAFT_Z, 2.3, 2.2)
    return s


def mag_plug(c=0.0):
    """底部磁吸 Type-C 线头 (微露槽底 0.6mm，设备放入即自动吸合充电)。"""
    p = B(
        c - MAG_HEAD_T / 2,
        c + MAG_HEAD_T / 2,
        PLUG_Y - MAG_HEAD_W / 2,
        PLUG_Y + MAG_HEAD_W / 2,
        -MAG_HEAD_H,
        MAG_TIP_PROTRUDE,
    )
    # 金色 Pogo 触点面示意
    p += cyl_z(c, PLUG_Y, -MAG_HEAD_H - 8.0, 1.8, 8.0)
    return p


def microswitch(c=0.0):
    """槽底滚轮微动开关 (在位检测)。"""
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -FLOOR_T - sz, -FLOOR_T)
    lever = Pos(c, SW_Y - 8.5, -FLOOR_T + 0.2) * Rot(10, 0, 0) * B(-2, 2, 0, 16, -0.3, 0.3)
    return s + lever + cyl_x(c - 1.5, SW_Y + 6.5, -1.0, 2.0, 3.0)


def device():
    """华为随行 WiFi 3 Pro 机身 + 底部常驻磁吸 Type-C 吸头。"""
    d = B(-DEV_T / 2, DEV_T / 2, 0, DEV_L, 0, DEV_W)
    d = fillet(d.edges().filter_by(Axis.X), 10.5)
    # 底部常驻磁吸头 (贴合机身底面)
    tip = B(-3.2, 3.2, DEV_L / 2 - 5.2, DEV_L / 2 + 5.2, -0.6, 0.5)
    return d + tip


def device_button():
    by = DEV_L - BTN_FROM_REAR
    return B(-BTN_FACE / 2, BTN_FACE / 2, by - BTN_LEN / 2, by + BTN_LEN / 2, DEV_W - 0.01, BTN_Z)


def oled_module():
    """0.96 寸 SSD1306 I2C OLED 屏幕模块 (斜置嵌入前倾面板)。"""
    return (
        Pos(OLED_CX, -13.2, -19.0)
        * Rot(-28, 0, 0)
        * Box(OLED_W, 2.2, OLED_H)
    )


def ui_button():
    """前面板多功能实体轻触键 (短按切换 OLED 页面 / 长按一键全部唤醒)。"""
    return (
        Pos(BTN_UI_CX, -13.5, -19.2)
        * Rot(-28, 0, 0)
        * Rot(-90, 0, 0)
        * Cylinder(3.2, 4.0)
    )


def foot():
    return cyl_z(0, 0, -FLOOR_T - BASE_H - 3.5, 5.8, 4.5)


def boards():
    """底座内部电控模块布局 (ESP32-WROOM / PCA9685 / DS3231 RTC / 6 路高边 MOS 充电板)。"""
    z = -FLOOR_T - BASE_H + BASE_WALL + 1.5
    return {
        "esp32": (
            B(14, 70, 12, 42, z, z + 1.6) + B(32, 50, 16, 34, z + 1.6, z + 5.0),
            "#1e3a5f",
            "ESP32-WROOM-32 主控",
            "负责 Wi-Fi SSID 主动扫描闭环、定时调度、Web H5 服务、OLED 显示与 PCA9685 控制。",
        ),
        "ds3231": (
            B(78, 114, 14, 36, z, z + 1.6) + cyl_z(96, 25, z + 1.6, 8.5, 4.5),
            "#0f5132",
            "DS3231 高精度 RTC 时钟",
            "自带 CR2032 纽扣电池，断电断网照样精准走时，保障定时开机永不失效。",
        ),
        "pca9685": (
            B(124, 186, 14, 40, z, z + 1.6) + B(126, 184, 16, 24, z + 1.6, z + 9.0),
            "#1b5e20",
            "PCA9685 16 路舵机驱动板",
            "I2C 驱动 6 路 MG90S，OE 引脚上拉防上电抖动误按，动作完自动断 PWM 防发热。",
        ),
        "mos_array": (
            B(20, W - 20, 74, 112, z, z + 1.6) + B(24, W - 24, 82, 96, z + 1.6, z + 8.0),
            "#5c3d7a",
            "6 路高边 MOS 充电管理板",
            "每槽独立通断 + 自恢复保险丝 + 5V 母线电压监测 (<4.75V 自动卸载)。",
        ),
        "dc_inlet": (
            cyl_y(28.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 18.0, 4.5, 16.0),
            "#2c3539",
            "DC5525 5V/10A 电源座",
            "大电流独立 5V 输入，支持 3 槽并发快充 + 舵机无压降动作。",
        ),
    }
