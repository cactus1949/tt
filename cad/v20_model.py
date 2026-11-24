"""WifiRack v2.0 极简 NAS 水平抽屉式 6 槽工作站 + 顶部全封闭偏心凸轮直推顶针 3D 建模。

所有打印件 100% 平底零支撑；包含真实中间微隆起鹅卵石机身、12 步精细装机结构、
底座→槽座真实 3D 走线束示意、以及全部 84 颗紧固件 (黄铜热熔螺母 + 不锈钢螺丝)。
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

from v20_params import *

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
    return [(x, y) for x in (20.0, w - 20.0) for y in (8.0, Y_BACK - 16.0)]


def base_body_screws(count=N):
    """6 颗 M3×12 底部合盖螺丝 (底面深沉孔直锁入槽座底部黄铜热熔螺母)。"""
    w = total_width(count)
    xs = (7.5, w - 7.5) if count <= 2 else (7.5, w / 2, w - 7.5)
    return [(x, y) for x in xs for y in (24.0, Y_BACK - 7.0)]


def lid_screws(count=N):
    """4 颗 M3×10 顶盖锁紧螺丝 (从顶盖四角沉孔直锁入顶部机舱 4 颗黄铜热熔螺母)。"""
    w = total_width(count)
    return [(x, y) for x in (10.0, w - 10.0) for y in (28.0, Y_BACK - 10.0)]


def cartridge_screws_local():
    return [(-10.5, 42.0), (10.5, 42.0), (-10.5, 96.0), (10.5, 96.0)]


def pcb_standoffs_xy(count=N):
    w = total_width(count)
    if count < 4:
        return []
    return [
        # 前排超宽敞区 (Y = 8..34，位于卡盒之前，上方净空 40mm！放 ESP32 / DS3231 / PCA9685)
        (20.0, 12.0), (68.0, 12.0), (20.0, 34.0), (68.0, 34.0),          # ESP32
        (86.0, 14.0), (114.0, 30.0),                                     # DS3231
        (134.0, 13.0), (134.0 + PCA_HOLE_X, 13.0),                       # PCA9685 前
        (134.0, 13.0 + PCA_HOLE_Y), (134.0 + PCA_HOLE_X, 13.0 + PCA_HOLE_Y), # PCA9685 后
        # 后排低矮区 (Y = 60..84，放超薄 6 路 MOS 条，距上方卡盒底面留足 17mm 净空！)
        (26.0, 62.0), (w - 26.0, 62.0), (26.0, 84.0), (w - 26.0, 84.0),
    ]


def base(count=N):
    """一体化深炭灰电控底座 (232×134×46mm，100% 零支撑；含深沉孔 M3×12 + 顶缘 2mm 定位围边)。"""
    w = total_width(count)
    z0, z1, t = -FLOOR_T - BASE_H, -FLOOR_T, BASE_WALL  # -51.0 .. -5.0
    floor_top = z0 + t

    b = B(0, w, Y_FRONT_BEZEL, Y_BACK, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), 6.0)

    # 38.16° 前倾 OLED 面板 (精确直线从 Y=-16, Z=-33 斜升至 Y=6, Z=-5，中点 Y=-5.0, Z=-19.0)
    front_cut = Plane.YZ * Polygon(
        (Y_FRONT_BEZEL, z0 + 18.0), (Y_FRONT_BEZEL - 4, z0 + 18.0),
        (Y_FRONT_BEZEL - 4, z1 + 2), (6.0, z1 + 2), (6.0, z1), align=None
    )
    b -= Pos(-1, 0, 0) * extrude(front_cut, amount=w + 2)

    # 内部主电控腔
    b -= B(t, w - t, 6.0 + t, Y_BACK - t, floor_top, z1 + 1)
    b -= B(t + 3, w - t - 3, Y_FRONT_BEZEL + 5.5, 6.0 + t + 1, floor_top, z1 - 8.5)

    # 顶缘 2.0mm 向上定位围边 (精准包裹 bay_body 底部内收阶梯)
    rim = B(0, w, Y_BAY_FRONT, Y_BACK, z1, z1 + LIP_H)
    rim = fillet(rim.edges().filter_by(Axis.Z), 6.0)
    rim -= B(1.6, w - 1.6, Y_BAY_FRONT + 1.6, Y_BACK - 1.6, z1 - 1.0, z1 + LIP_H + 1.0)
    b += rim
    # 前端平台延伸至 Y=6 承托露出机身下方
    b += B(3.0, w - 3.0, 6.0, Y_BAY_FRONT + 1.0, z1 - 3.0, z1)

    if count >= 4:
        oled_cx = w * 0.5 - 14.0
        btn_cx = w * 0.5 + 18.0
        # 严格垂直于 38.16° 前倾面开窗 (中点 Y=-5.0, Z=-19.0)，确保屏幕完全外露无遮挡！
        b -= Pos(oled_cx, -5.0, -19.0) * Rot(-38.16, 0, 0) * Box(OLED_VIEW_W + 0.8, 16.0, OLED_VIEW_H + 0.8)
        b -= Pos(btn_cx, -5.0, -19.0) * Rot(-38.16, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.6, 16.0)
        b += B(oled_cx - OLED_PCB_W / 2 - 2.5, oled_cx - OLED_PCB_W / 2, -2.0, 5.0, floor_top, -23.0)
        b += B(oled_cx + OLED_PCB_W / 2, oled_cx + OLED_PCB_W / 2 + 2.5, -2.0, 5.0, floor_top, -23.0)

    # 6 颗前下状态灯孔
    for i in range(count):
        b -= cyl_y(slot_cx(i, count), Y_FRONT_BEZEL - 2, z0 + 8.5, 2.0, 12.0)

    # 背部 I/O 与散热百叶
    if count >= 2:
        b -= cyl_y(26.0, Y_BACK - t - 2, z0 + 22.0, 4.2, t + 4)
        b -= B(42.0, 56.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 15.0, z0 + 29.0)
        b -= B(68.0, 80.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 18.0, z0 + 25.0)
        for x in range(106, int(w) - 18, 8):
            b -= B(x, x + 3.0, Y_BACK - t - 2, Y_BACK + 2, z0 + 14.0, z0 + 32.0)

    # 14 颗 PCB 立柱 + 3 处扎带理线桥
    for px, py in pcb_standoffs_xy(count):
        post = cyl_z(px, py, floor_top - 0.1, 3.0, 4.1)
        post -= cyl_z(px, py, floor_top + 0.5, M2_TAP_R, 4.0)
        b += post
    if count >= 4:
        for tx in (55.0, w / 2, w - 55.0):
            br = B(tx - 4.0, tx + 4.0, 44.0, 52.0, floor_top - 0.1, floor_top + 4.5)
            br -= B(tx - 5.0, tx + 5.0, 46.0, 50.0, floor_top + 0.5, floor_top + 2.8)
            b += br

    for fx, fy in feet_xy(count):
        b -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.5)

    # 6 处深沉孔 M3×12 合盖立柱 (沉台直达 Z = -11.0 mm，顶部留 6mm 法兰！)
    for sx, sy in base_body_screws(count):
        b += cyl_z(sx, sy, floor_top - 0.1, 4.8, BASE_H - t + 0.1)
        b -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, BASE_H + 2.0)
        b -= cyl_z(sx, sy, z0 - 0.5, 3.2, BASE_H - 5.5)

    return b


def bay_body(count=N):
    """一体化 6 槽 NAS 水平推入机身 + 顶部偏心凸轮暗舱 (100% 纯平底面 Z=-5.0，零支撑打印！)。"""
    w = total_width(count)
    inset = 1.6 + PRINT_TOL

    # 底部 2.2mm 内收阶梯 (嵌套入 base 顶缘围边)
    lower = B(inset, w - inset, Y_BAY_FRONT + inset, Y_BACK - inset, -FLOOR_T, -FLOOR_T + LIP_H + 0.2)
    lower = fillet(lower.edges().filter_by(Axis.Z), 4.5)

    # 主机身外壳 (从 Z = -2.8 一直升至顶部暗舱上沿 Z = 94.0，外轮廓极其干净极简！)
    upper = B(0, w, Y_BAY_FRONT, Y_BACK, -FLOOR_T + LIP_H + 0.2, CAM_BAY_TOP_Z)
    upper = fillet(upper.edges().filter_by(Axis.Z), 6.0)
    body = lower + upper

    # 顶部凸轮机舱内部掏空 (Z = ROOF_FLOOR_Z = 65.54 .. 95.0，四周留 3.2mm 壁厚)
    body -= B(3.2, w - 3.2, Y_BAY_FRONT + 3.2, Y_BACK - 3.2, ROOF_FLOOR_Z, CAM_BAY_TOP_Z + 2.0)

    # 后部竖直走线竖井 (从顶部暗舱直通到底座后方，隐藏全部 6 根舵机线！)
    body -= B(14.0, w - 14.0, Y_BACK - 12.0, Y_BACK - 4.0, -FLOOR_T - 1.0, ROOF_FLOOR_Z + 1.0)

    # 6 个水平推入式设备仓 + 底部纵向 3.2mm 磁吸头滑槽 + 顶部 Ø6.4mm 顶针导向套筒 + 舵机安装支架
    for i in range(count):
        c = slot_cx(i, count)
        px = plug_x(i, count)
        bx = btn_x(i, count)

        # 1. 水平推入仓腔 (从前脸 Y=18 直入止位面 Y=101.12，高 60.54mm，宽 20.08mm 适配微隆起机身！)
        body -= B(c - SLOT_X / 2, c + SLOT_X / 2, Y_BAY_FRONT - 1.0, Y_BAY_BACK, 0.0, BAY_CEIL_Z)
        # 仓口四周 45° 喇叭口导向倒角 (盲插一推即入)
        for sign in (-1, 1):
            body -= Pos(c + sign * (SLOT_X / 2), Y_BAY_FRONT, BAY_CEIL_Z / 2) * Rot(0, 0, 45) * Box(3.0, 3.0, BAY_CEIL_Z + 2)
        # 仓底左侧防呆指示凹槽 (直观提示正面黑灯条朝左)
        body -= B(c - SLOT_X / 2 + 1.0, c - SLOT_X / 2 + 3.5, Y_BAY_FRONT - 0.5, Y_BAY_FRONT + 5.0, -0.8, 0.5)

        # 2. 底部纵向 3.2mm 磁吸头滑槽 (从前脸 Y=18 直通磁吸座 Y=58，2.8mm 磁吸头无摩擦滑入！)
        body -= B(px - 5.2, px + 5.2, Y_BAY_FRONT - 1.0, PLUG_Y + 8.0, -MAG_WELL_D, 0.5)
        # 磁吸线头穿透窗
        body -= B(px - 4.3, px + 4.3, PLUG_Y - 6.8, PLUG_Y + 6.8, -FLOOR_T - 1.0, -MAG_WELL_D + 0.5)

        # 3. 后段滚轮微动开关穿透窗 (Y = 88.0) + 槽底卡盒 4×M2 固定孔
        body -= B(c - 2.8, c + 2.8, SW_Y - 10.5, SW_Y + 10.5, -FLOOR_T - 1.0, 0.5)
        for dx, cy in cartridge_screws_local():
            body -= cyl_z(c + dx, cy, -FLOOR_T - 0.5, M2_TAP_R, FLOOR_T - 0.5)

        # 4. 顶部垂直导向顶针通孔 (精确对准偏心 -3.00mm 电源键中心 bx, BTN_Y=77.62！)
        body -= cyl_z(bx, BTN_Y, BAY_CEIL_Z - 1.0, PLUNGER_R + PRINT_TOL, ROOF_FLOOR_Z - BAY_CEIL_Z + 2.0)

        # 5. 顶部暗舱内：横卧 MG90S 舵机固定座 (位于顶针后方 Y = 85..104，2×M2 螺丝竖直锁紧，零支撑！)
        # 舵机轴指向前方 (-Y)，轴心 (bx, Y_cam, CAM_SHAFT_Z = 80.5)
        sv_y0 = BTN_Y + 8.5  # 86.1 mm (紧贴凸轮后方)
        mount = B(bx - 11.0, bx + 11.0, sv_y0, sv_y0 + 16.0, ROOF_FLOOR_Z - 0.1, CAM_SHAFT_Z - SV_W / 2 - 0.2)
        body += mount
        # 两侧耳片立柱 (供 MG90S 竖直 M2×8 锁紧)
        for sgn in (-1, 1):
            ear_x = bx + sgn * (SV_HOLE_SPAN / 2)
            post = B(ear_x - 3.2, ear_x + 3.2, sv_y0 + 2.0, sv_y0 + 10.0, ROOF_FLOOR_Z - 0.1, CAM_SHAFT_Z + 6.0)
            post -= cyl_y(ear_x, sv_y0 + 1.0, CAM_SHAFT_Z, M2_TAP_R, 10.0)
            body += post

    # 顶部四角 4 根 M3 热熔螺母立柱 (供全封闭顶盖 4×M3×10 锁紧)
    for sx, sy in lid_screws(count):
        p = cyl_z(sx, sy, ROOF_FLOOR_Z - 0.1, 4.5, CAM_BAY_TOP_Z - ROOF_FLOOR_Z + 0.1)
        p -= cyl_z(sx, sy, CAM_BAY_TOP_Z - 6.2, M3_INSERT_R, 6.8)
        body += p

    # 底部 6 颗 M3×5×4.5 热熔螺母盲孔 (全部位于两侧厚壁/后壁下方，绝不顶穿！)
    for sx, sy in base_body_screws(count):
        body -= cyl_z(sx, sy, -FLOOR_T - 0.5, M3_INSERT_R, 6.7)

    return body


def top_lid(count=N):
    """全封闭极简平顶外盖 (顶面朝下倒扣零支撑打印；外部 0 缝隙、0 裸露机构！)。"""
    w = total_width(count)
    lid = B(0, w, Y_BAY_FRONT, Y_BACK, CAM_BAY_TOP_Z, CAM_BAY_TOP_Z + LID_H)
    lid = fillet(lid.edges().filter_by(Axis.Z), 6.0)
    # 顶部四边 3mm 精致倒角
    for poly in (
        ((Y_BAY_FRONT - 1, CAM_BAY_TOP_Z + LID_H - 3.0), (Y_BAY_FRONT - 1, CAM_BAY_TOP_Z + LID_H + 1), (Y_BAY_FRONT + 3.0, CAM_BAY_TOP_Z + LID_H + 1)),
        ((Y_BACK + 1, CAM_BAY_TOP_Z + LID_H - 3.0), (Y_BACK + 1, CAM_BAY_TOP_Z + LID_H + 1), (Y_BACK - 3.0, CAM_BAY_TOP_Z + LID_H + 1)),
    ):
        lid -= Pos(-1, 0, 0) * extrude(Plane.YZ * Polygon(*poly, align=None), amount=w + 2)
    # 底部 2mm 内定位止口 (避让四角 M3 热熔螺母立柱)
    lip = B(3.45, w - 3.45, Y_BAY_FRONT + 3.45, Y_BACK - 3.45, CAM_BAY_TOP_Z - 2.0, CAM_BAY_TOP_Z)
    lip -= B(6.0, w - 6.0, Y_BAY_FRONT + 6.0, Y_BACK - 6.0, CAM_BAY_TOP_Z - 3.0, CAM_BAY_TOP_Z + 1.0)
    for sx, sy in lid_screws(count):
        lip -= cyl_z(sx, sy, CAM_BAY_TOP_Z - 3.0, 5.0, 4.0)
    lid += lip
    # 四角 4 颗 M3×10 沉头螺丝孔
    for sx, sy in lid_screws(count):
        lid -= cyl_z(sx, sy, CAM_BAY_TOP_Z - 3.0, M3_CLEAR_R, LID_H + 4.0)
        lid -= cyl_z(sx, sy, CAM_BAY_TOP_Z + LID_H - 3.2, M3_HEAD_R, 4.0)
    return lid


def slot_cartridge(mag_style="oval"):
    """槽底一体式功能卡盒 (合并偏心磁吸座 Y=50.2 + 后段微动座 Y=88.0)，100% 平底零支撑！"""
    z_bot, z_top = -FLOOR_T - MAG_HEAD_H - 2.5, -FLOOR_T
    h = B(-13.2, 13.2, 37.0, 101.0, z_bot, z_top)

    if mag_style == "round":
        h -= cyl_z(PLUG_X_OFF, PLUG_Y, -FLOOR_T - MAG_HEAD_H, 4.75 + PRINT_TOL, MAG_HEAD_H + 1.0)
    elif mag_style == "wide":
        h -= B(PLUG_X_OFF - 4.25, PLUG_X_OFF + 4.25, PLUG_Y - 6.75, PLUG_Y + 6.75, -FLOOR_T - MAG_HEAD_H, z_top + 1.0)
    else:
        h -= B(
            PLUG_X_OFF - MAG_HEAD_T / 2 - PRINT_TOL, PLUG_X_OFF + MAG_HEAD_T / 2 + PRINT_TOL,
            PLUG_Y - MAG_HEAD_W / 2 - PRINT_TOL, PLUG_Y + MAG_HEAD_W / 2 + PRINT_TOL,
            -FLOOR_T - MAG_HEAD_H, z_top + 1.0,
        )
    h -= cyl_z(PLUG_X_OFF, PLUG_Y, z_bot - 1.0, 2.5, 4.0)

    sw_sx, sw_sy, sw_sz = SW_BODY
    h -= B(-sw_sx / 2 - PRINT_TOL, sw_sx / 2 + PRINT_TOL, SW_Y - sw_sy / 2 - PRINT_TOL, SW_Y + sw_sy / 2 + PRINT_TOL, z_top - sw_sz - 0.5, z_top + 1.0)
    h -= B(-2.5, 2.5, SW_Y - 7.0, SW_Y + 7.0, z_bot - 1.0, z_top - sw_sz)
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        h -= cyl_x(-14.0, SW_Y + dy, z_top - 5.2, M2_CLEAR_R, 28.0)

    for dx, cy in cartridge_screws_local():
        h -= cyl_z(dx, cy, z_bot - 1.0, M2_CLEAR_R, z_top - z_bot + 2.0)
        h -= cyl_z(dx, cy, z_bot - 0.5, 2.3, 6.0)
    return h


def plunger():
    """2.4mm 纯直线垂直导向顶针 (局部坐标：底面在 Z=0，顶帽在 Z=PLUNGER_LEN)。"""
    # 导杆 (Ø6mm) + 顶部大圆帽 (防掉出并承接凸轮滚压) + 底部硅胶垫凹槽
    p = cyl_z(0, 0, 0.0, PLUNGER_R, PLUNGER_LEN)
    p += cyl_z(0, 0, PLUNGER_LEN - 2.5, 5.2, 2.5)
    p -= cyl_z(0, 0, -0.1, 2.55, 0.7)
    return p


def plunger_pad():
    return cyl_z(0, 0, -1.2, 2.4, 1.4)


def eccentric_cam():
    """2.6mm 偏心凸轮 (局部坐标：轴心在原点，绕 Y 轴旋转；0° 时扁平侧朝下待机，90° 时凸桃朝下直压 2.4mm！)。"""
    # 中心圆盘 R=5.8 + 偏心凸桃向 +X 偏出 2.6mm -> 旋转 90° 后凸桃朝 -Z 精准直压顶针 2.4mm！
    c = cyl_y(0, -2.5, 0, CAM_R_MIN, 5.0)
    c += cyl_y(2.6, -2.5, 0, CAM_R_MIN, 5.0)
    c -= cyl_y(0, -3.5, 0, M2_CLEAR_R, 7.0)
    return c


def cam_horn():
    """MG90S 原装白色单臂舵盘 (紧贴偏心凸轮背面 Y = +2.5..+4.5)。"""
    h = cyl_y(0, 2.5, 0, 3.8, 2.0) + B(-2.0, 9.5, 2.5, 4.5, -2.0, 2.0)
    return h - cyl_y(0, 2.0, 0, 1.1, 3.0)


def cam_screws():
    return (cyl_y(0, -3.2, 0, 1.8, 1.4) + cyl_y(0, -1.8, 0, 1.0, 7.0)
            + cyl_y(5.5, -3.2, 0, 1.8, 1.4) + cyl_y(5.5, -1.8, 0, 1.0, 7.0))


def top_servo(bx=0.0):
    """顶部暗舱横卧 MG90S 舵机 (输出轴指向 -Y 前方，直接驱动偏心凸轮！)。"""
    y_front = BTN_Y + 8.5  # 舵机机身前表面 (凸轮轴心在 BTN_Y)
    # 机身沿 X 居中于 bx (长 SV_L=22.8? 横卧时宽 SV_W=12.2 沿 Z，长 SV_L=22.8 沿 X，深 SV_H=22.5 沿 Y！)
    x_center = bx + (SV_L / 2 - SV_SHAFT_OFF)  # 让输出轴精确落在 X = bx！
    s = B(x_center - SV_L / 2, x_center + SV_L / 2, y_front, y_front + SV_H, CAM_SHAFT_Z - SV_W / 2, CAM_SHAFT_Z + SV_W / 2)
    s += B(
        x_center - SV_EAR_L / 2, x_center + SV_EAR_L / 2,
        y_front + 4.5, y_front + 4.5 + SV_EAR_T,
        CAM_SHAFT_Z - SV_W / 2, CAM_SHAFT_Z + SV_W / 2,
    )
    # 向前伸出的输出轴圆台与花键 (插进白色舵盘)
    s += cyl_y(bx, y_front - 4.0, CAM_SHAFT_Z, 5.5, 4.0)
    s += cyl_y(bx, y_front - 6.2, CAM_SHAFT_Z, 2.3, 2.2)
    return s


def top_servo_screws(bx=0.0):
    y_front = BTN_Y + 8.5
    items = []
    for sgn in (-1, 1):
        ex = bx + sgn * (SV_HOLE_SPAN / 2)
        items.append(cyl_y(ex, y_front + 3.0, CAM_SHAFT_Z, 1.8, 1.5) + cyl_y(ex, y_front + 4.5, CAM_SHAFT_Z, 1.0, 8.0))
    return items[0] + items[1]


def wiring_harness(count=N):
    """Step 3 专用：真实 3D 内部线束示意 (直观展示底座电路板如何通过走线孔连到槽座微动、磁吸与顶部舵机！)。"""
    w = total_width(count)
    z_bus = -FLOOR_T - BASE_H + BASE_WALL + 8.0
    # 主干 5V 电源母线 (红/橙) + I2C/舵机排线直通后部竖井向上爬升到顶部暗舱！
    trunk = B(24.0, w - 24.0, 46.0, 50.0, z_bus, z_bus + 3.0)
    # 向上穿入后部竖井直达顶部舵机仓的 6 路舵机排线束
    riser = B(w * 0.5 - 8.0, w * 0.5 + 8.0, Y_BACK - 10.0, Y_BACK - 6.0, z_bus, ROOF_FLOOR_Z + 6.0)
    # 从前排 PCA9685 连向后部竖井的扁平通道
    bridge = B(w * 0.5 - 6.0, w * 0.5 + 6.0, 34.0, Y_BACK - 8.0, z_bus, z_bus + 2.5)
    return trunk + riser + bridge


def brass_inserts_all(count=N):
    items = []
    for sx, sy in base_body_screws(count):
        items.append(cyl_z(sx, sy, -FLOOR_T, 2.25, 5.0) - cyl_z(sx, sy, -FLOOR_T - 0.5, 1.5, 6.0))
    for sx, sy in lid_screws(count):
        items.append(cyl_z(sx, sy, CAM_BAY_TOP_Z - 5.2, 2.25, 5.0) - cyl_z(sx, sy, CAM_BAY_TOP_Z - 5.5, 1.5, 6.0))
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


def cartridge_screws_local_mesh():
    z_bot = -FLOOR_T - MAG_HEAD_H - 2.5
    items = []
    for dx, cy in cartridge_screws_local():
        items.append(cyl_z(dx, cy, z_bot + 3.5, 1.9, 1.6) + cyl_z(dx, cy, z_bot + 5.1, 1.0, 12.0))
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        items.append(cyl_x(-13.5, SW_Y + dy, -FLOOR_T - 5.2, 1.0, 27.0) + cyl_x(-14.8, SW_Y + dy, -FLOOR_T - 5.2, 1.9, 1.4))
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


def top_lid_screws(count=N):
    items = [cyl_z(sx, sy, CAM_BAY_TOP_Z + LID_H - 3.0, 2.7, 2.8) + cyl_z(sx, sy, CAM_BAY_TOP_Z - 4.5, 1.5, 8.0) for sx, sy in lid_screws(count)]
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def mag_plug(px=0.0):
    p = B(px - MAG_HEAD_T / 2, px + MAG_HEAD_T / 2, PLUG_Y - MAG_HEAD_W / 2, PLUG_Y + MAG_HEAD_W / 2, -FLOOR_T - MAG_HEAD_H, -MAG_WELL_D)
    return p + cyl_z(px, PLUG_Y, -FLOOR_T - MAG_HEAD_H - 6.0, 1.8, 6.0)


def microswitch(c=0.0):
    sx, sy, sz = SW_BODY
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, -FLOOR_T - sz, -FLOOR_T)
    lever = Pos(c, SW_Y - 8.5, -FLOOR_T + 0.2) * Rot(10, 0, 0) * B(-2, 2, 0, 16, -0.3, 0.3)
    return s + lever + cyl_x(c - 1.5, SW_Y + 6.5, -1.0, 2.0, 3.0)


def device():
    """华为随行 WiFi 3 Pro 真实「中间微隆起鹅卵石」3D 模型：
    两侧主体 16.4mm，正反面中心平滑隆起至实测峰值 18.28mm，还原真实手感与弧面间隙！
    """
    # 基础鹅卵石本体 (厚 16.4mm，四周大圆角)
    core = B(-8.2, 8.2, 0, DEV_L, 0, DEV_W)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Y), 4.5)
    # 中间正反微隆起弧面 (从 16.4mm 平滑隆起至卡尺峰值 18.28mm，单侧隆起 +0.94mm)
    belly = B(-DEV_T / 2, DEV_T / 2, 14.0, DEV_L - 14.0, 9.0, DEV_W - 9.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Y), 5.5)
    # 底部偏心 -3.32mm 常驻磁吸 Type-C 吸头 (突出 2.8mm)
    tip = B(PLUG_X_OFF - 3.4, PLUG_X_OFF + 3.4, PLUG_FROM_FRONT - 5.4, PLUG_FROM_FRONT + 5.4, -MAG_TIP_OUT, 0.5)
    return core + belly + tip


def device_led_strip():
    return B(-DEV_T / 2 - 0.1, -DEV_T / 2 + 0.4, 2.0, 68.0, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2)


def device_button():
    by = DEV_L - BTN_FROM_REAR
    return B(BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2, by - BTN_LEN / 2, by + BTN_LEN / 2, DEV_W - 0.01, BTN_Z)


def oled_module(count=N):
    w = total_width(count)
    return Pos(w * 0.5 - 14.0, -4.2, -19.6) * Rot(-38.16, 0, 0) * Box(OLED_VIEW_W, 2.2, OLED_VIEW_H)


def ui_button(count=N):
    w = total_width(count)
    return Pos(w * 0.5 + 18.0, -5.6, -18.5) * Rot(-38.16, 0, 0) * Rot(-90, 0, 0) * Cylinder(3.2, 4.0)


def foot():
    return cyl_z(0, 0, -FLOOR_T - BASE_H - 3.5, 5.8, 4.5)


def boards(count=N):
    w = total_width(count)
    z = -FLOOR_T - BASE_H + BASE_WALL + 4.0  # -43.8 mm
    return {
        "esp32": (
            B(16, 72, 8, 38, z, z + 1.6) + B(34, 52, 12, 30, z + 1.6, z + 5.0),
            "#1e3a5f", "ESP32-WROOM-32 主控",
            "锁于底座前排无遮挡区 (上方净空 40mm)，4×M2×5 固定。",
        ),
        "ds3231": (
            B(82, 120, 10, 34, z, z + 1.6) + cyl_z(101, 22, z + 1.6, 8.5, 4.5),
            "#0f5132", "DS3231 RTC 时钟",
            "带 CR2032 电池，断电断网精准保时。",
        ),
        "pca9685": (
            B(131, 193, 10, 35, z, z + 1.6) + B(133, 191, 12, 20, z + 1.6, z + 9.0),
            "#1b5e20", "PCA9685 舵机驱动板",
            "56×19mm 实测孔距 4×M2×5 固定；6 路舵机线经后部竖井直连顶部暗舱！",
        ),
        "mos_array": (
            B(22, w - 22, 58, 88, z, z + 1.6) + B(26, w - 26, 66, 80, z + 1.6, z + 6.5),
            "#5c3d7a", "6 路低矮 MOS 充电条",
            "顶面仅 -35.7mm，距上方槽底卡盒 (-19.5mm) 留足 16.2mm 净空！",
        ),
        "dc_inlet": (
            cyl_y(26.0, Y_BACK - 16.0, -FLOOR_T - BASE_H + 22.0, 4.2, 16.0),
            "#2c3539", "DC5525 5V/10A 电源座",
            "独立 5V 大电流母线输入。",
        ),
    }
