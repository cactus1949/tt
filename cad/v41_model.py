"""WifiRack v5.2 实机实测全面定型版实体建模模块 (100% 零支撑，0.0000 mm³ 零干涉！)：
1. 实机镜像修正：设备正面朝右 (+X 刚性基准壁，收紧至 9.65mm 消除松垮)，背面电池盖朝左 (-X 45° 燕尾双弹簧防脱滑块)；
   Type-C 充电口 (+3.32mm) 对齐前壁居中 Z=53.4mm，电源键 (+3.00mm) 自然落于下方 Z_REL=22.5mm，与实机 WiFi 3 Pro 100% 吻合！
2. 前低后高阶梯易取控制台：中排 6 槽主体与前盖降至 SLOT_TOP_Z = 81.5mm -> 随身 Wi-Fi 外露 21.8mm（翻倍易捏拔！），
   后壁 Y=61.5..64.74 垂直无缝升至 Z=92.5mm 与后排 UKey 高台齐平，100% 零悬垂全封闭防尘！
3. 前/后盖彻底取消易留大缝的燕尾弹片扣：改 5× 齐平沉头 M3×8 螺丝直锁主体热熔螺母 + 内嵌止口挡光唇 + 取消对接面 V 倒角，合盖零大缝！
4. 纯 2 块已购欣薇 1 拖 4 Hub（砍掉方案 B / Hub C），内置绿联 AX900 移至左中段 X=85 紧邻 Hub A 口 1 短线直连零掉盘！
"""
import math

from build123d import *  # noqa: F401, F403
import v40_model as V40
from v41_params import *  # noqa: F401, F403


def side_door_screws_v41():
    """v5.2 左侧门板 4 颗 M3 螺丝位：上部两颗在 Z=77.0mm，完整让出顶部 1B 磁吸收纳仓！"""
    return [(y, z) for y in (Y_FRONT + 7.5, Y_BACK - 7.5) for z in (8.5, SIDE_DOOR_TOP_SCREW_Z)]


def servo_rail_screw_xs_v52():
    """v5.3 舵机梁 3 颗 M3×10 锁定螺丝 X 坐标 (54.0, 153.5, 219.5)：全部避开 6 个凸轮轨迹，预装好舵机+凸轮整梁直接从后窗平推滑入！"""
    return (54.0, 153.5, 219.5)


# 同步 v5.2 参数到复用的左侧仓几何函数
V40.BODY_TOP_Z = BODY_TOP_Z
V40.OLED_CY = OLED_CY
V40.BTN_UI_CY = BTN_UI_CY
V40.side_door_screws = side_door_screws_v41
V40.servo_rail_screw_xs = servo_rail_screw_xs_v52

from v40_model import (  # noqa: E402
    B, rbox_x, rbox_y, rbox_z, cyl_x, cyl_y, cyl_z, cone_x, cone_y, cone_z,
    extrude_x, extrude_y, _union_all,
    mos_bridge, mag_clip, front_mag_plug,
    plunger_spring, eccentric_cam, cam_horn, cam_screws,
    microswitch, microswitch_screws,
    oled_module, oled_screws,
    ui_button, ui_button_body, foot, side_boards, dc_inlet_pin,
    rocker_switch_body, rocker_switch_toggle, ina3221_boards, ina3221_details,
    side_board_details, fan_screws_all, side_bay_inserts,
    pcb_screws_lower, pcb_screws_upper, bottom_plate_screws,
    side_door_external_screws, seam_join_screw_models,
    mag_clip_screws, fan_4010,
    feet_xy, bottom_screws, side_door_screws, seam_join_screws,
)

servo_rail_screw_xs = servo_rail_screw_xs_v52


# ======================== 1. v5.2 非对称收紧设备槽截面 + 左侧 (-X) 双弹簧防脱滑块 ========================
def _asym_slot_profile(cx: float, y0: float, y1: float,
                       pos_mid: float, pos_end: float,
                       neg_mid: float, neg_end: float,
                       corner_r: float = 3.0):
    """生成贴合华为随行 WiFi 的非对称平滑鼓弧槽截面：
    - +X 正面基准壁紧贴 (9.65mm) 消除松垮；
    - -X 背面侧留 10.10mm 给弧形电池盖与双弹簧防脱滑块。
    """
    ym = (y0 + y1) / 2.0
    hy = (y1 - y0) / 2.0
    pts = []
    steps = 20
    # +X 侧 (y0+r -> y1-r)
    for k in range(steps + 1):
        y = (y0 + corner_r) + (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = pos_end + (pos_mid - pos_end) * (1.0 - u * u)
        pts.append((cx + rx, y))
    rx_p_end = pos_end + (pos_mid - pos_end) * (1.0 - ((hy - corner_r) / hy) ** 2)
    rx_n_end = neg_end + (neg_mid - neg_end) * (1.0 - ((hy - corner_r) / hy) ** 2)
    # 右上圆角 (y1, +X)
    for deg in range(15, 91, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_p_end - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    # 左上圆角 (y1, -X)
    for deg in range(90, 181, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_n_end - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    # -X 侧 (y1-r -> y0+r)
    for k in range(steps + 1):
        y = (y1 - corner_r) - (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = neg_end + (neg_mid - neg_end) * (1.0 - u * u)
        pts.append((cx - rx, y))
    # 左下圆角 (y0, -X)
    for deg in range(195, 271, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_n_end - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    # 右下圆角 (y0, +X)
    for deg in range(270, 355, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_p_end - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    return Polygon(*pts, align=None)


def _stadium_xz(x_w: float, z0: float, z1: float, y0: float, y1: float):
    zc = (z0 + z1) / 2.0
    h = z1 - z0
    r = min(x_w / 2.0 - 0.02, h / 2.0 - 0.02)
    return Pos(0, y0, zc) * extrude(
        Plane.XZ * RectangleRounded(x_w, h, r),
        amount=y1 - y0,
        dir=(0, 1, 0),
    )


def _slot_clamp_pocket(c: float):
    """单个槽左侧 (-X 背面侧) 的 0 支撑「45° 燕尾防脱滑块腔」(从 Z=0 底面直通装入，Z=65..75.2 严格 45° 自支撑封顶!)。"""
    yc = CLAMP_Y_CENTER
    hw = CLAMP_WIN_HALF_Y
    hd = hw + CLAMP_DT_FLARE
    x_pass = c - 3.8
    x0 = c - CLAMP_DT_X0
    x1 = c - CLAMP_DT_X1
    x2 = c - CLAMP_PKT_X1

    # 竖直贯通段 (Z=-0.5..65.0，逆时针点序 + 显式 dir=(0,0,1))
    pts = [
        (x2, yc - hd),
        (x1, yc - hd),
        (x0, yc - hw),
        (c - 8.8, yc - hw),
        (c - 8.8, yc + hw),
        (x0, yc + hw),
        (x1, yc + hd),
        (x2, yc + hd),
    ]
    pkt = Pos(0, 0, -0.5) * extrude(Polygon(*pts, align=None), amount=CLAMP_PKT_Z_TOP + 0.5, dir=(0, 0, 1))
    # 槽底 Z=0..3.5 滑块鼻端穿入缺口 (方便从底面 Z=0 3 秒滑入!)
    pkt += B(c - 10.4, x_pass, yc - hw, yc + hw, -0.5, SLOT_FLOOR_Z + 0.5)

    # 顶部严格 45° 自支撑封顶斜棚 (Z=65.0..75.4，从 x2=c-19.2 以 45° 收归 c-8.8，顶面 81.5mm 留足 6.1mm 纯白实壁!)
    roof_h = (c - 8.8) - x2  # 10.4 mm -> 封顶止于 75.4 < 81.5mm!
    pkt += extrude_y(yc - hd, yc + hd, [
        (x2, CLAMP_PKT_Z_TOP - 0.1),
        (c - 8.8, CLAMP_PKT_Z_TOP - 0.1),
        (c - 8.8, CLAMP_PKT_Z_TOP + roof_h),
    ])
    return pkt


def clamp_slider():
    """v5.3 工业级独立防脱双弹簧压紧滑块 (大弧度 R32.4mm 缓坡导引，丝滑落座绝不卡顿！)：
    - 顶部升级为 18.5mm 长切向大圆弧缓坡 (Z=46.0..64.5, R=32.4mm 顺滑切入竖直接触面，消除 45° 锐角顿挫感！)；
    - 两侧 45° 防脱燕尾翼 (-10.20..-13.40) 自动对中防脱，背后 Z=26 & Z=52 配 2×0.4×8×10mm 不锈钢轻压簧！
    """
    yc = CLAMP_Y_CENTER
    hw = CLAMP_WIN_HALF_Y - CLAMP_SLIDER_CLR   # 7.40 mm
    hd = hw + CLAMP_DT_FLARE                   # 10.60 mm
    xn = -CLAMP_NOSE_X_NOM                     # -4.40 mm (接触面，朝 +X!)
    x0 = -CLAMP_DT_X0                          # -10.20 mm (45° 燕尾起点 & 弹簧杯底)
    x1 = -CLAMP_DT_X1                          # -13.40 mm (45° 燕尾背沿)
    z0, z1 = CLAMP_Z_BOT, CLAMP_Z_TOP          # 0.50 .. 64.50 mm
    dx_nose = xn - x0                          # 5.80 mm
    ramp_bot = dx_nose                         # 底部保持紧凑 45° 斜角 (Z=0.5..6.3)
    z_tan = 46.0                               # 顶部切向大圆弧起点 Z (长 18.5mm 超缓大弧导入!)
    dz_top = z1 - z_tan                        # 18.50 mm
    arc_r = (dx_nose * dx_nose + dz_top * dz_top) / (2.0 * dx_nose)  # 32.40 mm
    phi_max = math.asin(dz_top / arc_r)        # 34.8° (顶部极柔顺切入!)

    # 精确 2D XZ 切向大圆弧滑块鼻部轮廓 (24 段圆弧零折角!)
    pts_xz = [(x0, z0), (xn, z0 + ramp_bot), (xn, z_tan)]
    n_arc = 24
    for k in range(1, n_arc + 1):
        phi = phi_max * (k / n_arc)
        px_a = xn - arc_r * (1.0 - math.cos(phi))
        pz_a = z_tan + arc_r * math.sin(phi)
        pts_xz.append((px_a, pz_a))
    pts_xz.append((x0, z1))
    nose_raw = extrude_y(yc - hw - 1.0, yc + hw + 1.0, pts_xz)

    # 与平滑 Y 向微收窄圆角包络求交 -> 完美获得 R32.4mm 大圆弧侧面 + 光滑圆角前棱!
    f_env0 = Plane.YZ.offset(x0 - 0.1) * Pos(yc, (z0 + z1) / 2.0) * RectangleRounded(2 * hw, (z1 - z0) + 4.0, 1.6)
    f_env1 = Plane.YZ.offset(xn + 0.1) * Pos(yc, (z0 + z1) / 2.0) * RectangleRounded(2 * (hw - 0.6), (z1 - z0) + 4.0, 1.8)
    nose = nose_raw & loft([f_env0, f_env1], ruled=True)

    f_dt0 = Plane.YZ.offset(x0 + 0.05) * Pos(yc, (z0 + z1) / 2.0) * RectangleRounded(2 * hw, z1 - z0, 1.6)
    f_dt1 = Plane.YZ.offset(x1) * Pos(yc, (z0 + z1) / 2.0) * RectangleRounded(2 * hd, z1 - z0, 1.6)
    wings = loft([f_dt1, f_dt0], ruled=True)

    s = nose + wings

    # 背面 (-X 侧) 双 Ø8.7mm 弹簧定位沉孔 + Ø5.2×2.8mm 中心防弯导向柱
    for sz in CLAMP_SPRING_ZS:
        s -= cyl_x(x1 - 0.5, yc, sz, CLAMP_SPRING_CUP_R, (x0 - x1) + 0.5)
        pin = cyl_x(x0 - 2.8, yc, sz, CLAMP_SPRING_PIN_R, 3.0)
        pin = chamfer([e for e in pin.edges() if abs(e.center().X - (x0 - 2.8)) < 0.05], 0.5)
        s += pin
    return s


def clamp_slider_printable():
    """滑块卧打摆放态：接触面 (X=-4.40) 平贴 Z=0 PEI 热床，45° 燕尾翼与双弹簧导向柱垂直向上生长，100% 零支撑！"""
    s = clamp_slider()
    rot_s = Rot(0, 90, 0) * s  # -X -> +Z
    bb = rot_s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2.0, -(bb.min.Y + bb.max.Y) / 2.0, -bb.min.Z) * rot_s


def clamp_springs(c: float = 0.0, retract: float = 0.0):
    """每槽左侧 (-X 腔内) 2 根 0.4×8×10mm 不锈钢轻压簧实体模型 (retract >= 0 表示向左 -X 退让压缩量)。"""
    x_left_wall = c - CLAMP_PKT_X1 + 0.15
    x_slider_cup = c - CLAMP_DT_X0 - retract - 0.15
    span = max(3.5, x_slider_cup - x_left_wall)
    rings = []
    for sz in CLAMP_SPRING_ZS:
        n_coils = 6
        for k in range(n_coils):
            xk = x_left_wall + span * (k + 0.5) / n_coils
            rings.append(cyl_x(xk - 0.22, CLAMP_Y_CENTER, sz, 4.0, 0.44) - cyl_x(xk - 0.30, CLAMP_Y_CENTER, sz, 3.55, 0.60))
    return _union_all(rings)


# ======================== 2. v5.2 前低后高阶梯 6 槽主体 (四角+底中 M3 螺丝锁柱，彻底消除盖板大缝!) ========================
def _rabbet_segments(x_lo: float, x_hi: float, cutouts, min_len: float = 8.0):
    """从 [x_lo, x_hi] 中挖除所有立柱/沉台区间，返回长度 ≥ min_len 的干净挡光止口区间。"""
    segs = [(x_lo, x_hi)]
    for c0, c1 in cutouts:
        nxt = []
        for a, b in segs:
            if c1 <= a or c0 >= b:
                nxt.append((a, b))
            else:
                if c0 > a:
                    nxt.append((a, c0))
                if c1 < b:
                    nxt.append((c1, b))
        segs = nxt
    return [(a, b) for a, b in segs if b - a >= min_len]


def _front_back_screw_pillars(body, front_screws, back_screws, x_max: float = W):
    """v5.3 一体整壳内嵌纯平盖板 M3 热熔螺母座：
    - 下排螺丝座直接坐于主体底板 (Z=3.0..sz+4.4)；
    - 上排螺丝座直接倒挂融接于一体整壳实心顶板 (前 Z=sz-4.4..78.5 / 后 Z=sz-4.4..89.5)！
    - 中段 (Z=15..64 前 / Z=15..77 后) 100% 彻底贯通敞开，让前左过线窗与后舱舵机整梁平推滑入零遮挡！
    """
    for is_front, sc_list in ((True, front_screws), (False, back_screws)):
        y0, y1 = (Y_FRONT_INNER, -16.0) if is_front else (97.5, Y_BACK_INNER)
        z_roof = (SLOT_TOP_Z - 3.0) if is_front else (BODY_TOP_Z - 3.0)
        for sx, sz in sc_list:
            x0_p = max(SIDE_W + SEAM_GAP, sx - 4.0)
            x1_p = min(x_max, sx + 4.0)
            if sz < 30.0:
                body += B(x0_p, x1_p, y0, y1, 3.0, sz + 4.4)
            else:
                body += B(x0_p, x1_p, y0, y1, sz - 4.4, z_roof)
            if is_front:
                body -= cyl_y(sx, Y_FRONT_INNER - 0.3, sz, M3_INSERT_R, 5.8)
                body -= cone_y(sx, Y_FRONT_INNER - 0.1, sz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)
            else:
                body -= cyl_y(sx, Y_BACK_INNER - 5.5, sz, M3_INSERT_R, 5.8)
                body -= cone_y(sx, Y_BACK_INNER - 0.4, sz, M3_INSERT_R, M3_INSERT_R + 0.5, 0.5)
    return body


def slots_body_v41():
    """v5.3 真正一体整壳 (Unibody) 6 槽主体 (顶面/侧面 100% 零拼缝 + 四边全包内嵌纯平盖板止口框 + 按钮/UKey 全固锁整壳！)：
    - 顶面从 Y=-26 (6×HL12C 按钮台) -> 6 槽 (Z=81.5, WiFi 外露 21.8mm) -> 阶梯高台 (Z=92.5, 6×全隐藏 UKey) 整块一体成型！
    - 前面与后面各开四边全包沉台检修窗 + 内圈止口，纯平 4mm 盖板齐平落入 6×M3×8 沉头锁紧，彻底零缝零透光！
    """
    x_left = SIDE_W + SEAM_GAP  # 46.2 mm

    # 1. 整块一体阶梯外壳毛坯 (前按钮台+6槽 Z=81.5mm，后 UKey 高台 Z=92.5mm，右侧与顶面全连续无任何拼缝!)
    body = B(x_left, W, Y_FRONT, Y_CAM_WALL, 0.0, SLOT_TOP_Z)
    body += B(x_left, W, Y_CAM_WALL - 2.9, Y_BACK, 0.0, BODY_TOP_Z)

    # 整机外露棱连续工业倒角 (右前/右后竖棱 C3.0、全周外顶棱 C1.5、高台前沿 C1.2、全周外底棱 C0.5!)
    outer_z = [
        e for e in body.edges().filter_by(Axis.Z)
        if e.center().X > W - 0.5 and (e.center().Y < Y_FRONT + 0.5 or e.center().Y > Y_BACK - 0.5)
    ]
    body = chamfer(outer_z, CHAMFER_CORNER)
    top_outer = [
        e for e in body.edges()
        if (abs(e.center().Z - SLOT_TOP_Z) < 0.01 and (e.center().Y < Y_FRONT_INNER - 0.1 or e.center().X > W - 0.1))
        or (
            abs(e.center().Z - BODY_TOP_Z) < 0.01
            and (
                e.center().Y > Y_BACK_INNER + 0.1
                or abs(e.center().Y - (Y_CAM_WALL - 2.9)) < 0.1
                or e.center().X > W - 0.1
            )
        )
    ]
    body = chamfer(top_outer, CHAMFER_TOP)
    bot_outer = [
        e for e in body.edges()
        if abs(e.center().Z) < 0.01 and (
            (e.center().Y < Y_FRONT_INNER - 0.1 and e.center().X > x_left + 0.1)
            or (e.center().Y > Y_BACK_INNER + 0.1 and e.center().X > x_left + 0.1)
            or e.center().X > W - 0.1
        )
    ]
    body = chamfer(bot_outer, CHAMFER_SEAM)

    # 2. 掏空前内腔 (Y=-22..-6.8) + 前面四边全包内嵌纯平盖板检修窗 (Y=-26..-22, X=49.4..248.4, Z=3.2..78.3)
    body -= B(x_left + 2.0, W - 3.2, Y_FRONT_INNER, Y_FRONT_WALL, 3.2, SLOT_TOP_Z - 3.2)
    body -= B(FRONT_WIN_X0, FRONT_WIN_X1, Y_FRONT - 1.0, Y_FRONT_INNER + 0.1, FRONT_WIN_Z0, FRONT_WIN_Z1)

    # 3. 掏空后内腔 (Y=64.74..104) + 后面四边全包内嵌纯平盖板检修窗 (Y=104..108, X=48.8..248.4, Z=3.2..89.3)
    body -= B(x_left + 2.0, W - 3.2, Y_CAM_WALL, Y_BACK_INNER, 3.2, BODY_TOP_Z - 3.2)
    body -= B(BACK_WIN_X0, BACK_WIN_X1, Y_BACK_INNER - 0.1, Y_BACK + 1.0, BACK_WIN_Z0, BACK_WIN_Z1)

    # 4. 前/后检修窗内圈隐形挡光止口 (背后托住纯平盖板上下边，彻底 0 透光!)
    body += B(x_left + 2.0, W - 3.2, Y_FRONT_INNER, Y_FRONT_INNER + 1.6, 3.0, 5.2)
    for xa, xb in _rabbet_segments(x_left + 2.0, W - 3.2, [(slot_cx(i) - 8.6, slot_cx(i) + 8.6) for i in range(N)], min_len=4.0):
        body += B(xa, xb, Y_FRONT_INNER, Y_FRONT_INNER + 1.6, SLOT_TOP_Z - 5.2, SLOT_TOP_Z - 3.0)
    body += B(x_left + 2.0, W - 3.2, Y_BACK_INNER - 1.6, Y_BACK_INNER, 3.0, 5.2)
    for xa, xb in _rabbet_segments(x_left + 2.0, W - 3.2, [(slot_cx(i) - 6.0, slot_cx(i) + 6.0) for i in range(N)], min_len=4.0):
        body += B(xa, xb, Y_BACK_INNER - 1.6, Y_BACK_INNER, BODY_TOP_Z - 5.2, BODY_TOP_Z - 3.0)

    # 5. 左端壁 2 处贯通过线窗 (与侧电控仓精准对齐，彻底不穿出前/后外边框!) + 2 处侧仓隐藏连接 M3 螺母盲孔
    body -= rbox_x(x_left - 1.0, x_left + 2.5, -21.8, -16.2, 8.0, 60.0, 1.5)
    body -= rbox_x(x_left - 1.0, x_left + 2.5, 66.0, 94.0, 71.5, 81.5, 1.5)
    for jy, jz in seam_join_screws():
        body -= cyl_x(x_left - 0.5, jy, jz, M3_INSERT_R, 7.0)
        body -= cone_x(x_left - 0.2, jy, jz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)

    # 6. 逐槽加工：设备槽 + 左侧双弹簧滑块腔 + 右偏磁吸窗 + 右偏钥匙孔导套 + 一体顶面 HL12C 孔 + 一体顶面全隐藏 USB-A 藏耳槽!
    z_ear_top = BODY_TOP_Z - USBA_SKIN_T
    for i in range(N):
        c = slot_cx(i)
        px = plug_x(i)
        bx = btn_x(i)
        sx = sw_x(i)

        # 6a) 非对称收紧垂直设备槽 + 顶口四边 45° 放样导入喇叭口 (全部一体在整壳上!)
        slot_prof = _asym_slot_profile(
            c, Y_SLOT_FRONT, Y_SLOT_BACK,
            SLOT_HALF_POS_MID, SLOT_HALF_POS_END,
            SLOT_HALF_NEG_MID, SLOT_HALF_NEG_END,
            corner_r=3.0,
        )
        body -= Pos(0, 0, SLOT_FLOOR_Z) * extrude(slot_prof, amount=SLOT_TOP_Z + 2.0 - SLOT_FLOOR_Z, dir=(0, 0, 1))
        flare_bot = Pos(0, 0, SLOT_TOP_Z - 1.4) * slot_prof
        flare_top = Pos(0, 0, SLOT_TOP_Z + 0.2) * _asym_slot_profile(
            c, Y_SLOT_FRONT - 1.6, Y_SLOT_BACK + 1.6,
            SLOT_HALF_POS_MID + 1.6, SLOT_HALF_POS_END + 1.6,
            SLOT_HALF_NEG_MID + 1.6, SLOT_HALF_NEG_END + 1.6,
            corner_r=4.6,
        )
        body -= loft([flare_bot, flare_top], ruled=True)

        # 6b) 主动散热吹风槽
        for sgn in (-1, 1):
            x0_v = c + (5.8 if sgn > 0 else -9.4)
            x1_v = c + (9.2 if sgn > 0 else -6.0)
            body -= rbox_z(x0_v, x1_v, 4.5, 35.0, -1.0, SLOT_FLOOR_Z + 0.5, 1.4)
        for vy in (13.0, 26.5):
            body -= rbox_z(c - 3.6, c + 3.6, vy - 2.3, vy + 2.3, -1.0, SLOT_FLOOR_Z + 0.5, 1.2)

        # 6c) 物理防呆右偏 (+3.32mm) 一体磁吸滑槽 + 240W 竖弯转接头窗 + 压扣双 M2 孔!
        mag_groove = B(px - 4.1, px + 4.1, -MAG_GROOVE_D, 1.0, PLUG_Z - 7.5, SLOT_TOP_Z + 2.0)
        mag_groove = fillet(mag_groove.edges().filter_by(Axis.Z), 1.2)
        body -= mag_groove
        body -= Pos(px, -MAG_GROOVE_D, SLOT_TOP_Z) * Rot(45, 0, 0) * Box(8.0, 2.2, 2.2)
        adp_z1 = PLUG_Z + MAG_ADAPTER_TOP_OFF
        adp_z0 = adp_z1 - MAG_HEAD_W
        adp_y_back = -(MAG_TIP_OUT - MAG_NEST_DEPTH)
        body -= B(
            px - MAG_HEAD_T / 2 - 0.30, px + MAG_HEAD_T / 2 + 0.30,
            Y_FRONT_WALL - 0.5, adp_y_back + 0.1,
            adp_z0 - 0.4, adp_z1 + 0.4,
        )
        body -= B(px - MAG_HEAD_T / 2 - 0.30, px + MAG_HEAD_T / 2 + 0.30, Y_FRONT_WALL - 0.5, -2.9, 5.0, adp_z0 + 0.4)
        for dx in (-MAG_CLIP_SCREW_DX, MAG_CLIP_SCREW_DX):
            body -= cyl_y(px + dx, Y_FRONT_WALL - 0.2, MAG_CLIP_SCREW_Z, M2_TAP_R, 5.0)

        # 6d) 槽底后段右偏 (+1.50mm) KW11-3Z-2 微动穿透窗
        body -= rbox_z(sx - 3.5, sx + 3.5, SW_Y - 10.5, SW_Y + 10.5, -1.0, SLOT_FLOOR_Z + 0.5, 1.2)

        # 6e) 槽左侧 (-X 背面侧) 45° 燕尾双弹簧防脱滑块腔!
        body -= _slot_clamp_pocket(c)

        # 6f) 后壁右偏 (+3.00mm) 防旋转钥匙孔导向套筒
        key_r = PAD_CAP_W / 2.0 + 0.35
        key_top_zc = BTN_Z + PAD_CAP_Z_TOP - PAD_CAP_W / 2.0 + 0.30
        boss_r = key_r + 2.35
        body += cyl_y(bx, Y_CAM_WALL - 0.5, BTN_Z, 5.6, 5.5)
        body += B(bx - 3.5, bx + 3.5, Y_CAM_WALL - 0.2, Y_CAM_WALL + 5.0, 3.0, BTN_Z)
        body += extrude_y(Y_CAM_WALL - 0.2, Y_CAM_WALL + 5.0, [
            (bx - 5.6, BTN_Z), (bx + 5.6, BTN_Z),
            (bx + 3.5, BTN_Z - 2.1), (bx - 3.5, BTN_Z - 2.1),
        ])
        body += Pos(bx, 0, 0) * _stadium_xz(2 * boss_r, BTN_Z - boss_r, key_top_zc + boss_r, Y_CAM_WALL - 0.5, Y_CAM_WALL + 5.0)
        bore_r = PLUNGER_R + PRINT_TOL
        body -= cyl_y(bx, Y_SLOT_BACK - 1.0, BTN_Z, bore_r, 12.6)
        body -= cone_y(bx, Y_SLOT_BACK - 0.2, BTN_Z, bore_r + 0.7, bore_r, 0.7)
        body -= B(bx - key_r, bx + key_r, Y_SLOT_BACK - 1.0, Y_CAM_WALL + 5.6, BTN_Z, key_top_zc)
        body -= cyl_y(bx, Y_SLOT_BACK - 1.0, key_top_zc, key_r, 12.6)
        body -= cone_y(bx, Y_SLOT_BACK - 0.2, key_top_zc, key_r + 0.6, key_r, 0.6)
        body -= cyl_y(bx, Y_CAM_WALL + 3.8, BTN_Z, 4.5, 1.6)
        body -= cone_y(bx, Y_CAM_WALL + 3.8, BTN_Z, 4.5, 5.3, 1.4)

        # 6g) 一体整壳前顶面 HL12C Ø12.3mm 按钮直装孔 (固锁于实心整壳，拆前板不扯按钮线!)
        body -= cyl_z(c, HL12C_TOP_Y, SLOT_TOP_Z - 4.0, HL12C_HOLE_R, 5.2)
        body -= cone_z(c, HL12C_TOP_Y, SLOT_TOP_Z - 0.5, HL12C_HOLE_R, HL12C_HOLE_R + 0.5, 0.6)

        # 6h) 一体整壳后高台顶面 6× 全隐藏嵌入式域能 USB-A 槽口 + 内侧 1.6mm 藏耳沉槽 (拔插 UKey 纹丝不动!)
        body -= B(c - USBA_POCKET_X / 2, c + USBA_POCKET_X / 2, USBA_POCKET_Y0 - 0.2, USBA_POCKET_Y1, BODY_TOP_Z - 3.4, z_ear_top)
        body -= rbox_z(c - USBA_SLOT_X / 2, c + USBA_SLOT_X / 2, UKEY_Y - USBA_SLOT_Y / 2, UKEY_Y + USBA_SLOT_Y / 2, z_ear_top - 0.5, BODY_TOP_Z + 0.5, 0.5)
        body -= extrude(Pos(c, UKEY_Y, BODY_TOP_Z - 0.45) * RectangleRounded(USBA_SLOT_X, USBA_SLOT_Y, 0.5), amount=0.65, taper=-45)
        for sgn in (-1, 1):
            sy0 = UKEY_Y + sgn * USBA_EAR_CY - USBA_EAR_ADJ
            sy1 = UKEY_Y + sgn * USBA_EAR_CY + USBA_EAR_ADJ
            body -= B(c - USBA_EAR_R, c + USBA_EAR_R, sy0, sy1, z_ear_top - 0.5, BODY_TOP_Z + 0.5)
            body -= cyl_z(c, sy0, z_ear_top - 0.5, USBA_EAR_R, USBA_SKIN_T + 1.0)
            body -= cyl_z(c, sy1, z_ear_top - 0.5, USBA_EAR_R, USBA_SKIN_T + 1.0)
            body -= cone_z(c, UKEY_Y + sgn * USBA_EAR_CY, BODY_TOP_Z - 1.35, USBA_EAR_R, 3.05, 1.40)

    # 7. 独立舵机梁落地支撑墩 (X=54.0, 153.5, 219.5，全部避开 6 个凸轮，整梁预装舵机+凸轮可直接从后窗平推滑入!)
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T
    for rx in servo_rail_screw_xs():
        pier = B(rx - 5.0, rx + 5.0, 95.8, Y_BACK_INNER, 3.0, rail_z0)
        pier = chamfer([e for e in pier.edges().filter_by(Axis.X) if e.center().Y < 96.0 and e.center().Z > rail_z0 - 0.1], 0.8)
        pier -= cyl_z(rx, 99.6, rail_z0 - 6.5, M3_INSERT_R, 7.0)
        pier -= cone_z(rx, 99.6, rail_z0 - 0.5, M3_INSERT_R, M3_INSERT_R + 0.6, 0.6)
        body += pier
    for (px0, px1, py0, py1) in (
        (x_left + 1.8, x_left + 5.5, 74.0, 82.0),
        (149.5, 157.5, 72.0, 79.0),
        (W - 6.2, W - 3.0, 74.0, 82.0),
    ):
        fp = B(px0, px1, py0, py1, 3.0, rail_z0)
        fp = chamfer([e for e in fp.edges().filter_by(Axis.X) if e.center().Z > rail_z0 - 0.1], 0.6)
        body += fp

    # 8. 前/后内嵌纯平盖板 6+6 颗 M3 热熔螺母座 (上下固连整壳，中段完全敞开!) + 顶内壁 M12 螺母 360° 旋紧避让窝
    body = _front_back_screw_pillars(body, FRONT_COVER_SCREWS, BACK_COVER_SCREWS)
    for i in range(N):
        body -= cyl_z(slot_cx(i), HL12C_TOP_Y, SLOT_TOP_Z - 7.0, 8.4, 3.80)

    # 9. 右侧外立面 3 条 45° V 槽装饰线 (贯穿一整块无缝侧壁!)
    for zc in (21.0, 41.0, 61.0):
        body -= extrude_y(Y_SLOT_FRONT + 4.0, Y_SLOT_BACK - 4.0, [
            (W + 0.4, zc - 1.7), (W - 0.8, zc - 0.5),
            (W - 0.8, zc + 0.5), (W + 0.4, zc + 1.7),
        ])

    # 10. 底部 M3 热熔螺母加强凸台 (右侧 4 颗)
    for sx, sy in bottom_screws():
        if sx >= SIDE_W:
            body += cyl_z(sx, sy, 0.0, 3.9, 7.2)
            body -= cyl_z(sx, sy, -0.5, M3_INSERT_R, 7.0)
            body -= cone_z(sx, sy, -0.2, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)

    return body


# ======================== 3. v5.2 翻转 MG90S 方向后的舵机梁 & 舵机模型 ========================
def servo_rail():
    """v5.3 独立可拆刀片式舵机安装横梁 (X=49.0..248.0，预装 6×MG90S+凸轮后直接从后窗平推滑入一体整壳！)。"""
    sv_z_top = SERVO_RAIL_TOP_Z
    z0 = sv_z_top - RAIL_T
    x0 = BACK_WIN_X0 + 0.20   # 49.0 mm (比后窗 48.8 留 0.2mm 滑入余量!)
    x1 = BACK_WIN_X1 - 0.40   # 248.0 mm

    rail = B(x0, x1, 75.5, 95.5, z0, sv_z_top)
    for rx in servo_rail_screw_xs():
        rail += B(rx - 5.0, rx + 5.0, 95.0, Y_BACK_INNER - 0.6, z0, sv_z_top)
    rail = fillet(rail.edges().filter_by(Axis.Z), 0.9)
    rail = chamfer([e for e in rail.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BED)

    for rx in servo_rail_screw_xs():
        rail -= B(rx - M3_CLEAR_R, rx + M3_CLEAR_R, 99.6 - RAIL_ADJ_HALF, 99.6 + RAIL_ADJ_HALF, z0 - 0.5, sv_z_top + 0.5)
        rail -= cyl_z(rx, 99.6 - RAIL_ADJ_HALF, z0 - 0.5, M3_CLEAR_R, RAIL_T + 1.0)
        rail -= cyl_z(rx, 99.6 + RAIL_ADJ_HALF, z0 - 0.5, M3_CLEAR_R, RAIL_T + 1.0)

    cut_hx = SV_L / 2 + 0.25
    cut_hy = SV_W / 2 + 0.30
    m2_slot_r = 1.10
    for i in range(N):
        bx = btn_x(i)
        # 翻转 180°：机身中心位于花键轴 bx 左侧 -5.40mm，完美居中于槽内！
        x_c = bx - (SV_L / 2 - SV_SHAFT_OFF)
        rail -= rbox_z(x_c - cut_hx, x_c + cut_hx, CAM_SHAFT_Y - cut_hy, CAM_SHAFT_Y + cut_hy, z0 - 0.5, sv_z_top + 0.5, 0.5)
        rail -= extrude(Pos(x_c, CAM_SHAFT_Y, sv_z_top - 0.4) * RectangleRounded(2 * cut_hx, 2 * cut_hy, 0.5), amount=0.6, taper=-45)
        for sgn in (-1, 1):
            ear_x = x_c + sgn * (SV_HOLE_SPAN / 2)
            rail -= B(ear_x - SV_HOLE_ADJ, ear_x + SV_HOLE_ADJ, CAM_SHAFT_Y - m2_slot_r, CAM_SHAFT_Y + m2_slot_r, z0 - 0.5, sv_z_top + 0.5)
            rail -= cyl_z(ear_x - SV_HOLE_ADJ, CAM_SHAFT_Y, z0 - 0.5, m2_slot_r, RAIL_T + 1.0)
            rail -= cyl_z(ear_x + SV_HOLE_ADJ, CAM_SHAFT_Y, z0 - 0.5, m2_slot_r, RAIL_T + 1.0)
    return rail


def rear_servo(bx: float = 0.0):
    """v5.2 翻转 180° 倒装 MG90S 实尺寸模型 (花键轴靠 +X 右侧对齐 btn_x，机身向 -X 左侧伸展)。"""
    z_rail_top = SERVO_RAIL_TOP_Z
    z_boss_bot = z_rail_top - SV_BOSS_BELOW_EAR
    z_shaft_tip = z_boss_bot - SV_SHAFT_LEN
    x_c = bx - (SV_L / 2 - SV_SHAFT_OFF)
    s = B(x_c - SV_L / 2, x_c + SV_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_rail_top - 1.3, z_rail_top + SV_H_ABOVE_EAR)
    s += B(x_c - SV_EAR_L / 2, x_c + SV_EAR_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_rail_top, z_rail_top + SV_EAR_T)
    s += cyl_z(bx, CAM_SHAFT_Y, z_boss_bot, SV_W / 2.0, SV_BOSS_BELOW_EAR)
    s += cyl_z(bx - 5.5, CAM_SHAFT_Y, z_boss_bot, 2.9, SV_BOSS_BELOW_EAR)
    s += cyl_z(bx, CAM_SHAFT_Y, z_shaft_tip, SV_SHAFT_DIA / 2.0, SV_SHAFT_LEN)
    return s


def rear_servo_screws(bx: float = 0.0):
    sv_ear_top = SERVO_RAIL_TOP_Z + SV_EAR_T
    rail_bot = SERVO_RAIL_TOP_Z - RAIL_T
    x_c = bx - (SV_L / 2 - SV_SHAFT_OFF)
    items = []
    for sgn in (-1, 1):
        ex = x_c + sgn * (SV_HOLE_SPAN / 2)
        screw = cyl_z(ex, CAM_SHAFT_Y, sv_ear_top, 1.8, 1.5) + cyl_z(ex, CAM_SHAFT_Y, sv_ear_top - 10.0, 0.98, 10.0)
        nut = cyl_z(ex, CAM_SHAFT_Y, rail_bot - 1.6, 2.1, 1.6)
        items.append(screw + nut)
    return _union_all(items)


def servo_rail_screws():
    sv_z_top = SERVO_RAIL_TOP_Z
    return _union_all([
        cyl_z(rx, 99.6, sv_z_top, 2.7, 2.5) + cyl_z(rx, 99.6, sv_z_top - 10.0, 1.48, 10.0)
        for rx in servo_rail_screw_xs()
    ])


# ======================== 4. v5.3 四边全包内嵌纯平前盖板 & 后盖板 (100% 平板零支撑，齐平落入整壳边框!) ========================
def front_panel_v41(win_x1: float = FRONT_WIN_X1, screws=FRONT_COVER_SCREWS, n_slots: int = N, with_mcp: bool = True):
    """v5.3 纯平内嵌式前检修盖板 (厚 4.0mm 平板，前表面 Y=-26 贴 PEI 热床 100% 零支撑！)：
    - 齐平嵌进一体整壳前边框 (四周留 0.25mm 精准装配隙 + 内圈止口挡光)，6×(单槽 4×) 齐平沉头 M3×8 螺丝直锁；
    - 顶面 6×HL12C 按钮已移入一体整壳，内壁仅保留 M12 螺母浅避让窝与正中 MCP23017 托台，拆盖极清爽！
    """
    x0 = FRONT_WIN_X0 + PLATE_CLR
    x1 = win_x1 - PLATE_CLR
    z0 = FRONT_WIN_Z0 + PLATE_CLR
    z1 = FRONT_WIN_Z1 - PLATE_CLR
    p = B(x0, x1, Y_FRONT, Y_FRONT_INNER, z0, z1)
    # 贴床外周边极微 C0.4 防象脚倒角，落入边框严丝合缝！
    p = chamfer([e for e in p.edges() if abs(e.center().Y - Y_FRONT) < 0.01], CHAMFER_BED)

    # 顶内沿 1.4mm HL12C M12 螺母浅避让窝 (确保 M12 六角螺母任意角度旋转均 0 干涉!)
    for i in range(n_slots):
        c = slot_cx(i)
        p -= cyl_z(c, HL12C_TOP_Y, SLOT_TOP_Z - 11.0, 8.4, 8.5)

    # 内壁正中 MCP23017 (26×21mm) 定位托台 + 扎带桥 (仅正式 6 槽前板)
    if with_mcp:
        shelf_z0 = MCP_CZ - MCP_H / 2 - 1.5
        shelf_z1 = MCP_CZ - MCP_H / 2
        p += B(MCP_CX - MCP_W / 2 - 0.5, MCP_CX + MCP_W / 2 + 0.5, Y_FRONT_INNER - 0.2, Y_FRONT_INNER + 3.6, shelf_z0, shelf_z1)
        for tz in (shelf_z0 - 2.0, MCP_CZ + MCP_H / 2 + 1.8):
            br = B(MCP_CX - 4.5, MCP_CX + 4.5, Y_FRONT_INNER - 0.2, Y_FRONT_INNER + 3.6, tz - 1.1, tz + 1.1)
            br -= B(MCP_CX - 2.2, MCP_CX + 2.2, Y_FRONT_INNER - 0.1, Y_FRONT_INNER + 2.1, tz - 1.5, tz + 1.5)
            p += br

    # 齐平沉头 M3×8 螺丝过孔 + 90° 沉头窝 (头齐平前表面 Y=-26.0，拧紧自动定心!)
    for sx, sz in screws:
        p -= cyl_y(sx, Y_FRONT - 0.5, sz, M3_CLEAR_R, 5.5)
        p -= cone_y(sx, Y_FRONT - 0.05, sz, 3.20, M3_CLEAR_R, 1.55)
    return p


def front_cover_screw_models(screws=FRONT_COVER_SCREWS):
    items = []
    for sx, sz in screws:
        head = cone_y(sx, Y_FRONT, sz, 3.00, 1.50, 1.50)
        shaft = cyl_y(sx, Y_FRONT + 1.4, sz, 1.48, 6.6)
        items.append(head + shaft)
    return _union_all(items)


def back_cover_screw_models(screws=BACK_COVER_SCREWS):
    items = []
    for sx, sz in screws:
        head = cone_y(sx, Y_BACK - 1.50, sz, 1.50, 3.00, 1.50)
        shaft = cyl_y(sx, Y_BACK - 8.0, sz, 1.48, 6.6)
        items.append(head + shaft)
    return _union_all(items)


def hl12c_slot_buttons(n_slots: int = N):
    """6 颗实拍 1:1 HL12C Ø12mm 短款球面自复式 3V 绿灯 Wi-Fi 实体开关 (装于 Z=81.5mm 下沉前盖顶沿!)。"""
    metals, caps, nuts = [], [], []
    z_top = SLOT_TOP_Z
    for i in range(n_slots):
        c = slot_cx(i)
        bezel = cyl_z(c, HL12C_TOP_Y, z_top + 0.02, HL12C_BEZEL_R, HL12C_BEZEL_H)
        bezel = V40.chamfer([e for e in bezel.edges() if abs(e.center().Z - (z_top + HL12C_BEZEL_H + 0.02)) < 0.05], 0.9)
        thread = cyl_z(c, HL12C_TOP_Y, z_top - HL12C_THREAD_L, HL12C_THREAD_R, HL12C_THREAD_L)
        pins = _union_all([
            B(c + dx - 1.4, c + dx + 1.4, HL12C_TOP_Y + dy - 0.25, HL12C_TOP_Y + dy + 0.25, z_top - HL12C_THREAD_L - HL12C_PIN_L, z_top - HL12C_THREAD_L + 0.2)
            for dx, dy in ((-2.4, -2.2), (2.4, -2.2), (-2.4, 2.2), (2.4, 2.2))
        ])
        metals.append(bezel + thread + pins)

        cap = cyl_z(c, HL12C_TOP_Y, z_top + HL12C_BEZEL_H - 0.4, HL12C_CAP_R, 1.5)
        cap += cone_z(c, HL12C_TOP_Y, z_top + HL12C_BEZEL_H + 1.1, HL12C_CAP_R, HL12C_CAP_R - 1.8, HL12C_DOME_H - 1.1)
        caps.append(cap)

        nut_r = HL12C_NUT_AF / math.sqrt(3.0)
        nut = Pos(c, HL12C_TOP_Y, z_top - 3.2 - HL12C_NUT_T - 0.05) * extrude(
            RegularPolygon(nut_r, 6), amount=HL12C_NUT_T
        )
        nut -= cyl_z(c, HL12C_TOP_Y, z_top - 6.5, HL12C_THREAD_R + 0.05, 4.0)
        nuts.append(nut)

    return _union_all(metals), _union_all(caps), _union_all(nuts)


def mcp23017_front_board():
    y0 = Y_FRONT_INNER + MCP_TAPE_T
    y1 = y0 + MCP_T
    pcb = B(MCP_CX - MCP_W / 2, MCP_CX + MCP_W / 2, y0, y1, MCP_CZ - MCP_H / 2, MCP_CZ + MCP_H / 2)
    ic = B(MCP_CX - 5.2, MCP_CX + 5.2, y1, y1 + 1.5, MCP_CZ - 3.6, MCP_CZ + 3.6)
    tape = B(MCP_CX - 10.0, MCP_CX + 10.0, Y_FRONT_INNER + 0.05, y0, MCP_CZ - 8.0, MCP_CZ + 8.0)
    return pcb, ic, tape


def back_cover_v41(win_x1: float = BACK_WIN_X1, screws=BACK_COVER_SCREWS, n_slots: int = N, full_internals: bool = True):
    """v5.3 纯平内嵌式后检修盖板 (厚 4.0mm 平板，背表面 Y=108 贴 PEI 热床 100% 零支撑！)：
    - 顶面 6×UKey 母座已全部固锁进一体整壳高台，拆后盖检修甚至无需拔出顶面 UKey！
    - 齐平嵌进一体整壳后边框 (四周 0.25mm 间隙 + 内止口)，集成纯 2×欣薇 Hub、左中段绿联 AX900 与背板 Type-C！
    """
    x0 = BACK_WIN_X0 + PLATE_CLR
    x1 = win_x1 - PLATE_CLR
    z0 = BACK_WIN_Z0 + PLATE_CLR
    z1 = BACK_WIN_Z1 - PLATE_CLR
    p = B(x0, x1, Y_BACK_INNER, Y_BACK, z0, z1)
    p = chamfer([e for e in p.edges() if abs(e.center().Y - Y_BACK) < 0.01], CHAMFER_BED)

    if full_internals:
        # 1. 纯 2 块欣薇 1 拖 4 Hub (A/B) 安装区 (X=130..222, Z=41.5..76.5)
        p += B(HUB_BAY_X0, HUB_BAY_X1, Y_BACK_INNER - 4.0, Y_BACK_INNER + 0.2, HUB_BAY_Z0 - 1.7, HUB_BAY_Z0)
        for tx in (136.5, 200.0):
            for tz in (37.9, 74.5):
                bridge = B(tx - 4.5, tx + 4.5, Y_BACK_INNER - 4.0, Y_BACK_INNER + 0.2, tz - 1.1, tz + 1.1)
                bridge -= B(tx - 2.2, tx + 2.2, Y_BACK_INNER - 2.4, Y_BACK_INNER + 0.1, tz - 1.5, tz + 1.5)
                p += bridge

        # 2. 左中段全隐藏「绿联 AX900 (CM762) 迷你无线网卡内置仓」(X=72.7..97.3, Z=41.8..83.5，直连 Hub A 口 1!)
        nic_x0 = NIC_CX - NIC_BAY_W / 2
        nic_x1 = NIC_CX + NIC_BAY_W / 2
        p -= B(nic_x0, nic_x1, Y_BACK_INNER - 0.3, Y_BACK_INNER + NIC_POCKET_D, NIC_Z0, NIC_Z1)
        for wx0, wx1 in ((nic_x0 - NIC_WALL_T, nic_x0), (nic_x1, nic_x1 + NIC_WALL_T)):
            rail_w = B(wx0, wx1, Y_BACK_INNER - NIC_GUIDE_D, Y_BACK_INNER + 0.2, NIC_Z0, NIC_Z1 - 1.5)
            for tz in (49.0, 68.0):
                rail_w -= B(wx0 - 0.3, wx1 + 0.3, Y_BACK_INNER - 3.2, Y_BACK_INNER - 0.8, tz - 2.0, tz + 2.0)
            p += rail_w
        p += B(nic_x0 - NIC_WALL_T, NIC_CX - NIC_WIRE_NOTCH_W / 2, Y_BACK_INNER - NIC_GUIDE_D, Y_BACK_INNER + 0.2, NIC_Z0 - 1.5, NIC_Z0)
        p += B(NIC_CX + NIC_WIRE_NOTCH_W / 2, nic_x1 + NIC_WALL_T, Y_BACK_INNER - NIC_GUIDE_D, Y_BACK_INNER + 0.2, NIC_Z0 - 1.5, NIC_Z0)

        # 3. 背板全隐藏嵌入式 Type-C 上行口 (X=116.0, Z=72.0)
        y_ear_face = Y_BACK - UPLINK_SKIN_T
        p -= rbox_y(
            UPLINK_X - UPLINK_POCKET_W / 2, UPLINK_X + UPLINK_POCKET_W / 2,
            Y_BACK_INNER - 0.3, y_ear_face,
            UPLINK_Z - UPLINK_POCKET_H / 2, UPLINK_Z + UPLINK_POCKET_H / 2, 4.8,
        )
        p -= rbox_y(
            UPLINK_X - UPLINK_SLOT_W / 2, UPLINK_X + UPLINK_SLOT_W / 2,
            y_ear_face - 0.5, Y_BACK + 0.5,
            UPLINK_Z - UPLINK_SLOT_H / 2, UPLINK_Z + UPLINK_SLOT_H / 2, 1.8,
        )
        p -= extrude(
            Plane.XZ.offset(-Y_BACK + 0.4) * Pos(UPLINK_X, UPLINK_Z) * RectangleRounded(UPLINK_SLOT_W, UPLINK_SLOT_H, 1.8),
            amount=0.6, dir=(0, 1, 0), taper=-45,
        )
        for sgn in (-1, 1):
            sx = UPLINK_X + sgn * UPLINK_EAR_CX
            p -= cyl_y(sx, y_ear_face - 0.5, UPLINK_Z, UPLINK_EAR_R, UPLINK_SKIN_T + 1.0)
            p -= cone_y(sx, Y_BACK - 1.10, UPLINK_Z, UPLINK_EAR_R, 2.25, 1.15)

    # 4. 齐平沉头 M3×8 螺丝过孔 + 90° 沉头窝 (头齐平背表面 Y=108.0!)
    for sx, sz in screws:
        p -= cyl_y(sx, Y_BACK_INNER - 0.5, sz, M3_CLEAR_R, 5.5)
        p -= cone_y(sx, Y_BACK - 1.50, sz, M3_CLEAR_R, 3.20, 1.55)
    return p


# ======================== 5. v5.2 底部风扇底座 + 右偏微动 + 左侧滑块防脱立柱 ========================
def bottom_fan_plate_v5():
    z0, z1 = -PLENUM_H, 0.0
    z_floor = z0 + BOT_FLOOR_T
    p = B(0.0, W, Y_FRONT, Y_BACK, z0, z1)
    p = chamfer(p.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BOT)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - z1) < 0.01], CHAMFER_SEAM)
    p -= rbox_z(3.2, W - 3.2, Y_FRONT + 3.2, Y_BACK - 3.2, z_floor, z1 + 1.0, 2.0)

    for fx in FAN_XS:
        p -= cyl_z(fx, FAN_Y_CENTER, z0 - 1.0, 18.5, BOT_FLOOR_T + 2.0)
        p -= cone_z(fx, FAN_Y_CENTER, z0 - 0.1, 19.4, 18.5, 0.9)
        p -= cone_z(fx, FAN_Y_CENTER, z_floor - 0.8, 18.5, 19.4, 0.9)
        p += B(fx - 19.2, fx + 19.2, FAN_Y_CENTER - 1.0, FAN_Y_CENTER + 1.0, z0, z0 + 2.2)
        p += B(fx - 1.0, fx + 1.0, FAN_Y_CENTER - 19.2, FAN_Y_CENTER + 19.2, z0, z0 + 2.2)
        for dx in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
            for dy in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
                p -= cyl_z(fx + dx, FAN_Y_CENTER + dy, z0 - 1.0, M3_CLEAR_R, BOT_FLOOR_T + 2.0)
                p -= cyl_z(fx + dx, FAN_Y_CENTER + dy, z0 - 0.5, M3_HEAD_R, 3.5)
                p -= cone_z(fx + dx, FAN_Y_CENTER + dy, z0 - 0.1, M3_HEAD_R + 0.5, M3_HEAD_R, 0.5)

    sw_x_sz, sw_y_sz, sw_z_sz = SW_BODY
    sw_z_bot = SW_Z_TOP - sw_z_sz
    sw_hole_z = sw_z_bot + SW_HOLE_Z_FROM_BOT
    for i in range(N):
        c = sw_x(i)
        for sgn in (-1, 1):
            ex0 = c + (sw_x_sz / 2 + 0.15 if sgn > 0 else -(sw_x_sz / 2 + 0.15 + 1.6))
            ear = B(ex0, ex0 + 1.6, SW_Y - sw_y_sz / 2 - 0.6, SW_Y + sw_y_sz / 2 + 0.6, z_floor - 0.2, -0.3)
            inner_x = ex0 if sgn > 0 else ex0 + 1.6
            ear_top_in = [e for e in ear.edges().filter_by(Axis.Y) if abs(e.center().X - inner_x) < 0.05 and e.center().Z > -0.4]
            ear = chamfer(ear_top_in, 0.5)
            for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
                ear -= cyl_x(ex0 - 0.5, SW_Y + dy, sw_hole_z, M2_CLEAR_R, 2.6)
            p += ear
        p += B(c - 4.95, c + 4.95, SW_Y - sw_y_sz / 2 - 0.6, SW_Y - sw_y_sz / 2 + 1.0, z_floor - 0.2, sw_z_bot)
        p += B(c - 4.95, c + 4.95, SW_Y + sw_y_sz / 2 - 1.0, SW_Y + sw_y_sz / 2 + 0.6, z_floor - 0.2, sw_z_bot)
        # v5.2 左侧 (-X) 双弹簧滑块底托防脱立柱 (位于 4010 风扇 Y≤34 后方!)
        scx = slot_cx(i)
        p += B(scx - CLAMP_PKT_X1 + 0.6, scx - CLAMP_DT_X0 - 0.4, CLAMP_STOP_POST_Y0, CLAMP_STOP_POST_Y1, z_floor - 0.2, -0.15)

    for sx, sy in bottom_screws():
        p += cyl_z(sx, sy, z_floor - 0.2, 4.4, PLENUM_H - BOT_FLOOR_T + 0.2)
        p -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, PLENUM_H + 2.0)
        p -= cyl_z(sx, sy, z0 - 0.5, M3_HEAD_R, PLENUM_H - 6.5 + 0.5)
        p -= cone_z(sx, sy, z0 - 0.1, M3_HEAD_R + 0.5, M3_HEAD_R, 0.5)

    for fx, fy in feet_xy():
        p -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.3)
        p -= cone_z(fx, fy, z0 - 0.1, 6.6, 6.2, 0.4)
    return p


# ======================== 6. v5.3 单槽一体整壳试打验证套件 (顶面 0 拼缝 + 纯平四边内嵌前后板 + 大弧度滑块!) ========================
def single_slot_body_v5_test():
    """v5.3 单槽一体整壳主体 (X=46.2..88.5mm，顶面 0 拼缝直接集成 HL12C 孔与全隐藏 USB-A，前后各开四边全包内嵌纯平板检修窗!)。"""
    x0, x1 = SIDE_W + SEAM_GAP, TEST_1SLOT_X1
    cut_box = B(x0 - 1.0, x1, Y_FRONT - 2.0, Y_BACK + 2.0, -PLENUM_H - 2.0, BODY_TOP_Z + 2.0)
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T
    t_body = (slots_body_v41() & cut_box)
    # 填实右壁 (抹平切到的槽 2 左侧滑块腔残留!) + 补封右端外边框 (X=85.3..88.5) + 右端舵机梁托台 (X=82.0..86.0, 避开槽 1 凸轮 80.4!)
    t_body += B(80.0, x1, Y_SLOT_FRONT, Y_CAM_WALL, 0.0, SLOT_TOP_Z)
    t_body += B(TEST_1SLOT_WIN_X1, x1, Y_FRONT, Y_CAM_WALL, 0.0, SLOT_TOP_Z)
    t_body += B(TEST_1SLOT_WIN_X1, x1, Y_CAM_WALL - 2.9, Y_BACK, 0.0, BODY_TOP_Z)
    t_body += B(82.0, x1, 74.5, 96.5, 3.0, rail_z0)
    # 右端前后内嵌平板 M3 螺丝座 (X=80.7，与左侧 X=54.0 组成单槽四角对称内嵌锁紧!)
    t_body = _front_back_screw_pillars(
        t_body,
        ((80.7, 10.5), (80.7, 68.5)),
        ((80.7, 10.5), (80.7, 82.0)),
        x_max=TEST_1SLOT_X1,
    )
    return t_body


def single_slot_base_v5_test():
    x0, x1 = SIDE_W + SEAM_GAP, TEST_1SLOT_X1
    z0, z1 = -PLENUM_H, 0.0
    z_floor = z0 + BOT_FLOOR_T
    t_bot = B(x0, x1, Y_FRONT, Y_BACK, z0, z1)
    t_bot = chamfer([e for e in t_bot.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BOT)
    t_bot = chamfer([e for e in t_bot.edges() if abs(e.center().Z - z1) < 0.01], CHAMFER_SEAM)
    t_bot -= rbox_z(x0 + 2.6, x1 - 2.6, Y_FRONT + 3.2, Y_BACK - 3.2, z_floor, z1 + 1.0, 1.5)

    sw_x_sz, sw_y_sz, sw_z_sz = SW_BODY
    sw_z_bot = SW_Z_TOP - sw_z_sz
    sw_hole_z = sw_z_bot + SW_HOLE_Z_FROM_BOT
    c0 = sw_x(0)
    for sgn in (-1, 1):
        ex0 = c0 + (sw_x_sz / 2 + 0.15 if sgn > 0 else -(sw_x_sz / 2 + 0.15 + 1.6))
        ear = B(ex0, ex0 + 1.6, SW_Y - sw_y_sz / 2 - 0.6, SW_Y + sw_y_sz / 2 + 0.6, z_floor - 0.2, -0.3)
        inner_x = ex0 if sgn > 0 else ex0 + 1.6
        ear_top_in = [e for e in ear.edges().filter_by(Axis.Y) if abs(e.center().X - inner_x) < 0.05 and e.center().Z > -0.4]
        ear = chamfer(ear_top_in, 0.5)
        for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
            ear -= cyl_x(ex0 - 0.5, SW_Y + dy, sw_hole_z, M2_CLEAR_R, 2.6)
        t_bot += ear
    t_bot += B(c0 - 4.95, c0 + 4.95, SW_Y - sw_y_sz / 2 - 0.6, SW_Y - sw_y_sz / 2 + 1.0, z_floor - 0.2, sw_z_bot)
    t_bot += B(c0 - 4.95, c0 + 4.95, SW_Y + sw_y_sz / 2 - 1.0, SW_Y + sw_y_sz / 2 + 0.6, z_floor - 0.2, sw_z_bot)
    sc0 = slot_cx(0)
    t_bot += B(sc0 - CLAMP_PKT_X1 + 0.6, sc0 - CLAMP_DT_X0 - 0.4, CLAMP_STOP_POST_Y0, CLAMP_STOP_POST_Y1, z_floor - 0.2, -0.15)
    return t_bot


def single_slot_servo_rail_v5_test():
    return servo_rail() & B(BACK_WIN_X0, TEST_1SLOT_WIN_X1 - 0.5, 70.0, Y_BACK, 25.0, 45.0)


def single_slot_front_panel_v41_test():
    return front_panel_v41(win_x1=TEST_1SLOT_WIN_X1, screws=TEST_1SLOT_FRONT_SCREWS, n_slots=1, with_mcp=False)


def single_slot_ukey_cover_test():
    return back_cover_v41(win_x1=TEST_1SLOT_WIN_X1, screws=TEST_1SLOT_BACK_SCREWS, n_slots=1, full_internals=False)


# ======================== 7. v5.2 防旋转胶囊顶针 (加长 0.60mm 适配收紧后的 SLOT_Y=59.14mm!) ========================
def plunger_v5():
    """v5.2 防旋转双键位胶囊顶针 (总长 20.10mm，匹配收紧后 5.6mm 后壁，0° 待机依然退入后壁 0.15mm，平尾贴床立打 0 支撑!)。"""
    ext = PLUNGER_LEN - 19.50  # +0.60 mm
    shaft = cyl_y(0, 1.65, 0, PLUNGER_R, 13.85 + ext)
    cone = cone_y(0, 15.45 + ext, 0, PLUNGER_R, 5.4, 2.40)
    tail = cyl_y(0, 17.85 + ext, 0, 5.4, 1.65)
    tail = chamfer([e for e in tail.edges() if abs(e.center().Y - PLUNGER_LEN) < 0.01], 0.5)

    cap_head = _stadium_xz(PAD_CAP_W, PAD_CAP_Z_BOT, PAD_CAP_Z_TOP, 1.65, 5.20)
    f_back = Plane.XZ.offset(-7.30) * Pos(0, 0.2) * RectangleRounded(PAD_CAP_W - 0.4, 5.2, 2.0)
    f_front = Plane.XZ.offset(-5.20) * Pos(0, (PAD_CAP_Z_BOT + PAD_CAP_Z_TOP) / 2.0) * RectangleRounded(
        PAD_CAP_W, PAD_CAP_Z_TOP - PAD_CAP_Z_BOT, PAD_CAP_W / 2.0 - 0.02
    )
    cap_ramp = loft([f_back, f_front], ruled=True)

    p = shaft + cone + tail + cap_head + cap_ramp
    p -= _stadium_xz(PAD_CAP_W - 0.80, PAD_CAP_Z_BOT + 0.40, PAD_CAP_Z_TOP - 0.40, 1.55, 2.65)
    return p


def plunger_pad_v5():
    stem = _stadium_xz(PAD_CAP_W - 1.10, PAD_CAP_Z_BOT + 0.55, PAD_CAP_Z_TOP - 0.55, 1.60, 2.60)
    face = _stadium_xz(PAD_CAP_W - 0.10, PAD_CAP_Z_BOT + 0.05, PAD_CAP_Z_TOP - 0.05, 0.15, 1.65)
    pad = stem + face
    front_e = [e for e in pad.edges() if abs(e.center().Y - 0.15) < 0.02]
    if front_e:
        pad = chamfer(front_e, 0.35)
    return pad


def plunger_spring_v5():
    """v5.2 复位轻压簧模型 (适配加长 0.60mm 顶针，Y_local=9.6..15.8 精准落于后壁沉槽至尾锥间)。"""
    rings = [cyl_y(0, 9.6 + k * 1.15, 0, 4.0, 0.45) - cyl_y(0, 9.5 + k * 1.15, 0, 3.55, 0.65) for k in range(6)]
    return _union_all(rings)


def tpu_plunger_pad_v5_printable():
    w_in = PAD_CAP_W - 1.10
    h_in = (PAD_CAP_Z_TOP - PAD_CAP_Z_BOT) - 1.10
    w_out = PAD_CAP_W - 0.10
    h_out = (PAD_CAP_Z_TOP - PAD_CAP_Z_BOT) - 0.10
    f0 = Pos(0, 0, 0.0) * RectangleRounded(w_in, h_in, w_in / 2.0 - 0.02)
    f1 = Pos(0, 0, 1.00) * RectangleRounded(w_in, h_in, w_in / 2.0 - 0.02)
    f2 = Pos(0, 0, 1.55) * RectangleRounded(w_out, h_out, w_out / 2.0 - 0.02)
    f3 = Pos(0, 0, 2.45) * RectangleRounded(w_out, h_out, w_out / 2.0 - 0.02)
    p = loft([f0, f1], ruled=True) + loft([f1, f2], ruled=True) + loft([f2, f3], ruled=True)
    p = chamfer([e for e in p.edges() if abs(e.center().Z) < 0.01], 0.20)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - 2.45) < 0.01], 0.35)
    p -= cyl_z(0, 0, -0.05, 0.90, 0.85)
    p -= cone_z(0, 0, 0.78, 0.90, 0.02, 0.92)
    return p


# ======================== 8. v5.2 实机镜像修正后的设备参考模型 (正面朝右 +X，电源键在下方 22.5/27.0mm!) ========================
def device():
    """华为随行 WiFi 3 Pro 真实模型 (正面朝右 +X=+9.14mm，Type-C 偏右 +3.32mm，电源键在下方 +3.00mm!)。"""
    core = B(-8.2, 8.2, 0, DEV_W, 0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), 4.5)
    belly = B(-DEV_T / 2, DEV_T / 2, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), 5.5)
    tip = B(PLUG_X_OFF - 3.1, PLUG_X_OFF + 3.1, -MAG_TIP_OUT, 0.5, PLUG_Z_REL - 5.5, PLUG_Z_REL + 5.5)
    return core + belly + tip


def device_led_strip():
    """设备正面黑灯条 (现朝右 +X 贴紧正面基准壁!)。"""
    return B(DEV_T / 2 - 0.4, DEV_T / 2 + 0.1, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2, 30.0, DEV_L - 2.0)


def device_button():
    """WiFi 3 Pro 电源键 (偏右 +3.00mm，位于下方 Z_REL=22.5mm!)。"""
    return B(BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2, DEV_W - 0.01, DEV_W + BTN_PROTRUDE, BTN_Z_REL - BTN_LEN / 2, BTN_Z_REL + BTN_LEN / 2)


def device_wifi3(thickness: float = DEV_WIFI3_T):
    """华为随行 WiFi 3 (16.2mm / 14.0mm) 实尺寸对比模型：正面 (+X) 齐平于 +9.14mm，背面 (-X) 由左侧双弹簧滑块推紧！"""
    x1 = DEV_T / 2.0
    x0 = x1 - thickness
    core = B(x0 + 0.5, x1 - 0.5, 0.0, DEV_W, 0.0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), 3.6)
    belly = B(x0, x1, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), 4.5)
    tip = B(PLUG_X_OFF - 3.1, PLUG_X_OFF + 3.1, -MAG_TIP_OUT, 0.5, PLUG_Z_REL - 5.5, PLUG_Z_REL + 5.5)
    return core + belly + tip


def device_wifi3_button(btn_z_rel: float = DEV_WIFI3_BTN_Z_REL):
    return B(
        BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2,
        DEV_W - 0.01, DEV_W + BTN_PROTRUDE,
        btn_z_rel - 5.8, btn_z_rel + 5.8,
    )


def slots_inserts():
    """6 槽一体整壳全部 M3×5×4.5 黄铜热熔螺母 (底面 4 + 左壁 2 + 舵机梁 3 + 前板 6 + 后板 6 = 21 颗!)。"""
    items = []
    for sx, sy in bottom_screws():
        if sx >= SIDE_W:
            items.append(cyl_z(sx, sy, 0.2, 2.25, 5.0) - cyl_z(sx, sy, 0.0, 1.4, 5.5))
    for jy, jz in seam_join_screws():
        items.append(cyl_x(SIDE_W + SEAM_GAP + 0.2, jy, jz, 2.25, 5.0) - cyl_x(SIDE_W + SEAM_GAP, jy, jz, 1.4, 5.5))
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T
    for rx in servo_rail_screw_xs():
        items.append(cyl_z(rx, 99.6, rail_z0 - 5.2, 2.25, 5.0) - cyl_z(rx, 99.6, rail_z0 - 5.5, 1.4, 5.5))
    for sx, sz in FRONT_COVER_SCREWS:
        items.append(cyl_y(sx, Y_FRONT_INNER + 0.2, sz, 2.25, 5.0) - cyl_y(sx, Y_FRONT_INNER, sz, 1.4, 5.5))
    for sx, sz in BACK_COVER_SCREWS:
        items.append(cyl_y(sx, Y_BACK_INNER - 5.2, sz, 2.25, 5.0) - cyl_y(sx, Y_BACK_INNER - 5.4, sz, 1.4, 5.5))
    return _union_all(items)


# ======================== 9. 左侧电控仓 + 1B 磁吸推拉仓 (沿用 v5.0 零改动!) ========================
def _teardrop_pocket_z(cx: float, cy: float, z0: float, z1: float, r: float):
    cyl = cyl_z(cx, cy, z0, r, z1 - z0)
    k = r / math.sqrt(2.0)
    apex_x = cx - r * math.sqrt(2.0)
    tri = Pos(0, 0, z0) * extrude(
        Polygon((cx - k, cy - k), (apex_x, cy), (cx - k, cy + k), (cx, cy), align=None),
        amount=z1 - z0,
    )
    return cyl + tri


def _scoop_tray_cut_v41():
    bowl = rbox_z(
        MAG_TRAY_CX - MAG_TRAY_HALF_W,
        MAG_TRAY_CX + MAG_TRAY_HALF_W,
        MAG_TRAY_Y0,
        MAG_TRAY_Y1,
        MAG_TRAY_FLOOR_Z,
        MAG_TRACK_FLOOR_Z + 0.6,
        6.0,
    )
    bot_edges = [e for e in bowl.edges() if abs(e.center().Z - MAG_TRAY_FLOOR_Z) < 0.05]
    return fillet(bot_edges, 6.0)


def side_bay_shell_v41():
    s = B(SIDE_DOOR_T, SIDE_W, Y_FRONT, Y_BACK, 0.0, BODY_TOP_Z)
    s = chamfer([e for e in s.edges().filter_by(Axis.X) if abs(e.center().Z - BODY_TOP_Z) < 0.01], CHAMFER_TOP)
    s = chamfer([e for e in s.edges().filter_by(Axis.X) if abs(e.center().Z) < 0.01], CHAMFER_SEAM)
    s = chamfer([e for e in s.edges() if abs(e.center().X - SIDE_W) < 0.01], CHAMFER_BED)

    s -= rbox_x(SIDE_DOOR_T - 1.0, SIDE_W - 3.2, Y_FRONT + 3.2, Y_BACK - 3.2, 3.2, BODY_TOP_Z - 3.2, 2.0)

    ox0 = OLED_CX - OLED_PCB_H / 2 - 2.2
    ox1 = OLED_CX + OLED_PCB_H / 2 + 2.2
    oy0 = OLED_CY - OLED_PCB_W / 2 - 2.2
    oy1 = OLED_CY + OLED_PCB_W / 2 + 2.2
    s += B(ox0, ox1, oy0, oy1, BODY_TOP_Z - 5.4, BODY_TOP_Z - 3.0)
    s += extrude_y(oy0, oy1, [(ox1 - 0.1, BODY_TOP_Z - 5.4), (ox1 - 0.1, BODY_TOP_Z - 3.0), (min(ox1 + 2.4, SIDE_W - 3.1), BODY_TOP_Z - 3.0)])
    s += extrude_y(oy0, oy1, [(ox0 + 0.1, BODY_TOP_Z - 5.4), (ox0 + 0.1, BODY_TOP_Z - 3.0), (max(ox0 - 2.4, SIDE_DOOR_T + 0.2), BODY_TOP_Z - 3.0)])
    s -= B(OLED_CX - OLED_PCB_H / 2, OLED_CX + OLED_PCB_H / 2, OLED_CY - OLED_PCB_W / 2, OLED_CY + OLED_PCB_W / 2, BODY_TOP_Z - 5.6, BODY_TOP_Z - 1.6)
    s -= B(OLED_CX - OLED_VIEW_H / 2, OLED_CX + OLED_VIEW_H / 2, OLED_CY - OLED_VIEW_W / 2, OLED_CY + OLED_VIEW_W / 2, BODY_TOP_Z - 2.2, BODY_TOP_Z + 2.0)
    s -= extrude(Pos(OLED_CX, OLED_CY, BODY_TOP_Z - 0.6) * RectangleRounded(OLED_VIEW_H, OLED_VIEW_W, 0.4), amount=0.8, taper=-45)
    for ox in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
        for oy in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
            oboss = cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 3.9, 1.85, 2.5)
            oboss -= cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 4.1, M2_TAP_R, 2.8)
            s += oboss

    s -= cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 5.0, 3.6, 7.0)
    s -= cone_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 0.5, 3.6, 4.3, 0.7)

    z_mag_top = MAG_TRACK_FLOOR_Z - MAG_DECK_SKIN
    z_mag_bot = z_mag_top - MAG_POCKET_DEPTH
    z_tray_mag_top = MAG_TRAY_FLOOR_Z - MAG_DECK_SKIN
    z_tray_bot = z_tray_mag_top - MAG_POCKET_DEPTH

    s += B(SIDE_DOOR_T, SIDE_W - 3.1, MAG_TRAY_Y1 - 0.4, Y_BACK - 3.0, z_mag_bot, BODY_TOP_Z - 3.0)
    s += B(SIDE_DOOR_T, 37.8, MAG_TRAY_Y0 - 1.4, MAG_TRAY_Y1 + 0.4, z_tray_bot, BODY_TOP_Z - 3.0)
    s += B(37.7, SIDE_W - 3.1, MAG_TRAY_Y0 - 1.4, 65.6, z_tray_bot, BODY_TOP_Z - 3.0)
    s += B(37.7, SIDE_W - 3.1, 65.5, MAG_TRAY_Y1 + 0.4, 81.85, BODY_TOP_Z - 3.0)
    s += extrude_y(65.5, MAG_TRAY_Y1 + 0.4, [(33.0, z_tray_bot), (33.0, 81.90), (SIDE_W - 3.1, 81.90)])

    track_pts = [
        (SIDE_DOOR_T - 0.5, MAG_TRACK_FLOOR_Z),
        (MAG_TRAY_CX + MAG_TRACK_BOT_HALF, MAG_TRACK_FLOOR_Z),
        (MAG_TRAY_CX + MAG_TRACK_BOT_HALF, MAG_LID_Z_BOT),
        (MAG_TRAY_CX + MAG_TRACK_TOP_HALF, MAG_LID_Z_BOT + MAG_DOVETAIL_H),
        (MAG_TRAY_CX + MAG_TRACK_TOP_HALF, BODY_TOP_Z + 1.0),
        (SIDE_DOOR_T - 0.5, BODY_TOP_Z + 1.0),
    ]
    s -= extrude_y(MAG_TRAY_Y0, MAG_TRACK_Y1, track_pts)
    s -= _scoop_tray_cut_v41()

    for my in (MAG_CLOSE_Y, MAG_BARRIER_Y, MAG_OPEN_Y):
        for mx in MAG_DECK_XS:
            s -= _teardrop_pocket_z(mx, my, z_mag_bot - 0.4, z_mag_top, MAG_POCKET_R)
            s -= cone_z(mx, my, z_mag_bot - 0.05, MAG_POCKET_R + 0.45, MAG_POCKET_R, 0.45)
    for mx in MAG_DECK_XS:
        s -= B(mx - 2.6, mx + 2.6, MAG_BARRIER_Y - 4.5, MAG_BARRIER_Y - 3.7, z_mag_bot - 0.2, z_mag_bot + 0.6)
        s -= B(mx - 2.6, mx + 2.6, MAG_BARRIER_Y + 3.7, MAG_BARRIER_Y + 4.5, z_mag_bot - 0.2, z_mag_bot + 0.6)
    s -= _teardrop_pocket_z(MAG_TRAY_CX, MAG_TRAY_MAG_Y, z_tray_bot - 0.4, z_tray_mag_top, MAG_POCKET_R)
    s -= cone_z(MAG_TRAY_CX, MAG_TRAY_MAG_Y, z_tray_bot - 0.05, MAG_POCKET_R + 0.45, MAG_POCKET_R, 0.45)

    s -= rbox_y(16.5 - 4.3, 16.5 + 4.3, Y_BACK - 5.0, Y_BACK + 2.0, 22.0 - 8.0, 22.0 + 8.0, 0.5)
    for xz in (22.0 - 10.25, 22.0 + 10.25):
        s -= cyl_y(16.5, Y_BACK - 5.0, xz, 1.65, 7.0)
    s -= B(10.8, 24.2, Y_BACK - 5.0, Y_BACK + 2.0, 39.95, 59.25)
    s -= extrude_y(Y_BACK - 3.4, Y_BACK - 1.8, [(10.4, 37.5), (24.6, 37.5), (24.6, 61.7), (10.4, 61.7)])
    s -= rbox_y(31.0, 41.0, Y_BACK - 5.0, Y_BACK + 2.0, 21.0, 35.0, 1.5)
    for z in (65.0, 71.0, 77.0):
        s -= rbox_y(15.0, 35.0, Y_BACK - 5.0, Y_BACK + 2.0, z, z + 2.8, 1.35)

    s -= rbox_x(SIDE_W - 4.0, SIDE_W + 1.0, -21.8, -16.2, 8.0, 60.0, 1.5)
    s -= rbox_x(SIDE_W - 4.0, SIDE_W + 1.0, 66.0, 94.0, 71.5, 81.5, 1.5)
    for jy, jz in seam_join_screws():
        s -= cyl_x(SIDE_W - 4.0, jy, jz, M3_CLEAR_R, 5.0)
    s -= rbox_z(10.0, 34.0, 42.0, 54.0, -1.0, 4.5, 2.5)

    for sy, sz in side_door_screws_v41():
        is_front = sy < (Y_FRONT + Y_BACK) / 2
        is_bot = sz < BODY_TOP_Z / 2
        y0 = Y_FRONT + 3.0 if is_front else sy - 4.2
        y1 = sy + 4.2 if is_front else Y_BACK - 3.0
        z0 = 3.0 if is_bot else sz - 4.2
        z1 = sz + 4.2
        boss = B(SIDE_DOOR_T, SIDE_DOOR_T + 8.0, y0, y1, z0, z1)
        dy_b, dz_b = y1 - y0, z1 - z0
        ramp_len = min(dy_b, dz_b) - 1.2
        y_tip0 = y0 if is_front else y1 - 1.2
        y_tip1 = y0 + 1.2 if is_front else y1
        z_tip0 = z0 if is_bot else z1 - 1.2
        z_tip1 = z0 + 1.2 if is_bot else z1
        f_a = Plane.YZ.offset(SIDE_DOOR_T + 7.9) * Polygon((y0, z0), (y1, z0), (y1, z1), (y0, z1), align=None)
        f_b = Plane.YZ.offset(SIDE_DOOR_T + 8.0 + ramp_len) * Polygon((y_tip0, z_tip0), (y_tip1, z_tip0), (y_tip1, z_tip1), (y_tip0, z_tip1), align=None)
        boss += loft([f_a, f_b], ruled=True)
        boss -= cyl_x(SIDE_DOOR_T - 0.5, sy, sz, M3_INSERT_R, 8.0)
        boss -= cone_x(SIDE_DOOR_T - 0.2, sy, sz, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)
        s += boss

    for py, pz in (
        (-6.0, 35.5), (2.0, 35.5), (11.5, 35.5), (19.5, 35.5), (29.0, 35.5), (37.0, 35.5),
        (47.0, 48.5), (101.0, 48.5), (47.0, 67.5), (101.0, 67.5),
        (17.0, 43.5), (-1.2, 43.5), (-1.2, 75.5),
    ):
        post = cyl_x(SIDE_W - 3.2 - 3.5, py, pz, 2.5, 3.6)
        post -= cyl_x(SIDE_W - 3.2 - 4.0, py, pz, M2_TAP_R, 4.0)
        s += post
    s += B(SIDE_W - 3.2 - 5.6, SIDE_W - 3.1, -10.5, 41.5, 3.0, 5.0)
    for py, pz in ((55.5, 16.5), (101.9, 16.5), (55.5, 39.8), (101.9, 39.8)):
        epost = cyl_x(SIDE_W - 3.2 - 6.0, py, pz, 2.4, 6.1)
        epost -= cyl_x(SIDE_W - 3.2 - 6.5, py, pz, M2_TAP_R, 5.5)
        s += epost
    for py, pz in ((-13.2, 21.5), (44.2, 21.5)):
        mpost = cyl_x(24.5, py, pz, 2.6, SIDE_W - 3.2 - 24.4)
        mpost -= cyl_x(24.0, py, pz, M2_TAP_R, 6.0)
        s += mpost
    for dx in (19.9, 37.4):
        for dy in (66.0, 91.5):
            dpost = cyl_z(dx, dy, 3.0, 2.3, 3.2)
            dpost += extrude_y(dy - 1.6, dy + 1.6, [(dx, 3.0), (dx + 3.2, 3.0), (dx, 6.2)])
            dpost -= cyl_z(dx, dy, 3.2, M2_TAP_R, 3.5)
            s += dpost
    for sx, sy in bottom_screws():
        if sx < SIDE_W:
            s += cyl_z(sx, sy, 0.0, 3.9, 7.2)
            s -= cyl_z(sx, sy, -0.5, M3_INSERT_R, 7.0)
            s -= cone_z(sx, sy, -0.2, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)
    return s


def side_door_v41():
    d = V40.side_door()
    rail_pts = [
        (SIDE_DOOR_T - 0.2, MAG_LID_Z_BOT),
        (MAG_TRAY_CX - MAG_TRACK_BOT_HALF, MAG_LID_Z_BOT),
        (MAG_TRAY_CX - MAG_TRACK_TOP_HALF, MAG_LID_Z_BOT + MAG_DOVETAIL_H),
        (MAG_TRAY_CX - MAG_TRACK_TOP_HALF, BODY_TOP_Z),
        (SIDE_DOOR_T - 0.2, BODY_TOP_Z),
    ]
    d += extrude_y(MAG_TRAY_Y0 + SEAM_GAP, MAG_TRACK_Y1 - SEAM_GAP, rail_pts)
    return d


def mag_tray_lid_v41():
    y0 = MAG_TRAY_Y0 + 0.15
    y1 = y0 + MAG_LID_LEN
    bot_h = MAG_TRACK_BOT_HALF - MAG_LID_CLR_XY
    top_h = MAG_TRACK_TOP_HALF - MAG_LID_CLR_XY
    pts = [
        (MAG_TRAY_CX - bot_h, MAG_LID_Z_BOT),
        (MAG_TRAY_CX + bot_h, MAG_LID_Z_BOT),
        (MAG_TRAY_CX + top_h, MAG_LID_Z_BOT + MAG_DOVETAIL_H),
        (MAG_TRAY_CX + top_h, MAG_LID_Z_TOP),
        (MAG_TRAY_CX - top_h, MAG_LID_Z_TOP),
        (MAG_TRAY_CX - top_h, MAG_LID_Z_BOT + MAG_DOVETAIL_H),
    ]
    lid = extrude_y(y0, y1, pts)
    lid = chamfer([e for e in lid.edges() if abs(e.center().Z - MAG_LID_Z_TOP) < 0.01], 0.35)
    for mx in MAG_DECK_XS:
        lid -= cyl_z(mx, MAG_CLOSE_Y, MAG_LID_Z_BOT - 0.3, MAG_POCKET_R, MAG_POCKET_DEPTH + 0.3)
        lid -= cone_z(mx, MAG_CLOSE_Y, MAG_LID_Z_BOT - 0.05, MAG_POCKET_R + 0.40, MAG_POCKET_R, 0.40)
    for gy in (y0 + 9.2, y0 + 12.6, y0 + 16.0, y0 + 19.4, y0 + 22.8):
        lid -= B(MAG_TRAY_CX - 7.8, MAG_TRAY_CX + 7.8, gy - 0.55, gy + 0.55, MAG_LID_Z_TOP - 0.50, MAG_LID_Z_TOP + 0.3)
    return lid


def mag_tray_lid_v41_printable():
    lid = mag_tray_lid_v41()
    bb = lid.bounding_box()
    cx, cy = (bb.min.X + bb.max.X) / 2.0, (bb.min.Y + bb.max.Y) / 2.0
    return Pos(0, 0, MAG_LID_Z_TOP) * Rot(0, 180, 0) * Pos(-cx, -cy, 0) * lid


def mag_tray_magnets_v41():
    z_deck = MAG_TRACK_FLOOR_Z - MAG_DECK_SKIN - MAG_DISC_H - 0.05
    z_tray = MAG_TRAY_FLOOR_Z - MAG_DECK_SKIN - MAG_DISC_H - 0.05
    z_lid = MAG_LID_Z_BOT + 0.08
    r = MAG_DISC_D / 2.0
    mags_deck_s = _union_all(
        [cyl_z(mx, my, z_deck, r, MAG_DISC_H) for my in (MAG_CLOSE_Y, MAG_OPEN_Y) for mx in MAG_DECK_XS]
        + [cyl_z(MAG_TRAY_CX, MAG_TRAY_MAG_Y, z_tray, r, MAG_DISC_H)]
    )
    mags_deck_n = _union_all([cyl_z(mx, MAG_BARRIER_Y, z_deck, r, MAG_DISC_H) for mx in MAG_DECK_XS])
    mags_lid_n = _union_all([cyl_z(mx, MAG_CLOSE_Y, z_lid, r, MAG_DISC_H) for mx in MAG_DECK_XS])
    return mags_deck_s, mags_deck_n, mags_lid_n


def mag_tray_sample_tips_v41():
    def one_tip():
        plug = B(-4.15, 4.15, -5.25, 1.35, -1.25, 1.25)
        cap = Pos(0, 1.35, 0) * extrude(Plane.XZ * RectangleRounded(11.0, 6.2, 3.0), amount=3.9, dir=(0, 1, 0))
        return plug + cap
    z_low = MAG_TRAY_FLOOR_Z + 3.25
    z_up = MAG_TRAY_FLOOR_Z + 7.50
    placed = [
        Pos(MAG_TRAY_CX - 5.8, MAG_TRAY_Y0 + 9.2, z_low + 1.0) * Rot(0, 0, 86) * one_tip(),
        Pos(MAG_TRAY_CX + 5.8, MAG_TRAY_Y0 + 9.4, z_low + 1.0) * Rot(0, 0, -84) * one_tip(),
        Pos(MAG_TRAY_CX - 5.6, MAG_TRAY_Y0 + 17.0, z_low + 1.0) * Rot(0, 0, -94) * one_tip(),
        Pos(MAG_TRAY_CX + 5.6, MAG_TRAY_Y0 + 16.8, z_low + 1.0) * Rot(0, 0, 88) * one_tip(),
        Pos(MAG_TRAY_CX - 5.2, MAG_TRAY_Y0 + 13.0, z_up) * Rot(0, 0, 14) * one_tip(),
        Pos(MAG_TRAY_CX + 5.6, MAG_TRAY_Y0 + 13.2, z_up) * Rot(0, 0, -162) * one_tip(),
    ]
    return _union_all(placed)


# ======================== 10. 后盖全隐藏电子件 (纯 2 块 Hub A/B + 左中段 AX900!) ========================
def ukey_port_socket(cx: float = 0.0):
    z_top = BODY_TOP_Z - USBA_SKIN_T
    z_ear_bot = z_top - USBA_FLANGE_T
    z_rigid_bot = z_ear_bot - USBA_BODY_DEPTH
    z_tail_bot = z_rigid_bot - USBA_TAIL_TRIM
    flange = rbox_z(cx - USBA_FLANGE_X / 2, cx + USBA_FLANGE_X / 2, UKEY_Y - USBA_FLANGE_Y / 2, UKEY_Y + USBA_FLANGE_Y / 2, z_ear_bot, z_top, 4.5)
    body = rbox_z(cx - 5.4, cx + 5.4, UKEY_Y - 9.1, UKEY_Y + 9.1, z_rigid_bot, z_ear_bot + 0.2, 1.0)
    tail = cyl_z(cx, UKEY_Y, z_tail_bot, 3.2, USBA_TAIL_TRIM + 0.3)
    sock = flange + body + tail
    sock -= B(cx - 2.6, cx + 2.6, UKEY_Y - 6.3, UKEY_Y + 6.3, z_top - 13.5, z_top + 0.5)
    sock += B(cx + 0.3, cx + 1.8, UKEY_Y - 5.4, UKEY_Y + 5.4, z_top - 13.5, z_top - 1.2)
    for sgn in (-1, 1):
        sock -= cyl_z(cx, UKEY_Y + sgn * USBA_EAR_CY, z_ear_bot - 0.2, 1.55, USBA_FLANGE_T + 0.5)
    return sock


def ukey_top_screws():
    """一体整壳顶面 6×域能 USB-A 沉头螺丝 M3×8 (×12)。"""
    items = []
    for i in range(N):
        cx = slot_cx(i)
        for sgn in (-1, 1):
            sy = UKEY_Y + sgn * USBA_EAR_CY
            head = cone_z(cx, sy, BODY_TOP_Z - 1.35, 1.48, 2.85, 1.35)
            shaft = cyl_z(cx, sy, BODY_TOP_Z - 7.8, 1.45, 6.5)
            items.append(head + shaft)
    return _union_all(items)


def ukey_uplink_screws():
    """纯平后板背板 Type-C 上行口沉头螺丝 M2×10 + 螺母 (×2)。"""
    items = []
    y_ear_back = Y_BACK - UPLINK_SKIN_T - UPLINK_FLANGE_T
    for sgn in (-1, 1):
        sx = UPLINK_X + sgn * UPLINK_EAR_CX
        head = cone_y(sx, Y_BACK - 1.05, UPLINK_Z, 0.98, 2.05, 1.05)
        shaft = cyl_y(sx, y_ear_back - 2.0, UPLINK_Z, 0.95, 10.0 - 1.05)
        nut = cyl_y(sx, y_ear_back - 1.6, UPLINK_Z, 1.95, 1.6)
        items.append(head + shaft + nut)
    return _union_all(items)


def ukey_port_screws():
    return ukey_top_screws() + ukey_uplink_screws()


def ukey_uplink_port():
    y_ear_front = Y_BACK - UPLINK_SKIN_T
    y_ear_back = y_ear_front - UPLINK_FLANGE_T
    y_in_rigid = y_ear_back - UPLINK_IN_RIGID
    y_in_tail = y_in_rigid - UPLINK_IN_TAIL
    flange = rbox_y(UPLINK_X - UPLINK_FLANGE_W / 2, UPLINK_X + UPLINK_FLANGE_W / 2, y_ear_back, y_ear_front, UPLINK_Z - UPLINK_FLANGE_H / 2, UPLINK_Z + UPLINK_FLANGE_H / 2, 4.5)
    lip = rbox_y(UPLINK_X - 4.5, UPLINK_X + 4.5, y_ear_front - 0.1, y_ear_front + 1.5, UPLINK_Z - 1.7, UPLINK_Z + 1.7, 1.5)
    body = rbox_y(UPLINK_X - 6.1, UPLINK_X + 6.1, y_in_rigid, y_ear_back + 0.2, UPLINK_Z - 4.15, UPLINK_Z + 4.15, 1.2)
    tail = cyl_y(UPLINK_X, y_in_tail, UPLINK_Z, 2.8, UPLINK_IN_TAIL + 0.3)
    sock = flange + lip + body + tail
    sock -= rbox_y(UPLINK_X - 4.15, UPLINK_X + 4.15, y_ear_front - 5.5, y_ear_front + 2.0, UPLINK_Z - 1.30, UPLINK_Z + 1.30, 1.15)
    for sgn in (-1, 1):
        sock -= cyl_y(UPLINK_X + sgn * UPLINK_EAR_CX, y_ear_back - 0.5, UPLINK_Z, 1.10, UPLINK_FLANGE_T + 1.0)
    return sock


def _hub_positions():
    """纯 2 块已购欣薇 1 拖 4 FE1.1s 裸板 (Hub A 接 AX900+UKey1-2+级联B，Hub B 接 UKey3-6，砍掉冗余方案 B!)。"""
    return ((HUB_A_CX, HUB_CZ), (HUB_B_CX, HUB_CZ))


def ukey_hub_board():
    y1 = Y_BACK_INNER - HUB_TAPE_T
    y0 = y1 - HUB_T
    return _union_all([
        B(cx - HUB_W / 2, cx + HUB_W / 2, y0, y1, cz - HUB_H / 2, cz + HUB_H / 2)
        for cx, cz in _hub_positions()
    ])


def ukey_hub_details():
    y0 = Y_BACK_INNER - HUB_TAPE_T - HUB_T
    pts = _hub_positions()
    ics = _union_all([B(cx - 4.5, cx + 4.5, y0 - 1.6, y0, cz - 4.5, cz + 4.5) for cx, cz in pts])
    xtals = _union_all([B(cx - 14.5, cx - 9.5, y0 - 2.4, y0, cz - 9.0, cz - 5.0) for cx, cz in pts])
    caps = _union_all([cyl_y(cx + 13.0, y0 - 5.4, cz - 9.5, 2.6, 5.4) for cx, cz in pts])
    tapes = _union_all([
        B(cx - 15.0, cx + 15.0, Y_BACK_INNER - HUB_TAPE_T, Y_BACK_INNER - 0.05, cz - 11.0, cz + 11.0)
        for cx, cz in pts
    ])
    return ics, xtals, caps, tapes


def wifi_nic_socket():
    y_back = Y_BACK_INNER + NIC_POCKET_D - 0.8
    y_front = y_back - NIC_SOCK_T
    z0 = NIC_Z0 + 0.2
    z1 = z0 + NIC_SOCK_H
    sock = rbox_z(NIC_CX - NIC_SOCK_W / 2, NIC_CX + NIC_SOCK_W / 2, y_front, y_back, z0, z1, 0.8)
    yc = (y_front + y_back) / 2
    sock -= B(NIC_CX - 6.3, NIC_CX + 6.3, yc - 2.6, yc + 2.6, z1 - 12.2, z1 + 0.3)
    return sock


def wifi_nic_dongle():
    y_sock_center = Y_BACK_INNER + NIC_POCKET_D - 0.8 - NIC_SOCK_T / 2
    y0 = y_sock_center - NIC_BODY_T / 2
    y1 = y_sock_center + NIC_BODY_T / 2
    z0 = NIC_Z0 + 0.2 + NIC_SOCK_H
    z1 = z0 + NIC_BODY_H
    body = rbox_y(NIC_CX - NIC_BODY_W / 2, NIC_CX + NIC_BODY_W / 2, y0, y1, z0, z1, 3.2)
    body = chamfer([e for e in body.edges() if abs(e.center().Y - y0) < 0.05], 0.9)
    plug = B(NIC_CX - 6.0, NIC_CX + 6.0, y_sock_center - 2.25, y_sock_center + 2.25, z0 - 11.8, z0 + 0.1)
    return body, plug


def wifi_nic_max_envelope():
    y_back = Y_BACK_INNER + NIC_POCKET_D - 0.2
    env_sock = B(NIC_CX - 8.25, NIC_CX + 8.25, y_back - 8.0, y_back, NIC_Z0 + 0.2, NIC_Z0 + 14.7)
    env_body = B(NIC_CX - 10.0, NIC_CX + 10.0, y_back - 10.0, y_back, NIC_Z0 + 14.7, NIC_Z0 + 41.2)
    return env_sock + env_body


def ukey_dongle():
    z0 = BODY_TOP_Z + 0.05
    body = rbox_z(-UKEY_BODY_X / 2, UKEY_BODY_X / 2, -UKEY_BODY_Y / 2, UKEY_BODY_Y / 2, z0, z0 + UKEY_BODY_H, 2.2)
    body = chamfer([e for e in body.edges() if abs(e.center().Z - (z0 + UKEY_BODY_H)) < 0.01], 1.0)
    body -= cyl_x(-UKEY_BODY_X / 2 - 0.5, 0.0, z0 + UKEY_BODY_H - 5.0, 1.6, UKEY_BODY_X + 1.0)
    return body


def ukey_dongle_plug():
    z0 = BODY_TOP_Z
    shell = B(-2.25, 2.25, -6.0, 6.0, z0 - 12.0, z0 + 0.1)
    shell -= B(0.1, 2.0, -5.6, 5.6, z0 - 12.2, z0 - 0.6)
    shell -= B(-2.4, -1.8, -4.0, -1.4, z0 - 8.5, z0 - 5.5)
    shell -= B(-2.4, -1.8, 1.4, 4.0, z0 - 8.5, z0 - 5.5)
    return shell


def ukey_dongle_button():
    return cyl_x(-UKEY_BODY_X / 2 - 0.6, 0.0, BODY_TOP_Z + 22.0, 3.6, 0.7)


def tpu_foot_printable():
    body = cyl_z(0, 0, 0.0, 6.0, 8.00)
    body = chamfer([e for e in body.edges() if abs(e.center().Z) < 0.01], 0.40)
    boss = cyl_z(0, 0, 7.90, 5.90, 0.85)
    boss = chamfer([e for e in boss.edges() if abs(e.center().Z - 8.75) < 0.01], 0.35)
    f = body + boss
    f -= cyl_z(0, 0, -0.10, 2.80, 0.70)
    f -= cone_z(0, 0, 0.55, 2.80, 0.05, 2.80)
    f -= cyl_z(0, 0, 8.30, 2.50, 0.55)
    return f
