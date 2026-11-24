"""WifiRack v4.1 (全隐藏嵌入式 6×域能 USB-A + 背板齐平 Type-C + 2×欣薇 1拖4 一体版) 实体建模模块。
将 V40.BODY_TOP_Z 在运行时同步设为 92.5mm (不修改 v40_params.py / v40_model.py 原文件!)，
实现纯方正平顶外观下全部 7 个 USB 接口 100% 隐藏齐平嵌入，彻底告别外露耳朵！
"""
from build123d import *  # noqa: F401, F403
import v40_model as V40
from v41_params import *  # noqa: F401, F403

# 同步 v4.1 整机平顶高度 (92.5mm) 到复用的参数化几何函数 (v40 原版保持 85.0mm 丝毫不受影响!)
V40.BODY_TOP_Z = BODY_TOP_Z

from v40_model import (  # noqa: E402
    B, rbox_x, rbox_y, rbox_z, cyl_x, cyl_y, cyl_z, cone_x, cone_y, cone_z,
    extrude_x, extrude_y, _union_all,
    side_bay_shell, mos_bridge, side_door, slots_body, servo_rail,
    front_panel, bottom_fan_plate, mag_clip, front_mag_plug,
    plunger, plunger_pad, plunger_spring, eccentric_cam, cam_horn, cam_screws,
    rear_servo, rear_servo_screws, servo_rail_screws, microswitch, microswitch_screws,
    device, device_led_strip, device_button, oled_module, oled_screws,
    ui_button, ui_button_body, foot, side_boards, dc_inlet_pin,
    rocker_switch_body, rocker_switch_toggle, ina3221_boards, ina3221_details,
    side_board_details, fan_screws_all, side_bay_inserts, slots_inserts,
    pcb_screws_lower, pcb_screws_upper, bottom_plate_screws,
    side_door_external_screws, seam_join_screw_models, cover_top_screws,
    mag_clip_screws, ws2812b_led_pcbs, fan_4010,
    feet_xy, bottom_screws, side_door_screws, seam_join_screws,
    panel_tab_xs, front_cover_screw_xs, back_cover_screw_xs, servo_rail_screw_xs,
)


def back_cover_v41():
    """v4.1 全隐藏嵌入式一体快拆后盖 (背壁 Y=108 贴床 100% 零支撑！外立面 0 凸起耳朵！)：
    - 顶面 (Z=92.5)：纯白平顶仅见 6 个 45° 倒角精雕 USB-A 槽口 (6.2×13.6mm) + 12 颗齐平 M3 沉头螺丝！
      域能 38.5×10.8mm 黑耳朵 100% 隐藏于 1.6mm 纯白顶皮下的内沉槽中 (前缘 Y=64.74 敞开 + 后缘 45° 过渡坡 -> 打印 0 悬垂!)；
    - 背板 (Y=108)：纯白背壁仅见 1 个 45° 倒角 Type-C 精雕槽口 (9.6×4.0mm) + 2 颗齐平 M2 沉头螺丝！
      实拍 Type-C 25×10.4mm 蓝耳朵 100% 隐藏于背壁内侧 2.4mm 深沉台中 (贴床向上生长 -> 0.0mm² 悬垂!)，1.5mm 金属唇齐平外表面！
    - 内背壁 (X=127..209, Z=41.5..76.5)：免孔距平滑通用安装区 + 底沿托台 + 3 组零支撑扎带桥，稳固安装 2 块欣薇 1 拖 4 蓝板！
    """
    p = V40.back_cover()
    z_ear_top = BODY_TOP_Z - USBA_SKIN_T  # 90.9 mm (域能耳朵顶面紧贴处!)

    # 1. 顶面 6 组全隐藏嵌入式域能 USB-A 槽口 + 内侧 1.6mm 藏耳沉槽 (前缘 Y=64.74 敞开、后缘 Y=105.2 做 45° 坡 -> 0 悬垂!)
    for i in range(N):
        cx = slot_cx(i)
        # 1a) 内侧藏耳沉槽 (Z = 89.2..90.9，宽 11.4 × 长 Y=64.6..105.2，后缘 Y=105.2 带 45° 坡避免背壁贴床悬垂!)
        p -= B(cx - USBA_POCKET_X / 2, cx + USBA_POCKET_X / 2, USBA_POCKET_Y0 - 0.2, USBA_POCKET_Y1, BODY_TOP_Z - 3.4, z_ear_top)
        # 1b) 顶面 1.6mm 纯白外皮上的精雕 USB-A 开口 (6.2×13.6mm + 顶面 0.45mm 45° 精致表框倒角!)
        p -= rbox_z(cx - USBA_SLOT_X / 2, cx + USBA_SLOT_X / 2, UKEY_Y - USBA_SLOT_Y / 2, UKEY_Y + USBA_SLOT_Y / 2, z_ear_top - 0.5, BODY_TOP_Z + 0.5, 0.5)
        p -= extrude(Pos(cx, UKEY_Y, BODY_TOP_Z - 0.45) * RectangleRounded(USBA_SLOT_X, USBA_SLOT_Y, 0.5), amount=0.65, taper=-45)
        # 1c) 2× 齐平 M3 90° 沉头螺丝孔 (孔距 29.5mm ±0.5mm，顶面沉头窝让平头螺丝 100% 齐平 Z=92.5!)
        for sgn in (-1, 1):
            sy0 = UKEY_Y + sgn * USBA_EAR_CY - USBA_EAR_ADJ
            sy1 = UKEY_Y + sgn * USBA_EAR_CY + USBA_EAR_ADJ
            p -= B(cx - USBA_EAR_R, cx + USBA_EAR_R, sy0, sy1, z_ear_top - 0.5, BODY_TOP_Z + 0.5)
            p -= cyl_z(cx, sy0, z_ear_top - 0.5, USBA_EAR_R, USBA_SKIN_T + 1.0)
            p -= cyl_z(cx, sy1, z_ear_top - 0.5, USBA_EAR_R, USBA_SKIN_T + 1.0)
            # 90° 平头沉头窝 (Ø6.0 -> Ø3.3，深 1.35mm，平头 M3 螺丝锁紧后完全平齐白顶!)
            p -= cone_z(cx, UKEY_Y + sgn * USBA_EAR_CY, BODY_TOP_Z - 1.35, USBA_EAR_R, 3.05, 1.40)

    # 2. 内背壁免孔距平滑通用安装区 (2× 欣薇 1 拖 4 蓝板，X=127..209, Z=41.5..72.5，零侧壁挡块!)
    p += B(HUB_BAY_X0, HUB_BAY_X1, Y_BACK_INNER - 4.0, Y_BACK_INNER + 0.2, HUB_BAY_Z0 - 1.7, HUB_BAY_Z0)
    # 每块板上下各 1 组零支撑扎带锚定桥 (板 A 在 X=136避开中墩，板 B 在 X=188.5；Z=37.0 与 Z=74.5，竖穿 1 条扎带即锁死且完全不限板宽!)
    for tx in (136.0, 188.5):
        for tz in (37.0, 74.5):
            bridge = B(tx - 4.5, tx + 4.5, Y_BACK_INNER - 4.0, Y_BACK_INNER + 0.2, tz - 1.2, tz + 1.2)
            bridge -= B(tx - 2.2, tx + 2.2, Y_BACK_INNER - 2.4, Y_BACK_INNER + 0.1, tz - 1.6, tz + 1.6)
            p += bridge

    # 3. 背板全隐藏嵌入式 Type-C 上行口 (X=113.0, Z=73.0)：
    # 3a) 内侧 2.4mm 深藏耳沉台 (Y=103.8..106.4，背壁 Y=108 贴床向上生长 -> 0.0mm² 悬垂!)
    y_ear_face = Y_BACK - UPLINK_SKIN_T  # 106.4 mm (剩余 1.6mm 纯白外皮，完美齐平实拍 1.5mm 金属唇!)
    p -= rbox_y(
        UPLINK_X - UPLINK_POCKET_W / 2, UPLINK_X + UPLINK_POCKET_W / 2,
        Y_BACK_INNER - 0.3, y_ear_face,
        UPLINK_Z - UPLINK_POCKET_H / 2, UPLINK_Z + UPLINK_POCKET_H / 2, 4.8,
    )
    # 3b) 外表面 1.6mm 外皮精雕 Type-C 槽口 (9.6×4.0mm + 0.4mm 外口 45° 微倒角!)
    p -= rbox_y(
        UPLINK_X - UPLINK_SLOT_W / 2, UPLINK_X + UPLINK_SLOT_W / 2,
        y_ear_face - 0.5, Y_BACK + 0.5,
        UPLINK_Z - UPLINK_SLOT_H / 2, UPLINK_Z + UPLINK_SLOT_H / 2, 1.8,
    )
    p -= extrude(
        Plane.XZ.offset(-Y_BACK + 0.4) * Pos(UPLINK_X, UPLINK_Z) * RectangleRounded(UPLINK_SLOT_W, UPLINK_SLOT_H, 1.8),
        amount=0.6, dir=(0, 1, 0), taper=-45,
    )
    # 3c) 2× 齐平 M2 90° 沉头螺丝孔 (精确孔距 17.2mm，外表面平齐无凸起!)
    for sgn in (-1, 1):
        sx = UPLINK_X + sgn * UPLINK_EAR_CX
        p -= cyl_y(sx, y_ear_face - 0.5, UPLINK_Z, UPLINK_EAR_R, UPLINK_SKIN_T + 1.0)
        p -= cone_y(sx, Y_BACK - 1.10, UPLINK_Z, UPLINK_EAR_R, 2.25, 1.15)
    return p


def ukey_port_socket(cx: float = 0.0):
    """实拍域能带耳 USB-A 母座 (100% 隐藏底装于 1.6mm 纯白顶皮之下 Z=90.9mm，外部 0 露耳，硬壳底 Z=61.7 高出 MG90S 4.2mm!)。"""
    z_top = BODY_TOP_Z - USBA_SKIN_T            # 90.9 mm (紧贴顶面纯白内壁!)
    z_ear_bot = z_top - USBA_FLANGE_T           # 84.7 mm
    z_rigid_bot = z_ear_bot - USBA_BODY_DEPTH   # 61.7 mm (+4.2mm 高于 MG90S 57.5mm!)
    z_tail_bot = z_rigid_bot - USBA_TAIL_TRIM   # 58.2 mm (+0.7mm 高于 MG90S!)
    flange = rbox_z(cx - USBA_FLANGE_X / 2, cx + USBA_FLANGE_X / 2, UKEY_Y - USBA_FLANGE_Y / 2, UKEY_Y + USBA_FLANGE_Y / 2, z_ear_bot, z_top, 4.5)
    body = rbox_z(cx - 5.4, cx + 5.4, UKEY_Y - 9.1, UKEY_Y + 9.1, z_rigid_bot, z_ear_bot + 0.2, 1.0)
    tail = cyl_z(cx, UKEY_Y, z_tail_bot, 3.2, USBA_TAIL_TRIM + 0.3)
    sock = flange + body + tail
    # 真实 USB-A 金属内腔 (5.2×12.6×13.5mm) + 内部绝缘舌片
    sock -= B(cx - 2.6, cx + 2.6, UKEY_Y - 6.3, UKEY_Y + 6.3, z_top - 13.5, z_top + 0.5)
    sock += B(cx + 0.3, cx + 1.8, UKEY_Y - 5.4, UKEY_Y + 5.4, z_top - 13.5, z_top - 1.2)
    for sgn in (-1, 1):
        sock -= cyl_z(cx, UKEY_Y + sgn * USBA_EAR_CY, z_ear_bot - 0.2, 1.55, USBA_FLANGE_T + 0.5)
    return sock


def ukey_port_screws():
    """12× 顶面齐平 M3×8 平头沉头螺丝 (锁入域能预埋 M3 铜螺母) + 2× 背板齐平 M2×10 平头沉头螺丝+螺母！"""
    items = []
    # 顶面 12× M3×8 平头沉头螺丝 (头顶完全齐平 Z = 92.5mm!)
    for i in range(N):
        cx = slot_cx(i)
        for sgn in (-1, 1):
            sy = UKEY_Y + sgn * USBA_EAR_CY
            head = cone_z(cx, sy, BODY_TOP_Z - 1.35, 1.48, 2.85, 1.35)
            shaft = cyl_z(cx, sy, BODY_TOP_Z - 7.8, 1.45, 6.5)
            items.append(head + shaft)
    # 背板 2× M2×10 平头沉头螺丝 (头顶完全齐平 Y = 108.0mm!) + 内侧 M2 螺母
    y_ear_back = Y_BACK - UPLINK_SKIN_T - UPLINK_FLANGE_T  # 101.1 mm
    for sgn in (-1, 1):
        sx = UPLINK_X + sgn * UPLINK_EAR_CX
        head = cone_y(sx, Y_BACK - 1.05, UPLINK_Z, 0.98, 2.05, 1.05)
        shaft = cyl_y(sx, y_ear_back - 2.0, UPLINK_Z, 0.95, 10.0 - 1.05)
        nut = cyl_y(sx, y_ear_back - 1.6, UPLINK_Z, 1.95, 1.6)
        items.append(head + shaft + nut)
    return _union_all(items)


def ukey_uplink_port():
    """实拍背板带耳 Type-C 上行母座 (100% 内嵌藏于背板内沉台 Y=106.4，1.5mm 金属唇刚好齐平背板外立面 Y=108.0!)。"""
    y_ear_front = Y_BACK - UPLINK_SKIN_T            # 106.4 mm
    y_ear_back = y_ear_front - UPLINK_FLANGE_T      # 101.1 mm
    y_in_rigid = y_ear_back - UPLINK_IN_RIGID       # 79.9 mm
    y_in_tail = y_in_rigid - UPLINK_IN_TAIL         # 71.4 mm (距槽后壁 64.74 仍留足 6.66mm 净空!)
    flange = rbox_y(
        UPLINK_X - UPLINK_FLANGE_W / 2, UPLINK_X + UPLINK_FLANGE_W / 2,
        y_ear_back, y_ear_front,
        UPLINK_Z - UPLINK_FLANGE_H / 2, UPLINK_Z + UPLINK_FLANGE_H / 2, 4.5,
    )
    # 实拍突出 1.5mm 的金属 Type-C 唇口，探入 1.6mm 纯白背板外皮内实现 100% 齐平无外凸!
    lip = rbox_y(UPLINK_X - 4.5, UPLINK_X + 4.5, y_ear_front - 0.1, y_ear_front + 1.5, UPLINK_Z - 1.7, UPLINK_Z + 1.7, 1.5)
    body = rbox_y(UPLINK_X - 6.1, UPLINK_X + 6.1, y_in_rigid, y_ear_back + 0.2, UPLINK_Z - 4.15, UPLINK_Z + 4.15, 1.2)
    tail = cyl_y(UPLINK_X, y_in_tail, UPLINK_Z, 2.8, UPLINK_IN_TAIL + 0.3)
    sock = flange + lip + body + tail
    sock -= rbox_y(UPLINK_X - 4.15, UPLINK_X + 4.15, y_ear_front - 5.5, y_ear_front + 2.0, UPLINK_Z - 1.30, UPLINK_Z + 1.30, 1.15)
    for sgn in (-1, 1):
        sock -= cyl_y(UPLINK_X + sgn * UPLINK_EAR_CX, y_ear_back - 0.5, UPLINK_Z, 1.10, UPLINK_FLANGE_T + 1.0)
    return sock


def ukey_hub_board():
    """2× 级联欣薇「不带 USB 座」1 拖 4 FE1.1s 蓝板 (~40×30×1.6mm，经 1.5mm 3M 泡棉胶绝缘贴装于通用区)。"""
    y1 = Y_BACK_INNER - HUB_TAPE_T      # 102.5 mm
    y0 = y1 - HUB_T                     # 100.9 mm
    return _union_all([
        B(cx - HUB_W / 2, cx + HUB_W / 2, y0, y1, HUB_CZ - HUB_H / 2, HUB_CZ + HUB_H / 2)
        for cx in (HUB_A_CX, HUB_B_CX)
    ])


def ukey_hub_details():
    """2× 欣薇 1 拖 4 FE1.1s 裸板器件细节：主控 + 晶振 + 朝下电解电容 + 1.5mm 3M 绝缘泡棉胶。"""
    y0 = Y_BACK_INNER - HUB_TAPE_T - HUB_T
    ics = _union_all([B(cx - 4.5, cx + 4.5, y0 - 1.6, y0, HUB_CZ - 4.5, HUB_CZ + 4.5) for cx in (HUB_A_CX, HUB_B_CX)])
    xtals = _union_all([B(cx - 14.5, cx - 9.5, y0 - 2.4, y0, HUB_CZ - 9.0, HUB_CZ - 5.0) for cx in (HUB_A_CX, HUB_B_CX)])
    caps = _union_all([cyl_y(cx + 13.0, y0 - 5.4, HUB_CZ - 9.5, 2.6, 5.4) for cx in (HUB_A_CX, HUB_B_CX)])
    tapes = _union_all([
        B(cx - 15.0, cx + 15.0, Y_BACK_INNER - HUB_TAPE_T, Y_BACK_INNER - 0.05, HUB_CZ - 11.0, HUB_CZ + 11.0)
        for cx in (HUB_A_CX, HUB_B_CX)
    ])
    return ics, xtals, caps, tapes


def ukey_dongle():
    """示意标准 USB-A 安全 UKey (机身底面紧贴纯白顶面 Z=92.5mm，1.6mm 外皮刚好藏住公头 1.5mm 银色金属颈，极简一体感！)。"""
    z0 = BODY_TOP_Z + 0.05  # 92.55 mm
    body = rbox_z(
        -UKEY_BODY_X / 2, UKEY_BODY_X / 2,
        -UKEY_BODY_Y / 2, UKEY_BODY_Y / 2,
        z0, z0 + UKEY_BODY_H, 2.2,
    )
    body = chamfer([e for e in body.edges() if abs(e.center().Z - (z0 + UKEY_BODY_H)) < 0.01], 1.0)
    body -= cyl_x(-UKEY_BODY_X / 2 - 0.5, 0.0, z0 + UKEY_BODY_H - 5.0, 1.6, UKEY_BODY_X + 1.0)
    return body


def ukey_dongle_plug():
    """真实空心标准 USB-A 12.0mm 不锈钢公头 (穿过 1.6mm 顶皮，10.4mm 满深插入域能 USB-A 金属内腔!)。"""
    z0 = BODY_TOP_Z  # 92.5 mm -> 公头下伸 12.0mm 至 Z=80.5mm (深度咬合内腔 10.4mm!)
    shell = B(-2.25, 2.25, -6.0, 6.0, z0 - 12.0, z0 + 0.1)
    shell -= B(0.1, 2.0, -5.6, 5.6, z0 - 12.2, z0 - 0.6)
    shell -= B(-2.4, -1.8, -4.0, -1.4, z0 - 8.5, z0 - 5.5)
    shell -= B(-2.4, -1.8, 1.4, 4.0, z0 - 8.5, z0 - 5.5)
    return shell


def ukey_dongle_button():
    """UKey 侧宽面实体确认键 & 状态指示灯。"""
    return cyl_x(-UKEY_BODY_X / 2 - 0.6, 0.0, BODY_TOP_Z + 22.0, 3.6, 0.7)


def single_slot_ukey_cover_test():
    """单槽全高快速试打验证件 (一次实测全隐藏嵌入式域能 USB-A + 真实两段 45° 燕尾轨 + 齐平捏合快拆弹片锁扣手感！)。"""
    x0, x1 = SIDE_W + SEAM_GAP, slot_cx(0) + PITCH / 2 + 6.5  # 46.2 .. 86.5 mm (完整含 X=78.0 燕尾与按压弹片扣!)
    cut_box = B(x0 - 1.0, x1, Y_CAM_WALL - 1.0, Y_BACK + 1.0, -1.0, BODY_TOP_Z + 1.0)
    return back_cover_v41() & cut_box


def tpu_foot_printable():
    """TPU 95A HF 专用 8mm 底部减震防滑脚垫 (打印 ×4，底面 Z=0 直接贴纹理 PEI 板 0 支撑！)：
    - 外径 Ø12.0mm × 外露高 8.00mm，顶部 Ø11.80 × 0.75mm 定位阶梯（对底板 Ø12.40 × 0.80mm 浅槽留 0.30mm 径向 + 0.05mm 胶层间隙）；
    - 底面中心设 Ø5.6mm 内凹环腔 + 45° 自闭圆锥顶（0° 悬垂），让 95A 脚垫呈 3.2mm 弹性橡胶环触地，抓地与 4010 风扇吸振更佳；
    - 顶面中心设 Ø5.0 × 0.45mm 储胶浅窝，滴 401/502 瞬干胶贴合不溢边！
    """
    body = cyl_z(0, 0, 0.0, 6.0, 8.00)
    body = chamfer([e for e in body.edges() if abs(e.center().Z) < 0.01], 0.40)
    boss = cyl_z(0, 0, 7.90, 5.90, 0.85)  # Z = 7.90 .. 8.75 (高出主体 0.75mm 嵌入底板 0.80mm 槽)
    boss = chamfer([e for e in boss.edges() if abs(e.center().Z - 8.75) < 0.01], 0.35)
    f = body + boss
    # 底面 45° 内凹缓冲环腔 (R=2.8mm -> 0.05mm，斜角 44.5°，100% 零支撑!)
    f -= cyl_z(0, 0, -0.10, 2.80, 0.70)
    f -= cone_z(0, 0, 0.55, 2.80, 0.05, 2.80)
    # 顶面 Ø5.0mm 储胶浅窝
    f -= cyl_z(0, 0, 8.30, 2.50, 0.55)
    return f


def tpu_plunger_pad_printable():
    """TPU 95A HF 专用顶针微气室缓冲触头 (打印 ×6，建议同盘打 6~8 颗保冷却；Z=0 粘接底面贴床 0 支撑！)：
    - 外径 Ø4.80 × 总长 2.45mm：粘入顶针前端 Ø5.10 × 1.00mm 嵌槽（留 0.15mm 径向 + 0.05mm 胶层余量，外露 1.50mm，0° 待机退入槽壁 0.15mm 绝不刮机）；
    - 粘接底面中心设 Ø2.0mm 盲孔 + 45° 自闭圆锥微气室（顶部留 0.55mm 弹性膜、侧壁 1.40mm 恰好 3 圈 0.4mm 喷嘴壁厚），
      把 Shore 95A 柔化为类似 70A 硅胶的柔和按键触感，保护 WiFi 3 Pro 电源键且 100% 零支撑！
    """
    p = cyl_z(0, 0, 0.0, 2.40, 2.45)
    # 底部 0.25mm 防象脚倒角（保证轻松落入 Ø5.10mm 顶针嵌槽）；顶部 0.40mm 45° 倒角（按压顺滑绝不挂导套）
    p = chamfer([e for e in p.edges() if abs(e.center().Z) < 0.01], 0.25)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - 2.45) < 0.01], 0.40)
    # 底部封闭微气室 (粘入顶针后形成弹性缓冲腔，44.4° 内锥 0 支撑)
    p -= cyl_z(0, 0, -0.05, 1.00, 0.95)
    p -= cone_z(0, 0, 0.88, 1.00, 0.02, 1.02)
    return p
