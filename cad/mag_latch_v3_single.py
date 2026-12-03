"""单槽 240W 磁吸法向退磁 + 钢滚钢自锁 + 侧向双弹簧防脱滑块测试套件 (mag_latch_v3.1)
输出目录: cad/single-slot-mag-latch-v3/

v3.1 两大核心升级（响应实购五金极致归一 + 完整测试厚薄双机型兼容性）:
  1) 【跷跷板转轴彻底取消 M3×35 螺丝/螺母 & 未来 6 槽 Ø3×205 长轴 -> 5 根全统一 Ø3×25mm 不锈钢销!】
     • 壳体内腔底部左右内置双 U 型前插轴座 (Y=-13.5, Z=11.2)，从前方直接平推装入 Ø3×25 钢销 + 双 MR63ZZ；
     • 可拆前板 (02_front_plate) 内侧自带双竖直止退锁指 (外立面贴床打印 0 支撑!)，合盖即 6 向锁死 Ø3×25 钢销！
     • 该模块化结构 100% 适用于未来 6 槽整机，每槽独立前拆维护，彻底告别难买的 205mm 长轴！
  2) 【1:1 完整集成 v6 左侧 (-X) 45° 燕尾双弹簧防脱滑块 (08_clamp_slider + 09_clamp_bottom_cap)】:
     • 完整复现 v6 槽位实尺寸 (SLOT_HALF_NEG_MID=10.10mm)，搭配大弧度 R32.4mm 导引面 + 双轻压簧，
       一槽通吃 华为随行 WiFi 3 Pro (18.28mm) 与 WiFi 3 / WiFi 3 New (14.0~16.2mm)，
       把不同厚度机型全部稳压贴齐右侧 (+X) 基准壁，确保 Type-C 磁吸子头精确对准 X=0 中心！
     • 底部配 2.4mm 纯平齐平快拆盖板 (09_clamp_bottom_cap，2×M3×8 沉头)，3 秒装入滑块与双弹簧！
  3) 【保留全部 v3 物理闭环升级】:
     • Ø6×3mm 磁吸 0° 硬限位 + MR63ZZ 钢滚钢自锁（稳托 150g 弹出 +11.55mm 不回落，插入单指轻按即吸死）；
     • 蓝滑块 11.55mm 加长双导套 + 1.76mm 封闭后壁（L/B=0.85 彻底防卡滞）；
     • 左侧 45° 免支撑钢滚钢自锁观察窗 + 全部 11 个 STL 100% watertight 封闭流形校验！
"""
import math
from pathlib import Path
import numpy as np
import trimesh
from build123d import *  # noqa: F401, F403

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "single-slot-mag-latch-v3"
OUT_CNC = OUT / "cnc_pom"
OUT.mkdir(parents=True, exist_ok=True)
OUT_CNC.mkdir(parents=True, exist_ok=True)

# ======================== 1. 主尺寸与公差参数 (1:1 对齐 v6 实机参数) ========================
DEV_L = 100.12
DEV_W = 58.34
DEV_T = 18.28                      # WiFi 3 Pro 厚度
DEV_WIFI3_THIN_T = 14.00           # WiFi 3 薄款厚度
DEV_CORNER_R = 11.0
PLUG_X_OFF = 3.32
SLOT_CX = -PLUG_X_OFF              # -3.32 mm (Type-C 与退磁机构精确共轴于 X=0)
CLR_Y = 0.40
SLOT_Y = DEV_W + 2 * CLR_Y         # 59.14 mm
SLOT_HALF_POS_MID = 9.65           # +X 正面基准壁紧贴
SLOT_HALF_POS_END = 9.00
SLOT_HALF_NEG_MID = 10.10          # -X 背面侧 1:1 对齐 v6，配合左侧双弹簧防脱滑块!
SLOT_HALF_NEG_END = 9.20

# 高度体系 (1:1 对齐 v6: SLOT_FLOOR_Z=12.0, SLOT_TOP_Z=104.0)
BASE_FLOOR_T = 2.4
SLOT_FLOOR_Z = 12.0
SLOT_TOP_Z = 104.0
PLUG_Z = SLOT_FLOOR_Z + 50.2       # 62.2 mm

# 240W 竖弯磁吸转接头与子头实测尺寸
MAG_TIP_OUT = 3.9
MAG_NEST_DEPTH = 1.1
ADP_Y_MATED_BACK = -(MAG_TIP_OUT - MAG_NEST_DEPTH)  # -2.8 mm
ADP_W = 11.5
ADP_H = 20.6
ADP_T = 6.5
ADP_TOP_OFF = 7.4
ADP_Z1 = PLUG_Z + ADP_TOP_OFF      # 69.6 mm
ADP_Z0 = ADP_Z1 - ADP_H            # 49.0 mm (16mm Type-C 公头下沿 Z=33.0mm)
RETRACT_DIST = 5.80                # 法向退让 5.8mm -> 距 3.9mm 磁吸子头拉开 4.7mm 净空!

# 外壳边界:
# • 前机械舱 (Y=-29..0): X=-17.5..+17.5 (35.0mm 宽, 内腔 X=±13.3 1:1 对齐 v6!)
# • 后设备槽+侧滑块区 (Y=0..64): 左侧外扩至 X=-25.6 完整包覆 45° 燕尾双弹簧防脱滑块腔 (左外墙实厚 3.08mm)!
BOX_X0 = -17.5
BOX_X0_REAR = -25.6
BOX_X1 = +17.5
CAV_HALF_X = 13.3
CAV_X0 = -CAV_HALF_X
CAV_X1 = +CAV_HALF_X
Y_FRONT = -29.0
Y_FRONT_INNER = -25.0
Y_FRONT_WALL = -4.8
Y_SLOT_FRONT = 0.0
Y_SLOT_BACK = SLOT_Y               # 59.14 mm
Y_BACK = 64.0

# 左侧 (-X) 45° 燕尾双弹簧防脱滑块参数 (1:1 沿用 v5.3/v6 实测参数, Z 同步抬升适配 SLOT_FLOOR_Z=12.0!)
CLAMP_Y_CENTER = 30.0
CLAMP_WIN_HALF_Y = 7.80            # 槽壁开口宽 15.6mm (Y=22.2..37.8)
CLAMP_DT_FLARE = 3.20              # 45° 燕尾单边展开 3.2mm (Y=19.0..41.0)
CLAMP_SLIDER_CLR = 0.40
CLAMP_NOSE_X_NOM = 4.40            # 空槽鼻端位于 SLOT_CX - 4.40 = -7.72 (距 +X 基准壁净宽 13.54mm -> 稳夹 14.0..18.5mm!)
CLAMP_DT_X0 = 10.20                # 45° 燕尾前止位面 & 弹簧杯底面
CLAMP_DT_X1 = CLAMP_DT_X0 + CLAMP_DT_FLARE  # 13.40 mm
CLAMP_PKT_X1 = 19.20               # 弹簧背壁位于 SLOT_CX - 19.20 = -22.52 mm (距左外墙 -25.6 留 3.08mm 实壁!)
CLAMP_Z_SHIFT = 11.70              # 1:1 对齐 v6 抬升量!
CLAMP_Z_BOT = BASE_FLOOR_T + 0.20  # 2.60 mm (直接坐落于齐平底盖板 09 之上!)
CLAMP_Z_TOP = 64.50 + CLAMP_Z_SHIFT        # 76.20 mm (高出 Type-C 62.2mm 足足 14mm!)
CLAMP_PKT_Z_TOP = 65.00 + CLAMP_Z_SHIFT    # 76.70 mm (45° 自支撑封顶止于 87.1 < 104.0mm!)
CLAMP_SPRING_ZS = (26.0 + CLAMP_Z_SHIFT, 52.0 + CLAMP_Z_SHIFT)  # (37.7, 63.7 mm)
CLAMP_SPRING_CUP_R = 4.35          # Ø8.7mm 通用弹簧窝 (首选 0.4×8×10, 亦兼容 0.4/0.5×6×10!)
CLAMP_SPRING_PIN_R = 2.15          # Ø4.3mm 防弯导向短柱 (通吃 Ø8mm 与 Ø6mm 内径压簧!)
# 滑块底部齐平快拆盖板 (09_clamp_bottom_cap) 参数:
CAP_X0 = -24.4
CAP_X1 = -8.6                      # 宽 15.8mm 完整托住滑块与燕尾腔
CAP_Y0 = 10.5
CAP_Y1 = 49.5                      # 长 39.0mm, 前后各配 1 颗 M3×8 沉头螺丝 (避开 Y=19..41 滑块腔!)
CAP_SCREWS = ((-16.5, 14.5), (-16.5, 45.5))

# 顶面 1:1 HL12C Ø12mm 绿灯按钮孔
HL12C_Y = -16.5
HL12C_HOLE_R = 6.15

# 双 Ø3×25mm 钢导杆 + 中央 Ø8.7mm 通用压簧窝
ROD_X = 7.2
ROD_Z = 75.0
ROD_R = 1.50
ROD_BORE_R = 1.68
ROD_SOCK_R = 1.56
SPRING_Z = 75.0
SPRING_BORE_R = 4.35

# 蓝滑块 (03_mag_carriage): 11.55mm 加长双导套 + 1.76mm 封闭滚轮后壁 -> L/B=0.85!
CAR_X = 9.2
CAR_Y_REAR = -12.8
CAR_SLEEVE_Y_REAR = -16.6
CAR_SLEEVE_X_IN = 4.8
CAR_Y_FRONT = -1.6
CAR_Z0 = 48.5
CAR_Z1 = 80.2
CAM_PIN_Y0 = -11.3
CAM_PIN_Z = 65.2
BEARING_OD = 6.0
BEARING_R = 3.0
BEARING_W = 2.5

# 靛紫三件套斜槽压柄架 + v3 磁吸硬限位钢滚钢自锁 C 钩跷跷板:
KEY_LOCK_DZ = -9.50
CAM_SLOPE = RETRACT_DIST / (-KEY_LOCK_DZ)  # 0.610526 (31.41°)

SEESAW_PIV_Y = -13.5
SEESAW_PIV_Z = 11.2
SEESAW_DOWN_DEG = -25.0
SEESAW_DOWN_RAD = math.radians(SEESAW_DOWN_DEG)

# 锁止滚轮 (MR63ZZ, R=3.0) 位于转轴右侧 +0.5mm -> 纯钢滚钢物理自锁!
LOCK_ROLL_Y = -13.0
LOCK_ROLL_Z_LOCK = 23.0
LOCK_ROLL_Z0 = LOCK_ROLL_Z_LOCK - KEY_LOCK_DZ  # 32.50 mm
WEAR_PIN_R = 1.50
LOCK_D = BEARING_R + WEAR_PIN_R   # 4.50 mm

WEAR_PIN_WY0 = LOCK_ROLL_Y        # -13.00 mm
WEAR_PIN_WZ0 = LOCK_ROLL_Z_LOCK + LOCK_D + 0.08  # 27.58 mm
WEAR_PIN_LY = WEAR_PIN_WY0 - SEESAW_PIV_Y        # +0.50 mm
WEAR_PIN_LZ = WEAR_PIN_WZ0 - SEESAW_PIV_Z        # +16.38 mm

# 前压鼻 + Ø6×3mm 磁吸硬限位台 (项目通用 Ø6×3 强磁!)
NOSE_FOOT_LY = -5.8
NOSE_MAG_LY = -8.0
NOSE_MAG_Y = SEESAW_PIV_Y + NOSE_MAG_LY          # -21.50 mm
NOSE_LZ_TOP = 2.8
NOSE_MAG_TOP = 2.0                # 鼻高 4.8mm -> 3.05mm 磁铁上方实壁高达 1.75mm!
NOSE_LZ_BOT = -2.8                # 0° 鼻底 Z=8.4 -> 壳体限位台 Z=2.4..8.4 (高 6.0mm)
STOP_SHELF_Z = SEESAW_PIV_Z + NOSE_LZ_BOT        # 8.40 mm
MAG_DETENT_R = 3.12
MAG_DETENT_DEPTH = 3.05

NOSE_Z_0 = SEESAW_PIV_Z + NOSE_LZ_TOP            # 14.00 mm
NOSE_Z_DN = SEESAW_PIV_Z + (-6.5) * math.sin(SEESAW_DOWN_RAD) + NOSE_LZ_TOP * math.cos(SEESAW_DOWN_RAD)
FOOT_STROKE = NOSE_Z_DN - NOSE_Z_0               # 2.48 mm
KEY_MAX_DZ = KEY_LOCK_DZ - FOOT_STROKE - 0.18    # -12.16 mm
FOOT_Z0 = NOSE_Z_0 - KEY_MAX_DZ                  # 26.16 mm

# 后端 Wi-Fi 托面 (world Y=11.8..15.2 -> local y=25.3..28.7, 位于 R11 平底区!)
PAD_LY0, PAD_LY1 = 25.3, 28.7
PAD_LY_MID = 27.0
PAD_LZ_TOP = (SLOT_FLOOR_Z - 0.30 - SEESAW_PIV_Z - PAD_LY0 * math.sin(SEESAW_DOWN_RAD)) / math.cos(SEESAW_DOWN_RAD)
EJECT_LIFT_0 = (SEESAW_PIV_Z + PAD_LZ_TOP) - SLOT_FLOOR_Z

# 04a / 04b 斜槽滑板 (3.4mm 纯平, 1:1 对齐 v6 宽度!)
PLATE_X0 = 9.6
PLATE_X1 = 13.0
PLATE_Y0 = -24.75
PLATE_Y1 = -5.05
PLATE_Z0 = 29.0
PLATE_Z1 = 83.8
SLOT_R = BEARING_R + 0.22

# 04c 中心压块 (高位横梁 Z=42.4..47.8)
BAR_HALF_X = 9.52
BAR_Y0 = PLATE_Y0
BAR_Y1 = -20.2
BAR_Z0 = 42.4
BAR_Z1 = 47.8
CROSS_BOLT_Y = -22.5
CROSS_BOLT_Z = 45.1
CLEVIS_INNER_X = 5.3
CLEVIS_Y0 = -20.4
CLEVIS_Y1 = -9.8
CLEVIS_Z0 = PLATE_Z0
TANG_HALF_X = 6.6
TANG_Y0 = -39.5
TANG_Z0 = 42.4
TANG_Z1 = BAR_Z1
FOOT_X_HALF = 4.0
FOOT_Y0 = -20.4
FOOT_Y1 = -18.2

SEESAW_HALF_X = 4.4

# 【v3.1 新】Ø3×25mm 前插式跷跷板转轴座 & 前板双锁指参数 (彻底取消 M3×35 螺丝与 205mm 长轴!):
# 左右轴座位于 X=±5.3..±13.3, Y=-16.5..-9.5, Z=2.4..15.2 (低于压柄下极限 16.84 留 1.64mm!)
# U 型前插槽开于 Z=11.2 ± 1.56 (Z=9.64..12.76), 底部螺柱压低至 Z≤9.10 -> Ø3×25 钢销从前方平推直入!
# 前板内侧双锁指 (X=±5.6..±9.2, Y=-25.0..-15.10, Z=9.80..12.60) 合盖直插槽口锁死钢销!
PIV_PED_INNER_X = 5.3
PIV_PED_Y0 = -16.5
PIV_PED_Y1 = -9.5
PIV_PED_Z1 = 15.2
PIV_SLOT_R = 1.56                  # Ø3.12mm 顺滑 U 槽容 Ø3×25mm 钢销!
FINGER_X0 = 5.6
FINGER_X1 = 9.2
FINGER_Y1 = SEESAW_PIV_Y - 1.60    # -15.10 mm (距 Ø3 钢销前缘 -15.00 留 0.10mm 精确锁止隙!)
FINGER_Z0 = SEESAW_PIV_Z - 1.40    #  9.80 mm (高出底螺柱 9.10 留 0.70mm!)
FINGER_Z1 = SEESAW_PIV_Z + 1.40    # 12.60 mm (距压柄下极限 16.84 留 4.24mm!)

# 标准五金孔公差 (Bambu X2D PETG 实测标定)
M3_CLEAR_R = 1.70
M3_HEAD_R = 3.20
M3_INSERT_R = 2.10                 # M3×5×4 / M3×5×4.5 热熔螺母预留孔 (Ø4.2mm)
PIN3_PRESS_R = 1.54                # Ø3.08mm 轻压配
PIN3_SLIP_R = 1.58                 # Ø3.16mm 顺滑插销孔
BEARING_SEAT_R = 3.06              # Ø6.12mm MR63ZZ 轻压配轴承窝
CHAMFER_BED = 0.40

# 前板四角沉头 M3×8 螺丝位 (底螺柱压低至 Z=5.8, 凸台顶 Z=9.1 < 钢销下缘 9.7, 彻底让开 Ø3×25 前插通道!)
FRONT_SCREWS = ((-13.8, 5.8), (13.8, 5.8), (-13.8, 95.5), (13.8, 95.5))


# ======================== 2. 几何辅助函数 ========================
def B(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(x0, y, z, r, length):
    return Pos(x0 + length / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, length)


def cyl_y(x, y0, z, r, length):
    return Pos(x, y0 + length / 2, z) * Rot(-90, 0, 0) * Cylinder(r, length)


def cyl_z(x, y, z0, r, length):
    return Pos(x, y, z0 + length / 2) * Cylinder(r, length)


def cone_x(x0, y, z, r_left, r_right, length):
    return Pos(x0 + length / 2, y, z) * Rot(0, 90, 0) * Cone(r_left, r_right, length)


def cone_y(x, y0, z, r_front, r_back, length):
    return Pos(x, y0 + length / 2, z) * Rot(-90, 0, 0) * Cone(r_front, r_back, length)


def cone_z(x, y, z0, r_bot, r_top, length):
    return Pos(x, y, z0 + length / 2) * Cone(r_bot, r_top, length)


def extrude_x(x0, x1, pts_yz):
    face = Plane.YZ.offset(x0) * Polygon(*pts_yz, align=None)
    return extrude(face, amount=x1 - x0, dir=(1, 0, 0))


def extrude_y(y0, y1, pts_xz):
    face = Plane.XZ.offset(-y0) * Polygon(*pts_xz, align=None)
    return extrude(face, amount=y1 - y0, dir=(0, 1, 0))


def stadium_yz(y0, z0, y1, z1, r, x0, x1):
    dy, dz = y1 - y0, z1 - z0
    L = math.hypot(dy, dz)
    ny, nz = -dz / L, dy / L
    a0 = math.atan2(nz, ny)
    pts = []
    n_arc = 14
    for i in range(n_arc + 1):
        a = a0 + math.pi * (i / n_arc)
        pts.append((y0 + r * math.cos(a), z0 + r * math.sin(a)))
    for i in range(n_arc + 1):
        a = a0 + math.pi + math.pi * (i / n_arc)
        pts.append((y1 + r * math.cos(a), z1 + r * math.sin(a)))
    return extrude_x(x0, x1, pts)


def teardrop_y(x, y0, z, r, length, apex_dir=-1):
    pts = []
    if apex_dir < 0:
        for deg in range(-45, 226, 15):
            a = math.radians(deg)
            pts.append((x + r * math.cos(a), z + r * math.sin(a)))
        pts.append((x, z - r * math.sqrt(2.0)))
    else:
        for deg in range(135, 406, 15):
            a = math.radians(deg)
            pts.append((x + r * math.cos(a), z + r * math.sin(a)))
        pts.append((x, z + r * math.sqrt(2.0)))
    return extrude_y(y0, y0 + length, pts)


def teardrop_z_xapex(cx, cy, z0, r, length):
    pts = []
    for deg in range(45, 316, 15):
        a = math.radians(deg)
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    pts.append((cx + r * math.sqrt(2.0), cy))
    face = Plane.XY.offset(z0) * Polygon(*pts, align=None)
    return extrude(face, amount=length, dir=(0, 0, 1))


def asym_slot_profile(cx, y0, y1, pos_mid, pos_end, neg_mid, neg_end, corner_r=3.0):
    ym = (y0 + y1) / 2.0
    hy = (y1 - y0) / 2.0
    pts = []
    steps = 20
    for k in range(steps + 1):
        y = (y0 + corner_r) + (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = pos_end + (pos_mid - pos_end) * (1.0 - u * u)
        pts.append((cx + rx, y))
    rx_p = pos_end + (pos_mid - pos_end) * (1.0 - ((hy - corner_r) / hy) ** 2)
    rx_n = neg_end + (neg_mid - neg_end) * (1.0 - ((hy - corner_r) / hy) ** 2)
    for deg in range(15, 91, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_p - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    for deg in range(90, 181, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_n - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    for k in range(steps + 1):
        y = (y1 - corner_r) - (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = neg_end + (neg_mid - neg_end) * (1.0 - u * u)
        pts.append((cx - rx, y))
    for deg in range(195, 271, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_n - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    for deg in range(270, 355, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_p - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    return Polygon(*pts, align=None)


def _slot_clamp_pocket_v3(c: float):
    """左侧 (-X) 0 支撑 45° 燕尾防脱滑块腔 (1:1 对齐 v6 高度: Z=-0.5..76.7 + 45° 封顶至 87.1 < 104.0!)."""
    yc = CLAMP_Y_CENTER
    hw = CLAMP_WIN_HALF_Y
    hd = hw + CLAMP_DT_FLARE
    x_pass = c - 3.8
    x0 = c - CLAMP_DT_X0
    x1 = c - CLAMP_DT_X1
    x2 = c - CLAMP_PKT_X1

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
    # 槽底 Z=-0.5..12.5 滑块鼻端穿入缺口 (方便从底面 3 秒滑入!)
    pkt += B(c - 10.4, x_pass, yc - hw, yc + hw, -0.5, SLOT_FLOOR_Z + 0.5)

    # 顶部严格 45° 自支撑封顶斜棚 (Z=76.7..87.1, 零支撑!)
    roof_h = (c - 8.8) - x2  # 10.4 mm
    pkt += extrude_y(yc - hd, yc + hd, [
        (x2, CLAMP_PKT_Z_TOP - 0.1),
        (c - 8.8, CLAMP_PKT_Z_TOP - 0.1),
        (c - 8.8, CLAMP_PKT_Z_TOP + roof_h),
    ])
    return pkt


# ======================== 3. 核心可打印零件建模 ========================
def part_01_test_housing():
    """01_test_housing.stl: 单槽全功能验证壳 (含路线 A 退磁舱 + Ø3×25 前插轴座 + 左侧 45° 燕尾双弹簧滑块腔!)."""
    # 阶梯一体外轮廓: 前机械舱保持 X=-17.5..+17.5 (35mm 宽); 后设备区左侧外扩至 -25.6 包裹双弹簧滑块腔, Y=0 处 45° 过渡!
    outline_xy = [
        (BOX_X0, Y_FRONT_INNER),
        (BOX_X1, Y_FRONT_INNER),
        (BOX_X1, Y_BACK),
        (BOX_X0_REAR, Y_BACK),
        (BOX_X0_REAR, 8.1),
        (BOX_X0, 0.0),
    ]
    body = extrude(Polygon(*outline_xy, align=None), amount=SLOT_TOP_Z, dir=(0, 0, 1))
    # 后外竖棱 45° 倒角 + 底边防象脚倒角
    outer_z = [e for e in body.edges().filter_by(Axis.Z) if e.center().Y > Y_BACK - 0.5]
    body = chamfer(outer_z, 2.0)
    top_e = [e for e in body.edges() if abs(e.center().Z - SLOT_TOP_Z) < 0.02 and e.center().Y > Y_FRONT_INNER + 0.2]
    body = chamfer(top_e, 1.0)
    bot_e = [e for e in body.edges() if abs(e.center().Z) < 0.02]
    body = chamfer(bot_e, CHAMFER_BED)

    # 1) 华为随行 WiFi 3 Pro & WiFi 3 实尺寸兼容设备槽 (Z=12.0..104.0, X=-3.32) + 顶口 45° 喇叭口
    slot_prof = asym_slot_profile(
        SLOT_CX, Y_SLOT_FRONT, Y_SLOT_BACK,
        SLOT_HALF_POS_MID, SLOT_HALF_POS_END,
        SLOT_HALF_NEG_MID, SLOT_HALF_NEG_END,
        corner_r=3.0,
    )
    body -= Pos(0, 0, SLOT_FLOOR_Z) * extrude(slot_prof, amount=SLOT_TOP_Z + 2.0 - SLOT_FLOOR_Z, dir=(0, 0, 1))
    f_bot = Pos(0, 0, SLOT_TOP_Z - 1.4) * slot_prof
    f_top = Pos(0, 0, SLOT_TOP_Z + 0.2) * asym_slot_profile(
        SLOT_CX, Y_SLOT_FRONT - 1.5, Y_SLOT_BACK + 1.5,
        SLOT_HALF_POS_MID + 1.5, SLOT_HALF_POS_END + 1.5,
        SLOT_HALF_NEG_MID + 1.5, SLOT_HALF_NEG_END + 1.5,
        corner_r=4.5,
    )
    body -= loft([f_bot, f_top], ruled=True)

    # 1b) 【v3.1 新增】左侧 (-X) 45° 燕尾双弹簧防脱滑块腔 (1:1 对齐 v6!) + 底部 2.4mm 齐平快拆盖板嵌台 & 2 颗 M3 热熔螺母孔
    body -= _slot_clamp_pocket_v3(SLOT_CX)
    body -= B(CAP_X0 - 0.25, CAP_X1 + 0.25, CAP_Y0 - 0.25, CAP_Y1 + 0.25, -0.5, BASE_FLOOR_T)
    for cx_s, cy_s in CAP_SCREWS:
        body -= cyl_z(cx_s, cy_s, BASE_FLOOR_T - 0.3, M3_INSERT_R, 6.2)
        body -= cone_z(cx_s, cy_s, BASE_FLOOR_T - 0.1, M3_INSERT_R + 0.4, M3_INSERT_R, 0.5)

    # 2) 前壁磁吸子头垂直贯通滑槽 (宽 8.2mm, Z=54.5..104.0)
    body -= B(-4.1, 4.1, Y_FRONT_WALL - 0.8, 1.0, PLUG_Z - 7.7, SLOT_TOP_Z + 2.0)
    body -= Pos(0, 0.0, SLOT_TOP_Z) * Rot(45, 0, 0) * Box(8.2, 2.4, 2.4)

    # 3) 前机械舱内腔 (1:1 对齐 v6 宽度 X=-13.3..+13.3, Y=-25.5..-4.8, Z=2.4..100.8)
    body -= B(CAV_X0, CAV_X1, Y_FRONT_INNER - 0.5, Y_FRONT_WALL, BASE_FLOOR_T, SLOT_TOP_Z - 3.2)

    # 3a) 四角 M3 热熔螺母加强凸台 (底凸台顶面压低至 Z=9.10, 完整让开 Z=9.7..12.7 的 Ø3×25 转轴前插通道!)
    for sgn in (-1, 1):
        bx0, bx1 = (10.0, CAV_X1 + 0.5) if sgn > 0 else (CAV_X0 - 0.5, -10.0)
        body += B(bx0, bx1, Y_FRONT_INNER, -18.5, BASE_FLOOR_T - 0.2, 9.10)
        body += B(bx0, bx1, Y_FRONT_INNER, -18.5, 91.0, SLOT_TOP_Z - 3.0)
        p_in = 10.0 if sgn > 0 else -10.0
        p_wall = CAV_X1 + 0.5 if sgn > 0 else CAV_X0 - 0.5
        body += extrude_y(Y_FRONT_INNER, -18.5, [(p_wall, 87.7), (p_wall, 91.1), (p_in, 91.1)])

    # 3b) 0° 磁吸硬限位台 (Z=2.4..8.35, 居中 X=±4.6, Y=-25.0..-18.1 -> 顶面内嵌 1 颗 Ø6×3mm 强磁铁!)
    body += B(-4.6, 4.6, Y_FRONT_INNER, -18.1, BASE_FLOOR_T - 0.2, STOP_SHELF_Z - 0.05)
    body -= cyl_z(0.0, NOSE_MAG_Y, STOP_SHELF_Z - 0.05 - MAG_DETENT_DEPTH, MAG_DETENT_R, MAG_DETENT_DEPTH + 0.5)

    # 3c) 【v3.1 核心升级】左右前插式 Ø3×25mm 跷跷板转轴座 (X=±5.3..±13.3, Y=-16.5..-9.5, Z=2.4..15.2)!
    # 彻底替代 M3×35 螺丝与 6 槽 205mm 长轴! U 槽开于 Z=11.2±1.56, 上唇带 45° 导入坡减少悬垂, 合上前板即 6 向锁死!
    for sgn in (-1, 1):
        px0, px1 = (PIV_PED_INNER_X, CAV_X1 + 0.4) if sgn > 0 else (CAV_X0 - 0.4, -PIV_PED_INNER_X)
        body += B(px0, px1, PIV_PED_Y0, PIV_PED_Y1, BASE_FLOOR_T - 0.2, PIV_PED_Z1)
        # 前插水平 U 型轴槽 (圆弧后端坐落于 Y=-13.5, Z=11.2, 前端敞开至 Y=-16.5!)
        body -= stadium_yz(PIV_PED_Y0 - 1.5, SEESAW_PIV_Z, SEESAW_PIV_Y, SEESAW_PIV_Z, PIV_SLOT_R, px0 - 0.3, px1 + 0.3)
        # U 槽顶部前口 45° 微导角 (方便平推装入钢销 + 缩减打印悬垂跨度!)
        cham_yz = [
            (PIV_PED_Y0 - 0.5, SEESAW_PIV_Z + PIV_SLOT_R - 0.05),
            (PIV_PED_Y0 + 1.2, SEESAW_PIV_Z + PIV_SLOT_R - 0.05),
            (PIV_PED_Y0 - 0.5, SEESAW_PIV_Z + PIV_SLOT_R + 1.65),
        ]
        body -= extrude_x(px0 - 0.3, px1 + 0.3, cham_yz)

    # 4) 滑车前端进出窗 (45° 顶部斜坡退回 Y=-4.8 避开 Z=75.0 导杆盲孔)
    win_pts = [
        (Y_FRONT_WALL - 0.5, 48.0),
        (-1.2, 48.0),
        (-1.2, 70.5),
        (Y_FRONT_WALL - 0.5, 74.1),
    ]
    body -= extrude_x(-9.55, 9.55, win_pts)

    # 5) 底部 C 钩跷跷板穿槽通道 (宽 10.6mm, Y=-5.5..+21.5, Z=2.4..30.0)
    body -= B(-5.3, 5.3, Y_FRONT_WALL - 0.6, 21.5, BASE_FLOOR_T, 30.0)

    # 6) 右侧壁充电硅胶线出线窗 (45° 尖顶 0 支撑, Y=-9.0..-4.8)
    cable_pts = [
        (-9.0, 2.6),
        (-4.8, 2.6),
        (-4.8, 11.5),
        (-6.9, 13.6),
        (-9.0, 11.5),
    ]
    body -= extrude_x(CAV_X1 - 0.3, BOX_X1 + 0.5, cable_pts)

    # 6b) 左侧壁钢滚钢自锁观察窗 (Y=-20.5..-10.0, Z=17.5..28.5 + 45° 尖顶 0 支撑!)
    peek_pts = [
        (-20.5, 17.5),
        (-10.0, 17.5),
        (-10.0, 26.0),
        (-15.25, 31.25),
        (-20.5, 26.0),
    ]
    body -= extrude_x(BOX_X0 - 0.5, CAV_X0 + 0.3, peek_pts)

    # 7) 双 Ø3×25mm 钢导杆后盲孔 (X=±7.2, Z=75.0)
    for sgn in (-1, 1):
        body -= cyl_y(sgn * ROD_X, Y_FRONT_WALL - 0.3, ROD_Z, ROD_SOCK_R, 3.3)

    # 8) 顶面 1:1 HL12C Ø12.3mm 绿灯按钮安装孔
    body -= cyl_z(0.0, HL12C_Y, SLOT_TOP_Z - 4.0, HL12C_HOLE_R, 5.2)
    body -= cone_z(0.0, HL12C_Y, SLOT_TOP_Z - 0.5, HL12C_HOLE_R, HL12C_HOLE_R + 0.5, 0.6)

    # 9) 前板四角 M3×5×4.5 热熔螺母盲孔
    for sx, sz in FRONT_SCREWS:
        body -= cyl_y(sx, Y_FRONT_INNER - 0.3, sz, M3_INSERT_R, 6.2)
        body -= cone_y(sx, Y_FRONT_INNER - 0.1, sz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)

    return body


def part_02_front_plate():
    """02_front_plate.stl: 4mm 纯平可拆前压板 (外表面 Y=-29 贴床 0 支撑! 内带双 Ø3×25 跷跷板转轴锁指!)."""
    p = B(BOX_X0, BOX_X1, Y_FRONT, Y_FRONT_INNER, 0.0, SLOT_TOP_Z)
    p = chamfer([e for e in p.edges() if abs(e.center().Y - Y_FRONT) < 0.02], CHAMFER_BED)

    # 1) 前下压柄竖直导向槽 (Z=29.0..49.2)
    slot_cut = B(-TANG_HALF_X - 0.5, TANG_HALF_X + 0.5, Y_FRONT - 0.5, Y_FRONT_INNER + 0.5, 29.0, 49.2)
    slot_cut = fillet(slot_cut.edges().filter_by(Axis.Y), 1.2)
    p -= slot_cut

    # 2) 双 Ø3×25mm 钢导杆前盲孔 (深 2.2mm)
    for sgn in (-1, 1):
        p -= cyl_y(sgn * ROD_X, Y_FRONT_INNER - 2.2, ROD_Z, ROD_SOCK_R, 2.5)

    # 3) 中央 Ø8.7mm 通用压簧定位沉孔 + Ø4.0 防弯导向短柱
    p -= cyl_y(0.0, Y_FRONT_INNER - 2.0, SPRING_Z, SPRING_BORE_R, 2.4)
    pin = cyl_y(0.0, Y_FRONT_INNER - 2.0, SPRING_Z, 2.0, 4.8)
    pin = chamfer([e for e in pin.edges() if abs(e.center().Y - (Y_FRONT_INNER + 2.8)) < 0.05], 0.5)
    p += pin

    # 4) 【v3.1 新增】双竖直 Ø3×25 跷跷板转轴止退锁指 (外立面贴床打印时垂直向上生长, 0.0mm² 悬垂!)
    # 合盖即直插 U 槽前端顶紧 Ø3×25 钢销 (留 0.10mm 精确锁止隙), 6 槽整机同款!
    for sgn in (-1, 1):
        fx0, fx1 = (FINGER_X0, FINGER_X1) if sgn > 0 else (-FINGER_X1, -FINGER_X0)
        finger = B(fx0, fx1, Y_FRONT_INNER - 0.2, FINGER_Y1, FINGER_Z0, FINGER_Z1)
        finger = chamfer([e for e in finger.edges() if abs(e.center().Y - FINGER_Y1) < 0.02], 0.5)
        p += finger

    # 5) 四角 M3×8 90° 平头沉头螺丝过孔
    for sx, sz in FRONT_SCREWS:
        p -= cyl_y(sx, Y_FRONT - 0.5, sz, M3_CLEAR_R, 5.5)
        p -= cone_y(sx, Y_FRONT - 0.05, sz, M3_HEAD_R, M3_CLEAR_R, 1.55)

    return p


def part_03_mag_carriage():
    """03_mag_carriage.stl: v3 防卡死加长双导套蓝滑块 (顶面 Z=80.2 倒扣贴床 0 支撑, L/B=0.85!)."""
    prof_yz = [
        (CAR_Y_REAR, CAR_Z0),
        (CAR_Y_FRONT, CAR_Z0),
        (CAR_Y_FRONT, 70.4),
        (-5.05, 73.85),
        (-5.05, CAR_Z1),
        (CAR_Y_REAR, CAR_Z1),
    ]
    c = extrude_x(-CAR_X, CAR_X, prof_yz)

    # 左右双 Ø3 导杆加长套 (11.55mm) + 1.76mm 封闭滚轮轴后壁 (45° 过渡 0 悬垂!)
    sleeve_yz = [
        (CAR_SLEEVE_Y_REAR, 73.0),
        (-14.6, 71.0),
        (-14.6, 62.6),
        (CAR_Y_REAR + 0.5, 60.3),
        (CAR_Y_REAR + 0.5, CAR_Z1),
        (CAR_SLEEVE_Y_REAR, CAR_Z1),
    ]
    c += extrude_x(-CAR_X, -CAR_SLEEVE_X_IN, sleeve_yz)
    c += extrude_x(CAR_SLEEVE_X_IN, CAR_X, sleeve_yz)

    c = chamfer([e for e in c.edges() if abs(e.center().Z - CAR_Z1) < 0.02], CHAMFER_BED)

    adp_hx = ADP_W / 2 + 0.30
    c -= B(-adp_hx, adp_hx, CAR_Y_REAR - 0.5, ADP_Y_MATED_BACK, ADP_Z0 - 0.30, ADP_Z1 + 0.30)
    c -= B(-5.2, 5.2, -10.5, ADP_Y_MATED_BACK, CAR_Z0 - 0.5, ADP_Z0 + 0.2)
    for sgn in (-1, 1):
        bevel_xz = [(sgn * 5.2, ADP_Z0 - 0.3), (sgn * adp_hx, ADP_Z0 - 0.3), (sgn * 5.2, ADP_Z0 - 1.2)]
        c -= extrude_y(-10.5, ADP_Y_MATED_BACK, bevel_xz)
    win = Pos(0, -3.5, PLUG_Z) * extrude(
        Plane.XZ * RectangleRounded(8.4, 13.8, 3.6),
        amount=3.0,
        dir=(0, 1, 0),
    )
    c -= win

    c -= cyl_x(-CAR_X - 0.5, CAM_PIN_Y0, CAM_PIN_Z, PIN3_PRESS_R, 2 * CAR_X + 1.0)
    for sgn in (-1, 1):
        c -= teardrop_y(sgn * ROD_X, CAR_SLEEVE_Y_REAR - 0.5, ROD_Z, ROD_BORE_R, 12.8, apex_dir=-1)
    c -= teardrop_y(0.0, CAR_Y_REAR - 0.5, SPRING_Z, SPRING_BORE_R, 1.8, apex_dir=-1)
    return c


def _make_cam_plate(side: int):
    x0, x1 = (-PLATE_X1, -PLATE_X0) if side < 0 else (PLATE_X0, PLATE_X1)
    p0y, p0z = CAM_PIN_Y0, CAM_PIN_Z
    p1y = CAM_PIN_Y0 + CAM_SLOPE * KEY_MAX_DZ
    p1z = CAM_PIN_Z - KEY_MAX_DZ

    plate_pts = [
        (PLATE_Y0, PLATE_Z0),
        (-9.8, PLATE_Z0),
        (-9.8, 56.5),
        (PLATE_Y1, 56.5),
        (PLATE_Y1, 69.0),
        (-14.5, PLATE_Z1),
        (PLATE_Y0, PLATE_Z1),
    ]
    plate = extrude_x(x0, x1, plate_pts)
    plate -= stadium_yz(p0y, p0z, p1y, p1z, SLOT_R, x0 - 0.5, x1 + 0.5)

    plate -= cyl_x(x0 - 0.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_CLEAR_R, (x1 - x0) + 1.0)
    if side < 0:
        plate -= cone_x(x0 - 0.05, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_HEAD_R, M3_CLEAR_R, 1.55)
    else:
        plate -= cone_x(x1 - 1.50, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_CLEAR_R, M3_HEAD_R, 1.55)

    plate -= cyl_x(x0 - 0.5, LOCK_ROLL_Y, LOCK_ROLL_Z0, PIN3_PRESS_R, (x1 - x0) + 1.0)
    return plate


def part_04a_cam_plate_L():
    return _make_cam_plate(-1)


def part_04b_cam_plate_R():
    return _make_cam_plate(+1)


def part_04c_press_bar_center():
    c = B(-BAR_HALF_X, BAR_HALF_X, BAR_Y0, BAR_Y1, BAR_Z0, BAR_Z1)
    tang = B(-TANG_HALF_X, TANG_HALF_X, TANG_Y0, BAR_Y0 + 0.5, TANG_Z0, TANG_Z1)
    tang = chamfer([e for e in tang.edges() if abs(e.center().Y - TANG_Y0) < 0.02], 0.8)
    c += tang
    c += B(-FOOT_X_HALF, FOOT_X_HALF, FOOT_Y0, FOOT_Y1, FOOT_Z0, BAR_Z1)
    c += B(-BAR_HALF_X, -CLEVIS_INNER_X, CLEVIS_Y0, CLEVIS_Y1, CLEVIS_Z0, BAR_Z1)
    c += B(CLEVIS_INNER_X, BAR_HALF_X, CLEVIS_Y0, CLEVIS_Y1, CLEVIS_Z0, BAR_Z1)

    c = chamfer([e for e in c.edges() if abs(e.center().Z - BAR_Z1) < 0.02], 0.30)

    c -= B(-TANG_HALF_X - 0.1, -TANG_HALF_X + 0.45, -35.2, -33.2, TANG_Z0 - 0.1, TANG_Z1 + 0.1)
    c -= B(TANG_HALF_X - 0.45, TANG_HALF_X + 0.1, -35.2, -33.2, TANG_Z0 - 0.1, TANG_Z1 + 0.1)

    c -= cyl_x(-BAR_HALF_X - 0.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_CLEAR_R, 2 * BAR_HALF_X + 1.0)
    c -= cyl_x(-BAR_HALF_X - 0.3, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, 5.8)
    c -= cyl_x(BAR_HALF_X - 5.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, 5.8)
    c -= cone_x(-BAR_HALF_X - 0.1, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R + 0.4, M3_INSERT_R, 0.5)
    c -= cone_x(BAR_HALF_X - 0.4, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, M3_INSERT_R + 0.4, 0.5)

    c -= cyl_x(-BAR_HALF_X - 0.5, LOCK_ROLL_Y, LOCK_ROLL_Z0, PIN3_SLIP_R, 2 * BAR_HALF_X + 1.0)
    return c


def part_05_seesaw_chook():
    pts_local = [
        (-11.2, NOSE_LZ_BOT),
        (-11.2, NOSE_MAG_TOP),
        (-7.0, NOSE_MAG_TOP),
        (-6.5, NOSE_LZ_TOP),
        (-3.8, NOSE_LZ_TOP),
        (-2.2, 4.4),
        (3.8, 4.4),
        (4.6, 6.4),
        (4.6, 14.8),
        (2.4, WEAR_PIN_LZ - 0.42),
        (-2.4, WEAR_PIN_LZ - 0.42),
        (-2.4, WEAR_PIN_LZ + 2.0),
        (-1.1, WEAR_PIN_LZ + 3.05),
        (3.1, WEAR_PIN_LZ + 3.05),
        (7.4, 14.2),
        (8.4, 5.2),
        (22.2, 5.2),
        (PAD_LY0, PAD_LZ_TOP - 0.05),
        (PAD_LY_MID, PAD_LZ_TOP),
        (PAD_LY1, PAD_LZ_TOP - 0.45),
        (PAD_LY1, PAD_LZ_TOP - 4.6),
        (9.5, 0.0),
        (3.2, -4.0),
        (-2.6, -4.0),
        (-4.5, NOSE_LZ_BOT),
    ]
    pts_world = [(SEESAW_PIV_Y + y, SEESAW_PIV_Z + z) for y, z in pts_local]
    s = extrude_x(-SEESAW_HALF_X, SEESAW_HALF_X, pts_world)

    # 转轴通孔 + 双 MR63ZZ 轴承窝 (底侧 45° 锥面过渡 0 悬垂!)
    s -= cyl_x(-5.0, SEESAW_PIV_Y, SEESAW_PIV_Z, 1.70, 10.0)
    s -= cyl_x(-4.8, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 3.00)
    s -= cone_x(-1.80, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 1.70, 1.36)
    s -= cyl_x(1.80, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 3.00)

    # 钩尖 Ø3×10mm 耐磨钢销轻压配通孔
    s -= cyl_x(-5.0, WEAR_PIN_WY0, WEAR_PIN_WZ0, PIN3_PRESS_R, 10.0)

    # 前鼻底 Ø6×3mm 磁铁内嵌窝 (45° 液滴孔 0 悬垂, 顶实壁 1.75mm!)
    s -= teardrop_z_xapex(0.0, NOSE_MAG_Y, STOP_SHELF_Z - 0.2, MAG_DETENT_R, MAG_DETENT_DEPTH + 0.2)
    return s


def part_06_tpu_tab_sleeve():
    wall = 1.6
    ix = TANG_HALF_X + 0.06
    iz0, iz1 = TANG_Z0 - 0.06, TANG_Z1 + 0.06
    y_back = Y_FRONT - 0.5
    y0_out = TANG_Y0 - wall
    zc = (iz0 + iz1) / 2.0
    prof = Plane.XZ.offset(-y0_out) * Pos(0, zc) * RectangleRounded(2 * (ix + wall), (iz1 - iz0) + 2 * wall, 1.2)
    outer = extrude(prof, amount=y_back - y0_out, dir=(0, 1, 0))
    outer = chamfer([e for e in outer.edges() if abs(e.center().Y - y0_out) < 0.05], 0.9)

    inner = B(-ix, ix, TANG_Y0 - 0.1, y_back + 0.5, iz0, iz1)
    sleeve = outer - inner

    for sgn in (-1, 1):
        x_embed = sgn * (ix + 0.40)
        x_tip = sgn * (ix - 0.40)
        rib_pts = [(x_embed, -33.0), (x_tip, -33.6), (x_tip, -34.8), (x_embed, -35.4)]
        face = Plane.XY.offset(iz0 + 0.3) * Polygon(*rib_pts, align=None)
        sleeve += extrude(face, amount=(iz1 - iz0) - 0.6, dir=(0, 0, 1))

    for ry in (-38.0, -35.2, -32.4):
        rib_yz = [(ry - 0.70, iz1 + wall - 0.30), (ry + 0.70, iz1 + wall - 0.30), (ry, iz1 + wall + 0.55)]
        sleeve += extrude_x(-ix + 0.8, ix - 0.8, rib_yz)
    return sleeve


def part_07_spacers_and_temp_bushings():
    """07_spacers_and_temp_bushings.stl: 一盘小件 (0 支撑 2 分钟打完):
       • 前排 5 颗 2.40mm 临时替代衬套 (MR63ZZ 到货前试手感用)
       • 后排 8 颗正式防蹭居中垫片:
         - 2× 0.45mm: 蓝滑块斜槽滚轮两侧防蹭垫片
         - 2× 0.70mm: 【v3.1 新】跷跷板 Ø3×25 转轴左右防蹭居中垫片 (8.8+1.4=10.2 in 10.6mm!)
         - 2× 1.40mm: 锁止滚轮居中垫片 (装 3×MR63ZZ 用)
         - 2× 2.65mm: 锁止滚轮居中垫片 (装 2×MR63ZZ 用)
    """
    items = []
    for i in range(5):
        cx = i * 8.5
        b = cyl_z(cx, 0.0, 0.0, 2.96, 2.40) - cyl_z(cx, 0.0, -0.5, 1.64, 3.40)
        b = chamfer([e for e in b.edges() if abs(e.center().Z) < 0.01 or abs(e.center().Z - 2.40) < 0.01], 0.20)
        items.append(b)
    spacer_specs = [
        (0.0, 0.45), (7.5, 0.45),       # 2× 斜槽滚轮防蹭垫片 (0.45mm)
        (15.0, 0.70), (22.5, 0.70),     # 2× 跷跷板转轴防蹭居中垫片 (0.70mm)
        (30.0, 1.40), (37.5, 1.40),     # 2× 锁止滚轮垫片 (配 3×MR63ZZ)
        (45.0, 2.65), (52.5, 2.65),     # 2× 锁止滚轮垫片 (配 2×MR63ZZ)
    ]
    for cx, h in spacer_specs:
        sp = cyl_z(cx, 10.0, 0.0, 2.25, h) - cyl_z(cx, 10.0, -0.5, 1.63, h + 1.0)
        items.append(sp)
    res = items[0]
    for it in items[1:]:
        res = res + it
    return res


def part_08_clamp_slider():
    """08_clamp_slider.stl: 1:1 v6 左侧 (-X) 双弹簧 45° 燕尾防脱滑块 (通吃 WiFi 3 Pro 18.3mm & WiFi 3 14~16.2mm!).
       打印方向: 接触面 (-X 朝右的平鼻面) 平贴热床 Z=0, 45° 燕尾与双弹簧导向柱垂直向上生长, 100% 零支撑!
       装配坐标: 世界坐标 (位于 SLOT_CX 左侧, 空槽态).
    """
    yc = CLAMP_Y_CENTER
    hw = CLAMP_WIN_HALF_Y - CLAMP_SLIDER_CLR   # 7.40 mm
    hd = hw + CLAMP_DT_FLARE                   # 10.60 mm
    xn = SLOT_CX - CLAMP_NOSE_X_NOM            # -7.72 mm (接触面朝 +X!)
    x0 = SLOT_CX - CLAMP_DT_X0                 # -13.52 mm (燕尾起点 & 弹簧杯底)
    x1 = SLOT_CX - CLAMP_DT_X1                 # -16.72 mm (燕尾背沿)
    z0, z1 = CLAMP_Z_BOT, CLAMP_Z_TOP          # 2.60 .. 76.20 mm
    dx_nose = xn - x0                          # 5.80 mm
    ramp_bot = dx_nose                         # 底部 45° 斜角 (2.6..8.4)
    z_tan = z1 - 18.5                          # 57.70 mm (顶部 18.5mm 长切向 R32.4mm 大弧缓坡导引!)
    dz_top = z1 - z_tan                        # 18.50 mm
    arc_r = (dx_nose * dx_nose + dz_top * dz_top) / (2.0 * dx_nose)  # 32.40 mm
    xc_arc = xn - arc_r

    pts_xz = [
        (x0, z0),
        (xn, z0 + ramp_bot),
        (xn, z_tan),
    ]
    n_arc = 16
    for k in range(1, n_arc + 1):
        zk = z_tan + dz_top * (k / n_arc)
        xk = xc_arc + math.sqrt(max(0.0, arc_r * arc_r - (zk - z_tan) ** 2))
        pts_xz.append((xk, zk))
    pts_xz.append((x0, z1))
    nose = extrude_y(yc - hw, yc + hw, pts_xz)

    # 45° 燕尾防脱翼 (x1..x0, Y=yc±hd -> yc±hw)
    f_dt1 = Plane.YZ.offset(x1) * Pos(yc, (z0 + z1) / 2.0) * Rectangle(2 * hd, z1 - z0)
    f_dt0 = Plane.YZ.offset(x0) * Pos(yc, (z0 + z1) / 2.0) * Rectangle(2 * hw, z1 - z0)
    wings = loft([f_dt1, f_dt0], ruled=True)
    s = nose + wings

    # 背面 (-X 侧) 双 Ø8.7mm 通用弹簧窝 + Ø4.3×2.8mm 防弯导向短柱 (通吃 0.4×8×10 与 0.4/0.5×6×10!)
    for sz in CLAMP_SPRING_ZS:
        s -= cyl_x(x1 - 0.5, yc, sz, CLAMP_SPRING_CUP_R, (x0 - x1) + 0.5)
        pin = cyl_x(x0 - 2.8, yc, sz, CLAMP_SPRING_PIN_R, 3.0)
        pin = chamfer([e for e in pin.edges() if abs(e.center().X - (x0 - 2.8)) < 0.05], 0.45)
        s += pin
    return s


def part_09_clamp_bottom_cap():
    """09_clamp_bottom_cap.stl: 2.4mm 齐平底部快拆盖板 (底面 Z=0 平贴 0 支撑, 2×M3×8 沉头锁紧, 3 秒装入侧滑块与双弹簧!)."""
    cap = B(CAP_X0, CAP_X1, CAP_Y0, CAP_Y1, 0.0, BASE_FLOOR_T - 0.10)
    cap = chamfer([e for e in cap.edges() if abs(e.center().Z) < 0.02], 0.30)
    for cx_s, cy_s in CAP_SCREWS:
        cap -= cyl_z(cx_s, cy_s, -0.5, M3_CLEAR_R, 4.0)
        cap -= cone_z(cx_s, cy_s, -0.05, M3_HEAD_R, M3_CLEAR_R, 1.55)
    return cap


# ======================== 4. 真实电子件/双机型/五金参考实体 ========================
def ref_wifi_device(thickness=DEV_T):
    """生成实尺寸华为随行 WiFi 3 Pro (18.28mm) 或 WiFi 3 薄款 (14.0mm), 正面始终紧贴右侧 (+X) 基准壁!"""
    # 正面 (+X) 在 SLOT_CX + DEV_T/2 = +5.82mm! 薄款厚度向 -X 缩进, Type-C 仍居中 X=0!
    x_right = SLOT_CX + DEV_T / 2.0  # +5.82 mm
    x_left = x_right - thickness
    xc = (x_left + x_right) / 2.0
    half_core = max(4.0, thickness / 2.0 - 0.94)
    core = B(xc - half_core, xc + half_core, 0, DEV_W, 0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), min(4.2, half_core - 0.3))
    belly = B(x_left, x_right, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), min(5.2, thickness / 2.0 - 0.5))
    # 磁吸子头居中 X=0 (WiFi 3 Pro & WiFi 3 Type-C 均对齐正面基准侧!)
    tip = B(-3.1, 3.1, -MAG_TIP_OUT, 0.5, 50.2 - 5.5, 50.2 + 5.5)
    return Pos(0, CLR_Y, 0) * (core + belly + tip)


def ref_240w_adapter_and_plug():
    adp = B(-ADP_W / 2, ADP_W / 2, ADP_Y_MATED_BACK - ADP_T, ADP_Y_MATED_BACK, ADP_Z0, ADP_Z1)
    ym = ADP_Y_MATED_BACK - ADP_T / 2
    plug = B(-4.8, 4.8, ym - 2.9, ym + 2.9, ADP_Z0 - 16.0, ADP_Z0)
    return adp + plug


def ref_hl12c_button():
    bezel = cyl_z(0, HL12C_Y, SLOT_TOP_Z + 0.05, 7.75, 5.8)
    thread = cyl_z(0, HL12C_Y, SLOT_TOP_Z - 10.9, 5.95, 10.9)
    nut = Pos(0, HL12C_Y, SLOT_TOP_Z - 6.0) * extrude(RegularPolygon(14.0 / math.sqrt(3.0), 6), amount=2.8)
    pins = B(-3.6, 3.6, HL12C_Y - 2.4, HL12C_Y + 2.4, SLOT_TOP_Z - 14.6, SLOT_TOP_Z - 10.9)
    return bezel + thread + nut + pins


def ref_metal_hardware(dz=0.0, dy=0.0, seesaw_rad=0.0):
    # 全部 5 根长轴统一为标准 Ø3×25mm 不锈钢销!
    rods = cyl_y(-ROD_X, -27.0, ROD_Z, ROD_R, 25.0) + cyl_y(ROD_X, -27.0, ROD_Z, ROD_R, 25.0)
    cam_pin = cyl_x(-12.5, CAM_PIN_Y0 + dy, CAM_PIN_Z, 1.48, 25.0)
    cam_b_l = cyl_x(-12.15, CAM_PIN_Y0 + dy, CAM_PIN_Z, BEARING_R, BEARING_W)
    cam_b_r = cyl_x(9.65, CAM_PIN_Y0 + dy, CAM_PIN_Z, BEARING_R, BEARING_W)
    lock_pin = cyl_x(-12.5, LOCK_ROLL_Y, LOCK_ROLL_Z0 + dz, 1.48, 25.0)
    lock_b = cyl_x(-3.75, LOCK_ROLL_Y, LOCK_ROLL_Z0 + dz, BEARING_R, 7.5)
    piv_pin = cyl_x(-12.5, SEESAW_PIV_Y, SEESAW_PIV_Z, 1.48, 25.0)   # 第 5 根统一 Ø3×25mm!
    bolt_l = cyl_x(-12.95, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 1.48, 8.0)
    bolt_r = cyl_x(4.95, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 1.48, 8.0)
    wear_pin_0 = cyl_x(-5.0, WEAR_PIN_WY0, WEAR_PIN_WZ0, WEAR_PIN_R, 10.0)
    wear_pin = Pos(0, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(math.degrees(seesaw_rad), 0, 0) * Pos(0, -SEESAW_PIV_Y, -SEESAW_PIV_Z) * wear_pin_0
    return {
        "rods": rods,
        "cam_b": cam_b_l + cam_b_r,
        "cam_pin": cam_pin,
        "lock_b": lock_b,
        "lock_pin": lock_pin,
        "piv_pin": piv_pin,
        "cross_bolts": bolt_l + bolt_r,
        "wear_pin": wear_pin,
    }


def lay_flat_z0(shape, rx=0, ry=0, rz=0):
    s = Rot(rx, ry, rz) * shape
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


def bed_contact_area(shape, tol=0.05) -> float:
    area = 0.0
    for f in shape.faces():
        bb = f.bounding_box()
        if abs(bb.min.Z) < tol and abs(bb.max.Z) < tol:
            area += float(f.area)
    return area


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def seesaw_angle_for_dz(dz: float) -> float:
    foot_z = FOOT_Z0 + dz
    if foot_z >= NOSE_Z_DN - 1e-4:
        return SEESAW_DOWN_RAD
    if foot_z <= NOSE_Z_0 + 1e-4:
        return 0.0
    lo, hi = SEESAW_DOWN_RAD, 0.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        zm = SEESAW_PIV_Z + (-6.5) * math.sin(mid) + NOSE_LZ_TOP * math.cos(mid)
        if zm > foot_z:
            lo = mid
        else:
            hi = mid
    return hi


def wifi_z_for_seesaw(srad: float) -> float:
    z_max = SLOT_FLOOR_Z
    for ly, lz in ((PAD_LY0, PAD_LZ_TOP - 0.05), (PAD_LY_MID, PAD_LZ_TOP), (PAD_LY1, PAD_LZ_TOP - 0.45)):
        z_pt = SEESAW_PIV_Z + ly * math.sin(srad) + lz * math.cos(srad)
        z_max = max(z_max, z_pt + 0.08)
    return z_max


# ======================== 5. 物理自检 + 全行程 3D 零干涉校验 + 导出 ========================
def verify_physics():
    print("\n=== [1] v3.1 Physics Audit (5× Unified Ø3×25 Pins + Ø6×3 Magnet + Side Clamp Slider) ===")
    car_bore = (-5.05) - CAR_SLEEVE_Y_REAR
    cam_arm = ROD_Z - CAM_PIN_Z
    print(f"  Carriage Anti-Binding : bore={car_bore:.2f}mm, cam_arm={cam_arm:.2f}mm (L/B={cam_arm/car_bore:.2f}, 2*0.25*L/B={0.5*cam_arm/car_bore:.2f} << 1.0!)")
    print(f"  Unified Pivot Pin     : Ø3×25mm slides over bottom screw bosses (Z<=9.10 < pin_bot=9.70), locked by front-plate fingers (Y=-15.10)!")
    # Clamp slider travel check for WiFi 3 Pro (18.28mm) vs WiFi 3 Thin (14.0mm):
    x_nom = SLOT_CX - CLAMP_NOSE_X_NOM           # -7.72
    x_3pro_back = (SLOT_CX + DEV_T / 2) - DEV_T  # -12.46
    x_w3_back = (SLOT_CX + DEV_T / 2) - DEV_WIFI3_THIN_T  # -8.18
    retract_3pro = x_nom - x_3pro_back           # +4.74 mm
    retract_w3 = x_nom - x_w3_back               # +0.46 mm
    spring_span_empty = CLAMP_PKT_X1 - CLAMP_DT_X0  # 9.00 mm
    spring_span_3pro = spring_span_empty - retract_3pro  # 4.26 mm
    print(f"  Side Clamp Slider     : Empty span={spring_span_empty:.2f}mm | WiFi 3(14mm) retract={retract_w3:.2f}mm | WiFi 3 Pro(18.3mm) retract={retract_3pro:.2f}mm (span={spring_span_3pro:.2f}mm > 2.8mm solid!)")
    assert spring_span_3pro > 3.8

    L_pad = PAD_LY_MID
    hold_n35 = (6.5 * abs(NOSE_MAG_LY) / L_pad) / 0.00981
    hold_n52 = (9.0 * abs(NOSE_MAG_LY) / L_pad) / 0.00981
    print(f"  Ø6×3 Magnet 0° Hold   : N35 ~{hold_n35:.0f}g | N52 ~{hold_n52:.0f}g vs 150g WiFi -> Lift +{EJECT_LIFT_0:.2f}mm, Insert tap ~{hold_n52-150:.0f}g!")


def build_and_verify():
    verify_physics()
    print("\n=== [2] Building mag_latch_v3.1 BREP Parts (11 Printable STLs) ===")
    housing = part_01_test_housing()
    front_p = part_02_front_plate()
    carriage = part_03_mag_carriage()
    cam_L = part_04a_cam_plate_L()
    cam_R = part_04b_cam_plate_R()
    press_bar = part_04c_press_bar_center()
    press_all = cam_L + cam_R + press_bar
    seesaw = part_05_seesaw_chook()
    tpu_sleeve = part_06_tpu_tab_sleeve()
    spacers = part_07_spacers_and_temp_bushings()
    clamp_s = part_08_clamp_slider()
    clamp_cap = part_09_clamp_bottom_cap()

    wifi_3pro = ref_wifi_device(DEV_T)
    wifi_3thin = ref_wifi_device(DEV_WIFI3_THIN_T)
    adp_plug = ref_240w_adapter_and_plug()
    hl12c = ref_hl12c_button()

    # 计算滑块退让位移: WiFi 3 Pro (-4.78mm), WiFi 3 Thin (-0.50mm), 空槽 (0.0mm)
    retract_3pro = -( (SLOT_CX - CLAMP_NOSE_X_NOM) - ((SLOT_CX + DEV_T / 2) - DEV_T) + 0.08 )
    retract_w3 = -( (SLOT_CX - CLAMP_NOSE_X_NOM) - ((SLOT_CX + DEV_T / 2) - DEV_WIFI3_THIN_T) + 0.08 )

    # 12 个全行程真实物理态 (覆盖 WiFi 3 Pro + WiFi 3 薄款 + 空槽 + 全部机械过程!)
    states = [
        ("01_3Pro_Mated_UP",      0.0,         0.0,                       SEESAW_DOWN_RAD,            SLOT_FLOOR_Z,        wifi_3pro,  retract_3pro),
        ("02_W3Thin_Mated_UP",    0.0,         0.0,                       SEESAW_DOWN_RAD,            SLOT_FLOOR_Z,        wifi_3thin, retract_w3),
        ("03_Demag_dz-3.5",      -3.5,         CAM_SLOPE * (-3.5),        SEESAW_DOWN_RAD,            SLOT_FLOOR_Z,        wifi_3pro,  retract_3pro),
        ("04_Demag_dz-7.0",      -7.0,         CAM_SLOPE * (-7.0),        SEESAW_DOWN_RAD,            SLOT_FLOOR_Z,        wifi_3pro,  retract_3pro),
        ("05_DemagFull_dz-9.5",  -9.5,         -RETRACT_DIST,             SEESAW_DOWN_RAD,            SLOT_FLOOR_Z,        wifi_3pro,  retract_3pro),
        ("06_LiftEarly_dz-10.3", -10.3,        CAM_SLOPE * (-10.3),       seesaw_angle_for_dz(-10.3), wifi_z_for_seesaw(seesaw_angle_for_dz(-10.3)), wifi_3pro, retract_3pro),
        ("07_LiftMid_dz-11.1",   -11.1,        CAM_SLOPE * (-11.1),       seesaw_angle_for_dz(-11.1), wifi_z_for_seesaw(seesaw_angle_for_dz(-11.1)), wifi_3pro, retract_3pro),
        ("08_Bottom_MagSnap0",    KEY_MAX_DZ,  CAM_SLOPE * KEY_MAX_DZ,    0.0,                        wifi_z_for_seesaw(0.0), wifi_3pro, retract_3pro),
        ("09_ReleaseMid_dz-10.7",-10.7,        CAM_SLOPE * (-10.7),       0.0,                        wifi_z_for_seesaw(0.0), wifi_3pro, retract_3pro),
        ("10_Locked_3Pro_Hold",   KEY_LOCK_DZ, -RETRACT_DIST,             0.0,                        wifi_z_for_seesaw(0.0), wifi_3pro, retract_3pro),
        ("11_Locked_W3Thin_Hold", KEY_LOCK_DZ, -RETRACT_DIST,             0.0,                        wifi_z_for_seesaw(0.0), wifi_3thin, retract_w3),
        ("12_Empty_Locked_0deg",  KEY_LOCK_DZ, -RETRACT_DIST,             0.0,                        SLOT_FLOOR_Z + 95.0, wifi_3pro,  0.0),
    ]

    print("\n=== [3] 12-State Full-Stroke 3D BREP Zero-Interference Verification (WiFi 3 Pro + WiFi 3 Thin!) ===")
    all_failures = []
    for name, dz, dy, srad, wz, wf_ref, cl_dx in states:
        car_s = Pos(0, dy, 0) * carriage
        adp_s = Pos(0, dy, 0) * adp_plug
        prs_s = Pos(0, 0, dz) * press_all
        slv_s = Pos(0, 0, dz) * tpu_sleeve
        ss_s = Pos(0, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(math.degrees(srad), 0, 0) * Pos(0, -SEESAW_PIV_Y, -SEESAW_PIV_Z) * seesaw
        wf_s = Pos(0, 0, wz) * wf_ref
        cl_s = Pos(cl_dx, 0, 0) * clamp_s
        hw = ref_metal_hardware(dz, dy, srad)

        checks = [
            ("housing ∩ front_plate", housing, front_p),
            ("housing ∩ clamp_cap", housing, clamp_cap),
            ("clamp_slider ∩ housing", cl_s, housing),
            ("clamp_slider ∩ clamp_cap", cl_s, clamp_cap),
            ("clamp_slider ∩ wifi", cl_s, wf_s),
            ("clamp_slider ∩ seesaw", cl_s, ss_s),
            ("housing ∩ carriage", housing, car_s),
            ("front_plate ∩ carriage", front_p, car_s),
            ("housing ∩ press_frame", housing, prs_s),
            ("front_plate ∩ press_frame", front_p, prs_s),
            ("cam_L ∩ press_bar", cam_L, press_bar),
            ("cam_R ∩ press_bar", cam_R, press_bar),
            ("carriage ∩ press_frame", car_s, prs_s),
            ("housing ∩ seesaw", housing, ss_s),
            ("front_plate ∩ seesaw", front_p, ss_s),
            ("carriage ∩ seesaw", car_s, ss_s),
            ("adapter+16mmPlug ∩ seesaw", adp_s, ss_s),
            ("adapter+16mmPlug ∩ press_frame", adp_s, prs_s),
            ("press_frame ∩ seesaw", prs_s, ss_s),
            ("HL12C ∩ carriage", hl12c, car_s),
            ("HL12C ∩ press_frame", hl12c, prs_s),
            ("HL12C ∩ housing", hl12c, housing),
            ("housing ∩ tpu_sleeve", housing, slv_s),
            ("front_plate ∩ tpu_sleeve", front_p, slv_s),
            ("rods ∩ carriage", hw["rods"], car_s),
            ("rods ∩ press_frame", hw["rods"], prs_s),
            ("cam_bearings ∩ press_frame", hw["cam_b"], prs_s),
            ("cam_bearings ∩ housing", hw["cam_b"], housing),
            ("cam_pin ∩ housing", hw["cam_pin"], housing),
            ("lock_pin ∩ housing", hw["lock_pin"], housing),
            ("piv_pin ∩ housing", hw["piv_pin"], housing),
            ("piv_pin ∩ front_plate", hw["piv_pin"], front_p),
            ("cross_bolts ∩ housing", hw["cross_bolts"], housing),
            ("lock_bearing ∩ wear_pin", hw["lock_b"], hw["wear_pin"]),
            ("lock_bearing ∩ seesaw_body", hw["lock_b"], ss_s),
            ("wear_pin ∩ press_frame", hw["wear_pin"], prs_s),
            ("wifi ∩ housing", wf_s, housing),
            ("wifi ∩ seesaw", wf_s, ss_s),
        ]
        if dy <= -5.0:
            checks.append(("wifi+tip ∩ carriage", wf_s, car_s))
            checks.append(("wifi+tip ∩ adapter", wf_s, adp_s))
        elif dy == 0.0:
            checks.append(("wifi+tip ∩ carriage_flange", wf_s, car_s))

        state_fail = 0
        for lbl, a, b in checks:
            v = overlap_vol(a, b)
            if v >= 0.05:
                print(f"  !! FAIL [{name}] {lbl}: {v:.4f} mm³")
                all_failures.append((name, lbl, v))
                state_fail += 1
        if state_fail == 0:
            print(f"  [PASS] {name:22s} (dz={dz:6.2f}, dy={dy:5.2f}, th={math.degrees(srad):5.1f}°, cl={cl_dx:5.2f}) -> all {len(checks)} pairs < 0.05 mm³")

    if all_failures:
        raise AssertionError(f"Found {len(all_failures)} interference failures: {all_failures}")

    for old in OUT.glob("*.stl"):
        old.unlink()
    for old in OUT.glob("*.step"):
        old.unlink()
    for old in OUT_CNC.glob("*.step"):
        old.unlink()

    exports = [
        ("01_test_housing.stl",              lay_flat_z0(housing, 0, 0, 0),       1,  "Z=0 底面平贴（仅顶部前内腔需少量树状支撑）"),
        ("02_front_plate.stl",               lay_flat_z0(front_p, 90, 0, 0),      1,  "前外立面 Y=-29 贴床（双转轴锁指朝上生长），0 支撑"),
        ("03_mag_carriage.stl",              lay_flat_z0(carriage, 180, 0, 0),    1,  "顶面 Z=80.2 倒扣贴床（45° 加长导套+液滴孔），0 支撑"),
        ("04a_cam_plate_L.stl",              lay_flat_z0(cam_L, 0, 90, 0),        1,  "内面贴床、沉头朝上，斜槽水平印制最顺滑，0 支撑"),
        ("04b_cam_plate_R.stl",              lay_flat_z0(cam_R, 0, -90, 0),       1,  "内面贴床、沉头朝上，斜槽水平印制最顺滑，0 支撑"),
        ("04c_press_bar_center.stl",         lay_flat_z0(press_bar, 180, 0, 0),   1,  "顶面 Z=47.8 倒扣贴床（高位横梁+一体芯柄），0 支撑"),
        ("05_seesaw_chook.stl",              lay_flat_z0(seesaw, 0, -90, 0),      1,  "X=-4.4 侧贴床（45° 轴承锥面+磁铁液滴孔），0 支撑"),
        ("06_tpu_tab_sleeve.stl",            lay_flat_z0(tpu_sleeve, -90, 0, 0),  1,  "TPU 95A 后开口立打（100% 封闭流形），0 支撑"),
        ("07_spacers_and_temp_bushings.stl", lay_flat_z0(spacers, 0, 0, 0),       13, "5 颗临时衬套 + 8 颗正式防蹭居中垫片，0 支撑"),
        ("08_clamp_slider.stl",              lay_flat_z0(clamp_s, 0, 90, 0),      1,  "侧滑块接触面平贴热床（45° 燕尾+弹簧柱朝上），0 支撑"),
        ("09_clamp_bottom_cap.stl",          lay_flat_z0(clamp_cap, 0, 0, 0),     1,  "Z=0 底面平贴（滑块底部快拆封盖），0 支撑"),
    ]

    print("\n=== [4] Exporting 11 STLs & Running Trimesh Watertight/Overhang Audit ===")
    for fname, shape, exp_bodies, note in exports:
        assert shape.is_valid, f"{fname} BREP solid is NOT valid!"
        path = OUT / fname
        export_stl(shape, str(path), tolerance=0.015, angular_tolerance=0.08)
        m = trimesh.load(str(path))
        ext = m.bounding_box.extents
        bmin = m.bounds[0]
        n = m.face_normals
        cent = m.triangles_center
        steep_ovh = float(m.area_faces[(cent[:, 2] > 0.4) & (n[:, 2] < -0.71)].sum())
        bed_a = bed_contact_area(shape)
        bodies = len(m.split())
        print(f"  {fname:34s} | {ext[0]:5.1f}×{ext[1]:5.1f}×{ext[2]:5.1f} | wt={str(m.is_watertight):5s} | bodies={bodies:2d} | zmin={bmin[2]:+.2f} | bed={bed_a:6.1f} | ovh={steep_ovh:5.1f}mm²")
        assert m.is_watertight, f"FAIL: {fname} is NOT watertight!"
        assert bodies == exp_bodies, f"FAIL: {fname} expected {exp_bodies} bodies, got {bodies}!"
        assert abs(bmin[2]) < 0.05, f"FAIL: {fname} zmin={bmin[2]:.3f} not flat on bed!"
        assert bed_a > 10.0, f"FAIL: {fname} small bed contact {bed_a:.1f} mm²!"

    # 导出总装 STEP (含侧滑块与底盖!)
    seesaw_mated = Pos(0, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(SEESAW_DOWN_DEG, 0, 0) * Pos(0, -SEESAW_PIV_Y, -SEESAW_PIV_Z) * seesaw
    assy = Compound(
        label="MagLatch_v31_SingleSlot_Assembly",
        children=[housing, front_p, carriage, cam_L, cam_R, press_bar, seesaw_mated, tpu_sleeve, clamp_s, clamp_cap],
    )
    export_step(assy, str(OUT / "assembly_single_slot_v3.step"))

    for sname, sshape in (
        ("cnc_03_mag_carriage.step", carriage),
        ("cnc_04a_cam_plate_L.step", cam_L),
        ("cnc_04b_cam_plate_R.step", cam_R),
        ("cnc_04c_press_bar_center.step", press_bar),
        ("cnc_05_seesaw_chook.step", seesaw),
    ):
        export_step(Compound(label=sname.replace(".step", ""), children=[sshape]), str(OUT_CNC / sname))

    print(f"\nALL v3.1 CHECKS PASSED! Clean verified 11 STLs & STEPs saved to:\n  {OUT}")


if __name__ == "__main__":
    build_and_verify()
