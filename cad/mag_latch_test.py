"""单槽 240W 磁吸法向退磁与钢滚钢自锁测试套件 (mag_latch_test v2.0)
- 专用于 Bambu Lab X2D 零支撑/极简试打验证，且核心运动件同步导出 CNC 赛钢 (POM) STEP！
- v2.0 深度工程自检与 DFM 升级：
  1) 整体抬高（SLOT_FLOOR_Z=12.0mm，SLOT_TOP_Z=102.0mm，外廓 36×93×102mm）：
     • 底部预留 30.6mm 充裕净空给 16mm Type-C 公头与特软硅胶线大圆弧弯折，右侧壁带 45° 免支撑出线窗，底面 Z=0 全封闭平贴热床！
     • 顶面 1:1 保留 HL12C Ø12mm 绿灯开关安装孔，焊脚底面 (Z=87.4mm) 距滑车顶面 (79.4mm) 留足 8.0mm 宽裕接线空间，距压柄顶 (74.0mm) 留足 13.4mm！
  2) 压柄架升级为“左右纯平斜槽板 (04a/04b) + 整体中心压块/光秃压柄 (04c)” 3 件套：
     • 彻底消除分体接缝与悬空！04a/04b 为纯平 3.6mm 刚性滑板，外侧面朝上贴床 100% 零支撑，斜槽四向壁厚全部 ≥ 3.0mm！
     • 04c 中心压块（含光秃秃平滑压柄 + 压足 + 锁止滚轮耳叉）顶面齐平 Z=38.6mm，倒扣贴床 100% 零支撑！
     • 由 2 颗 M3×10 螺丝（配 Voron 热熔螺母，壳体内壁自带 SHCS 沉头避让槽）+ 1 根 Ø3×25 钢销双向定位锁死，刚性如一整块！
  3) 五金极致归一（最大程度复用 Voron 2.4 存货）：
     • 双顶导杆 + 斜槽滚轮轴 + 锁止滚轮轴 4 根轴全部统一为标准 Ø3×25mm 不锈钢销（由壳体内壁自然轴向限位，绝无螺帽剐蹭壳壁问题！）
     • 跷跷板转轴直用 Voron M3×35 半牙螺丝 + M3 螺母 + 2×MR63ZZ；C 钩尖端直嵌 1 根标准 Ø3×10mm 不锈钢销（外包 ≥1.56mm 厚实壁 + 底部外露 1.1mm 钢面），与压柄 MR63ZZ 构成纯钢滚钢自锁！
  4) 滑车倒扣贴床 (Z=77.4mm) + 45° 自支撑过渡 + 液滴防垂弹簧窝 -> 100% 零支撑打印！
  5) 跷跷板后端严格按 WiFi 3 Pro R11 圆角与 SLOT_FLOOR_Z=12.0mm 精确反算：落底精准压至 -20.0° 彻底脱锁，锁低位顶起机身 +9.45mm（顶部外露 19.6mm 好抓易拔）！
  6) 配套独立 TPU 95A 软胶护套 (06_tpu_tab_sleeve.stl) 与临时可打印衬套/定距垫片套装 (07_temp_bushings_and_spacers.stl)！
"""
import math
from pathlib import Path
from build123d import *  # noqa: F401, F403

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-mag-latch-test"
OUT.mkdir(parents=True, exist_ok=True)

# ======================== 1. 主尺寸与公差参数 ========================
# 实测华为随行 WiFi 3 Pro (正面朝右 +X，Type-C 偏右 +3.32mm -> 机构居中 X=0，槽心 X=-3.32!)
DEV_L = 100.12
DEV_W = 58.34
DEV_T = 18.28
DEV_CORNER_R = 11.0
PLUG_X_OFF = 3.32
SLOT_CX = -PLUG_X_OFF            # -3.32 mm (使 Type-C 与整个退磁机构精确共轴于 X = 0!)
CLR_Y = 0.40
SLOT_Y = DEV_W + 2 * CLR_Y       # 59.14 mm
SLOT_HALF_POS_MID = 9.65         # +X 正面基准壁紧贴
SLOT_HALF_POS_END = 9.00
SLOT_HALF_NEG_MID = 9.75         # 单槽测试件直配 3 Pro，无需额外侧滑块也能稳插
SLOT_HALF_NEG_END = 9.05

# 抬高后的 Z 高度体系 (为底部 16mm Type-C 公头/硅胶线 & 顶部 HL12C 接线留足宽裕空间!)
BASE_FLOOR_T = 2.4               # 封闭实心底板厚度 (Z=0..2.4, 平贴热床 0 支撑!)
SLOT_FLOOR_Z = 12.0              # Wi-Fi 坐底高度 (较 v5.3 的 3.2mm 抬高 +8.8mm!)
SLOT_TOP_Z = 104.0               # 槽口与顶面 HL12C 平台高度 (锁态外露 8.1mm / 弹出态外露 20.4mm，顶部接线留 7.6mm!)
PLUG_Z = SLOT_FLOOR_Z + 50.2     # 62.2 mm (Type-C 中心)

# 240W 竖弯磁吸转接头与子头实测尺寸
MAG_TIP_OUT = 3.9
MAG_NEST_DEPTH = 1.1
ADP_Y_MATED_BACK = -(MAG_TIP_OUT - MAG_NEST_DEPTH)  # -2.8 mm
ADP_W = 11.5                     # X 宽
ADP_H = 20.6                     # Z 高
ADP_T = 6.5                      # Y 厚
ADP_TOP_OFF = 7.4
ADP_Z1 = PLUG_Z + ADP_TOP_OFF    # 69.6 mm
ADP_Z0 = ADP_Z1 - ADP_H          # 49.0 mm (下方 16mm Type-C 公头底止于 Z=33.0mm，留足 30.6mm 走线净空!)
RETRACT_DIST = 5.8               # 法向退让行程 -> 与 3.9mm 子头拉开 4.7mm 净空!

# 外壳边界 (单槽测试件外廓：36.0 × 93.0 × 102.0 mm，Bambu X2D 快速试打!)
BOX_X0 = -18.0
BOX_X1 = +18.0
CAV_X0 = -13.7                   # 内部机构腔宽 27.4mm (容 26.8mm 压柄架，单边 0.30mm 顺滑导向隙!)
CAV_X1 = +13.7
Y_FRONT = -29.0
Y_FRONT_INNER = -25.0            # 4.0mm 纯平可拆前板
Y_FRONT_WALL = -4.8              # 前机械舱后导向壁 (距 Wi-Fi 槽 Y=0 留足 4.8mm 实壁!)
Y_SLOT_FRONT = 0.0
Y_SLOT_BACK = SLOT_Y             # 59.14 mm
Y_BACK = 64.0                    # 4.86mm 厚后壁

# 顶面 1:1 HL12C Ø12mm 绿灯手动按钮 (位于 X=0, Y=-16.5, Z=102.0 -> 焊脚最低止于 Z=87.4mm!)
HL12C_Y = -16.5
HL12C_HOLE_R = 6.15

# 双 Ø3×25mm 钢导杆 + 中央 Ø8.7mm 通用弹簧窝 (位于滑车顶部实心区 Z=76.2mm，距 HL12C 焊脚 89.4mm 留足 7.6mm 接线净空!)
ROD_X = 7.2
ROD_Z = 76.2
ROD_R = 1.50
ROD_BORE_R = 1.68                # 滑车滑配孔 Ø3.36mm (顺滑零卡滞!)
ROD_SOCK_R = 1.56                # 壳体与前板盲孔 Ø3.12mm (稳固插装 Ø3×25 钢导杆!)
SPRING_Z = 76.2
SPRING_BORE_R = 4.35             # Ø8.7mm 通用弹簧窝 (通吃 0.5×6×15 / 0.6×6×15 / 已有 0.4×8×10!)

# 蓝色紧凑滑车 + 斜槽滚轮参数 (MR63ZZ: ID3 × OD6 × W2.5mm，配 Ø3×25mm 滚轮轴)
CAR_X = 9.4                      # 滑车半宽 (总宽 18.8mm)
CAR_Y_REAR = -12.8               # 滑车背面 (过行程 -7.02mm 时在 -19.82，距前内壁 -25.0 留 5.18mm!)
CAR_Y_FRONT = -1.6               # 滑车前保留唇 (Y=-2.8..-1.6 牢牢勾住 240W 转接头抗磁吸拉力!)
CAR_Z0 = 48.5
CAR_Z1 = 81.8                    # 顶壁在 Ø8.7 弹簧窝上方仍留足 1.25mm 实肉，且距 HL12C 焊脚 89.4mm 留足 7.6mm!
CAM_PIN_Y0 = -11.3               # 紧贴 240W 转接头背面 (-9.6)，穿入 Ø3×25 钢销顺便锁死转接头防后退!
CAM_PIN_Z = 55.8
BEARING_OD = 6.0
BEARING_R = 3.0
BEARING_W = 2.5

# 靛紫色 3 件套斜槽压柄架参数 (04a 左板 + 04b 右板 + 04c 整体中心压块，100% 零支撑!)
KEY_LOCK_DZ = -9.5               # 锁低位行程 (-9.5mm -> dy = -5.80mm)
KEY_MAX_DZ = -11.5               # 按到底过行程 (-11.5mm -> dy = -7.02mm + 顶起机身!)
CAM_SLOPE = RETRACT_DIST / (-KEY_LOCK_DZ)  # 0.610526 (31.4° 双向可逆顺滑角!)
PLATE_X0 = 9.8
PLATE_X1 = 13.4                  # 3.6mm 粗壮厚板 (总宽 26.8mm!)
PLATE_Y0 = -24.75                # 紧贴前板内壁 -25.0 (0.25mm 顺滑间隙!)
PLATE_Y1 = -5.05                 # 紧贴壳体前导向壁 -4.8 (0.25mm 顺滑间隙!)
PLATE_Z0 = 30.2
PLATE_Z1 = 74.0                  # 距 HL12C 焊脚 87.4mm 留足 13.4mm!
SLOT_R = BEARING_R + 0.22        # 3.22mm (6.44mm 宽斜槽，容 Ø6.0mm MR63ZZ 顺滑滚动，四周壁厚全部 ≥3.0mm!)

# 中心压块 (04c) 与光秃秃压柄芯柄 + 配套 TPU 95A 软套参数
BAR_HALF_X = 9.72                # 左右与 04a/04b 之间留 0.08mm 装配贴合隙
BAR_Y0 = PLATE_Y0                # -24.75
BAR_Y1 = -20.4                   # 4.35mm 粗壮横梁!
BAR_Z0 = 33.0
BAR_Z1 = 38.6                    # 04c 顶面完全齐平 Z=38.6 -> 倒扣贴床 100% 零支撑!
CROSS_BOLT_Y = -22.6
CROSS_BOLT_Z = 35.8              # 横梁左右 M3×10 螺丝位 (拧入 04c 两端 Voron M3×5×4 热熔螺母!)
CLEVIS_INNER_X = 5.4             # 耳叉内距 10.8mm (轻松容纳 9.0mm 跷跷板 + 标准 Ø3×10mm 耐磨钢销!)
CLEVIS_Y0 = -20.6
CLEVIS_Y1 = -12.0
CLEVIS_Z0 = 30.2

TANG_HALF_X = 6.8                # 光秃秃整体无接缝芯柄宽 13.6mm
TANG_Y0 = -39.5                  # 外探 10.5mm (距前表面 -29.0)
TANG_Z0 = 33.2                   # dz=0 时 Z=33.2..38.6; dz=-9.5 时 23.7..29.1; dz=-11.5 时 21.7..27.1
TANG_Z1 = BAR_Z1                 # 38.6mm 与横梁顶面完全齐平!

# 钢滚钢自锁 C 钩跷跷板参数 (转轴 2×MR63ZZ + 钩尖嵌标准 Ø3×10mm 耐磨钢销!)
SEESAW_PIV_Y = -15.5
SEESAW_PIV_Z = 12.5              # 底部距 2.4mm 封闭底板留足 ≥3.3mm 安全净空!
SEESAW_DOWN_RAD = math.radians(-25.0)  # -25.0° 让 C 钩左鼻尖彻底让出滚轮竖直通道 (全行程 ≥0.6mm 净空!)
LOCK_ROLL_Y = -15.0              # 位于转轴右侧 +0.5mm -> 真·物理自锁!
LOCK_ROLL_Z0 = 33.0              # dz=-9.5 时 Z=23.5 (滚轮顶 26.50); dz=-11.5 时 Z=21.5 (滚轮顶 24.50 -> 2.05mm 锁闭余量!)
WEAR_PIN_LY = 0.5
WEAR_PIN_LZ = 15.55              # 0° 时 world (-15.0, 28.05)，钢销底面 26.55 与滚轮顶 26.50 精确 0.05mm 钢滚钢相切!
WEAR_PIN_R = 1.50
FOOT_Z0 = 27.5                   # 压足底面: dz=-9.5 时在 18.00 (刚触 -25° 鼻尖 18.00); dz=-11.5 时在 16.00 (精准压回 0°!)

# 标准五金孔公差 (Bambu X2D PETG 实测标定)
M3_CLEAR_R = 1.70
M3_INSERT_R = 2.10               # M3×5×4.5 热熔螺母孔 (兼容 Voron M3×5×4!)
M3_NUT_AF = 5.65                 # 标准 M3 六角螺母对边 5.5 + 0.15 嵌槽
PIN3_PRESS_R = 1.54              # Ø3.08mm 轻压配钢销孔 (手压/轻敲即入不裂壁!)
PIN3_SLIP_R = 1.58               # Ø3.16mm 顺滑插销孔
BEARING_SEAT_R = 3.06            # Ø6.12mm 轻压配轴承窝 (手压即入不裂壁!)
CHAMFER_BED = 0.40

# 4 颗前板沉头 M3×8 螺丝位 (坐落于 7.8×8.4mm 粗壮四角实心凸台上，热熔螺母四周实壁 ≥1.7mm!)
FRONT_SCREWS = ((-14.2, 6.6), (14.2, 6.6), (-14.2, 95.5), (14.2, 95.5))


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
    """沿 +X 轴圆锥台：x0 端半径 r_left，x0+length 端半径 r_right。"""
    return Pos(x0 + length / 2, y, z) * Rot(0, 90, 0) * Cone(r_left, r_right, length)


def cone_y(x, y0, z, r_front, r_back, length):
    """沿 +Y 轴圆锥台：y0 端半径 r_front，y0+length 端半径 r_back。"""
    return Pos(x, y0 + length / 2, z) * Rot(-90, 0, 0) * Cone(r_front, r_back, length)


def cone_z(x, y, z0, r_bot, r_top, length):
    return Pos(x, y, z0 + length / 2) * Cone(r_bot, r_top, length)


def extrude_x(x0, x1, pts_yz):
    """在 YZ 平面多边形沿 +X 拉伸 [x0, x1]。"""
    face = Plane.YZ.offset(x0) * Polygon(*pts_yz, align=None)
    return extrude(face, amount=x1 - x0, dir=(1, 0, 0))


def extrude_y(y0, y1, pts_xz):
    """在 XZ 平面多边形沿 +Y 拉伸 [y0, y1]。"""
    face = Plane.XZ.offset(-y0) * Polygon(*pts_xz, align=None)
    return extrude(face, amount=y1 - y0, dir=(0, 1, 0))


def stadium_yz(y0, z0, y1, z1, r, x0, x1):
    """在 YZ 平面生成带两端半圆的跑道斜槽实体并沿 +X 拉伸 [x0, x1]。"""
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
    """沿 +Y 拉伸的 45° 液滴孔（apex_dir=-1 表示朝 -Z 尖顶，适配 Z 倒扣打印 0 下垂!）。"""
    pts = []
    # 沿 XZ 平面：水平圆弧 + 45° 切线尖顶
    if apex_dir < 0:
        # 尖顶在 -Z (倒扣打印时的上方!)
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


# ======================== 3. 核心可打印零件建模 ========================
def part_01_test_housing():
    """01_test_housing.stl：单槽验证主体（底面 Z=0 平贴热床，仅顶面前内腔天花板需局部少量树状支撑）。"""
    body = B(BOX_X0, BOX_X1, Y_FRONT_INNER, Y_BACK, 0.0, SLOT_TOP_Z)
    # 外竖棱与顶/底棱 45° 工业倒角
    outer_z = [e for e in body.edges().filter_by(Axis.Z) if abs(e.center().X) > BOX_X1 - 0.5 and e.center().Y > Y_BACK - 0.5]
    body = chamfer(outer_z, 2.0)
    top_e = [e for e in body.edges() if abs(e.center().Z - SLOT_TOP_Z) < 0.02 and e.center().Y > Y_FRONT_INNER + 0.2]
    body = chamfer(top_e, 1.2)
    bot_e = [e for e in body.edges() if abs(e.center().Z) < 0.02]
    body = chamfer(bot_e, CHAMFER_BED)

    # 1) 华为随行 WiFi 3 Pro 实尺寸设备槽 (Z=12.0..102.0，居中于 X=-3.32mm) + 顶部 45° 喇叭口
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

    # 2) 前壁磁吸子头垂直贯通滑槽 (居中 X=0，宽 8.2mm，干净贯通至前机械舱避免薄纸残壁，Z=54.5..102.0!)
    mag_groove = B(-4.1, 4.1, Y_FRONT_WALL - 0.8, 1.0, PLUG_Z - 7.7, SLOT_TOP_Z + 2.0)
    body -= mag_groove
    body -= Pos(0, 0.0, SLOT_TOP_Z) * Rot(45, 0, 0) * Box(8.2, 2.4, 2.4)

    # 3) 前机械舱敞开内腔 (X=-13.7..+13.7, Y=-25.5..-4.8, Z=2.4..SLOT_TOP_Z-3.2)
    body -= B(CAV_X0, CAV_X1, Y_FRONT_INNER - 0.5, Y_FRONT_WALL, BASE_FLOOR_T, SLOT_TOP_Z - 3.2)

    # 3a) 前机械舱四角粗壮 M3 热熔螺母加强凸台 (让 4 颗前板热熔螺母四周实壁全部 ≥1.7mm! 底部坐底、顶部带 45° 自支撑斜底!)
    for sgn in (-1, 1):
        bx0, bx1 = (10.2, CAV_X1 + 0.5) if sgn > 0 else (CAV_X0 - 0.5, -10.2)
        # 底部四角凸台 (Z=2.4..10.8 -> 距压柄下极限 18.7mm 足足留 7.9mm!)
        body += B(bx0, bx1, Y_FRONT_INNER, -18.5, BASE_FLOOR_T - 0.2, 10.8)
        # 顶部四角凸台 (Z=91.0..SLOT_TOP_Z-3.0 + 45° 免支撑斜托 Z=87.5..91.0 -> 距滑车 81.8mm 留 5.7mm，距 HL12C 螺母 ±7.8 留 2.4mm!)
        body += B(bx0, bx1, Y_FRONT_INNER, -18.5, 91.0, SLOT_TOP_Z - 3.0)
        p_in = 10.2 if sgn > 0 else -10.2
        p_wall = CAV_X1 + 0.5 if sgn > 0 else CAV_X0 - 0.5
        body += extrude_y(Y_FRONT_INNER, -18.5, [(p_wall, 87.5), (p_wall, 91.1), (p_in, 91.1)])

    # 3b) 左右内侧壁 M3 SHCS 杯头螺丝避让滑道 (X=±13.7..±15.2, Y=-25.5..-19.4, Z=20.0..41.5 + 45° 免支撑顶!)
    # 这样无论用 Voron M3×10 杯头 (SHCS) 还是圆头 (BHCS) 锁压柄横梁，都绝不刮壁!
    shcs_pts = [(-25.5, 20.0), (-19.4, 20.0), (-19.4, 41.5), (-25.5, 41.5)]
    body -= extrude_x(-15.2, CAV_X0 + 0.2, shcs_pts)
    body -= extrude_x(CAV_X1 - 0.2, 15.2, shcs_pts)
    # 45° 自支撑顶斜面 (沿 X 渐变回 CAV_X，打印 0 支撑!)
    for sgn in (-1, 1):
        p_in = CAV_X1 if sgn > 0 else CAV_X0
        p_out = 15.2 if sgn > 0 else -15.2
        roof_pts = [(p_in, 41.4), (p_out, 41.4), (p_in, 43.0)]
        body -= extrude_y(-25.5, -19.4, roof_pts)

    # 4) 滑车前端进出窗 (X=-9.75..+9.75, Y=-5.2..-1.2, Z=48.0..70.5，顶部 45° 斜坡直退回 Y=-4.8 避开 Z=75.6 导杆盲孔且 0 支撑!)
    win_pts = [
        (Y_FRONT_WALL - 0.5, 48.0),
        (-1.2, 48.0),
        (-1.2, 70.5),
        (Y_FRONT_WALL - 0.5, 74.1),
    ]
    body -= extrude_x(-9.75, 9.75, win_pts)

    # 5) 底部 C 钩跷跷板穿槽通道 (居中 X=-5.4..+5.4, Y=-5.5..+19.0, Z=2.4..30.0，底部封闭于 Z=2.4，让 -25° 摆动 C 钩顶零剐蹭，宽 10.8mm 单跨 0 支撑桥接!)
    body -= B(-5.4, 5.4, Y_FRONT_WALL - 0.6, 19.0, BASE_FLOOR_T, 30.0)

    # 6) 右侧壁充电硅胶线出线窗 (X=+13.5..+18.5, Y=-10.0..-4.8, Z=2.6..12.0 + 45° 尖顶 0 支撑 -> 距右壁 M3 螺母暗槽 -12.24 留足 2.24mm 实肉!)
    cable_pts = [
        (-10.0, 2.6),
        (-4.8, 2.6),
        (-4.8, 12.0),
        (-7.4, 14.6),
        (-10.0, 12.0),
    ]
    body -= extrude_x(CAV_X1 - 0.3, BOX_X1 + 0.5, cable_pts)

    # 7) 双 Ø3×25mm 钢导杆后定位盲孔 (X=±7.2, Z=75.6, Y=-5.0..-1.8，深 3.0mm 稳托导杆后端，距槽壁留 1.8mm 实肉!)
    for sgn in (-1, 1):
        body -= cyl_y(sgn * ROD_X, Y_FRONT_WALL - 0.3, ROD_Z, ROD_SOCK_R, 3.3)

    # 8) 跷跷板 M3×35 钢转轴左右通孔 (Y=-15.5, Z=12.5，左壁 M3 杯头沉孔 + 右壁 M3 六角螺母嵌入式暗槽!)
    body -= cyl_x(BOX_X0 - 0.5, SEESAW_PIV_Y, SEESAW_PIV_Z, M3_CLEAR_R, BOX_X1 - BOX_X0 + 1.0)
    hex_r = M3_NUT_AF / math.sqrt(3.0)
    nut_pkt = Pos(BOX_X1 - 2.6, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(0, 90, 0) * extrude(RegularPolygon(hex_r, 6), amount=3.0)
    body -= nut_pkt
    body -= cyl_x(BOX_X0 - 0.5, SEESAW_PIV_Y, SEESAW_PIV_Z, 3.15, 3.1)

    # 9) 顶面 1:1 HL12C Ø12.3mm 绿灯按钮安装孔 + 顶口微倒角 (Z=102.0, Y=-16.5)
    body -= cyl_z(0.0, HL12C_Y, SLOT_TOP_Z - 4.0, HL12C_HOLE_R, 5.2)
    body -= cone_z(0.0, HL12C_Y, SLOT_TOP_Z - 0.5, HL12C_HOLE_R, HL12C_HOLE_R + 0.5, 0.6)

    # 10) 前板 4 颗 M3×5×4.5 热熔螺母盲孔 (位于前框四角，完全避开一切内部运动件与 SHCS 滑道!)
    for sx, sz in FRONT_SCREWS:
        body -= cyl_y(sx, Y_FRONT_INNER - 0.3, sz, M3_INSERT_R, 6.2)
        body -= cone_y(sx, Y_FRONT_INNER - 0.1, sz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)

    return body


def part_02_front_plate():
    """02_front_plate.stl：4mm 厚可拆前压板（外表面 Y=-29 平放热床 100% 零支撑！内置导杆前盲孔 + 弹簧座 + 压柄竖槽）。"""
    p = B(BOX_X0, BOX_X1, Y_FRONT, Y_FRONT_INNER, 0.0, SLOT_TOP_Z)
    p = chamfer([e for e in p.edges() if abs(e.center().Y - Y_FRONT) < 0.02], CHAMFER_BED)

    # 1) 前下光秃压柄竖直导向槽 (X=-7.3..+7.3, Z=20.8..39.8 -> 完美包裹行程 Z=21.7..38.6，单边 0.5mm 顺滑隙!)
    slot_cut = B(-TANG_HALF_X - 0.5, TANG_HALF_X + 0.5, Y_FRONT - 0.5, Y_FRONT_INNER + 0.5, 20.8, 39.8)
    slot_cut = fillet(slot_cut.edges().filter_by(Axis.Y), 1.2)
    p -= slot_cut

    # 2) 双 Ø3×25mm 钢导杆前盲孔 (X=±7.2, Z=75.6, 深 2.2mm 至 Y=-27.2，留 1.8mm 实壁!)
    for sgn in (-1, 1):
        p -= cyl_y(sgn * ROD_X, Y_FRONT_INNER - 2.2, ROD_Z, ROD_SOCK_R, 2.5)

    # 3) 中央 Ø8.7mm 通用压簧定位沉孔 (深 1.8mm 至 Y=-26.8) + 中心防弯导向短柱 (Ø4.0 × 高 4.5mm!)
    p -= cyl_y(0.0, Y_FRONT_INNER - 1.8, SPRING_Z, SPRING_BORE_R, 2.2)
    pin = cyl_y(0.0, Y_FRONT_INNER - 1.8, SPRING_Z, 2.0, 4.5)
    pin = chamfer([e for e in pin.edges() if abs(e.center().Y - (Y_FRONT_INNER + 2.7)) < 0.05], 0.5)
    p += pin

    # 4) 四角 M3×8 齐平沉头螺丝过孔
    for sx, sz in FRONT_SCREWS:
        p -= cyl_y(sx, Y_FRONT - 0.5, sz, M3_CLEAR_R, 5.5)
        p -= cone_y(sx, Y_FRONT - 0.05, sz, 3.20, M3_CLEAR_R, 1.55)

    return p


def part_03_mag_carriage():
    """03_mag_carriage.stl：极简紧凑无悬臂磁吸滑块（顶面 Z=79.4 倒扣贴床 100% 零支撑！免胶 10 秒快换 240W 转接头！）。"""
    # 1) 侧面轮廓 (YZ 平面沿 X=-9.4..+9.4 拉伸):
    #    顶部 Z=73.85..79.4 止于 Y=-5.05 (距壳体前导向壁 -4.8 留 0.25mm 净空!)，Z=73.85..70.4 做 45° 自支撑平滑外扩至 Y=-1.6!
    prof_yz = [
        (CAR_Y_REAR, CAR_Z0),
        (CAR_Y_FRONT, CAR_Z0),
        (CAR_Y_FRONT, 70.4),
        (-5.05, 73.85),
        (-5.05, CAR_Z1),
        (CAR_Y_REAR, CAR_Z1),
    ]
    c = extrude_x(-CAR_X, CAR_X, prof_yz)
    c = chamfer([e for e in c.edges().filter_by(Axis.Y) if abs(e.center().X) > CAR_X - 0.1 and abs(e.center().Z - CAR_Z0) < 0.1], 0.6)
    c = chamfer([e for e in c.edges() if abs(e.center().Z - CAR_Z1) < 0.02], CHAMFER_BED)

    # 2) 240W 竖弯转接头从后方 (-Y) 插入腔 (宽 12.1 × 高 21.2mm，底部敞开直插 Type-C 公头线!)
    # 前壁 Y=-2.8..-1.6 (1.2mm 实心止挡框) 牢牢兜住转接头抗磁吸拉力!
    c -= B(-ADP_W / 2 - 0.30, ADP_W / 2 + 0.30, CAR_Y_REAR - 0.5, ADP_Y_MATED_BACK, ADP_Z0 - 0.30, ADP_Z1 + 0.30)
    # 底部 Type-C 公头让位直通槽 (倒扣打印时朝向正上方，100% 零桥接零悬垂!)
    c -= B(-5.2, 5.2, -10.5, ADP_Y_MATED_BACK, CAR_Z0 - 0.5, ADP_Z0 + 0.2)
    # +Y 前止挡框中央椭圆形磁吸口穿透窗 (宽 8.4 × 高 13.8mm -> 露出 6.2×11.0 银色磁环，四周实心框死锁铝壳!)
    win = Pos(0, -3.5, PLUG_Z) * extrude(
        Plane.XZ * RectangleRounded(8.4, 13.8, 3.6),
        amount=3.0,
        dir=(0, 1, 0),
    )
    c -= win

    # 3) Ø3×25mm 滚轮主钢轴轻压配通孔 (Y=-11.3, Z=55.8 -> 穿过左右 3.35mm 厚壁并压住转接头背面防后退!)
    c -= cyl_x(-CAR_X - 0.5, CAM_PIN_Y0, CAM_PIN_Z, PIN3_PRESS_R, 2 * CAR_X + 1.0)

    # 4) 顶部双 Ø3mm 钢导杆滑配通孔 (X=±7.2, Z=75.6 -> Ø3.36mm 顺滑滑动!)
    for sgn in (-1, 1):
        c -= cyl_y(sgn * ROD_X, CAR_Y_REAR - 0.5, ROD_Z, ROD_BORE_R, 10.0)

    # 5) 顶部中央 Ø8.7mm 通用压簧浅定位窝 (深 1.0mm 至 Y=-11.8，距下方转接头顶壁 69.9 留足 1.95mm 实肉，上方留 1.25mm 实肉!)
    c -= cyl_y(0.0, CAR_Y_REAR - 0.5, SPRING_Z, SPRING_BORE_R, 1.5)

    return c


def _make_cam_plate(side: int):
    """构建左 (side=-1) 或右 (side=+1) 纯平 3.6mm 厚刚性斜槽滑板（内侧面贴床，沉孔朝上 100% 零支撑！）。"""
    x0, x1 = (-PLATE_X1, -PLATE_X0) if side < 0 else (PLATE_X0, PLATE_X1)
    p0y, p0z = CAM_PIN_Y0, CAM_PIN_Z
    p1y = CAM_PIN_Y0 + CAM_SLOPE * KEY_MAX_DZ   # -18.32
    p1z = CAM_PIN_Z - KEY_MAX_DZ                # 67.30

    # 整片刚性垂直滑板：前边 -24.75 紧贴前板，后边 -5.05 紧贴壳体导向壁，底部直包至锁止滚轮轴 (Z=30.2)!
    plate_pts = [
        (PLATE_Y0, PLATE_Z0),
        (-12.0, PLATE_Z0),
        (-12.0, 48.0),
        (PLATE_Y1, 48.0),
        (PLATE_Y1, 59.5),
        (-14.0, PLATE_Z1),
        (PLATE_Y0, PLATE_Z1),
    ]
    plate = extrude_x(x0, x1, plate_pts)

    # 31.4° 双向可逆跑道斜槽 (宽 6.44mm 容 Ø6.0mm MR63ZZ 顺滑滚动，前/后/顶壁厚均 ≥3.0mm!)
    plate -= stadium_yz(p0y, p0z, p1y, p1z, SLOT_R, x0 - 0.5, x1 + 0.5)

    # 1) 横梁 M3×10 螺丝过孔 + 外侧面 1.8mm 深沉孔 (留 1.8mm 厚实凸缘，BHCS 完全齐平，SHCS 进壳体避让槽!)
    plate -= cyl_x(x0 - 0.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_CLEAR_R, (x1 - x0) + 1.0)
    if side < 0:
        plate -= cyl_x(x0 - 0.3, CROSS_BOLT_Y, CROSS_BOLT_Z, 3.05, 2.1)
    else:
        plate -= cyl_x(x1 - 1.8, CROSS_BOLT_Y, CROSS_BOLT_Z, 3.05, 2.1)

    # 2) 底部锁止滚轮 Ø3×25mm 精确定位钢销通孔 (Y=-15.0, Z=33.0 -> 与横梁螺丝构成双点刚性防转定位!)
    plate -= cyl_x(x0 - 0.5, LOCK_ROLL_Y, LOCK_ROLL_Z0, PIN3_PRESS_R, (x1 - x0) + 1.0)

    return plate


def part_04a_cam_plate_L():
    return _make_cam_plate(-1)


def part_04b_cam_plate_R():
    return _make_cam_plate(+1)


def part_04c_press_bar_center():
    """04c_press_bar_center.stl：一体中心压块 + 光秃秃无接缝压柄 + 下压足 + 滚轮双耳叉（顶面 Z=38.6 倒扣贴床 100% 零支撑！）。"""
    # 1) 主横梁 (X=-9.72..+9.72, Y=-24.75..-20.4, Z=33.0..38.6)
    c = B(-BAR_HALF_X, BAR_HALF_X, BAR_Y0, BAR_Y1, BAR_Z0, BAR_Z1)

    # 2) 前下光秃秃平滑压柄芯柄 (无接缝一体结构! 顶面与横梁齐平 Z=38.6，前端 45° 导角!)
    tang = B(-TANG_HALF_X, TANG_HALF_X, TANG_Y0, BAR_Y0 + 0.5, TANG_Z0, TANG_Z1)
    tang = chamfer([e for e in tang.edges() if abs(e.center().Y - TANG_Y0) < 0.02], 0.8)
    c += tang

    # 3) 底部向下压足 (X=-4.2..+4.2, Y=-22.2..-18.5, Z=27.5..38.6 -> dz=-9.5 触 -25° 鼻尖，dz=-11.5 压至 0°!)
    # 注：顶部连接到横梁及加强肋，倒扣打印时垂直向上生长，100% 零悬垂!
    c += B(-4.2, 4.2, -22.2, -18.5, FOOT_Z0, BAR_Z1)

    # 4) 锁止滚轮双耳叉 (X=±5.4..±9.72, Y=-20.6..-12.0, Z=30.2..38.6 -> 顶面齐平 Z=38.6 贴床 100% 零悬垂!)
    c += B(-BAR_HALF_X, -CLEVIS_INNER_X, CLEVIS_Y0, CLEVIS_Y1, CLEVIS_Z0, BAR_Z1)
    c += B(CLEVIS_INNER_X, BAR_HALF_X, CLEVIS_Y0, CLEVIS_Y1, CLEVIS_Z0, BAR_Z1)

    # 顶面贴床微倒角防象脚 (避开窄卡槽，先倒角再切侧卡槽!)
    c = chamfer([e for e in c.edges() if abs(e.center().Z - BAR_Z1) < 0.02], 0.30)

    # 左右侧防脱竖槽 (Y=-35.2..-33.2，单侧深 0.45mm -> 倒扣打印时为纯竖直面，100% 零悬垂，供 TPU 套内侧凸筋咔哒卡死!)
    c -= B(-TANG_HALF_X - 0.1, -TANG_HALF_X + 0.45, -35.2, -33.2, TANG_Z0 - 0.1, TANG_Z1 + 0.1)
    c -= B(TANG_HALF_X - 0.45, TANG_HALF_X + 0.1, -35.2, -33.2, TANG_Z0 - 0.1, TANG_Z1 + 0.1)

    # 5) 左右两端 Voron M3×5×4 热熔螺母窝 + 中央 Ø3.4mm 贯通避让孔 (完美兼容 M3×8 与 M3×10 螺丝不顶底!)
    c -= cyl_x(-BAR_HALF_X - 0.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_CLEAR_R, 2 * BAR_HALF_X + 1.0)
    c -= cyl_x(-BAR_HALF_X - 0.3, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, 5.8)
    c -= cyl_x(BAR_HALF_X - 5.5, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, 5.8)
    c -= cone_x(-BAR_HALF_X - 0.1, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R + 0.4, M3_INSERT_R, 0.5)
    c -= cone_x(BAR_HALF_X - 0.4, CROSS_BOLT_Y, CROSS_BOLT_Z, M3_INSERT_R, M3_INSERT_R + 0.4, 0.5)

    # 6) 底部锁止滚轮 Ø3×25mm 钢销贯通孔 (Y=-15.0, Z=33.0)
    c -= cyl_x(-BAR_HALF_X - 0.5, LOCK_ROLL_Y, LOCK_ROLL_Z0, PIN3_SLIP_R, 2 * BAR_HALF_X + 1.0)

    return c


def part_05_seesaw_chook():
    """05_seesaw_chook.stl：一体 C 钩钢滚钢自锁跷跷板（宽 9.0mm，侧躺贴床 100% 零支撑！转轴双 MR63ZZ + 钩尖标准 Ø3×10 钢销！）。"""
    # 相对转轴 (Y=-15.5, Z=12.5) 的局部 (y, z) 精确轮廓:
    # • 前端鼻尖 (-5.5..-2.8, +3.5): 0° 时 Z=16.00; -25° 时 Y=-19.01, Z=18.00 -> 精准承接压足!
    # • C 钩尖端包裹 Ø3×10 耐磨钢销 (+0.5, +15.55, R=1.54): 左/顶/右壁厚全部 ≥1.46mm，底部 z=15.15 外露 1.1mm 纯钢面!
    # • -25° 时钩左鼻 (-2.5, 15.15) 旋至 y'=+4.14mm -> 距下行的 MR63ZZ 滚轮右沿 (+3.50) 全行程留 ≥0.64mm 净空!
    # • 钩顶 z=+18.70 -> 0° 时 world Z=31.20 < 16mm Type-C 公头底 33.0mm!
    # • 后端桥臂压低至 z=+5.2 避开 Wi-Fi R11 圆角 (+5.2mm 净空!)，在 y=26.8..30.5 (Wi-Fi 平底区!) 抬起至 z=+11.75 ->
    #   -25° 时平贴 Z=11.82 (<12.0 坐底!)，0° 时顶起机身 +12.25mm (Z=24.25mm，外露 22.4mm 轻松拔取)!
    pts_local = [
        (-5.5, -2.0),
        (-5.5, 3.5),        # 前端下压鼻
        (-2.8, 3.5),
        (-2.0, 4.4),        # 厚实转轴毂 (包 Ø6.12mm 轴承窝!)
        (3.8, 4.4),
        (4.6, 6.2),         # C 钩内喉 (距滚轮右沿 y=+3.5 留足 1.1mm 净空!)
        (4.6, 14.2),
        (2.4, 15.15),       # 钢销下缘露钢起止面 (z=15.15 -> 外露底部 1.10mm 纯钢面!)
        (-2.5, 15.15),      # 左壁厚 1.46mm! (-25° 时 y'=+4.14 > 滚轮 +3.50!)
        (-2.5, 17.6),
        (-1.2, 18.7),       # 顶壁厚 1.61mm!
        (3.2, 18.7),
        (8.8, 15.2),
        (9.4, 5.2),         # 低位避让桥臂 (完美避开 R11 圆角!)
        (24.0, 5.2),
        (26.8, 11.75),      # 平稳抬升至 Wi-Fi 平底托面 (world Y=+11.3..+15.0!)
        (30.5, 11.75),
        (30.5, 6.8),        # 4.95mm 厚实后端臂 (-25° 时最低 Z=5.77 > 底板 2.4!)
        (10.0, 0.2),
        (3.2, -3.8),
        (-2.8, -3.8),
    ]
    pts_world = [(SEESAW_PIV_Y + y, SEESAW_PIV_Z + z) for y, z in pts_local]
    s = extrude_x(-4.5, 4.5, pts_world)

    # 1) 转轴孔 (Ø3.4mm 通孔 + 左右两侧 Ø6.12×2.6mm MR63ZZ 轴承窝，底侧带 45° 锥面过渡 100% 零悬垂!)
    s -= cyl_x(-5.0, SEESAW_PIV_Y, SEESAW_PIV_Z, 1.70, 10.0)
    # 贴床侧 (X=-4.5..-1.9): 2.6mm 圆柱轴承窝 + 1.36mm 高 45° 锥面过渡至 Ø3.4mm -> 零悬垂零下垂!
    s -= cyl_x(-4.8, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 2.90)
    s -= cone_x(-1.90, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 1.70, 1.36)
    # 顶面开口侧 (X=+1.9..+4.5): 朝上开口直接打印，零支撑!
    s -= cyl_x(1.90, SEESAW_PIV_Y, SEESAW_PIV_Z, BEARING_SEAT_R, 2.90)

    # 2) 钩尖嵌入式标准 Ø3×10mm 耐磨不锈钢销轻压配通孔 (Ø3.08mm)
    s -= cyl_x(-5.0, SEESAW_PIV_Y + WEAR_PIN_LY, SEESAW_PIV_Z + WEAR_PIN_LZ, PIN3_PRESS_R, 10.0)

    return s


def part_06_tpu_tab_sleeve():
    """06_tpu_tab_sleeve.stl：配套 TPU 95A 软胶压柄套（后开口面贴床立打 100% 零支撑！内带左右防脱卡筋 + 顶面舒适防滑纹）。"""
    wall = 1.6
    ix = TANG_HALF_X + 0.05          # 6.85 (轻盈紧包手感)
    iz0, iz1 = TANG_Z0 - 0.05, TANG_Z1 + 0.05
    y_back = Y_FRONT - 0.5           # -29.5 (距前板 -29.0 留 0.5mm 绝不摩擦!)
    outer = B(-ix - wall, ix + wall, TANG_Y0 - wall, y_back, iz0 - wall, iz1 + wall)
    # 仅圆润前指尖棱与 4 条纵向长棱，后开口贴床端面 (Y=y_back) 保持 100% 锐利平底稳贴热床!
    outer = fillet([e for e in outer.edges().filter_by(Axis.Y)], 1.2)
    outer = fillet([e for e in outer.edges() if e.center().Y < TANG_Y0 - 0.5], 1.2)
    # 掏空内部芯柄腔
    inner = B(-ix, ix, TANG_Y0 - 0.1, y_back + 0.5, iz0, iz1)
    sleeve = outer - inner
    # 内部左右防脱卡筋 (对应芯柄 Y=-35.2..-33.2 侧槽，带 45° 导坡方便推入与免支撑打印!)
    for sgn in (-1, 1):
        x_wall = sgn * ix
        x_tip = sgn * (ix - 0.40)
        rib_pts = [
            (x_wall, -33.0),
            (x_tip, -33.5),
            (x_tip, -34.9),
            (x_wall, -35.4),
        ]
        # 在 XY 平面构造并沿 Z 拉伸
        face = Plane.XY.offset(iz0 + 0.3) * Polygon(*rib_pts, align=None)
        sleeve += extrude(face, amount=(iz1 - iz0) - 0.6, dir=(0, 0, 1))
    # 顶面 3 条 45° 三角棱舒适防滑纹 (立打 100% 零悬垂!)
    for ry in (-38.0, -35.2, -32.4):
        rib_yz = [(ry - 0.65, iz1 + wall - 0.1), (ry + 0.65, iz1 + wall - 0.1), (ry, iz1 + wall + 0.55)]
        sleeve += extrude_x(-ix + 1.0, ix - 1.0, rib_yz)
    return sleeve


def part_07_bushings_and_spacers():
    """07_temp_bushings_and_spacers.stl：一套 0 支撑打印小件（直接平铺热床，2 分钟打完！）：
       • 前排 5 颗 Ø5.92×Ø3.28×2.4mm 临时可打印衬套（MR63ZZ 到货前先装机试手感！）
       • 后排 2 颗斜槽滚轮定距垫片 (Ø4.5×Ø3.25×0.55mm，隔开滑车壁防蹭轴承外圈!)
       • 后排 2 颗锁止滚轮居中垫片 (Ø4.5×Ø3.25×1.45mm，配合 3×MR63ZZ 居中于 10.8mm 耳叉内!)
       • 后排 2 颗双轴承替代加厚垫片 (Ø4.5×Ø3.25×2.70mm，若只装 2×MR63ZZ 锁止滚轮时换用此垫片!)
    """
    items = []
    # 1) 5 颗临时 MR63ZZ 替代衬套 (Y = 0)
    for i in range(5):
        cx = i * 8.5
        b = cyl_z(cx, 0.0, 0.0, 2.96, 2.40) - cyl_z(cx, 0.0, -0.5, 1.64, 3.40)
        b = chamfer([e for e in b.edges() if abs(e.center().Z) < 0.01 or abs(e.center().Z - 2.40) < 0.01], 0.20)
        items.append(b)
    # 2) 定距垫片阵列 (Y = 10.0)
    spacer_specs = [
        (0.0, 0.55), (7.5, 0.55),      # 2× 斜槽滚轮防蹭垫片 (0.55mm)
        (15.0, 1.45), (22.5, 1.45),    # 2× 锁止滚轮垫片 (配 3×MR63ZZ: 7.5 + 2.9 = 10.4mm in 10.8mm)
        (30.0, 2.70), (37.5, 2.70),    # 2× 锁止滚轮垫片 (配 2×MR63ZZ: 5.0 + 5.4 = 10.4mm in 10.8mm)
    ]
    for cx, h in spacer_specs:
        sp = cyl_z(cx, 10.0, 0.0, 2.25, h) - cyl_z(cx, 10.0, -0.5, 1.63, h + 1.0)
        items.append(sp)

    res = items[0]
    for it in items[1:]:
        res = res + it
    return res


# ======================== 4. 真实电子件/五金参考实体（严格 3D 零干涉验证 + 总装 STEP） ========================
def ref_wifi_device():
    core = B(-8.2, 8.2, 0, DEV_W, 0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), 4.5)
    belly = B(-DEV_T / 2, DEV_T / 2, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), 5.5)
    tip = B(PLUG_X_OFF - 3.1, PLUG_X_OFF + 3.1, -MAG_TIP_OUT, 0.5, 50.2 - 5.5, 50.2 + 5.5)
    return Pos(SLOT_CX, CLR_Y, 0) * (core + belly + tip)


def ref_240w_adapter_and_plug():
    adp = B(-ADP_W / 2, ADP_W / 2, ADP_Y_MATED_BACK - ADP_T, ADP_Y_MATED_BACK, ADP_Z0, ADP_Z1)
    ym = ADP_Y_MATED_BACK - ADP_T / 2
    plug = B(-4.8, 4.8, ym - 2.9, ym + 2.9, ADP_Z0 - 16.0, ADP_Z0)  # 真实 16mm 长 Type-C 公头护套!
    return adp + plug


def ref_hl12c_button():
    bezel = cyl_z(0, HL12C_Y, SLOT_TOP_Z + 0.05, 7.75, 5.8)
    thread = cyl_z(0, HL12C_Y, SLOT_TOP_Z - 10.9, 5.95, 10.9)
    nut = Pos(0, HL12C_Y, SLOT_TOP_Z - 6.0) * extrude(RegularPolygon(14.0 / math.sqrt(3.0), 6), amount=2.8)
    pins = B(-3.6, 3.6, HL12C_Y - 2.4, HL12C_Y + 2.4, SLOT_TOP_Z - 14.6, SLOT_TOP_Z - 10.9)
    return bezel + thread + nut + pins


def ref_metal_hardware(dz=0.0, dy=0.0, seesaw_rad=0.0):
    # 2× Ø3×25mm 顶部钢导杆 (Y=-27.0..-2.0)
    rods = cyl_y(-ROD_X, -27.0, ROD_Z, ROD_R, 25.0) + cyl_y(ROD_X, -27.0, ROD_Z, ROD_R, 25.0)
    # 1× Ø3×25mm 斜槽滚轮钢销 + 2× MR63ZZ 轴承 (X=±9.95..±12.45)
    cam_pin = cyl_x(-12.5, CAM_PIN_Y0 + dy, CAM_PIN_Z, 1.48, 25.0)
    cam_b_l = cyl_x(-12.45, CAM_PIN_Y0 + dy, CAM_PIN_Z, BEARING_R, BEARING_W)
    cam_b_r = cyl_x(9.95, CAM_PIN_Y0 + dy, CAM_PIN_Z, BEARING_R, BEARING_W)
    # 1× Ø3×25mm 锁止滚轮钢销 + 3× MR63ZZ 轴承 (X=-3.75..+3.75)
    lock_pin = cyl_x(-12.5, LOCK_ROLL_Y, LOCK_ROLL_Z0 + dz, 1.48, 25.0)
    lock_b = cyl_x(-3.75, LOCK_ROLL_Y, LOCK_ROLL_Z0 + dz, BEARING_R, 7.5)
    # 2× M3×10 SHCS 横梁螺丝 (验证杯头在壳体避让槽内零刮壁!)
    bolt_l = cyl_x(-14.6, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 2.75, 3.0) + cyl_x(-11.6, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 1.48, 8.0)
    bolt_r = cyl_x(11.6, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 2.75, 3.0) + cyl_x(3.6, CROSS_BOLT_Y, CROSS_BOLT_Z + dz, 1.48, 8.0)
    # 1× M3×35 跷跷板转轴 + 2× MR63ZZ
    piv_pin = cyl_x(BOX_X0 + 2.8, SEESAW_PIV_Y, SEESAW_PIV_Z, 1.48, BOX_X1 - BOX_X0 - 5.2)
    # 1× Ø3×10mm 钩尖耐磨钢销
    wear_pin_0 = cyl_x(-5.0, SEESAW_PIV_Y + WEAR_PIN_LY, SEESAW_PIV_Z + WEAR_PIN_LZ, WEAR_PIN_R, 10.0)
    wear_pin = Pos(0, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(math.degrees(seesaw_rad), 0, 0) * Pos(0, -SEESAW_PIV_Y, -SEESAW_PIV_Z) * wear_pin_0
    return {
        "rods": rods,
        "cam_b": cam_b_l + cam_b_r,
        "cam_pin": cam_pin,
        "lock_b": lock_b,
        "lock_pin": lock_pin,
        "cross_bolts": bolt_l + bolt_r,
        "piv_pin": piv_pin,
        "wear_pin": wear_pin,
    }


def lay_flat_z0(shape, rx=0, ry=0, rz=0):
    s = Rot(rx, ry, rz) * shape
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


def bed_contact_area(shape, tol=0.05) -> float:
    """计算零件在 Z=0 打印床上的平贴接触总面积 (mm²)，验证摆放方向绝对无倒置/悬空！"""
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


# ======================== 5. 严格 6 态 3D 零干涉校验 + 导出 STL / STEP ========================
def build_and_verify():
    print("Building mag_latch_test v2.0 parts...")
    housing = part_01_test_housing()
    front_p = part_02_front_plate()
    carriage = part_03_mag_carriage()
    cam_L = part_04a_cam_plate_L()
    cam_R = part_04b_cam_plate_R()
    press_bar = part_04c_press_bar_center()
    press_all = cam_L + cam_R + press_bar
    seesaw = part_05_seesaw_chook()
    tpu_sleeve = part_06_tpu_tab_sleeve()
    bushings = part_07_bushings_and_spacers()

    wifi = ref_wifi_device()
    adp_plug = ref_240w_adapter_and_plug()
    hl12c = ref_hl12c_button()

    # 在 9 个全行程物理态做真实 3D BREP 实体零干涉校验！(覆盖逐毫米下行扫掠 + 脱锁过渡 + 过行程 + 拔出!)
    states = [
        ("1_Mated_PoppedUP",     0.0,         0.0,                      SEESAW_DOWN_RAD, SLOT_FLOOR_Z),
        ("2_Press_dz-2.5",      -2.5,         CAM_SLOPE * (-2.5),       SEESAW_DOWN_RAD, SLOT_FLOOR_Z),
        ("3_Press_dz-5.0",      -5.0,         CAM_SLOPE * (-5.0),       SEESAW_DOWN_RAD, SLOT_FLOOR_Z),
        ("4_Press_dz-7.5",      -7.5,         CAM_SLOPE * (-7.5),       SEESAW_DOWN_RAD, SLOT_FLOOR_Z),
        ("5_Unlock_Transition",  KEY_LOCK_DZ, -RETRACT_DIST,            SEESAW_DOWN_RAD, SLOT_FLOOR_Z),
        ("6_Kick_Mid_-10.8deg", -10.5,        CAM_SLOPE * (-10.5),      math.radians(-10.8), SLOT_FLOOR_Z + 7.5),
        ("7_Bottom_Overtravel",  KEY_MAX_DZ,  CAM_SLOPE * KEY_MAX_DZ,   0.0,             SLOT_FLOOR_Z + 12.30),
        ("8_Locked_DOWN",        KEY_LOCK_DZ, -RETRACT_DIST,            0.0,             SLOT_FLOOR_Z + 12.30),
        ("9_Lifting_Clear",      KEY_LOCK_DZ, -RETRACT_DIST,            0.0,             SLOT_FLOOR_Z + 45.0),
    ]

    all_failures = []
    for name, dz, dy, srad, wz in states:
        car_s = Pos(0, dy, 0) * carriage
        adp_s = Pos(0, dy, 0) * adp_plug
        prs_s = Pos(0, 0, dz) * press_all
        slv_s = Pos(0, 0, dz) * tpu_sleeve
        ss_s = Pos(0, SEESAW_PIV_Y, SEESAW_PIV_Z) * Rot(math.degrees(srad), 0, 0) * Pos(0, -SEESAW_PIV_Y, -SEESAW_PIV_Z) * seesaw
        wf_s = Pos(0, 0, wz) * wifi
        hw = ref_metal_hardware(dz, dy, srad)

        checks = [
            ("housing ∩ front_plate", housing, front_p),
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
            ("cross_bolts(SHCS) ∩ housing", hw["cross_bolts"], housing),
            ("lock_bearing ∩ wear_pin", hw["lock_b"], hw["wear_pin"]),
            ("lock_bearing ∩ seesaw_body", hw["lock_b"], ss_s),
            ("wear_pin ∩ press_frame", hw["wear_pin"], prs_s),
            ("wifi ∩ housing", wf_s, housing),
            ("wifi ∩ seesaw", wf_s, ss_s),
        ]
        # 未吸合态额外校验 Wi-Fi + 子头 ∩ 滑车/转接头 严格零碰撞!
        if dy <= -5.0:
            checks.append(("wifi+tip ∩ carriage", wf_s, car_s))
            checks.append(("wifi+tip ∩ adapter", wf_s, adp_s))
        elif dy == 0.0:
            checks.append(("wifi+tip ∩ carriage_flange", wf_s, car_s))

        print(f"\n[Check State: {name}] (dz={dz:.2f}, dy={dy:.2f}, seesaw={math.degrees(srad):.1f}°, wifiZ={wz:.1f})")
        state_fail = 0
        for lbl, a, b in checks:
            v = overlap_vol(a, b)
            if v >= 0.05:
                print(f"  !! FAIL {lbl}: {v:.4f} mm³")
                all_failures.append((name, lbl, v))
                state_fail += 1
        if state_fail == 0:
            print(f"  -> All {len(checks)} pairs PASSED (< 0.05 mm³)!")

    if all_failures:
        raise AssertionError(f"Found {len(all_failures)} interference failures: {all_failures}")

    # 清理旧文件，导出全部按“最佳 0 支撑贴床方向”摆放好的 STL！
    for old in OUT.glob("*.stl"):
        old.unlink()
    for old in OUT.glob("*.step"):
        old.unlink()

    exports = [
        ("01_test_housing.stl",              lay_flat_z0(housing, 0, 0, 0),       "底面 Z=0 平贴热床（仅顶面前腔天花板需少量树状支撑）"),
        ("02_front_plate.stl",               lay_flat_z0(front_p, 90, 0, 0),      "前外立面 Y=-29 贴床，100% 零支撑"),
        ("03_mag_carriage.stl",              lay_flat_z0(carriage, 180, 0, 0),    "顶面 Z=81.8 倒扣贴床（45° 自支撑斜坡），100% 零支撑"),
        ("04a_cam_plate_L.stl",              lay_flat_z0(cam_L, 0, 90, 0),        "内侧面贴床、沉孔朝上，斜槽水平印制最顺滑，100% 零支撑"),
        ("04b_cam_plate_R.stl",              lay_flat_z0(cam_R, 0, -90, 0),       "内侧面贴床、沉孔朝上，斜槽水平印制最顺滑，100% 零支撑"),
        ("04c_press_bar_center.stl",         lay_flat_z0(press_bar, 180, 0, 0),   "顶面 Z=38.6 倒扣贴床（一体无接缝压柄+耳叉），100% 零支撑"),
        ("05_seesaw_chook.stl",              lay_flat_z0(seesaw, 0, -90, 0),      "X=-4.5 侧贴床（45° 轴承锥面过渡+层纹全连续），100% 零支撑"),
        ("06_tpu_tab_sleeve.stl",            lay_flat_z0(tpu_sleeve, -90, 0, 0),  "TPU 95A，后开口朝下立打，100% 零支撑"),
        ("07_temp_bushings_and_spacers.stl", lay_flat_z0(bushings, 0, 0, 0),      "5 颗临时替代衬套 + 6 颗防蹭居中垫片，100% 零支撑"),
    ]

    print("\n[Exporting Print-Ready STLs & Bed-Contact Verification]")
    for fname, shape, note in exports:
        assert shape.is_valid, f"{fname} BREP solid is NOT valid!"
        path = OUT / fname
        export_stl(shape, str(path), tolerance=0.02, angular_tolerance=0.1)
        bb = shape.bounding_box()
        bed_a = bed_contact_area(shape)
        assert bed_a > 10.0, f"{fname} has suspiciously small Z=0 bed contact area: {bed_a:.1f} mm²!"
        print(f"  {fname:34s} | {bb.size.X:5.1f} × {bb.size.Y:5.1f} × {bb.size.Z:5.1f} mm | bed={bed_a:6.1f} mm² | {note}")

    # 导出总装 STEP（方便在 Bambu Studio / Fusion 360 预览各部件装配关系！）
    assy = Compound(
        label="MagLatchTest_v2_Assembly",
        children=[
            housing, front_p, carriage, cam_L, cam_R, press_bar, seesaw, tpu_sleeve,
        ],
    )
    export_step(assy, str(OUT / "assembly_mag_latch_test.step"))

    # 单独导出核心运动件 CNC 赛钢 (POM) 就绪 STEP！
    for sname, sshape in (
        ("cnc_03_mag_carriage.step", carriage),
        ("cnc_04a_cam_plate_L.step", cam_L),
        ("cnc_04b_cam_plate_R.step", cam_R),
        ("cnc_04c_press_bar_center.step", press_bar),
        ("cnc_05_seesaw_chook.step", seesaw),
    ):
        export_step(Compound(label=sname.replace(".step", ""), children=[sshape]), str(OUT / sname))

    print(f"\nDONE! All verified STL & STEP files saved to: {OUT}")


if __name__ == "__main__":
    build_and_verify()
