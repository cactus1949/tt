"""WifiRack v1.2 实拍标定 (±0.3mm 级) 可 3D 打印参数定义 (单位: mm)。

所有设备外廓与偏心坐标均直接基于充电头网实拍游标卡尺图与正交侧视图像素反推标定：
- 卡尺实测机身：100.12 × 58.34 × 18.28 mm
- 正交侧拍电源键：距后端 22.5 mm，距正面 6.14 mm (相对厚度中心偏正面 -3.00 mm)，键长 11.8 mm，宽 5.6 mm
- 正交底拍 Type-C：距端面 50.2 mm，距正面 5.82 mm (相对厚度中心偏正面 -3.32 mm)，口宽 9.3 mm，高 3.1 mm
"""

# ======================== 1. 华为随行 WiFi 3 Pro (E5783-836) 实拍标定尺寸 ========================
DEV_L = 100.12               # 卡尺实测长度 (沿 Y)
DEV_W = 58.34                # 卡尺实测宽度/竖放高度 (沿 Z)
DEV_T = 18.28                # 卡尺实测厚度 (沿 X；约定：正面带灯条朝 -X，电池后盖朝 +X)
DEV_CORNER_R = 11.0          # 正面四角圆角
DEV_EDGE_R = 3.6             # 厚度方向边缘圆弧

# 电源键实拍偏心坐标 (位于顶边 Z = DEV_W，靠近后端 HUAWEI Logo 侧)
BTN_FROM_REAR = 22.5         # 距后端边缘 22.5 mm
BTN_FROM_FRONT_FACE = 6.14   # 距正面(灯条面) 6.14 mm
BTN_X_OFF = BTN_FROM_FRONT_FACE - DEV_T / 2  # -3.00 mm (相对槽中心偏 -X)
BTN_LEN = 11.8               # 键长 (沿 Y)
BTN_FACE = 5.6               # 键宽 (沿 X)
BTN_PROTRUDE = 0.45

# Type-C 接口实拍偏心坐标 (位于底边 Z = 0)
PLUG_FROM_END = 50.2         # 距前端边缘 50.2 mm
PLUG_FROM_FRONT_FACE = 5.82  # 距正面(灯条面) 5.82 mm
PLUG_X_OFF = PLUG_FROM_FRONT_FACE - DEV_T / 2  # -3.32 mm (相对槽中心偏 -X)
MAG_TIP_OUT = 2.8            # 常驻磁吸 Type-C 吸头突出机身底面高度

# ======================== 2. FDM PETG 打印公差与标准紧固件 ========================
PRINT_TOL = 0.25             # 结构件子口/卡槽单边打印间隙
M3_CLEAR_R = 1.70            # M3 光孔半径 (Ø3.4)
M3_HEAD_R = 3.10             # M3 杯头沉孔半径 (Ø6.2)
M3_INSERT_R = 2.10           # M3×5×4.5 热熔螺母预留孔半径 (Ø4.2)
M2_CLEAR_R = 1.15            # M2 光孔半径 (Ø2.3)
M2_TAP_R = 0.90              # M2 自攻孔半径 (Ø1.8)

# ======================== 3. 槽位与一体式整机布局 ========================
N = 6                        # 默认 6 槽一体式 (同步导出 N=1 单槽试打件)
CLR = 0.75                   # 单边间隙 0.75mm (总槽宽 19.78mm，保证 PETG 顺滑垂直落座且不晃)
SLOT_X = DEV_T + 2 * CLR     # 19.78 mm
SLOT_Y = DEV_L + 2 * CLR     # 101.62 mm
PITCH = 36.0                 # 槽位节距 36mm (给偏心 -3.0mm 后的立式舵机留足宽裕空间)
MARGIN_X_L = 22.0            # 左侧收口 (1号槽压指偏左 3mm 后，舵机尾部仍距左壁 >2mm 净空)
MARGIN_X_R = 14.0            # 右侧收口
W = MARGIN_X_L + MARGIN_X_R + N * PITCH  # 252.0 mm (256mm 打印床一次成型！)

Y_FRONT = -24.0
Y_DECK_FRONT = -5.0
Y_SPINE_FRONT = SLOT_Y + 1.8 # 103.42 mm
Y_BACK = 142.0               # 整机纵深 166 mm

FLOOR_T = 5.0                # 槽底主承重甲板厚
BASE_H = 38.0                # 下部炭灰电控底座高度 (Z = -43 .. -5)
BASE_WALL = 3.2
LIP_H = 2.0
FRONT_LIP_H = 14.0
DIVIDER_H = 28.0
SPINE_H = 112.0              # 统一后脊总高

# ======================== 4. 隐形压指、真实白色舵盘与立式 MG90S ========================
BTN_Y = CLR + DEV_L - BTN_FROM_REAR  # 78.37 mm
BTN_Z = DEV_W + BTN_PROTRUDE         # 58.79 mm
SHAFT_Y = 115.5                      # 舵机转轴 Y (完全藏于后脊内)
SHAFT_Z = 65.0                       # 舵机转轴 Z
ARM_LEN = SHAFT_Y - BTN_Y            # 37.13 mm
PAD_DROP = SHAFT_Z - BTN_Z           # 6.21 mm
PAD_T = 1.6
PAD_R = 2.5
REST_DEG = -94.0                     # 待机完全缩回后脊内
PRESS_DEG = 1.5                      # 按压微过行程

# MG90S 真实尺寸 (竖直立装，输出轴沿 +X，中心对准每槽压指 X = c + BTN_X_OFF)
SV_L = 22.8
SV_W = 12.2
SV_H = 22.5
SV_EAR_L = 32.5
SV_EAR_T = 2.5
SV_EAR_POS = 15.5
SV_SHAFT_OFF = 5.9
SV_HOLE_SPAN = 27.6
SV_BOSS_H = 4.0
SV_SPLINE_H = 2.2
# 压指中心在 fx = c + BTN_X_OFF (精确对准偏心 -3.00mm 的电源键！)
# 压指 X 占用 [fx - 2.2, fx + 2.2]；白色舵盘紧贴压指左侧 [fx - 4.2, fx - 2.2]；
# 舵机花键插进白色舵盘，凸台位于 [fx - 8.2, fx - 4.2]，舵机机身位于 [fx - 30.7, fx - 8.2]！
SV_REL_X1 = -8.2             # 相对压指中心 fx 的舵机机身右端面
SV_REL_X0 = SV_REL_X1 - SV_H # -30.7 mm (距左邻槽压指右端 36 - 30.7 - 2.2 = 3.1 mm 净间隙！)

# ======================== 5. 偏心磁吸 Type-C 底座与 KW11-3Z 微动 ========================
MAG_HEAD_W = 11.6
MAG_HEAD_T = 6.8
MAG_HEAD_H = 12.0
MAG_WELL_D = 3.0             # 3.0mm 磁吸头下沉井
PLUG_Y = CLR + PLUG_FROM_END # 50.95 mm

# KW11-3Z 滚轮微动开关 (20 × 6.4 × 10.3 mm，实测孔距 9.5 mm)
SW_Y = 23.0
SW_BODY = (6.4, 20.0, 10.3)
SW_HOLE_PITCH = 9.5

# ======================== 6. 前倾 0.96" OLED 与内部 PCB ========================
OLED_VIEW_W, OLED_VIEW_H = 24.0, 13.5
OLED_PCB_W, OLED_PCB_H = 27.5, 28.0
PCA_HOLE_X, PCA_HOLE_Y = 56.0, 19.0


def total_width(count: int = N) -> float:
    return MARGIN_X_L + MARGIN_X_R + count * PITCH


def slot_cx(i: int, count: int = N) -> float:
    return MARGIN_X_L + PITCH / 2 + i * PITCH


def finger_x(i: int, count: int = N) -> float:
    """压指与电源键的真实偏心 X 坐标 (距设备正面 6.14mm)。"""
    return slot_cx(i, count) + BTN_X_OFF


def plug_x(i: int, count: int = N) -> float:
    """磁吸 Type-C 底座的真实偏心 X 坐标 (距设备正面 5.82mm)。"""
    return slot_cx(i, count) + PLUG_X_OFF
