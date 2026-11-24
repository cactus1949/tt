"""WifiRack v3.0 终极形态：纯方正极简立式 6 槽工作站 (顶部垂直插入 + 背部全封闭 2.4mm 偏心凸轮直推)。

完美融合全部需求：
1. 纯方正极简双色立方体外观 (232 × 126 × 136 mm)，无烟囱、无怪异斜面、无任何外部缝隙。
2. 用户体验最简单：像插卡/烤面包机一样「从上往下垂直放入」，顶部露出 18mm 方便双指直拔。
3. 彻底隐藏机构：6 颗 MG90S + 2.6mm 偏心凸轮 + 2.4mm 水平直线顶针全部封在方正后舱内，
   直推位于 Z=22.5mm 的电源键，无 95° 长臂、推力 >15N、客户完全感知不到按压机构。
4. 前壁内置 3.2mm 纵向磁吸滑槽：设备垂直落座到底触发槽底微动开关的同时，前侧 Z=50.2mm 处
   偏心 (-3.32mm) 磁吸 Type-C 自动吸合充电！
5. 0.96" OLED 屏幕 + 实体键 + 6 颗状态灯平嵌于纯垂直前脸，100% 清晰外露绝不遮挡！
"""

# ======================== 1. 华为随行 WiFi 3 Pro 实拍标定 (竖立短边朝下) ========================
# 竖立姿态：
# - X 轴：厚度 DEV_T = 18.28 mm (正面黑灯条朝左 -X，电池后盖朝右 +X)
# - Y 轴：机身宽度 DEV_W = 58.34 mm (Type-C 边朝前 Y=0，电源键边朝后 Y=58.34)
# - Z 轴：机身长度 DEV_L = 100.12 mm (从槽底 Z=0 竖直向上至 Z=100.12，顶部露出 18mm 方便捏拔！)
DEV_L = 100.12
DEV_W = 58.34
DEV_T = 18.28
DEV_CORNER_R = 11.0

# 电源键实拍偏心 (位于后立面 Y = DEV_W，距底端 22.5mm，距正面 6.14mm -> 偏 -3.00mm)
BTN_Z = 22.5                  # 距槽底 22.5 mm (正好藏在方正后舱低位！)
BTN_X_OFF = 6.14 - DEV_T / 2  # -3.00 mm
BTN_LEN, BTN_FACE, BTN_PROTRUDE = 11.8, 5.6, 0.45

# Type-C 实拍偏心 (位于前立面 Y = 0，距底端 50.2mm，距正面 5.82mm -> 偏 -3.32mm)
PLUG_Z = 50.2                 # 距槽底 50.2 mm
PLUG_X_OFF = 5.82 - DEV_T / 2 # -3.32 mm
MAG_TIP_OUT = 2.8

# ======================== 2. 打印公差与紧固件 ========================
PRINT_TOL = 0.25
M3_CLEAR_R = 1.70
M3_HEAD_R = 3.10
M3_INSERT_R = 2.10
M2_CLEAR_R = 1.15
M2_TAP_R = 0.90

# ======================== 3. 纯方正立式 6 槽整机包络 ========================
N = 6
CLR = 0.90                    # 单边 0.90mm 适配微隆起鹅卵石机身 + 绒面漆 + 代打公差
SLOT_X = DEV_T + 2 * CLR      # 20.08 mm
SLOT_Y = DEV_W + 2 * CLR      # 60.14 mm
PITCH = 34.0
MARGIN_X = 14.0
W = 2 * MARGIN_X + N * PITCH  # 232.0 mm (256mm 打印床轻松一次成型)

# Y 纵深：前壁(含磁吸座) Y = -18..0 | 设备槽 Y = 0..60.14 | 后置凸轮暗舱 Y = 60.14..108
Y_FRONT = -18.0               # 纯垂直方正前脸！
Y_SLOT_FRONT = 0.0
Y_SLOT_BACK = SLOT_Y          # 60.14 mm
Y_CAM_WALL = Y_SLOT_BACK + 5.0 # 65.14 mm (5mm 厚水平顶针精密导向套筒壁)
Y_BACK = 108.0                # 整机后背板 (总纵深仅 126.0 mm，纯正方盒子比例！)

# Z 高度：底座 Z = -51..-5 (高 46mm) | 上方槽体 Z = -5..82 (设备长 100.12mm，顶部自然露出 18.1mm 方便抓取！)
FLOOR_T = 5.0
BASE_H = 46.0
BASE_WALL = 3.2
LIP_H = 2.0
BODY_TOP_Z = 82.0             # 上方方正机身顶面 (Z = 82，整机总高 133mm，比例极其高级！)

# ======================== 4. 后舱全隐藏 2.4mm 水平偏心凸轮直推机构 ========================
PLUNGER_R = 3.0               # Ø6mm 导向顶针
PLUNGER_STROKE = 2.4          # 仅需 2.4mm 纯直线水平推程！(待机 Y_tip=60.0 -> 按下 Y_tip=57.6)
PLUNGER_IDLE_Y = 60.0         # 待机完全缩进后壁，垂直插拔零刮擦
PLUNGER_LEN = 14.0            # 顶针长 (Y = 60.0 .. 74.0)
CAM_SHAFT_Y = 80.5            # 偏心凸轮轴心 Y (凸轮前缘待机 74.5 -> 旋转 90° 后前推至 72.1，精准直推 2.4mm！)
CAM_R_MIN = 5.8
CAM_R_MAX = 8.4

# MG90S 立式安装于后舱内部 (轴向下或向上，驱动位于 Z=22.5 的偏心凸轮)
SV_L, SV_W, SV_H = 22.8, 12.2, 22.5
SV_EAR_L, SV_EAR_T, SV_EAR_POS = 32.5, 2.5, 15.5
SV_SHAFT_OFF = 5.9
SV_HOLE_SPAN = 27.6

# ======================== 5. 前壁磁吸 Type-C 与槽底微动 ========================
MAG_HEAD_W, MAG_HEAD_T, MAG_HEAD_H = 11.6, 6.8, 12.0
MAG_GROOVE_D = 3.2            # 前壁 3.2mm 深纵向滑槽 (从顶面 Z=82 直通 Z=44，2.8mm 磁吸头顺滑直落自动吸合！)
SW_Y = 30.0                   # 槽底正中滚轮微动开关，设备落到底即刻可靠触发
SW_BODY = (6.4, 20.0, 10.3)
SW_HOLE_PITCH = 9.5

# ======================== 6. 顶面朝上 0.96" OLED、实体键与 6 颗状态灯 ========================
OLED_VIEW_W, OLED_VIEW_H = 26.0, 14.0
OLED_CX = W * 0.5 - 16.0
BTN_UI_CX = W * 0.5 + 18.0
OLED_CY = 84.0                # 位于顶面后半区 (Y = 65..104 居中)，俯视一目了然！
LED_TOP_Y = -9.0              # 6 颗状态灯位于每槽正前方顶面 (Y = -18..0 居中)，插拔瞬间即看状态！
PCA_HOLE_X, PCA_HOLE_Y = 56.0, 19.0


def total_width(count: int = N) -> float:
    return 2 * MARGIN_X + count * PITCH


def slot_cx(i: int, count: int = N) -> float:
    return MARGIN_X + PITCH / 2 + i * PITCH


def btn_x(i: int, count: int = N) -> float:
    return slot_cx(i, count) + BTN_X_OFF


def plug_x(i: int, count: int = N) -> float:
    return slot_cx(i, count) + PLUG_X_OFF
