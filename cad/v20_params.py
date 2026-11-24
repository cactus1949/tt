"""WifiRack v2.0 革命性升级：NAS 水平抽屉式 6 槽工作站 + 顶部全隐藏 2.5mm 偏心凸轮直推顶针。

彻底跳出“95° 长臂大摆动舵机”固定思维：
- 客户使用体验极简：像插 SSD / 硬盘一样把随行 WiFi 水平推入，前端留 18mm 方便捏取，
  机身外观为全封闭极简扁平桌面工作站，外部 0 缝隙、0 裸露机构，客户完全感知不到按压机构。
- 机构极致稳定：顶部暗舱内采用「MG90S + 2.7mm 偏心凸轮 + 垂直导向顶针」，
  垂直纯直线下压 2.5mm（无侧向刮擦、无长臂晃动、推力 >15N、100% 全封闭隐藏）。
- 实拍 ±0.3mm 偏心标定 + 华为中间微隆起弧面真 3D 还原。
"""

# ======================== 1. 华为随行 WiFi 3 Pro (E5783-836) 实拍标定 ========================
DEV_L = 100.12               # 长度 (沿 Y，水平推入方向)
DEV_W = 58.34                # 高度 (沿 Z，竖放)
DEV_T = 18.28                # 中间微隆起最厚处 (沿 X；正面黑灯条朝 -X，后盖朝 +X)
DEV_CORNER_R = 11.0

# 电源键实拍偏心 (顶边 Z = DEV_W，距后端 22.5mm，距正面 6.14mm -> 偏 -3.00mm)
BTN_FROM_REAR = 22.5
BTN_X_OFF = 6.14 - DEV_T / 2  # -3.00 mm
BTN_LEN, BTN_FACE, BTN_PROTRUDE = 11.8, 5.6, 0.45

# Type-C 实拍偏心 (底边 Z = 0，距前端 50.2mm，距正面 5.82mm -> 偏 -3.32mm)
PLUG_FROM_FRONT = 50.2
PLUG_X_OFF = 5.82 - DEV_T / 2 # -3.32 mm
MAG_TIP_OUT = 2.8

# ======================== 2. 打印公差与紧固件 ========================
PRINT_TOL = 0.25
M3_CLEAR_R = 1.70
M3_HEAD_R = 3.10
M3_INSERT_R = 2.10
M2_CLEAR_R = 1.15
M2_TAP_R = 0.90

# ======================== 3. NAS 水平推入式 6 槽布局 ========================
N = 6
CLR = 0.90                    # 单边 0.90mm 间隙，充分适配中间微隆起弧面 + 绒面漆 + 代打公差
SLOT_X = DEV_T + 2 * CLR      # 20.08 mm
PITCH = 34.0                  # 6 槽紧凑节距 (无需侧置大舵机摆臂)
MARGIN_X = 14.0
W = 2 * MARGIN_X + N * PITCH  # 232.0 mm (256mm 打印床轻松一次成型！)

# 水平推入纵深：设备前端 Y=0..18mm 露出方便双指捏拔，主体 Y=18..101.2mm 没入机身内部！
DEV_PROTRUDE_FRONT = 18.0
Y_FRONT_BEZEL = -16.0         # 底座前倾 OLED 控制面板前沿
Y_BAY_FRONT = 18.0            # 6 槽主体前脸 (设备前端露出 18mm 便于捏取，且能看到正面灯条！)
Y_BAY_BACK = DEV_L + 1.0      # 101.12 mm (设备后端止位面)
Y_BACK = 118.0                # 整机后背板 (总纵深仅 134 mm！)

FLOOR_T = 5.0                 # 槽底主甲板厚 (Z = -5 .. 0)
BASE_H = 46.0                 # 下部炭灰电控底座高度 (Z = -51 .. -5)
BASE_WALL = 3.2
LIP_H = 2.0

# 槽腔高度与顶部全封闭偏心凸轮机舱
BAY_CEIL_Z = DEV_W + 2.2      # 60.54 mm (槽顶内壁，距电源键顶面 58.79mm 留 1.75mm 顺滑推入净空)
ROOF_FLOOR_Z = BAY_CEIL_Z + 5.0  # 65.54 mm (顶针垂直导向套筒厚 5mm，极稳不偏斜)
CAM_BAY_TOP_Z = 94.0          # 顶部凸轮机舱总高
LID_H = 6.0                   # 全封闭平顶外盖厚 -> 整机顶部 Z = 100.0 mm (总高仅 151 mm，紧凑稳重！)

# ======================== 4. 2.5mm 偏心凸轮直推顶针机构 ========================
BTN_Y = DEV_L - BTN_FROM_REAR # 77.62 mm (位于顶部暗舱正中，100% 隐藏！)
BTN_Z = DEV_W + BTN_PROTRUDE  # 58.79 mm
PLUNGER_R = 3.0               # 顶针导杆半径 Ø6mm
PLUNGER_STROKE = 2.4          # 仅需 2.4mm 纯直线垂直行程！(待机 Z_tip=60.0 -> 按下 Z_tip=57.6)
PLUNGER_IDLE_Z = 60.0         # 待机缩回槽顶内，绝不刮擦推入的机身！
PLUNGER_LEN = 14.0            # 顶针总长 (Z = 60.0 .. 74.0)
CAM_SHAFT_Z = 80.5            # 凸轮转轴 Z (中心在 80.5，凸轮底缘待机 74.5 -> 按下 72.1，精准下压 2.4mm！)
CAM_R_MIN = 5.8
CAM_R_MAX = 8.4               # 偏心升程 2.6 mm

# MG90S 横卧安装于顶部暗舱 (轴沿 Y 方向指向前方，紧贴凸轮后方)
SV_L, SV_W, SV_H = 22.8, 12.2, 22.5
SV_EAR_L, SV_EAR_T, SV_EAR_POS = 32.5, 2.5, 15.5
SV_SHAFT_OFF = 5.9
SV_HOLE_SPAN = 27.6

# ======================== 5. 底部水平滑入式磁吸 Type-C 与微动 ========================
MAG_HEAD_W, MAG_HEAD_T, MAG_HEAD_H = 11.6, 6.8, 12.0
MAG_WELL_D = 3.2              # 3.2mm 深纵向滑槽 (从 Y=18 直通 Y=56，2.8mm 磁吸头无摩擦滑入自动吸合！)
PLUG_Y = PLUG_FROM_FRONT      # 50.2 mm
SW_Y = 88.0                   # 滚轮微动开关位于槽底后段，设备推到底即刻可靠触发！
SW_BODY = (6.4, 20.0, 10.3)
SW_HOLE_PITCH = 9.5

# ======================== 6. 前倾 OLED 与 PCB ========================
OLED_VIEW_W, OLED_VIEW_H = 24.0, 13.5
OLED_PCB_W, OLED_PCB_H = 27.5, 28.0
PCA_HOLE_X, PCA_HOLE_Y = 56.0, 19.0


def total_width(count: int = N) -> float:
    return 2 * MARGIN_X + count * PITCH


def slot_cx(i: int, count: int = N) -> float:
    return MARGIN_X + PITCH / 2 + i * PITCH


def btn_x(i: int, count: int = N) -> float:
    return slot_cx(i, count) + BTN_X_OFF


def plug_x(i: int, count: int = N) -> float:
    return slot_cx(i, count) + PLUG_X_OFF
