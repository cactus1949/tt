"""WifiRack v1.0 极简一体化 6 槽定时唤醒工作站 — 核心参数定义 (单位: mm)。"""

# 设备尺寸 (华为随行 WiFi 3 Pro 实测包络)
DEV_L, DEV_W, DEV_T = 100.0, 58.2, 18.47
# 电源键中心距后端 23 mm，长 11.4 mm，宽 4.4 mm，突出 0.4 mm
BTN_FROM_REAR = 23.0
BTN_LEN, BTN_FACE, BTN_PROTRUDE = 11.4, 4.4, 0.4

# 槽位与整机布局 (默认一体式 6 槽，228 mm 宽，256mm 打印床可一次成型；改 N 可参数化扩展)
N = 6
CLR = 0.8  # 单边间隙从 0.5mm 放宽至 0.8mm，适配 PETG 缩水与丝滑垂直取放
SLOT_X = DEV_T + 2 * CLR   # 20.07 mm
SLOT_Y = DEV_L + 2 * CLR   # 101.60 mm
PITCH = 34.0               # 6 槽节距
MARGIN_X = 12.0            # 左右侧边收口厚度
W = 2 * MARGIN_X + N * PITCH  # 228.0 mm

# 前后纵深与高度
Y_FRONT = -24.0            # 前倾控制面板最前沿 (容纳 0.96" OLED + 实体键 + 6 颗状态灯)
Y_SPINE_FRONT = SLOT_Y + 1.4  # 103.0 mm (统一后脊前壁，完全位于槽位后方，零遮挡垂直取放)
Y_BACK = 138.0             # 后背板位置 (整机纵深 162 mm)
FLOOR_T = 4.0              # 槽底板厚
BASE_H = 38.0              # 下部炭灰电控底座高度 (Z = -42 .. -4)
BASE_WALL = 3.0            # 底座壁厚
FRONT_LIP_H = 14.0         # 前沿低唇高度，方便手指捏取设备
DIVIDER_H = 28.0           # 槽间隔墙高度 (顶部带 2.5mm 45° 喇叭口导向倒角)
SPINE_H = 104.0            # 统一后脊机舱总高 (隐藏全部 6 颗舵机与收起的压指)

# 按键与隐形压指运动学 (绕 X 轴在 Y-Z 平面摆动)
BTN_Y = CLR + DEV_L - BTN_FROM_REAR  # 77.8 mm
BTN_Z = DEV_W + BTN_PROTRUDE         # 58.6 mm
SHAFT_Y = 111.0                      # 舵机转轴 Y (完全藏在后脊内)
SHAFT_Z = 64.0                       # 舵机转轴 Z
ARM_LEN = SHAFT_Y - BTN_Y            # 33.2 mm
PAD_DROP = SHAFT_Z - BTN_Z           # 5.4 mm
PAD_T = 1.6                          # 硅胶触头厚度
PAD_R = 2.4                          # 硅胶触头半径
REST_DEG = -95.0                     # 待机完全缩回后脊内部
PRESS_DEG = 1.5                      # 按下微过行程，硅胶垫柔性贴合

# MG90S 金属齿舵机包络 (轴沿 X 方向)
SV_L, SV_W, SV_H = 22.8, 12.2, 22.5
SV_EAR_L, SV_EAR_T, SV_EAR_POS = 32.5, 2.5, 15.5
SV_SHAFT_OFF = 5.9

# 底部磁吸 Type-C 底座包络 (通用圆头/椭圆磁吸头，免插拔应力)
MAG_HEAD_W = 11.6          # 磁吸头沿 Y 宽度
MAG_HEAD_T = 6.8           # 磁吸头沿 X 厚度
MAG_HEAD_H = 12.0          # 磁吸头深度
MAG_TIP_PROTRUDE = 0.6     # 磁吸触点微露槽底，设备落座自动吸合
PLUG_Y = SLOT_Y / 2        # 50.8 mm

# 滚轮微动开关 (在位检测)
SW_Y = 24.0
SW_BODY = (6.4, 20.0, 10.3)

# 前置 0.96 寸 SSD1306 OLED 屏幕 (居中偏左或居中置于前倾面板)
OLED_W, OLED_H = 27.0, 14.5
OLED_CX = W * 0.5 - 12.0   # 居中略偏左，右侧配一枚实体多功能按键
BTN_UI_CX = W * 0.5 + 16.0


def slot_cx(i: int) -> float:
    return MARGIN_X + PITCH / 2 + i * PITCH
