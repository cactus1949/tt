"""WifiRack v6.0 终极定型版参数定义：
1. 左侧全高打通无缝一体炭灰主框架 (`v6_charcoal_frame`, 249.5 × 137.0 × 176.0 mm，适配 Bambu Lab X2D 一次成型！)：
   - 左侧电控仓从底至顶全高贯通 (Z = -60.5 .. +108.8 mm)，配一整块全高纯平无横缝左侧门板 (`v6_side_door_full`)；
   - 外部左/前/右/后炭灰外立面零多层横缝；底部配一块平放 0 支撑快拆电源托盘 (`v6_psu_bottom_tray`)；
   - 全机唯一总开关 = 下层背面三合一 IEC320 C14 (带 220V 红总开关 + 10A 保险丝)，上层背板彻底干净无冗余开关与外露 XT60；
   - 5.2V 16AWG 全内置经底部低压拱窗直进打通的左侧电控仓，仓内宽裕放置隐藏 XT60 + MCP23017 + DS3231！
2. 6 槽全面升级 `mag-latch-demo` 路线 A（法向退磁 + 钢滚钢自锁 C 钩跷跷板 + 前置 TPU 按压弹出键！）：
   - SLOT_FLOOR_Z 抬高至 12.0 mm，SLOT_TOP_Z = 104.0 mm，后排高台 & 侧仓顶面 BODY_TOP_Z = 112.0 mm；
   - 按下前置 TPU 压柄 → 紧凑蓝滑块沿双 Ø3 钢导杆法向退让 5.8 mm 彻底脱磁 → C 钩钢滚钢自锁并把随身 WiFi 顶起 +12.3 mm（外露 20.4 mm 秒拔）！
   - 插入 WiFi 坐底 → 自动压下跷跷板解锁 → 240W 磁吸头水平直吸对接 + 同步触发底部微动开关！
"""
import math
from v41_params import *  # noqa: F401, F403

# ======================== 1. v6.0 终极一体整机外轮廓 (适配 Bambu X2D 256×256×256!) ========================
V6_W = 254.0                  # 总宽 254.0 mm (X2D 单喷嘴 256mm 轻松平放; 槽 6 路线 A 右壁厚达 6.08mm!)
V6_SIDE_W = 44.5              # 左侧全高打通炭灰电控仓宽度 (X = 0..44.5; 门厚 4.5 + 内腔 36.8 + 右壁 3.2)
V6_SIDE_DOOR_T = 4.5
V6_MARGIN_L_SLOT = 5.3        # 槽 1 左侧余量 (左侧滑块腔距左壁 44.7 留 2.40mm 实壁!)
V6_PITCH = 33.0               # 保持 33.0mm 黄金节距 (相邻 MG90S 留 0.7mm, 相邻路线 A 机构墙厚 6.4mm!)
V6_MARGIN_R = 6.2             # 44.5 + 5.3 + 6*33.0 + 6.2 = 254.0 mm!

V6_Y_FRONT = -29.0            # 适配路线 A 20.2mm 前机械舱 (较 v5.3 仅深 +3.0mm!)
V6_Y_FRONT_INNER = -25.0      # 4.0mm 纯平内嵌前板内表面
V6_Y_FRONT_WALL = -4.8        # 路线 A 前机械舱后导向壁
V6_Y_SLOT_FRONT = 0.0
V6_Y_SLOT_BACK = SLOT_Y       # 59.14 mm
V6_Y_CAM_WALL = Y_CAM_WALL    # 64.74 mm
V6_Y_BACK_INNER = 104.0
V6_Y_BACK = 108.0             # 总纵深 137.0 mm (X2D 双喷嘴 235.5mm 区域内游刃有余!)

# ======================== 2. 抬高后的 Z 高度体系 (匹配路线 A 12.0/104.0 + 无缝一体底舱!) ========================
V6_FOOT_H = 4.5               # 4.5mm 低矮 TPU 减震脚垫
V6_PSU_Z0 = -64.0             # 底座外底面 Z = -64.0
V6_GROUND_Z = V6_PSU_Z0 - V6_FOOT_H  # -68.5 mm
V6_TRAY_T = 3.5               # 底部平放 0 支撑快拆电源托盘厚度 (-64.0 .. -60.5)
V6_TRAY_TOP = V6_PSU_Z0 + V6_TRAY_T  # -60.5 mm
V6_PSU_RIB_H = 1.0            # 托盘上 1.0mm 散热筋 -> PSU 坐落于 Z = -59.5 .. -29.5!
V6_PSU_Z_BASE = V6_TRAY_TOP + V6_PSU_RIB_H  # -59.5 mm

V6_THERMAL_BOT = -28.0        # 3.5mm 一体实心隔热顶板底面 (距 PSU 顶 -29.5 留 1.5mm 热风净空!)
V6_THERMAL_TOP = -24.5        # 前向冷风槽底面
V6_DUCT_TOP = -16.0           # 前向 8.5mm 高隐形冷风槽顶面 (182×8.5mm -> 1440 mm² 进风面积!)
V6_FAN_FLOOR_TOP = -12.5      # 3.5mm 厚风扇安装地板 (-16.0..-12.5); 2× 4010 风扇坐于 Z = -12.5..-2.5!
V6_SPLIT_Z = 0.0              # 唯一双色材质分界线 (下方一体深炭灰主框架 ↔ 上方纯白 6 槽一体整壳!)

# 路线 A (mag_latch_test v2.0) 精准 Z 坐标 (100% 沿用已通过 9 态零干涉验证的参数!)
V6_SLOT_FLOOR_Z = 12.0        # Wi-Fi 坐底高度 (+8.8mm 较 v5.3，为下方 16mm Type-C 公头与 C 钩留足净空!)
V6_SLOT_TOP_Z = 104.0         # 前槽口与 HL12C 按钮顶面 (锁态外露 8.1mm / 弹出态外露 20.4mm!)
V6_BODY_TOP_Z = 112.0         # 后排 UKey 高台 & 左侧全高炭灰电控仓顶面 (总高 180.5mm，X2D 256mm 轻松打印!)
V6_Z_SHIFT = V6_SLOT_FLOOR_Z - SLOT_FLOOR_Z  # +8.80 mm (同步抬高后舱电源键、顶针、凸轮、舵机梁!)
V6_TOP_SHIFT = V6_BODY_TOP_Z - BODY_TOP_Z    # +19.50 mm (同步抬高顶面 OLED、1B 磁吸仓、UKey 高台!)

V6_PLUG_Z = V6_SLOT_FLOOR_Z + 50.2    # 62.2 mm
V6_BTN_Z = V6_SLOT_FLOOR_Z + 22.5     # 34.5 mm (3 Pro 22.5 / WiFi 3 27.0 胶囊触头双命中!)
V6_SERVO_RAIL_TOP_Z = SERVO_RAIL_TOP_Z + V6_Z_SHIFT  # 45.3 mm

# ======================== 3. 路线 A (法向退磁 + 钢滚钢自锁 C 钩跷跷板) 单槽精确参数 ========================
RA_CAV_HALF_X = 13.3          # 单槽前机械舱半宽 13.3mm (总宽 26.6mm，相邻槽间实壁高达 6.4mm!)
RA_ADP_Y_MATED = -2.8         # 240W 竖弯磁吸转接头吸合贴合面
RA_ADP_W, RA_ADP_H, RA_ADP_T = 11.5, 20.6, 6.5
RA_ADP_Z1 = V6_PLUG_Z + 7.4   # 69.6 mm
RA_ADP_Z0 = RA_ADP_Z1 - RA_ADP_H  # 49.0 mm
RA_RETRACT = 5.8              # 法向退让 5.8mm (与 3.9mm 子头拉开 4.7mm 净空!)
RA_KEY_LOCK_DZ = -9.5
RA_KEY_MAX_DZ = -11.5
RA_CAM_SLOPE = RA_RETRACT / (-RA_KEY_LOCK_DZ)  # 0.610526 (31.4° 双向可逆!)
RA_EJECT_LIFT = 12.30         # 弹出锁低位时跷跷板把 WiFi 顶起 +12.3mm (外露 20.4mm 轻松拔取!)

RA_ROD_X = 7.2
RA_ROD_Z = 76.2
RA_SPRING_Z = 76.2
RA_CAR_X = 9.2                # 紧凑蓝滑块半宽 9.2mm (总宽 18.4mm)
RA_CAR_Y_REAR = -12.8
RA_CAR_Y_FRONT = -1.6
RA_CAR_Z0 = 48.5
RA_CAR_Z1 = 81.8              # 距顶面 HL12C 焊脚底 (104 - 14.6 = 89.4) 留足 7.6mm 接线空间!
RA_CAM_PIN_Y0 = -11.3
RA_CAM_PIN_Z = 55.8
RA_BEARING_R = 3.0
RA_BEARING_W = 2.5

RA_PLATE_X0 = 9.6             # 04a/04b 斜槽滑板 (厚 3.4mm, X=±9.6..±13.0 -> 总宽 26.0mm, 单边 0.30mm 间隙!)
RA_PLATE_X1 = 13.0
RA_PLATE_Y0 = -24.75
RA_PLATE_Y1 = -5.05
RA_PLATE_Z0 = 30.2
RA_PLATE_Z1 = 74.0
RA_SLOT_R = RA_BEARING_R + 0.22

RA_BAR_HALF_X = 9.52
RA_BAR_Y0 = RA_PLATE_Y0
RA_BAR_Y1 = -20.4
RA_BAR_Z0 = 33.0
RA_BAR_Z1 = 38.6
RA_CROSS_BOLT_Y = -22.6
RA_CROSS_BOLT_Z = 35.8
RA_CLEVIS_INNER_X = 5.3
RA_CLEVIS_Y0 = -20.6
RA_CLEVIS_Y1 = -12.0
RA_CLEVIS_Z0 = 30.2
RA_TANG_HALF_X = 6.6
RA_TANG_Y0 = -39.5
RA_TANG_Z0 = 33.2
RA_TANG_Z1 = RA_BAR_Z1
RA_FOOT_Z0 = 27.5

RA_SEESAW_PIV_Y = -15.5
RA_SEESAW_PIV_Z = 12.5
RA_SEESAW_DOWN_RAD = math.radians(-25.0)
RA_LOCK_ROLL_Y = -15.0
RA_LOCK_ROLL_Z0 = 33.0
RA_WEAR_PIN_LY = 0.5
RA_WEAR_PIN_LZ = 15.55

RA_HL12C_Y = -16.5            # 顶面 6× HL12C 绿灯按钮 Y 坐标 (精准对准每槽路线 A 机构中心 plug_x!)

# ======================== 4. 下层 LRS-100-5 开关电源 + 分体 220V (已购 KCD1-104 + 纯 IEC C14 两用口!) ========================
PSU_L = 129.0
PSU_W = 97.0
PSU_H = 30.0
PSU_CLR = 0.60
V6_WALL = 4.0
V6_PSU_X0 = 114.0             # 电源右置 (X = 114..243, 距右内壁 250 留 7mm 散热风道!)
V6_PSU_Y0 = -8.5              # Y = -8.5..88.5 (前留 16.5mm, 后留 15.5mm 超宽散热道!)

# 背面分体 220V 组件 (共处 L 型强电隔离舱内，居中 Z = -44.0)：
# 1) 左侧：复用已购 KCD1-104 四脚双刀 6A 250V AC 船型开关 (竖装 O/—，图纸开孔 19.2×13.3 t=1~2mm!)
V6_KCD1_CX = 64.5             # 框 X=57.0..72.0 (远离左螺柱 56.6 与右侧 C14 左耳 73.5!)
V6_KCD1_CZ = -44.0
V6_KCD1_CUT_W = 13.6          # 13.3 + 0.3mm 容差 (竖装宽)
V6_KCD1_CUT_H = 19.5          # 19.2 + 0.3mm 容差 (竖装高)

# 2) 右侧：纯 IEC320 C14 无开关三孔品字座 (同时兼容双耳螺丝款 AC-01 40mm 孔距 + 纯卡扣款两用!)
V6_C14_CX = 98.5              # 本体开孔 X=84.7..112.3 (100% 位于电源左侧 X<114.0，深 47.5mm 空间极其充裕!)
V6_C14_CZ = -44.0
V6_C14_CUT_W = 27.6           # 27.0 + 0.6mm 容差
V6_C14_CUT_H = 20.2           # 19.5 + 0.7mm 容差
V6_C14_SCREW_PITCH = 40.0     # AC-01 标准双耳 M3 螺丝孔距 40.0mm (X = 78.5 & 118.5!)

# ======================== 5. 打通后的全高左侧电控仓内部关键位置 ========================
# 底部低压穿线拱窗 (X=41.3..44.5, Y=18..36, Z=-58..-42 -> 16AWG 直入左侧仓，远离后中 220V L 型隔离墙!)
V6_PWR_ARCH_Y0, V6_PWR_ARCH_Y1 = 18.0, 36.0
V6_PWR_ARCH_Z0, V6_PWR_ARCH_Z1 = -58.0, -42.0

# 仓内隐藏 30A XT60 快拆对插位 (坐落于打通后的左下空闲区，拆下全高侧门触手可及，100% 远离所有上部 PCB!)
V6_INT_XT60_CX = 20.0
V6_INT_XT60_CY = 36.0
V6_INT_XT60_Z_SPLIT = -24.0   # 下黑母头 Z=-35..-24, 上黄公头 Z=-24..-13!

# MCP23017 (移入打通后的左前下区，彻底释放前机械舱空间给 6 套路线 A!)
V6_MCP_X = 35.5               # 贴右内壁 3.5mm 立柱 (X=34.5..36.1)
V6_MCP_CY = -6.0              # Y = -19..+7
V6_MCP_CZ = -22.0             # Z = -32.5..-11.5 (远离所有上层 MOS/INA 与下方 16AWG!)

# 左仓顶面 (OLED + 橙键 + 1B 磁吸推拉仓，与 v5.3 同结构上移至 Z=112.0!)
V6_OLED_CX = 22.8
V6_OLED_CY = 5.5
V6_BTN_UI_CX = 20.5
V6_BTN_UI_CY = 31.0
V6_MAG_TRAY_CX = 21.5

# 双 4010 风扇 (居中于前冷风槽正上方)
V6_FAN_XS = (98.0, 198.0)
V6_FAN_Y = 14.0

# 前/后纯平内嵌板窗口 & 螺丝坐标 (完全避开 6 套路线 A 运动件与 HL12C 螺母!)
V6_FRONT_WIN_X0 = V6_SIDE_W + SEAM_GAP + 3.2   # 47.9 mm
V6_FRONT_WIN_X1 = V6_W - 3.6                   # 250.4 mm
V6_FRONT_WIN_Z0 = 3.2
V6_FRONT_WIN_Z1 = V6_SLOT_TOP_Z - 3.2          # 100.8 mm
V6_FRONT_SCREWS = (
    (52.2, 6.6), (52.2, 95.5),
    (152.1, 6.6), (152.1, 95.5),
    (246.2, 6.6), (246.2, 95.5),
)

V6_BACK_WIN_X0 = V6_SIDE_W + SEAM_GAP + 2.6    # 47.3 mm
V6_BACK_WIN_X1 = V6_W - 3.6                    # 250.4 mm
V6_BACK_WIN_Z0 = 3.2
V6_BACK_WIN_Z1 = V6_BODY_TOP_Z - 3.2           # 108.8 mm
V6_BACK_SCREWS = (
    (52.5, 10.5), (52.5, 101.5),
    (152.1, 10.5), (152.1, 101.5),
    (245.5, 10.5), (245.5, 101.5),
)

# 底部快拆托盘 6 颗齐平沉头 M3×8 螺丝 (沿托盘周圈锁入炭灰框架底沿热熔螺母!)
V6_TRAY_SCREWS = (
    (52.0, V6_Y_FRONT + 8.5), (150.0, V6_Y_FRONT + 8.5), (V6_W - 11.0, V6_Y_FRONT + 8.5),
    (52.0, V6_Y_BACK - 8.5),  (150.0, V6_Y_BACK - 8.5),  (V6_W - 11.0, V6_Y_BACK - 8.5),
)
# 纯白 6 槽主体向下锁至炭灰底座的 4 颗隐藏 M3×10 螺丝 (位于 Z=0 平台前后实心边带!)
V6_UPPER_JOIN_SCREWS = (
    (53.0, V6_Y_BACK - 8.5), (152.1, V6_Y_BACK - 8.5), (V6_W - 11.0, V6_Y_BACK - 8.5),
    (152.1, V6_Y_FRONT + 8.5),
)
# 全高左侧无缝门板 6 颗齐平 M3×8 螺丝 (上 2 + 中 2 + 下 2 严丝合缝!)
V6_SIDE_DOOR_SCREWS = [
    (y, z)
    for y in (V6_Y_FRONT + 7.5, V6_Y_BACK - 7.5)
    for z in (V6_PSU_Z0 + 9.0, 22.0, V6_BODY_TOP_Z - 15.5)
]


def v6_slot_cx(i: int) -> float:
    return V6_SIDE_W + V6_MARGIN_L_SLOT + V6_PITCH / 2.0 + i * V6_PITCH


def v6_plug_x(i: int) -> float:
    return v6_slot_cx(i) + PLUG_X_OFF


def v6_btn_x(i: int) -> float:
    return v6_slot_cx(i) + BTN_X_OFF


def v6_sw_x(i: int) -> float:
    return v6_slot_cx(i) + SW_X_OFF


def v6_feet_xy():
    return [(x, y) for x in (16.0, V6_W - 16.0) for y in (V6_Y_FRONT + 14.0, V6_Y_BACK - 14.0)]
