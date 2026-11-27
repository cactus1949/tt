"""WifiRack v5.2 (实机镜像修正 + 前低后高阶梯易取槽口 + 四角 M3 螺丝零缝合盖 + 双弹簧防脱滑块 + 纯 2×欣薇 Hub) 参数定义：
- 实机 WiFi 3 Pro 单槽实测后一次性全面定型：
  1) 修正实机手性镜像：设备改为【正面朝右 (+X 刚性基准壁)、背面电池盖朝左 (-X 双弹簧防脱滑块)】！
     Type-C 偏右 (+3.32mm) 对齐前壁居中 Z=53.4mm，电源键偏右 (+3.00mm) 自然落回下方 Z_REL=22.5mm，与实机 100% 吻合！
  2) 拿取手感翻倍（前低后高阶梯控制台）：6 槽主体与前盖顶面降至 SLOT_TOP_Z = 81.5mm，随身 Wi-Fi 外露由 10.8mm 暴增至 21.8mm（完整露出圆角下 11mm 平直机身，单手秒拔！）；后排 UKey 高台与左侧电控仓保持 BODY_TOP_Z = 92.5mm，全隐藏域能母座与 1B 磁吸仓 0 改动！
  3) 收紧槽位松紧度：Y 向间隙由 0.70 -> 0.40mm/边 (SLOT_Y=59.14mm)，+X 正面基准壁贴合至 9.65mm，配合左侧 -X 双不锈钢轻压簧防脱滑块 (13.6..18.6mm)，厚薄双机均零晃动！
  4) 前/后盖彻底取消易留大缝的燕尾弹片扣：改为齐平沉头 M3×8 螺丝直锁热熔螺母 + 内嵌止口挡光唇 + 取消对接面 V 型倒角，合盖严丝合缝！
  5) 砍掉多余方案 B (Hub C)，纯 2 块已购欣薇 1 拖 4 Hub（Hub A 口 1 直挂内置绿联 AX900 零级联，其余 6 口接 UKey）！
"""
from v40_params import *  # noqa: F401, F403

# ======================== 0. v5.2 实机实测修正的核心主尺寸 ========================
BODY_TOP_Z = 92.5             # 后排 UKey 高台 + 左侧电控仓高度 (隐藏域能耳朵 & 1B 磁吸仓不变!)
SLOT_TOP_Z = 81.5             # 中排 6 槽主体 + 前盖下沉高度 -> Wi-Fi 顶部 (103.32) 外露高达 21.8mm，单手轻松捏拔!

# 镜像翻转：正面朝右 (+X 基准壁)，背面朝左 (-X 双弹簧滑块)，左右边距对调 (总宽仍精确 252.0 mm!)
MARGIN_L_SLOT = 5.5           # 槽 1 左侧余量 (保证槽 1 左侧 -X 滑块腔距左壁 X=46.2 仍留 2.6mm 实壁 + MG90S 留 1.25mm!)
MARGIN_R = 2.5                # 槽 6 右侧余量 (保证槽 6 +X 磁吸压扣距右内壁 X=248.8 留 0.78mm 零干涉!)
W = SIDE_W + MARGIN_L_SLOT + N * PITCH + MARGIN_R  # 252.0 mm

# 收紧 Y 向松紧度 (单边 0.70 -> 0.40mm，消除单槽实测偏松感，依然 100% 物理防呆!)
CLR_Y = 0.40
SLOT_Y = DEV_W + 2 * CLR_Y    # 59.14 mm (Y_CAM_WALL 保持 64.74mm 不动 -> 后壁微厚至 5.60mm，后舱坐标零变动!)
Y_SLOT_BACK = SLOT_Y          # 59.14 mm
PLUNGER_IDLE_Y = Y_SLOT_BACK  # 59.14 mm (顶针轴同步加长 0.60mm 至 20.10mm，0° 待机依然退入后壁 0.15mm!)
PLUNGER_LEN = 20.10

# 实机翻转 180° 后的精确接口与按键偏心 (+X 右侧 = 正面基准侧!)
BTN_X_OFF = -(6.14 - DEV_T / 2)   # +3.00 mm (偏右正面基准侧，电源键自然落于下方 Z_REL=22.5mm!)
PLUG_X_OFF = -(5.82 - DEV_T / 2)  # +3.32 mm (偏右正面基准侧，Type-C 位于前立面 Z_REL=50.2mm!)
SW_X_OFF = +1.50                  # 底部 KW11-3Z-2 微动右移 +1.50mm 向正面基准壁靠齐，厚薄机平底 100% 居中稳踩!

# 槽截面收紧 (+X 正面基准壁紧贴 9.65mm 消晃动，-X 背面留 10.10mm 给弧形电池盖与滑块!)
SLOT_HALF_POS_MID = 9.65
SLOT_HALF_POS_END = 9.00
SLOT_HALF_NEG_MID = 10.10
SLOT_HALF_NEG_END = 9.20


def slot_cx(i: int) -> float:
    return SIDE_W + MARGIN_L_SLOT + PITCH / 2 + i * PITCH


def btn_x(i: int) -> float:
    return slot_cx(i) + BTN_X_OFF


def plug_x(i: int) -> float:
    return slot_cx(i) + PLUG_X_OFF


def sw_x(i: int) -> float:
    return slot_cx(i) + SW_X_OFF


# ======================== 1. 顶面全隐藏嵌入式 6× 域能带耳 USB-A 母座 (位于 Z=92.5 后排高台!) ========================
UKEY_Y = 84.5
USBA_SKIN_T = 1.6
USBA_SLOT_X = 6.2
USBA_SLOT_Y = 13.6
USBA_POCKET_X = 11.4
USBA_POCKET_Y0 = Y_CAM_WALL
USBA_POCKET_Y1 = 105.2
USBA_EAR_CY = 14.75
USBA_EAR_ADJ = 0.50
USBA_EAR_R = 1.65
USBA_FLANGE_X = 10.8
USBA_FLANGE_Y = 38.5
USBA_FLANGE_T = 6.2
USBA_BODY_DEPTH = 23.0
USBA_TAIL_TRIM = 3.5

# ======================== 2. 后盖内壁：纯 2× 欣薇 1拖4 Hub (砍掉方案 B!) + 内置绿联 AX900 (紧邻 Hub A 口 1!) ========================
# 最优扁平 2 级拓扑：背板 Type-C -> Hub A (1级，口 1 直挂左侧紧邻的绿联 AX900 零级联掉线！口 2-3 接 UKey#1-2，口 4 级联 Hub B) -> Hub B (2级，接 UKey#3-6)
HUB_BAY_X0 = 130.0            # 避开背板 Type-C 内沉台 (X=103.5..128.5) 留足 1.5mm 净空!
HUB_BAY_X1 = 222.0            # 距右侧背盖 M3 锁柱 (X=245.5) 留足 18mm 净空!
HUB_BAY_Z0 = 41.5             # 高出舵机梁 M3 螺丝头 39.0mm 足足 2.5mm!
HUB_BAY_Z1 = 76.5
HUB_A_CX = 152.0              # 欣薇 1 拖 4 主板 A (X=132..172)：口 1 直连左侧绿联 AX900，口 2-3 接 UKey 1-2，口 4 级联 B!
HUB_B_CX = 197.0              # 欣薇 1 拖 4 副板 B (X=177..217)：口 1-4 接 UKey 3-6!
HUB_CZ = 56.5
HUB_W = 40.0
HUB_H = 30.0
HUB_T = 1.6
HUB_TAPE_T = 1.5

# 后盖左中段全隐藏「绿联 AX900 (CM762) 迷你无线网卡内置仓」(紧邻 Hub A 口 1 短线直连零掉盘，且完整让出右端 X=245.5 背盖螺丝柱!)
NIC_CX = 85.0                 # X = 72.7..97.3 mm，避开左端 X=52.5 螺丝柱与 X=116 背板 Type-C 口!
NIC_BAY_W = 22.0
NIC_WALL_T = 1.3
NIC_Z0 = 41.8
NIC_Z1 = 83.5
NIC_POCKET_D = 1.2
NIC_GUIDE_D = 4.8
NIC_WIRE_NOTCH_W = 10.0
NIC_SOCK_W = 16.0
NIC_SOCK_T = 7.5
NIC_SOCK_H = 14.5
NIC_BODY_W = 17.4
NIC_BODY_T = 8.6
NIC_BODY_H = 21.0

# ======================== 3. 背板全隐藏嵌入式 Type-C 上行口 (X=116.0, Z=72.0，位于 AX900 与 Hub A 正中!) ========================
UPLINK_X = 116.0
UPLINK_Z = 72.0
UPLINK_SKIN_T = 1.6
UPLINK_SLOT_W = 9.6
UPLINK_SLOT_H = 4.0
UPLINK_POCKET_W = 25.8
UPLINK_POCKET_H = 11.2
UPLINK_EAR_CX = 8.60
UPLINK_EAR_R = 1.15
UPLINK_FLANGE_W = 25.0
UPLINK_FLANGE_H = 10.4
UPLINK_FLANGE_T = 5.3
UPLINK_IN_RIGID = 21.2
UPLINK_IN_TAIL = 8.5

# ======================== 4. 示意标准 USB-A UKey 实体参考尺寸 ========================
UKEY_BODY_X = 9.5
UKEY_BODY_Y = 20.0
UKEY_BODY_H = 46.0

# ======================== 5. 左侧电控仓顶面 (Z=92.5mm，100% 沿用 v5.0 零改动!) ========================
OLED_CY = 8.0
BTN_UI_CY = 33.5
SIDE_DOOR_TOP_SCREW_Z = BODY_TOP_Z - 15.5

MAG_TRAY_CX = 22.0
MAG_TRAY_Y0 = 41.2
MAG_TRAY_Y1 = 67.2
MAG_TRAY_HALF_W = 14.5
MAG_TRAY_FLOOR_Z = 76.00
MAG_TRACK_Y1 = 104.8
MAG_TRACK_BOT_HALF = 15.50
MAG_TRACK_TOP_HALF = 13.50
MAG_DOVETAIL_H = 2.00

MAG_LID_RECESS = 0.40
MAG_LID_T = 4.00
MAG_LID_CLR_XY = 0.25
MAG_LID_CLR_Z = 0.20
MAG_LID_LEN = 35.6
MAG_LID_STROKE = 27.6

MAG_LID_Z_TOP = BODY_TOP_Z - MAG_LID_RECESS
MAG_LID_Z_BOT = MAG_LID_Z_TOP - MAG_LID_T
MAG_TRACK_FLOOR_Z = MAG_LID_Z_BOT - MAG_LID_CLR_Z

MAG_DISC_D = 6.0
MAG_DISC_H = 3.0
MAG_POCKET_R = 3.15
MAG_POCKET_DEPTH = 3.15
MAG_DECK_SKIN = 0.80
MAG_DECK_XS = (MAG_TRAY_CX - 7.5, MAG_TRAY_CX + 7.5)
MAG_LID_Y_LOCAL = 31.15
MAG_CLOSE_Y = MAG_TRAY_Y0 + 0.15 + MAG_LID_Y_LOCAL
MAG_OPEN_Y = MAG_CLOSE_Y + MAG_LID_STROKE
MAG_BARRIER_Y = (MAG_CLOSE_Y + MAG_OPEN_Y) / 2.0
MAG_TRAY_MAG_Y = 54.50

# ======================== 6. 前盖顶沿 (Z=81.5mm 下沉控制台!) 6× HL12C Ø12mm 3V 绿灯按键 + 内置 MCP23017 ========================
HL12C_TOP_Y = -15.0
HL12C_HOLE_R = 6.15
HL12C_BEZEL_R = 7.75
HL12C_BEZEL_H = 5.80
HL12C_CAP_R = 6.10
HL12C_DOME_H = 2.67
HL12C_THREAD_R = 5.95
HL12C_THREAD_L = 10.90        # 壳内深 10.9 + 插片 3.7 = 14.6mm -> 焊脚底 Z=66.9 高出磁吸压扣 63.4mm 足足 3.5mm!
HL12C_PIN_L = 3.70
HL12C_NUT_AF = 14.0
HL12C_NUT_T = 2.80
HL12C_RELIEF_D = 1.40

MCP_CX = 152.0                # 位于槽 3 (135.5) 与槽 4 (168.5) 正中
MCP_CZ = 52.5                 # Z = 42.0..63.0mm (低于开关焊脚 66.9mm 足足 3.9mm，Y=-22..-17.2 距磁吸压扣 -15.4 留足 1.8mm!)
MCP_W = 26.0
MCP_H = 21.0
MCP_T = 1.60
MCP_TAPE_T = 1.50

# ======================== 7. v5.3 一体整壳四边全包内嵌纯平盖板 + 齐平沉头 M3×8 螺丝位 ========================
# 主体四边自带 3.2~3.6mm 实体边框与内嵌止口，纯平 4mm 盖板留单边 0.25mm 间隙齐平落入框内！
PLATE_CLR = 0.25              # 纯平内嵌盖板四周装配间隙 (背后有内止口挡光，齐平入框顺滑不卡!)
FRONT_WIN_X0 = SIDE_W + SEAM_GAP + 3.2   # 49.4 mm (左边框宽 3.2mm)
FRONT_WIN_X1 = W - 3.6                   # 248.4 mm (右边框宽 3.6mm，避开外角 C3.0 倒角!)
FRONT_WIN_Z0 = 3.2                       # 底边框厚 3.2mm
FRONT_WIN_Z1 = SLOT_TOP_Z - 3.2          # 78.3 mm (顶边框厚 3.2mm = 一体整壳按钮顶板!)

BACK_WIN_X0 = SIDE_W + SEAM_GAP + 2.6    # 48.8 mm (完整让出舵机横梁 + 槽 1 MG90S 左耳 49.45mm 平推滑入!)
BACK_WIN_X1 = W - 3.6                    # 248.4 mm (右边框宽 3.6mm，完整让出槽 6 MG90S 右耳 246.75mm!)
BACK_WIN_Z0 = 3.2                        # 底边框厚 3.2mm
BACK_WIN_Z1 = BODY_TOP_Z - 3.2           # 89.3 mm (顶边框厚 3.2mm = 一体整壳 UKey 顶板!)

# 前内嵌纯平板 6 颗齐平沉头 M3×8 螺丝 (上 3 + 下 3 对称锁紧，全部避开 HL12C 螺母、MCP23017 与前左过线窗!)
FRONT_COVER_SCREWS = (
    (54.0, 10.5),
    (54.0, 68.5),
    (150.5, 10.5),
    (150.5, 71.5),
    (243.8, 10.5),
    (243.8, 68.5),
)
# 后内嵌纯平板 6 颗齐平沉头 M3×8 螺丝 (上 3 + 下 3 对称锁紧，全部避开 UKey 母座、AX900、2×Hub 与舵机平推通道!)
BACK_COVER_SCREWS = (
    (54.0, 10.5),
    (54.0, 82.0),
    (153.5, 10.5),
    (153.5, 82.0),
    (243.8, 10.5),
    (243.8, 82.0),
)
# 单槽快速试打件边界 (X = 46.2 .. 88.5mm，右边框 85.3..88.5mm，四角内嵌 M3 沉头螺丝!)
TEST_1SLOT_X1 = 88.5
TEST_1SLOT_WIN_X1 = TEST_1SLOT_X1 - 3.2  # 85.3 mm
TEST_1SLOT_FRONT_SCREWS = ((54.0, 10.5), (54.0, 68.5), (80.7, 10.5), (80.7, 68.5))
TEST_1SLOT_BACK_SCREWS = ((54.0, 10.5), (54.0, 82.0), (80.7, 10.5), (80.7, 82.0))

# ======================== 8. v5.2 工业级「-X 背面 45° 燕尾防脱滑块 + 双不锈钢轻压簧」 ========================
# 注意：镜像翻转后，设备正面靠右侧 (+X)，背面电池盖朝左侧 (-X) -> 双弹簧防脱滑块位于每槽左侧 (-X 壁)!
CLAMP_Y_CENTER = 30.0         # 居中于 59.14mm 槽深正中!
CLAMP_WIN_HALF_Y = 7.80       # 槽壁前窗宽 15.6mm (Y=22.2..37.8)
CLAMP_DT_FLARE = 3.20         # 45° 防脱燕尾单边展开 3.2mm (X=-10.2..-13.4 -> 宽 22.0mm, Y=19.0..41.0)
CLAMP_SLIDER_CLR = 0.40       # 滑块单边顺滑间隙 0.40mm
CLAMP_NOSE_X_NOM = 4.40       # 滑块标称接触面距槽心距离 (位于 c - 4.40，距 +9.14 正面基准净宽 13.54mm -> 通吃 14.0..18.5mm!)
CLAMP_DT_X0 = 10.20           # 45° 燕尾前止位面 & 弹簧杯底面 (距鼻端 5.8mm 实心壁; 弹簧自由态压至 9.00mm, 3 Pro 压至 4.26mm!)
CLAMP_DT_X1 = CLAMP_DT_X0 + CLAMP_DT_FLARE  # 13.40 mm (满压 3 Pro +4.74 -> 18.14 < 19.20 留 1.06mm 净空!)
CLAMP_PKT_X1 = 19.20          # 弹簧背壁距槽心距离 (槽 0 距左壁 46.2 留 2.60mm 实壁，邻槽间留 4.15mm 实壁!)
CLAMP_Z_BOT = 0.50            # 滑块底面 Z (由底板防脱止退立柱承托!)
CLAMP_Z_TOP = 64.50           # 滑块顶面 Z (适配 SLOT_TOP_Z=81.5mm 下沉槽口，仍高出磁吸口 53.4mm 足足 11mm!)
CLAMP_PKT_Z_TOP = 65.00       # 腔体竖直段顶界 (45° 封顶至 Z=75.2 < 81.5mm，顶面仍剩 6.3mm 纯白实心顶!)
CLAMP_SPRING_ZS = (26.0, 52.0)  # 上下双 0.4×8×10 弹簧中心 Z (下正对电源键 25.7，上正对 Type-C 53.4!)
CLAMP_SPRING_CUP_R = 4.35     # Ø8.7mm 弹簧定位沉孔 (通吃 0.4/0.5/0.6 × 8 × 10 mm 不锈钢轻压簧!)
CLAMP_SPRING_PIN_R = 2.60     # Ø5.2mm 中心防弯导向柱 (高 2.8mm 止于 13.0 < 13.40!)
CLAMP_STOP_POST_Y0 = 35.8     # 底板防脱止退立柱 Y 区间 (在 4010 风扇 Y≤34.0 后方 1.8mm，且远离微动!)
CLAMP_STOP_POST_Y1 = 40.6

# ======================== 9. 防旋转双键位胶囊顶针 + 实尺寸对比模型 ========================
PAD_CAP_W = 4.60
PAD_CAP_Z_BOT = -2.30         # Z_REL = 20.2mm
PAD_CAP_Z_TOP = 4.90          # Z_REL = 27.4mm (同步命中 3 Pro 22.5mm & WiFi 3 27.0mm!)

DEV_WIFI3_T = 16.20           # 随行 WiFi 3 New (E5576-820, 2400mAh Type-C, Powered by HarmonyOS)
DEV_WIFI3_THIN_T = 14.00      # 随行 WiFi 3 薄款 (E5576-855, 1500mAh)
DEV_WIFI3_BTN_Z_REL = 27.0
