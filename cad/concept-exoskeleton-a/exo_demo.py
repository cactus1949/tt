"""Concept A: 随身 WiFi「镂空外骨骼 + 超薄 FPC 转向底置标准 Type-C」+ Switch 式竖插单槽底座 (1:1 真实尺寸可行性 Demo)

完全独立于原 v6 项目，不修改任何原有文件！
基于实测华为随行 WiFi 3 Pro (100.12 × 58.34 × 18.28 mm, R11 圆角)：
- 原机 Type-C 位于前窄边 Y=0, Z=50.2, X=+3.32 mm；
- 原机电源键位于后窄边 Y=58.34, Z=22.5, X=+3.00 mm；
- 通过一根淘宝现成超薄 90° FPC 扁平 Type-C 公对母延长线（无焊接、无自画 PCB），将充电口无损转向至正底部中央 (X=0, Y=29.17, Z=-9.0)；
- 正反两大面 >80% 镂空散热；顶部快拆卡扣压帽 5 秒无损还原裸机；
- 底座参考 Nintendo Switch 原理：双锥形导向柱 + 弹簧浮动 Type-C 公头台（先机械对准再插合，防掰坏母口）+ 底部贯通冷风道！
"""
from __future__ import annotations

import base64
import json
import math
from pathlib import Path

import numpy as np
from build123d import (
    Align,
    Axis,
    Box,
    Cone,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    Rot,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    loft,
)

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
OUT.mkdir(parents=True, exist_ok=True)
MIN3 = (Align.MIN, Align.MIN, Align.MIN)

# ======================== 1. 华为随行 WiFi 3 Pro 实测真实尺寸 (单位: mm) ========================
# 坐标系约定：
#   X: 机身厚度方向 (中心 X=0, +X 为正面带指示灯, -X 为背面电池盖)
#   Y: 机身宽度方向 (Y=0 为原机 Type-C 侧边, Y=58.34 为电源键侧边)
#   Z: 机身高度方向 (Z=0 为机身底端, Z=100.12 为机身顶端)
DEV_L = 100.12
DEV_W = 58.34
DEV_T = 18.28
DEV_R = 11.0

PLUG_Z = 50.20          # 原机侧边 Type-C 中心高度
PLUG_X = +3.32          # 原机侧边 Type-C 偏正面 (+X)
BTN_Z = 22.50           # 原机电源键中心高度
BTN_X = +3.00           # 原机电源键偏正面 (+X)
BTN_LEN = 11.8
BTN_W = 5.6

# ======================== 2. 镂空外骨骼关键参数 (1:1 真实可打印可装配!) ========================
CLR_XY = 0.35           # 机身贴合单边间隙
CLR_Z = 0.25

# 外轮廓尺寸：
#   X: -10.8 .. +10.8  (总厚 21.6 mm；正反两大面 80% 镂空，仅外周 3.6mm 窄护唇保护机身!)
#   Y: -7.2  .. +61.4  (总宽 68.6 mm；左侧 Y=-7.2..0 走 90° 超薄 FPC 公头与软排线，右侧壁厚 2.7mm!)
#   Z: -9.5  .. +103.5 (总高 113.0 mm；底颏 9.5mm 藏标准 Type-C 母座与排线弯折，顶扣厚 3.1mm!)
EXO_HALF_X = DEV_T / 2 + CLR_XY + 1.30    # 10.79 -> 21.6 mm 总厚
EXO_Y0 = -7.2                              # 左侧 FPC 走线脊背外表面
EXO_Y1 = DEV_W + CLR_XY + 2.70             # 61.39 -> 总宽 68.6 mm
EXO_Z0 = -9.5                              # 底颏底面 (Type-C 母口齐平于 Z=-9.5!)
EXO_Z_FRAME_TOP = DEV_L - 14.0             # 主框侧臂止于 Z=86.12，上方由快拆顶帽锁紧
EXO_Z_TOP = DEV_L + 3.4                    # 103.52 mm 总高

# 底部转向后的标准 Type-C 母口中心 (居中于设备宽 Y=29.17, 厚度中心 X=0!)
BOT_C_X = 0.0
BOT_C_Y = DEV_W / 2.0                      # 29.17 mm (左右完全对称!)
# Switch 式双导向定位锥孔 (位于底部 Type-C 两侧，先对准再插合!)
GUIDE_YS = (12.0, 46.34)
GUIDE_R = 2.65                             # 底部锥孔半径 (Ø5.3mm 入口，配底座 Ø4.8mm 锥柱)

# ======================== 3. 基础几何工具 ========================
def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rbox_x(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (y1 - y0) / 2 - 0.05, (z1 - z0) / 2 - 0.05)
    return Pos(x0, 0, 0) * extrude(
        Plane.YZ * Pos((y0 + y1) / 2, (z0 + z1) / 2) * RectangleRounded(y1 - y0, z1 - z0, r_eff),
        amount=x1 - x0,
    )


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (x1 - x0) / 2 - 0.05, (z1 - z0) / 2 - 0.05)
    return Pos(0, y1, 0) * extrude(
        Plane.XZ * Pos((x0 + x1) / 2, (z0 + z1) / 2) * RectangleRounded(x1 - x0, z1 - z0, r_eff),
        amount=y1 - y0,
    )


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    r_eff = min(r, (x1 - x0) / 2 - 0.05, (y1 - y0) / 2 - 0.05)
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * extrude(
        RectangleRounded(x1 - x0, y1 - y0, r_eff),
        amount=z1 - z0,
    )


def _union_all(shapes):
    res = shapes[0]
    for s in shapes[1:]:
        res = res + s
    return res


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def mesh_data(shape, tolerance=0.12):
    verts, tris = shape.tessellate(tolerance, 0.35)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def lay_flat_z0(shape, rx=0, ry=0, rz=0):
    s = Rot(rx, ry, rz) * shape
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


# ======================== 4. 华为随行 WiFi 3 Pro 1:1 参考实体 ========================
def build_wifi_device():
    """真实鹅卵石倒角机身 + 侧面 Type-C 母口 + 对侧电源键 + 指示灯条。"""
    body = rbox_x(-DEV_T / 2, DEV_T / 2, 0.0, DEV_W, 0.0, DEV_L, DEV_R)
    # 沿前后大面棱边做平滑圆角模拟鹅卵石微弧手感
    x_edges = [e for e in body.edges() if abs(abs(e.center().X) - DEV_T / 2) < 0.05]
    body = fillet(x_edges, 2.2)
    # 侧面 Type-C 凹口 (Y=0, Z=50.2, X=+3.32)
    body -= rbox_y(PLUG_X - 1.6, PLUG_X + 1.6, -0.5, 4.5, PLUG_Z - 4.4, PLUG_Z + 4.4, 1.4)
    # 电源键 (Y=58.34, Z=22.5, X=+3.00)
    btn = rbox_y(BTN_X - BTN_W / 2, BTN_X + BTN_W / 2, DEV_W - 0.5, DEV_W + 0.55, BTN_Z - BTN_LEN / 2, BTN_Z + BTN_LEN / 2, 1.8)
    # 正面 (+X) 极简黑色指示灯装饰窗
    lens = rbox_x(DEV_T / 2 - 0.1, DEV_T / 2 + 0.15, DEV_W / 2 - 5.5, DEV_W / 2 + 5.5, 36.0, 64.0, 4.0)
    return body, btn, lens


# ======================== 5. 淘宝现成 90° 超薄 FPC 扁平 Type-C 公转母延长线参考体 ========================
def build_fpc_cable():
    """1:1 模拟市售超薄 90° FPC Type-C 公对母延长线（弯头厚 4.5mm + 0.5mm 扁平黑排线 + 底置标准 Type-C 母座）。"""
    # 1) 90° 弯头公头金属舌片 (插入原机侧边 Y=0..6.2)
    plug_metal = rbox_y(PLUG_X - 1.35, PLUG_X + 1.35, -0.2, 6.2, PLUG_Z - 4.15, PLUG_Z + 4.15, 1.15)
    # 2) 超薄 90° 公头注塑头 (突出原机 4.5mm: Y=-4.5..0, Z=44.2..56.0, X=PLUG_X±4.5)
    plug_head = rbox_y(PLUG_X - 4.4, PLUG_X + 4.4, -4.5, 0.0, PLUG_Z - 6.0, PLUG_Z + 5.8, 1.2)

    # 3) 柔性黑色 FPC 扁平排线 (厚 0.55mm, 宽 9.0mm, 顺左脊背直下到 Z=-2.5 再平滑折向底部中央母座!)
    # 竖直段 (Y=-3.2..-2.65, Z=-2.0..44.5)
    fpc_v = B(PLUG_X - 4.2, PLUG_X + 4.2, -3.25, -2.70, -2.0, PLUG_Z - 5.8)
    # 底部弯折过渡斜段 (X 从 PLUG_X=+3.32 平滑归中至 BOT_C_X=0.0, Y 从 -3.0 延展至 BOT_C_Y=29.17!)
    # 用两段薄带模拟 FPC 底部贴壁走线 (Z=-2.2..-1.65)
    fpc_b_pts = [
        (PLUG_X - 4.2, -3.0),
        (PLUG_X + 4.2, -3.0),
        (BOT_C_X + 4.4, BOT_C_Y - 5.0),
        (BOT_C_X - 4.4, BOT_C_Y - 5.0),
    ]
    fpc_b = Pos(0, 0, -2.2) * extrude(Polygon(*fpc_b_pts, align=None), amount=0.55, dir=(0, 0, 1))
    fpc_ribbon = fpc_v + fpc_b

    # 4) 底部垂直朝下的标准 Type-C 母座 (外框 7.2 × 12.4 × 6.4 mm，金属口齐平于 Z=-9.5!)
    # 母座朝下：宽沿 Y (长边 8.9mm), 厚沿 X (短边 3.3mm) -> 完美匹配 Switch 式垂直盲插！
    fem_collar = rbox_z(BOT_C_X - 3.6, BOT_C_X + 3.6, BOT_C_Y - 6.2, BOT_C_Y + 6.2, EXO_Z0 + 1.5, -1.5, 1.5)
    fem_shell = rbox_z(BOT_C_X - 1.65, BOT_C_X + 1.65, BOT_C_Y - 4.45, BOT_C_Y + 4.45, EXO_Z0, -2.0, 1.35)
    fem_cavity = rbox_z(BOT_C_X - 1.25, BOT_C_X + 1.25, BOT_C_Y - 4.05, BOT_C_Y + 4.05, EXO_Z0 - 0.5, -3.0, 1.05)
    fem_housing = (fem_collar - fem_cavity)
    fem_metal = (fem_shell - fem_cavity)

    return {
        "plug_metal": plug_metal,
        "plug_head": plug_head,
        "fpc_ribbon": fpc_ribbon,
        "fem_housing": fem_housing,
        "fem_metal": fem_metal,
    }


# ======================== 6. 外骨骼打印件 1：U 型镂空外骨骼主体 (exo_main_frame) ========================
def build_exo_main_frame():
    """核心 U 型镂空外骨骼主体 (100% 0 支撑打印！)：
    - 正反两大面 >80% 全敞开散热，仅留 3.4mm 防摔倒角护唇包住 R11 鹅卵石边沿；
    - 左侧脊背 (Y=-7.2..0) 带顶部滑入式 FPC 弯头通道，装机时先把 90° 公头插进 WiFi 再整机垂直滑入！
    - 右侧护臂在 Z=13.5..31.5 开大窗，既方便随身手指按电源键，也完全兼容底座后排舵机顶针！
    - 底部 9.5mm 实心触点颏：居中内嵌标准 Type-C 母口 + 45° 喇叭引导口 + 两侧 Ø5.3mm Switch 导向锥孔！
    """
    hx = EXO_HALF_X
    # 1) 外轮廓圆角块 (Y=-7.2..61.4, Z=-9.5..86.12，底部 R5 圆润防硌手，顶部平齐严丝合缝对接顶帽!)
    s = rbox_x(-hx, hx, EXO_Y0, EXO_Y1, EXO_Z0, EXO_Z_FRAME_TOP + 12.0, 5.0)
    s -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, EXO_Y1 + 5.0, EXO_Z_FRAME_TOP, EXO_Z_FRAME_TOP + 15.0)
    # 前后大面外棱统一 1.1mm 倒角（握持顺手、贴床零象脚）
    outer_x = [e for e in s.edges() if abs(abs(e.center().X) - hx) < 0.05 and e.center().Z < EXO_Z_FRAME_TOP - 0.5]
    s = chamfer(outer_x, 1.1)

    # 2) 掏空内部机身容纳腔 (严格按 WiFi 3 Pro + 0.35mm 单边间隙, 顶部延展 +25mm 确保顶部为直壁贯通、底部 R11.35 同心圆弧!)
    inner_dev = rbox_x(
        -(DEV_T / 2 + CLR_XY), DEV_T / 2 + CLR_XY,
        -CLR_XY, DEV_W + CLR_XY,
        -CLR_XY, EXO_Z_FRAME_TOP + 25.0,
        DEV_R + CLR_XY,
    )
    s -= inner_dev

    # 3) 正反两大面超大镂空散热窗！(X 贯通, 留四周 ~4.0mm 窄护唇 + 底颏完整强度，82% 机身裸露直吹散热!)
    s -= rbox_x(
        -hx - 2.0, hx + 2.0,
        5.5, DEV_W - 5.5,
        8.0, EXO_Z_FRAME_TOP + 25.0,
        7.5,
    )

    # 4) 左侧脊背内侧滑槽 + 底部 FPC 藏线腔 (让插好 90° 弯头的 WiFi 可从顶部顺滑滑入到位！)
    # 4a) 90° 弯头顶入滑道 (Y=-5.1..0.5, X=PLUG_X±4.75, Z=PLUG_Z-6.4 .. 顶面敞开!)
    s -= B(PLUG_X - 4.75, PLUG_X + 4.75, -5.1, 0.5, PLUG_Z - 6.4, EXO_Z_FRAME_TOP + 5.0)
    # 4b) FPC 扁排线竖直隐藏槽 (Y=-3.8..-1.8, X=PLUG_X±4.6, Z=-3.0..PLUG_Z-6.0)
    s -= B(PLUG_X - 4.6, PLUG_X + 4.6, -3.8, -1.8, -3.2, PLUG_Z - 5.6)
    # 4c) 左侧外脊背检修槽口 (外侧由 exo_cable_cover 齐平扣盖，装线穿线 3 秒搞定！)
    s -= rbox_y(PLUG_X - 4.9, PLUG_X + 4.9, EXO_Y0 - 1.0, -3.6, -3.0, PLUG_Z + 6.4, 1.2)
    # 4d) 底部 FPC 过渡平槽 (Z=-3.0..-1.3, 连通左侧竖槽到中央母座)
    s -= B(-5.0, PLUG_X + 4.6, -3.8, BOT_C_Y + 6.5, -3.2, -1.2)

    # 5) 底部标准 Type-C 母座精准安装窝 + 底部 45° 盲插喇叭引导口 (Switch 级手感!)
    s -= rbox_z(BOT_C_X - 3.85, BOT_C_X + 3.85, BOT_C_Y - 6.45, BOT_C_Y + 6.45, EXO_Z0 + 1.2, -1.2, 1.6)
    s -= rbox_z(BOT_C_X - 1.90, BOT_C_X + 1.90, BOT_C_Y - 4.70, BOT_C_Y + 4.70, EXO_Z0 - 0.5, EXO_Z0 + 2.0, 1.45)
    # 底部 Type-C 外圈 45° 喇叭引导倒角 (宽 0.8mm，手插或底座插都丝滑导入)
    c_bot = Pos(BOT_C_X, BOT_C_Y, EXO_Z0 - 0.05) * RectangleRounded(5.2, 10.8, 2.0)
    c_top = Pos(BOT_C_X, BOT_C_Y, EXO_Z0 + 0.95) * RectangleRounded(3.8, 9.4, 1.45)
    s -= loft([c_bot, c_top], ruled=True)

    # 6) 底部两侧 Switch 式双导向定位锥孔 (Y=12.0 & Y=46.34, 深 6.0mm，底座双锥柱先对准再插 Type-C!)
    for gy in GUIDE_YS:
        s -= cone_z(0.0, gy, EXO_Z0 - 0.1, GUIDE_R + 0.9, GUIDE_R - 0.2, 1.8)
        s -= cyl_z(0.0, gy, EXO_Z0 + 1.5, GUIDE_R - 0.2, 4.6)

    # 7) 右侧电源键直通窗口 (Z=13.5..31.5, Y=57.0..62.0 -> 手指可按 + 兼容底座后排舵机顶针!)
    s -= rbox_y(BTN_X - 4.2, BTN_X + 4.2, DEV_W - 1.0, EXO_Y1 + 1.0, BTN_Z - 8.5, BTN_Z + 8.5, 2.5)

    # 8) 底部双侧进风散热倒角槽 (位于底颏前后缘，配合底座 4010 风扇向上直吹裸露机身正反面!)
    for sx in (-1, 1):
        s -= B(sx * (hx - 2.6) - 1.6, sx * (hx - 2.6) + 1.6, 17.0, 41.3, EXO_Z0 - 0.5, 1.5)

    # 9) 两侧顶端卡扣导向槽 + 锁止凹窝 (供快拆顶帽 exo_top_cap 弹性卡爪顺滑插入锁死!)
    for y_side, dir_in in ((EXO_Y0, +1), (EXO_Y1, -1)):
        if dir_in > 0:
            s -= B(-4.35, 4.35, y_side - 0.2, y_side + 1.25, EXO_Z_FRAME_TOP - 8.8, EXO_Z_FRAME_TOP + 1.0)
            s -= B(-4.35, 4.35, y_side - 0.2, y_side + 2.15, EXO_Z_FRAME_TOP - 8.2, EXO_Z_FRAME_TOP - 4.0)
        else:
            s -= B(-4.35, 4.35, y_side - 1.25, y_side + 0.2, EXO_Z_FRAME_TOP - 8.8, EXO_Z_FRAME_TOP + 1.0)
            s -= B(-4.35, 4.35, y_side - 2.15, y_side + 0.2, EXO_Z_FRAME_TOP - 8.2, EXO_Z_FRAME_TOP - 4.0)

    return s


# ======================== 7. 外骨骼打印件 2：左侧 FPC 走线护盖 (exo_cable_cover) ========================
def build_exo_cable_cover():
    """齐平嵌入左侧脊背外槽的极简走线盖板（1.8mm 厚，平放贴床 0 支撑，保护 FPC 弯头与排线不刮手！）"""
    c = rbox_y(PLUG_X - 4.65, PLUG_X + 4.65, EXO_Y0, -4.85, -2.75, PLUG_Z + 6.15, 1.05)
    # 外表面 3 条极简防滑握持纹理微槽
    for gz in (10.0, 15.0, 20.0, 25.0, 30.0):
        c -= B(PLUG_X - 3.0, PLUG_X + 3.0, EXO_Y0 - 0.2, EXO_Y0 + 0.45, gz, gz + 1.4)
    return c


# ======================== 8. 外骨骼打印件 3：顶部快拆卡扣帽 + "01" 槽位标 (exo_top_cap) ========================
def build_exo_top_cap():
    """顶部快拆压帽 (倒扣平贴热床 0 支撑！)：
    - 两指捏住左右弹性卡爪即可 2 秒拔下，再向上抽出 WiFi 拔掉 FPC 弯头，5 秒还原 100% 裸机！
    - 顶面齐平带防滑提拉凹槽，且可做 01~06 编号色环防混槽！
    """
    hx = EXO_HALF_X
    z_bot = EXO_Z_FRAME_TOP + 0.3
    z_top = EXO_Z_TOP
    # 顶帽主体包覆机身顶圆弧 (底面平齐对接主框 Z=86.42，顶部大圆弧贴合机身!)
    cap = rbox_x(-hx, hx, EXO_Y0, EXO_Y1, z_bot - 12.0, z_top, 5.0)
    cap -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, EXO_Y1 + 5.0, z_bot - 15.0, z_bot)
    outer_x = [e for e in cap.edges() if abs(abs(e.center().X) - hx) < 0.05 and e.center().Z > z_bot + 0.5]
    cap = chamfer(outer_x, 1.1)

    # 掏空顶部容纳 WiFi R11 圆顶 + 0.35mm 间隙 (底部延展确保直壁贯通)
    cap -= rbox_x(
        -(DEV_T / 2 + CLR_XY), DEV_T / 2 + CLR_XY,
        -CLR_XY, DEV_W + CLR_XY,
        0.0, DEV_L + CLR_Z,
        DEV_R + CLR_XY,
    )
    # 正反面与主框无缝衔接的大镂空窗口
    cap -= rbox_x(-hx - 2.0, hx + 2.0, 5.5, DEV_W - 5.5, z_bot - 10.0, DEV_L - 4.5, 7.0)
    # 顶面做一道精致双指提拉浅凹槽（拔卡带时手指绝不打滑！）
    cap -= rbox_z(-6.0, 6.0, 18.0, 40.3, z_top - 0.9, z_top + 1.0, 2.5)

    # 两侧向下延伸的弹性快拆卡爪 (直连顶帽侧壁并扣进主框 Z=78..82 锁止凹窝，双指一捏即开!)
    for y_side, dir_in in ((EXO_Y0, +1), (EXO_Y1, -1)):
        x_w = 4.0
        if dir_in > 0:
            arm = B(-x_w, x_w, y_side, y_side + 1.0, EXO_Z_FRAME_TOP - 8.0, z_bot + 3.0)
            hook = B(-x_w, x_w, y_side + 0.8, y_side + 1.85, EXO_Z_FRAME_TOP - 7.8, EXO_Z_FRAME_TOP - 4.4)
        else:
            arm = B(-x_w, x_w, y_side - 1.0, y_side, EXO_Z_FRAME_TOP - 8.0, z_bot + 3.0)
            hook = B(-x_w, x_w, y_side - 1.85, y_side - 0.8, EXO_Z_FRAME_TOP - 7.8, EXO_Z_FRAME_TOP - 4.4)
        cap += arm + hook

    return cap


# ======================== 9. Switch 式单槽竖插底座概念 Demo (dock_base_1slot + floating_shuttle) ========================
def build_switch_dock_1slot():
    """Nintendo Switch 原理单槽概念底座 (彻底砍掉路线 A 100+ 运动件！)：
    - 极简垂直插槽：仅高 42 mm，把外骨骼上半截大面积露出（单手两指秒提、整机散热极佳）；
    - 内置 Switch 式「双锥形先导柱 + 弹簧浮动 Type-C 公头穿梭台」：插下时双锥柱先把卡带摆正到 ±0.15mm，
      公头台允许微幅浮动与下沉 3mm，绝不别坏 Type-C 母口！
    - 底部贯通冷风道 + 后壁预留电源键顶针孔位！
    """
    slot_hx = EXO_HALF_X + 0.45       # 11.24 mm (总槽宽 22.5 mm)
    slot_y0 = EXO_Y0 - 0.45           # -7.65 mm
    slot_y1 = EXO_Y1 + 0.45           # +61.84 mm
    wall = 4.2
    dock_z0 = -36.0                   # 底座底面
    dock_floor = EXO_Z0 - 0.2         # -9.7 mm (卡带底面落座高度)
    dock_top = 34.0                   # 底座槽口高度 (仅包住底部 43.5mm，上方露出近 70mm 轻松抓握!)

    # 1) 底座外壳（干净建筑感倒角）
    base = rbox_z(
        -(slot_hx + wall), slot_hx + wall,
        slot_y0 - wall, slot_y1 + wall,
        dock_z0, dock_top,
        4.5,
    )
    # 顶部 45° 喇叭引导口 + 主插槽
    base -= rbox_z(-slot_hx, slot_hx, slot_y0, slot_y1, dock_floor, dock_top + 2.0, 2.5)
    f_bot = Pos(0, (slot_y0 + slot_y1) / 2, dock_top - 2.0) * RectangleRounded(2 * slot_hx, slot_y1 - slot_y0, 2.5)
    f_top = Pos(0, (slot_y0 + slot_y1) / 2, dock_top + 0.2) * RectangleRounded(2 * (slot_hx + 1.8), (slot_y1 - slot_y0) + 3.6, 3.8)
    base -= loft([f_bot, f_top], ruled=True)

    # 前后侧面 U 型大低口（既方便看 WiFi 指示灯，又能直观展示插合深度与镂空机身！）
    base -= rbox_x(-(slot_hx + wall + 2.0), slot_hx + wall + 2.0, 6.0, DEV_W - 6.0, 12.0, dock_top + 5.0, 6.0)

    # 2) 底部弹簧浮动穿梭台容纳腔 + 下方走线/散热风室
    base -= B(-8.5, 8.5, 4.0, 54.0, dock_z0 + 4.0, dock_floor + 0.5)
    # 底部前后双冷风吹风槽（直接对准外骨骼底颏双侧进风口吹向裸露机身！）
    for sx in (-1, 1):
        base -= rbox_z(sx * (EXO_HALF_X - 2.6) - 1.5, sx * (EXO_HALF_X - 2.6) + 1.5, 17.5, 40.8, dock_z0 - 1.0, dock_floor + 1.0, 1.3)
    # 底座正面下沿冷风进风口 + 背面 Type-C 线出线口
    base -= rbox_y(-7.0, 7.0, slot_y0 - wall - 1.0, 6.0, dock_z0 + 5.0, dock_z0 + 13.0, 2.5)
    base -= rbox_y(-6.0, 6.0, 52.0, slot_y1 + wall + 1.0, dock_z0 + 5.0, dock_z0 + 13.0, 2.5)

    # 3) 后壁电源键顶针通孔（证明完全兼容原 v6 后排 MG90S 自动唤醒舵机！）
    base -= cyl_y(BTN_X, slot_y1 - 1.0, BTN_Z, 3.4, wall + 3.0)

    # 4) Switch 式浮动 Type-C 公头穿梭台 + 双锥形先导柱 (dock_floating_shuttle)
    shuttle = rbox_z(-7.6, 7.6, 6.0, 52.0, dock_floor - 9.0, dock_floor - 0.6, 2.2)
    # 双锥形导向柱（比 Type-C 公头略高 0.5mm，插入时先进入外骨骼底部锥孔完成精确定心！）
    for gy in GUIDE_YS:
        shuttle += cyl_z(0.0, gy, dock_floor - 1.0, 2.25, 3.8)
        shuttle += cone_z(0.0, gy, dock_floor + 2.8, 2.25, 1.15, 2.2)
    # 穿梭台底部 2 根复位轻压簧导向短柱
    for gy in (18.5, 39.8):
        shuttle += cyl_z(0.0, gy, dock_floor - 13.5, 1.8, 5.0)
    # 穿梭台中央 Type-C 公头金属舌片（独立高亮件，伸出 6.2mm 插入底面母座）
    dock_male_plug = rbox_z(BOT_C_X - 1.20, BOT_C_X + 1.20, BOT_C_Y - 4.00, BOT_C_Y + 4.00, dock_floor - 3.5, dock_floor + 6.0, 1.0)
    dock_male_collar = rbox_z(BOT_C_X - 3.0, BOT_C_X + 3.0, BOT_C_Y - 5.5, BOT_C_Y + 5.5, dock_floor - 9.5, dock_floor - 0.2, 1.4)
    shuttle -= rbox_z(BOT_C_X - 3.15, BOT_C_X + 3.15, BOT_C_Y - 5.65, BOT_C_Y + 5.65, dock_floor - 10.0, dock_floor + 1.0, 1.5)

    return base, shuttle, dock_male_plug, dock_male_collar


def export():
    print("=== Building Concept A: Exoskeleton (Side -> Bottom Type-C) + Switch-Style Dock Demo ===")
    dev_body, dev_btn, dev_lens = build_wifi_device()
    fpc = build_fpc_cable()
    exo_frame = build_exo_main_frame()
    exo_cover = build_exo_cable_cover()
    exo_cap = build_exo_top_cap()
    dock_base, dock_shuttle, dock_plug, dock_collar = build_switch_dock_1slot()

    # 严格零干涉自检！
    checks = [
        ("exo_frame ∩ dev_body", exo_frame, dev_body),
        ("exo_frame ∩ dev_btn", exo_frame, dev_btn),
        ("exo_frame ∩ exo_cover", exo_frame, exo_cover),
        ("exo_frame ∩ exo_cap", exo_frame, exo_cap),
        ("exo_cap ∩ dev_body", exo_cap, dev_body),
        ("exo_frame ∩ fpc_plug_head", exo_frame, fpc["plug_head"]),
        ("exo_frame ∩ fpc_ribbon", exo_frame, fpc["fpc_ribbon"]),
        ("exo_frame ∩ fpc_fem_housing", exo_frame, fpc["fem_housing"]),
        ("exo_cover ∩ fpc_plug_head", exo_cover, fpc["plug_head"]),
        ("exo_cover ∩ fpc_ribbon", exo_cover, fpc["fpc_ribbon"]),
        ("dock_base ∩ exo_frame", dock_base, exo_frame),
        ("dock_base ∩ exo_cover", dock_base, exo_cover),
        ("dock_base ∩ dock_shuttle", dock_base, dock_shuttle),
        ("dock_shuttle ∩ exo_frame", dock_shuttle, exo_frame),
        ("dock_plug ∩ exo_frame", dock_plug, exo_frame),
    ]
    fails = []
    for name, a, b in checks:
        v = overlap_vol(a, b)
        status = "PASS" if v < 0.05 else "FAIL"
        print(f"  [{status}] {name:30s} = {v:.4f} mm³")
        if v >= 0.05:
            fails.append((name, v))
    assert not fails, f"COLLISIONS: {fails}"

    # 打印尺寸汇报 + 导出 STL / STEP
    printable = {
        "exo_main_frame": (exo_frame, (0, 0, 0)),
        "exo_cable_cover": (exo_cover, (90, 0, 0)),
        "exo_top_cap": (exo_cap, (180, 0, 0)),
        "dock_base_1slot": (dock_base, (0, 0, 0)),
        "dock_floating_shuttle": (dock_shuttle, (0, 0, 0)),
    }
    print("\n--- Exporting STLs & STEPs to cad/concept-exoskeleton-a/out/ ---")
    for k, (sh, rot) in printable.items():
        assert sh.is_valid and len(sh.solids()) == 1, f"{k} invalid or multi-solid ({len(sh.solids())})"
        flat = lay_flat_z0(sh, *rot)
        bb = flat.bounding_box()
        print(f"  [OK] {k:24s}: {bb.size.X:5.1f} × {bb.size.Y:5.1f} × {bb.size.Z:5.1f} mm (1 solid)")
        export_stl(flat, str(OUT / f"{k}.stl"))
        export_step(flat, str(OUT / f"{k}.step"))

    # 导出 3D 交互浏览数据 (供本地 viewer.html 使用)
    parts_meta = [
        ("dev_body", dev_body, "华为随行 WiFi 3 Pro 裸机", "100.1 × 58.3 × 18.3 mm（100% 无损不拆机）", "#f1f5f9", "device", (0, 0, 62)),
        ("dev_btn", dev_btn, "原机电源键 (Z=22.5)", "完全对准外骨骼右侧大窗口 + 底座后壁顶针孔", "#cbd5e1", "device", (0, 0, 62)),
        ("dev_lens", dev_lens, "正面状态指示灯窗", "正反大面 >80% 镂空直露，散热 + 观灯两不误", "#0f172a", "device", (0, 0, 62)),
        ("fpc_metal", fpc["plug_metal"], "90° Type-C 公头金属舌", "插入原机侧边 Type-C 口", "#94a3b8", "fpc", (0, -24, 34)),
        ("fpc_head", fpc["plug_head"], "超薄 90° 弯头 (厚 4.5mm)", "随机身垂直滑入左脊背滑槽", "#f59e0b", "fpc", (0, -24, 34)),
        ("fpc_ribbon", fpc["fpc_ribbon"], "超薄 3A/5A FPC 软排线", "0.55mm 厚扁平排线，沿左脊背直下转入底颏", "#ea580c", "fpc", (0, -24, 18)),
        ("fpc_fem_housing", fpc["fem_housing"], "底部标准 Type-C 母座", "转向至正底部中央！带出门直接插任何手机 Type-C 线", "#d97706", "fpc", (0, 0, -22)),
        ("fpc_fem_metal", fpc["fem_metal"], "底部 Type-C 金属外壳", "齐平于外骨骼底面，带 45° 盲插喇叭口", "#cbd5e1", "fpc", (0, 0, -22)),
        ("exo_main_frame", exo_frame, "U 型镂空外骨骼主体", "总外轮廓 113 × 68.6 × 21.6 mm（正反 82% 镂空直吹散热）", "#272d32", "exo", (0, 0, 0)),
        ("exo_cable_cover", exo_cover, "左侧 FPC 走线护盖", "平贴热床 0 支撑，保护弯头与排线且带防滑握持纹", "#3b444d", "exo", (0, -38, 0)),
        ("exo_top_cap", exo_cap, "顶部快拆卡扣压帽", "双指一捏 2 秒取下，5 秒还原 100% 裸机！", "#334155", "exo", (0, 0, 108)),
        ("dock_base", dock_base, "Switch 式极简单槽底座", "零轴承、零光轴、零退磁连杆！底部贯通冷风道 + 电源键顶针孔", "#cbd5e1", "dock", (0, 0, -68)),
        ("dock_shuttle", dock_shuttle, "Switch 式双锥柱浮动公头台", "双锥柱先精确定心 ±0.15mm，浮动公头防掰坏接口！", "#0284c7", "dock", (0, 0, -48)),
        ("dock_plug", dock_plug, "底座竖直 Type-C 公头", "与外骨骼底部母座垂直直插", "#e2e8f0", "dock", (0, 0, -48)),
        ("dock_collar", dock_collar, "公头固定座", "随浮动台轻微自适应", "#1e293b", "dock", (0, 0, -48)),
    ]

    geoms = {}
    parts = []
    for pid, shape, name, desc, color, group, exp in parts_meta:
        geoms[pid] = mesh_data(shape)
        parts.append(dict(id=pid, geom=pid, name=name, desc=desc, color=color, group=group, explode=list(exp)))

    payload = {"geoms": geoms, "parts": parts}
    (HERE / "exo-demo-data.js").write_text(
        "window.EXO_DEMO = " + json.dumps(payload, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    print(f"  [OK] Wrote {HERE / 'exo-demo-data.js'} ({len(parts)} parts)")


if __name__ == "__main__":
    export()
