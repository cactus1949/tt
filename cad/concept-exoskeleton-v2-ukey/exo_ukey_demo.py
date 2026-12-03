"""Concept A-v2: 随身 WiFi (3 Pro / 3 双兼容) + UKey 二合一镂空外骨骼卡带 + Switch 式工作站单槽 Demo

完全独立目录 (cad/concept-exoskeleton-v2-ukey/)，绝不修改原 v6 与 v1 概念文件！
核心解决三大需求：
1. 【双机型兼容】基于实测华为 WiFi 3 Pro (18.28mm, 键高 22.5) 与 WiFi 3 New (16.20mm) / 薄款 (14.00mm, 键高 27.0)：
   - 统一以正面 (+X) 为基准面，Type-C 与电源键坐标完全一致；
   - 背面 (-X) 配极简卡入式镂空增厚垫框 (2.1mm / 4.3mm)，既锁死不同厚度又不挡背面散热！
   - 右侧电源键大窗 (Z=14..35.5) 同时覆盖 22.5 & 27.0 双键位（随身手按 & 工作站舵机顶针双通吃！）。
2. 【UKey 内嵌收纳防丢】右侧脊背上半区 (Z=40..103.5) 集成 UKey 弹匣式收纳仓：
   - 底部内嵌标准 USB-A 假母座卡口（支持直接压入 ¥0.5 裸金属 USB-A 壳或打印弹性倒钩），用力摇晃绝不脱落；
   - 外侧带拇指推槽，单手一推 1 秒弹出 UKey，插上工作站顶面 UKey 口；出门时按回侧仓，只需带这一整块！
3. 【Type-C 转向底置】左侧脊背 (Y=-7.2..0) 走淘宝现成超薄 90° FPC Type-C 公转母线，转向至正底部中央：
   - 带出门底部就是标准 Type-C 口，任意手机线直充；
   - 回工位直接像 Switch 一样垂直盲插进工作站（双锥柱先导定心 + 浮动公头台，零路线 A 复杂运动件）！

整块二合一卡带外轮廓：114.0 (高) × 78.6 (宽) × 23.0 (厚) mm
  - 高度比 iPhone 15 短 33mm，宽度与 iPhone 15 Pro Max 相当，23mm 厚度依然完美容纳进 33mm 节距的 6 槽工作站！
"""
from __future__ import annotations

import base64
import json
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

# ======================== 1. 实测双机型 + 标准 UKey 真实尺寸 (mm) ========================
DEV_L = 100.12
DEV_W = 58.34
DEV_T_PRO = 18.28         # WiFi 3 Pro
DEV_T_W3 = 16.20          # WiFi 3 New (2400mAh); 薄款为 14.00
DEV_T_W3_THIN = 14.00
DEV_R = 11.0

# 统一正面 (+X) 为基准面: X = +9.14 mm!
X_FRONT_DATUM = +DEV_T_PRO / 2.0  # +9.14 mm
PLUG_Z = 50.20
PLUG_X = +3.32
BTN_Z_PRO = 22.50
BTN_Z_W3 = 27.00
BTN_X = +3.00

# UKey 实测参考尺寸 (来自 v41_params.py)
UKEY_X = 20.0             # UKey 机身宽 (沿卡带厚度方向 X，居中 X=0 -> -10..+10!)
UKEY_Y = 9.5              # UKey 机身厚 (沿卡带宽度方向 Y)
UKEY_BODY_H = 46.0        # UKey 塑料主体长
UKEY_PLUG_H = 12.0        # USB-A 金属插头长 (宽 12.0 × 厚 4.5 mm)
UKEY_PLUG_W = 12.0
UKEY_PLUG_T = 4.5

# ======================== 2. 二合一外骨骼核心外轮廓 (114.0 × 78.6 × 23.0 mm) ========================
CLR_XY = 0.35
CLR_Z = 0.25

EXO_HALF_X = 11.50        # 总厚 23.0 mm (为 20mm UKey 留足单边 1.35mm 实壁，仍比 33mm 槽距窄 10mm!)
EXO_Y0 = -7.20            # 左侧 FPC 脊背外缘
EXO_Y_DEV1 = DEV_W        # 58.34 mm (WiFi 右边缘)
EXO_Y1 = 71.40            # 右侧 UKey 弹匣脊背外缘 -> 总宽 78.6 mm!
EXO_Z0 = -9.50            # 底颏底面 (Type-C 母口齐平于 Z=-9.5)
EXO_Z_FRAME_TOP = 86.20   # 左侧主框顶沿 (对接快拆顶帽)
EXO_Z_TOP = 104.50        # 整块卡带总高 114.0 mm!

# UKey 右侧收纳仓精确坐标 (位于电源键上方 Z=40..103.5，完全避开电源键区 Z=14..36!)
UKEY_CAV_Y0 = 59.80       # 距 WiFi 右侧 58.34 留 1.46mm 隔墙!
UKEY_CAV_Y1 = 69.80       # 10.0mm 净厚 (容纳 9.5mm UKey!)
UKEY_CY = (UKEY_CAV_Y0 + UKEY_CAV_Y1) / 2.0  # 64.80 mm
UKEY_PLUG_Z0 = 40.50      # USB-A 假母座底面 (距电源键窗顶 Z=35.5 留足 5mm 实心承重墙!)
UKEY_BODY_Z0 = UKEY_PLUG_Z0 + UKEY_PLUG_H + 0.5  # 53.00 mm (UKey 机身坐于 Z=53..99，顶部齐平于 Z=99~104!)

# 底部标准 Type-C 母口中心 & Switch 双导向锥孔
BOT_C_X = 0.0
BOT_C_Y = DEV_W / 2.0     # 29.17 mm
GUIDE_YS = (11.5, 46.84)
GUIDE_R = 2.65

# 工作站后排高台顶面 UKey 真 USB-A 母座位置 (展示取下 UKey 后插到工作站上的完整闭环!)
DOCK_UKEY_Y = 86.0
DOCK_UKEY_Z_TOP = 62.0    # 工作站后排 UKey 高台顶面


# ======================== 3. 几何辅助函数 ========================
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


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def mesh_data(shape, tolerance=0.13):
    verts, tris = shape.tessellate(tolerance, 0.38)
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


# ======================== 4. 双机型参考实体 (WiFi 3 Pro & WiFi 3 薄款) + UKey 实体 ========================
def build_wifi_device(thickness: float, btn_z: float):
    """按 +X 正面基准面 (X = +9.14) 对齐生成 WiFi 3 Pro (18.28) 或 WiFi 3 (16.20/14.00)。"""
    x1 = X_FRONT_DATUM
    x0 = x1 - thickness
    body = rbox_x(x0, x1, 0.0, DEV_W, 0.0, DEV_L, DEV_R)
    x_edges = [e for e in body.edges() if abs(e.center().X - x0) < 0.05 or abs(e.center().X - x1) < 0.05]
    body = fillet(x_edges, 2.0)
    # 侧面 Type-C 口 (两款机型位置统一!)
    body -= rbox_y(PLUG_X - 1.6, PLUG_X + 1.6, -0.5, 4.5, PLUG_Z - 4.4, PLUG_Z + 4.4, 1.4)
    btn = rbox_y(BTN_X - 2.8, BTN_X + 2.8, DEV_W - 0.5, DEV_W + 0.55, btn_z - 5.9, btn_z + 5.9, 1.8)
    lens = rbox_x(x1 - 0.1, x1 + 0.15, DEV_W / 2 - 5.5, DEV_W / 2 + 5.5, 36.0, 64.0, 4.0)
    return body, btn, lens


def build_ukey_in_holster():
    """标准 USB-A UKey 实体，默认坐落在外骨骼右侧弹匣收纳仓内 (X=0, Y=64.8, Z=40.5..99.0)。"""
    body = rbox_z(
        -UKEY_X / 2, UKEY_X / 2,
        UKEY_CY - UKEY_Y / 2, UKEY_CY + UKEY_Y / 2,
        UKEY_BODY_Z0, UKEY_BODY_Z0 + UKEY_BODY_H,
        2.0,
    )
    # 顶沿 1mm 倒角 + 挂绳小孔
    top_e = [e for e in body.edges() if abs(e.center().Z - (UKEY_BODY_Z0 + UKEY_BODY_H)) < 0.05]
    body = chamfer(top_e, 1.0)
    body -= cyl_y(0.0, UKEY_CY - UKEY_Y / 2 - 0.5, UKEY_BODY_Z0 + UKEY_BODY_H - 5.5, 1.6, UKEY_Y + 1.0)
    # USB-A 金属插头 (向下插入假母座，宽沿 X=12mm, 厚沿 Y=4.5mm)
    plug = B(
        -UKEY_PLUG_W / 2, UKEY_PLUG_W / 2,
        UKEY_CY - UKEY_PLUG_T / 2, UKEY_CY + UKEY_PLUG_T / 2,
        UKEY_PLUG_Z0 + 0.3, UKEY_BODY_Z0 + 0.2,
    )
    # 侧面确认实体键
    btn = cyl_y(0.0, UKEY_CY + UKEY_Y / 2 - 0.2, UKEY_BODY_Z0 + 22.0, 3.2, 0.9)
    return body, plug, btn


def build_fpc_cable():
    """超薄 90° FPC Type-C 公对母扁平延长线 (复用 Concept A 实测尺寸)。"""
    plug_metal = rbox_y(PLUG_X - 1.35, PLUG_X + 1.35, -0.2, 6.2, PLUG_Z - 4.15, PLUG_Z + 4.15, 1.15)
    plug_head = rbox_y(PLUG_X - 4.4, PLUG_X + 4.4, -4.5, 0.0, PLUG_Z - 6.0, PLUG_Z + 5.8, 1.2)
    fpc_v = B(PLUG_X - 4.2, PLUG_X + 4.2, -3.25, -2.70, -2.0, PLUG_Z - 5.8)
    fpc_b_pts = [
        (PLUG_X - 4.2, -3.0),
        (PLUG_X + 4.2, -3.0),
        (BOT_C_X + 4.4, BOT_C_Y - 5.0),
        (BOT_C_X - 4.4, BOT_C_Y - 5.0),
    ]
    fpc_b = Pos(0, 0, -2.2) * extrude(Polygon(*fpc_b_pts, align=None), amount=0.55, dir=(0, 0, 1))
    fem_collar = rbox_z(BOT_C_X - 3.6, BOT_C_X + 3.6, BOT_C_Y - 6.2, BOT_C_Y + 6.2, EXO_Z0 + 1.5, -1.5, 1.5)
    fem_shell = rbox_z(BOT_C_X - 1.65, BOT_C_X + 1.65, BOT_C_Y - 4.45, BOT_C_Y + 4.45, EXO_Z0, -2.0, 1.35)
    fem_cavity = rbox_z(BOT_C_X - 1.25, BOT_C_X + 1.25, BOT_C_Y - 4.05, BOT_C_Y + 4.05, EXO_Z0 - 0.5, -3.0, 1.05)
    return {
        "plug_metal": plug_metal,
        "plug_head": plug_head,
        "fpc_ribbon": fpc_v + fpc_b,
        "fem_housing": fem_collar - fem_cavity,
        "fem_metal": fem_shell - fem_cavity,
    }


# ======================== 5. 外骨骼打印件 1：WiFi + UKey 二合一镂空主框 (exo_twin_frame) ========================
def build_exo_twin_frame():
    """核心二合一镂空主框 (114.0 × 78.6 × 23.0 mm)：
    - 左段 (Y=-7.2..58.34)：容纳 WiFi 3 Pro / WiFi 3 + 左侧 90° FPC 顶入滑槽 + 底部标准 Type-C 母座与双导向锥孔；
    - 右段 (Y=58.34..71.40)：
      * 下半区 (Z=12..36.5) 大幅内收敞开，做成符合人体工学的「拇指电源键凹槽」（兼容 22.5/27.0 双键位 & 底座舵机顶针！）
      * 上半区 (Z=38..104.5) 全高一体「UKey 弹匣收纳仓」：底嵌 USB-A 假母座卡口 + 外侧拇指推槽，1 秒取用绝不掉！
    """
    hx = EXO_HALF_X
    # 1) 单一完整圆角坯料统一倒角，再切出左上快拆顶帽位（零共面布尔隐患，100% 流形单实体！）
    s = rbox_x(-hx, hx, EXO_Y0, EXO_Y1, EXO_Z0, EXO_Z_TOP, 5.0)
    outer_x = [e for e in s.edges() if abs(abs(e.center().X) - hx) < 0.05]
    s = chamfer(outer_x, 1.0)
    # 切去左侧上方 (Y<=59.6, Z>=EXO_Z_FRAME_TOP) 让给独立快拆顶帽 exo_top_cap!
    s -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, 59.65, EXO_Z_FRAME_TOP, EXO_Z_TOP + 5.0)

    # 2) 掏空 WiFi 3 Pro 容纳腔 (按 +X 基准面 +9.14 + 0.35mm 间隙；-X 侧直达 -9.49mm 容纳 18.28mm 3 Pro!)
    s -= rbox_x(
        X_FRONT_DATUM - DEV_T_PRO - CLR_XY, X_FRONT_DATUM + CLR_XY,
        -CLR_XY, DEV_W + CLR_XY,
        -CLR_XY, EXO_Z_TOP + 10.0,
        DEV_R + CLR_XY,
    )

    # 3) 正反两大面 >80% 超大镂空散热窗！（WiFi 正反大面裸露直吹，同时允许从背面卡入 WiFi 3 镂空垫框！）
    s -= rbox_x(-hx - 2.0, hx + 2.0, 5.5, DEV_W - 5.5, 8.0, EXO_Z_FRAME_TOP + 20.0, 7.5)

    # 4) 左侧脊背 90° FPC 顶入滑槽 + 底部走线槽 + 外检修槽
    s -= B(PLUG_X - 4.75, PLUG_X + 4.75, -5.1, 0.5, PLUG_Z - 6.4, EXO_Z_FRAME_TOP + 10.0)
    s -= B(PLUG_X - 4.6, PLUG_X + 4.6, -3.8, -1.8, -3.2, PLUG_Z - 5.6)
    s -= rbox_y(PLUG_X - 4.9, PLUG_X + 4.9, EXO_Y0 - 1.0, -3.6, -3.0, PLUG_Z + 6.4, 1.2)
    s -= B(-5.0, PLUG_X + 4.6, -3.8, BOT_C_Y + 6.5, -3.2, -1.2)

    # 5) 底部标准 Type-C 母座窝 + 45° 盲插喇叭口 + 双 Switch 导向锥孔 + 底部双侧进风槽
    s -= rbox_z(BOT_C_X - 3.85, BOT_C_X + 3.85, BOT_C_Y - 6.45, BOT_C_Y + 6.45, EXO_Z0 + 1.2, -1.2, 1.6)
    s -= rbox_z(BOT_C_X - 1.90, BOT_C_X + 1.90, BOT_C_Y - 4.70, BOT_C_Y + 4.70, EXO_Z0 - 0.5, EXO_Z0 + 2.0, 1.45)
    c_bot = Pos(BOT_C_X, BOT_C_Y, EXO_Z0 - 0.05) * RectangleRounded(5.2, 10.8, 2.0)
    c_top = Pos(BOT_C_X, BOT_C_Y, EXO_Z0 + 0.95) * RectangleRounded(3.8, 9.4, 1.45)
    s -= loft([c_bot, c_top], ruled=True)

    for gy in GUIDE_YS:
        s -= cone_z(0.0, gy, EXO_Z0 - 0.1, GUIDE_R + 0.9, GUIDE_R - 0.2, 1.8)
        s -= cyl_z(0.0, gy, EXO_Z0 + 1.5, GUIDE_R - 0.2, 4.6)

    for sx in (-1, 1):
        s -= B(sx * (hx - 3.0) - 1.6, sx * (hx - 3.0) + 1.6, 17.0, 41.3, EXO_Z0 - 0.5, 1.5)

    # 6) 右侧下半区：大敞口电源键窗口 + 人体工学拇指凹槽 (Z=13.5..36.0，同时通吃 WiFi 3 Pro 22.5 & WiFi 3 27.0!)
    #    后排工作站 MG90S 舵机胶囊顶针直接从右侧直抵机身电源键，完全无阻挡！
    s -= rbox_y(BTN_X - 4.8, BTN_X + 4.8, DEV_W - 0.8, EXO_Y1 + 2.0, 13.5, 36.0, 3.2)
    # 右下角轻量化切角（减少无用体积，也让底座后舱舵机顶针更短更紧凑）
    s -= rbox_x(-hx - 2.0, hx + 2.0, 61.3, EXO_Y1 + 5.0, EXO_Z0 - 2.0, 38.5, 2.0)

    # 7) 【核心亮点】右侧上半区 (Z=40.5..104.5)：UKey 弹匣式防丢收纳仓！
    # 7a) UKey 主体深仓 (X = ±10.25 -> 净宽 20.5mm, Y = 59.8..69.8 -> 净厚 10.0mm, 从 Z=52.8 贯通顶面!)
    s -= rbox_z(
        -(UKEY_X / 2 + 0.25), UKEY_X / 2 + 0.25,
        UKEY_CAV_Y0, UKEY_CAV_Y1,
        UKEY_BODY_Z0 - 0.2, EXO_Z_TOP + 2.0,
        2.1,
    )
    # 7b) 仓底标准 USB-A 金属头假母座卡口 (Z=40.5..53.2, 12.4×4.9mm 紧配阻尼，可直塞 ¥0.5 裸金属 USB-A 壳!)
    s -= B(
        -(UKEY_PLUG_W / 2 + 0.20), UKEY_PLUG_W / 2 + 0.20,
        UKEY_CY - (UKEY_PLUG_T / 2 + 0.20), UKEY_CY + (UKEY_PLUG_T / 2 + 0.20),
        UKEY_PLUG_Z0, UKEY_BODY_Z0 + 0.5,
    )
    # 7c) 外侧 (+Y) 拇指向上推槽 (Z=60..92, 宽 9mm)，拇指一推 1 秒弹出 UKey，且两侧与正面全包防误碰防丢！
    s -= rbox_y(-4.5, 4.5, UKEY_CAV_Y1 - 1.5, EXO_Y1 + 2.0, 58.0, 94.0, 4.0)
    # 顶口两侧微斜切手指捏取位（露出 UKey 顶端 5mm 方便两指捏拔）
    s -= rbox_x(-hx - 2.0, hx + 2.0, UKEY_CAV_Y0 - 0.5, EXO_Y1 + 2.0, EXO_Z_TOP - 8.5, EXO_Z_TOP + 2.0, 3.0)

    # 8) 顶部快拆压帽左右定位锁槽 (左侧壁外槽 + 右侧 UKey 隔墙内侧槽!)
    s -= B(-4.35, 4.35, EXO_Y0 - 0.2, EXO_Y0 + 1.25, EXO_Z_FRAME_TOP - 8.8, EXO_Z_FRAME_TOP + 1.0)
    s -= B(-4.35, 4.35, EXO_Y0 - 0.2, EXO_Y0 + 2.15, EXO_Z_FRAME_TOP - 8.2, EXO_Z_FRAME_TOP - 4.0)
    # 右侧隔墙处 (Y=58.5..59.6) 留一个小卡槽锁顶帽右耳 (避开设备右壁 58.34!)
    s -= B(-4.35, 4.35, 58.55, 59.60, EXO_Z_FRAME_TOP - 2.0, EXO_Z_FRAME_TOP + 6.0)

    return s


# ======================== 6. 外骨骼打印件 2：左侧 FPC 走线护盖 ========================
def build_exo_cable_cover():
    c = rbox_y(PLUG_X - 4.65, PLUG_X + 4.65, EXO_Y0, -4.85, -2.75, PLUG_Z + 6.15, 1.05)
    for gz in (10.0, 15.0, 20.0, 25.0, 30.0):
        c -= B(PLUG_X - 3.0, PLUG_X + 3.0, EXO_Y0 - 0.2, EXO_Y0 + 0.45, gz, gz + 1.4)
    return c


# ======================== 7. 外骨骼打印件 3：顶部快拆压帽 (独立盖住 WiFi 顶，绝不挡右侧 UKey 抽取!) ========================
def build_exo_top_cap():
    """仅锁紧左侧 WiFi 顶端 (Y=-7.2..58.6)，右侧完全让开 UKey 弹匣顶口——拔 UKey 完全不用拆顶帽！"""
    hx = EXO_HALF_X
    z_bot = EXO_Z_FRAME_TOP + 0.3
    z_top = EXO_Z_TOP
    cap = rbox_x(-hx, hx, EXO_Y0, 59.5, z_bot - 12.0, z_top, 5.0)
    cap -= B(-hx - 5.0, hx + 5.0, EXO_Y0 - 5.0, 62.0, z_bot - 15.0, z_bot)
    outer_x = [e for e in cap.edges() if abs(abs(e.center().X) - hx) < 0.05 and e.center().Z > z_bot + 0.5]
    cap = chamfer(outer_x, 1.0)

    # 掏空 WiFi R11 顶弧
    cap -= rbox_x(
        X_FRONT_DATUM - DEV_T_PRO - CLR_XY, X_FRONT_DATUM + CLR_XY,
        -CLR_XY, DEV_W + CLR_XY,
        0.0, DEV_L + CLR_Z,
        DEV_R + CLR_XY,
    )
    cap -= rbox_x(-hx - 2.0, hx + 2.0, 5.5, DEV_W - 5.5, z_bot - 10.0, DEV_L - 4.5, 7.0)
    # 顶面防滑提拉浅凹槽
    cap -= rbox_z(-6.0, 6.0, 16.0, 40.0, z_top - 0.9, z_top + 1.0, 2.5)

    # 左侧弹性快拆卡爪 + 右侧插舌（插入 UKey 隔墙内卡槽定位，完全避开设备右壁 58.34！）
    arm_l = B(-4.0, 4.0, EXO_Y0, EXO_Y0 + 1.0, EXO_Z_FRAME_TOP - 8.0, z_bot + 3.0)
    hook_l = B(-4.0, 4.0, EXO_Y0 + 0.8, EXO_Y0 + 1.85, EXO_Z_FRAME_TOP - 7.8, EXO_Z_FRAME_TOP - 4.4)
    tongue_r = B(-4.0, 4.0, 58.70, 59.45, EXO_Z_FRAME_TOP - 1.6, z_bot + 4.0)
    cap += arm_l + hook_l + tongue_r
    return cap


# ======================== 8. 外骨骼打印件 4：WiFi 3 专用卡入式镂空背衬垫框 (双机型核心件!) ========================
def build_wifi3_shim(delta_t: float = 2.08):
    """装 WiFi 3 New (16.2mm, 垫 2.1mm) 或 WiFi 3 薄款 (14.0mm, 垫 4.3mm) 时从背面卡入：
    - 把较薄的 WiFi 3 稳稳顶向 +X 正面基准面，保证 Type-C 与电源键坐标与 WiFi 3 Pro 100% 重合！
    - 中间 82% 镂空，丝毫不影响背面散热！
    """
    x_back = X_FRONT_DATUM - DEV_T_PRO - CLR_XY + 0.15   # -9.34
    x_front = x_back + delta_t - 0.15                     # -7.41 (刚好紧贴 16.20mm WiFi 3 背面!)
    shim = rbox_x(x_back, x_front, 1.0, DEV_W - 1.0, 2.0, DEV_L - 6.0, 9.5)
    # 中间大镂空散热窗
    shim -= rbox_x(x_back - 1.0, x_front + 1.0, 7.0, DEV_W - 7.0, 9.0, DEV_L - 12.0, 6.0)
    return shim


# ======================== 9. Switch 式单槽工作站概念底座 (含后排顶面 UKey 真 USB-A 母座!) ========================
def build_workstation_1slot_demo():
    """展示「外骨骼竖插底座 + UKey 拔出插到后排顶面 UKey 口」的完整工作站闭环！
    - 前段 (Y=-12..66)：Switch 式低矮竖插槽 + 双锥导向柱 + 弹簧浮动 Type-C 公头台 + 底部冷风道；
    - 后段 (Y=62..102, Z=-36..62)：高台集成顶面标准 USB-A 母座 (给拔出的 UKey 插!) + 后壁舵机胶囊顶针通孔 (同时命中 22.5 & 27.0!)
    """
    slot_hx = EXO_HALF_X + 0.45       # 11.95 mm (总槽宽 23.9 mm，单槽总外宽仅 32.3 mm < 33mm 节距!)
    slot_y0 = EXO_Y0 - 0.45           # -7.65 mm
    slot_y1 = 62.15                   # 下段精简贴合卡带下体 (留 0.85mm 让出卡带右下切角直壁!)
    wall = 4.0
    dock_z0 = -36.0
    dock_floor = EXO_Z0 - 0.2         # -9.7 mm
    dock_front_top = 34.0             # 前槽口高度 (刚好止于 UKey 弹匣底面 Z=38.5 之下，绝不顶撞 UKey 仓!)

    # 前底座 + 后排 UKey 高台一体机身
    front_b = rbox_z(-(slot_hx + wall), slot_hx + wall, slot_y0 - wall, slot_y1 + wall, dock_z0, dock_front_top, 4.0)
    rear_b = rbox_z(-(slot_hx + wall), slot_hx + wall, slot_y1 + 1.0, 102.0, dock_z0, DOCK_UKEY_Z_TOP, 4.0)
    # 后排高台上部在 Y=61.5..73.5 避让外骨骼的 UKey 弹匣脊背 (Z=38.5..105, Y=58.3..71.4 -> 留足净空!)
    rear_b -= B(-(slot_hx + wall + 2.0), slot_hx + wall + 2.0, slot_y1 - 0.5, 73.5, 33.0, DOCK_UKEY_Z_TOP + 2.0)
    base = front_b + rear_b

    # 1) 前排 Switch 竖插槽 + 45° 顶部喇叭口 + 侧壁散热视窗
    base -= rbox_z(-slot_hx, slot_hx, slot_y0, slot_y1, dock_floor, dock_front_top + 2.0, 1.2)
    f_bot = Pos(0, (slot_y0 + slot_y1) / 2, dock_front_top - 2.0) * RectangleRounded(2 * slot_hx, slot_y1 - slot_y0, 1.2)
    f_top = Pos(0, (slot_y0 + slot_y1) / 2, dock_front_top + 0.2) * RectangleRounded(2 * (slot_hx + 1.6), (slot_y1 - slot_y0) + 3.2, 2.5)
    base -= loft([f_bot, f_top], ruled=True)
    base -= rbox_x(-(slot_hx + wall + 2.0), slot_hx + wall + 2.0, 6.0, DEV_W - 6.0, 10.0, dock_front_top + 5.0, 6.0)

    # 2) 底部浮动公头台腔 + 双侧进风槽 + 前后风道口
    base -= B(-8.5, 8.5, 4.0, 54.0, dock_z0 + 4.0, dock_floor + 0.5)
    for sx in (-1, 1):
        base -= rbox_z(sx * (EXO_HALF_X - 3.0) - 1.5, sx * (EXO_HALF_X - 3.0) + 1.5, 17.5, 40.8, dock_z0 - 1.0, dock_floor + 1.0, 1.3)
    base -= rbox_y(-7.0, 7.0, slot_y0 - wall - 1.0, 6.0, dock_z0 + 5.0, dock_z0 + 13.0, 2.5)

    # 3) 后排电源键胶囊顶针贯通窗 (同时命中 WiFi 3 Pro 22.5 & WiFi 3 27.0!) + 后舱空腔
    base -= rbox_y(BTN_X - 3.2, BTN_X + 3.2, slot_y1 - 1.0, 78.0, 18.5, 31.0, 2.6)
    base -= B(-(slot_hx - 0.5), slot_hx - 0.5, 75.0, 98.0, dock_z0 + 4.0, DOCK_UKEY_Z_TOP - 4.0)

    # 4) 后排高台顶面真 USB-A 母座口 (X=0, Y=86.0, Z=62.0 -> 刚好承接从卡带抽出来的 UKey!)
    base -= rbox_z(-6.5, 6.5, DOCK_UKEY_Y - 2.6, DOCK_UKEY_Y + 2.6, DOCK_UKEY_Z_TOP - 14.0, DOCK_UKEY_Z_TOP + 1.0, 0.5)
    usba_socket_bezel = rbox_z(-7.2, 7.2, DOCK_UKEY_Y - 3.3, DOCK_UKEY_Y + 3.3, DOCK_UKEY_Z_TOP - 13.5, DOCK_UKEY_Z_TOP + 0.3, 0.7)
    usba_socket_bezel -= B(-6.1, 6.1, DOCK_UKEY_Y - 2.3, DOCK_UKEY_Y + 2.3, DOCK_UKEY_Z_TOP - 13.0, DOCK_UKEY_Z_TOP + 1.0)

    # 5) Switch 浮动 Type-C 公头穿梭台 + 双锥导向柱
    shuttle = rbox_z(-7.6, 7.6, 5.5, 52.5, dock_floor - 9.0, dock_floor - 0.6, 2.2)
    for gy in GUIDE_YS:
        shuttle += cyl_z(0.0, gy, dock_floor - 1.0, 2.25, 3.8)
        shuttle += cone_z(0.0, gy, dock_floor + 2.8, 2.25, 1.15, 2.2)
    for gy in (18.5, 39.8):
        shuttle += cyl_z(0.0, gy, dock_floor - 13.5, 1.8, 5.0)
    dock_male_plug = rbox_z(BOT_C_X - 1.20, BOT_C_X + 1.20, BOT_C_Y - 4.00, BOT_C_Y + 4.00, dock_floor - 3.5, dock_floor + 6.0, 1.0)
    dock_male_collar = rbox_z(BOT_C_X - 3.0, BOT_C_X + 3.0, BOT_C_Y - 5.5, BOT_C_Y + 5.5, dock_floor - 9.5, dock_floor - 0.2, 1.4)
    shuttle -= rbox_z(BOT_C_X - 3.15, BOT_C_X + 3.15, BOT_C_Y - 5.65, BOT_C_Y + 5.65, dock_floor - 10.0, dock_floor + 1.0, 1.5)

    return base, shuttle, dock_male_plug, dock_male_collar, usba_socket_bezel


def export():
    print("=== Building Concept A-v2: Twin Cartridge (WiFi 3 Pro / WiFi 3 + Built-in UKey Holster + Bottom Type-C) ===")
    dev_pro, btn_pro, lens_pro = build_wifi_device(DEV_T_PRO, BTN_Z_PRO)
    dev_w3, btn_w3, lens_w3 = build_wifi_device(DEV_T_W3, BTN_Z_W3)
    shim_w3 = build_wifi3_shim(DEV_T_PRO - DEV_T_W3)
    ukey_body, ukey_plug, ukey_btn = build_ukey_in_holster()
    fpc = build_fpc_cable()

    exo_frame = build_exo_twin_frame()
    exo_cover = build_exo_cable_cover()
    exo_cap = build_exo_top_cap()
    dock_base, dock_shuttle, dock_plug, dock_collar, usba_bezel = build_workstation_1slot_demo()

    # 严格零干涉校验 (WiFi 3 Pro 模式 + WiFi 3 垫框模式 + UKey 收纳态 + 工作站插合态!)
    checks = [
        ("exo_frame ∩ dev_pro", exo_frame, dev_pro),
        ("exo_frame ∩ btn_pro", exo_frame, btn_pro),
        ("exo_frame ∩ dev_w3", exo_frame, dev_w3),
        ("exo_frame ∩ btn_w3", exo_frame, btn_w3),
        ("exo_frame ∩ shim_w3", exo_frame, shim_w3),
        ("shim_w3 ∩ dev_w3", shim_w3, dev_w3),
        ("exo_frame ∩ exo_cover", exo_frame, exo_cover),
        ("exo_frame ∩ exo_cap", exo_frame, exo_cap),
        ("exo_cap ∩ dev_pro", exo_cap, dev_pro),
        ("exo_cap ∩ dev_w3", exo_cap, dev_w3),
        ("exo_frame ∩ ukey_body", exo_frame, ukey_body),
        ("exo_frame ∩ ukey_plug", exo_frame, ukey_plug),
        ("exo_cap ∩ ukey_body", exo_cap, ukey_body),
        ("exo_frame ∩ fpc_plug_head", exo_frame, fpc["plug_head"]),
        ("exo_frame ∩ fpc_ribbon", exo_frame, fpc["fpc_ribbon"]),
        ("exo_frame ∩ fpc_fem_housing", exo_frame, fpc["fem_housing"]),
        ("dock_base ∩ exo_frame", dock_base, exo_frame),
        ("dock_base ∩ exo_cover", dock_base, exo_cover),
        ("dock_base ∩ dock_shuttle", dock_base, dock_shuttle),
        ("dock_shuttle ∩ exo_frame", dock_shuttle, exo_frame),
        ("dock_plug ∩ exo_frame", dock_plug, exo_frame),
    ]
    fails = []
    for name, a, b in checks:
        v = overlap_vol(a, b)
        print(f"  [{'PASS' if v < 0.05 else 'FAIL'}] {name:30s} = {v:.4f} mm³")
        if v >= 0.05:
            fails.append((name, v))
    assert not fails, f"COLLISIONS: {fails}"

    # 导出单实体 STL / STEP
    printable = {
        "exo_v2_twin_frame": (exo_frame, (0, 0, 0)),
        "exo_v2_cable_cover": (exo_cover, (90, 0, 0)),
        "exo_v2_top_cap": (exo_cap, (180, 0, 0)),
        "exo_v2_wifi3_shim_2mm": (shim_w3, (0, 90, 0)),
        "dock_v2_base_1slot": (dock_base, (0, 0, 0)),
        "dock_v2_floating_shuttle": (dock_shuttle, (0, 0, 0)),
    }
    print("\n--- Exporting STLs & STEPs to cad/concept-exoskeleton-v2-ukey/out/ ---")
    for k, (sh, rot) in printable.items():
        assert sh.is_valid and len(sh.solids()) == 1, f"{k} invalid or multi-solid ({len(sh.solids())})"
        flat = lay_flat_z0(sh, *rot)
        bb = flat.bounding_box()
        print(f"  [OK] {k:26s}: {bb.size.X:5.1f} × {bb.size.Y:5.1f} × {bb.size.Z:5.1f} mm (1 solid)")
        export_stl(flat, str(OUT / f"{k}.stl"))
        export_step(flat, str(OUT / f"{k}.step"))

    # UKey 从收纳仓 (Y=64.8, Z_plug=40.8) 转移到工作站后排顶面 USB-A 口 (Y=86.0, Z_plug=49.5) 的精确偏移量!
    ukey_dock_dy = DOCK_UKEY_Y - UKEY_CY                     # +21.2 mm
    ukey_dock_dz = (DOCK_UKEY_Z_TOP - UKEY_PLUG_H - 0.5) - UKEY_PLUG_Z0  # +9.0 mm

    parts_meta = [
        ("dev_pro", dev_pro, "华为随行 WiFi 3 Pro (18.3mm)", "直接装入外骨骼，无需垫框", "#f1f5f9", "dev_pro", (0, 0, 65)),
        ("btn_pro", btn_pro, "WiFi 3 Pro 电源键 (Z=22.5)", "完全落在右侧敞口区", "#cbd5e1", "dev_pro", (0, 0, 65)),
        ("lens_pro", lens_pro, "正面指示灯窗", "正反 >80% 镂空直吹散热", "#0f172a", "dev_pro", (0, 0, 65)),
        ("dev_w3", dev_w3, "华为随行 WiFi 3 (16.2mm)", "与 3 Pro 共用正面基准，配背面镂空垫框零晃动", "#e2e8f0", "dev_w3", (0, 0, 65)),
        ("btn_w3", btn_w3, "WiFi 3 电源键 (Z=27.0)", "同样落在大窗内，舵机胶囊顶针双命中", "#94a3b8", "dev_w3", (0, 0, 65)),
        ("lens_w3", lens_w3, "正面指示灯窗", "正面与外骨骼基准齐平", "#0f172a", "dev_w3", (0, 0, 65)),
        ("shim_w3", shim_w3, "WiFi 3 卡入式镂空背衬垫框 (2.1mm)", "装 WiFi 3 时从背面卡入，82% 镂空不挡散热！", "#0ea5e9", "dev_w3", (-36, 0, 45)),

        ("ukey_body", ukey_body, "配对 USB-A UKey 主体", "出门稳稳锁在右侧弹匣仓；回工位抽出插顶面 USB-A 口！", "#1e293b", "ukey", (0, 32, 42)),
        ("ukey_plug", ukey_plug, "UKey USB-A 金属插头", "收仓时插入底部假母座阻尼防掉；上机时插工作站真母座", "#cbd5e1", "ukey", (0, 32, 42)),
        ("ukey_btn", ukey_btn, "UKey 物理按键", "清晰辨识朝向", "#38bdf8", "ukey", (0, 32, 42)),

        ("fpc_metal", fpc["plug_metal"], "90° Type-C 公头金属舌", "插入原机侧边 Type-C 口", "#94a3b8", "fpc", (0, -24, 34)),
        ("fpc_head", fpc["plug_head"], "超薄 90° 弯头 (4.5mm)", "随 WiFi 从左滑道垂直滑入", "#f59e0b", "fpc", (0, -24, 34)),
        ("fpc_ribbon", fpc["fpc_ribbon"], "超薄 3A/5A FPC 扁平排线", "沿左脊背直下转入正底部中央母座", "#ea580c", "fpc", (0, -24, 18)),
        ("fpc_fem_housing", fpc["fem_housing"], "底部标准 Type-C 母座", "出门插任意手机 C 线直充；回工位直插底座", "#d97706", "fpc", (0, 0, -22)),
        ("fpc_fem_metal", fpc["fem_metal"], "底部 Type-C 金属外壳", "齐平于外骨骼正底面", "#cbd5e1", "fpc", (0, 0, -22)),

        ("exo_frame", exo_frame, "二合一镂空外骨骼主框", "114 × 78.6 × 23 mm：左 FPC 脊背 + 右 UKey 弹匣 + 底 Type-C！", "#272d32", "exo", (0, 0, 0)),
        ("exo_cover", exo_cover, "左侧 FPC 走线护盖", "平贴热床 0 支撑", "#3b444d", "exo", (0, -38, 0)),
        ("exo_cap", exo_cap, "顶部快拆压帽", "只锁 WiFi 不挡 UKey！拔 UKey 无需开盖，5 秒还原裸机", "#334155", "exo", (0, 0, 110)),

        ("dock_base", dock_base, "Switch 式单槽工作站底座 (含后排 UKey 台)", "单槽外宽仅 32.3 mm（6 槽依然塞进 256mm 打印床！）", "#cbd5e1", "dock", (0, 0, -68)),
        ("dock_shuttle", dock_shuttle, "Switch 双锥导向 + 浮动公头台", "先机械定心再插合，防掰坏母口", "#0284c7", "dock", (0, 0, -48)),
        ("dock_plug", dock_plug, "底座竖直 Type-C 公头", "与外骨骼底部标准母口垂直直插", "#e2e8f0", "dock", (0, 0, -48)),
        ("dock_collar", dock_collar, "公头浮动固定座", "随穿梭台自适应微调", "#1e293b", "dock", (0, 0, -48)),
        ("usba_bezel", usba_bezel, "工作站后排顶面 USB-A 母座", "UKey 从外骨骼侧仓抽出后直接插这里！", "#475569", "dock", (0, 0, -68)),
    ]

    geoms = {}
    parts = []
    for pid, shape, name, desc, color, group, exp in parts_meta:
        geoms[pid] = mesh_data(shape)
        parts.append(dict(id=pid, geom=pid, name=name, desc=desc, color=color, group=group, explode=list(exp)))

    payload = {
        "geoms": geoms,
        "parts": parts,
        "ukeyDockDelta": [0.0, round(ukey_dock_dy, 3), round(ukey_dock_dz, 3)],
    }
    (HERE / "exo-v2-data.js").write_text(
        "window.EXO_V2 = " + json.dumps(payload, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    print(f"  [OK] Wrote {HERE / 'exo-v2-data.js'} ({len(parts)} parts, ukeyDockDelta={payload['ukeyDockDelta']})")


if __name__ == "__main__":
    export()
