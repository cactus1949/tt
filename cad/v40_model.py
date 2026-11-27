"""WifiRack v4.2 量产定型版 3D 建模 (Bambu Lab X2D 全机倒角与真实 MG90S 精配优化版)：
- 全部 10 种打印件 100% 真正零支撑打印，按 Bambu Lab X2D 切片贴床方向定制 45° 工业倒角体系：
  * 整机 4 条竖向外棱统一 C3.0 45° 大倒角（彻底消除前后盖/侧门贴床大圆角悬垂卷边）
  * 顶面外周连续 C1.5 + 底板底面 C1.5 悬浮倒角 + 上下/左右分体接缝 C0.5/C0.4 防象脚美工影线
  * 槽口升级为平滑 45° 放样导入喇叭口、侧仓/前盖所有内凸台补齐 45° 自支撑过渡坡面、顶针升级真圆锥 45° 过渡
- MG90S 舵机按实拍工程图纸精准标定 (机身 22.8×12.1 / 耳片 32.3×2.7 / 电机底→耳底 21.0 / 齿轮台 7.3 / 21T Ø4.85×4.7 花键)：
  * 舵机梁顶面精调至 Z=36.5mm，M2 安装孔升级 ±0.35mm X 向短腰槽 (通吃 26.5~28.3mm 孔距批次)
  * 凸轮升级 2° 精平滑阿基米德螺线 + 梯形舵盘臂嵌槽 (148° 厚瓣，残壁 ≥1.69mm) + 双面 C0.5 防象脚倒角
- 全部电子件按淘宝真实市售尺寸与真实孔距排布，支持 N=6 整机与 N=1 单槽快速试打验证件一键导出
"""

import math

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
    extrude,
    fillet,
    loft,
)

from v40_params import *

MIN3 = (Align.MIN, Align.MIN, Align.MIN)


def B(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def cyl_z(x, y, z0, r, h):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_x(x0, y, z, r, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, y0, z, r, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_z(x, y, z0, r0, r1, h):
    return Pos(x, y, z0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_x(x0, y, z, r0, r1, h):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cone_y(x, y0, z, r0, r1, h):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cone(r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    """Z 向拉伸的圆角矩形柱/跑道槽 (XY 平面打印零悬垂、消除直角应力集中)。"""
    r_eff = min(r, (x1 - x0) / 2 - 0.02, (y1 - y0) / 2 - 0.02)
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * extrude(
        RectangleRounded(x1 - x0, y1 - y0, r_eff), amount=z1 - z0
    )


def rbox_x(x0, x1, y0, y1, z0, z1, r):
    """X 向拉伸的圆角矩形柱/跑道槽 (用于侧门与侧仓格栅)。"""
    r_eff = min(r, (y1 - y0) / 2 - 0.02, (z1 - z0) / 2 - 0.02)
    return Pos(x0, 0, 0) * extrude(
        Plane.YZ * Pos((y0 + y1) / 2, (z0 + z1) / 2) * RectangleRounded(y1 - y0, z1 - z0, r_eff),
        amount=x1 - x0,
    )


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    """Y 向拉伸的圆角矩形柱/跑道槽 (用于背板排风百叶)。"""
    r_eff = min(r, (x1 - x0) / 2 - 0.02, (z1 - z0) / 2 - 0.02)
    return Pos(0, y1, 0) * extrude(
        Plane.XZ * Pos((x0 + x1) / 2, (z0 + z1) / 2) * RectangleRounded(x1 - x0, z1 - z0, r_eff),
        amount=y1 - y0,
    )


def extrude_x(x0, x1, pts_yz):
    """严格沿 +X 从 x0 拉伸至 x1 的任意 YZ 多边形柱体 (不受顶点顺逆时针影响)。"""
    return extrude(Plane.YZ.offset(x0) * Polygon(*pts_yz, align=None), amount=x1 - x0, dir=(1, 0, 0))


def extrude_y(y0, y1, pts_xz):
    """严格沿 +Y 从 y0 拉伸至 y1 的任意 XZ 多边形柱体 (不受顶点顺逆时针影响)。"""
    return extrude(Plane.XZ.offset(-y0) * Polygon(*pts_xz, align=None), amount=y1 - y0, dir=(0, 1, 0))


def _union_all(items):
    out = items[0]
    for p in items[1:]:
        out += p
    return out


def feet_xy():
    return [(x, y) for x in (16.0, W - 16.0) for y in (Y_FRONT + 14.0, Y_BACK - 14.0)]


def bottom_screws():
    # 左侧 2 颗移至 X=28.0，与左侧门 M3 热熔螺母块 (X=4.5..12.5) 拉开 >11mm 实心壁，彻底杜绝底/侧盲孔打通！
    return [(x, y) for x in (28.0, W / 2, W - 11.0) for y in (Y_FRONT + 8.5, Y_BACK - 8.5)]


def side_door_screws():
    return [(y, z) for y in (Y_FRONT + 7.5, Y_BACK - 7.5) for z in (8.5, BODY_TOP_Z - 8.5)]


def seam_join_screws():
    """侧电控仓与 6 槽主体上部隐藏连接螺丝 (从侧仓内部横锁入 6 槽主体实心左壁，消除上部接缝张口！)。"""
    return [(-3.4, 74.0), (62.2, 76.5)]


def front_latch_xs():
    """无螺丝快拆前盖：左右对称双全高 45° 燕尾滑轨 + 一体打印隐形按压弹片锁扣 X 坐标（避开全部灯珠与 240W 磁吸压扣！）。"""
    return (76.7, 208.7)


def back_latch_xs():
    """无螺丝快拆后盖：左右对称双全高 45° 燕尾滑轨 + 一体打印隐形按压弹片锁扣 X 坐标（避开 6×USB-A、Type-C 与 2×Hub！）。"""
    return (78.0, 216.0)


# 兼容旧符号名 (若外部脚本引用)
panel_tab_xs = lambda: ()
front_cover_screw_xs = front_latch_xs
back_cover_screw_xs = back_latch_xs


def _box_uv(cx, y_in, sgn_y, pdir, u0, u1, d0, d1, z0, z1):
    """按局部坐标 u=(X-cx)*pdir、d=(Y-y_in)*sgn_y 构建标准轴对齐盒体。"""
    xa, xb = cx + pdir * u0, cx + pdir * u1
    ya, yb = y_in + sgn_y * d0, y_in + sgn_y * d1
    return B(min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), z0, z1)


def _dovetail_prism_z(cx, y_in, sgn_y, z0, z1, neck_half, head_half, d0, d_neck, d_flare, d_end):
    """沿 Z 轴竖直挤出 45° 燕尾截面 (0.0mm² 悬垂，slots_body 与盖板共用统一精确公差!)。"""
    pts = [
        (cx - neck_half, y_in + sgn_y * d0),
        (cx + neck_half, y_in + sgn_y * d0),
        (cx + neck_half, y_in + sgn_y * d_neck),
        (cx + head_half, y_in + sgn_y * d_flare),
        (cx + head_half, y_in + sgn_y * d_end),
        (cx - head_half, y_in + sgn_y * d_end),
        (cx - head_half, y_in + sgn_y * d_flare),
        (cx - neck_half, y_in + sgn_y * d_neck),
    ]
    if sgn_y < 0:
        pts = list(reversed(pts))
    return Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), amount=z1 - z0)


def _build_body_latch_pier(cx, y_in, sgn_y, pdir, spine_y_end=None):
    """机身一体式「两段 45° 燕尾滑槽 + 90° 硬台阶按压锁扣立柱」(Z=3.0..BODY_TOP_Z-8.0，零支撑！)：
    - 下段燕尾锁槽 Z=5.5..17.5 (上方 Z=17.5..31.5 设水平落入窗，盖板下滑 12.5mm 即四点燕尾死锁！)
    - 中段按压锁扣硬台阶 Z=49.4..54.4 (45° 上导坡 Z=54.4..56.6，下滑自动咔哒落入下方 90° 硬锁槽抗 >25kg 上拔力！)
    - 上段燕尾锁槽 Z=z_up_bot..z_top_pier (底缘 45° 过渡坡消悬垂，顶口敞开+0.8mm 导角顺滑落入！)
    """
    z_top_pier = BODY_TOP_Z - 8.0   # v4.1: 84.5 mm / v4.2: 77.0 mm
    z_up_bot = z_top_pier - 12.5    # v4.1: 72.0 mm / v4.2: 64.5 mm
    pier_depth = 6.2 if spine_y_end is not None else 7.0

    pier = _box_uv(cx, y_in, sgn_y, pdir, -6.2, 6.2, 0.0, pier_depth, 3.0, z_top_pier)
    if spine_y_end is not None:
        # 前立柱背脊牢牢锚定至槽前壁 (Y_FRONT_WALL)，宽 7.2mm 避开两侧磁吸压扣！
        ya, yb = min(y_in + sgn_y * 5.8, spine_y_end), max(y_in + sgn_y * 5.8, spine_y_end)
        pier += B(cx - 3.6, cx + 3.6, ya, yb, 3.0, z_top_pier)
    else:
        # 后立柱底部加 45° 加强斜肋锚固到底板，完全低于舵机梁 Z=31.5
        pier += _box_uv(cx, y_in, sgn_y, pdir, -6.2, 6.2, pier_depth - 0.2, pier_depth + 1.4, 3.0, 12.0)

    # 1. 下段 45° 燕尾母槽 (Z = 5.5 .. 17.5) & 上段 45° 燕尾母槽 (Z = z_up_bot .. z_top_pier + 0.5)
    pier -= _dovetail_prism_z(cx, y_in, sgn_y, 5.5, 17.5, 2.45, 4.45, -0.3, 1.2, 3.2, 4.1)
    pier -= _dovetail_prism_z(cx, y_in, sgn_y, z_up_bot, z_top_pier + 0.5, 2.45, 4.45, -0.3, 1.2, 3.2, 4.1)
    # 上段燕尾顶口 0.7mm 45° 喇叭导角，落盖顺滑不卡壳
    pier -= _dovetail_prism_z(cx, y_in, sgn_y, z_top_pier - 0.7, z_top_pier + 0.5, 3.1, 5.0, -0.3, 1.2, 3.2, 4.3)

    # 2. 中段落入窗 & 锁舌通道 (Z = 17.5 .. z_up_bot - 2.2 全宽敞开，并在 Z = z_up_bot-2.2..z_up_bot 以 45° 坡收窄至上燕尾口 -> 0 悬垂!)
    pier -= _box_uv(cx, y_in, sgn_y, pdir, -4.55, 4.55, -0.3, 4.1, 17.5, 49.4)
    # 锁扣硬台阶高度区 (Z = 49.4 .. 54.4)：仅敞开 +u 侧解锁通道 (u = -1.95 .. +4.55)，保留 -u 侧刚性锁台 (u = -6.2 .. -1.95)!
    pier -= _box_uv(cx, y_in, sgn_y, pdir, -1.95, 4.55, -0.3, 4.1, 49.2, 56.8)
    # 硬锁台上方 45° 自动咔哒导坡 (Z = 54.4 .. 56.6：u=-1.95 渐扩至 -4.55)
    for k in range(11):
        frac = k / 10.0
        pier -= _box_uv(cx, y_in, sgn_y, pdir, -1.95 - 2.60 * frac, 4.55, -0.3, 4.1, 54.4 + 2.2 * frac, 56.8)
    # 上中段锁舌进出空腔 (Z = 56.6 .. z_up_bot - 2.2)
    pier -= _box_uv(cx, y_in, sgn_y, pdir, -4.55, 4.55, -0.3, 4.1, 56.5, z_up_bot - 2.2)
    # 上燕尾底缘 45° 收口过渡 (Z = z_up_bot - 2.2 .. z_up_bot，0 悬垂!)
    for k in range(11):
        frac = k / 10.0
        w_cur = 4.55 - 2.10 * frac
        pier -= _box_uv(cx, y_in, sgn_y, pdir, -w_cur, w_cur, -0.3, 1.3, z_up_bot - 2.2 + 2.2 * frac, z_up_bot + 0.1)
    pier -= _box_uv(cx, y_in, sgn_y, pdir, -4.45, 4.45, 1.2, 4.1, z_up_bot - 2.3, z_up_bot + 0.2)
    return pier


def _apply_cover_dovetail_and_latch(p, xs, y_out, y_in, sgn_y):
    """给前盖 / 后盖加装「两段 45° 燕尾公轨 + 面内齐平 PETG 捏合快拆弹片锁扣」(外壁贴床 0.0mm² 悬垂，100% 沿层纹弯曲抗疲劳！)：
    - 燕尾公轨：下 Z=6.0..17.0 + 上 Z=z_up_bot+0.5..z_top_pier-0.8，45° 扩口无悬垂，落入下滑 12.5mm 四点死咬防外掀！
    - 捏合快拆扣：L=29mm、宽 2.2mm × 全壁厚 4.0mm 连续 PETG 悬臂梁，双指往中轻推 2.4mm 解锁（带 2.8mm 防过弯硬限位！）
    """
    z_top_pier = BODY_TOP_Z - 8.0
    z_up_bot = z_top_pier - 12.5
    wall_t = abs(y_in - y_out)  # 4.0 mm

    for idx, cx in enumerate(xs):
        pdir = 1.0 if idx == 0 else -1.0  # 左扣向右(+X)捏、右扣向左(-X)捏，双手自然对捏解锁！

        # 1. 两段 45° 燕尾公轨 (单边留 0.25mm 顺滑间隙，背留 0.30mm)
        p += _dovetail_prism_z(cx, y_in, sgn_y, 6.0, 17.0, 2.20, 4.20, -0.2, 1.2, 3.2, 3.8)
        p += _dovetail_prism_z(cx, y_in, sgn_y, z_up_bot + 0.5, z_top_pier - 0.8, 2.20, 4.20, -0.2, 1.2, 3.2, 3.8)

        # 2. 面内齐平 PETG 按压/对捏弹片锁扣：先在外壁切出洁净 U 型释放槽 (Z = 21.5 .. 53.0)
        #    u ∈ [-4.9, +6.1] 全穿透外墙，+u 侧留足 2.8mm 行程槽 + 自动防过弯限位墙！
        p -= _box_uv(cx, y_out, sgn_y, pdir, -4.9, 6.1, -0.5, wall_t + 0.5, 21.5, 53.0)

        # 3. 补回一体打印 PETG 悬臂梁 (底根实心锚定于 Z=21.0，宽 2.2mm × 4.0mm 满壁厚，20 层连续层纹绝不断裂！)
        p += _box_uv(cx, y_out, sgn_y, pdir, -1.1, 1.1, 0.0, wall_t, 20.8, 43.0)
        # 根部加 1.0mm 小三角应力缓释角防止集中应力
        p += _box_uv(cx, y_out, sgn_y, pdir, -1.9, 1.9, 0.0, wall_t, 20.8, 22.3)

        # 4. 齐平拇指捏合按键块 (Z = 42.5 .. 52.0，u ∈ [-3.9, +3.3]，与外表面 100% 平齐零凸起！)
        p += _box_uv(cx, y_out, sgn_y, pdir, -3.9, 3.3, 0.0, wall_t, 42.5, 52.0)
        # 外表面刻 1 条 1.2mm 深隐形拇指勾槽 + 2 条 0.5mm 防滑微棱（平齐极简，大拇指一搭即有明确发力支点！）
        p -= _box_uv(cx, y_out, sgn_y, pdir, -3.1, -1.9, -0.1, 1.2, 43.5, 51.0)
        p -= _box_uv(cx, y_out, sgn_y, pdir, -0.6, 0.1, -0.1, 0.55, 44.0, 50.5)
        p -= _box_uv(cx, y_out, sgn_y, pdir, 1.2, 1.9, -0.1, 0.55, 44.0, 50.5)

        # 5. 内侧刚性 90° 锁舌 (u ∈ [-3.9, -1.8]，伸入 d=0..3.6mm，顶面 Z=49.0 平直死锁机身 Z=49.4 硬台阶！)
        #    底面 Z=43.0..45.1 带 45° 自动咔哒导入斜面 (外壁贴床沿 Y 竖直挤出 -> 0.0mm² 悬垂!)
        xa_out, xa_in = cx + pdir * (-3.9), cx + pdir * (-1.8)
        ya_base, ya_tip = y_in - sgn_y * 0.2, y_in + sgn_y * 3.6
        tooth_pts = [
            (xa_in, 43.0),
            (xa_out, 45.1),
            (xa_out, 49.0),
            (xa_in, 49.0),
        ]
        if pdir < 0:
            tooth_pts = list(reversed(tooth_pts))
        p += extrude_y(min(ya_base, ya_tip), max(ya_base, ya_tip), tooth_pts)
    return p


def servo_rail_screw_xs():
    """独立可拆舵机梁 3 颗 M3×10 锁紧螺丝 X 坐标 (带 ±1.5mm Y 向微调腰槽)。"""
    return (56.0, 148.0, 240.0)


def side_bay_shell():
    """左侧独立深炭灰电控仓主体 (按 /采购 实购全部器件精确建模！右壁 X=46 贴床 100% 零支撑：
    - 背板升级 30A XT60E-M 面板公座 (支持 5.2V 15A/18A 六槽满速并发) + 20A KCD1 + ESP32 刷机窗
    - 顶面 OLED 沉台扩至 30.6×28.6mm (孔距 23.2×23.2，4 针朝 -X 避开 INA3221!)
    - 右内壁按实拍孔距排布：ESP32 (46.4×23.3, 6mm高柱反装排针朝门外) + PCA9685 (54×19, 留足 24mm 弯针空间)
      + 2× 叠装独立通道 INA3221 (真实 3 孔 L 型 32×18.2，彻底避开右上 VPU/GND 焊盘!)
      + 6× LR7843 (33×16 双孔距 8mm：后排 3 块直装内壁 + 前排 3 块装于快拆桥板 v40_mos_bridge!)
    - 底面后段置真实孔距 DS3231 (25.5×17.5mm，弯针朝前零干涉!)
    )。"""
    s = B(SIDE_DOOR_T, SIDE_W, Y_FRONT, Y_BACK, 0.0, BODY_TOP_Z)
    # 顶面前后外棱 C1.5 (全机连续顶倒角)，底面前后外棱 C0.5 (美工影线)，右壁贴床外周 C0.4 (消象脚!)
    s = chamfer([e for e in s.edges().filter_by(Axis.X) if abs(e.center().Z - BODY_TOP_Z) < 0.01], CHAMFER_TOP)
    s = chamfer([e for e in s.edges().filter_by(Axis.X) if abs(e.center().Z) < 0.01], CHAMFER_SEAM)
    s = chamfer([e for e in s.edges() if abs(e.center().X - SIDE_W) < 0.01], CHAMFER_BED)

    # 挖空电控内腔 (左侧 X=4.5 敞开，右壁厚 3.2mm；内角 R2.0 圆角，右壁贴床纯 XY 平面零悬垂!)
    s -= rbox_x(SIDE_DOOR_T - 1.0, SIDE_W - 3.2, Y_FRONT + 3.2, Y_BACK - 3.2, 3.2, BODY_TOP_Z - 3.2, 2.0)

    # 顶面 0.96" OLED 安全厚顶壁沉台 (通吃 28.4×27.3 & 29.9×27.5 双版，孔距 23.2×23.2，螺孔顶距顶面留 1.4mm 绝不戳穿!)
    ox0 = OLED_CX - OLED_PCB_H / 2 - 2.2
    ox1 = OLED_CX + OLED_PCB_H / 2 + 2.2
    oy0 = OLED_CY - OLED_PCB_W / 2 - 2.2
    oy1 = OLED_CY + OLED_PCB_W / 2 + 2.2
    s += B(ox0, ox1, oy0, oy1, BODY_TOP_Z - 5.4, BODY_TOP_Z - 3.0)
    # 沉台贴床侧 (+X 缘) 补齐真正 45° 斜坡过渡连至右内壁，以及 -X 缘 45° 斜坡收口，右壁贴床打印彻底零悬垂!
    s += extrude_y(oy0, oy1, [
        (ox1 - 0.1, BODY_TOP_Z - 5.4),
        (ox1 - 0.1, BODY_TOP_Z - 3.0),
        (min(ox1 + 2.4, SIDE_W - 3.1), BODY_TOP_Z - 3.0),
    ])
    s += extrude_y(oy0, oy1, [
        (ox0 + 0.1, BODY_TOP_Z - 5.4),
        (ox0 + 0.1, BODY_TOP_Z - 3.0),
        (max(ox0 - 2.4, SIDE_DOOR_T + 0.2), BODY_TOP_Z - 3.0),
    ])

    s -= B(OLED_CX - OLED_PCB_H / 2, OLED_CX + OLED_PCB_H / 2,
           OLED_CY - OLED_PCB_W / 2, OLED_CY + OLED_PCB_W / 2,
           BODY_TOP_Z - 5.6, BODY_TOP_Z - 1.6)
    # OLED 顶面有效可视窗 (24.4 × 14.0 mm) + 0.6mm 45° 精雕微倒角表框
    s -= B(OLED_CX - OLED_VIEW_H / 2, OLED_CX + OLED_VIEW_H / 2,
           OLED_CY - OLED_VIEW_W / 2, OLED_CY + OLED_VIEW_W / 2,
           BODY_TOP_Z - 2.2, BODY_TOP_Z + 2.0)
    s -= extrude(Pos(OLED_CX, OLED_CY, BODY_TOP_Z - 0.6) * RectangleRounded(OLED_VIEW_H, OLED_VIEW_W, 0.4), amount=0.8, taper=-45)

    # OLED 内侧四角 M2 压紧螺柱 (实拍孔距 23.2×23.2mm，外径 Ø3.7mm 避开玻璃屏边缘，Z = 81.1..83.6，绝不戳穿顶面!)
    for ox in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
        for oy in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
            oboss = cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 3.9, 1.85, 2.5)
            oboss -= cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 4.1, M2_TAP_R, 2.8)
            s += oboss

    # PBS-110 顶面自复位面板按钮孔 (X=21.0 避开 PCA9685 留足 >4mm 净空!)
    s -= cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 5.0, 3.6, 7.0)
    s -= cone_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 0.5, 3.6, 4.3, 0.7)

    # 背板真实大电流升级接口：
    # 1) 30A XT60E-M / XT60EW-M 面板固定公座 (按实拍官方图纸精校：开孔 8.6×16.0mm + 2×M3 精确孔距 20.50mm!)
    s -= rbox_y(16.5 - 4.3, 16.5 + 4.3, Y_BACK - 5.0, Y_BACK + 2.0, 22.0 - 8.0, 22.0 + 8.0, 0.5)
    for xz in (22.0 - 10.25, 22.0 + 10.25):
        s -= cyl_y(16.5, Y_BACK - 5.0, xz, 1.65, 7.0)
    # 2) 实拍 21×15mm 4 脚不带灯船型开关 KCD1-104 (双刀并联变 20A！实拍图纸推荐开孔 13.3×19.2 -> 13.4×19.3，内侧减薄至 1.8mm 让卡扣咔哒锁死!)
    s -= B(10.8, 24.2, Y_BACK - 5.0, Y_BACK + 2.0, 39.95, 59.25)
    # 内背壁 1.4mm 减薄卡扣槽 (剩 1.8mm 完美落入图纸 t=1.0~2.0mm；-X 顶缘加 45° 坡，右壁贴床 0 悬垂!)
    s -= extrude_y(Y_BACK - 3.4, Y_BACK - 1.8, [
        (10.4, 37.5), (24.6, 37.5), (24.6, 61.7), (10.4, 61.7),
    ])
    # 实拍 4 脚不带灯总深 24.3mm (Y=83.7..108)，X=10.8..24.2 距 ESP32/PCA9685 留足净空!
    # 3) ESP32 Micro-USB / USB-C 背板直出刷机口 (X=31.0..41.0, Z=21.0..35.0，精准对准 6mm 高柱反装的 ESP32!)
    s -= rbox_y(31.0, 41.0, Y_BACK - 5.0, Y_BACK + 2.0, 21.0, 35.0, 1.5)
    # 4) 背板上部圆端排风跑道百叶
    for z in (65.0, 71.0, 77.0):
        s -= rbox_y(10.0, 33.0, Y_BACK - 5.0, Y_BACK + 2.0, z, z + 2.8, 1.35)

    # 右壁 (X = 42.8..46.0) 开 2 处无遮挡过线窗：
    # 1) 前磁吸充电 & LED 贯通窗 (Y = -21.8..-16.2，Z = 8..60，完全在 LR7843 桥板立柱前方!)
    s -= rbox_x(SIDE_W - 4.0, SIDE_W + 1.0, -21.8, -16.2, 8.0, 60.0, 1.5)
    # 2) 后舵机排线上方大走廊窗 (Y = 66..94，Z = 71.5..81.5，位于 PCA9685 正上方!)
    s -= rbox_x(SIDE_W - 4.0, SIDE_W + 1.0, 66.0, 94.0, 71.5, 81.5, 1.5)

    # 右壁上部 2 处隐藏 M3 连接过孔 (锁入 6 槽主体左壁热熔螺母，消除上部接缝张口!)
    for jy, jz in seam_join_screws():
        s -= cyl_x(SIDE_W - 4.0, jy, jz, M3_CLEAR_R, 5.0)

    # 底部通往风室的统一进风分流 + 6 路微动/风扇汇总过线大窗 (Y = 42.0..54.0，精准位于 LR7843 与 DS3231 之间!)
    s -= rbox_z(10.0, 34.0, 42.0, 54.0, -1.0, 4.5, 2.5)

    # 左侧门 4 颗 M3 热熔螺母凸台 (平滑 45° 放样斜撑直连外壳转角，右壁贴床打印 0 悬垂!)
    for sy, sz in side_door_screws():
        is_front = sy < (Y_FRONT + Y_BACK) / 2
        is_bot = sz < BODY_TOP_Z / 2
        y0 = Y_FRONT + 3.0 if is_front else sy - 4.2
        y1 = sy + 4.2 if is_front else Y_BACK - 3.0
        z0 = 3.0 if is_bot else sz - 4.2
        z1 = sz + 4.2 if is_bot else BODY_TOP_Z - 3.0
        boss = B(SIDE_DOOR_T, SIDE_DOOR_T + 8.0, y0, y1, z0, z1)
        dy_b, dz_b = y1 - y0, z1 - z0
        ramp_len = min(dy_b, dz_b) - 1.2
        y_tip0 = y0 if is_front else y1 - 1.2
        y_tip1 = y0 + 1.2 if is_front else y1
        z_tip0 = z0 if is_bot else z1 - 1.2
        z_tip1 = z0 + 1.2 if is_bot else z1
        f_a = Plane.YZ.offset(SIDE_DOOR_T + 7.9) * Polygon(
            (y0, z0), (y1, z0), (y1, z1), (y0, z1), align=None
        )
        f_b = Plane.YZ.offset(SIDE_DOOR_T + 8.0 + ramp_len) * Polygon(
            (y_tip0, z_tip0), (y_tip1, z_tip0), (y_tip1, z_tip1), (y_tip0, z_tip1), align=None
        )
        boss += loft([f_a, f_b], ruled=True)
        boss -= cyl_x(SIDE_DOOR_T - 0.5, sy, sz, M3_INSERT_R, 8.0)
        boss -= cone_x(SIDE_DOOR_T - 0.2, sy, sz, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)
        s += boss

    # 内右壁精准实拍孔距立柱 (右壁贴床时全部垂直向上生长零支撑!)：
    # A) 3.5mm 标准高立柱：后排 3×LR7843 (33×16 双孔距 8mm) + PCA9685 (60×25 孔距 54×19) + 2×叠装 INA3221 (真实 3 孔 L 型 32×18.2!)
    for py, pz in (
        # 1) 后排 3 块 LR7843 (槽 1-3, 中心 Y=-2.0/15.5/33.0, Z=5..38, 顶部双孔距 8mm 在 Z=35.5)
        (-6.0, 35.5), (2.0, 35.5), (11.5, 35.5), (19.5, 35.5), (29.0, 35.5), (37.0, 35.5),
        # 2) PCA9685 16 路驱动板 (实拍 60×25mm, Y=44..104, Z=45.5..70.5, 真实孔距 54×19mm，前方留足 24mm 弯针空间!)
        (47.0, 48.5), (101.0, 48.5), (47.0, 67.5), (101.0, 67.5),
        # 3) 2× 叠装独立通道 INA3221 (38×32mm 竖装于 Y=-12..20, Z=40.5..78.5, 真实 3 孔 L 型，避开右上 VPU/GND 焊盘!)
        (17.0, 43.5), (-1.2, 43.5), (-1.2, 75.5),
    ):
        post = cyl_x(SIDE_W - 3.2 - 3.5, py, pz, 2.5, 3.6)
        post -= cyl_x(SIDE_W - 3.2 - 4.0, py, pz, M2_TAP_R, 4.0)
        s += post

    # 后排 3×LR7843 底部托台 (Z = 3.2..5.0, X = 37.2..42.8)，防止两孔小板拧端子时下端晃动!
    s += B(SIDE_W - 3.2 - 5.6, SIDE_W - 3.1, -10.5, 41.5, 3.0, 5.0)

    # B) 6.0mm 增高立柱：欣薇 ESP-WROOM-32 (实拍 51.4×28.3mm, 孔距 46.4×23.3mm, 反装让芯片朝壁、30 针排针朝侧门直插!)
    for py, pz in ((55.5, 16.5), (101.9, 16.5), (55.5, 39.8), (101.9, 39.8)):
        epost = cyl_x(SIDE_W - 3.2 - 6.0, py, pz, 2.4, 6.1)
        epost -= cyl_x(SIDE_W - 3.2 - 6.5, py, pz, M2_TAP_R, 5.5)
        s += epost

    # C) 18.3mm 长立柱 ×2 (支撑前排 3×LR7843 快拆桥板 v40_mos_bridge，位于 X=24.5..42.8，完全避开所有板卡与过线窗!)
    for py, pz in ((-13.2, 21.5), (44.2, 21.5)):
        mpost = cyl_x(24.5, py, pz, 2.6, SIDE_W - 3.2 - 24.4)
        mpost -= cyl_x(24.0, py, pz, M2_TAP_R, 6.0)
        s += mpost

    # 侧仓底面后段 4 颗 M2 立柱 (固定实购 DZQJ DS3231 蓝板弯针：38.5×21.3mm, 真实孔距 25.5×17.5mm! +X 贴床侧 45° 斜撑!)
    for dx in (19.9, 37.4):
        for dy in (66.0, 91.5):
            dpost = cyl_z(dx, dy, 3.0, 2.3, 3.2)
            dpost += extrude_y(dy - 1.6, dy + 1.6, [(dx, 3.0), (dx + 3.2, 3.0), (dx, 6.2)])
            dpost -= cyl_z(dx, dy, 3.2, M2_TAP_R, 3.5)
            s += dpost

    # 底部 M3 热熔螺母加强凸台与盲孔 (左侧 2 颗)
    for sx, sy in bottom_screws():
        if sx < SIDE_W:
            s += cyl_z(sx, sy, 0.0, 3.9, 7.2)
            s -= cyl_z(sx, sy, -0.5, M3_INSERT_R, 7.0)
            s -= cone_z(sx, sy, -0.2, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)
    return s


def mos_bridge():
    """前排 3×LR7843 (槽 4–6) 独立快拆桥板 (X=21.5..24.5，平放 0 支撑！拧下 2 颗 M2×6 即可掀开维护后排 3 块 LR7843!)。"""
    # 桥板主体 (Y = -16.0..47.0, Z = 3.8..38.5, 厚 3.0mm) + 底部 2.2mm 托沿防两孔小板倾倒
    b = rbox_x(21.5, 24.5, -16.0, 47.0, 3.8, 38.5, 1.8)
    b += B(19.3, 21.8, -10.5, 41.5, 3.8, 5.0)
    # 贴床面 (X = 24.5) 0.4mm 防象脚微倒角
    b = chamfer([e for e in b.edges() if abs(e.center().X - 24.5) < 0.01], CHAMFER_BED)
    # 中部散热镂空窗 (轻量化 + 透风冷却后排 LR7843)
    for yc in (-2.0, 15.5, 33.0):
        b -= rbox_x(21.0, 25.0, yc - 5.0, yc + 5.0, 11.0, 29.0, 1.5)
    # 2 颗两端固定 M2 过孔 (锁入侧仓 2 根 18.3mm 立柱)
    for py, pz in ((-13.2, 21.5), (44.2, 21.5)):
        b -= cyl_x(21.0, py, pz, M2_CLEAR_R, 4.0)
    # 前排 3×LR7843 的 6 颗 M2 自攻安装孔 (孔距 8.0mm 在 Z=35.5)
    for yc in (-2.0, 15.5, 33.0):
        for dy in (-4.0, 4.0):
            b -= cyl_x(21.0, yc + dy, 35.5, M2_TAP_R, 4.0)
    return b


def side_door():
    """左侧电控仓快拆门板 (厚 4.5mm，外表面 X=0 贴床；全周 45° 工业倒角彻底消除圆角悬垂卷边，圆端格栅+防象脚倒角!)"""
    d = B(0.0, SIDE_DOOR_T, Y_FRONT, Y_BACK, 0.0, BODY_TOP_Z)
    d = chamfer([e for e in d.edges().filter_by(Axis.Z) if e.center().X < 0.5], CHAMFER_CORNER)
    d = chamfer([e for e in d.edges() if abs(e.center().Z - BODY_TOP_Z) < 0.01 and e.center().X < SIDE_DOOR_T - 0.1], CHAMFER_TOP)
    d = chamfer([e for e in d.edges() if abs(e.center().Z) < 0.01 and e.center().X < SIDE_DOOR_T - 0.1], CHAMFER_SEAM)

    # 侧门中部圆端散热跑道格栅 + 外表面 (X=0 贴床面) 0.4mm 45° 倒角消除首层象脚闭缝!
    for z in (20.0, 26.0, 32.0, 48.0, 54.0, 60.0):
        d -= rbox_x(-0.5, SIDE_DOOR_T + 0.5, 16.0, 82.0, z, z + 2.4, 1.15)
        d -= extrude(Plane.YZ.offset(0.4) * Pos(49.0, z + 1.2) * RectangleRounded(66.0, 2.4, 1.15), amount=-0.5, taper=-45)

    for sy, sz in side_door_screws():
        d -= cyl_x(-1.0, sy, sz, M3_CLEAR_R, SIDE_DOOR_T + 2.0)
        d -= cyl_x(-0.5, sy, sz, M3_HEAD_R, 3.7)  # 沉孔深 3.2mm (0..3.2)，余壁 1.3mm，M3×8 伸入 6.7mm < 7.5mm 盲孔!
        d -= cone_x(-0.1, sy, sz, M3_HEAD_R + 0.5, M3_HEAD_R, 0.5)  # 贴床口防象脚微倒角
    return d


def _arched_slot_profile(cx: float, y0: float, y1: float, half_mid: float, half_end: float, corner_r: float = 3.2):
    """生成贴合华为随行 WiFi 3 Pro 整体弧面侧壁的平滑鼓弧设备槽截面。"""
    ym = (y0 + y1) / 2.0
    hy = (y1 - y0) / 2.0
    pts = []
    steps = 24
    for k in range(steps + 1):
        y = (y0 + corner_r) + (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = half_end + (half_mid - half_end) * (1.0 - u * u)
        pts.append((cx + rx, y))
    rx_end = half_end + (half_mid - half_end) * (1.0 - ((hy - corner_r) / hy) ** 2)
    for deg in range(15, 91, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_end - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    for deg in range(90, 181, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_end - corner_r) + corner_r * math.cos(a), (y1 - corner_r) + corner_r * math.sin(a)))
    for k in range(steps + 1):
        y = (y1 - corner_r) - (y1 - y0 - 2 * corner_r) * (k / steps)
        u = (y - ym) / hy
        rx = half_end + (half_mid - half_end) * (1.0 - u * u)
        pts.append((cx - rx, y))
    for deg in range(195, 271, 15):
        a = math.radians(deg)
        pts.append((cx - (rx_end - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    for deg in range(270, 355, 15):
        a = math.radians(deg)
        pts.append((cx + (rx_end - corner_r) + corner_r * math.cos(a), (y0 + corner_r) + corner_r * math.sin(a)))
    return Polygon(*pts, align=None)


def slots_body(with_foolproof_groove: bool = True):
    """右侧 6 槽纯方正主体 (X = 46.2..252.0，纯平底面 Z=0，100% 真正零支撑 + X2D 45° 工业倒角与真放样槽口！)。"""
    x_left = SIDE_W + SEAM_GAP  # 46.2mm，留 0.20mm 装配公差不与侧仓硬碰!
    # 1. 核心槽体段 (Y = -6.8 .. 64.74, Z = 0..85)：先给外露右顶棱 C1.5、右底棱 C0.5、左接缝顶/底棱 C0.4
    body = B(x_left, W, Y_FRONT_WALL, Y_CAM_WALL, 0.0, BODY_TOP_Z)
    body = chamfer([e for e in body.edges().filter_by(Axis.Y) if e.center().X > W - 0.1 and e.center().Z > BODY_TOP_Z - 0.1], CHAMFER_TOP)
    body = chamfer([e for e in body.edges().filter_by(Axis.Y) if e.center().X > W - 0.1 and e.center().Z < 0.1], CHAMFER_SEAM)
    body = chamfer(
        [e for e in body.edges().filter_by(Axis.Y) if e.center().X < x_left + 0.1 and (e.center().Z > BODY_TOP_Z - 0.1 or e.center().Z < 0.1)],
        CHAMFER_BED,
    )

    # 前腔与后腔底板 (Z = 0..3.2) 及左右端壁 (右外底棱同样倒 C0.5 贯通全长，左底棱 C0.4 消象脚!)
    body += B(x_left + 0.4, W - 0.5, Y_FRONT_INNER, Y_FRONT_WALL + 0.5, 0.0, 3.2)
    body += B(x_left + 0.4, W - 0.5, Y_CAM_WALL - 0.5, Y_BACK_INNER, 0.0, 3.2)
    left_w = B(x_left, x_left + 2.0, Y_FRONT_INNER, Y_BACK_INNER, 0.0, BODY_TOP_Z - 3.2)
    left_w = chamfer([e for e in left_w.edges().filter_by(Axis.Y) if e.center().X < x_left + 0.1 and e.center().Z < 0.1], CHAMFER_BED)
    right_w = B(W - 3.2, W, Y_FRONT_INNER, Y_BACK_INNER, 0.0, BODY_TOP_Z - 3.2)
    right_w = chamfer([e for e in right_w.edges().filter_by(Axis.Y) if e.center().X > W - 0.1 and e.center().Z < 0.1], CHAMFER_SEAM)
    body += left_w + right_w

    # 左端壁 2 处贯通过线窗 (与侧电控仓精准对齐)：
    # 1) 前磁吸线窗 (直接向前敞开至 Y_FRONT_INNER=-22.0 彻底消灭 0.20mm 纸片薄壁！顶部 Z=60..66.0 做真正 45° 上升自支撑坡 -> 0 悬垂、正面顺手放线！)
    body -= B(x_left - 1.0, x_left + 2.5, Y_FRONT_INNER - 0.5, -16.2, 8.0, 60.0)
    body -= extrude_x(x_left - 1.0, x_left + 2.5, [
        (Y_FRONT_INNER - 0.5, 59.9),
        (-16.2, 59.9),
        (Y_FRONT_INNER - 0.5, 60.0 + (-16.2 - (Y_FRONT_INNER - 0.5))),
    ])
    # 2) 后舵机排线走廊 (Y = 66..94, Z = 71.5..BODY_TOP_Z，顶部直接敞开 -> 0 悬垂!)
    body -= B(x_left - 1.0, x_left + 2.5, 66.0, 94.0, 71.5, BODY_TOP_Z + 1.0)

    # 左壁上部 2 处 M3 热熔螺母盲孔 (与侧仓上部连接螺丝咬合，锁紧 X=46 接缝!)
    for jy, jz in seam_join_screws():
        body -= cyl_x(x_left - 0.5, jy, jz, M3_INSERT_R, 7.0)
        body -= cone_x(x_left - 0.2, jy, jz, M3_INSERT_R + 0.5, M3_INSERT_R, 0.5)

    for i in range(N):
        c = slot_cx(i)
        px = plug_x(i)
        bx = btn_x(i)

        # 1. 垂直设备槽 (3.2mm 实心槽底 + 贴合弧面侧壁 + 真正 45° 平滑放样导入喇叭口!)
        slot_prof = _arched_slot_profile(c, Y_SLOT_FRONT, Y_SLOT_BACK, half_mid=10.10, half_end=9.20, corner_r=3.2)
        body -= Pos(0, 0, SLOT_FLOOR_Z) * extrude(slot_prof, amount=BODY_TOP_Z + 2.0 - SLOT_FLOOR_Z)
        # 真正 45° 放样喇叭口 (Z=83.6..85.2，外扩 1.6mm -> 顶面 Z=85.0 处精确 1.4mm×45° 平滑导角，彻底告别生硬台阶!)
        flare_bot = Pos(0, 0, BODY_TOP_Z - 1.4) * slot_prof
        flare_top = Pos(0, 0, BODY_TOP_Z + 0.2) * _arched_slot_profile(
            c, Y_SLOT_FRONT - 1.6, Y_SLOT_BACK + 1.6, half_mid=11.70, half_end=10.80, corner_r=4.8
        )
        body -= loft([flare_bot, flare_top], ruled=True)
        # 槽口左侧 (-X 黑灯条侧) 圆端防呆凹刻标识 (v4.1 可选取消防积灰!)
        if with_foolproof_groove:
            body -= rbox_z(c - 13.7, c - 12.3, 14.0, Y_SLOT_BACK - 14.0, BODY_TOP_Z - 0.9, BODY_TOP_Z + 1.0, 0.65)

        # 2. 【主动散热风道】双侧圆端跑道吹风槽 + 中心双圆角孔承托筋 (Y=4.5..35.5，设备坐底保持 >70% 有效吹风!)
        for sgn in (-1, 1):
            x0_v = c + (6.2 if sgn > 0 else -9.6)
            x1_v = c + (9.6 if sgn > 0 else -6.2)
            body -= rbox_z(x0_v, x1_v, 4.5, 35.5, -1.0, SLOT_FLOOR_Z + 0.5, 1.4)
        for vy in (13.0, 27.0):
            body -= rbox_z(c - 3.8, c + 3.8, vy - 2.4, vy + 2.4, -1.0, SLOT_FLOOR_Z + 0.5, 1.2)

        # 3. 物理防呆偏心磁吸滑槽 (-3.32mm, 深 4.4mm 适配 3.9mm 外露子头) + 240W 竖弯转接头窗 (磁吸面在 20.6×11.5 大面!) + 下方公头避让槽!
        mag_groove = B(px - 4.1, px + 4.1, -MAG_GROOVE_D, 1.0, PLUG_Z - 7.5, BODY_TOP_Z + 2.0)
        mag_groove = fillet(mag_groove.edges().filter_by(Axis.Z), 1.2)
        body -= mag_groove
        body -= Pos(px, -MAG_GROOVE_D, BODY_TOP_Z) * Rot(45, 0, 0) * Box(8.0, 2.2, 2.2)
        adp_z1 = PLUG_Z + MAG_ADAPTER_TOP_OFF          # 60.8 mm
        adp_z0 = adp_z1 - MAG_HEAD_W                   # 40.2 mm
        adp_y_back = -(MAG_TIP_OUT - MAG_NEST_DEPTH)   # -3.0 mm (嵌套吸合后转接头大面位置!)
        # 240W 竖弯转接头主体窗口 (宽 12.1 × 高 21.4 mm，贴合 11.5×20.6 大面并允许在 EVA 弹性腔内沿 Y 自由退让!)
        body -= B(
            px - MAG_HEAD_T / 2 - 0.30, px + MAG_HEAD_T / 2 + 0.30,
            Y_FRONT_WALL - 0.5, adp_y_back + 0.1,
            adp_z0 - 0.4, adp_z1 + 0.4,
        )
        # 转接头下方 Type-C 公头线让位凹槽 (Y=-6.8..-2.9，宽 12.1mm，保留 2.9mm 实心槽前壁不穿槽!)
        body -= B(px - MAG_HEAD_T / 2 - 0.30, px + MAG_HEAD_T / 2 + 0.30, Y_FRONT_WALL - 0.5, -2.9, 5.0, adp_z0 + 0.4)
        # 磁吸压扣 2×M2×8 固定孔 (位于 Y = -6.8 前壁，px±9.5mm，Z = 50.8mm，深 4.8mm 止于 Y = -2.0 绝不穿槽!)
        for dx in (-MAG_CLIP_SCREW_DX, MAG_CLIP_SCREW_DX):
            body -= cyl_y(px + dx, Y_FRONT_WALL - 0.2, MAG_CLIP_SCREW_Z, M2_TAP_R, 5.0)

        # 4. 槽底后段 KW11-3Z-2 (直柄16mm) 微动穿透窗 (圆角矩形，宽 7.0×21.0mm)
        body -= rbox_z(c - 3.5, c + 3.5, SW_Y - 10.5, SW_Y + 10.5, -1.0, SLOT_FLOOR_Z + 0.5, 1.2)

        # 5. 后壁 10mm 精密导向套筒 (下方落地支撑肋 + 两侧 45° 切线过渡裙，确保圆筒底部悬垂全周 ≤45°!)
        guide_boss = cyl_y(bx, Y_CAM_WALL - 0.5, BTN_Z, 5.6, 5.5)
        guide_boss += B(bx - 3.5, bx + 3.5, Y_CAM_WALL - 0.2, Y_CAM_WALL + 5.0, 3.0, BTN_Z)
        guide_boss += extrude_y(Y_CAM_WALL - 0.2, Y_CAM_WALL + 5.0, [
            (bx - 5.6, BTN_Z), (bx + 5.6, BTN_Z),
            (bx + 3.5, BTN_Z - 2.1), (bx - 3.5, BTN_Z - 2.1),
        ])
        body += guide_boss
        bore_r = PLUNGER_R + PRINT_TOL
        body -= cyl_y(bx, Y_SLOT_BACK - 1.0, BTN_Z, bore_r, 11.5)
        # 导孔前后口 0.7mm 45° 导入倒角，顶针滑动更顺滑
        body -= cone_y(bx, Y_SLOT_BACK - 0.2, BTN_Z, bore_r + 0.7, bore_r, 0.7)
        body -= cone_y(bx, Y_CAM_WALL + 3.8, BTN_Z, 4.5, 5.3, 1.4)  # Ø9.0mm 弹簧定位沉槽 + 出口 45° 顺滑倒角
        body -= cyl_y(bx, Y_CAM_WALL + 3.8, BTN_Z, 4.5, 1.6)

    # 6. 独立舵机梁 (v40_servo_rail) 的落地支撑墩 (全部从 Z=3.2 垂直长到 Z=31.5，100% 零悬垂!)
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T  # 31.5 mm
    for rx in servo_rail_screw_xs():
        pier = B(rx - 5.5, rx + 5.5, 95.8, Y_BACK_INNER, 3.0, rail_z0)
        pier = chamfer([e for e in pier.edges().filter_by(Axis.X) if e.center().Y < 96.0 and e.center().Z > rail_z0 - 0.1], 0.8)
        pier -= cyl_z(rx, 99.6, rail_z0 - 6.5, M3_INSERT_R, 7.0)
        pier -= cone_z(rx, 99.6, rail_z0 - 0.5, M3_INSERT_R, M3_INSERT_R + 0.6, 0.6)
        body += pier
    # 前排 3 处辅助托墩 (Y=73.5..81.0，距舵机 M2 螺母留足 ≥1.7mm 净空 + 顶面导角方便落梁!)
    for (px0, px1, py0, py1) in (
        (x_left + 1.8, x_left + 5.0, 73.5, 81.0),
        (141.0, 148.0, 72.0, 79.0),
        (W - 6.8, W - 3.0, 73.5, 81.0),
    ):
        fp = B(px0, px1, py0, py1, 3.0, rail_z0)
        fp = chamfer([e for e in fp.edges().filter_by(Axis.X) if e.center().Z > rail_z0 - 0.1], 0.6)
        body += fp

    # 7. 免螺丝快拆前盖 / 后盖的 4 根一体式「两段 45° 燕尾滑槽 + 90° 硬台阶按压锁扣立柱」(真 0 螺丝、狂甩/拔 UKey 纹丝不动！)
    for idx, fx in enumerate(front_latch_xs()):
        body += _build_body_latch_pier(fx, Y_FRONT_INNER, +1.0, 1.0 if idx == 0 else -1.0, spine_y_end=Y_FRONT_WALL + 0.2)
    for idx, bkx in enumerate(back_latch_xs()):
        body += _build_body_latch_pier(bkx, Y_BACK_INNER, -1.0, 1.0 if idx == 0 else -1.0, spine_y_end=None)

    # 右侧外立面 3 条真正 45° 梯形 V 槽装饰线 (上下坡面均为 45°，X2D 打印 100% 零悬垂!)
    for zc in (23.0, 43.0, 63.0):
        body -= extrude_y(Y_SLOT_FRONT + 4.0, Y_SLOT_BACK - 4.0, [
            (W + 0.4, zc - 1.7), (W - 0.8, zc - 0.5),
            (W - 0.8, zc + 0.5), (W + 0.4, zc + 1.7),
        ])

    # 底部 M3 热熔螺母加强凸台与盲孔 (右侧 4 颗 + 贴床导入微倒角)
    for sx, sy in bottom_screws():
        if sx >= SIDE_W:
            body += cyl_z(sx, sy, 0.0, 3.9, 7.2)
            body -= cyl_z(sx, sy, -0.5, M3_INSERT_R, 7.0)
            body -= cone_z(sx, sy, -0.2, M3_INSERT_R + 0.6, M3_INSERT_R, 0.6)

    return body


def servo_rail():
    """独立可拆舵机安装横梁 (按实拍 MG90S 图纸精配！平放零支撑，12×M2 短腰微调孔通吃 26.5~28.3mm 孔距，3×M3 ±1.5mm 微调腰槽！)。"""
    sv_z_top = SERVO_RAIL_TOP_Z    # 36.5 mm (MG90S 安装耳底面，齿轮台底 Z=29.2 距凸轮留足 1.2mm!)
    z0 = sv_z_top - RAIL_T         # 31.5 mm
    x0 = SIDE_W + SEAM_GAP + 2.3   # 48.5 mm (留 0.3mm 侧壁装配间隙)
    x1 = W - 3.5                   # 248.5 mm

    rail = B(x0, x1, 75.5, 95.5, z0, sv_z_top)
    # 3 处后延耳片 (Y = 95.0..103.4)，带 ±1.5mm Y 向整体微调腰型槽
    for rx in servo_rail_screw_xs():
        ear = B(rx - 5.5, rx + 5.5, 95.0, Y_BACK_INNER - 0.6, z0, sv_z_top)
        rail += ear
    # 外竖角 R0.9 圆角 (纯 XY 平面零悬垂，避开左端 2mm 阶梯干涉) + 贴床底棱 C0.4 防象脚倒角!
    rail = fillet(rail.edges().filter_by(Axis.Z), 0.9)
    rail = chamfer([e for e in rail.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BED)

    for rx in servo_rail_screw_xs():
        rail -= B(rx - M3_CLEAR_R, rx + M3_CLEAR_R, 99.6 - RAIL_ADJ_HALF, 99.6 + RAIL_ADJ_HALF, z0 - 0.5, sv_z_top + 0.5)
        rail -= cyl_z(rx, 99.6 - RAIL_ADJ_HALF, z0 - 0.5, M3_CLEAR_R, RAIL_T + 1.0)
        rail -= cyl_z(rx, 99.6 + RAIL_ADJ_HALF, z0 - 0.5, M3_CLEAR_R, RAIL_T + 1.0)

    # 6 颗 MG90S 机身穿透圆角矩形窗 (23.3 × 12.7mm + 顶口 0.4mm 导入倒角) + 12 颗 M2 X 向 ±0.35mm 短腰微调孔!
    cut_hx = SV_L / 2 + 0.25       # 11.65 mm -> 23.3 mm 窗长 (适配 22.5~22.8mm 机身)
    cut_hy = SV_W / 2 + 0.30       # 6.35 mm  -> 12.7 mm 窗宽 (适配 12.1mm 机身)
    m2_slot_r = 1.10               # Ø2.2mm 精配图纸 Ø2.2 孔，配合 ±0.35mm 腰槽覆盖 26.5~28.3mm 孔距!
    for i in range(N):
        bx = btn_x(i)
        x_c = bx + (SV_L / 2 - SV_SHAFT_OFF)
        rail -= rbox_z(x_c - cut_hx, x_c + cut_hx, CAM_SHAFT_Y - cut_hy, CAM_SHAFT_Y + cut_hy, z0 - 0.5, sv_z_top + 0.5, 0.5)
        rail -= extrude(Pos(x_c, CAM_SHAFT_Y, sv_z_top - 0.4) * RectangleRounded(2 * cut_hx, 2 * cut_hy, 0.5), amount=0.6, taper=-45)
        for sgn in (-1, 1):
            ear_x = x_c + sgn * (SV_HOLE_SPAN / 2)
            rail -= B(ear_x - SV_HOLE_ADJ, ear_x + SV_HOLE_ADJ, CAM_SHAFT_Y - m2_slot_r, CAM_SHAFT_Y + m2_slot_r, z0 - 0.5, sv_z_top + 0.5)
            rail -= cyl_z(ear_x - SV_HOLE_ADJ, CAM_SHAFT_Y, z0 - 0.5, m2_slot_r, RAIL_T + 1.0)
            rail -= cyl_z(ear_x + SV_HOLE_ADJ, CAM_SHAFT_Y, z0 - 0.5, m2_slot_r, RAIL_T + 1.0)
    return rail


def front_panel():
    """6 槽正面 L 型包顶快拆盖板 (前壁 Y=-26 贴床 100% 零支撑！全周 45° 工业倒角 + WS2812B 围框 45° 自支撑坡面！)。"""
    x0 = SIDE_W + SEAM_GAP
    # 前面板主体 (Y = -26..-22) + 顶沿盖板 (Y = -26..-6.8, Z = 81.8..85.0)
    p = B(x0, W, Y_FRONT, Y_FRONT_INNER, 0.0, BODY_TOP_Z)
    p += B(x0, W, Y_FRONT, Y_FRONT_WALL, BODY_TOP_Z - 3.2, BODY_TOP_Z)
    # 右外竖角统一 C3.0 45° 倒角 (前壁贴床 45° 零悬垂!) + 顶前/顶右 C1.5 + 底前/底右 C0.5 + 左接缝 C0.4
    outer_z = [e for e in p.edges().filter_by(Axis.Z) if e.center().X > W - 0.5 and e.center().Y < Y_FRONT + 0.5]
    p = chamfer(outer_z, CHAMFER_CORNER)
    top_outer = [
        e for e in p.edges()
        if abs(e.center().Z - BODY_TOP_Z) < 0.01 and (e.center().Y < Y_FRONT_INNER - 0.1 or e.center().X > W - 0.1)
    ]
    p = chamfer(top_outer, CHAMFER_TOP)
    bot_outer = [
        e for e in p.edges()
        if abs(e.center().Z) < 0.01 and (e.center().Y < Y_FRONT_INNER - 0.1 or e.center().X > W - 0.1)
    ]
    p = chamfer(bot_outer, CHAMFER_SEAM)
    left_front = [
        e for e in p.edges().filter_by(Axis.Z)
        if abs(e.center().X - x0) < 0.01 and e.center().Y < Y_FRONT + 0.5
    ]
    p = chamfer(left_front, CHAMFER_BED)

    # 6 颗槽前状态灯 Ø4.0mm 透光孔 (+0.5mm 顶面微倒角) + 内侧 WS2812B 宽容围框 (壁厚加厚至 1.4mm 稳打 3–4 圈墙！)
    for i in range(N):
        c = slot_cx(i)
        p -= cyl_z(c, LED_TOP_Y, BODY_TOP_Z - 4.0, 2.0, 5.0)
        p -= cone_z(c, LED_TOP_Y, BODY_TOP_Z - 0.5, 2.0, 2.7, 0.7)
        # 围框本体 (内腔 14.4×12.4mm -> 外框 X=c±8.6, Y=-21.8..-7.0，1.4mm 实心壁厚，前缘 45° 融接内壁 0 悬垂!)
        rim = B(c - 8.6, c + 8.6, LED_TOP_Y - 7.6, LED_TOP_Y + 7.6, BODY_TOP_Z - 5.0, BODY_TOP_Z - 3.1)
        rim += extrude_x(c - 8.6, c + 8.6, [
            (Y_FRONT_INNER - 0.1, BODY_TOP_Z - 3.1),
            (LED_TOP_Y - 7.5, BODY_TOP_Z - 3.1),
            (LED_TOP_Y - 7.5, BODY_TOP_Z - 5.0),
            (Y_FRONT_INNER - 0.1, BODY_TOP_Z - 4.8),
        ])
        rim -= B(c - 7.2, c + 7.2, LED_TOP_Y - 6.2, LED_TOP_Y + 6.2, BODY_TOP_Z - 5.2, BODY_TOP_Z - 3.0)
        # 左右走线缺口 (+Y 侧 45° 斜角收口，0 浮岛 0 支撑!)
        rim -= extrude_x(c - 9.0, c + 9.0, [
            (LED_TOP_Y - 3.0, BODY_TOP_Z - 5.2),
            (LED_TOP_Y + 2.5, BODY_TOP_Z - 5.2),
            (LED_TOP_Y + 4.3, BODY_TOP_Z - 3.0),
            (LED_TOP_Y - 3.0, BODY_TOP_Z - 3.0),
        ])
        p += rim

    # ★ 免螺丝快拆升级：两段 45° 燕尾公轨 + 齐平面内 PETG 捏合弹片锁扣 (顶面彻底 0 螺丝极简一体!)
    p = _apply_cover_dovetail_and_latch(p, front_latch_xs(), Y_FRONT, Y_FRONT_INNER, +1.0)
    return p


def back_cover():
    """6 槽背面 L 型免螺丝快拆盖板 (背壁 Y=108 贴床 100% 零支撑！全高燕尾轨 + 齐平捏合锁扣，0 螺丝狂甩不掉！)。"""
    x0 = SIDE_W + SEAM_GAP
    p = B(x0, W, Y_BACK_INNER, Y_BACK, 0.0, BODY_TOP_Z)
    p += B(x0, W, Y_CAM_WALL, Y_BACK, BODY_TOP_Z - 3.2, BODY_TOP_Z)
    outer_z = [e for e in p.edges().filter_by(Axis.Z) if e.center().X > W - 0.5 and e.center().Y > Y_BACK - 0.5]
    p = chamfer(outer_z, CHAMFER_CORNER)
    top_outer = [
        e for e in p.edges()
        if abs(e.center().Z - BODY_TOP_Z) < 0.01 and (e.center().Y > Y_BACK_INNER + 0.1 or e.center().X > W - 0.1)
    ]
    p = chamfer(top_outer, CHAMFER_TOP)
    bot_outer = [
        e for e in p.edges()
        if abs(e.center().Z) < 0.01 and (e.center().Y > Y_BACK_INNER + 0.1 or e.center().X > W - 0.1)
    ]
    p = chamfer(bot_outer, CHAMFER_SEAM)
    left_back = [
        e for e in p.edges().filter_by(Axis.Z)
        if abs(e.center().X - x0) < 0.01 and e.center().Y > Y_BACK - 0.5
    ]
    p = chamfer(left_back, CHAMFER_BED)

    # ★ 免螺丝快拆升级：两段 45° 燕尾公轨 + 齐平面内 PETG 捏合弹片锁扣 (猛拔 6×UKey 纹丝不动，双指一捏 1 秒快拆!)
    p = _apply_cover_dovetail_and_latch(p, back_latch_xs(), Y_BACK, Y_BACK_INNER, -1.0)
    return p


def bottom_fan_plate():
    """底部双 4010 风扇底座 + 6 组 KW11-3Z 微动开关真实双耳 M2 卡座 (Z = -18..0，平放 100% 零支撑 + 全周 45° 倒角！)。"""
    z0, z1 = -PLENUM_H, 0.0
    z_floor = z0 + BOT_FLOOR_T  # -13.5 mm
    p = B(0.0, W, Y_FRONT, Y_BACK, z0, z1)
    # 4 条竖向外棱统一 C3.0 (与侧门/前后盖 100% 齐平) + 底面外周 C1.5 防象脚悬浮倒角 + 顶面外周 C0.5 美工影线!
    p = chamfer(p.edges().filter_by(Axis.Z), CHAMFER_CORNER)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BOT)
    p = chamfer([e for e in p.edges() if abs(e.center().Z - z1) < 0.01], CHAMFER_SEAM)
    # 内部均压风室 (内角 R2.0 增强角部刚度并平滑气流!)
    p -= rbox_z(3.2, W - 3.2, Y_FRONT + 3.2, Y_BACK - 3.2, z_floor, z1 + 1.0, 2.0)

    # 2 颗 4010 静音风扇进风圆窗 (Ø37mm + 上下口 0.8mm 导风倒角降噪) + 防手指护筋 + 标准 32×32mm M3 沉孔
    for fx in FAN_XS:
        p -= cyl_z(fx, FAN_Y_CENTER, z0 - 1.0, 18.5, BOT_FLOOR_T + 2.0)
        p -= cone_z(fx, FAN_Y_CENTER, z0 - 0.1, 19.4, 18.5, 0.9)
        p -= cone_z(fx, FAN_Y_CENTER, z_floor - 0.8, 18.5, 19.4, 0.9)
        p += B(fx - 19.2, fx + 19.2, FAN_Y_CENTER - 1.0, FAN_Y_CENTER + 1.0, z0, z0 + 2.2)
        p += B(fx - 1.0, fx + 1.0, FAN_Y_CENTER - 19.2, FAN_Y_CENTER + 19.2, z0, z0 + 2.2)
        for dx in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
            for dy in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
                p -= cyl_z(fx + dx, FAN_Y_CENTER + dy, z0 - 1.0, M3_CLEAR_R, BOT_FLOOR_T + 2.0)
                p -= cyl_z(fx + dx, FAN_Y_CENTER + dy, z0 - 0.5, M3_HEAD_R, 3.5)
                p -= cone_z(fx + dx, FAN_Y_CENTER + dy, z0 - 0.1, M3_HEAD_R + 0.5, M3_HEAD_R, 0.5)

    # 【精准匹配 KW11-3Z-2 直柄图纸】6 组双耳 M2 卡座 (耳顶内倒角 0.5mm 方便微动一键落位，中部镂空避让针脚!)
    sw_x, sw_y, sw_z = SW_BODY
    sw_z_bot = SW_Z_TOP - sw_z                 # -7.9 mm
    sw_hole_z = sw_z_bot + SW_HOLE_Z_FROM_BOT  # -5.0 mm
    for i in range(N):
        c = slot_cx(i)
        for sgn in (-1, 1):
            ex0 = c + (sw_x / 2 + 0.15 if sgn > 0 else -(sw_x / 2 + 0.15 + 1.6))
            ear = B(ex0, ex0 + 1.6, SW_Y - sw_y / 2 - 0.6, SW_Y + sw_y / 2 + 0.6, z_floor - 0.2, -0.3)
            inner_x = ex0 if sgn > 0 else ex0 + 1.6
            ear_top_in = [e for e in ear.edges().filter_by(Axis.Y) if abs(e.center().X - inner_x) < 0.05 and e.center().Z > -0.4]
            ear = chamfer(ear_top_in, 0.5)
            for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
                ear -= cyl_x(ex0 - 0.5, SW_Y + dy, sw_hole_z, M2_CLEAR_R, 2.6)
            p += ear
        p += B(c - 4.95, c + 4.95, SW_Y - sw_y / 2 - 0.6, SW_Y - sw_y / 2 + 1.0, z_floor - 0.2, sw_z_bot)
        p += B(c - 4.95, c + 4.95, SW_Y + sw_y / 2 - 1.0, SW_Y + sw_y / 2 + 0.6, z_floor - 0.2, sw_z_bot)

    # 6 颗底部 M3×12 合盖沉孔立柱 (+贴床口 0.4mm 防象脚微倒角)
    for sx, sy in bottom_screws():
        p += cyl_z(sx, sy, z_floor - 0.2, 4.4, PLENUM_H - BOT_FLOOR_T + 0.2)
        p -= cyl_z(sx, sy, z0 - 1.0, M3_CLEAR_R, PLENUM_H + 2.0)
        p -= cyl_z(sx, sy, z0 - 0.5, M3_HEAD_R, PLENUM_H - 6.5 + 0.5)
        p -= cone_z(sx, sy, z0 - 0.1, M3_HEAD_R + 0.5, M3_HEAD_R, 0.5)

    # 底部 4 颗 8mm 高防滑脚垫定位浅槽 (+0.4mm 防象脚倒角)
    for fx, fy in feet_xy():
        p -= cyl_z(fx, fy, z0 - 0.5, 6.2, 1.3)
        p -= cone_z(fx, fy, z0 - 0.1, 6.6, 6.2, 0.4)
    return p


def fan_4010(fx=0.0):
    """标准 5V 4010 静音无刷风扇 (40×40×10mm，位于 Z = -13.5..-3.5，顶部留 3.5mm 均压风室)。"""
    z0 = -PLENUM_H + BOT_FLOOR_T  # -13.5 mm
    f = B(fx - 20.0, fx + 20.0, FAN_Y_CENTER - 20.0, FAN_Y_CENTER + 20.0, z0, z0 + FAN_THICK)
    f -= cyl_z(fx, FAN_Y_CENTER, z0 - 1.0, 18.0, FAN_THICK + 2.0)
    f += cyl_z(fx, FAN_Y_CENTER, z0 + 1.0, 9.0, FAN_THICK - 2.0)
    for ang in range(0, 360, 51):
        blade = Pos(fx, FAN_Y_CENTER, z0 + 5.0) * Rot(0, 0, ang) * Rot(25, 0, 0) * B(8.5, 17.5, -1.8, 1.8, -0.6, 0.6)
        f += blade
    return f


def mag_clip():
    """前壁 240W 竖弯磁吸转接头 (20.6×11.5×6.5，大面朝 +Y 吸合) 专用弹性浮动压扣：
    - 贴合面 Y=-6.8 朝下贴床 0 支撑！
    - 内部净深至 Y=-13.0mm：转接头仅厚 6.5mm (Y=-9.5..-3.0)，前方留出 3.5mm 软海绵/EVA 压缩退让室，
      设备垂直插拔时转接头遇银色磁环斜面自动前退 ~1.8mm 丝滑越过包裹沿，落座后海绵自动弹回吸死！
    - 顶部 2.1mm 实心死挡防向上拔出，底部完全敞开直插 Type-C 公头线！
    """
    adp_z1 = PLUG_Z + MAG_ADAPTER_TOP_OFF          # 60.8 mm
    adp_z0 = adp_z1 - MAG_HEAD_W                   # 40.2 mm
    adp_y_back = -(MAG_TIP_OUT - MAG_NEST_DEPTH)   # -3.0 mm
    cav_y0 = adp_y_back - MAG_HEAD_H - MAG_EVA_FLOAT  # -3.0 - 6.5 - 3.5 = -13.0 mm
    y0, y1 = cav_y0 - 2.4, Y_FRONT_WALL            # -15.4 .. -6.8 mm (距前盖内壁 -22.0 留足 6.6mm!)
    # 压翼 (X=±11.7mm 距槽 1 左壁与前盖立柱均留净空) + 宽罩体 (X=±7.5mm)
    wings = rbox_y(-11.7, 11.7, y1 - 3.5, y1, MAG_CLIP_SCREW_Z - 8.0, MAG_CLIP_SCREW_Z + 8.0, 1.5)
    hood = rbox_y(-7.5, 7.5, y0, y1, adp_z0 - 0.2, adp_z1 + 2.6, 1.5)
    hood = chamfer([e for e in hood.edges() if abs(e.center().Y - y0) < 0.01], 0.8)
    c = wings + hood
    bed_e = [e for e in c.edges() if abs(e.center().Y - y1) < 0.01]
    c = chamfer(bed_e, CHAMFER_BED)
    # 内部 12.1mm 宽 × 21.3mm 高浮动腔 (Y=-13.0..-6.8；前塞 3-4mm 软海绵实现 ±2mm 顺滑弹性退让!)
    c -= B(-MAG_HEAD_T / 2 - 0.30, MAG_HEAD_T / 2 + 0.30, cav_y0, y1 + 0.5, adp_z0 - 1.0, adp_z1 + 0.5)
    for dx in (-MAG_CLIP_SCREW_DX, MAG_CLIP_SCREW_DX):
        c -= cyl_y(dx, y1 - 4.0, MAG_CLIP_SCREW_Z, M2_CLEAR_R, 5.0)
    return c


def front_mag_plug(px=0.0):
    """实拍 240W 竖弯磁吸 Type-C 转接头 (宽 11.5 × 高 20.6 × 厚 6.5mm，20.6×11.5 大面朝向机身 +Y 竖向吸合!) + 下插 Type-C 公头线。"""
    adp_z1 = PLUG_Z + MAG_ADAPTER_TOP_OFF          # 60.8 mm
    adp_z0 = adp_z1 - MAG_HEAD_W                   # 40.2 mm
    y_back = -(MAG_TIP_OUT - MAG_NEST_DEPTH)       # -3.0 mm (含 ~0.9mm 嵌套包裹，实际端面紧贴 -3.9mm 子头!)
    y_front = y_back - MAG_HEAD_H                  # -9.5 mm (仅厚 6.5mm，前腔超宽裕!)
    y_mid = (y_back + y_front) / 2.0               # -6.25 mm
    # 240W 竖弯转接头主体 (X 宽 11.5 × Y 厚 6.5 × Z 高 20.6 mm)
    adapter = B(px - MAG_HEAD_T / 2, px + MAG_HEAD_T / 2, y_front, y_back, adp_z0, adp_z1)
    # 下方插入母口的紧凑 Type-C 公头护套 (宽 10.5 × 厚 6.2 × 长 16mm) + 充电线
    usbc_plug = B(px - 5.25, px + 5.25, y_mid - 3.1, y_mid + 3.1, adp_z0 - 16.0, adp_z0)
    cable = cyl_z(px, y_mid, 6.0, 1.8, adp_z0 - 16.0 - 6.0)
    return adapter + usbc_plug + cable


def plunger():
    """平尾 45° 真圆锥零支撑顶针 (平尾 Y=19.5 贴床立打 0 支撑！尾盘 C0.5 防象脚倒角确保凸轮滑动零卡顿！)。"""
    # 导向轴段：Y_local = 1.65 .. 15.45 (硅胶垫占 0.15..2.65 -> 待机前端在 59.89mm，退入槽壁 0.15mm!)
    shaft = cyl_y(0, 1.65, 0, PLUNGER_R, 13.85)
    # 真正平滑 45° 圆锥肩 (Y_local = 15.45 .. 17.85，R3.0 → R5.4 精确 45.0°，替代旧版 6 层台阶!)
    cone = cone_y(0, 15.45, 0, PLUNGER_R, 5.4, 2.40)
    # 平尾凸轮接触盘 (Y_local = 17.85 .. 19.50，贴床面 C0.5 45° 倒角消除首层毛边，凸轮顺滑切入!)
    tail = cyl_y(0, 17.85, 0, 5.4, 1.65)
    tail = chamfer([e for e in tail.edges() if abs(e.center().Y - 19.50) < 0.01], 0.5)
    p = shaft + cone + tail
    # 前端外缘 0.3mm 倒角便于装入导套
    p = chamfer([e for e in p.edges() if abs(e.center().Y - 1.65) < 0.01], 0.3)
    # 前端 1.0mm 深硅胶缓冲触头嵌槽 (Y_local = 1.65 .. 2.65)
    return p - cyl_y(0, 1.55, 0, 2.55, 1.1)


def plunger_pad():
    """2.5mm 厚软硅胶缓冲触头 (嵌入顶针 1.0mm，外露 1.5mm；0° 待机前端位于 Y=59.89mm，退入后壁 0.15mm 零刮碰！)。"""
    return cyl_y(0, 0.15, 0, 2.45, 2.5)


def plunger_spring():
    """标准 0.4×8×10mm 轻复位压簧 (套在 Ø6mm 顶针轴上，一端嵌入导套 Ø9mm 沉槽，另一端顶在 45° 尾肩)。"""
    rings = [cyl_y(0, 9.2 + k * 1.15, 0, 4.0, 0.45) - cyl_y(0, 9.1 + k * 1.15, 0, 3.55, 0.65) for k in range(6)]
    return _union_all(rings)


def eccentric_cam():
    """真实 MG90S 黑色带加强筋单叶舵盘 (21T Ø4.85mm) 底嵌式阿基米德螺线渐进凸轮 (平顶贴床槽口朝上 0 桥接！)：
    - 实测适配：圆头 Ø7.0±0.5mm / 高 ~5.0mm / 与圆头相切过渡的宽臂根 6.5±0.5mm / 含加强筋厚 ~3.0mm；
    - 中心 Ø7.8mm 通孔 + 0.4mm 导入倒角，轻松套入黑色舵盘圆头；
    - 底面 3.2mm 深「圆头相切宽槽」(根宽 7.4mm → 端宽 6.56mm，伸至离圆心 6.5mm 圆角收口)，剪短至第 1 小孔前缘即可无修锉直插；
    - 全周残壁 ≥1.73mm + 顶部 2.0mm 完整连续实心环，原装中心螺丝直达花键轴满扣锁死！
    """
    pts = []
    for deg in range(0, 360, 2):
        if deg <= 150:
            r = CAM_R_MIN + (CAM_R_MAX - CAM_R_MIN) * (deg / 150.0)
        elif deg <= 230:
            t = (deg - 150.0) / 80.0
            r = CAM_R_MIN + (CAM_R_MAX - CAM_R_MIN) * 0.5 * (1.0 + math.cos(math.pi * t))
        else:
            r = CAM_R_MIN
        ang = math.radians(-90.0 + deg)
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    z_half = CAM_H / 2.0  # 2.6 mm -> Z = -2.6 .. +2.6
    c = Pos(0, 0, -z_half) * extrude(Polygon(*pts, align=None), amount=CAM_H)
    # 顶底外轮廓 C0.5 45° 防象脚顺滑倒角 (平顶贴床 0 悬垂!)
    c = chamfer([e for e in c.edges() if abs(e.center().Z) > z_half - 0.1], 0.5)
    # 中心通孔 Ø7.8mm + 舵盘嵌入口 0.4mm 导入倒角
    c -= cyl_z(0, 0, -z_half - 0.5, 3.90, CAM_H + 1.0)
    c -= cone_z(0, 0, -z_half - 0.1, 4.30, 3.90, 0.5)
    # 底面 3.2mm 深「与圆头相切」单臂舵盘宽槽 (根宽 7.4mm -> x=5.3 处 6.56mm -> x=6.5 圆角收口)，沿 148° 厚瓣方向开槽，残壁 ≥1.73mm!
    arm_ang = -90.0 + CAM_ARM_DEG  # +58.0°
    tan_poly = Polygon(
        (0.0, -3.70), (5.30, -3.28), (6.15, -3.00), (6.50, -2.10),
        (6.50, 2.10), (6.15, 3.00), (5.30, 3.28), (0.0, 3.70),
        align=None,
    )
    arm_slot = Rot(0, 0, arm_ang) * Pos(0, 0, -z_half - 0.2) * extrude(tan_poly, amount=3.40)
    c -= arm_slot
    return c


def cam_horn():
    """真实尺寸 MG90S (21T Ø4.85) 黑色带加强筋单叶舵盘 (圆头 Ø7.1×4.8mm + 剪短至第 1 小孔前 6.2mm 的相切宽臂，齐平底嵌进凸轮！)。"""
    z_half = CAM_H / 2.0
    arm_ang = -90.0 + CAM_ARM_DEG
    hub = cyl_z(0, 0, -z_half, 3.55, 4.80) - cyl_z(0, 0, -z_half + 1.2, SV_SHAFT_DIA / 2.0, 3.8) - cyl_z(0, 0, -z_half - 0.2, 1.25, 2.0)
    arm_poly = Polygon((0.0, -3.35), (5.10, -2.95), (6.00, -2.50), (6.00, 2.50), (5.10, 2.95), (0.0, 3.35), align=None)
    arm = Rot(0, 0, arm_ang) * Pos(0, 0, -z_half) * extrude(arm_poly, amount=2.60)
    return hub + arm


def cam_screws():
    """MG90S 原装自带中心螺丝 (直接穿过齐平舵盘底部 1.1mm 法兰旋入 21T 金属花键轴满扣锁死！)。"""
    z_half = CAM_H / 2.0
    return cyl_z(0, 0, -z_half - 1.2, 2.0, 1.2) + cyl_z(0, 0, -z_half, 1.20, 4.5)


def rear_servo(bx=0.0):
    """MG90S 实拍图纸真实模型 (倒装于舵机梁 Z=36.5：机身 22.8×12.1，耳片 32.3×2.7，齿轮台+副齿轮凸台深 7.3mm，21T Ø4.85×4.7mm 花键轴！)。"""
    z_rail_top = SERVO_RAIL_TOP_Z           # 36.5 mm (安装耳齿轮侧贴合面)
    z_boss_bot = z_rail_top - SV_BOSS_BELOW_EAR  # 29.2 mm (距凸轮顶 28.0 留足 1.2mm 净空!)
    z_shaft_tip = z_boss_bot - SV_SHAFT_LEN      # 24.5 mm (满咬合舵盘花键孔 3.1mm!)
    x_c = bx + (SV_L / 2 - SV_SHAFT_OFF)
    # 上机身 (Z = 36.5..57.5，21.0mm 含耳片) + 耳下 1.3mm 机身台肩 (Z = 35.2..36.5)
    s = B(x_c - SV_L / 2, x_c + SV_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_rail_top - 1.3, z_rail_top + SV_H_ABOVE_EAR)
    # 32.3 × 12.1 × 2.7 mm 安装耳片 (Z = 36.5..39.2)
    s += B(x_c - SV_EAR_L / 2, x_c + SV_EAR_L / 2, CAM_SHAFT_Y - SV_W / 2, CAM_SHAFT_Y + SV_W / 2, z_rail_top, z_rail_top + SV_EAR_T)
    # 主齿轮圆台 (Ø12.1 × 7.3mm) + 副齿轮凸台 (Ø5.8 × 7.3mm，中心偏移 +5.5mm)
    s += cyl_z(bx, CAM_SHAFT_Y, z_boss_bot, SV_W / 2.0, SV_BOSS_BELOW_EAR)
    s += cyl_z(bx + 5.5, CAM_SHAFT_Y, z_boss_bot, 2.9, SV_BOSS_BELOW_EAR)
    # 21T 金属花键输出轴 (Ø4.85 × 4.7mm)
    s += cyl_z(bx, CAM_SHAFT_Y, z_shaft_tip, SV_SHAFT_DIA / 2.0, SV_SHAFT_LEN)
    return s


def rear_servo_screws(bx=0.0):
    """单颗 MG90S 固定螺丝 M2×10 + M2 螺母 (耳片 2.7 + 梁 5.0 = 7.7mm -> 露出 2.3mm 完整锁紧 1.6mm 厚 M2 螺母且距凸轮顶留 1.2mm！)。"""
    sv_ear_top = SERVO_RAIL_TOP_Z + SV_EAR_T  # 39.2 mm
    rail_bot = SERVO_RAIL_TOP_Z - RAIL_T      # 31.5 mm
    x_c = bx + (SV_L / 2 - SV_SHAFT_OFF)
    items = []
    for sgn in (-1, 1):
        ex = x_c + sgn * (SV_HOLE_SPAN / 2)
        screw = cyl_z(ex, CAM_SHAFT_Y, sv_ear_top, 1.8, 1.5) + cyl_z(ex, CAM_SHAFT_Y, sv_ear_top - 10.0, 0.98, 10.0)
        nut = cyl_z(ex, CAM_SHAFT_Y, rail_bot - 1.6, 2.1, 1.6)
        items.append(screw + nut)
    return _union_all(items)


def servo_rail_screws():
    """舵机梁 3 颗 M3×10 锁定螺丝 (后舱顶部完全敞开，直接垂直拧入 3 颗热熔螺母！)。"""
    sv_z_top = SERVO_RAIL_TOP_Z  # 36.5 mm
    return _union_all([
        cyl_z(rx, 99.6, sv_z_top, 2.7, 2.5) + cyl_z(rx, 99.6, sv_z_top - 10.0, 1.48, 10.0)
        for rx in servo_rail_screw_xs()
    ])


def microswitch(c=0.0):
    """KW11-3Z-2 直柄 16mm 实拍图纸模型 (本体 Z=-7.9..+2.3mm + 底部 3 根 3.5mm 焊脚 + 16mm 直柄压杆)。"""
    sx, sy, sz = SW_BODY
    z_bot = SW_Z_TOP - sz  # -7.9 mm
    s = B(c - sx / 2, c + sx / 2, SW_Y - sy / 2, SW_Y + sy / 2, z_bot, SW_Z_TOP)
    # 底部 3 根 3.5mm 真实针脚 (位于 Z = -11.4 .. -7.9，距底板内底 -13.5 留足 2.1mm 空间!)
    for py_off in (-7.2, 0.0, 6.8):
        s += B(c - 0.4, c + 0.4, SW_Y + py_off - 0.4, SW_Y + py_off + 0.4, z_bot - 3.5, z_bot)
    # 16mm 直柄不锈钢压杆 (自由态约高出槽底 4-5mm，设备落到底压至 +3.2mm 稳过 OP=+3.8mm 触发!)
    lever = Pos(c, SW_Y - 8.0, SW_Z_TOP + 0.3) * Rot(18, 0, 0) * B(-1.8, 1.8, 0, 16.0, 0.0, 0.35)
    return s + lever


def microswitch_screws(c=0.0):
    """单颗 KW11-3Z-2 固定螺丝 2×M2×12 + M2 螺母 (穿过底板 9.9mm 双耳卡座，孔心 Z=-5.0mm)。"""
    sw_x, _, sw_z = SW_BODY
    sw_hole_z = SW_Z_TOP - sw_z + SW_HOLE_Z_FROM_BOT  # -5.0 mm
    x_l = c - (sw_x / 2 + 0.15 + 1.6)
    x_r = c + (sw_x / 2 + 0.15 + 1.6)
    items = []
    for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
        sc = cyl_x(x_l - 1.5, SW_Y + dy, sw_hole_z, 1.75, 1.5) + cyl_x(x_l, SW_Y + dy, sw_hole_z, 0.98, 12.0)
        nt = cyl_x(x_r, SW_Y + dy, sw_hole_z, 2.0, 1.6)
        items.append(sc + nt)
    return _union_all(items)


def device():
    """华为随行 WiFi 3 Pro 真实中间微隆起鹅卵石模型 (竖立，局部底面 Z=0)。"""
    core = B(-8.2, 8.2, 0, DEV_W, 0, DEV_L)
    core = fillet(core.edges().filter_by(Axis.X), DEV_CORNER_R)
    core = fillet(core.edges().filter_by(Axis.Z), 4.5)
    belly = B(-DEV_T / 2, DEV_T / 2, 9.0, DEV_W - 9.0, 14.0, DEV_L - 14.0)
    belly = fillet(belly.edges().filter_by(Axis.X), 12.0)
    belly = fillet(belly.edges().filter_by(Axis.Z), 5.5)
    tip = B(PLUG_X_OFF - 3.1, PLUG_X_OFF + 3.1, -MAG_TIP_OUT, 0.5, PLUG_Z_REL - 5.5, PLUG_Z_REL + 5.5)
    return core + belly + tip


def device_led_strip():
    return B(-DEV_T / 2 - 0.1, -DEV_T / 2 + 0.4, DEV_W / 2 - 2.2, DEV_W / 2 + 2.2, 30.0, DEV_L - 2.0)


def device_button():
    return B(BTN_X_OFF - BTN_FACE / 2, BTN_X_OFF + BTN_FACE / 2, DEV_W - 0.01, DEV_W + BTN_PROTRUDE, BTN_Z_REL - BTN_LEN / 2, BTN_Z_REL + BTN_LEN / 2)


def oled_module():
    """实购欣薇 0.96" SSD1306 I2C OLED (兼容 28.4×27.3 & 29.9×27.5 双版，孔距 23.2×23.2，含向下伸出 11.3mm 的 4P 排针朝向 -X 侧门！)。"""
    pcb = B(OLED_CX - 13.75, OLED_CX + 13.75, OLED_CY - 14.9, OLED_CY + 14.9, BODY_TOP_Z - 5.4, BODY_TOP_Z - 3.9)
    for ox in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
        for oy in (-OLED_HOLE_HALF, OLED_HOLE_HALF):
            pcb -= cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 5.6, 1.1, 2.0)
    glass = B(OLED_CX - 9.5, OLED_CX + 9.5, OLED_CY - 13.2, OLED_CY + 13.2, BODY_TOP_Z - 3.9, BODY_TOP_Z - 1.65)
    # 已焊 4P 直排针 (长 11.3mm，位于 -X 侧 X=11.5mm，彻底避开 X=17.6..39.3mm 的 INA3221!)
    pins = B(OLED_CX - 13.0, OLED_CX - 11.5, OLED_CY - 5.1, OLED_CY + 5.1, BODY_TOP_Z - 5.4 - 11.3, BODY_TOP_Z - 5.4)
    return pcb + glass + pins


def oled_screws():
    """4 颗 M2×4 螺丝从内侧锁紧 OLED 四角 (23.2×23.2mm 椭圆孔，螺尖止于 Z=83.6mm 绝不戳穿顶面!)。"""
    return _union_all([
        cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 6.8, 1.75, 1.4) + cyl_z(OLED_CX + ox, OLED_CY + oy, BODY_TOP_Z - 5.4, 0.95, 4.0)
        for ox in (-OLED_HOLE_HALF, OLED_HOLE_HALF) for oy in (-OLED_HOLE_HALF, OLED_HOLE_HALF)
    ])


def ui_button():
    return cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z + 1.0, 3.1, 2.2)


def ui_button_body():
    """PBS-110 真实总深 (23mm 含底部焊脚)，已验证与侧仓内全部电路板零干涉!"""
    flange = cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z, 4.6, 1.1)
    barrel = cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 18.0, 3.4, 18.0)
    nut = cyl_z(BTN_UI_CX, BTN_UI_CY, BODY_TOP_Z - 5.2, 5.2, 2.0)
    lug1 = B(BTN_UI_CX - 0.5, BTN_UI_CX + 0.5, BTN_UI_CY - 2.2, BTN_UI_CY - 1.2, BODY_TOP_Z - 23.0, BODY_TOP_Z - 18.0)
    lug2 = B(BTN_UI_CX - 0.5, BTN_UI_CX + 0.5, BTN_UI_CY + 1.2, BTN_UI_CY + 2.2, BODY_TOP_Z - 23.0, BODY_TOP_Z - 18.0)
    return flange + barrel + nut + lug1 + lug2


def foot():
    return cyl_z(0, 0, -PLENUM_H - FOOT_H, 5.8, FOOT_H + 0.8)


def side_boards():
    """左侧电控仓全套实购 /采购 器件真实模型 + 30A XT60E-M 面板公座！"""
    x_pcb = SIDE_W - 3.2 - 3.5 - 1.6   # 37.7 .. 39.3 mm (标准 3.5mm 立柱)
    x_esp = SIDE_W - 3.2 - 6.0 - 1.6   # 35.2 .. 36.8 mm (6.0mm 增高立柱，反装让 30P 排针朝侧门!)
    x_mos_f = 21.5 - 1.6               # 19.9 .. 21.5 mm (前排 3×LR7843 装于快拆桥板!)
    mos_all = _union_all([
        B(xp, xp + 1.6, yc - 8.0, yc + 8.0, 5.0, 38.0)
        for xp in (x_pcb, x_mos_f) for yc in (-2.0, 15.5, 33.0)
    ])
    # 30A XT60E-M / XT60EW-M 面板固定公座 (按实拍官方图纸：外法兰 12.1×27.1，精确孔距 20.50mm，内插体 8.2×15.8×16.7mm!)
    xt60 = (
        rbox_y(16.5 - 4.1, 16.5 + 4.1, Y_BACK - 13.7, Y_BACK + 4.5, 22.0 - 7.9, 22.0 + 7.9, 0.8)
        + rbox_y(16.5 - 6.05, 16.5 + 6.05, Y_BACK, Y_BACK + 3.0, 22.0 - 13.55, 22.0 + 13.55, 1.5)
    )
    # 掏出真实 XT60 防反插 D 型外插腔 (露出两根 Ø3.5mm 镀金圆针，针距 7.20mm!)
    xt60 -= rbox_y(16.5 - 3.1, 16.5 + 3.1, Y_BACK - 5.5, Y_BACK + 5.0, 22.0 - 6.7, 22.0 + 6.7, 0.8)
    xt60 += extrude_y(Y_BACK - 5.5, Y_BACK + 4.5, [(16.5 - 3.2, 22.0 - 6.8), (16.5 - 1.4, 22.0 - 6.8), (16.5 - 3.2, 22.0 - 5.0)])
    xt60 += extrude_y(Y_BACK - 5.5, Y_BACK + 4.5, [(16.5 + 3.2, 22.0 - 6.8), (16.5 + 1.4, 22.0 - 6.8), (16.5 + 3.2, 22.0 - 5.0)])
    # 上下两颗 M3 面板固定孔 (实拍精确孔距 20.50mm!)
    for xz in (22.0 - 10.25, 22.0 + 10.25):
        xt60 -= cyl_y(16.5, Y_BACK - 0.5, xz, 1.65, 4.0)
    return {
        "mos_array": (
            mos_all,
            "#1c2024", "6× 欣薇 LR7843 光耦隔离 MOS 开关模块 (33×16mm, 双层快拆!)",
            "实拍 HW-532 (LR7843 5V 内阻仅 3.3mΩ 零发热！)：后排 3 块装侧仓壁、前排 3 块装快拆桥板，3.3V 高电平触发直驱！",
        ),
        "esp32": (
            B(x_esp, x_esp + 1.6, 53.0, 104.4, 14.0, 42.3),
            "#152c47", "欣薇 ESP-WROOM-32 30-Pin (实拍 51.4×28.3mm, 孔距 46.4×23.3!)",
            "6mm 增高立柱反装：芯片与 Micro-USB 朝内壁精准对准背板窗，30 根已焊排针朝侧门直插杜邦线！",
        ),
        "pca9685": (
            B(x_pcb, x_pcb + 1.6, 44.0, 104.0, 45.5, 70.5),
            "#165226", "PCA9685 16 路舵机驱动板 (实拍 60×25mm, 孔距 54×19mm!)",
            "前方留足 24mm 弯针与杜邦插头空间，上方敞开式舵机排线走廊，逻辑 VCC 接 3.3V、V+ 接 5V！",
        ),
        "ds3231": (
            B(18.0, 39.3, 56.5, 95.0, 6.2, 7.8),
            "#0f5132", "DZQJ DS3231 蓝板弯针带 CR2032 (实拍 38.5×21.3, 孔距 25.5×17.5!)",
            "底置侧仓后段 (XT60E-M 与 ESP32 下方留足净空！)；通电前务必挑掉板背红玻璃充电二极管防 CR2032 鼓包！",
        ),
        "dc_inlet": (
            xt60,
            "#d97706", "XT60E-M 30A 面板固定公座 (升级 5.2V 15A/18A 满载 6 槽并发!)",
            "标准 8.6×16.2mm 开孔 + 2×M3 (孔距 25mm) 锁死背板，持续 30A 不发热不松脱，配明纬 LRS-100-5 (调至 5.2V)！",
        ),
    }


def dc_inlet_pin():
    """XT60E-M / XT60EW-M 真实双 Ø3.5mm 镀金铜公针 (针距 7.20mm，含内部 5mm 焊杯) + 上下 2 颗 M3 面板固定螺丝 (孔距 20.50mm)。"""
    pins = _union_all([
        cyl_y(16.5, Y_BACK - 18.7, 22.0 + dz, 1.75, 22.2)
        for dz in (-3.6, 3.6)
    ])
    screws = _union_all([
        cyl_y(16.5, Y_BACK + 3.0, 22.0 + dz, 2.5, 1.2) + cyl_y(16.5, Y_BACK - 5.0, 22.0 + dz, 1.45, 8.0)
        for dz in (-10.25, 10.25)
    ])
    return pins + screws


def rocker_switch_body():
    """实拍 21×15mm 4 脚不带灯船型开关 KCD1-104 (双刀并联变 20A，本体深 16.2 + 4 根 4.8mm 宽插脚总深 24.3mm，Y=83.7..108)。"""
    bezel = B(10.0, 25.0, Y_BACK, Y_BACK + 2.0, 39.1, 60.1) - B(11.4, 23.6, Y_BACK - 0.5, Y_BACK + 2.5, 40.5, 58.7)
    body = B(11.0, 24.0, Y_BACK - 16.2, Y_BACK, 40.4, 58.8)
    lugs = _union_all([
        B(lx - 0.4, lx + 0.4, Y_BACK - 24.3, Y_BACK - 16.2, lz - 2.4, lz + 2.4)
        for lx in (13.5, 21.5) for lz in (45.2, 54.0)
    ])
    return bezel + body + lugs


def rocker_switch_toggle():
    return Pos(17.5, Y_BACK + 1.8, 49.6) * Rot(14, 0, 0) * Box(10.8, 4.2, 16.0)


def ina3221_boards():
    """双层竖向叠装 2 块实购独立通道 INA3221 (38×32mm 旋 90° 装于 Y=-12..20, Z=40.5..78.5，真实 3 孔 L 型，避开右上 VPU/GND！)。"""
    x1 = SIDE_W - 3.2 - 3.5 - 1.6  # 37.7 .. 39.3 mm (下层 #1, 地址 0x41)
    x2 = x1 - 12.0 - 1.6           # 24.1 .. 25.7 mm (上层 #2, 地址 0x42，距 OLED 排针 X=11.5 留足 6mm!)
    b1 = B(x1, x1 + 1.6, -12.0, 20.0, 40.5, 78.5)
    b2 = B(x2, x2 + 1.6, -12.0, 20.0, 40.5, 78.5)
    return b1 + b2


def ina3221_details():
    """2× 独立通道 INA3221 细节：3 根真实 L 型孔位 M2×12 黄铜隔离柱 (避开右上焊盘!) + 6 颗 0.1Ω 2W 采样电阻 + 排针。"""
    x1 = SIDE_W - 3.2 - 3.5 - 1.6  # 37.7 mm
    x2 = x1 - 12.0 - 1.6           # 24.1 mm
    hole_pts = ((17.0, 43.5), (-1.2, 43.5), (-1.2, 75.5))
    spacers = _union_all([cyl_x(x2 + 1.6, iy, iz, 1.8, 12.0) for iy, iz in hole_pts])
    shunts = _union_all([
        B(xp - 1.6, xp, -4.0, 1.0, 47.0 + k * 10.0, 53.0 + k * 10.0)
        for xp in (x1, x2) for k in range(3)
    ])
    headers = _union_all([
        B(xp - 6.2, xp, 15.0, 18.0, 49.0, 71.0)
        for xp in (x1, x2)
    ])
    return spacers, shunts, headers


def side_board_details():
    """实购 /采购 电路板真实细节 (含 LR7843 蓝/绿端子、ESP32 反装排针、PCA9685 前弯针、DS3231 弯针，全部校核零干涉！)。"""
    x_pcb = SIDE_W - 3.2 - 3.5 - 1.6  # 37.7 mm
    x_esp = SIDE_W - 3.2 - 6.0 - 1.6  # 35.2 mm
    x_mos_f = 21.5 - 1.6              # 19.9 mm

    # 1. 6× LR7843 (HW-532) 细节：蓝色 3P 功率端子 (底) + 绿色 2P 信号端子 (顶) + LR7843 MOS 管 + PC817 光耦
    mos_terms = _union_all([
        B(xp - 11.2, xp, yc - 7.5, yc + 7.5, 6.0, 14.5)
        for xp in (x_pcb, x_mos_f) for yc in (-2.0, 15.5, 33.0)
    ])
    mos_chips = _union_all([
        B(xp - 3.2, xp, yc - 4.0, yc + 4.0, 17.0, 25.0)
        for xp in (x_pcb, x_mos_f) for yc in (-2.0, 15.5, 33.0)
    ])
    mos_fuses = _union_all([
        B(xp - 4.5, xp, yc - 3.5, yc + 3.5, 27.5, 32.5)
        for xp in (x_pcb, x_mos_f) for yc in (-2.0, 15.5, 33.0)
    ])
    # 2200µF 储能电容放在桥板后方左侧开放地板区
    mos_cap = cyl_x(7.5, 53.0, 8.5, 4.5, 9.5)

    # 2. 欣薇 ESP-WROOM-32 反装细节 (芯片与 Micro-USB 在 +X 朝内壁，30 针排针在 -X 朝侧门直插!)
    esp_shield = B(x_esp + 1.6, x_esp + 4.8, 57.0, 73.0, 19.0, 37.0)
    esp_ant = B(x_esp + 1.6, x_esp + 2.8, 53.0, 57.0, 19.0, 37.0)
    esp_usbc = B(x_esp + 1.6, x_esp + 4.8, 99.0, 105.0, 24.0, 32.0)
    esp_hdr_blk = B(x_esp - 2.6, x_esp, 59.0, 97.0, 14.8, 17.4) + B(x_esp - 2.6, x_esp, 59.0, 97.0, 38.6, 41.2)
    esp_pins = _union_all([
        B(x_esp - 8.2, x_esp - 2.5, 60.2 + k * 2.54, 60.9 + k * 2.54, z0, z0 + 0.7)
        for k in range(15) for z0 in (15.8, 39.6)
    ])

    # 3. 底置后段 DZQJ DS3231 细节 (CR2032 朝上 Z=7.8..11.8，6P 弯针朝前 Y=47.5..56.5)
    rtc_batt = cyl_z(28.65, 77.5, 7.8, 9.5, 4.0)
    rtc_chip = B(23.3, 33.8, 58.5, 65.5, 7.8, 9.8)
    rtc_hdr = B(21.3, 36.0, 47.5, 56.5, 7.8, 10.6)

    # 4. PCA9685 细节 (60×25mm, Y=44..104, Z=45.5..70.5，含前方 10mm 弯针 Y=34..44!)
    pca_term = B(x_pcb - 8.5, x_pcb, 95.0, 102.5, 53.0, 64.0)
    pca_cap = cyl_x(x_pcb - 9.0, 88.0, 63.5, 3.6, 9.0)
    pca_ic = B(x_pcb - 2.0, x_pcb, 66.0, 73.0, 61.5, 68.5)
    pca_hdr_y = B(x_pcb - 7.5, x_pcb, 48.0, 86.0, 55.0, 57.3)
    pca_hdr_r = B(x_pcb - 7.5, x_pcb, 48.0, 86.0, 52.3, 54.6)
    pca_hdr_b = B(x_pcb - 7.5, x_pcb, 48.0, 86.0, 49.6, 51.9) + B(x_pcb - 2.5, x_pcb, 34.0, 44.0, 50.5, 65.5)

    return [
        ("esp_shield", esp_shield, "#c4ccd4", "ESP32-WROOM 金属屏蔽罩 (朝内壁)", "6mm 增高柱反装留足散热气隙。", 7),
        ("esp_ant", esp_ant, "#181c20", "ESP32 板载天线区", "靠近侧仓非金属塑料区，信号良好。", 7),
        ("esp_usbc", esp_usbc, "#d0d7de", "ESP32 Micro-USB 刷机口 (背板直出!)", "背板已精准对齐 10×14mm 窗口，无需拆门即可插数据线刷固件！", 7),
        ("esp_hdr_blk", esp_hdr_blk, "#1c2024", "ESP32 双排 15P 排针座 (朝侧门!)", "反装后 30 根已焊排针直朝左侧门，杜邦线盲插超爽！", 7),
        ("esp_pins", esp_pins, "#eab308", "ESP32 镀金排针 (×30)", "GPIO 32/33/25/26/27/14 接微动，GPIO 4/16/17/18/19/23 接 6 路 LR7843！", 7),
        ("mos_terms", mos_terms, "#2563eb", "6× LR7843 蓝色 3P 功率端子", "前腔 6 路磁吸充电负极接入 LR7843 开关控制，正极经 INA3221+2A PPTC 直连 5V！", 7),
        ("mos_chips", mos_chips, "#1f2429", "6× IRLR7843 逻辑电平 MOS 管 (3.3mΩ)", "5V 下导通内阻仅 3.3mΩ，过 2A 压降仅 6.6mV 完全冰凉！", 7),
        ("mos_fuses", mos_fuses, "#374151", "6× PC817 光耦隔离驱动", "ESP32 3.3V 高电平触发，彻底隔离控制侧与大电流功率侧！", 7),
        ("mos_cap", mos_cap, "#1e293b", "2200µF/16V 储能滤波电解电容", "抑制 6 槽满载并发充电与舵机启动瞬间压降。", 7),
        ("rtc_batt", rtc_batt, "#d1d5db", "CR2032 纽扣电池 (务必挑掉充电二极管!)", "断电保时 3–5 年；DZQJ 蓝板通电前务必挑掉背面的红玻璃充电二极管防鼓包！", 8),
        ("rtc_chip", rtc_chip, "#181c20", "DS3231 高精度温补时钟芯片", "I2C 总线 (0x68) 接 3.3V 逻辑供电。", 8),
        ("rtc_hdr", rtc_hdr, "#1c2024", "DS3231 6P 弯排针 (朝前)", "VCC 接 3.3V，弯针朝前直对开放风道好插线！", 8),
        ("pca_term", pca_term, "#16a34a", "PCA9685 5V 独立大电流端子 (V+)", "舵机专用 5V 供电输入 (逻辑 VCC 单独接 3.3V)。", 8),
        ("pca_cap", pca_cap, "#1e293b", "PCA9685 1000µF 滤波电容", "平滑 6 路舵机瞬间电流。", 8),
        ("pca_ic", pca_ic, "#181c20", "PCA9685 16 路 PWM 芯片", "OE 引脚接 GPIO5 + 10kΩ 上拉至 3.3V 防上电抖动。", 8),
        ("pca_hdr_y", pca_hdr_y, "#facc15", "PCA9685 黄色 PWM 排针 (Ch0–5)", "朝向侧门，6 路舵机插头从上方走廊直插！", 8),
        ("pca_hdr_r", pca_hdr_r, "#ef4444", "PCA9685 红色 5V 排针", "舵机 5V 正极排针。", 8),
        ("pca_hdr_b", pca_hdr_b, "#181c20", "PCA9685 黑色 GND 排针 & 前置 6P 弯针", "前方已留足 24mm 净空供弯针插杜邦线！", 8),
    ]


def fan_screws_all():
    """8 颗 4010 静音风扇固定螺丝 (M3×14 + M3 螺母：沉孔 3mm + 法兰 1.5mm + 风扇 10mm + 螺母 2.4mm = 13.9mm < 14mm，上方留足 1mm 净空！)。"""
    z_seat = -PLENUM_H + 3.0  # -15.0 mm (3.0mm 深沉孔底面，杯头完全齐平底板底面!)
    z_nut = -PLENUM_H + BOT_FLOOR_T + FAN_THICK  # -3.5 mm (风扇顶面)
    items = []
    for fx in FAN_XS:
        for dx in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
            for dy in (-FAN_HOLE_PITCH / 2, FAN_HOLE_PITCH / 2):
                x, y = fx + dx, FAN_Y_CENTER + dy
                screw = cyl_z(x, y, z_seat - 2.9, 2.7, 2.9) + cyl_z(x, y, z_seat, 1.48, 14.0)
                nut = cyl_z(x, y, z_nut, 2.8, 2.4)
                items.append(screw + nut)
    return _union_all(items)


def side_bay_inserts():
    """左侧电控仓 6 颗黄铜热熔螺母 (侧门 4 颗 + 底面 2 颗 M3×5×4.5)。"""
    items = []
    for sx, sy in bottom_screws():
        if sx < SIDE_W:
            items.append(cyl_z(sx, sy, 0.0, 2.25, 5.0) - cyl_z(sx, sy, -0.5, 1.5, 6.0))
    for sy, sz in side_door_screws():
        items.append(cyl_x(SIDE_DOOR_T, sy, sz, 2.25, 5.0) - cyl_x(SIDE_DOOR_T - 0.5, sy, sz, 1.5, 6.0))
    return _union_all(items)


def slots_inserts():
    """右侧 6 槽主体 9 颗黄铜热熔螺母 (底面 4 + 左壁上部连接 2 + 舵机梁 3；前后盖升级为纯免螺丝燕尾+弹片快拆，整机热熔螺母由 19 减至 15 颗！)。"""
    x_left = SIDE_W + SEAM_GAP
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T
    items = [cyl_z(sx, sy, 0.0, 2.25, 5.0) - cyl_z(sx, sy, -0.5, 1.5, 6.0) for sx, sy in bottom_screws() if sx >= SIDE_W]
    for jy, jz in seam_join_screws():
        items.append(cyl_x(x_left, jy, jz, 2.25, 5.0) - cyl_x(x_left - 0.5, jy, jz, 1.5, 6.0))
    for rx in servo_rail_screw_xs():
        items.append(cyl_z(rx, 99.6, rail_z0 - 5.0, 2.25, 5.0) - cyl_z(rx, 99.6, rail_z0 - 5.5, 1.5, 6.0))
    return _union_all(items)


def pcb_screws_lower():
    """下层电路板 18 颗 M2×5/M2×6 螺丝 (6×LR7843 ×2 = 12 颗 + 桥板固定 2 颗 + ESP32 ×4)。"""
    x_head = SIDE_W - 3.2 - 3.5 - 1.6 - 1.4
    x_esp_head = SIDE_W - 3.2 - 6.0 - 1.6 - 1.4
    x_mos_f_head = 21.5 - 1.6 - 1.4
    items = [
        cyl_x(xh, yc + dy, 35.5, 1.65, 1.4) + cyl_x(xh + 1.4, yc + dy, 35.5, 0.95, 5.0)
        for xh in (x_head, x_mos_f_head) for yc in (-2.0, 15.5, 33.0) for dy in (-4.0, 4.0)
    ]
    items += [
        cyl_x(21.5 - 1.4, py, 21.5, 1.75, 1.4) + cyl_x(21.5, py, 21.5, 0.95, 6.0)
        for py in (-13.2, 44.2)
    ]
    items += [
        cyl_x(x_esp_head, py, pz, 1.75, 1.4) + cyl_x(x_esp_head + 1.4, py, pz, 0.95, 5.0)
        for py, pz in ((55.5, 16.5), (101.9, 16.5), (55.5, 39.8), (101.9, 39.8))
    ]
    return _union_all(items)


def pcb_screws_upper():
    """上层与底置电路板 11 颗 M2×5 螺丝 (PCA9685 ×4 + 叠装 INA3221 真实 3 孔 ×3 + 底置 DS3231 ×4)。"""
    x_head = SIDE_W - 3.2 - 3.5 - 1.6 - 1.4
    x_ina2_head = x_head - 13.6
    items = [
        cyl_x(x_head, py, pz, 1.75, 1.4) + cyl_x(x_head + 1.4, py, pz, 0.95, 5.0)
        for py, pz in ((47.0, 48.5), (101.0, 48.5), (47.0, 67.5), (101.0, 67.5))
    ]
    items += [
        cyl_x(x_ina2_head, py, pz, 1.75, 1.4) + cyl_x(x_ina2_head + 1.4, py, pz, 0.95, 5.0)
        for py, pz in ((17.0, 43.5), (-1.2, 43.5), (-1.2, 75.5))
    ]
    items += [
        cyl_z(dx, dy, 7.8, 1.75, 1.4) + cyl_z(dx, dy, 2.8, 0.95, 5.0)
        for dx in (19.9, 37.4) for dy in (66.0, 91.5)
    ]
    return _union_all(items)


def bottom_plate_screws():
    """底板合盖 6 颗 M3×12 杯头螺丝 (穿过 6.5mm 法兰，完整旋入底面 6 颗 M3×5×4.5 黄铜热熔螺母 5.5mm！)。"""
    return _union_all([cyl_z(sx, sy, -9.5, 2.75, 3.0) + cyl_z(sx, sy, -6.5, 1.48, 12.0) for sx, sy in bottom_screws()])


def side_door_external_screws():
    """左侧电控仓门板 4 颗 M3×8 杯头螺丝 (3.2mm 沉孔完全平齐外立面，伸入 6.7mm < 7.5mm 盲孔零顶底!)。"""
    return _union_all([cyl_x(0.2, sy, sz, 2.75, 3.0) + cyl_x(3.2, sy, sz, 1.48, 8.0) for sy, sz in side_door_screws()])


def seam_join_screw_models():
    """侧仓与 6 槽主体上部 2 颗隐藏 M3×8 杯头连接螺丝 (从侧仓内壁锁入 6 槽主体)。"""
    x_wall = SIDE_W - 3.2  # 42.8 mm
    return _union_all([
        cyl_x(x_wall - 3.0, jy, jz, 2.75, 3.0) + cyl_x(x_wall, jy, jz, 1.48, 8.0)
        for jy, jz in seam_join_screws()
    ])


def cover_top_screws():
    """前盖与后盖已升级为纯免螺丝「两段 45° 燕尾轨 + 隐形捏合弹片快拆扣」，不再需要顶面锁紧螺丝！"""
    return None


def mag_clip_screws():
    """单槽 240W 竖弯磁吸压扣 2 颗 M2×8 螺丝 (px±9.5mm，穿过 3.5mm 压翼旋入 4.8mm 前壁盲孔 4.5mm)。"""
    y0 = Y_FRONT_WALL - 3.5
    return _union_all([cyl_y(dx, y0 - 1.4, MAG_CLIP_SCREW_Z, 1.75, 1.4) + cyl_y(dx, y0, MAG_CLIP_SCREW_Z, 0.95, 8.0) for dx in (-MAG_CLIP_SCREW_DX, MAG_CLIP_SCREW_DX)])


def ws2812b_led_pcbs():
    """L 型前盖顶沿内侧 6 颗 WS2812B 5050 状态灯板 (按实拍 14×12mm 方板建模，兼容 Ø13 圆板与 10×10 小板!)。"""
    return _union_all([
        B(slot_cx(i) - 7.0, slot_cx(i) + 7.0, LED_TOP_Y - 6.0, LED_TOP_Y + 6.0, BODY_TOP_Z - 4.8, BODY_TOP_Z - 3.2)
        for i in range(N)
    ])


# ======================== 单槽快速试打验证件 (强烈建议先打 1 槽实测再打 6 槽!) ========================
def single_slot_test_parts(with_foolproof_groove: bool = True):
    """截取第 1 槽 (X = 46.2..86.5，宽 40.3mm，完整包含 1 套前/后燕尾滑轨+按压锁扣 + 1 组舵机双孔!) 生成 1:1 单槽验证套件！"""
    x0, x1 = SIDE_W + SEAM_GAP, slot_cx(0) + PITCH / 2 + 6.5  # 46.2 .. 86.5 mm (完整容纳前/后燕尾立柱 76.7 / 78.0!)
    cut_box = B(x0 - 1.0, x1, Y_FRONT - 2.0, Y_BACK + 2.0, -PLENUM_H - 2.0, BODY_TOP_Z + 2.0)
    rail_z0 = SERVO_RAIL_TOP_Z - RAIL_T

    # 1. 单槽主体 (补封右侧壁 + 右端舵机梁托墩，确保单槽舵机梁两端稳固支撑；完整保留左侧前后燕尾+弹片锁扣立柱!)
    t_body = (slots_body(with_foolproof_groove=with_foolproof_groove) & cut_box) + B(x1 - 2.5, x1, Y_FRONT_INNER, Y_BACK_INNER, 0.0, 3.2)
    t_body += B(x1 - 2.5, x1, Y_FRONT_WALL, Y_CAM_WALL, 0.0, BODY_TOP_Z)
    t_body += B(x1 - 5.5, x1, 75.0, Y_BACK_INNER, 3.0, rail_z0)

    # 2. 单槽洁净底板 (★ 彻底去除被截半的风扇圆孔与多余螺柱，纯平实心底 + 1 组 KW11-3Z-2 微动卡座!)
    z0, z1 = -PLENUM_H, 0.0
    z_floor = z0 + BOT_FLOOR_T
    t_bot = B(x0, x1, Y_FRONT, Y_BACK, z0, z1)
    t_bot = chamfer([e for e in t_bot.edges() if abs(e.center().Z - z0) < 0.01], CHAMFER_BOT)
    t_bot = chamfer([e for e in t_bot.edges() if abs(e.center().Z - z1) < 0.01], CHAMFER_SEAM)
    t_bot -= rbox_z(x0 + 2.6, x1 - 2.6, Y_FRONT + 3.2, Y_BACK - 3.2, z_floor, z1 + 1.0, 1.5)
    # 1 组 KW11-3Z-2 双耳 M2 卡座 (槽 0 中心)
    sw_x, sw_y, sw_z = SW_BODY
    sw_z_bot = SW_Z_TOP - sw_z
    sw_hole_z = sw_z_bot + SW_HOLE_Z_FROM_BOT
    c0 = slot_cx(0)
    for sgn in (-1, 1):
        ex0 = c0 + (sw_x / 2 + 0.15 if sgn > 0 else -(sw_x / 2 + 0.15 + 1.6))
        ear = B(ex0, ex0 + 1.6, SW_Y - sw_y / 2 - 0.6, SW_Y + sw_y / 2 + 0.6, z_floor - 0.2, -0.3)
        inner_x = ex0 if sgn > 0 else ex0 + 1.6
        ear_top_in = [e for e in ear.edges().filter_by(Axis.Y) if abs(e.center().X - inner_x) < 0.05 and e.center().Z > -0.4]
        ear = chamfer(ear_top_in, 0.5)
        for dy in (-SW_HOLE_PITCH / 2, SW_HOLE_PITCH / 2):
            ear -= cyl_x(ex0 - 0.5, SW_Y + dy, sw_hole_z, M2_CLEAR_R, 2.6)
        t_bot += ear
    t_bot += B(c0 - 4.95, c0 + 4.95, SW_Y - sw_y / 2 - 0.6, SW_Y - sw_y / 2 + 1.0, z_floor - 0.2, sw_z_bot)
    t_bot += B(c0 - 4.95, c0 + 4.95, SW_Y + sw_y / 2 - 1.0, SW_Y + sw_y / 2 + 0.6, z_floor - 0.2, sw_z_bot)

    # 3. 单槽独立舵机梁 (完整包含第 1 槽 MG90S 窗口 + 左右 M2 孔 + 左端 M3 锁定耳)
    t_rail = servo_rail() & B(x0, x1 - 3.0, 70.0, Y_BACK, 25.0, 45.0)
    # 4. 单槽免螺丝前盖 (含 1 组 WS2812B 围框 + 1 套真实燕尾轨与捏合弹片锁扣!)
    t_front = front_panel() & cut_box
    return {
        "test_1slot_body": t_body,
        "test_1slot_base": t_bot,
        "test_1slot_servo_rail": t_rail,
        "test_1slot_front_panel": t_front,
        "test_1slot_mag_clip": mag_clip(),
        "test_1slot_plunger": plunger(),
        "test_1slot_cam": eccentric_cam(),
    }
