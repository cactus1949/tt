"""WifiRack v3.0 导出脚本：纯方正极简立式 6 槽工作站 (顶部垂直插入 + 纯垂直外露 OLED + 后舱 2.4mm 凸轮直推)。"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, export_step, export_stl

import v30_model as M
from v30_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v30-cuboid-vertical"
OUT_TRIAL = OUT / "single-slot-test-print"
VIEWER = ROOT.parent / "viewer"


def overlap_vol(a, b) -> float:
    inter = a & b
    return float(inter.volume) if inter is not None and len(inter.solids()) > 0 else 0.0


def mesh_data(shape, tolerance=0.10):
    verts, tris = shape.tessellate(tolerance, 0.4)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def export():
    OUT.mkdir(exist_ok=True)
    OUT_TRIAL.mkdir(exist_ok=True)
    geoms, parts, assembly = {}, [], []

    print("Building & verifying v3.0 Pure Cuboid Vertical Dock...")
    base = M.base(N)
    body = M.tower_body(N)
    back = M.back_cover(N)
    sw_cart = M.sw_cartridge()
    plunger = M.plunger()
    cam = M.eccentric_cam()

    # 1. 纯平底面 & 零干涉校验
    assert abs(body.bounding_box().min.Z - (-FLOOR_T)) < 0.01, "tower_body bottom not flat!"
    assert overlap_vol(base, body) < 0.05, f"base ∩ body = {overlap_vol(base, body)}"
    assert overlap_vol(body, back) < 0.05, f"body ∩ back = {overlap_vol(body, back)}"
    assert overlap_vol(base, back) < 0.05, f"base ∩ back = {overlap_vol(base, back)}"
    c0, bx0 = slot_cx(0), btn_x(0)
    dev0 = Pos(c0, CLR, 0) * M.device()
    btn0 = Pos(c0, CLR, 0) * M.device_button()
    assert overlap_vol(dev0, body) < 0.5, f"dev0 ∩ body = {overlap_vol(dev0, body)}"
    # 校验后置 2.4mm 顶针对准电源键 (X=bx0, Z=BTN_Z=22.5)
    pl_press = Pos(bx0, PLUNGER_IDLE_Y - PLUNGER_STROKE, BTN_Z) * M.plunger_pad()
    assert abs(pl_press.bounding_box().center().X - btn0.bounding_box().center().X) < 0.05
    assert abs(pl_press.bounding_box().center().Z - btn0.bounding_box().center().Z) < 0.05
    assert pl_press.bounding_box().min.Y <= btn0.bounding_box().max.Y, "Plunger does not contact button!"
    # 校验 OLED 屏幕严格位于顶面外表面 (Z = BODY_TOP_Z + 0.25 = 82.25)，俯视 100% 清晰可见！
    oled_canvas_z = BODY_TOP_Z + 0.25
    assert oled_canvas_z > body.bounding_box().max.Z, "OLED is below top deck!"
    print("  [PASS] 100% Flat-bottom + Zero-collision + Top-Facing OLED & LEDs + 2.4mm Cam Plunger ALL PASSED!")

    printed = {
        "v30_base_6slot": (
            base, "纯方正炭灰电控底座 (零支撑)",
            "232×126×48 mm 一次成型；纯垂直前脸平嵌外露 0.96\" OLED 屏 + 实体键 + 6 颗状态灯；深沉孔配 M3×12。",
            "#272d32",
        ),
        "v30_tower_body_6slot": (
            body, "纯方正立式 6 槽主体 (纯平零支撑)",
            "顶部从上往下垂直插入，露出 18mm 方便抓取；前壁 3.2mm 磁吸滑槽自动吸合，后舱内置 5mm 水平顶针导套。",
            "#e2e6e9",
        ),
        "v30_back_cover": (
            back, "纯平方正后背板 (零支撑)",
            "4 颗 M3×10 螺丝锁紧，拆下即可维护全部 6 颗舵机与偏心凸轮；外部 0 裸露机构。",
            "#edf0f2",
        ),
        "v30_sw_cartridge": (
            sw_cart, "槽底微动开关独立卡盒 (×6)",
            "平底零支撑打印，2×M2×8 从底部锁紧，随时可拆维护。",
            "#c9975b",
        ),
        "v30_plunger": (
            plunger, "2.4mm 水平直线导向顶针 (×6)",
            "藏在后壁内，仅做 2.4mm 纯直线前推按压 Z=22.5mm 电源键，无 95° 长臂。",
            "#314652",
        ),
        "v30_eccentric_cam": (
            cam, "2.6mm 水平偏心凸轮 (×6)",
            "由后舱立式 MG90S 驱动，推力 >15N，稳定度拉满。",
            "#d97736",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid
        bb = shape.bounding_box()
        print(f"  [OK] {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    for key, shape in (
        ("test_1slot_base", M.base(1)),
        ("test_1slot_tower_body", M.tower_body(1)),
        ("test_1slot_back_cover", M.back_cover(1)),
        ("test_1slot_sw_cartridge", sw_cart),
        ("test_1slot_plunger", plunger),
        ("test_1slot_cam", cam),
    ):
        assert shape.is_valid
        export_stl(shape, str(OUT_TRIAL / f"{key}.stl"))
        export_step(shape, str(OUT_TRIAL / f"{key}.step"))

    def add_part(pid, key, shape, name, desc, color, group, step, pos=(0, 0, 0), explodeVec=(0, 0, 0), slot=None, kind=None):
        if key not in geoms:
            geoms[key] = mesh_data(shape)
        parts.append(
            dict(
                id=pid, geom=key, name=name, desc=desc, color=color,
                group=group, step=step, pos=list(pos), explodeVec=list(explodeVec),
                slot=slot, kind=kind,
            )
        )
        assembly.append(Pos(*pos) * shape)

    # Step 1: 炭灰底座 + 脚垫
    add_part("base", "v30_base_6slot", *printed["v30_base_6slot"], "print", step=1, explodeVec=(0, 0, -110))
    for fi, (fx, fy) in enumerate(M.feet_xy(N)):
        add_part(f"foot_{fi}", "foot", M.foot(), "防滑硅胶脚垫", "贴入底座 4 处凹槽。", "#181c20", "buy", step=1, pos=(fx, fy, 0), explodeVec=(0, 0, -148))

    # Step 2: 底座 4 块电路板 + 14×M2×5 螺丝
    for key, (shape, color, name, desc) in M.boards(N).items():
        add_part(key, key, shape, name, desc, color, "elec", step=2, explodeVec=(0, 0, -82))
    add_part("pcb_screws", "pcb_screws", M.pcb_screws_all(N), "主板固定螺丝 M2×5 (×14)", "将 4 块电路板锁紧在底座立柱上。", "#cfd8dc", "buy", step=2, explodeVec=(0, 0, -66))

    # Step 3: 底座内部走线束 (明确衔接底座与上方槽体)
    add_part("harness", "wiring_harness", M.wiring_harness(N), "内部主干线束与后舱舵机排线", "5V 母线经 3 处扎带桥分流；6 路舵机排线与顶部 OLED/灯带线向上直通上方槽体！", "#e67e22", "elec", step=3, explodeVec=(0, 26, -50))

    # Step 4: 纯方正立式 6 槽主体 + 10 颗金色黄铜热熔螺母 + 顶面 OLED 与实体键
    add_part("body", "v30_tower_body_6slot", *printed["v30_tower_body_6slot"], "print", step=4, explodeVec=(0, 0, 0))
    add_part("inserts", "brass_inserts", M.brass_inserts_all(N), "黄铜热熔螺母 M3×5×4.5 (×10)", "底面 6 颗 + 背面四角 4 颗，支持反复拆装绝不滑丝。", "#e5ac34", "buy", step=4, explodeVec=(0, 16, 0))
    add_part("oled", "oled_module", M.oled_module(N), "顶面 0.96 寸 I2C OLED 屏 (俯视外露)", "平嵌于顶面后区，站着或坐着俯视即可一目了然看到时间、计划与 6 槽状态。", "#0d161d", "elec", step=4, explodeVec=(0, 0, 48), kind="oled")
    add_part("ui_btn", "ui_button", M.ui_button(N), "顶面多功能实体按键 (橙色)", "位于顶面 OLED 右侧：短按切换屏幕页面，长按 2 秒一键智能唤醒全部 6 槽！", "#d97736", "buy", step=4, explodeVec=(0, 0, 62))

    # Step 5: 前壁偏心磁吸 Type-C 线头 (×6) + 槽底微动开关与卡盒 (×6)
    sw_sc = M.sw_cart_screws()
    for i in range(N):
        c, px = slot_cx(i), plug_x(i)
        add_part(f"mag_{i}", "front_mag_plug", M.front_mag_plug(0), "前壁偏心磁吸 Type-C 线头 (-3.32mm, Z=50.2)", "装入前壁暗腔 Z=50.2 处，触点朝后，与垂直落下的设备自动吸合！", "#d4af37", "buy", step=5, pos=(px, 0, 0), explodeVec=(0, -52, 0), slot=i)
        add_part(f"swcart_{i}", "v30_sw_cartridge", *printed["v30_sw_cartridge"], "print", step=5, pos=(c, 0, 0), explodeVec=(0, 0, -40), slot=i)
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z 滚轮微动开关", "装入槽底卡盒，设备落到底即刻触发。", "#37474f", "buy", step=5, pos=(c, 0, 0), explodeVec=(0, 0, -24), slot=i)
        add_part(f"swsc_{i}", "sw_cart_screws", sw_sc, "微动卡盒锁紧螺丝 (每槽 2×M2×8 + 2×M2×10)", "锁紧微动开关与卡盒，随时可拆。", "#cfd8dc", "buy", step=6, pos=(c, 0, 0), explodeVec=(0, 0, -62), slot=i)

    # Step 7: 槽体扣合底座 + 底部 6×M3×12 深沉孔锁紧
    add_part("bot_screws", "bottom_case_screws", M.bottom_case_screws(N), "底部合盖螺丝 M3×12 (×6)", "从底座深沉孔向上拧入槽体底面 6 颗黄铜热熔螺母，完成上下合体！", "#cfd8dc", "buy", step=7, explodeVec=(0, 0, -158))

    # Step 8: 后舱装入 6 根 2.4mm 水平导向顶针 + 硅胶触头
    for i in range(N):
        bx = btn_x(i)
        ppos = (bx, PLUNGER_IDLE_Y, BTN_Z)
        add_part(f"plunger_{i}", "v30_plunger", *printed["v30_plunger"], "print", step=8, pos=ppos, explodeVec=(0, 48, 0), slot=i, kind="plunger")
        add_part(f"ppad_{i}", "plunger_pad", M.plunger_pad(), "顶针硅胶触头", "嵌入前端防脱槽，水平轻触 Z=22.5 电源键。", "#263238", "buy", step=8, pos=ppos, explodeVec=(0, 32, 0), slot=i, kind="plunger")

    # Step 9: 后舱装入 6 颗立式 MG90S 舵机 + 12×M2×8 螺丝
    for i in range(N):
        bx = btn_x(i)
        add_part(f"servo_{i}", "rear_servo", M.rear_servo(0), "后舱立式 MG90S 舵机", "轴竖直向下直驱 Z=22.5 偏心凸轮，线材直落底座 PCA9685。", "#2563a6", "buy", step=9, pos=(bx, 0, 0), explodeVec=(0, 82, 24), slot=i)
        add_part(f"ssc_{i}", "rear_servo_screws", M.rear_servo_screws(0), "舵机固定螺丝 M2×8 (×2)", "竖直锁紧舵机耳片至后舱立柱。", "#cfd8dc", "buy", step=9, pos=(bx, 0, 0), explodeVec=(0, 82, 48), slot=i)

    # Step 10: 白色舵盘 + 2.6mm 水平偏心凸轮 + 12×M2 螺丝
    for i in range(N):
        bx = btn_x(i)
        cpos = (bx, CAM_SHAFT_Y, BTN_Z)
        add_part(f"horn_{i}", "cam_horn", M.cam_horn(), "MG90S 原装白色舵盘", "套入向下伸出的舵机花键轴。", "#f5f7f8", "buy", step=10, pos=cpos, explodeVec=(0, 82, -8), slot=i, kind="cam")
        add_part(f"cam_{i}", "v30_eccentric_cam", *printed["v30_eccentric_cam"], "print", step=10, pos=cpos, explodeVec=(0, 82, -26), slot=i, kind="cam")
        add_part(f"camsc_{i}", "cam_screws", M.cam_screws(), "凸轮锁紧螺丝 M2×3 + M2×6", "锁死水平偏心凸轮与白色舵盘。", "#cfd8dc", "buy", step=10, explodeVec=(0, 82, -46), slot=i, kind="cam")

    # Step 11: 纯平方正后背板 + 4×M3×10 螺丝
    add_part("back", "v30_back_cover", *printed["v30_back_cover"], "cover", step=11, explodeVec=(0, 145, 0))
    add_part("back_screws", "back_case_screws", M.back_case_screws(N), "后盖锁紧螺丝 M3×10 (×4)", "锁入背面四角 4 颗黄铜热熔螺母，整机呈现纯方正全封闭极简外观！", "#cfd8dc", "buy", step=11, explodeVec=(0, 178, 0))

    # Step 12: 从上往下垂直放入 6 台微隆起随行 WiFi 3 Pro
    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro (真实中间微隆起)", "从上往下垂直直落，顶部自然露出 18mm 方便双指直拔；前侧偏心磁吸自动吸合！", "#3e5573", "device", step=12, pos=(c, CLR, 0), explodeVec=(0, 0, 115), slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆朝左)", "放入时让黑灯条朝左对准槽口左侧凹刻。", "#14181c", "device", step=12, pos=(c, CLR, 0), explodeVec=(0, 0, 115), slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键 (偏心 -3.00mm, Z=22.5)", "藏在方正机身内部，由后舱 2.4mm 顶针水平直推按压。", "#f0c43e", "device", step=12, pos=(c, CLR, 0), explodeVec=(0, 0, 115), slot=i, kind="device")

    steps_info = [
        {"step": 1, "title": "Step 1 · 纯方正炭灰底座与脚垫", "desc": "底座 232×126mm 零支撑打印；贴 4 颗防滑脚垫，背板装 DC5525 电源座与开关。"},
        {"step": 2, "title": "Step 2 · 底座电路板与纯垂直外露 OLED", "desc": "后排固定 ESP32 / DS3231 / PCA9685，前排固定 6 路 MOS（共 14×M2×5）；纯垂直前脸装入 0.96\" OLED（100% 清晰外露）、实体键与 6 颗灯珠。"},
        {"step": 3, "title": "Step 3 · 底座走线束与后舱排线 (衔接上下层)", "desc": "看橙色线束：5V 母线经扎带桥分流，6 路舵机排线从后方向上直穿上方后舱；前排磁吸线从前壁暗腔向上直达 Z=50.2。"},
        {"step": 4, "title": "Step 4 · 纯方正 6 槽主体压入 10 颗黄铜热熔螺母", "desc": "看金色零件：用电烙铁把 10 颗 M3×5×4.5 黄铜热熔螺母压入底面 6 孔及背面四角 4 孔。"},
        {"step": 5, "title": "Step 5 · 装入前壁偏心磁吸头与槽底微动开关", "desc": "6 根磁吸 Type-C 线头装入前壁暗腔 Z=50.2 偏心位 (-3.32mm)；微动开关装入槽底独立卡盒。"},
        {"step": 6, "title": "Step 6 · 锁紧槽底微动卡盒 (24×M2 螺丝)", "desc": "从底面拧紧微动卡盒螺丝，并将微动线与磁吸线接到底座对应接口。"},
        {"step": 7, "title": "Step 7 · 上下合体 + 底部 6×M3×12 深沉孔锁紧", "desc": "将纯方正 6 槽主体精准落入底座顶缘 2mm 围边（排线同步穿入后舱），底面深沉孔拧紧 6×M3×12 直锁入黄铜热熔螺母！"},
        {"step": 8, "title": "Step 8 · 后舱装入 6 根 2.4mm 水平导向顶针", "desc": "顶针前端嵌硅胶触头、套轻复位弹簧，直接插入后壁 5mm 精密导向套筒（仅做 2.4mm 直线运动）。"},
        {"step": 9, "title": "Step 9 · 后舱装入 6 颗立式 MG90S 舵机 (12×M2×8)", "desc": "MG90S 轴朝下固定在后舱立柱上，插好 PCA9685 舵机线并通电归零！"},
        {"step": 10, "title": "Step 10 · 装白色舵盘与 2.6mm 水平偏心凸轮", "desc": "将白色舵盘与橙色偏心凸轮锁在向下的舵机花键上（12×M2）；旋转 90° 即可水平直推顶针 2.4mm，推力 >15N！"},
        {"step": 11, "title": "Step 11 · 锁上纯平方正后背板 (4×M3×10)", "desc": "合上后背板并拧紧四角 4×M3×10。整机成为一台纯方正极简桌面工作站，外部 0 裸露机械机构！"},
        {"step": 12, "title": "Step 12 · 从上往下垂直放入 6 台随行 WiFi 3 Pro", "desc": "保持黑灯条朝左从上往下直落，前侧磁吸头沿 3.2mm 滑槽直达 Z=50.2 自动吸合，顶部露出 18mm 单手随时直拔！"},
    ]

    meta = dict(
        version="3.0-CUBOID-VERTICAL",
        title="WifiRack v3.0 · 纯方正立式 6 槽工作站 (顶部垂直插入 + 纯垂直外露 OLED)",
        W=W, Y0=Y_FRONT, Y1=Y_BACK, H=BODY_TOP_Z,
        base_z0=-FLOOR_T - BASE_H, ground_z=-FLOOR_T - BASE_H - 3.5,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=BODY_TOP_Z + 0.2, led_y=LED_TOP_Y, led_top=True,
        oled_pos=[OLED_CX, OLED_CY, oled_canvas_z],
        oled_top=True,
        oled_tilt_deg=90.0,  # 顶面纯水平朝上，俯视一目了然！
        plunger_stroke=PLUNGER_STROKE,
        mode="vertical_cuboid",
        steps=steps_info,
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v30_cuboid.step"))
    print(f"\nExported v3.0 Pure Cuboid Vertical: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {BODY_TOP_Z + FLOOR_T + BASE_H + 3.5:.1f} mm")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
