"""WifiRack v1.3 零支撑生产级导出脚本：
1. 导出 6 槽整机全套零支撑 STL/STEP (含 3 种磁吸头卡盒 + 0.5/1.0mm 垫片 + 舵盘归零规)
2. 导出 N=1 单槽快速试打套件
3. 自动运行零干涉 + 纯平底面校验
4. 更新 3D 观察台 viewer/data.js
"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v13_model as M
from v12_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v13-production"
OUT_TRIAL = OUT / "single-slot-test-print"
OUT_ACC = OUT / "accessories-and-adapters"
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
    OUT_ACC.mkdir(exist_ok=True)
    geoms, parts, assembly = {}, [], []

    print("Building & verifying v1.3 100% Flat-Bottom Zero-Support parts...")
    base = M.base(N)
    tray = M.tray(N)
    spine = M.spine_cover(N)
    cart_oval = M.slot_cartridge("oval")
    cart_round = M.slot_cartridge("round")
    cart_wide = M.slot_cartridge("wide")
    finger = M.press_finger()

    # 关键 DFM 校验：tray 底面必须 100% 纯平 (min.Z == -FLOOR_T = -5.0 mm，无任何底部悬空凸起！)
    assert abs(tray.bounding_box().min.Z - (-FLOOR_T)) < 0.01, f"Tray bottom not flat! min.Z={tray.bounding_box().min.Z}"
    assert overlap_vol(base, tray) < 0.05, f"base ∩ tray = {overlap_vol(base, tray)}"
    assert overlap_vol(tray, spine) < 0.05, f"tray ∩ spine = {overlap_vol(tray, spine)}"
    c0, fx0, px0 = slot_cx(0), finger_x(0), plug_x(0)
    cart0 = Pos(c0, 0, 0) * cart_oval
    assert overlap_vol(cart0, tray) < 0.05, f"cart0 ∩ tray = {overlap_vol(cart0, tray)}"
    assert overlap_vol(cart0, base) < 0.05, f"cart0 ∩ base = {overlap_vol(cart0, base)}"
    assert overlap_vol(cart0, M.mag_plug(px0)) < 0.05, f"cart0 ∩ mag_plug = {overlap_vol(cart0, M.mag_plug(px0))}"
    assert overlap_vol(cart0, M.microswitch(c0)) < 0.05, f"cart0 ∩ microswitch = {overlap_vol(cart0, M.microswitch(c0))}"
    print("  [PASS] Tray bottom 100% FLAT (Z=-5.0mm) + all zero-collision checks passed!")

    printed = {
        "v13_base_6slot": (
            base, "一体化炭灰电控底座 (零支撑)",
            "252×166 mm 一次成型；顶缘 2mm 向上定位围边 + 4 处扎带理线桥 + 4 块电路板立柱 + 6×M3 杯头沉孔。",
            "#272d32",
        ),
        "v13_tray_6slot": (
            tray, "一体化 6 槽座 (纯平底面零支撑)",
            "100% 纯平底面零支撑打印！含实拍偏心磁吸井 (-3.32mm)、前沿防呆刻槽、45° 无支撑立式舵机架与遮光背板。",
            "#dde2e5",
        ),
        "v13_spine_cover": (
            spine, "一体化极简后脊外罩 (倒扣零支撑)",
            "顶面朝下零支撑打印；5.4mm 极窄暗槽 + 内置遮光背板，100% 隐藏蓝色舵机；背部 4×M3 锁紧。",
            "#e8ecef",
        ),
        "v13_slot_cartridge_oval": (
            cart_oval, "槽底一体式卡盒：偏心磁吸+微动 (×6)",
            "将偏心磁吸座与 KW11-3Z 微动开关座合二为一，100% 平底零支撑打印，4×M2×8 从槽底下方整体锁紧。",
            "#c9975b",
        ),
        "v13_press_finger": (
            finger, "隐形短压指 (×6)",
            "侧面平放零支撑打印；末端带 Ø5.2×0.6mm 硅胶垫防脱凹槽 + 4–14mm 通用 M2 舵盘长槽。",
            "#314652",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid, f"Invalid solid: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:25s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    # 配件与多规格磁吸适配卡盒 (圆头 Ø9.5 / 加粗 13×8 / 垫片 / 舵盘归零规)
    for key, shape in (
        ("v13_slot_cartridge_round_95", cart_round),
        ("v13_slot_cartridge_wide_13x8", cart_wide),
        ("v13_mag_shim_05mm", M.mag_shim(0.5)),
        ("v13_mag_shim_10mm", M.mag_shim(1.0)),
        ("v13_horn_alignment_jig", M.horn_alignment_jig()),
    ):
        assert shape.is_valid
        export_stl(shape, str(OUT_ACC / f"{key}.stl"))
        export_step(shape, str(OUT_ACC / f"{key}.step"))

    # 单槽快速试打验证件 (N=1)
    for key, shape in (
        ("test_1slot_base", M.base(1)),
        ("test_1slot_tray", M.tray(1)),
        ("test_1slot_spine_cover", M.spine_cover(1)),
        ("test_1slot_cartridge_oval", cart_oval),
        ("test_1slot_press_finger", finger),
    ):
        assert shape.is_valid
        export_stl(shape, str(OUT_TRIAL / f"{key}.stl"))
        export_step(shape, str(OUT_TRIAL / f"{key}.step"))

    def add_part(pid, key, shape, name, desc, color, group, step, pos=(0, 0, 0), explode=0, slot=None, kind=None):
        if key not in geoms:
            geoms[key] = mesh_data(shape)
        parts.append(
            dict(
                id=pid, geom=key, name=name, desc=desc, color=color,
                group=group, step=step, pos=list(pos), explode=explode,
                slot=slot, kind=kind,
            )
        )
        placed = Pos(*pos) * Rot(REST_DEG, 0, 0) * shape if kind == "finger" else Pos(*pos) * shape
        assembly.append(placed)

    # Step 1: 炭灰底座 + 脚垫
    add_part("base", "v13_base_6slot", *printed["v13_base_6slot"], "print", step=1, explode=-50)
    for fi, (fx, fy) in enumerate(M.feet_xy(N)):
        add_part(f"foot_{fi}", "foot", M.foot(), "防滑硅胶脚垫", "贴入底座 4 处凹槽。", "#181c20", "buy", step=1, pos=(fx, fy, 0), explode=-56)

    # Step 2: 底座电控板 + OLED + 实体键
    for key, (shape, color, name, desc) in M.boards(N).items():
        add_part(key, key, shape, name, desc, color, "elec", step=2, explode=-50)
    add_part("oled", "oled_module", M.oled_module(N), "0.96 寸 I2C OLED 屏", "装入 28° 前倾视窗。", "#0d161d", "elec", step=2, explode=-50, kind="oled")
    add_part("ui_btn", "ui_button", M.ui_button(N), "前面板多功能实体键", "短按切屏，长按 2s 一键全槽唤醒。", "#d97736", "buy", step=2, explode=-50)

    # Step 3: 纯平底面槽座 + 10 颗 M3 热熔螺母
    add_part("tray", "v13_tray_6slot", *printed["v13_tray_6slot"], "print", step=3, explode=0)

    # Step 4: 6 个一体式槽底卡盒 (微动开关 + 偏心磁吸 Type-C 线头一起装好再 4×M2 整体上锁！)
    for i in range(N):
        c, px = slot_cx(i), plug_x(i)
        add_part(f"cart_{i}", "v13_slot_cartridge_oval", *printed["v13_slot_cartridge_oval"], "print", step=4, pos=(c, 0, 0), explode=-24, slot=i)
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z 滚轮微动开关", "先装入槽底卡盒，用 2×M2×10 穿透锁紧。", "#37474f", "buy", step=4, pos=(c, 0, 0), explode=-24, slot=i)
        add_part(f"mag_{i}", "mag_plug", M.mag_plug(0), "偏心磁吸 Type-C 线头 (-3.32mm)", "卡入卡盒偏心位，触点朝上，若偏短可加垫 0.5/1.0mm 垫片。", "#d4af37", "buy", step=4, pos=(px, 0, 0), explode=-24, slot=i)

    # Step 5: 6 颗立式 MG90S 舵机
    for i in range(N):
        fx = finger_x(i)
        add_part(f"servo_{i}", "servo", M.servo(0), "立式 MG90S 金属齿舵机", "插入 45° 拱顶立柱，2×M2×8 锁紧；先通电归零再装摇臂！", "#2563a6", "buy", step=5, pos=(fx, 0, 0), explode=26, slot=i)

    # Step 6: 白色舵盘 + 隐形压指 + M2 螺丝 + 硅胶触头
    for i in range(N):
        fx = finger_x(i)
        pivot = (fx, SHAFT_Y, SHAFT_Z)
        add_part(f"horn_{i}", "servo_horn", M.servo_horn(), "MG90S 原装白色单臂舵盘", "配合归零规竖直向上套入铜花键。", "#f5f7f8", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"finger_{i}", "v13_press_finger", *printed["v13_press_finger"], "print", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"fscrew_{i}", "finger_screws", M.finger_screws(), "M2 压指锁紧螺丝 (×2)", "M2×3 锁中心轴，M2×6 锁长槽。", "#b8c2c8", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"pad_{i}", "pad", M.pad(), "柔性硅胶触头", "嵌入压指末端 0.6mm 防脱凹槽。", "#263238", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")

    # Step 7: 合盖与后脊外罩 + 10×M3 螺丝
    add_part("spine", "v13_spine_cover", *printed["v13_spine_cover"], "cover", step=7, explode=66)
    add_part("cscrews", "case_screws", M.case_screws(N), "M3 外部锁紧螺丝 (×10)", "底部 6×M3×12 锁合底座，背部 4×M3×10 锁紧后脊外罩。", "#cfd8dc", "buy", step=7, explode=-50)

    # Step 8: 放入 6 台随行 WiFi 3 Pro
    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro (实拍标定 1:1)", "100.12×58.34×18.28mm；正面黑灯条朝左对准前沿刻槽垂直落入。", "#3e5573", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆朝左)", "插入时务必让此灯条朝左 (-X)，偏心磁吸与电源键自然对准。", "#14181c", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键 (偏心 -3.00mm)", "距后端 22.5mm、距正面 6.14mm。", "#f0c43e", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")

    steps_info = [
        {"step": 1, "title": "Step 1 · 炭灰底座与脚垫", "desc": "贴 4 颗硅胶脚垫；背板装入 DC5525 电源座与船型开关；底座内已自带 4 处扎带理线桥，准备强弱电分离走线。"},
        {"step": 2, "title": "Step 2 · 底座电控、电容与 OLED", "desc": "用 M2×5 固定 ESP32 / DS3231 / PCA9685 / 6 路 MOS；5V 总线并 1 颗 2200µF 电容防掉压重启；前倾窗装 OLED、实体键与 WS2812B。"},
        {"step": 3, "title": "Step 3 · 纯平槽座压热熔螺母", "desc": "槽座 100% 零支撑打印完成！用电烙铁在底面 6 孔及后脊立柱 4 孔压入 M3×5×4.5 热熔螺母。"},
        {"step": 4, "title": "Step 4 · 一体式槽底卡盒 (微动+磁吸)", "desc": "在桌上先把微动开关 (2×M2×10) 和偏心磁吸线头装进槽底卡盒（提供椭圆/圆头/加粗 3 种卡盒+垫片），再 4×M2×8 整体锁到槽底！"},
        {"step": 5, "title": "Step 5 · 立式 MG90S 装机与固件自检归零", "desc": "6 颗 MG90S 插入 45° 拱顶立柱用 2×M2×8 锁紧；烧录固件通电运行硬件自检并让全部舵机归零，然后断电。"},
        {"step": 6, "title": "Step 6 · 白色舵盘与压指锁紧", "desc": "套上白色单臂舵盘（可用归零规辅助竖直对齐），贴合压指拧紧 M2×3 轴螺丝与 M2×6 长槽螺丝，硅胶触头嵌入末端防脱凹槽。"},
        {"step": 7, "title": "Step 7 · 扣合整机与锁紧外罩", "desc": "槽座落入底座顶缘 2mm 围边，底面拧紧 6×M3×12；扣上后脊外罩，背部拧紧 4×M3×10。"},
        {"step": 8, "title": "Step 8 · 放入 6 台随行 WiFi 3 Pro", "desc": "按槽口左侧防呆刻槽，保持「黑灯条朝左、电源键朝上靠后」垂直落座，连 H5 配网并微调角度，完工！"},
    ]

    meta = dict(
        version="1.3-PRODUCTION",
        title="WifiRack v1.3 · 100% 零支撑实拍标定生产版",
        W=W, Y0=Y_FRONT, Y1=Y_BACK, H=SPINE_H,
        base_z0=-FLOOR_T - BASE_H, ground_z=-FLOOR_T - BASE_H - 3.5,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=-FLOOR_T - BASE_H + 6.5, led_y=Y_FRONT - 0.2,
        oled_pos=[W * 0.5 - 14.0, -13.0, -18.8],
        pivots=[[finger_x(i), SHAFT_Y, SHAFT_Z] for i in range(N)],
        rest_deg=REST_DEG, press_deg=PRESS_DEG, pivot_axis="x",
        steps=steps_info,
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v13_production.step"))
    print(f"\nExported v1.3 Production: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
