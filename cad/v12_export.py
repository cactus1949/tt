"""WifiRack v1.2 实拍标定导出脚本：
导出：
1. 6 槽一体式整机 STL/STEP + 总装 STEP (cad/out-v12-calibrated/)
2. N=1 单槽快速试打验证件 (cad/out-v12-calibrated/single-slot-test-print/)
3. 3D 观察台数据 viewer/data.js (含 Step 1..8 分步装机索引)
"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v12_model as M
from v12_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v12-calibrated"
OUT_TRIAL = OUT / "single-slot-test-print"
VIEWER = ROOT.parent / "viewer"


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

    print("Building v1.2 Photo-Calibrated 6-slot parts...")
    printed = {
        "v12_base_6slot": (
            M.base(N),
            "一体化炭灰电控底座",
            "252×166 mm 一次成型零支撑；含 6×M3 杯头沉孔、4 块电路板立柱、28° OLED 窗与 6 颗状态灯孔。",
            "#272d32",
        ),
        "v12_tray_6slot": (
            M.tray(N),
            "一体化 6 槽座与遮光立式舵机架",
            "按实拍偏心标定 (-3.32mm 磁吸井 / -3.00mm 舵机架)，含遮光背板、KW11-3Z 9.5mm 双耳微动座、45° 无支撑舵机窗与 M3 热熔螺母孔。",
            "#dde2e5",
        ),
        "v12_spine_cover": (
            M.spine_cover(N),
            "一体化极简后脊外罩",
            "顶面朝下倒扣零支撑打印；前壁仅开 5.4mm 极窄暗槽，100% 隐藏蓝色舵机与内部走线；背面 4×M3 螺丝锁紧。",
            "#e8ecef",
        ),
        "v12_mag_dock_clamp": (
            M.mag_dock_clamp(),
            "偏心磁吸 Type-C 压座 (×6)",
            "对准偏心 -3.32mm 磁吸头，用 2×M2×8 螺丝锁入槽底下方。",
            "#c9975b",
        ),
        "v12_press_finger": (
            M.press_finger(),
            "隐形短压指 (×6)",
            "侧面平放打印保证抗弯强度；精准对准偏心 -3.00mm 电源键，背面贴合白色 MG90S 舵盘并通过 2 颗 M2 螺丝锁死。",
            "#314652",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid, f"Invalid solid: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:22s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    print("\nBuilding v1.2 Single-Slot Test-Print Kit (N=1)...")
    for key, shape in (
        ("test_1slot_base", M.base(1)),
        ("test_1slot_tray", M.tray(1)),
        ("test_1slot_spine_cover", M.spine_cover(1)),
        ("test_1slot_mag_clamp", printed["v12_mag_dock_clamp"][0]),
        ("test_1slot_press_finger", printed["v12_press_finger"][0]),
    ):
        assert shape.is_valid, f"Invalid 1-slot solid: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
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

    # Step 1: 炭灰底座 + 4 颗脚垫
    add_part("base", "v12_base_6slot", *printed["v12_base_6slot"], "print", step=1, explode=-50)
    for fi, (fx, fy) in enumerate(M.feet_xy(N)):
        add_part(f"foot_{fi}", "foot", M.foot(), "防滑硅胶脚垫", "贴入底座 4 处 Ø12.4 凹槽。", "#181c20", "buy", step=1, pos=(fx, fy, 0), explode=-56)

    # Step 2: 底座电控板 + OLED + 实体键
    for key, (shape, color, name, desc) in M.boards(N).items():
        add_part(key, key, shape, name, desc, color, "elec", step=2, explode=-50)
    add_part("oled", "oled_module", M.oled_module(N), "0.96 寸 I2C OLED 屏", "装入 28° 前倾视窗，用内部挡块限位固定。", "#0d161d", "elec", step=2, explode=-50, kind="oled")
    add_part("ui_btn", "ui_button", M.ui_button(N), "前面板多功能实体键", "装入 OLED 右侧按键孔，短按切屏、长按全槽唤醒。", "#d97736", "buy", step=2, explode=-50)

    # Step 3: 槽座 + 6 颗 KW11-3Z 滚轮微动开关
    add_part("tray", "v12_tray_6slot", *printed["v12_tray_6slot"], "print", step=3, explode=0)
    for i in range(N):
        c = slot_cx(i)
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z 滚轮微动开关", "塞入槽底双耳，用 2 颗 M2×10 螺丝按 9.5mm 孔距穿透锁紧。", "#37474f", "buy", step=3, pos=(c, 0, 0), explode=-22, slot=i)

    # Step 4: 6 根偏心磁吸 Type-C 线头 + 压座
    for i in range(N):
        px = plug_x(i)
        add_part(f"mag_{i}", "mag_plug", M.mag_plug(0), "偏心磁吸 Type-C 线头 (-3.32mm)", "落入 3mm 下沉井底部，触点朝上。", "#d4af37", "buy", step=4, pos=(px, 0, 0), explode=-22, slot=i)
        add_part(f"clamp_{i}", "v12_mag_dock_clamp", *printed["v12_mag_dock_clamp"], "print", step=4, pos=(px, 0, 0), explode=-22, slot=i)

    # Step 5: 6 颗立式 MG90S 舵机
    for i in range(N):
        fx = finger_x(i)
        add_part(f"servo_{i}", "servo", M.servo(0), "立式 MG90S 金属齿舵机", "从左侧插入 45° 拱顶立柱，2×M2×8 螺丝锁紧，先通电归零再装摇臂！", "#2563a6", "buy", step=5, pos=(fx, 0, 0), explode=26, slot=i)

    # Step 6: 真实白色 MG90S 舵盘 + 隐形压指 + 2×M2 螺丝 + 硅胶触头
    for i in range(N):
        fx = finger_x(i)
        pivot = (fx, SHAFT_Y, SHAFT_Z)
        add_part(f"horn_{i}", "servo_horn", M.servo_horn(), "MG90S 原装白色单臂舵盘", "套入舵机铜花键，与压指背面紧密贴合。", "#f5f7f8", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"finger_{i}", "v12_press_finger", *printed["v12_press_finger"], "print", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"fscrew_{i}", "finger_screws", M.finger_screws(), "M2 压指锁紧螺丝 (×2)", "M2×3 锁中心花键轴，M2×6 穿过长槽锁紧白色舵盘。", "#b8c2c8", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")
        add_part(f"pad_{i}", "pad", M.pad(), "柔性硅胶触头", "贴在压指末端，柔性接触电源键。", "#263238", "buy", step=6, pos=pivot, explode=26, slot=i, kind="finger")

    # Step 7: 合盖与后脊外罩 + 10 颗 M3 外部锁紧螺丝
    add_part("spine", "v12_spine_cover", *printed["v12_spine_cover"], "cover", step=7, explode=66)
    add_part("cscrews", "case_screws", M.case_screws(N), "M3 不锈钢合盖/背板螺丝 (×10)", "底部 6×M3×12 锁合底座与槽座，背部 4×M3×10 锁紧后脊外罩。", "#cfd8dc", "buy", step=7, explode=-50)

    # Step 8: 放入 6 台华为随行 WiFi 3 Pro (正面带黑灯条朝左！)
    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro (实拍标定 1:1)", "100.12×58.34×18.28mm；正面朝左垂直落入，底部偏心磁吸自动吸合。", "#3e5573", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆方向标识)", "插入时务必让此黑色指示灯条朝左 (-X)，偏心磁吸与电源键自然对准。", "#14181c", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键 (偏心 -3.00mm)", "距后端 22.5mm、距正面 6.14mm，与压指中心误差 < 0.2mm。", "#f0c43e", "device", step=8, pos=(c, CLR, 0), explode=80, slot=i, kind="device")

    steps_info = [
        {"step": 1, "title": "Step 1 · 炭灰底座准备", "desc": "在底座底面 4 个凹槽贴入防滑硅胶脚垫；确认 6 处底部 M3 杯头沉孔无打印毛刺。"},
        {"step": 2, "title": "Step 2 · 底座电控与 OLED 安装", "desc": "用 M2×5 螺丝将 ESP32、DS3231、PCA9685、6 路 MOS 板固定在底座立柱上；前倾窗装入 0.96\" OLED、实体键与 6 颗 WS2812B 灯珠，接好 I2C 与电源线。"},
        {"step": 3, "title": "Step 3 · 槽座热熔螺母与微动开关", "desc": "用电烙铁在槽座底部 6 孔及后脊立柱 4 孔压入 M3×5×4.5 热熔螺母；槽底双耳装入 6 颗 KW11-3Z 滚轮微动开关，每颗用 2×M2×10 穿透锁紧。"},
        {"step": 4, "title": "Step 4 · 偏心磁吸 Type-C 底座组装", "desc": "将 6 根磁吸 Type-C 线头塞入槽底偏心 (-3.32mm) 下沉井，盖上磁吸压座，每槽拧紧 2 颗 M2×8 螺丝，线缆穿入底座接至 6 路 MOS 输出。"},
        {"step": 5, "title": "Step 5 · 立式 MG90S 舵机装机与归零", "desc": "将 6 颗 MG90S 从左侧插入 45° 拱顶立柱，每颗拧紧 2×M2×8 螺丝；舵机线穿孔接入 PCA9685 CH0–CH5。先通电执行归零，再装下一歩摇臂！"},
        {"step": 6, "title": "Step 6 · 白色舵盘与隐形压指锁紧", "desc": "将原装白色单臂舵盘竖直向上套入铜花键，贴合隐形压指，用 M2×3 锁紧花键轴、M2×6 穿过长槽锁紧舵盘，末端贴硅胶触头。"},
        {"step": 7, "title": "Step 7 · 整机合盖与锁紧外罩", "desc": "槽座对准子口扣合到底座上，底面拧紧 6 颗 M3×12 杯头螺丝；扣上一体化后脊外罩，背部拧紧 4 颗 M3×10 螺丝。"},
        {"step": 8, "title": "Step 8 · 放入 6 台随行 WiFi 3 Pro", "desc": "给每台机身底部插上常驻磁吸头，保持「正面黑色灯条朝左、电源键朝上靠后」垂直落入，磁吸自动吸合即完成全部装机！"},
    ]

    meta = dict(
        version="1.2-CALIBRATED",
        title="WifiRack v1.2 · 实拍偏心标定 (±0.3mm) 可 3D 打印工作站",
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
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v12_calibrated.step"))
    print(f"\nExported v1.2 Calibrated: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {SPINE_H + FLOOR_T + BASE_H + 3.5:.1f} mm")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
