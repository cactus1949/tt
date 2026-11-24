"""WifiRack v1.1 生产级可 3D 打印导出脚本：
同时导出：
1. 完整 6 槽一体式整机 STL/STEP + 总装 STEP (cad/out-v11-print-ready/)
2. 单槽快速试打验证件 (N=1，约 1.5 小时打印，先测磁吸头/舵机/微动/设备配合)
3. 更新 3D 观察台数据 (viewer/data.js)
"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v11_model as M
from v11_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v11-print-ready"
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

    print("Building v1.1 Print-Ready DFM 6-slot parts...")
    printed = {
        "v11_base_6slot": (
            M.base(N),
            "一体化炭灰电控底座 (Print-Ready)",
            "236×164 mm 单片无支撑打印；含 6×M3 沉头合盖孔、ESP32/PCA9685/DS3231/MOS 真实立柱、28° 前倾 OLED 窗与 6 颗状态灯孔。",
            "#272d32",
        ),
        "v11_tray_6slot": (
            M.tray(N),
            "一体化 6 槽座与无支撑舵机架 (Print-Ready)",
            "含向下定位子口、6×M3 热熔螺母孔、3mm 磁吸头下沉井、KW11-3Z 真实 9.5mm 双耳微动座、45° 拱顶立式 MG90S 舵机架与后脊 4×M3 锁紧立柱。",
            "#dde2e5",
        ),
        "v11_spine_cover": (
            M.spine_cover(N),
            "一体化极简后脊外罩 (Print-Ready)",
            "顶面朝下倒扣零支撑打印；4 颗 M3 沉头螺丝锁入 tray 后脊立柱，完全隐藏 6 颗舵机与待机压指。",
            "#e8ecef",
        ),
        "v11_mag_dock_clamp": (
            M.mag_dock_clamp(),
            "磁吸 Type-C 底部压座 (×6)",
            "2 颗 M2 螺丝锁入槽底下方，紧固磁吸线头，实现一放即充、直拔零应力。",
            "#c9975b",
        ),
        "v11_press_finger": (
            M.press_finger(),
            "隐形短压指 (×6)",
            "侧面平放打印保证抗弯强度；带 4–14 mm 通用 M2 舵盘长槽，待机 100% 缩回后脊内。",
            "#3c7594",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid, f"Invalid solid: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:22s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    # 同时导出 N=1 单槽快速试打验证件 (与 6 槽完全同源参数！)
    print("\nBuilding v1.1 Single-Slot Test-Print Kit (N=1)...")
    for key, shape in (
        ("test_1slot_base", M.base(1)),
        ("test_1slot_tray", M.tray(1)),
        ("test_1slot_spine_cover", M.spine_cover(1)),
        ("test_1slot_mag_clamp", printed["v11_mag_dock_clamp"][0]),
        ("test_1slot_press_finger", printed["v11_press_finger"][0]),
    ):
        assert shape.is_valid, f"Invalid 1-slot solid: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT_TRIAL / f"{key}.stl"))
        export_step(shape, str(OUT_TRIAL / f"{key}.step"))

    def add_part(pid, key, shape, name, desc, color, group, pos=(0, 0, 0), explode=0, slot=None, kind=None):
        if key not in geoms:
            geoms[key] = mesh_data(shape)
        parts.append(
            dict(
                id=pid,
                geom=key,
                name=name,
                desc=desc,
                color=color,
                group=group,
                pos=list(pos),
                explode=explode,
                slot=slot,
                kind=kind,
            )
        )
        placed = Pos(*pos) * Rot(REST_DEG, 0, 0) * shape if kind == "finger" else Pos(*pos) * shape
        assembly.append(placed)

    add_part("base", "v11_base_6slot", *printed["v11_base_6slot"], "print", explode=-48)
    add_part("tray", "v11_tray_6slot", *printed["v11_tray_6slot"], "print", explode=0)
    add_part("spine", "v11_spine_cover", *printed["v11_spine_cover"], "cover", explode=64)

    add_part(
        "oled",
        "oled_module",
        M.oled_module(N),
        "0.96 寸 I2C OLED 屏",
        "28° 前倾嵌入面板，实时显示 DS3231 时钟、下次定时开机与 6 槽状态。",
        "#0f171e",
        "elec",
        explode=-48,
        kind="oled",
    )
    add_part(
        "ui_btn",
        "ui_button",
        M.ui_button(N),
        "前面板多功能实体键",
        "短按切换 OLED 页面，长按 2 秒一键全槽智能闭环开机。",
        "#d97736",
        "buy",
        explode=-48,
    )
    for fi, (fx, fy) in enumerate(M.feet_xy(N)):
        add_part(
            f"foot_{fi}",
            "foot",
            M.foot(),
            "嵌入式防滑硅胶脚垫",
            "底面凹槽粘贴，单手取放稳固防滑。",
            "#1b2024",
            "buy",
            pos=(fx, fy, 0),
            explode=-54,
        )

    for i in range(N):
        c = slot_cx(i)
        add_part(f"clamp_{i}", "v11_mag_dock_clamp", *printed["v11_mag_dock_clamp"], "print", pos=(c, 0, 0), explode=-22, slot=i)
        add_part(f"mag_{i}", "mag_plug", M.mag_plug(0), "底部磁吸 Type-C 线头", "位于 3mm 下沉井底部，与机身 2.8mm 磁吸头自动吸合。", "#d4af37", "buy", pos=(c, 0, 0), explode=-22, slot=i)
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z 滚轮微动开关", "2×M2 螺丝按 9.5mm 实测孔距锁入槽底双耳。", "#37474f", "buy", pos=(c, 0, 0), explode=-22, slot=i)
        add_part(f"servo_{i}", "servo", M.servo(0), "立式 MG90S 金属齿舵机", "立式装入 45° 自支撑立柱，2×M2 锁紧，零干涉、零遮挡。", "#2563a6", "buy", pos=(c, 0, 0), explode=24, slot=i)
        pivot = (c, SHAFT_Y, SHAFT_Z)
        add_part(f"finger_{i}", "v11_press_finger", *printed["v11_press_finger"], "print", pos=pivot, explode=24, slot=i, kind="finger")
        add_part(f"pad_{i}", "pad", M.pad(), "柔性硅胶触头", "柔性贴合华为电源键，防划伤防堵转。", "#263238", "buy", pos=pivot, explode=24, slot=i, kind="finger")
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro (鹅卵石实测包络)", "100×58.2×18.47mm，含四角 R11 + 边缘 R4.5 倒角与底部 2.8mm 常驻磁吸头。", "#3d4d56", "device", pos=(c, CLR, 0), explode=78, slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键", "距后端 23mm，ESP32 扫 SSID 闭环后精准按压。", "#f0c43e", "device", pos=(c, CLR, 0), explode=78, slot=i, kind="device")

    for key, (shape, color, name, desc) in M.boards(N).items():
        add_part(key, key, shape, name, desc, color, "elec", explode=-48)

    meta = dict(
        version="1.1-DFM",
        title="WifiRack v1.1 · 生产级可 3D 打印 6 槽定时唤醒工作站",
        W=W,
        Y0=Y_FRONT,
        Y1=Y_BACK,
        H=SPINE_H,
        base_z0=-FLOOR_T - BASE_H,
        ground_z=-FLOOR_T - BASE_H - 3.5,
        n=N,
        pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=-FLOOR_T - BASE_H + 6.5,
        led_y=Y_FRONT - 0.2,
        oled_pos=[W * 0.5 - 14.0, -13.0, -18.8],
        pivots=[[slot_cx(i), SHAFT_Y, SHAFT_Z] for i in range(N)],
        rest_deg=REST_DEG,
        press_deg=PRESS_DEG,
        pivot_axis="x",
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v11_dfm.step"))
    print(f"\nExported v1.1 Print-Ready: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {SPINE_H + FLOOR_T + BASE_H + 3.5:.1f} mm")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
