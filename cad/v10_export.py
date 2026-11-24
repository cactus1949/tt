"""WifiRack v1.0 导出脚本：生成 STEP/STL 打印件、总装 STEP 与 3D 观察台数据 (viewer/data.js)。"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v10_model as M
from v10_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v10-workstation"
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
    geoms, parts, assembly = {}, [], []

    print("Building v1.0 parts...")
    printed = {
        "v10_base_6slot": (
            M.base(),
            "一体化炭灰电控底座",
            "228×162 mm 单片打印，前倾 0.96\" OLED 面板 + 6 颗对齐状态灯孔 + 背部集中 I/O 与散热格栅。",
            "#272d32",
        ),
        "v10_waist_trim": (
            M.waist_trim(),
            "悬浮腰线装饰环",
            "底座与槽座之间的内收深色过渡线，增强工业仪器层次感。",
            "#181c20",
        ),
        "v10_tray_6slot": (
            M.tray(),
            "一体化 6 槽座与舵机架",
            "单边 0.8 mm 丝滑间隙 + 顶部 45° 喇叭口导向倒角 + 槽底磁吸 Type-C 口袋 + 隐藏式舵机立柱。",
            "#dde2e5",
        ),
        "v10_spine_cover": (
            M.spine_cover(),
            "一体化极简后脊外罩",
            "完全隐藏 6 颗 MG90S 与待机压指，消除烟囱式突兀感；仅按压时压指从前壁窄缝探出。",
            "#e8ecef",
        ),
        "v10_mag_dock_clamp": (
            M.mag_dock_clamp(),
            "槽底磁吸 Type-C 固定压座 (×6)",
            "从槽底下方锁紧磁吸线头与走线，实现一放即充、直拔不伤接口。",
            "#c9975b",
        ),
        "v10_press_finger": (
            M.press_finger(),
            "隐形短压指 (×6)",
            "绕 X 轴在 Y-Z 平面摆动；带 4–14 mm 通用舵盘长槽，待机缩回后脊内部 100% 隐藏。",
            "#3c7594",
        ),
    }

    for key, (shape, name, *_rest) in printed.items():
        assert shape.is_valid, f"Invalid geometry: {key}"
        bb = shape.bounding_box()
        print(f"  [OK] {key:20s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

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
        if kind == "finger":
            placed = Pos(*pos) * Rot(REST_DEG, 0, 0) * shape
        else:
            placed = Pos(*pos) * shape
        assembly.append(placed)

    # 主结构件
    add_part("base", "v10_base_6slot", *printed["v10_base_6slot"], "print", explode=-48)
    add_part("waist", "v10_waist_trim", *printed["v10_waist_trim"], "print", explode=-24)
    add_part("tray", "v10_tray_6slot", *printed["v10_tray_6slot"], "print", explode=0)
    add_part("spine", "v10_spine_cover", *printed["v10_spine_cover"], "cover", explode=62)

    # 前面板 OLED & 按键 & 硅胶脚垫
    add_part(
        "oled",
        "oled_module",
        M.oled_module(),
        "0.96 寸 I2C OLED 屏",
        "实时显示 DS3231 时钟、下次定时开机倒计时、6 槽在线/充电状态与母线电压。",
        "#0f171e",
        "elec",
        explode=-48,
        kind="oled",
    )
    add_part(
        "ui_btn",
        "ui_button",
        M.ui_button(),
        "前面板多功能实体键",
        "短按切换屏幕页面，长按一键触发全部槽位智能闭环开机。",
        "#d97736",
        "buy",
        explode=-48,
    )
    for fi, (fx, fy) in enumerate(M.feet_xy()):
        add_part(
            f"foot_{fi}",
            "foot",
            M.foot(),
            "防滑硅胶脚垫",
            "底部嵌入式防滑垫，确保单手插拔稳如磐石。",
            "#1b2024",
            "buy",
            pos=(fx, fy, 0),
            explode=-54,
        )

    # 6 个槽位零件
    for i in range(N):
        c = slot_cx(i)
        add_part(
            f"clamp_{i}",
            "v10_mag_dock_clamp",
            *printed["v10_mag_dock_clamp"],
            "print",
            pos=(c, 0, 0),
            explode=-22,
            slot=i,
        )
        add_part(
            f"mag_{i}",
            "mag_plug",
            M.mag_plug(0),
            "底部磁吸 Type-C 线头",
            "盲插自动吸合，直上直下取放零接口应力。",
            "#d4af37",
            "buy",
            pos=(c, 0, 0),
            explode=-22,
            slot=i,
        )
        add_part(
            f"sw_{i}",
            "microswitch",
            M.microswitch(0),
            "滚轮微动开关",
            "硬件在位检测，落座即触发自动补电与状态更新。",
            "#37474f",
            "buy",
            pos=(c, 0, 0),
            explode=-22,
            slot=i,
        )
        add_part(
            f"servo_{i}",
            "servo",
            M.servo(0),
            "隐藏式 MG90S 金属齿舵机",
            "全部隐藏在统一后脊内，由 PCA9685 独立驱动，上电防抖。",
            "#2563a6",
            "buy",
            pos=(c, 0, 0),
            explode=24,
            slot=i,
        )
        pivot = (c, SHAFT_Y, SHAFT_Z)
        add_part(
            f"finger_{i}",
            "v10_press_finger",
            *printed["v10_press_finger"],
            "print",
            pos=pivot,
            explode=24,
            slot=i,
            kind="finger",
        )
        add_part(
            f"pad_{i}",
            "pad",
            M.pad(),
            "柔性硅胶触头",
            "按压电源键时的柔性缓冲垫，保护按键微动。",
            "#263238",
            "buy",
            pos=pivot,
            explode=24,
            slot=i,
            kind="finger",
        )
        add_part(
            f"device_{i}",
            "device",
            M.device(),
            "华为随行 WiFi 3 Pro (含常驻磁吸头)",
            "100 × 58.2 × 18.47 mm，底部磁吸直落，垂直无遮挡取放。",
            "#3d4d56",
            "device",
            pos=(c, CLR, 0),
            explode=76,
            slot=i,
            kind="device",
        )
        add_part(
            f"btn_{i}",
            "btn",
            M.device_button(),
            "设备电源键",
            "距后端 23 mm；ESP32 扫描 SSID 闭环判定后精准短按/长按。",
            "#f0c43e",
            "device",
            pos=(c, CLR, 0),
            explode=76,
            slot=i,
            kind="device",
        )

    # 底座内电路板
    for key, (shape, color, name, desc) in M.boards().items():
        add_part(key, key, shape, name, desc, color, "elec", explode=-48)

    meta = dict(
        version="1.0",
        title="WifiRack v1.0 · 极简一体化 6 槽定时唤醒工作站",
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
        oled_pos=[OLED_CX, -13.0, -18.8],
        pivots=[[slot_cx(i), SHAFT_Y, SHAFT_Z] for i in range(N)],
        rest_deg=REST_DEG,
        press_deg=PRESS_DEG,
        pivot_axis="x",
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v10.step"))

    manifest = dict(
        version="1.0",
        name="WifiRack v1.0 Monolithic 6-Slot Workstation",
        dimensions_mm=dict(
            width=W,
            depth=Y_BACK - Y_FRONT,
            height=SPINE_H + FLOOR_T + BASE_H + 3.5,
            fits_256mm_bed=True,
        ),
        key_upgrades=[
            "一体式 6 槽无接缝机箱 (228×162×149.5 mm)，256mm 打印床一次成型",
            "取消突兀烟囱罩，改为一体化极简后脊，6 颗舵机与待机压指 100% 隐藏",
            "绕 X 轴后置隐形压指，上方零悬挑遮挡，支持 100% 垂直自由取放",
            "槽底升级为磁吸 Type-C 盲插底座 + 顶部 45° 喇叭口导向倒角",
            "前倾控制面板集成 0.96 寸 OLED 屏 + 多功能实体键 + 6 颗对齐状态灯",
            "底座内置 DS3231 RTC + ESP32 SSID 扫描闭环 + PCA9685 防抖 + 6 路 MOS 充电",
        ],
    )
    (OUT / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"\nExported v1.0: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"Dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {SPINE_H + FLOOR_T + BASE_H + 3.5:.1f} mm")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
