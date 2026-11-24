import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, export_step, export_stl

import model as M
from params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v05-prototype"
VIEWER = ROOT.parent / "viewer"


def mesh_data(shape, tolerance=0.08):
    verts, tris = shape.tessellate(tolerance, 0.4)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {"pos": base64.b64encode(pos.tobytes()).decode(), "idx": base64.b64encode(idx.tobytes()).decode()}


def export():
    OUT.mkdir(exist_ok=True)
    geoms, parts, assembly = {}, [], []
    printed = {
        "main_tray_2slot": (M.tray(2, True), "两槽主机槽体", "PETG 试制件；舵机耳片固定在槽体支架，孔径及螺丝按实物标定。", "#d9dfe1"),
        "main_base_2slot": (M.base(2, True), "两槽主机电控底座", "左侧为控制仓，底部预留连接板螺丝及定位销孔；电路板固定孔仍需核对实物。", "#30383d"),
        "main_cover_2slot": (M.cover(2, True), "主机可拆外壳", "侧罩遮住收起的短压头，后方盖住舵机走线；后侧螺丝拆卸。取出设备后才能安全维护机构。", "#d9dfe1"),
        "extension_tray_1slot": (M.tray(1), "单槽扩展槽体", "每个扩展槽自带独立舵机支架；不依赖跨槽传动。", "#d9dfe1"),
        "extension_base_1slot": (M.base(1), "单槽扩展底座", "独立充电开关占位；侧面线束口和底部拼接接口。扩展须断电操作。", "#30383d"),
        "extension_cover_1slot": (M.cover(1), "单槽可拆外壳", "可单独拆卸维护；机构收起时留在侧罩内，只有按压时短头伸出。", "#d9dfe1"),
        "slot_holder": (M.slot_module(), "可换槽底接口座", "与压盖一起捕获带肩部的线缆胶壳；目前肩部和颈部是假定尺寸，必须锁定线材复测，不能用于无肩部接头。接口插深、开关触发及抗拔力需试制。", "#efbe79"),
        "usb_retaining_cap": (M.usb_cap(), "USB 肩部压盖", "用槽底四孔固定叠层；压盖捕获假定胶壳肩部，装配前需核对实际线材，不能靠紧夹金属插头承受插拔力。", "#89989f"),
        "harness_clip": (M.wire_clip(), "线束固定夹", "底部两孔固定，凹槽配扎带减轻线缆拉力；线束直径、护口和接插件还需选型。", "#89989f"),
        "short_press_head": (M.press_head(), "短按压头", "短头配硅胶垫与可调止挡；仍需匹配采购舵盘的孔距和紧固件，单槽标定按压力、回程和止挡位置。", "#c78f5a"),
    }
    for key, (shape, *_rest) in printed.items():
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))
    export_step(M.join_plate(), str(OUT / "metal_join_plate_template.step"))

    def part(pid, key, shape, name, desc, color, group, pos=(0, 0, 0), explode=0, slot=None, kind=None, module=0):
        if key not in geoms:
            geoms[key] = mesh_data(shape)
        parts.append(dict(id=pid, geom=key, name=name, desc=desc, color=color, group=group,
                          pos=list(pos), explode=explode, slot=slot, kind=kind, module=module))
        if kind == "head":
            from build123d import Rot
            placed = Pos(*pos) * Rot(0, REST_DEG, 0) * shape
        else:
            placed = Pos(*pos) * shape
        assembly.append(placed)

    modules = [dict(id="main", x=0, width=MAIN_W, minSlots=2, label="两槽主机")]
    for i in range(2, N):
        modules.append(dict(id=f"ext{i}", x=MAIN_W + (i - 2) * PITCH, width=PITCH, minSlots=i + 1, label="单槽扩展"))
    for index, module in enumerate(modules):
        prefix = "main" if index == 0 else "extension"
        suffix = "2slot" if index == 0 else "1slot"
        for role, dz, group in (("tray", 0, "print"), ("base", -45, "print"), ("cover", 65, "cover")):
            key = f"{prefix}_{role}_{suffix}"
            shape, name, desc, color = printed[key]
            part(f"{role}_{index}", key, shape, name, desc, color, group,
                 pos=(module["x"], 0, 0), explode=dz, module=index)
        for foot_index, (fx, fy) in enumerate(M.feet_xy(2 if index == 0 else 1, index == 0)):
            part(f"foot_{index}_{foot_index}", "foot", M.foot(), "硅胶脚垫占位",
                 "统一落桌平面，拼接板下方留 3 mm；胶层、承重和桌面防滑需试制确认。",
                 "#283035", "buy", pos=(module["x"] + fx, fy, 0), explode=-45, module=index)
        part(f"clip_{index}", "harness_clip", printed["harness_clip"][0], *printed["harness_clip"][1:], "print",
             pos=(module["x"] + 7, 87, 0), explode=-45, module=index)
        if index:
            x = module["x"]
            for y in (12, 122):
                part(f"join_{index}_{y}", "join_plate", M.join_plate(), "金属拼接板模板",
                     "两颗 M3 螺丝配捕获螺母从底部连接相邻模块；板材尺寸和强度尚需实物验证。不是寿命已验证的打印连接件。",
                     "#708898", "buy", pos=(x, y, 0), explode=-45, module=index)
            for y in (8, 128):
                part(f"pin_{index}_{y}", "locating_pin", M.locating_pin(), "拼接定位销占位",
                     "Ø3 金属销跨接两侧孔，定位而不承诺仅靠销承载；实际孔配合需试打印。",
                     "#c1c9cd", "buy", pos=(x, y, 0), explode=-45, module=index)

    for i in range(N):
        c, module = slot_cx(i), 0 if i < 2 else i - 1
        part(f"holder{i}", "slot_holder", printed["slot_holder"][0], *printed["slot_holder"][1:], "print",
             pos=(c, 0, 0), explode=-20, slot=i, module=module)
        part(f"cap{i}", "usb_retaining_cap", printed["usb_retaining_cap"][0], *printed["usb_retaining_cap"][1:], "print",
             pos=(c, 0, 0), explode=-10, slot=i, module=module)
        part(f"stop{i}", "stop_screw", M.stop_screw(0), "M3 可调止挡螺钉占位",
             "M3×16 平端紧定螺钉几何占位；顶面名义 Z=60.77 mm，需按实测按键调节并锁定，不能让舵机持续顶住止挡。",
             "#b4bdc1", "buy", pos=(c, 0, 0), slot=i, module=module)
        part(f"stopnut{i}", "stop_nut", M.stop_nut(0), "止挡捕获螺母占位",
             "前侧开口装入 M3 六角螺母，打印间隙及防松方式需试制；调整时必须先断电取出设备。",
             "#b4bdc1", "buy", pos=(c, 0, 0), slot=i, module=module)
        pivot = (c + SHAFT_DX, SHAFT_Y, SHAFT_Z)
        part(f"head{i}", "short_press_head", printed["short_press_head"][0], *printed["short_press_head"][1:], "print",
             pos=pivot, explode=20, slot=i, kind="head", module=module)
        part(f"pad{i}", "pad", M.pad(), "硅胶接触垫", "图中弹性压缩仅为近似示意；垫片厚度和最大按压力需标定。",
             "#263238", "buy", pos=pivot, explode=20, slot=i, kind="head", module=module)
        part(f"horn{i}", "horn", M.horn(), "随舵机舵盘占位", "输出轴及孔距需按采购舵机确认，不直接打印花键替代舵盘。",
             "#fafafa", "buy", pos=pivot, explode=20, slot=i, kind="head", module=module)
        part(f"servo{i}", "servo", M.direct_servo(0), "每槽独立隐藏舵机", "MG90S 级微型金属齿舵机包络占位；品牌、行程、回程及连续循环寿命未验证。",
             "#26629a", "buy", pos=(c, 0, 0), explode=20, slot=i, module=module)
        part(f"plug{i}", "plug", M.plug(0), "Type-C 公头占位", "以购买线材实测建模；取放时接口必须避免受偏力。",
             "#cbd5df", "buy", pos=(c, 0, 0), explode=-20, slot=i, module=module)
        part(f"plugom{i}", "plugom", M.plug_overmold(0), "充电线胶壳与短线占位", "线缆固定和防拉脱未完成实物验证。",
             "#263238", "buy", pos=(c, 0, 0), explode=-20, slot=i, module=module)
        part(f"switch{i}", "switch", M.microswitch(0), "在位检测开关占位", "滚轮为压下状态示意；检测到设备不能证明 USB 已正确插入。",
             "#37474f", "buy", pos=(c, 0, 0), explode=-20, slot=i, module=module)
        part(f"device{i}", "device", M.device(), "随身 Wi-Fi 实测尺寸包络", "100 × 58.2 × 18.47 mm；Type-C 向下、电源键朝后。圆角及按键突出量需继续复测。",
             "#455a64", "device", pos=(c, CLR, 0), explode=70, slot=i, kind="device", module=module)
        part(f"btn{i}", "btn", M.device_button(), "设备电源键占位", "按键位置与突出量为待标定参数，不使用 RESET 时间作为电源键时间。",
             "#e9c53d", "device", pos=(c, CLR, 0), explode=70, slot=i, kind="device", module=module)
        part(f"charge_board{i}", "charge_board", M.charging_board(0), "单槽充电开关板占位", "形状与孔距尚未选型；电源线与信号线分开，不能按此占位直接采购或接电。",
             "#634878", "elec", pos=(c, 0, 0), explode=-45, slot=i, module=module)
    for key, (shape, color, name, desc) in M.boards().items():
        part(key, key, shape, name, desc, color, "elec", explode=-45)

    meta = dict(version="0.5", W=W, Y0=Y_FRONT, Y1=Y_BACK, H=COVER_H, base_z0=-FLOOR_T - BASE_H, ground_z=-54,
                n=N, main_n=MAIN_N, main_w=MAIN_W, cell_w=PITCH, modules=modules,
                slot_cx=[slot_cx(i) for i in range(N)], led_z=-36, led_y=Y_FRONT - 0.3, pitch=PITCH,
                pivots=[[slot_cx(i) + SHAFT_DX, SHAFT_Y, SHAFT_Z] for i in range(N)],
                rest_deg=REST_DEG, press_deg=PRESS_DEG, button_z=BTN_Z, pad_x=PAD_X, pad_top=PAD_TOP, pad_t=PAD_T)
    (VIEWER / "data.js").write_text("window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n", encoding="utf-8")
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_prototype.step"))
    export_step(Compound(children=[shape for shape, p in zip(assembly, parts) if p["module"] == 0]), str(OUT / "assembly_2slot_prototype.step"))
    manifest = dict(version="0.5", status="ENGINEERING_PROTOTYPE_UNVALIDATED", materials=dict(housing="PETG prototype", head="PETG prototype", join_plate="metal template", locating_pin="metal", contact_pad="silicone", feet="silicone adhesive feet"),
                    printed=[dict(file=key + ".stl", quantity_main_2slot=1 if key.startswith("main_") or key == "harness_clip" else 2 if key in ("slot_holder", "short_press_head", "usb_retaining_cap") else 0,
                                  quantity_per_extension=1 if key.startswith("extension_") or key in ("slot_holder", "short_press_head", "usb_retaining_cap", "harness_clip") else 0) for key in printed],
                    implemented=["Unified rear cabin, low control lid and open front lip", "USB shoulder cap with stacked mounting holes; assumed shouldered cable only", "M3 adjustable hard-stop geometry, nominal screw top Z=60.77 mm", "Common silicone foot plane Z=-54 mm; join plates above ground", "Harness saddle and mounting posts; front cover support seats"],
                    pending=["Purchase cable with matching shoulder; neck 4.2 x 10 mm and shoulder 6.5 x 12 mm are assumptions, not measured cable dimensions", "USB insertion depth, connector side loads and pullout force", "Power-key protrusion, force, stop setting, safe servo angle and stop lock; no force or stall validation", "Matched servo horn fasteners, return/jam/cycle tests", "Purchased electronics, real board holes, connector strain relief, wire diameter and power budget", "Printer fits, thread method and screw lengths; cover stiffness and support tests", "Single-slot print trials and charged-device thermal tests"],
                    service_sequence=["Disconnect adapter and external USB; wait for all motion to stop", "Remove Wi-Fi devices; undo two rear cover screws and lift cover vertically", "Service servo/horn; adjust and lock stop only with power disconnected", "For USB service: disconnect harness, remove the affected tray/base screws, support tray before removing base, then undo four holder screws", "Install shouldered cable through cap, seat shoulder, then fasten cap/holder stack; check insertion depth before powering", "Install feet and harness saddle; assemble metal join plates only with power off; do not hot-plug extensions"],
                    dimensions_mm=dict(main_nominal_width=MAIN_W, nominal_width_6slot=W, nominal_depth=Y_BACK - Y_FRONT, nominal_height_with_feet=COVER_H + 54),
                    printable_release=False, hardware_fasteners_not_fully_modelled=True)
    (OUT / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Prototype: {len(parts)} parts / {len(geoms)} meshes; main {MAIN_W:g} mm, six-slot {W:g} mm, depth {Y_BACK - Y_FRONT:g} mm")
    print(f"Written to {OUT}")


if __name__ == "__main__":
    export()
