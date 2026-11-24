"""WifiRack v4.2 量产定型版导出与严苛全项工程校验脚本 (含 6 槽整机 + 1 槽快速验证件)。"""

import base64
import json
import math
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v40_model as M
from v40_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v40-final"
OUT_1SLOT = OUT / "single-slot-test-print"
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
    OUT_1SLOT.mkdir(exist_ok=True)
    geoms, parts, assembly = {}, [], []

    print("Building & running STRICT v4.2 production engineering checks...")
    side_bay = M.side_bay_shell()
    side_door = M.side_door()
    mos_bridge = M.mos_bridge()
    slots = M.slots_body()
    rail = M.servo_rail()
    front_p = M.front_panel()
    back_p = M.back_cover()
    bot_p = M.bottom_fan_plate()
    fan0 = M.fan_4010(FAN_XS[0])
    fan1 = M.fan_4010(FAN_XS[1])
    mag_clip = M.mag_clip()
    plunger = M.plunger()
    ppad = M.plunger_pad()
    pspring = M.plunger_spring()
    cam = M.eccentric_cam()
    horn = M.cam_horn()

    # ======================== 1. 结构件零干涉 + 纯平底面校验 ========================
    assert abs(slots.bounding_box().min.Z) < 0.01, "slots_body bottom not flat!"
    assert abs(side_bay.bounding_box().min.Z) < 0.01, "side_bay bottom not flat!"
    for label, a, b in (
        ("side_bay ∩ slots", side_bay, slots),
        ("side_door ∩ side_bay", side_door, side_bay),
        ("mos_bridge ∩ side_bay", mos_bridge, side_bay),
        ("mos_bridge ∩ side_door", mos_bridge, side_door),
        ("front_panel ∩ slots", front_p, slots),
        ("front_panel ∩ side_bay", front_p, side_bay),
        ("back_cover ∩ slots", back_p, slots),
        ("back_cover ∩ side_bay", back_p, side_bay),
        ("servo_rail ∩ slots", rail, slots),
        ("servo_rail ∩ back_cover", rail, back_p),
        ("bottom_plate ∩ slots", bot_p, slots),
        ("bottom_plate ∩ side_bay", bot_p, side_bay),
        ("fan0 ∩ bottom_plate", fan0, bot_p),
        ("fan1 ∩ bottom_plate", fan1, bot_p),
        ("fan_screws ∩ slots", M.fan_screws_all(), slots),
    ):
        v = overlap_vol(a, b)
        assert v < 0.05, f"COLLISION: {label} = {v:.4f} mm³"

    # ======================== 2. 6 槽微动(含底板真实卡座)、舵机、全角度旋转凸轮(0..180°)校验 ========================
    for i in range(N):
        c, bx, px = slot_cx(i), btn_x(i), plug_x(i)
        sw = M.microswitch(c)
        assert overlap_vol(fan0, sw) < 0.05, f"fan0 hits microswitch {i}!"
        assert overlap_vol(fan1, sw) < 0.05, f"fan1 hits microswitch {i}!"
        assert overlap_vol(sw, bot_p) < 0.05, f"microswitch {i} hits bottom cradle: {overlap_vol(sw, bot_p):.3f}!"
        assert overlap_vol(sw, slots) < 0.05, f"microswitch {i} hits slots: {overlap_vol(sw, slots):.3f}!"
        # 验证底板确有微动卡座实体支撑 (杜绝悬空!)
        cradle_probe = M.B(c - 5.2, c + 5.2, SW_Y - 10.0, SW_Y + 10.0, -13.4, -2.0)
        assert overlap_vol(cradle_probe, bot_p) > 600.0, f"microswitch {i} has NO mounting cradle on bottom_plate!"

        sv = M.rear_servo(bx)
        assert overlap_vol(sv, slots) < 0.05, f"servo_{i} hits slots: {overlap_vol(sv, slots):.3f}!"
        assert overlap_vol(sv, rail) < 0.05, f"servo_{i} hits servo_rail: {overlap_vol(sv, rail):.3f}!"
        assert overlap_vol(sv, back_p) < 0.05, f"servo_{i} hits back_cover: {overlap_vol(sv, back_p):.3f}!"
        sv_sc = M.rear_servo_screws(bx)
        assert overlap_vol(sv_sc, slots) < 0.05, f"servo_screws_{i} hits slots: {overlap_vol(sv_sc, slots):.3f}!"
        assert overlap_vol(sv_sc, back_p) < 0.05, f"servo_screws_{i} hits back_cover: {overlap_vol(sv_sc, back_p):.3f}!"

        z_shaft_tip = SERVO_RAIL_TOP_Z - SV_BOSS_BELOW_EAR - SV_SHAFT_LEN
        sv_no_spline = sv - M.cyl_z(bx, CAM_SHAFT_Y, z_shaft_tip - 0.3, SV_SHAFT_DIA / 2.0 + 0.15, SV_SHAFT_LEN + 0.3)
        pl_w = Pos(bx, PLUNGER_IDLE_Y, BTN_Z) * plunger
        sp_w = Pos(bx, PLUNGER_IDLE_Y, BTN_Z) * pspring
        assert overlap_vol(pl_w, slots) < 0.05, f"plunger_{i} hits guide!"
        assert overlap_vol(sp_w, slots) < 0.05, f"spring_{i} hits slots!"
        assert overlap_vol(sp_w, pl_w) < 0.05, f"spring_{i} hits plunger!"

        # 校验凸轮在 0° / 60° / 106° / 150° / 180° 全角度旋转下零干涉!
        for deg in (0, 60, 106, 150, 180):
            cam_w = Pos(bx, CAM_SHAFT_Y, BTN_Z) * Rot(0, 0, -deg) * cam
            assert overlap_vol(cam_w, sv_no_spline) < 0.05, f"cam_{i}@{deg}° hits servo boss!"
            assert overlap_vol(cam_w, sv_sc) < 0.05, f"cam_{i}@{deg}° hits servo screws/nuts!"
            assert overlap_vol(cam_w, slots) < 0.05, f"cam_{i}@{deg}° hits slots!"
            assert overlap_vol(cam_w, rail) < 0.05, f"cam_{i}@{deg}° hits servo_rail!"
            assert overlap_vol(cam_w, back_p) < 0.05, f"cam_{i}@{deg}° hits back_cover!"
        horn_w = Pos(bx, CAM_SHAFT_Y, BTN_Z) * horn
        cam_w0 = Pos(bx, CAM_SHAFT_Y, BTN_Z) * cam
        assert overlap_vol(horn_w, sv_no_spline) < 0.05, f"horn_{i} hits servo boss!"
        assert overlap_vol(horn_w, cam_w0) < 0.05, f"horn_{i} hits cam recess: {overlap_vol(horn_w, cam_w0):.3f}!"
        assert overlap_vol(cam_w0, pl_w) < 0.05, f"cam_{i}@0° hits plunger!"

        # 校验 240W 90° 磁吸转接头 (20.6×11.5×6.5) + 下插 Type-C 公头线 + 压扣零干涉!
        clip_i = Pos(px, 0, 0) * mag_clip
        plug_i = M.front_mag_plug(px)
        assert overlap_vol(clip_i, slots) < 0.05, f"mag_clip_{i} hits slots: {overlap_vol(clip_i, slots):.3f}!"
        assert overlap_vol(clip_i, front_p) < 0.05, f"mag_clip_{i} hits front_panel: {overlap_vol(clip_i, front_p):.3f}!"
        assert overlap_vol(plug_i, slots) < 0.05, f"mag_plug_{i} hits slots: {overlap_vol(plug_i, slots):.3f}!"
        assert overlap_vol(plug_i, clip_i) < 0.05, f"mag_plug_{i} hits mag_clip: {overlap_vol(plug_i, clip_i):.3f}!"
        assert overlap_vol(plug_i, front_p) < 0.05, f"mag_plug_{i} hits front_panel: {overlap_vol(plug_i, front_p):.3f}!"

    # 校验凸轮梯形舵盘臂嵌槽全部 4 个角点残壁厚度 ≥ 1.5mm (杜绝破壁!)
    for hx, hy in ((6.9, 2.10), (6.9, -2.10), (3.5, 2.60), (3.5, -2.60)):
        r_pt = math.hypot(hx, hy)
        cam_deg = (CAM_ARM_DEG + math.degrees(math.atan2(hy, hx))) % 360.0
        if cam_deg <= 150:
            r_cam = CAM_R_MIN + (CAM_R_MAX - CAM_R_MIN) * (cam_deg / 150.0)
        elif cam_deg <= 230:
            r_cam = CAM_R_MIN + (CAM_R_MAX - CAM_R_MIN) * 0.5 * (1.0 + math.cos(math.pi * (cam_deg - 150.0) / 80.0))
        else:
            r_cam = CAM_R_MIN
        assert (r_cam - r_pt) >= 1.5, f"CAM WALL TOO THIN: {r_cam - r_pt:.2f} mm at ({hx},{hy}), cam_deg={cam_deg:.1f}°!"

    # ======================== 3. 左侧电控仓全套真实市售电路板 + 背板接口 + 顶面件零干涉校验 ========================
    bds = M.side_boards()
    rsw_body = M.rocker_switch_body()
    dc_body = bds["dc_inlet"][0]
    dc_pin = M.dc_inlet_pin()
    oled = M.oled_module()
    oled_sc = M.oled_screws()
    uibtn = M.ui_button_body()
    ws_pcbs = M.ws2812b_led_pcbs()
    ina_bds = M.ina3221_boards()
    ina_sp, ina_sh, ina_hd = M.ina3221_details()
    ina_all = ina_bds + ina_sp + ina_sh + ina_hd

    for lbl, a, b in (
        ("dc_inlet ∩ side_bay", dc_body, side_bay),
        ("rocker_switch ∩ side_bay", rsw_body, side_bay),
        ("rocker_switch ∩ dc_inlet", rsw_body, dc_body),
        ("oled ∩ side_bay", oled, side_bay),
        ("ui_button ∩ side_bay", uibtn, side_bay),
        ("ws2812b ∩ slots", ws_pcbs, slots),
        ("ws2812b ∩ front_panel", ws_pcbs, front_p),
        ("ina3221 ∩ side_bay", ina_all, side_bay),
        ("ina3221 ∩ side_door", ina_all, side_door),
        ("ina3221 ∩ dc_inlet", ina_all, dc_body),
        ("ina3221 ∩ rocker_switch", ina_all, rsw_body),
        ("ina3221 ∩ oled", ina_all, oled),
        ("ina3221 ∩ oled_sc", ina_all, oled_sc),
        ("ina3221 ∩ ui_button", ina_all, uibtn),
        ("ina3221 ∩ mos_bridge", ina_all, mos_bridge),
    ):
        v = overlap_vol(a, b)
        assert v < 0.05, f"SIDE BAY COLLISION: {lbl} = {v:.4f} mm³"

    pcb_list = [(k, v[0]) for k, v in bds.items() if k != "dc_inlet"]
    for idx_a in range(len(pcb_list)):
        ka, pa = pcb_list[idx_a]
        for lbl, other in (("side_bay", side_bay), ("side_door", side_door), ("mos_bridge", mos_bridge), ("dc_inlet", dc_body), ("rocker_switch", rsw_body), ("ina3221", ina_all), ("oled", oled), ("ui_button", uibtn)):
            assert overlap_vol(pa, other) < 0.05, f"PCB {ka} hits {lbl}: {overlap_vol(pa, other):.3f}!"
        for idx_b in range(idx_a + 1, len(pcb_list)):
            kb, pb = pcb_list[idx_b]
            assert overlap_vol(pa, pb) < 0.05, f"PCB {ka} ∩ {kb} = {overlap_vol(pa, pb):.3f}!"

    for dkey, dshape, *_ in M.side_board_details():
        for lbl, other in (("side_door", side_door), ("mos_bridge", mos_bridge), ("rocker_switch", rsw_body), ("dc_inlet", dc_body), ("dc_pin", dc_pin), ("ina3221", ina_all), ("oled", oled), ("ui_button", uibtn)):
            assert overlap_vol(dshape, other) < 0.05, f"detail {dkey} hits {lbl}: {overlap_vol(dshape, other):.3f}!"

    # ======================== 4. 关键人机与功能验证 (待机零刮碰 / 按压对准 / 磁吸贴合 / 防呆 / 散热通畅) ========================
    c0, bx0, px0 = slot_cx(0), btn_x(0), plug_x(0)
    dev0 = Pos(c0, CLR_Y, SLOT_FLOOR_Z) * M.device()
    dev0_front = Pos(c0, 0.0, SLOT_FLOOR_Z) * M.device()
    btn0 = Pos(c0, CLR_Y, SLOT_FLOOR_Z) * M.device_button()
    btn0_front = Pos(c0, 0.0, SLOT_FLOOR_Z) * M.device_button()
    assert overlap_vol(dev0, slots) < 0.5, f"dev0 ∩ slots = {overlap_vol(dev0, slots)}"
    assert overlap_vol(dev0_front, slots) < 0.5, f"dev0_front ∩ slots = {overlap_vol(dev0_front, slots)}"

    # 验证 0° 待机时顶针硅胶垫与机身/按键 100% 零接触 (彻底修复旧版待机压键硬伤!)
    pad_idle = Pos(bx0, PLUNGER_IDLE_Y, BTN_Z) * ppad
    assert overlap_vol(pad_idle, dev0) < 0.01, f"IDLE PAD SCRAPES DEVICE: {overlap_vol(pad_idle, dev0):.3f} mm³!"
    assert overlap_vol(pad_idle, btn0) < 0.01, f"IDLE PAD PRESSES BUTTON: {overlap_vol(pad_idle, btn0):.3f} mm³!"
    assert overlap_vol(pad_idle, btn0_front) < 0.01, f"IDLE PAD PRESSES FRONT BUTTON!"

    # 验证按下 2.4mm 行程精准命中电源键中心 (无论居中还是贴前壁!)
    pad_press = Pos(bx0, PLUNGER_IDLE_Y - PLUNGER_STROKE, BTN_Z) * ppad
    assert abs(pad_press.bounding_box().center().X - btn0.bounding_box().center().X) < 0.05
    assert abs(pad_press.bounding_box().center().Z - btn0.bounding_box().center().Z) < 0.05
    assert pad_press.bounding_box().min.Y < btn0_front.bounding_box().max.Y - 0.5

    # 验证 240W 竖弯磁吸转接头在贴前壁时精准嵌套吸合 (子头 -3.9mm 嵌套进转接头 0.9mm -> 转接头大面在 -3.0mm!)
    plug0 = M.front_mag_plug(px0)
    assert abs(plug0.bounding_box().max.Y - (dev0_front.bounding_box().min.Y + MAG_NEST_DEPTH)) < 0.05, "Magnetic plug alignment mismatch!"

    # 验证 180° 反插物理防呆必卡止!
    dev_rev = Pos(c0, CLR_Y + DEV_W, SLOT_FLOOR_Z) * Rot(0, 0, 180) * M.device()
    assert overlap_vol(dev_rev, slots) > 80.0, "Poka-yoke reverse insertion failed!"

    # 验证双侧吹风槽畅通无阻 (设备坐底时 Z+0.2mm 至少保留 >65% 有效开孔不被机身底面堵死!)
    vent_thin = M.B(c0 - 10.5, c0 + 10.5, 4.0, 36.0, SLOT_FLOOR_Z - 0.2, SLOT_FLOOR_Z) - slots
    vent_area = vent_thin.volume / 0.2
    blocked_area = overlap_vol(Pos(0, 0, 0.4) * vent_thin, dev0) / 0.2
    open_ratio = 1.0 - blocked_area / vent_area
    assert open_ratio > 0.65, f"Cooling vents blocked too much by device: open_ratio={open_ratio*100:.1f}%!"
    print(f"  [PASS] ALL v4.2 PRODUCTION CHECKS PASSED! (Vent open ratio under seated device = {open_ratio*100:.1f}%)")

    # ======================== 5. 导出 10 种全零支撑打印件 (STL + STEP) + 单槽验证件 ========================
    printed = {
        "v40_side_bay_charcoal": (
            side_bay, "左侧独立炭灰电控仓 (右壁贴床 0 支撑)",
            "100% 按 /采购 实拍器件精准建柱：XT60E-M 30A + 20A KCD1 + 6×LR7843 双层快拆 + 欣薇 ESP32 (6mm高柱反装) + PCA9685 (54×19) + 2×独立 INA3221 (3孔L型) + DS3231 (25.5×17.5) + 30.6×28.6 OLED 沉台！",
            "#272d32",
        ),
        "v40_mos_bridge": (
            mos_bridge, "前排 3×LR7843 独立快拆桥板 (平放 0 支撑)",
            "2×M2×6 锁于侧仓 18.3mm 立柱，承载槽 4–6 的 3 块 LR7843 (33×16 双孔距 8mm) 且带底部防倾托沿，拆 2 颗螺丝即可掀开维护后排！",
            "#3b4a56",
        ),
        "v40_side_door_charcoal": (
            side_door, "左侧电控仓快拆门板 (厚 4.5mm 平放 0 支撑)",
            "全周 45° 工业倒角 (C3.0/C1.5/C0.5) 彻底消除贴床圆角悬垂，圆端格栅+防象脚倒角，4×M3×8 杯头螺丝沉平不顶底。",
            "#20252a",
        ),
        "v40_slots_body_6slot": (
            slots, "右侧 6 槽纯方正主体 (纯平底面 100% 0 支撑)",
            "真 45° 放样槽口喇叭口 + 双侧圆端跑道吹风槽 + 45° 装饰 V 槽 + 落地导套斜裙 + 舵机梁落地支撑墩 + 4 根垂直锁紧立柱。",
            "#e4e8eb",
        ),
        "v40_servo_rail": (
            rail, "独立可拆 6 舵机安装横梁 (平放 100% 0 支撑)",
            "按实拍 MG90S 图纸精配 (Z=36.5mm)，12×M2 短腰槽通吃 26.5~28.3mm 孔距，3×M3×10 带 ±1.5mm 腰槽从顶部敞开锁紧！",
            "#3b4a56",
        ),
        "v40_front_panel": (
            front_p, "6 槽正面 L 型包顶快拆盖板 (前壁贴床 0 支撑)",
            "全周 45° 工业倒角 (C3.0/C1.5/C0.5) + 底 3 导角插舌 + 顶沿 2×M3×8 锁紧 + WS2812B 围框 45° 自支撑过渡！",
            "#edf0f2",
        ),
        "v40_back_cover": (
            back_p, "6 槽背面 L 型包顶快拆盖板 (背壁贴床 0 支撑)",
            "全周 45° 工业倒角 (C3.0/C1.5/C0.5) + 底 3 导角插舌 + 顶沿 2×M3×8 锁紧，揭盖即顶部+背面全敞开调舵机！",
            "#edf0f2",
        ),
        "v40_bottom_fan_plate": (
            bot_p, "底部双 4010 风扇底座 + 6 组微动卡座 (平放 0 支撑)",
            "C3.0 竖棱 + C1.5 底面悬浮倒角 + C0.5 顶影线 + 4010 导风倒角沉孔 + 6 组 KW11-3Z 导角双耳 M2 卡座！",
            "#272d32",
        ),
        "v40_mag_clip": (
            mag_clip, "240W 90° 磁吸转接头专用压扣 (×6，开腔面贴床 0 支撑)",
            "按实购 20.6×11.5×6.5 转接头精配：顶部实心死挡防拔出，底部敞开直插 Type-C 公头线 + 2×M2×8 锁紧。",
            "#c9975b",
        ),
        "v40_plunger": (
            plunger, "平尾 45° 真圆锥零支撑直线顶针 (×6，尾面贴床 0 支撑)",
            "0° 待机硅胶头退入后壁 0.15mm 零刮碰；真圆锥 45° 过渡 + Ø10.8mm 平尾 C0.5 防象脚倒角顺滑承接凸轮。",
            "#314652",
        ),
        "v40_eccentric_cam": (
            cam, "真实 MG90S (21T Ø4.85) 舵盘底嵌式渐进凸轮 (×6，顶面贴床 0 支撑)",
            "2° 精平滑螺线 + 双面 C0.5 倒角，梯形舵盘臂槽朝 148° 厚瓣 (残壁 ≥1.69mm)，原装中心螺丝直锁 21T 金属花键轴！",
            "#d97736",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid, f"{key} invalid solid!"
        n_solids = len(shape.solids())
        assert n_solids == 1, f"FLOATING GEOMETRY in {key}: expected 1 solid, got {n_solids}!"
        bb = shape.bounding_box()
        print(f"  [OK] {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm (1 solid)")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    # 导出单槽快速试打验证件
    print("Exporting 1-slot rapid test print kit...")
    for tkey, tshape in M.single_slot_test_parts().items():
        assert tshape.is_valid and len(tshape.solids()) == 1, f"{tkey} invalid or multi-solid!"
        tbb = tshape.bounding_box()
        print(f"  [1-SLOT] {tkey:24s}: {tbb.size.X:.1f} × {tbb.size.Y:.1f} × {tbb.size.Z:.1f} mm (1 solid)")
        export_stl(tshape, str(OUT_1SLOT / f"{tkey}.stl"))
        export_step(tshape, str(OUT_1SLOT / f"{tkey}.step"))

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

    # ======================== 24 步量产装配流程 (顺序 100% 物理可行！先装底板微动再合盖，先装桌面舵机梁再入舱!) ========================
    add_part("bot_plate", "v40_bottom_fan_plate", *printed["v40_bottom_fan_plate"], "print", step=1, explodeVec=(0, 0, -95))

    for fi, (fx, fy) in enumerate(M.feet_xy()):
        add_part(f"foot_{fi}", "foot", M.foot(), "8mm 高进风防滑脚垫 (×4)", "将整机架高 8mm，保障底部双风扇充足进风面积。", "#14181c", "buy", step=2, pos=(fx, fy, 0), explodeVec=(0, 0, -135))

    add_part("fan0", "fan_4010", fan0, "5V 4010 静音散热风扇 #1 (槽 1–3)", "40×40×10mm，标签朝上向上吹风。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))
    add_part("fan1", "fan_4010", fan1, "5V 4010 静音散热风扇 #2 (槽 4–6)", "40×40×10mm，与 #1 并联。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))

    add_part("fan_screws", "fan_screws", M.fan_screws_all(), "风扇螺丝 M3×14 + 螺母 (×8)", "底面 3mm 沉孔齐平，上方完整咬合 M3 螺母且距槽底留足 1mm 净空。", "#cfd8dc", "buy", step=4, explodeVec=(0, 0, -118))

    # Step 5: 合盖前先在敞开的底板双耳卡座上装好 6 颗 KW11-3Z-2 (直柄 16mm) 微动开关 + 12 颗 M2×12 + 螺母！
    for i in range(N):
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z-2 直柄 16mm 微动开关 (装于底板卡座)", "按实拍图纸精配：底部镂空给 3.5mm 针脚留足 2.1mm 净空，OP=+3.8mm 必触发、压平 +2.6mm 绝不顶起机身！", "#37474f", "buy", step=5, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -52), slot=i)
        add_part(f"swsc_{i}", "microswitch_screws", M.microswitch_screws(0), "微动螺丝 M2×12 + M2 螺母 (×2/槽)", "横穿底板 9.9mm 双耳卡座稳固锁紧。", "#cfd8dc", "buy", step=5, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -62), slot=i)

    add_part("side_bay", "v40_side_bay_charcoal", *printed["v40_side_bay_charcoal"], "print", step=6, explodeVec=(-65, 0, 0))
    add_part("side_inserts", "side_bay_inserts", M.side_bay_inserts(), "侧仓黄铜热熔螺母 M3×5×4.5 (×6)", "侧门 4 颗 + 底面 2 颗。", "#e5ac34", "buy", step=6, explodeVec=(-85, 0, 0))

    add_part("oled", "oled_module", oled, "顶面 0.96\" OLED 屏 (1.6mm 安全顶壁内嵌)", "从内向外嵌进沉台，4×M2×4 螺尖止于 Z=83.6mm 绝不戳穿顶面。", "#0d161d", "elec", step=7, explodeVec=(-65, 0, 45), kind="oled")
    add_part("oled_sc", "oled_screws", oled_sc, "OLED 压紧螺丝 M2×4 (×4)", "从内侧锁紧 OLED 四角。", "#cfd8dc", "buy", step=7, explodeVec=(-65, 0, 22))
    add_part("ui_btn", "ui_button", M.ui_button(), "PBS-110 按钮橙色按帽", "短按切屏，长按 2 秒全槽唤醒。", "#d97736", "buy", step=7, explodeVec=(-65, 0, 62))
    add_part("ui_btn_body", "ui_button_body", uibtn, "PBS-110 按钮本体 + 六角螺母 (真实 23mm 深)", "接 ESP32 GPIO35 & GND，务必在 GPIO35 焊 10kΩ 上拉电阻至 3.3V！", "#37474f", "buy", step=7, explodeVec=(-65, 0, 56))

    add_part("mos_bridge", "v40_mos_bridge", *printed["v40_mos_bridge"], "print", step=8, explodeVec=(-95, 0, 0))
    for key in ("mos_array", "esp32"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=8, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 7:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=8, explodeVec=(-105, 0, 0))
    add_part("pcb_sc_low", "pcb_screws_lower", M.pcb_screws_lower(), "下层电路板螺丝 M2×5/6 (×18)", "固定 6×LR7843 (12 颗) + 快拆桥板 (2 颗) + 6mm 反装 ESP32 (4 颗)。", "#cfd8dc", "buy", step=8, explodeVec=(-128, 0, 0))

    for key in ("pca9685", "ds3231"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=9, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 8:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=9, explodeVec=(-105, 0, 0))
    add_part("ina3221_bds", "ina3221_boards", ina_bds, "2× 叠装独立通道 INA3221 (38×32mm 旋 90°, 0x41 & 0x42)", "真实 3 孔 L 型立柱避开右上 VPU/GND 焊盘！地址分别焊 VS(0x41) / SDA(0x42)，3 通道彻底独立采流！", "#6b21a8", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sp", "ina3221_spacers", ina_sp, "INA3221 叠装 M2×12 黄铜隔离柱 (×3)", "真实 3 孔 L 型双层叠装 2 块独立通道 INA3221。", "#e5ac34", "buy", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sh", "ina3221_shunts", ina_sh, "INA3221 0.1Ω 2W 采样电阻 (×6)", "高边电流采样 (0.4mA/LSB，量程 1.638A，过 2A 仅限幅不烧板！)。", "#181c20", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_hd", "ina3221_headers", ina_hd, "INA3221 2.54mm 排针接口", "接 3.3V I2C 总线与 6 路独立正极采样。", "#1c2024", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("pcb_sc_up", "pcb_screws_upper", M.pcb_screws_upper(), "上层与底置板螺丝 M2×5 (×11)", "固定 PCA9685 ×4 + 3 孔叠装 INA3221 ×3 + 底置后段 DS3231 ×4。", "#cfd8dc", "buy", step=9, explodeVec=(-128, 0, 0))

    shape, color, name, desc = bds["dc_inlet"]
    add_part("dc_inlet", "dc_inlet", shape, name, desc, color, "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("dc_pin", "dc_inlet_pin", dc_pin, "XT60E-M 双 Ø3.5mm 镀金大电流公针 + 2×M3 锁紧螺丝", "外接电源线的黄色 XT60 母头直接插到这两根镀金圆针上（类似电饭煲/台式机电源插拔，防反插 30A 不发热！），内部焊 14–16AWG 硅胶线。", "#eab308", "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("rsw_body", "rocker_switch_body", rsw_body, "标准 21×15mm KCD1-101 16A/20A 船型开关", "真实 13.0×19.2mm 开孔，串联 5V 总正极。", "#1c2024", "buy", step=10, explodeVec=(-65, 42, 0))
    add_part("rsw_toggle", "rocker_switch_toggle", M.rocker_switch_toggle(), "KCD1-101 红色翘板 (I/O)", "整机 5V 总电源一键通断。", "#dc2626", "buy", step=10, explodeVec=(-65, 48, 0))

    add_part("slots_body", "v40_slots_body_6slot", *printed["v40_slots_body_6slot"], "print", step=11, explodeVec=(0, 0, 0))
    add_part("slots_inserts", "slots_inserts", M.slots_inserts(), "6 槽主体黄铜热熔螺母 M3×5×4.5 (×13)", "底面 4 + 左壁上部 2 + 舵机梁 3 + 前盖 2 + 后盖 2。", "#e5ac34", "buy", step=11, explodeVec=(0, 0, -16))
    add_part("seam_screws", "seam_join_screws", M.seam_join_screw_models(), "侧仓-主体上部隐藏连接螺丝 M3×8 (×2)", "从电控仓内部横锁入 6 槽主体左壁，消除上部接缝张口！", "#cfd8dc", "buy", step=11, explodeVec=(-24, 0, 0))

    add_part("bot_screws", "bottom_plate_screws", M.bottom_plate_screws(), "底板合盖螺丝 M3×12 (×6)", "将已装好风扇与 6 颗微动的底板合盖锁紧，微动滚轮自然探入槽底！", "#cfd8dc", "buy", step=12, explodeVec=(0, 0, -118))

    for i in range(N):
        px = plug_x(i)
        add_part(f"mag_{i}", "front_mag_plug", M.front_mag_plug(0), "240W 90° 磁吸 Type-C 转接头 (20.6×11.5×6.5) + 公头线", "接触面精准齐平子头端面 Y=-3.9mm 零气隙吸合，下方留足 37mm 竖向空间直插 Type-C 公头充电线！", "#d4af37", "buy", step=13, pos=(px, 0, 0), explodeVec=(0, -55, 0), slot=i)

    for i in range(N):
        px = plug_x(i)
        add_part(f"mclip_{i}", "v40_mag_clip", *printed["v40_mag_clip"], "print", step=14, pos=(px, 0, 0), explodeVec=(0, -82, 0), slot=i)
        add_part(f"mclipsc_{i}", "mag_clip_screws", M.mag_clip_screws(), "磁吸压扣螺丝 M2×8 (×2/槽)", "压扣后腔可垫 1mm EVA 泡棉将 240W 转接头紧贴 Y=-3.9mm 零旷量！", "#cfd8dc", "buy", step=14, pos=(px, 0, 0), explodeVec=(0, -104, 0), slot=i)

    for i in range(N):
        bx = btn_x(i)
        ppos = (bx, PLUNGER_IDLE_Y, BTN_Z)
        # Step 15：先把 2.5mm 硅胶触头粘入顶针前端 Ø5.1×1.0mm 嵌槽成为一体 (与顶针同步爆炸，绝不悬空!)
        add_part(f"plunger_{i}", "v40_plunger", *printed["v40_plunger"], "print", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"ppad_{i}", "plunger_pad", ppad, "2.5mm 软硅胶缓冲触头 (粘于顶针前端嵌槽!)", "滴瞬干胶/硅胶胶水粘入顶针前端 Ø5.1×1mm 嵌槽 (外露 1.5mm)，0° 待机退入后壁 0.15mm 绝不刮碰机身！", "#263238", "buy", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"pspring_{i}", "plunger_spring", pspring, "0.4×8×10mm 轻复位压簧 (×6)", "套在已粘好硅胶头的 Ø6mm 顶针轴上，一起插入后壁导套自然居中。", "#b0bec5", "buy", step=16, pos=ppos, explodeVec=(0, 34, 0), slot=i)

    # Step 17-18: 桌面独立装配「舵机安装横梁 + 6×MG90S + 12×M2×10+螺母」，然后整体落入敞开后舱用 3×M3×10 锁紧！
    add_part("servo_rail", "v40_servo_rail", *printed["v40_servo_rail"], "print", step=17, explodeVec=(0, 75, 45))
    for i in range(N):
        bx = btn_x(i)
        add_part(f"servo_{i}", "rear_servo", M.rear_servo(0), "立式 MG90S 舵机 (先在桌面装到舵机梁上!)", "先在桌面上轻松拧紧 12 颗 M2×10+螺母，再整体落入后舱！", "#2563a6", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 65), slot=i)
        add_part(f"ssc_{i}", "rear_servo_screws", M.rear_servo_screws(0), "舵机固定螺丝 M2×10 + M2 螺母 (×2/槽)", "耳片 2.7 + 梁 5.0 = 7.7mm，M2×10 完整咬合 M2 螺母且距凸轮顶留 1.2mm 净空，桌面拧超轻松！", "#cfd8dc", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 82), slot=i)
    add_part("rail_screws", "servo_rail_screws", M.servo_rail_screws(), "舵机梁锁定螺丝 M3×10 (×3, 带 ±1.5mm 微调)", "揭开后盖后从顶部垂直拧紧，松开可整体微调前后按压零点！", "#cfd8dc", "buy", step=18, explodeVec=(0, 75, 96))

    for i in range(N):
        bx = btn_x(i)
        cpos = (bx, CAM_SHAFT_Y, BTN_Z)
        add_part(f"horn_{i}", "cam_horn", horn, "MG90S (21T Ø4.85) 原装单臂舵盘", "通电归至 0° 后剪短至 6.6mm，从底面齐平卡入凸轮 148° 梯形厚瓣嵌槽！", "#f5f7f8", "buy", step=19, pos=cpos, explodeVec=(0, 82, -16), slot=i, kind="cam")
        add_part(f"cam_{i}", "v40_eccentric_cam", *printed["v40_eccentric_cam"], "print", step=20, pos=cpos, explodeVec=(0, 82, -32), slot=i, kind="cam")
        add_part(f"camsc_{i}", "cam_screws", M.cam_screws(), "MG90S 原装中心螺丝 (×1/槽)", "舵盘底面齐平凸轮底面，原装中心螺丝直锁 21T 金属花键轴！", "#cfd8dc", "buy", step=20, pos=cpos, explodeVec=(0, 82, -48), slot=i, kind="cam")

    add_part("side_door", "v40_side_door_charcoal", *printed["v40_side_door_charcoal"], "cover", step=21, explodeVec=(-148, 0, 0))
    add_part("side_door_sc", "side_door_external_screws", M.side_door_external_screws(), "左侧门板螺丝 M3×8 杯头 (×4)", "完全平齐沉入 3.2mm 沉孔，绝不顶底！", "#cfd8dc", "buy", step=21, explodeVec=(-168, 0, 0))

    add_part("ws2812b_pcbs", "ws2812b_led_pcbs", ws_pcbs, "6 颗 WS2812B 5050 灯板 (嵌于前盖顶沿围框)", "直接卡入 L 型前盖顶沿内侧自带的 6 组定位围框，3 线串联经前过线窗接 GPIO 13！", "#14532d", "elec", step=22, explodeVec=(0, -118, 22))
    add_part("front_panel", "v40_front_panel", *printed["v40_front_panel"], "cover", step=22, explodeVec=(0, -118, 0))
    add_part("back_cover", "v40_back_cover", *printed["v40_back_cover"], "cover", step=22, explodeVec=(0, 138, 0))
    if M.cover_top_screws() is not None:
        add_part("cover_screws", "cover_top_screws", M.cover_top_screws(), "L 型前/后盖顶沿锁紧螺丝 M3×8 (×4)", "每盖仅 2 颗顶沿 M3×8 螺丝锁紧，彻底告别必断塑料卡扣！", "#cfd8dc", "buy", step=23, explodeVec=(0, 0, 62))

    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro", "垂直落座于槽底中心筋，左右双侧贯通喷风缝顺正反两面直吹散热，0° 待机顶针零刮碰！", "#3e5573", "device", step=24, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆朝左)", "黑灯条朝左对准槽口左侧凹刻与前壁偏左磁吸滑槽。", "#14181c", "device", step=24, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键 (偏心 -3.00mm, Z=25.7)", "由后舱渐进凸轮 + 齐平零刮碰硅胶顶针线性按压。", "#f0c43e", "device", step=24, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")

    steps_info = [
        {"step": 1, "title": "Step 1 · 准备底部双风扇+微动底座", "desc": "平底零支撑打印 v40_bottom_fan_plate，检查 2 处 4010 进风圆窗与 6 组 KW11-3Z 微动双耳卡座。"},
        {"step": 2, "title": "Step 2 · 粘贴底部 4 颗 8mm 防滑脚垫", "desc": "将 4 颗 8mm 高硅胶脚垫贴入底板四角浅槽。"},
        {"step": 3, "title": "Step 3 · 放入 2 颗 5V 4010 静音风扇", "desc": "标签朝上（底部吸风向上吹入风室）放入底板，对齐 32×32mm 孔位。"},
        {"step": 4, "title": "Step 4 · 锁紧 8 颗风扇螺丝 (M3×14 + 螺母)", "desc": "底面 3mm 沉孔齐平，上方完整吃满 M3 螺母且距槽底留足 1mm 净空。"},
        {"step": 5, "title": "Step 5 · 在底板双耳卡座装好 6 颗 KW11-3Z 微动 (12×M2×12+螺母)", "desc": "合盖前先在敞开的底板上装好 6 颗滚轮微动并焊好信号线，操作 100% 无遮挡！"},
        {"step": 6, "title": "Step 6 · 侧电控仓压入 6 颗黄铜热熔螺母 (M3×5×4.5)", "desc": "推荐右壁贴床 0 支撑打印 v40_side_bay_charcoal；压入侧门 4 颗 + 底面 2 颗热熔螺母。"},
        {"step": 7, "title": "Step 7 · 装顶面 0.96\" OLED (4×M2×4) 与 PBS-110 按钮", "desc": "OLED 螺尖止于 Z=83.6mm 绝不戳穿顶面；PBS-110 拧紧内侧螺母，务必在 GPIO35 外接 10kΩ 上拉电阻至 3.3V！"},
        {"step": 8, "title": "Step 8 · 装 6× LR7843 (双层快拆桥板) 与 6mm 反装 ESP32", "desc": "后排 3 块 LR7843 直锁侧仓内壁，前排 3 块装在 v40_mos_bridge 桥板再锁 2×M2×6；欣薇 ESP32 反装 (芯片朝内壁、30 针朝侧门)，Micro-USB 直对背板窗！"},
        {"step": 9, "title": "Step 9 · 装 PCA9685 (54×19) + 3 孔叠装 INA3221 + 底置后段 DS3231 (25.5×17.5)", "desc": "100% 对齐 /采购 实拍孔距！INA3221 改地址 VS(0x41)/SDA(0x42)；DS3231 通电前务必挑掉红玻璃充电二极管；所有 I2C 逻辑 VCC 接 3.3V！"},
        {"step": 10, "title": "Step 10 · 装背板 30A XT60E-M 面板公座 + 20A KCD1 总开关", "desc": "XT60E-M 用 2×M3 锁死背板，KCD1 卡入 13.0×19.2mm 孔，主线用 14–16AWG 硅胶线支持 5.2V 15A/18A 六槽满载并发！"},
        {"step": 11, "title": "Step 11 · 6 槽主体压入 13 颗热熔螺母，并与侧仓上部用 2×M3×8 锁合", "desc": "先压入 13 颗 M3×5×4.5 热熔螺母，再用 2 颗 M3×8 从电控仓内部横锁入 6 槽主体左壁，消除接缝张口！"},
        {"step": 12, "title": "Step 12 · 合上底板并锁紧 6 颗 M3×12 杯头螺丝", "desc": "将风扇线和 6 路微动线穿过侧仓底孔后合盖拧紧 6×M3×12，确认 6 颗微动滚轮顺畅探入槽底！"},
        {"step": 13, "title": "Step 13 · 前腔放入 6 组 240W 竖弯磁吸转接头 + Type-C 公头线", "desc": "20.6×11.5 大面朝向机身 (+Y) 竖向放入前壁窗口，下方直插剪掉 USB-A 端的短头 USB-A→C 软线 (保留 56kΩ CC 电阻！)。"},
        {"step": 14, "title": "Step 14 · 压扣内垫 3–4mm 软海绵后扣上并锁紧 12 颗 M2×8 螺丝", "desc": "核心巧思：在 240W 转接头前方垫一块 3–4mm 软海绵/EVA，设备垂直插拔时转接头可自动前退 ~1.8mm 丝滑越过包裹沿，落座自动弹回吸死！"},
        {"step": 15, "title": "Step 15 · 将 6 颗 Ø5×2.5mm 软硅胶触头粘入顶针前端嵌槽", "desc": "顶针前端自带 Ø5.1×1mm 圆坑，滴一滴 502/硅胶胶水把硅胶垫嵌入 1mm（外露 1.5mm）与顶针粘成一体！"},
        {"step": 16, "title": "Step 16 · 顶针套上 0.4×8×10 复位弹簧插入后壁导套", "desc": "弹簧一端入导套 Ø9mm 沉槽，另一端顶在顶针 45° 圆锥肩，0° 待机硅胶头退入后壁 0.15mm 零刮碰！"},
        {"step": 17, "title": "Step 17 · 在桌面将 6 颗 MG90S 装到独立舵机梁 (12×M2×10+螺母)", "desc": "全敞开桌面轻松拧紧 12 套 M2×10+螺母，告别狭窄机箱盲拧！"},
        {"step": 18, "title": "Step 18 · 将舵机梁落入后舱并从顶部锁紧 3 颗 M3×10 螺丝", "desc": "3 处 ±1.5mm 腰型槽可一键整体微调前后按压距离，顶部无遮挡直拧！"},
        {"step": 19, "title": "Step 19 · 通电归零，将 6 片剪短至 6.6mm 的单臂舵盘底嵌进凸轮", "desc": "先通电归 0°，把 MG90S (21T Ø4.85) 原装单臂舵盘从底面齐平嵌入凸轮 148° 梯形厚瓣槽中。"},
        {"step": 20, "title": "Step 20 · 套上 6 片渐进凸轮并拧紧 6 颗 MG90S 原装中心螺丝", "desc": "舵盘底面与凸轮底面完全齐平，原装中心螺丝直锁 21T 金属花键轴零滑丝！"},
        {"step": 21, "title": "Step 21 · 合上左侧电控仓门板并锁紧 4 颗 M3×8 杯头螺丝", "desc": "3.2mm 沉孔齐平外立面，拧紧不顶底。"},
        {"step": 22, "title": "Step 22 · 前盖围框装入 6 颗 WS2812B 灯板，扣合 L 型前盖与后盖", "desc": "灯板卡入前盖自带 6 组围框并接好 3 线排线，将前后盖底部 3 插舌插入槽位合上。"},
        {"step": 23, "title": "Step 23 · 顶沿锁紧 4 颗 M3×8 盖板螺丝 (每盖 2 颗)", "desc": "稳固耐用绝不断扣，正面与背面外立面依然保持无螺丝极简视觉！"},
        {"step": 24, "title": "Step 24 · 垂直放入 6 台随行 WiFi 3 Pro 完工", "desc": "黑灯条朝左垂直落到底，磁吸自动吸合 + 滚轮微动触发 + 双侧冷风直吹散热！"},
    ]

    meta = dict(
        version="4.2-PROD",
        title="WifiRack v4.2 量产定型版 · 真零支撑 + 真实市售件 + 可拆舵机梁 + 底板微动卡座",
        W=W, Y0=Y_FRONT, Y1=Y_BACK, H=BODY_TOP_Z,
        base_z0=-PLENUM_H, ground_z=-PLENUM_H - FOOT_H,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=BODY_TOP_Z + 0.2, led_y=LED_TOP_Y, led_top=True,
        oled_pos=[OLED_CX, OLED_CY, BODY_TOP_Z - 1.55],
        oled_top=True, oled_rotate_z90=True,
        oled_step=7, led_step=22,
        plunger_stroke=PLUNGER_STROKE,
        mode="vertical_cuboid",
        fan_xs=list(FAN_XS), fan_y=FAN_Y_CENTER,
        steps=steps_info,
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v40_final.step"))
    print(f"\nExported v4.2 Production: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {BODY_TOP_Z + PLENUM_H + FOOT_H:.1f} mm")
    print(f"Output dir: {OUT} & {OUT_1SLOT}")


if __name__ == "__main__":
    export()
