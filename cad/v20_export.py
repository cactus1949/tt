"""WifiRack v2.0 导出脚本：NAS 水平推入式 6 槽工作站 + 2.5mm 偏心凸轮直推顶针 + 12 步精细装机 + 大幅度多轴爆炸视图。"""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import v20_model as M
from v20_params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v20-nas-cam"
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

    print("Building & verifying v2.0 NAS Horizontal Slide-In + 2.5mm Cam-Plunger...")
    base = M.base(N)
    body = M.bay_body(N)
    lid = M.top_lid(N)
    cart_oval = M.slot_cartridge("oval")
    cart_round = M.slot_cartridge("round")
    cart_wide = M.slot_cartridge("wide")
    cam = M.eccentric_cam()
    plunger = M.plunger()

    # 1. 100% 纯平底面 & 零干涉校验
    assert abs(body.bounding_box().min.Z - (-FLOOR_T)) < 0.01, f"bay_body not flat! {body.bounding_box().min.Z}"
    assert overlap_vol(base, body) < 0.05, f"base ∩ body = {overlap_vol(base, body)}"
    assert overlap_vol(body, lid) < 0.05, f"body ∩ lid = {overlap_vol(body, lid)}"
    c0, bx0, px0 = slot_cx(0), btn_x(0), plug_x(0)
    cart0 = Pos(c0, 0, 0) * cart_oval
    assert overlap_vol(cart0, body) < 0.05, f"cart0 ∩ body = {overlap_vol(cart0, body)}"
    assert overlap_vol(cart0, base) < 0.05, f"cart0 ∩ base = {overlap_vol(cart0, base)}"
    # 校验顶部 2.4mm 顶针对准偏心 -3.00mm 电源键
    dev0 = Pos(c0, 0, 0) * M.device()
    btn0 = Pos(c0, 0, 0) * M.device_button()
    assert overlap_vol(dev0, body) < 0.5, f"dev0 ∩ body = {overlap_vol(dev0, body)}"
    pl_press = Pos(bx0, BTN_Y, PLUNGER_IDLE_Z - PLUNGER_STROKE) * M.plunger_pad()
    assert abs(pl_press.bounding_box().center().X - btn0.bounding_box().center().X) < 0.05
    assert abs(pl_press.bounding_box().center().Y - btn0.bounding_box().center().Y) < 0.05
    assert pl_press.bounding_box().min.Z <= BTN_Z, "Plunger does not contact button!"
    print("  [PASS] 100% Flat-bottom + Zero-collision + 2.4mm linear plunger exact alignment PASSED!")

    printed = {
        "v20_base_6slot": (
            base, "一体化炭灰电控底座 (零支撑)",
            "232×134×48 mm 一次成型；深沉孔直配 M3×12，前排 40mm 净空放主控/舵机板，含 3 处扎带理线桥。",
            "#272d32",
        ),
        "v20_bay_body_6slot": (
            body, "一体化 6 槽 NAS 水平机身 + 顶部暗舱 (纯平零支撑)",
            "像插硬盘一样水平推入设备！槽宽 20.08mm 适配微隆起机身，底部 3.2mm 磁吸滑槽，顶部 5mm 垂直顶针导套 + 隐藏走线竖井。",
            "#dde2e5",
        ),
        "v20_top_lid": (
            lid, "全封闭极简平顶外盖 (倒扣零支撑)",
            "外部 0 缝隙、0 裸露机械结构，客户完全感知不到按压机构；四角 4×M3×10 螺丝可反复拆装。",
            "#e8ecef",
        ),
        "v20_slot_cartridge_oval": (
            cart_oval, "槽底一体式卡盒：偏心磁吸+后段微动 (×6)",
            "100% 平底零支撑；合并偏心磁吸座 (-3.32mm) 与后段微动开关座，4×M2×8 从底部锁紧随时可拆。",
            "#c9975b",
        ),
        "v20_plunger": (
            plunger, "2.4mm 纯直线垂直导向顶针 (×6)",
            "仅做 2.4mm 垂直直线运动，零侧向刮擦、零长臂晃动，待机缩回槽顶内绝不刮机身。",
            "#314652",
        ),
        "v20_eccentric_cam": (
            cam, "2.6mm 偏心凸轮 (×6)",
            "由顶部暗舱 MG90S 驱动，小角度旋转直推顶针，推力 >15N，稳定度远超 95° 长臂舵机。",
            "#d97736",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid
        bb = shape.bounding_box()
        print(f"  [OK] {key:25s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm")
        export_stl(shape, str(OUT / f"{key}.stl"))
        export_step(shape, str(OUT / f"{key}.step"))

    for key, shape in (
        ("v20_slot_cartridge_round_95", cart_round),
        ("v20_slot_cartridge_wide_13x8", cart_wide),
    ):
        assert shape.is_valid
        export_stl(shape, str(OUT_ACC / f"{key}.stl"))
        export_step(shape, str(OUT_ACC / f"{key}.step"))

    for key, shape in (
        ("test_1slot_base", M.base(1)),
        ("test_1slot_bay_body", M.bay_body(1)),
        ("test_1slot_top_lid", M.top_lid(1)),
        ("test_1slot_cartridge_oval", cart_oval),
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

    # ---- Step 1: 炭灰底座 + 4 颗脚垫 ----
    add_part("base", "v20_base_6slot", *printed["v20_base_6slot"], "print", step=1, explodeVec=(0, 0, -110))
    for fi, (fx, fy) in enumerate(M.feet_xy(N)):
        add_part(f"foot_{fi}", "foot", M.foot(), "防滑硅胶脚垫", "贴入底座 4 处 Ø12.4 凹槽。", "#181c20", "buy", step=1, pos=(fx, fy, 0), explodeVec=(0, 0, -145))

    # ---- Step 2: 底座 4 块电路板 + 14×M2×5 螺丝 + OLED + 实体键 ----
    for key, (shape, color, name, desc) in M.boards(N).items():
        add_part(key, key, shape, name, desc, color, "elec", step=2, explodeVec=(0, 0, -82))
    add_part("pcb_screws", "pcb_screws", M.pcb_screws_all(N), "主板固定螺丝 M2×5 (×14)", "将 4 块电路板锁在底座立柱上。", "#cfd8dc", "buy", step=2, explodeVec=(0, 0, -68))
    add_part("oled", "oled_module", M.oled_module(N), "0.96 寸 I2C OLED 屏", "装入 28° 前倾视窗。", "#0d161d", "elec", step=2, explodeVec=(0, -35, -110), kind="oled")
    add_part("ui_btn", "ui_button", M.ui_button(N), "前面板多功能实体键", "短按切屏，长按 2s 全槽唤醒。", "#d97736", "buy", step=2, explodeVec=(0, -45, -110))

    # ---- Step 3: 底座内部接线与向上走线束 (专门打通 Step 2 → Step 7 的连接关系!) ----
    add_part("harness", "wiring_harness", M.wiring_harness(N), "内部主干线束与后部竖井排线", "5V 电源母线经扎带理线桥固定；6 路舵机排线从后部竖井向上直通顶部凸轮暗舱！", "#e67e22", "elec", step=3, explodeVec=(0, 28, -52))

    # ---- Step 4: 6 槽 NAS 主机身 + 10 颗金色黄铜 M3 热熔螺母 ----
    add_part("body", "v20_bay_body_6slot", *printed["v20_bay_body_6slot"], "print", step=4, explodeVec=(0, 0, 0))
    add_part("inserts", "brass_inserts", M.brass_inserts_all(N), "黄铜热熔螺母 M3×5×4.5 (×10)", "底部 6 颗 + 顶部四角 4 颗，支持反复无损拆装不滑丝！", "#e5ac34", "buy", step=4, explodeVec=(0, 0, 14))

    # ---- Step 5 & 6: 槽底一体式卡盒 (微动+磁吸) + 36×M2 螺丝 ----
    cart_sc_mesh = M.cartridge_screws_local_mesh()
    for i in range(N):
        c, px = slot_cx(i), plug_x(i)
        add_part(f"cart_{i}", "v20_slot_cartridge_oval", *printed["v20_slot_cartridge_oval"], "print", step=5, pos=(c, 0, 0), explodeVec=(0, 0, -42), slot=i)
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z 滚轮微动开关", "位于槽底后段 Y=88，设备推到底即刻触发。", "#37474f", "buy", step=5, pos=(c, 0, 0), explodeVec=(0, 0, -24), slot=i)
        add_part(f"mag_{i}", "mag_plug", M.mag_plug(0), "偏心磁吸 Type-C 线头 (-3.32mm)", "卡入卡盒偏心位，与底部纵向滑槽平齐衔接。", "#d4af37", "buy", step=5, pos=(px, 0, 0), explodeVec=(0, 0, -24), slot=i)
        add_part(f"csc_{i}", "cart_screws", cart_sc_mesh, "卡盒与微动螺丝 (每槽 4×M2×8 + 2×M2×10)", "从槽底下方锁紧卡盒，维护换线拧下 4 颗即可整体拆出。", "#cfd8dc", "buy", step=6, pos=(c, 0, 0), explodeVec=(0, 0, -64), slot=i)

    # ---- Step 7: 底座与槽座合体 + 底部 6×M3×12 深沉孔锁紧 ----
    add_part("bot_screws", "bottom_case_screws", M.bottom_case_screws(N), "底部合盖螺丝 M3×12 (×6)", "从底座深沉孔向上拧入槽座底部的 6 颗黄铜热熔螺母，将底座与槽座牢牢合体！", "#cfd8dc", "buy", step=7, explodeVec=(0, 0, -155))

    # ---- Step 8: 顶部暗舱 6 根垂直导向顶针 + 硅胶触头 ----
    for i in range(N):
        bx = btn_x(i)
        ppos = (bx, BTN_Y, PLUNGER_IDLE_Z)
        add_part(f"plunger_{i}", "v20_plunger", *printed["v20_plunger"], "print", step=8, pos=ppos, explodeVec=(0, 0, 46), slot=i, kind="plunger")
        add_part(f"ppad_{i}", "plunger_pad", M.plunger_pad(), "顶针硅胶触头", "嵌入顶针底端防脱凹槽，垂直轻触电源键。", "#263238", "buy", step=8, pos=ppos, explodeVec=(0, 0, 32), slot=i, kind="plunger")

    # ---- Step 9: 顶部暗舱 6 颗横卧 MG90S 舵机 + 12×M2×8 螺丝 ----
    for i in range(N):
        bx = btn_x(i)
        add_part(f"servo_{i}", "top_servo", M.top_servo(0), "顶部暗舱横卧 MG90S 舵机", "轴指向前方直驱偏心凸轮，线材从后部竖井直下接 PCA9685。", "#2563a6", "buy", step=9, pos=(bx, 0, 0), explodeVec=(0, 36, 72), slot=i)
        add_part(f"ssc_{i}", "top_servo_screws", M.top_servo_screws(0), "舵机固定螺丝 M2×8 (×2)", "锁紧舵机耳片至顶部机舱立柱。", "#cfd8dc", "buy", step=9, pos=(bx, 0, 0), explodeVec=(0, 52, 72), slot=i)

    # ---- Step 10: 白色舵盘 + 2.6mm 偏心凸轮 + 12×M2 锁紧螺丝 ----
    for i in range(N):
        bx = btn_x(i)
        cpos = (bx, BTN_Y, CAM_SHAFT_Z)
        add_part(f"horn_{i}", "cam_horn", M.cam_horn(), "MG90S 原装白色舵盘", "套入舵机铜花键，驱动偏心凸轮。", "#f5f7f8", "buy", step=10, pos=cpos, explodeVec=(0, 12, 86), slot=i, kind="cam")
        add_part(f"cam_{i}", "v20_eccentric_cam", *printed["v20_eccentric_cam"], "print", step=10, pos=cpos, explodeVec=(0, -14, 86), slot=i, kind="cam")
        add_part(f"camsc_{i}", "cam_screws", M.cam_screws(), "凸轮锁紧螺丝 M2×3 + M2×6", "锁死凸轮与白色舵盘。", "#cfd8dc", "buy", step=10, pos=cpos, explodeVec=(0, -32, 86), slot=i, kind="cam")

    # ---- Step 11: 全封闭极简顶盖 + 4×M3×10 螺丝 ----
    add_part("lid", "v20_top_lid", *printed["v20_top_lid"], "cover", step=11, explodeVec=(0, 0, 138))
    add_part("lid_screws", "top_lid_screws", M.top_lid_screws(N), "顶盖锁紧螺丝 M3×10 (×4)", "从顶盖四角拧入顶部 4 颗黄铜热熔螺母，完全封住内部机构。", "#cfd8dc", "buy", step=11, explodeVec=(0, 0, 175))

    # ---- Step 12: 水平推入 6 台真实中间微隆起随行 WiFi 3 Pro ----
    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), "华为随行 WiFi 3 Pro (真实中间微隆起)", "100.12×58.34×18.28mm；中间弧面隆起，像插硬盘一样水平推入，前端留 18mm 方便双指捏拔！", "#3e5573", "device", step=12, pos=(c, 0, 0), explodeVec=(0, -95, 0), slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆朝左)", "推入时让黑灯条朝左对准左侧凹槽。", "#14181c", "device", step=12, pos=(c, 0, 0), explodeVec=(0, -95, 0), slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键 (偏心 -3.00mm)", "隐藏在顶盖下方，由 2.4mm 垂直顶针精准直压。", "#f0c43e", "device", step=12, pos=(c, 0, 0), explodeVec=(0, -95, 0), slot=i, kind="device")

    steps_info = [
        {"step": 1, "title": "Step 1 · 炭灰底座与脚垫", "desc": "底座 232×134mm 零支撑打印；贴 4 颗防滑脚垫，背板装 DC5525 电源座与船型开关。"},
        {"step": 2, "title": "Step 2 · 底座 4 块电路板与 OLED", "desc": "前排宽敞区 (上方净空 40mm) 用 M2×5 固定 ESP32 / DS3231 / PCA9685，后排装超薄 6 路 MOS；前倾窗装 OLED、实体键与 6 颗灯珠。"},
        {"step": 3, "title": "Step 3 · 底座接线与向上走线束 (衔接 2→7)", "desc": "看橙色线束：底座内 5V 电源母线经 3 处扎带桥固定；6 路舵机排线汇总到后部，后续将顺着槽座后部的竖直走线井直通顶部凸轮暗舱！"},
        {"step": 4, "title": "Step 4 · 6 槽 NAS 机身压入 10 颗黄铜热熔螺母", "desc": "看金色零件：用电烙铁把 10 颗 M3×5×4.5 黄铜热熔螺母压入槽座底面 6 孔及顶部四角 4 孔，保证反复拆装绝不滑丝。"},
        {"step": 5, "title": "Step 5 · 桌面预装 6 个槽底卡盒 (微动+磁吸)", "desc": "在桌上把 KW11-3Z 微动开关与偏心磁吸 Type-C 线头装入一体式卡盒（无需仰着头在机身里盲装）。"},
        {"step": 6, "title": "Step 6 · 卡盒锁上槽底 (36 颗 M2 螺丝)", "desc": "把 6 个预装好的卡盒贴上槽座底面，每槽拧紧 4×M2×8 + 2×M2×10，把磁吸线和微动线接到底座对应接口。"},
        {"step": 7, "title": "Step 7 · 槽座扣合底座 + 6×M3×12 合体锁紧", "desc": "将槽座底部阶梯精准落入底座顶缘 2mm 定位围边（同时将橙色舵机排线穿入后部竖井），翻转底面从深沉孔拧紧 6×M3×12 直锁入黄铜热熔螺母！"},
        {"step": 8, "title": "Step 8 · 顶部暗舱放入 6 根垂直导向顶针", "desc": "顶针底端嵌入硅胶触头，套上轻复位弹簧，直接垂直放入顶部 5mm 厚精密导向套筒内，仅做 2.4mm 直线运动！"},
        {"step": 9, "title": "Step 9 · 顶部暗舱安装 6 颗 MG90S 舵机", "desc": "横卧装入 6 颗 MG90S，每颗 2×M2×8 锁紧，插上从竖井穿来的舵机排线并通电归零！"},
        {"step": 10, "title": "Step 10 · 装白色舵盘与 2.6mm 偏心凸轮", "desc": "将白色舵盘与橙色偏心凸轮扁平侧朝下装入花键轴，拧紧 2 颗 M2 螺丝；旋转 90° 即可垂直下压顶针 2.4mm，推力 >15N 绝不偏位！"},
        {"step": 11, "title": "Step 11 · 扣上全封闭极简顶盖 (4×M3×10)", "desc": "扣上全封闭平顶外盖并锁紧四角 4×M3×10 螺丝。整机外部 0 缝隙、0 裸露机械结构，客户完全不知道里面怎么按！"},
        {"step": 12, "title": "Step 12 · 水平推入 6 台微隆起随行 WiFi 3 Pro", "desc": "保持黑灯条朝左，像插硬盘一样轻松水平推入！2.8mm 磁吸头沿底部 3.2mm 滑槽直达磁吸座自动吸合，前端留 18mm 方便双指随时拔出！"},
    ]

    meta = dict(
        version="2.0-NAS-CAM",
        title="WifiRack v2.0 · NAS 水平推入式 + 全隐藏 2.4mm 偏心凸轮工作站",
        W=W, Y0=Y_FRONT_BEZEL, Y1=Y_BACK, H=CAM_BAY_TOP_Z + LID_H,
        base_z0=-FLOOR_T - BASE_H, ground_z=-FLOOR_T - BASE_H - 3.5,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=-FLOOR_T - BASE_H + 8.5, led_y=Y_FRONT_BEZEL - 0.2,
        oled_pos=[W * 0.5 - 14.0, -5.45, -18.65],
        oled_tilt_deg=38.16,
        plunger_stroke=PLUNGER_STROKE,
        steps=steps_info,
    )

    (VIEWER / "data.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v20_nas_cam.step"))
    print(f"\nExported v2.0 NAS-Cam: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT_BEZEL:.1f} × {CAM_BAY_TOP_Z + LID_H + FLOOR_T + BASE_H + 3.5:.1f} mm")
    print(f"Output dir: {OUT}")


if __name__ == "__main__":
    export()
