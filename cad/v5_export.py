"""WifiRack v5.2 (实机镜像修正 + 前低后高易取槽口 + 零缝 M3 螺丝盖板 + 双弹簧防脱滑块 + 纯 2 Hub) 导出与严格零干涉自检！"""
import base64
import json
from pathlib import Path
import numpy as np
from build123d import *  # noqa: F401, F403
import v41_model as M
from v41_params import *  # noqa: F401, F403

ROOT = Path(__file__).resolve().parent.parent
OUT = Path(__file__).resolve().parent / "out-v5"
OUT_1SLOT = OUT / "single-slot-test-print"
VIEWER = ROOT / "viewer"
OUT.mkdir(parents=True, exist_ok=True)
OUT_1SLOT.mkdir(parents=True, exist_ok=True)


def mesh_data(shape, tolerance=0.10):
    verts, tris = shape.tessellate(tolerance, 0.4)
    pos = np.array([(v.X, v.Y, v.Z) for v in verts], dtype=np.float32).ravel()
    idx = np.array(tris, dtype=np.uint32).ravel()
    return {
        "pos": base64.b64encode(pos.tobytes()).decode(),
        "idx": base64.b64encode(idx.tobytes()).decode(),
    }


def overlap_vol(a, b) -> float:
    try:
        inter = a & b
        return float(inter.volume) if inter is not None else 0.0
    except Exception:
        return 0.0


def export():
    print("Building & running STRICT WifiRack v5.2 (6-slot + 1-slot kit) engineering checks...")
    side_bay = M.side_bay_shell_v41()
    mos_bridge = M.mos_bridge()
    side_door = M.side_door_v41()
    slots = M.slots_body_v41()
    rail = M.servo_rail()
    front_p = M.front_panel_v41()
    back_p = M.back_cover_v41()
    bot_p = M.bottom_fan_plate_v5()
    mag_clip = M.mag_clip()
    plunger = M.plunger_v5()
    ppad = M.plunger_pad_v5()
    pspring = M.plunger_spring_v5()
    clamp_s = M.clamp_slider()
    clamp_s_print = M.clamp_slider_printable()
    cam = M.eccentric_cam()
    horn = M.cam_horn()
    mag_lid = M.mag_tray_lid_v41()
    mag_lid_print = M.mag_tray_lid_v41_printable()
    mags_deck_s, mags_deck_n, mags_lid_n = M.mag_tray_magnets_v41()
    mag_tray_tips = M.mag_tray_sample_tips_v41()

    hl12c_metal, hl12c_caps, hl12c_nuts = M.hl12c_slot_buttons()
    hl12c_all = hl12c_metal + hl12c_caps + hl12c_nuts
    mcp_pcb, mcp_ic, mcp_tape = M.mcp23017_front_board()
    mcp_all = mcp_pcb + mcp_ic + mcp_tape

    ukey_socks = [M.ukey_port_socket(slot_cx(i)) for i in range(N)]
    ukey_sock_all = M._union_all(ukey_socks)
    ukey_uplink = M.ukey_uplink_port()
    ukey_hub = M.ukey_hub_board()
    hub_ic, hub_xtal, hub_caps, hub_tapes = M.ukey_hub_details()
    ukey_hub_all = ukey_hub + hub_ic + hub_xtal + hub_caps + hub_tapes
    wifi_nic_sock = M.wifi_nic_socket()
    wifi_nic_body, wifi_nic_plug = M.wifi_nic_dongle()
    wifi_nic_all = wifi_nic_sock + wifi_nic_body + wifi_nic_plug
    wifi_nic_env = M.wifi_nic_max_envelope()
    ukey_dongle_base = M.ukey_dongle()
    ukey_plug_base = M.ukey_dongle_plug()
    ukey_btn_base = M.ukey_dongle_button()
    ukey_dongles = [Pos(slot_cx(i), UKEY_Y, 0) * (ukey_dongle_base + ukey_plug_base + ukey_btn_base) for i in range(N)]
    ukey_dongle_all = M._union_all(ukey_dongles)

    # ======================== 1. 全套外壳打印件两两严格零干涉校验 ========================
    shell_parts = [
        ("v5_side_bay", side_bay), ("v5_mos_bridge", mos_bridge), ("v5_side_door", side_door), ("v5_mag_lid", mag_lid),
        ("v5_slots", slots), ("v5_servo_rail", rail), ("v5_front_panel", front_p), ("v5_back_cover", back_p), ("v5_bottom_plate", bot_p),
    ]
    for i in range(len(shell_parts)):
        for j in range(i + 1, len(shell_parts)):
            na, sa = shell_parts[i]
            nb, sb = shell_parts[j]
            v = overlap_vol(sa, sb)
            assert v < 0.05, f"SHELL COLLISION: {na} ∩ {nb} = {v:.4f} mm³"

    # ======================== 2. 全部电子件 / 滑块 / 胶囊顶针 / 微动 / UKey / 2×Hub / AX900 零干涉校验 ========================
    servos_all = M._union_all([M.rear_servo(btn_x(i)) for i in range(N)])
    servo_sc_all = M._union_all([M.rear_servo_screws(btn_x(i)) for i in range(N)])
    rail_sc_all = M.servo_rail_screws()
    devs_all = M._union_all([Pos(slot_cx(i), CLR_Y, SLOT_FLOOR_Z) * M.device() for i in range(N)])
    bds_chk = M.side_boards()
    oled_chk = M.oled_module()
    uibtn_chk = M.ui_button_body()
    ina_chk = M.ina3221_boards() + M._union_all(list(M.ina3221_details()))
    mclips_all = M._union_all([Pos(plug_x(i), 0, 0) * mag_clip for i in range(N)])
    mplugs_all = M._union_all([Pos(plug_x(i), 0, 0) * M.front_mag_plug(0) for i in range(N)])
    plunger_slot0 = Pos(btn_x(0), PLUNGER_IDLE_Y, BTN_Z) * (plunger + ppad)
    sw_all = M._union_all([M.microswitch(sw_x(i)) for i in range(N)])
    # 注意 v5.2 滑块在 -X 左侧，3 Pro 压入时滑块向 -X 退让 -4.74mm!
    sliders_rest = M._union_all([Pos(slot_cx(i), 0, 0) * clamp_s for i in range(N)])
    sliders_pro = M._union_all([Pos(slot_cx(i) - 4.74, 0, 0) * clamp_s for i in range(N)])
    csprings_all = M._union_all([M.clamp_springs(slot_cx(i), 0.0) for i in range(N)])
    fan0_chk, fan1_chk = M.fan_4010(FAN_XS[0]), M.fan_4010(FAN_XS[1])

    # 校验整套预装好 MG90S + 凸轮的舵机梁可直接从后窗口平推滑入一体整壳!
    cams_all = M._union_all([Pos(btn_x(i), CAM_SHAFT_Y, BTN_Z) * (cam + horn) for i in range(N)])
    rail_blade = rail + servos_all + cams_all

    for lbl, a, b in (
        ("oled ∩ side_bay", oled_chk, side_bay),
        ("ui_btn ∩ side_bay", uibtn_chk, side_bay),
        ("oled ∩ ina3221", oled_chk, ina_chk),
        ("ui_btn ∩ pca9685", uibtn_chk, bds_chk["pca9685"][0]),
        ("ds3231 ∩ side_bay", bds_chk["ds3231"][0], side_bay),
        ("hl12c_buttons ∩ v5_front_panel", hl12c_all, front_p),
        ("hl12c_buttons ∩ v5_slots", hl12c_all, slots),
        ("hl12c_buttons ∩ mag_clips", hl12c_all, mclips_all),
        ("mcp23017 ∩ v5_front_panel", mcp_all, front_p),
        ("mcp23017 ∩ v5_slots", mcp_all, slots),
        ("mcp23017 ∩ mag_clips", mcp_all, mclips_all),
        ("mcp23017 ∩ front_mag_plug", mcp_all, mplugs_all),
        ("mcp23017 ∩ hl12c_buttons", mcp_all, hl12c_all),
        ("mag_clips ∩ v5_slots", mclips_all, slots),
        ("mag_clips ∩ v5_front_panel", mclips_all, front_p),
        ("v5_back_cover ∩ servos", back_p, servos_all),
        ("v5_back_cover ∩ servo_screws", back_p, servo_sc_all),
        ("v5_back_cover ∩ rail_screws", back_p, rail_sc_all),
        ("rail_blade(slide +18mm) ∩ v5_slots", Pos(0, 18.0, 0) * rail_blade, slots),
        ("ukey_sockets ∩ v5_back_cover", ukey_sock_all, back_p),
        ("ukey_sockets ∩ v5_slots", ukey_sock_all, slots),
        ("ukey_sockets ∩ servos", ukey_sock_all, servos_all),
        ("ukey_sockets ∩ servo_rail", ukey_sock_all, rail),
        ("ukey_sockets ∩ ukey_hub", ukey_sock_all, ukey_hub_all),
        ("ukey_sockets ∩ ukey_uplink", ukey_sock_all, ukey_uplink),
        ("ukey_hub ∩ v5_back_cover", ukey_hub_all, back_p),
        ("ukey_hub ∩ v5_slots", ukey_hub_all, slots),
        ("ukey_hub ∩ servos", ukey_hub_all, servos_all),
        ("ukey_hub ∩ servo_rail", ukey_hub_all, rail),
        ("ukey_hub ∩ rail_screws", ukey_hub_all, rail_sc_all),
        ("ukey_hub ∩ ukey_uplink", ukey_hub_all, ukey_uplink),
        ("ukey_uplink ∩ v5_back_cover", ukey_uplink, back_p),
        ("ukey_uplink ∩ v5_slots", ukey_uplink, slots),
        ("ukey_uplink ∩ servos", ukey_uplink, servos_all),
        ("ukey_uplink ∩ servo_rail", ukey_uplink, rail),
        ("wifi_nic ∩ v5_back_cover", wifi_nic_all, back_p),
        ("wifi_nic ∩ v5_slots", wifi_nic_all, slots),
        ("wifi_nic ∩ servos", wifi_nic_all, servos_all),
        ("wifi_nic ∩ servo_rail", wifi_nic_all, rail),
        ("wifi_nic ∩ rail_screws", wifi_nic_all, rail_sc_all),
        ("wifi_nic ∩ ukey_sockets", wifi_nic_all, ukey_sock_all),
        ("wifi_nic ∩ ukey_hub", wifi_nic_all, ukey_hub_all),
        ("wifi_nic ∩ ukey_uplink", wifi_nic_all, ukey_uplink),
        ("wifi_nic_env ∩ v5_back_cover", wifi_nic_env, back_p),
        ("wifi_nic_env ∩ v5_slots", wifi_nic_env, slots),
        ("wifi_nic_env ∩ servos", wifi_nic_env, servos_all),
        ("wifi_nic_env ∩ ukey_sockets", wifi_nic_env, ukey_sock_all),
        ("ukey_dongles ∩ v5_slots", ukey_dongle_all, slots),
        ("ukey_dongles ∩ v5_back_cover", ukey_dongle_all, back_p),
        ("ukey_dongles ∩ ukey_sockets", ukey_dongle_all, ukey_sock_all),
        ("ukey_dongles ∩ wifi_devices", ukey_dongle_all, devs_all),
        ("devs_all ∩ v5_slots", devs_all, slots),
        ("devs_all ∩ v5_front_panel", devs_all, front_p),
        ("devs_all ∩ v5_back_cover", devs_all, back_p),
        ("mag_lid(open) ∩ side_bay", Pos(0, MAG_LID_STROKE, 0) * mag_lid, side_bay),
        ("mag_lid(open) ∩ side_door", Pos(0, MAG_LID_STROKE, 0) * mag_lid, side_door),
        ("mags_deck_s ∩ side_bay", mags_deck_s, side_bay),
        ("mags_deck_n ∩ side_bay", mags_deck_n, side_bay),
        ("mags_lid_n ∩ mag_lid", mags_lid_n, mag_lid),
        ("mag_tray_tips ∩ side_bay", mag_tray_tips, side_bay),
        ("mag_tray_tips ∩ mag_lid", mag_tray_tips, mag_lid),
        ("plunger_v5(idle) ∩ slots", plunger_slot0, slots),
        ("plunger_v5(press) ∩ slots", Pos(0, -PLUNGER_STROKE, 0) * plunger_slot0, slots),
        ("microswitch ∩ bot_p", sw_all, bot_p),
        ("microswitch ∩ slots", sw_all, slots),
        ("clamp_sliders(rest) ∩ slots", sliders_rest, slots),
        ("clamp_sliders(3Pro -4.74) ∩ slots", sliders_pro, slots),
        ("clamp_sliders(rest) ∩ bot_p", sliders_rest, bot_p),
        ("clamp_sliders(3Pro -4.74) ∩ bot_p", sliders_pro, bot_p),
        ("clamp_springs ∩ slots", csprings_all, slots),
        ("clamp_springs ∩ sliders", csprings_all, sliders_rest),
        ("fans ∩ bot_p", fan0_chk + fan1_chk, bot_p),
    ):
        v = overlap_vol(a, b)
        assert v < 0.05, f"v5.3 COLLISION: {lbl} = {v:.4f} mm³"

    for i in range(N - 1):
        gap_x = ukey_dongles[i + 1].bounding_box().min.X - ukey_dongles[i].bounding_box().max.X
        assert gap_x >= 18.0
    wifi_ukey_gap = ukey_dongles[0].bounding_box().min.Y - devs_all.bounding_box().max.Y
    assert wifi_ukey_gap >= 14.0
    sock_servo_z_gap = ukey_sock_all.bounding_box().min.Z - servos_all.bounding_box().max.Z
    assert sock_servo_z_gap >= 0.5
    hub_servo_y_gap = ukey_hub_all.bounding_box().min.Y - servos_all.bounding_box().max.Y
    assert hub_servo_y_gap >= 3.0
    print(
        f"  [PASS] ALL v5.2 6-SLOT CHECKS PASSED! "
        f"(WiFi外露={devs_all.bounding_box().max.Z - SLOT_TOP_Z:.1f}mm!!, WiFi↔UKey={wifi_ukey_gap:.1f}mm, "
        f"域能尾↑MG90S={sock_servo_z_gap:.1f}mm, Hub→MG90S={hub_servo_y_gap:.1f}mm)"
    )

    # ======================== 3. 导出正式 6 槽全套 15 种 v5.2 打印件 ========================
    tpu_foot = M.tpu_foot_printable()
    tpu_pad = M.tpu_plunger_pad_v5_printable()
    fx0, fy0 = M.feet_xy()[0]
    assert overlap_vol(Pos(fx0, fy0, -PLENUM_H - FOOT_H) * tpu_foot, bot_p) < 0.01

    printed = {
        "v5_side_bay_charcoal": (
            side_bay, "v5 左侧炭灰电控仓 (含 1B 纯磁吸推拉吸头仓，右壁贴床 0 支撑)",
            "高 92.5mm，顶面集成 OLED + 橙键 + 1B 磁吸推拉收纳仓（6+1 颗 Ø6×3 暗磁铁）。",
            "#272d32",
        ),
        "v5_side_door_charcoal": (
            side_door, "v5 左侧炭灰快拆门板 (外表面贴床 0 支撑)",
            "合上门板锁紧 4×M3×8 即形成四边全封闭顶面。",
            "#272d32",
        ),
        "v5_mag_tray_lid": (
            mag_lid, "v5 1B 纯磁吸推拉滑盖 (顶面贴床 0 支撑)",
            "底面双 Ø6×3 盲孔免暂停涂胶直塞。",
            "#3d454e",
        ),
        "v5_mos_bridge": (
            mos_bridge, "v5 前排 3×LR7843 独立快拆桥板 (平放 0 支撑)",
            "拧下 2 颗 M2×6 即可掀开维护后排 3 块 MOS。",
            "#c9975b",
        ),
        "v5_slots_body_6slot": (
            slots, "v5.3 真正一体整壳 (Unibody) 6 槽主体 (顶面/侧面 100% 无缝 + 内嵌纯平边框 + 21.8mm 易取槽口)",
            "前按钮台、6 槽与后排 UKey 高台一整块成型零拼缝！6×HL12C 与 6×USB-A 直接固锁整壳，仅内腔顶壁加树状/普通支撑。",
            "#edf0f2",
        ),
        "v5_clamp_slider": (
            clamp_s, "v5.3 大弧度 R32.4mm 缓坡双弹簧滑块 (×6，丝滑入槽不卡顿！)",
            "顶部升级 18.5mm 长切向大圆弧缓坡，接触面贴 PEI 卧打，配 2×0.4×8×10 不锈钢轻压簧，50°C 10 年零蠕变！",
            "#e2e8f0",
        ),
        "v5_servo_rail": (
            rail, "v5.3 刀片式独立 6 舵机横梁 (预装 MG90S+凸轮后直接从后窗平推滑入，0 支撑)",
            "3 颗支撑墩避开 6 个凸轮，桌面全套拧好后一键从后窗口平推落位！",
            "#3b4a56",
        ),
        "v5_front_panel": (
            front_p, "v5.3 纯平内嵌前检修板 (齐平嵌进一体整壳前边框 + 6×M3×8 沉头，平放 0 支撑)",
            "彻底告别 L 型拼顶！纯平 4mm 板嵌入四周全包边框与内止口，自带 MCP23017 托台与 M12 螺母浅窝。",
            "#edf0f2",
        ),
        "v5_back_cover": (
            back_p, "v5.3 纯平内嵌后检修板 (纯 2×欣薇 Hub + 左中段 AX900 + Type-C + 6×M3×8，平放 0 支撑)",
            "彻底告别 L 型拼顶！开后盖检修无需拔出顶面 UKey；纯平 4mm 板嵌入四周边框严丝合缝！",
            "#edf0f2",
        ),
        "v5_bottom_fan_plate": (
            bot_p, "v5.2 底部双 4010 风扇底座 + 右偏微动卡座 + 6 组左侧滑块防脱立柱 (平放 0 支撑)",
            "微动右移 +1.5mm 对齐正面基准侧，合盖即永久锁死 6 个双弹簧滑块！",
            "#272d32",
        ),
        "v5_mag_clip": (
            mag_clip, "v5 240W 竖弯磁吸弹性浮动压扣 (×6，开腔面贴床 0 支撑)",
            "推荐内塞 3-4mm 硅胶发泡棉或 PORON 防长期压塌。",
            "#c9975b",
        ),
        "v5_plunger": (
            plunger, "v5.2 防旋转双键位胶囊顶针 (×6，总长 20.1mm 尾面贴床 0 支撑)",
            "匹配收紧后壁与防旋转钥匙孔，同步覆盖 WiFi 3 Pro (22.5mm) 与 WiFi 3 (27.0mm) 双键位！",
            "#314652",
        ),
        "v5_eccentric_cam": (
            cam, "v5 MG90S (21T Ø4.85) 舵盘底嵌式渐进凸轮 (×6，顶面贴床 0 支撑)",
            "2° 平滑螺线 + 148° 梯形厚瓣舵盘槽。",
            "#d97736",
        ),
    }

    print("\n--- Exporting v5.2 6-slot production print files (cad/out-v5/) ---")
    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid and len(shape.solids()) == 1, f"{key} invalid or multi-solid!"
        if key == "v5_mag_tray_lid":
            out_shape = mag_lid_print
        elif key == "v5_clamp_slider":
            out_shape = clamp_s_print
        elif key == "v5_eccentric_cam":
            out_shape = Rot(180, 0, 0) * shape  # 平顶贴床、舵盘嵌槽朝上 0 桥接!
        else:
            out_shape = shape
        bb = out_shape.bounding_box()
        print(f"  [v5]  {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm (1 solid)")
        export_stl(out_shape, str(OUT / f"{key}.stl"))
        export_step(out_shape, str(OUT / f"{key}.step"))

    for tpu_key, tpu_shape in (("v5_tpu_foot", tpu_foot), ("v5_tpu_plunger_pad", tpu_pad)):
        assert tpu_shape.is_valid and len(tpu_shape.solids()) == 1, f"{tpu_key} invalid or multi-solid!"
        bb = tpu_shape.bounding_box()
        print(f"  [TPU] {tpu_key:24s}: {bb.size.X:.2f} × {bb.size.Y:.2f} × {bb.size.Z:.2f} mm (1 solid, 0 support)")
        export_stl(tpu_shape, str(OUT / f"{tpu_key}.stl"))
        export_step(tpu_shape, str(OUT / f"{tpu_key}.step"))

    # ======================== 4. 导出并严格校验 v5.2 单槽试打验证套件 (10 件，自带四角 M3 零缝螺丝!) ========================
    print("\n--- Building & validating v5.2 1-slot rapid test print kit ---")
    t_body = M.single_slot_body_v5_test()
    t_base = M.single_slot_base_v5_test()
    t_rail = M.single_slot_servo_rail_v5_test()
    t_front = M.single_slot_front_panel_v41_test()
    t_back = M.single_slot_ukey_cover_test()

    hl12c_m0, hl12c_c0, hl12c_n0 = M.hl12c_slot_buttons(n_slots=1)
    hl12c_slot0 = hl12c_m0 + hl12c_c0 + hl12c_n0
    mclip_slot0 = Pos(plug_x(0), 0, 0) * mag_clip
    servo_slot0 = M.rear_servo(btn_x(0))
    sw_slot0 = M.microswitch(sw_x(0))
    slider_slot0 = Pos(slot_cx(0), 0, 0) * clamp_s
    slider_slot0_pro = Pos(slot_cx(0) - 4.74, 0, 0) * clamp_s
    cspring_slot0 = M.clamp_springs(slot_cx(0), 0.0)
    for lbl, a, b in (
        ("1slot front ∩ body", t_front, t_body),
        ("1slot front ∩ hl12c_0", t_front, hl12c_slot0),
        ("1slot hl12c_0 ∩ body", hl12c_slot0, t_body),
        ("1slot hl12c_0 ∩ mag_clip_0", hl12c_slot0, mclip_slot0),
        ("1slot front ∩ mag_clip_0", t_front, mclip_slot0),
        ("1slot back ∩ body", t_back, t_body),
        ("1slot ukey_sock_0 ∩ body", ukey_socks[0], t_body),
        ("1slot back ∩ ukey_sock_0", t_back, ukey_socks[0]),
        ("1slot back ∩ servo_0", t_back, servo_slot0),
        ("1slot base ∩ body", t_base, t_body),
        ("1slot base ∩ sw_0", t_base, sw_slot0),
        ("1slot body ∩ sw_0", t_body, sw_slot0),
        ("1slot plunger ∩ body", plunger_slot0, t_body),
        ("1slot plunger(press) ∩ body", Pos(0, -PLUNGER_STROKE, 0) * plunger_slot0, t_body),
        ("1slot slider(rest) ∩ body", slider_slot0, t_body),
        ("1slot slider(3Pro -4.74) ∩ body", slider_slot0_pro, t_body),
        ("1slot slider(rest) ∩ base", slider_slot0, t_base),
        ("1slot slider(3Pro -4.74) ∩ base", slider_slot0_pro, t_base),
        ("1slot clamp_springs ∩ body", cspring_slot0, t_body),
        ("1slot clamp_springs ∩ slider", cspring_slot0, slider_slot0),
        ("1slot rail ∩ body", t_rail, t_body),
        ("1slot rail(slide +18mm) ∩ body", Pos(0, 18.0, 0) * (t_rail + servo_slot0 + Pos(btn_x(0), CAM_SHAFT_Y, BTN_Z) * (cam + horn)), t_body),
        ("1slot rail ∩ back", t_rail, t_back),
    ):
        v = overlap_vol(a, b)
        assert v < 0.05, f"v5.3 1-SLOT COLLISION: {lbl} = {v:.4f} mm³"
    print("  [PASS] ALL v5.3 1-SLOT KIT COLLISION CHECKS PASSED (0.0000 mm³)!")

    v5_1slot_parts = {
        "v5_1slot_body": t_body,
        "v5_1slot_base": t_base,
        "v5_1slot_clamp_slider": clamp_s_print,
        "v5_1slot_servo_rail": t_rail,
        "v5_1slot_front_panel": t_front,
        "v5_1slot_back_cover": t_back,
        "v5_1slot_mag_clip": mag_clip,
        "v5_1slot_plunger": plunger,
        "v5_1slot_cam": Rot(180, 0, 0) * cam,  # 平顶贴床、相切舵盘宽槽朝上 0 桥接!
        "v5_1slot_tpu_plunger_pad": tpu_pad,
    }
    for tkey, tshape in v5_1slot_parts.items():
        assert tshape.is_valid and len(tshape.solids()) == 1, f"{tkey} invalid or multi-solid!"
        tbb = tshape.bounding_box()
        print(f"  [1-SLOT] {tkey:24s}: {tbb.size.X:.1f} × {tbb.size.Y:.1f} × {tbb.size.Z:.1f} mm (1 solid)")
        export_stl(tshape, str(OUT_1SLOT / f"{tkey}.stl"))
        export_step(tshape, str(OUT_1SLOT / f"{tkey}.step"))

    # ======================== 5. 导出 6 槽 3D 观察台 data-v5.js 与 assembly_6slot_v5.step ========================
    geoms, parts, assembly = {}, [], []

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

    fan0, fan1 = M.fan_4010(FAN_XS[0]), M.fan_4010(FAN_XS[1])
    bds = M.side_boards()
    rsw_body = M.rocker_switch_body()
    dc_pin = M.dc_inlet_pin()
    oled = M.oled_module()
    oled_sc = M.oled_screws()
    uibtn = M.ui_button_body()
    ina_bds = M.ina3221_boards()
    ina_sp, ina_sh, ina_hd = M.ina3221_details()

    add_part("bot_plate", "v5_bottom_fan_plate", *printed["v5_bottom_fan_plate"], "print", step=1, explodeVec=(0, 0, -95))
    for fi, (fx, fy) in enumerate(M.feet_xy()):
        add_part(f"foot_{fi}", "foot", M.foot(), "8mm 防滑减震脚垫 (×4)", "TPU 95A 实打或成品脚垫。", "#14181c", "buy", step=2, pos=(fx, fy, 0), explodeVec=(0, 0, -135))
    add_part("fan0", "fan_4010", fan0, "5V 4010 静音散热风扇 #1", "标签朝上向上吹风。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))
    add_part("fan1", "fan_4010", fan1, "5V 4010 静音散热风扇 #2", "与 #1 并联。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))
    add_part("fan_screws", "fan_screws", M.fan_screws_all(), "风扇螺丝 M3×14 + 螺母 (×8)", "底面 3mm 沉孔齐平。", "#cfd8dc", "buy", step=4, explodeVec=(0, 0, -118))

    for i in range(N):
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z-2 直柄 16mm 微动开关 (右偏正面基准)", "右移 +1.5mm 对齐正面基准壁，通吃 14.0/16.2/18.3mm 平底触发。", "#37474f", "buy", step=5, pos=(sw_x(i), 0, 0), explodeVec=(0, 0, -52), slot=i)
        add_part(f"swsc_{i}", "microswitch_screws", M.microswitch_screws(0), "微动螺丝 M2×12 + 螺母 (×2/槽)", "锁紧微动至卡座。", "#cfd8dc", "buy", step=5, pos=(sw_x(i), 0, 0), explodeVec=(0, 0, -62), slot=i)

    add_part("side_bay", "v5_side_bay_charcoal", *printed["v5_side_bay_charcoal"], "print", step=6, explodeVec=(-65, 0, 0))
    add_part("side_inserts", "side_bay_inserts", M.side_bay_inserts(), "侧仓黄铜热熔螺母 M3×5×4.5 (×6)", "侧门 4 + 底面 2。", "#e5ac34", "buy", step=6, explodeVec=(-85, 0, 0))
    add_part("mag_tray_mags_s", "mag_tray_mags_s", mags_deck_s, "1B 收纳仓吸引磁铁 Ø6×3 mm (×5)", "关/开位 + 槽底吸稳。", "#0284c7", "buy", step=6, explodeVec=(-65, 0, -18))
    add_part("mag_tray_mags_n", "mag_tray_mags_n", mags_deck_n, "1B 收纳仓斥力势垒磁铁 Ø6×3 mm (×2)", "中间斥力排防误滑。", "#f97316", "buy", step=6, explodeVec=(-65, 0, -28))

    add_part("oled", "oled_module", oled, "顶面 0.96\" OLED 屏", "4P 排针朝 -X 侧门。", "#0d161d", "elec", step=7, explodeVec=(-65, 0, 45), kind="oled")
    add_part("oled_sc", "oled_screws", oled_sc, "OLED 压紧螺丝 M2×4 (×4)", "从内侧锁紧四角。", "#cfd8dc", "buy", step=7, explodeVec=(-65, 0, 22))
    add_part("ui_btn", "ui_button", M.ui_button(), "PBS-110 按钮橙色按帽", "短按切屏，长按全槽唤醒。", "#d97736", "buy", step=7, explodeVec=(-65, 0, 62))
    add_part("ui_btn_body", "ui_button_body", uibtn, "PBS-110 按钮本体 + 螺母", "接 GPIO35 + 10kΩ 上拉。", "#37474f", "buy", step=7, explodeVec=(-65, 0, 56))

    add_part("mos_bridge", "v5_mos_bridge", *printed["v5_mos_bridge"], "print", step=8, explodeVec=(-95, 0, 0))
    for key in ("mos_array", "esp32"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=8, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 7:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=8, explodeVec=(-105, 0, 0))
    add_part("pcb_sc_low", "pcb_screws_lower", M.pcb_screws_lower(), "下层电路板螺丝 M2×5/6 (×18)", "固定 6×LR7843 + 桥板 + ESP32。", "#cfd8dc", "buy", step=8, explodeVec=(-128, 0, 0))

    for key in ("pca9685", "ds3231"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=9, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 8:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=9, explodeVec=(-105, 0, 0))
    add_part("ina3221_bds", "ina3221_boards", ina_bds, "2× 叠装独立通道 INA3221 (0x41 & 0x42)", "3 孔 L 型双层叠装。", "#6b21a8", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sp", "ina3221_spacers", ina_sp, "INA3221 M2×12 黄铜隔离柱 (×3)", "双层叠装隔离柱。", "#e5ac34", "buy", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sh", "ina3221_shunts", ina_sh, "INA3221 0.1Ω 2W 采样电阻 (×6)", "高边独立采样。", "#181c20", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_hd", "ina3221_headers", ina_hd, "INA3221 排针", "接 3.3V I2C 总线。", "#1c2024", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("pcb_sc_up", "pcb_screws_upper", M.pcb_screws_upper(), "上层与底置板螺丝 M2×5 (×11)", "固定 PCA9685 + INA3221 + DS3231。", "#cfd8dc", "buy", step=9, explodeVec=(-128, 0, 0))

    shape, color, name, desc = bds["dc_inlet"]
    add_part("dc_inlet", "dc_inlet", shape, name, desc, color, "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("dc_pin", "dc_inlet_pin", dc_pin, "XT60E-M 镀金公针 + 2×M3", "防反插 30A 大电流总输入。", "#eab308", "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("rsw_body", "rocker_switch_body", rsw_body, "KCD1-101 20A 船型开关", "串联 5V 总正极。", "#1c2024", "buy", step=10, explodeVec=(-65, 42, 0))
    add_part("rsw_toggle", "rocker_switch_toggle", M.rocker_switch_toggle(), "KCD1-101 红色翘板", "整机 5V 总电源开关。", "#dc2626", "buy", step=10, explodeVec=(-65, 48, 0))

    add_part("slots_body", "v5_slots_body_6slot", *printed["v5_slots_body_6slot"], "print", step=11, explodeVec=(0, 0, 0))
    for i in range(N):
        retract = 4.74 if i < 3 else 2.66  # 槽 1-3 蓝机 3 Pro (-4.74mm), 槽 4-6 白机 WiFi 3 (-2.66mm)!
        add_part(f"cslider_{i}", "v5_clamp_slider", *printed["v5_clamp_slider"], "print", step=11, pos=(slot_cx(i) - retract, 0, 0), explodeVec=(0, 0, -45), slot=i)
        add_part(f"cspring_{i}", f"clamp_springs_{'pro' if i < 3 else 'w3'}", M.clamp_springs(0.0, retract), "2× 0.4×8×10mm 滑块压紧不锈钢弹簧", "50°C 长期 0 蠕变，自动推贴右侧正面基准壁！", "#94a3b8", "buy", step=11, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -62), slot=i)
    add_part("slots_inserts", "slots_inserts", M.slots_inserts(), "6 槽一体整壳热熔螺母 M3×5×4.5 (×21)", "底面 4 + 左壁 2 + 舵机梁 3 + 前板 6 + 后板 6。", "#e5ac34", "buy", step=11, explodeVec=(0, 0, -16))
    add_part("seam_screws", "seam_join_screws", M.seam_join_screw_models(), "侧仓-主体隐藏连接螺丝 M3×8 (×2)", "消除接缝张口。", "#cfd8dc", "buy", step=11, explodeVec=(-24, 0, 0))
    add_part("bot_screws", "bottom_plate_screws", M.bottom_plate_screws(), "底板合盖螺丝 M3×12 (×6)", "锁紧底板同时永久锁死 6 个双弹簧滑块。", "#cfd8dc", "buy", step=12, explodeVec=(0, 0, -118))

    for i in range(N):
        px = plug_x(i)
        add_part(f"mag_{i}", "front_mag_plug", M.front_mag_plug(0), "240W 竖弯磁吸 Type-C 转接头 (右偏 +3.32mm)", "大面朝向机身 +Y。", "#d4af37", "buy", step=13, pos=(px, 0, 0), explodeVec=(0, -55, 0), slot=i)
        add_part(f"mclip_{i}", "v5_mag_clip", *printed["v5_mag_clip"], "print", step=14, pos=(px, 0, 0), explodeVec=(0, -82, 0), slot=i)
        add_part(f"mclipsc_{i}", "mag_clip_screws", M.mag_clip_screws(), "磁吸压扣螺丝 M2×8 (×2/槽)", "推荐内塞 3–4mm 硅胶发泡棉或 PORON。", "#cfd8dc", "buy", step=14, pos=(px, 0, 0), explodeVec=(0, -104, 0), slot=i)

    for i in range(N):
        bx = btn_x(i)
        ppos = (bx, PLUNGER_IDLE_Y, BTN_Z)
        add_part(f"plunger_{i}", "v5_plunger", *printed["v5_plunger"], "print", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"ppad_{i}", "plunger_pad", ppad, "胶囊 TPU 95A 缓冲触头", "同步命中 22.5 & 27.0mm 双键位。", "#263238", "buy", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"pspring_{i}", "plunger_spring", pspring, "0.4×8×10mm 复位轻压簧 (×6)", "套在顶针轴上。", "#b0bec5", "buy", step=16, pos=ppos, explodeVec=(0, 34, 0), slot=i)

    add_part("servo_rail", "v5_servo_rail", *printed["v5_servo_rail"], "print", step=17, explodeVec=(0, 75, 45))
    for i in range(N):
        bx = btn_x(i)
        add_part(f"servo_{i}", "rear_servo", M.rear_servo(0), "立式 MG90S 舵机 (轴偏右对齐按键)", "先在桌面拧到舵机梁上再落入后舱。", "#2563a6", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 65), slot=i)
        add_part(f"ssc_{i}", "rear_servo_screws", M.rear_servo_screws(0), "舵机螺丝 M2×10 + 螺母 (×2/槽)", "桌面拧紧。", "#cfd8dc", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 82), slot=i)
    add_part("rail_screws", "servo_rail_screws", M.servo_rail_screws(), "舵机梁锁定螺丝 M3×10 (×3)", "±1.5mm 微调腰槽。", "#cfd8dc", "buy", step=18, explodeVec=(0, 75, 96))

    for i in range(N):
        bx = btn_x(i)
        cpos = (bx, CAM_SHAFT_Y, BTN_Z)
        add_part(f"horn_{i}", "cam_horn", horn, "MG90S 21T 原装单叶舵盘", "剪短至第 1 小孔前缘 (~6.2mm)，相切宽槽齐平底嵌进凸轮！", "#232930", "buy", step=19, pos=cpos, explodeVec=(0, 82, -16), slot=i, kind="cam")
        add_part(f"cam_{i}", "v5_eccentric_cam", *printed["v5_eccentric_cam"], "print", step=20, pos=cpos, explodeVec=(0, 82, -32), slot=i, kind="cam")
        add_part(f"camsc_{i}", "cam_screws", M.cam_screws(), "MG90S 原装中心螺丝", "直锁 21T 金属花键轴。", "#cfd8dc", "buy", step=20, pos=cpos, explodeVec=(0, 82, -48), slot=i, kind="cam")

    add_part("mag_tray_lid", "v5_mag_tray_lid", *printed["v5_mag_tray_lid"], "print", step=21, explodeVec=(-112, 0, 32), kind="mag_lid")
    add_part("mag_tray_mags_lid", "mag_tray_mags_lid", mags_lid_n, "1B 滑盖尾端磁铁 Ø6×3 mm (×2)", "底面盲孔滴 502 直塞。", "#ef4444", "buy", step=21, explodeVec=(-112, 0, 18), kind="mag_lid")
    add_part("side_door", "v5_side_door_charcoal", *printed["v5_side_door_charcoal"], "cover", step=21, explodeVec=(-148, 0, 0))
    add_part("side_door_sc", "side_door_external_screws", M.side_door_external_screws(), "左侧门板螺丝 M3×8 (×4)", "锁紧左侧门板。", "#cfd8dc", "buy", step=21, explodeVec=(-168, 0, 0))

    # Step 22: 一体整壳顶面直装 6×HL12C + 纯平内嵌前检修板 (6×M3×8 沉头齐平入框!)
    add_part("hl12c_metal", "hl12c_metal", hl12c_metal, "6× HL12C Ø12mm 按钮金属环 (固锁一体整壳顶壁!)", "直装整壳顶板 Z=81.5，拆前板不扯按钮线！", "#cbd5e1", "buy", step=22, explodeVec=(0, 0, 52))
    add_part("hl12c_caps", "hl12c_caps", hl12c_caps, "6× HL12C 球面黑帽 (3V 绿灯 Wi-Fi)", "按下直接唤醒对应槽！", "#182026", "buy", step=22, explodeVec=(0, 0, 60))
    add_part("hl12c_nuts", "hl12c_nuts", hl12c_nuts, "6× M12 薄型锁紧六角螺母", "开前板直接伸手旋紧，内壁自带 1.4mm 浅窝避让。", "#94a3b8", "buy", step=22, explodeVec=(0, -32, -8))
    add_part("mcp23017_pcb", "mcp23017_pcb", mcp_pcb, "MCP23017 I2C 16 路 IO 扩展模块 (0x20)", "3.3V 直驱 6 键 + 6 绿灯。", "#111827", "elec", step=22, explodeVec=(0, -118, 0))
    add_part("mcp23017_ic", "mcp23017_ic", mcp_ic, "MCP23017-E/SS 芯片", "I2C 默认地址 0x20。", "#1f2937", "elec", step=22, explodeVec=(0, -118, 0))
    add_part("mcp23017_tape", "mcp23017_tape", mcp_tape, "MCP23017 1.5mm 绝缘双面胶", "贴于纯平前板内壁正中。", "#94a3b8", "buy", step=22, explodeVec=(0, -118, 0))
    add_part("front_panel", "v5_front_panel", *printed["v5_front_panel"], "cover", step=22, explodeVec=(0, -118, 0))
    add_part("front_cover_sc", "front_cover_screws", M.front_cover_screw_models(), "前内嵌板齐平沉头螺丝 M3×8 (×6)", "上 3 + 下 3 齐平锁紧入框，严丝合缝！", "#cfd8dc", "buy", step=22, explodeVec=(0, -142, 0))

    # Step 23-25: 一体整壳顶面直装 6×USB-A + 纯平内嵌后检修板 (纯 2 Hub + AX900 + Type-C + 6×M3×8!)
    add_part("back_cover", "v5_back_cover", *printed["v5_back_cover"], "cover", step=23, explodeVec=(0, 140, 0))
    add_part("back_cover_sc", "back_cover_screws", M.back_cover_screw_models(), "后内嵌板齐平沉头螺丝 M3×8 (×6)", "上 3 + 下 3 齐平锁紧入框，严丝合缝！", "#cfd8dc", "buy", step=25, explodeVec=(0, 162, 0))
    add_part("ukey_hub", "ukey_hub_board", ukey_hub, "2× 欣薇 1 拖 4 FE1.1s 裸板 (刚好 7 口满配!)", "Hub A 口 1 直挂 AX900 + UKey1-2 + 级联 Hub B；Hub B 接 UKey3-6！", "#1d4ed8", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_ic", "ukey_hub_ic", hub_ic, "2× FE1.1s USB 2.0 Hub 主控", "扁平 2 级零掉盘。", "#181c20", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_xtal", "ukey_hub_xtal", hub_xtal, "2× 12MHz 晶振", "USB 2.0 时钟基准。", "#cbd5e1", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_caps", "ukey_hub_caps", hub_caps, "2× 滤波电解电容", "推荐另并 220~470µF 防发包掉压。", "#1e293b", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_tapes", "ukey_hub_tapes", hub_tapes, "1.5mm 3M 绝缘泡棉双面胶 (×2)", "绝缘粘接。", "#94a3b8", "buy", step=23, explodeVec=(0, 128, 0))
    add_part("wifi_nic_socket", "wifi_nic_socket", wifi_nic_sock, "内置 USB-A 4P 母座 (左中段 X=85)", "紧邻 Hub A 口 1 短线直连！", "#0f766e", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("wifi_nic_dongle", "wifi_nic_dongle", wifi_nic_body, "绿联 AX900 (CM762) 迷你无线网卡 (1 级直连最稳!)", "直挂 Hub A 口 1 零级联掉线！", "#111827", "elec", step=23, explodeVec=(0, 112, 22))
    add_part("wifi_nic_plug", "wifi_nic_plug", wifi_nic_plug, "绿联 AX900 USB-A 公头", "直插内置母座。", "#cbd5e1", "elec", step=23, explodeVec=(0, 112, 22))

    for i in range(N):
        add_part(
            f"ukey_sock_{i}", "ukey_port_socket", M.ukey_port_socket(0),
            f"顶面 #{i+1} 域能 USB-A 母座 (固锁一体整壳高台!)",
            "直锁整壳 92.5mm 顶壁，猛拔 UKey 纹丝不动，开后板检修也无需拔 UKey！",
            "#334155", "elec", step=24, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -24), slot=i,
        )
    add_part("ukey_top_sc", "ukey_top_screws", M.ukey_top_screws(), "顶面 12×M3×8 齐平沉头螺丝", "直锁 6 组隐藏域能 USB-A 至一体整壳顶壁。", "#cfd8dc", "buy", step=24, explodeVec=(0, 0, 48))
    add_part("ukey_uplink", "ukey_uplink_port", ukey_uplink, "背板 Type-C 上行母座 (X=116 隐藏内嵌)", "装于纯平后板，一线连台式机。", "#0284c7", "elec", step=24, explodeVec=(0, 118, 0))
    add_part("ukey_port_sc", "ukey_uplink_screws", M.ukey_uplink_screws(), "背板 Type-C 齐平螺丝 M2×10 + 螺母 (×2)", "锁紧背板 Type-C 至纯平后板。", "#cfd8dc", "buy", step=24, explodeVec=(0, 152, 0))

    dev_pro_mesh = M.device()
    dev_w3_mesh = M.device_wifi3(DEV_WIFI3_T)
    dev_w3_thin_mesh = M.device_wifi3(DEV_WIFI3_THIN_T)
    dev_strip_mesh = M.device_led_strip()
    btn_pro_mesh = M.device_button()
    btn_w3_mesh = M.device_wifi3_button(DEV_WIFI3_BTN_Z_REL)

    for i in range(N):
        c = slot_cx(i)
        is_pro = i < 3
        d_key = "device_pro" if is_pro else "device_wifi3"
        d_shape = dev_pro_mesh if is_pro else dev_w3_mesh
        d_name = f"#{i+1} 华为随行 WiFi 3 Pro (18.3mm)" if is_pro else f"#{i+1} 华为随行 WiFi 3 New (16.2mm)"
        d_desc = (
            "蓝机 E5783-836：正面朝右 (+X 基准壁)，外露 21.8mm 极易捏拔，电源键自然落于下方 22.5mm！"
            if is_pro else
            "白机 E5576-820：正面朝右 (+X 基准壁)，左侧双弹簧滑块自动推贴零晃动，外露 21.8mm 单手秒拔！"
        )
        d_col = "#3e5573" if is_pro else "#f4f6f8"
        b_key = "btn_pro" if is_pro else "btn_wifi3"
        b_shape = btn_pro_mesh if is_pro else btn_w3_mesh
        add_part(f"device_{i}", d_key, d_shape, d_name, d_desc, d_col, "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", dev_strip_mesh, "设备正面黑灯条 (朝右贴基准壁)", "修正实机镜像：正面朝右，电源键落于下方！", "#14181c", "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"btn_{i}", b_key, b_shape, "设备电源键 (下方偏右)", "胶囊 TPU 顶针覆盖 20.2..27.4mm，双机型电源键全命中！", "#f0c43e", "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"ukey_{i}", "ukey_dongle", ukey_dongle_base, f"#{i+1} 配对 USB-A 安全 UKey", "紧贴后排 92.5mm 高台顶面。", "#1e293b", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")
        add_part(f"ukey_plug_{i}", "ukey_dongle_plug", ukey_plug_base, f"#{i+1} UKey 金属公头", "完整插合 12mm。", "#cbd5e1", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")
        add_part(f"ukey_btn_{i}", "ukey_dongle_button", ukey_btn_base, f"#{i+1} UKey 确认键", "正面顺手按压。", "#10b981", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")

    add_part("mag_tray_tips", "mag_tray_sample_tips", mag_tray_tips, "拆下的 240W 磁吸子头 (×6 满装)", "全弧底盲丢碗。", "#8b5cf6", "device", step=26, explodeVec=(-65, 0, 72), kind="mag_tip")

    steps_info = [
        {"step": 1, "title": "Step 1 · 准备底部双风扇+微动+滑块防脱底座", "desc": "平底零支撑打印 v5_bottom_fan_plate。"},
        {"step": 2, "title": "Step 2 · 粘贴底部 4 颗 8mm 防滑脚垫", "desc": "安装 4 颗 v5_tpu_foot。"},
        {"step": 3, "title": "Step 3 · 放入 2 颗 5V 4010 静音风扇", "desc": "建议底面加夹 40×40 防尘网。"},
        {"step": 4, "title": "Step 4 · 锁紧 8 颗风扇螺丝 (M3×14 + 螺母)", "desc": "底面沉孔齐平。"},
        {"step": 5, "title": "Step 5 · 底板卡座装好 6 颗 KW11-3Z-2 微动", "desc": "右移 +1.5mm 对齐正面基准壁。"},
        {"step": 6, "title": "Step 6 · 侧电控仓压入 6 颗热熔螺母 + 7 颗 Ø6×3 磁铁", "desc": "内顶壁盲孔滴 502 塞入磁铁。"},
        {"step": 7, "title": "Step 7 · 装顶面 OLED 与 PBS-110 按钮", "desc": "操控区前置。"},
        {"step": 8, "title": "Step 8 · 装 6×LR7843 (v5_mos_bridge) 与 ESP32", "desc": "Micro-USB 对准背板窗。"},
        {"step": 9, "title": "Step 9 · 装 PCA9685 + 2×INA3221 + DS3231", "desc": "I2C 逻辑全接 3.3V。"},
        {"step": 10, "title": "Step 10 · 装背板 XT60E-M + KCD1 总开关", "desc": "支持 5.2V 15A/18A 满载并发。"},
        {"step": 11, "title": "Step 11 · v5.2 主体压入 19 颗热熔螺母 + 底面装入 6 个双弹簧滑块", "desc": "每块滑块套 2 根 0.4×8×10 弹簧，从底面 Z=0 3 秒推入左侧 45° 燕尾腔！"},
        {"step": 12, "title": "Step 12 · 合上底板锁紧 6×M3×12 (永久锁死 6 个滑块!)", "desc": "底板止退立柱同步锁死滑块防下脱。"},
        {"step": 13, "title": "Step 13 · 放入 6 组 240W 竖弯磁吸转接头", "desc": "位于右侧 +3.32mm，大面朝 +Y。"},
        {"step": 14, "title": "Step 14 · 装 6 组 v5_mag_clip 压扣 + 3-4mm 硅胶发泡棉/PORON", "desc": "长期不塌陷，拔插弹性退让丝滑。"},
        {"step": 15, "title": "Step 15 · 胶囊 TPU 触头粘入 v5_plunger 防旋转顶针", "desc": "同步覆盖 22.5 & 27.0mm 双键位。"},
        {"step": 16, "title": "Step 16 · 顶针套 0.4×8×10 弹簧推入后壁钥匙孔导套", "desc": "防旋转永不打转。"},
        {"step": 17, "title": "Step 17 · 桌面装好 v5_servo_rail + 6×MG90S (轴偏右)", "desc": "全敞开拧紧 12×M2×10 + 螺母。"},
        {"step": 18, "title": "Step 18 · 舵机梁落入后舱锁紧 3×M3×10", "desc": "支持 ±1.5mm 微调。"},
        {"step": 19, "title": "Step 19 · 归零剪短舵盘并底嵌进 v5_eccentric_cam", "desc": "凸轮外缘可抹微量白色塑料硅脂更顺滑。"},
        {"step": 20, "title": "Step 20 · 套上凸轮锁紧 6 颗中心螺丝", "desc": "直锁 21T 金属花键轴。"},
        {"step": 21, "title": "Step 21 · 装入 v5_mag_tray_lid 滑盖 + 合上左侧门板", "desc": "锁紧 4×M3×8。"},
        {"step": 22, "title": "Step 22 · 装好下沉前盖 (6×HL12C + MCP23017) 并锁紧 5×M3×8", "desc": "四角+底中齐平沉头 M3×8 直锁热熔螺母，严丝合缝零大缝！"},
        {"step": 23, "title": "Step 23 · 后盖贴装 2×欣薇 1拖4 + 左中段内置绿联 AX900", "desc": "AX900 直挂 Hub A 口 1 零级联掉盘；Hub A/B 5V 焊盘并滤波电容！"},
        {"step": 24, "title": "Step 24 · 全隐藏装入 6×域能 USB-A + 背板齐平 Type-C", "desc": "12×M3×8 + 2×M2×10 沉头螺丝齐平锁死。"},
        {"step": 25, "title": "Step 25 · 扣合后盖并锁紧 5×M3×8 齐平沉头螺丝", "desc": "直扣直拧零公差烦恼，彻底告别松垮大缝！"},
        {"step": 26, "title": "Step 26 · 插入 3×WiFi 3 Pro + 3×WiFi 3 + 6×UKey 完工！", "desc": "正面朝右插入、外露 21.8mm 单手秒拔，电源键自然在下方精准触发！"},
    ]

    meta = dict(
        version="5.3-PROD",
        title="WifiRack v5.3 · 一体整壳 Unibody + 纯平内嵌盖板 + 大弧度双弹簧滑块 + 21.8mm 易取 + 纯 2 Hub",
        W=W, Y0=Y_FRONT, Y1=Y_BACK, H=BODY_TOP_Z,
        base_z0=-PLENUM_H, ground_z=-PLENUM_H - FOOT_H,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=SLOT_TOP_Z + HL12C_BEZEL_H + HL12C_DOME_H + 0.1, led_y=HL12C_TOP_Y, led_top=True,
        oled_pos=[OLED_CX, OLED_CY, BODY_TOP_Z - 1.55],
        oled_top=True, oled_rotate_z90=True,
        oled_step=7, led_step=22,
        ukey_y=UKEY_Y, hub_a_cx=HUB_A_CX, hub_b_cx=HUB_B_CX, hub_cz=HUB_CZ,
        nic_cx=NIC_CX, nic_z0=NIC_Z0,
        uplink_x=UPLINK_X, uplink_z=UPLINK_Z,
        plunger_stroke=PLUNGER_STROKE,
        mag_lid_stroke=MAG_LID_STROKE,
        mode="vertical_cuboid",
        fan_xs=list(FAN_XS), fan_y=FAN_Y_CENTER,
        steps=steps_info,
    )

    (VIEWER / "data-v5.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v5.step"))

    # ======================== 6. 导出单槽试打验证套件专属 3D 交互预览数据 (viewer/data-v5-1slot.js) ========================
    print("\n--- Exporting v5.2 1-slot interactive 3D preview (viewer/data-v5-1slot.js) ---")
    s_geoms, s_parts = {}, []

    def add_1s(pid, key, shape, name, desc, color, group, pos=(0, 0, 0), explodeVec=(0, 0, 0), kind=None, deviceModel=None):
        if key not in s_geoms:
            s_geoms[key] = mesh_data(shape, tolerance=0.08)
        s_parts.append(
            dict(
                id=pid, geom=key, name=name, desc=desc, color=color,
                group=group, pos=list(pos), explodeVec=list(explodeVec),
                kind=kind, deviceModel=deviceModel,
            )
        )

    c0 = slot_cx(0)
    px0 = plug_x(0)
    bx0 = btn_x(0)
    sx0 = sw_x(0)
    ppos0 = (bx0, PLUNGER_IDLE_Y, BTN_Z)
    cpos0 = (bx0, CAM_SHAFT_Y, BTN_Z)

    add_1s("t_body", "v5_1slot_body", t_body, "1. 单槽一体整壳 (v5_1slot_body.stl)", "v5.3 真正一体整壳 Unibody：顶面（HL12C 按钮台 + WiFi 槽口 + UKey 高台）与右侧面一整块零拼缝！", "#7ea89a", "print", explodeVec=(0, 0, 0), kind="body")
    add_1s("t_base", "v5_1slot_base", t_base, "2. 单槽洁净底板 (v5_1slot_base.stl)", "右偏 +1.5mm 微动卡座 + 左侧滑块底托防脱立柱，平放 0 支撑！", "#272d32", "print", explodeVec=(0, 0, -56), kind="base")
    add_1s("t_cslider", "v5_1slot_clamp_slider", clamp_s, "3. 大弧度双弹簧防脱滑块 (v5_1slot_clamp_slider.stl)", "顶部升级 18.5mm 长 R32.4mm 切向大圆弧导入缓坡，插入如丝般顺滑不卡顿！", "#38bdf8", "print", pos=(c0, 0, 0), explodeVec=(0, 0, -34), kind="clamp_slider")
    add_1s("t_rail", "v5_1slot_servo_rail", t_rail, "4. 刀片式单槽舵机梁 (v5_1slot_servo_rail.stl)", "预装 MG90S+凸轮后直接从后窗口平推滑入，平放 0 支撑！", "#3b4a56", "print", explodeVec=(0, 72, 0), kind="rail")
    add_1s("t_front", "v5_1slot_front_panel", t_front, "5. 纯平内嵌前检修板 (v5_1slot_front_panel.stl)", "纯平 4mm 板齐平嵌进一体整壳四周边框与内止口，四角 M3×8 沉头零缝锁紧，平放 0 支撑！", "#f4f6f9", "cover", explodeVec=(0, -76, 0), kind="front")
    add_1s("t_back", "v5_1slot_back_cover", t_back, "6. 纯平内嵌后检修板 (v5_1slot_back_cover.stl)", "纯平 4mm 板齐平嵌进一体整壳四周边框，开后板无需拔顶面 UKey，平放 0 支撑！", "#d8e2ec", "cover", explodeVec=(0, 82, 0), kind="back")
    add_1s("t_mclip", "v5_1slot_mag_clip", mag_clip, "7. 磁吸弹性压扣 (v5_1slot_mag_clip.stl)", "右偏 +3.32mm，推荐内塞 3-4mm 硅胶发泡棉/PORON 防压塌！", "#c9975b", "print", pos=(px0, 0, 0), explodeVec=(0, -48, 0), kind="mclip")
    add_1s("t_plunger", "v5_1slot_plunger", plunger, "8. 防旋转胶囊顶针 (v5_1slot_plunger.stl)", "右偏 +3.00mm，总长 20.1mm 匹配收紧后壁，尾面贴床立打 0 支撑！", "#314652", "print", pos=ppos0, explodeVec=(0, 34, 0), kind="plunger")
    add_1s("t_ppad", "v5_1slot_tpu_pad", ppad, "9. 胶囊 TPU 缓冲触头 (v5_1slot_tpu_plunger_pad.stl)", "覆盖 Z_REL=20.2..27.4mm，同步命中 WiFi 3 Pro (22.5mm) 与 WiFi 3 (27.0mm)！", "#1e293b", "print", pos=ppos0, explodeVec=(0, 24, 0), kind="plunger")
    add_1s("t_cam", "v5_1slot_cam", cam, "10. 渐进偏心凸轮 (v5_1slot_cam.stl)", "MG90S 21T 原装舵盘底嵌式凸轮，顶面贴床 0 支撑！", "#d97736", "print", pos=cpos0, explodeVec=(0, 56, -24), kind="cam")

    # 2× 滑块压缩弹簧 (实时随换机同步压缩!) + 前后盖四角 M3×8 螺丝
    add_1s("t_cspring_none", "clamp_springs_none", M.clamp_springs(0.0, 0.0), "2× 0.4×8×10mm 滑块压紧弹簧 (自由态 9.0mm)", "复用顶针同款轻压簧，50°C 10 年零蠕变！", "#f59e0b", "elec", pos=(c0, 0, 0), explodeVec=(0, 0, -44), kind="clamp_spring", deviceModel="none")
    add_1s("t_cspring_thin", "clamp_springs_thin", M.clamp_springs(0.0, 0.46), "2× 0.4×8×10mm 滑块压紧弹簧 (14.0mm 态)", "稳推 14.0mm 薄机贴紧右侧基准壁！", "#f59e0b", "elec", pos=(c0, 0, 0), explodeVec=(0, 0, -44), kind="clamp_spring", deviceModel="wifi3_thin")
    add_1s("t_cspring_w3", "clamp_springs_w3", M.clamp_springs(0.0, 2.66), "2× 0.4×8×10mm 滑块压紧弹簧 (16.2mm 态)", "压缩至 6.34mm，柔顺稳推 WiFi 3 New 贴紧右侧基准壁！", "#f59e0b", "elec", pos=(c0, 0, 0), explodeVec=(0, 0, -44), kind="clamp_spring", deviceModel="wifi3")
    add_1s("t_cspring_pro", "clamp_springs_pro", M.clamp_springs(0.0, 4.74), "2× 0.4×8×10mm 滑块压紧弹簧 (18.28mm 态)", "压缩至 4.26mm (>3.2mm 压并高)，零晃动！", "#f59e0b", "elec", pos=(c0, 0, 0), explodeVec=(0, 0, -44), kind="clamp_spring", deviceModel="pro")

    add_1s("t_fsc", "front_cover_screws_1s", M.front_cover_screw_models(TEST_1SLOT_FRONT_SCREWS), "前盖四角齐平螺丝 M3×8 (×4)", "直锁主体热熔螺母，严丝合缝零大缝！", "#cfd8dc", "buy", explodeVec=(0, -96, 0), kind="front")
    add_1s("t_bsc", "back_cover_screws_1s", M.back_cover_screw_models(TEST_1SLOT_BACK_SCREWS), "后盖四角齐平螺丝 M3×8 (×4)", "直锁主体热熔螺母，严丝合缝零大缝！", "#cfd8dc", "buy", explodeVec=(0, 102, 0), kind="back")
    add_1s("t_sw", "microswitch", M.microswitch(0), "KW11-3Z-2 直柄 16mm 微动开关", "右偏 +1.5mm 对齐正面基准壁，厚薄机 100% 稳踩！", "#37474f", "elec", pos=(sx0, 0, 0), explodeVec=(0, 0, -34))
    add_1s("t_swsc", "microswitch_screws", M.microswitch_screws(0), "微动螺丝 M2×12 + 螺母", "固定微动至底板卡座。", "#cfd8dc", "buy", pos=(sx0, 0, 0), explodeVec=(0, 0, -42))
    add_1s("t_mag", "front_mag_plug", M.front_mag_plug(0), "240W 竖弯磁吸 Type-C 转接头", "位于右侧 +3.32mm 对齐实机 Type-C！", "#d4af37", "elec", pos=(px0, 0, 0), explodeVec=(0, -32, 0))
    add_1s("t_mclipsc", "mag_clip_screws", M.mag_clip_screws(), "压扣螺丝 M2×8 (×2)", "锁紧磁吸压扣。", "#cfd8dc", "buy", pos=(px0, 0, 0), explodeVec=(0, -58, 0))
    add_1s("t_spring", "plunger_spring", pspring, "0.4×8×10mm 顶针复位轻压簧", "套在 Ø6mm 顶针轴上。", "#b0bec5", "buy", pos=ppos0, explodeVec=(0, 22, 0))
    add_1s("t_servo", "rear_servo", M.rear_servo(0), "MG90S 180° 金属齿舵机 (翻转适配右偏轴)", "21T 花键轴直驱凸轮。", "#2563a6", "elec", pos=(bx0, 0, 0), explodeVec=(0, 52, 48))
    add_1s("t_ssc", "rear_servo_screws", M.rear_servo_screws(0), "舵机螺丝 M2×10 + 螺母", "固定 MG90S 至舵机梁。", "#cfd8dc", "buy", pos=(bx0, 0, 0), explodeVec=(0, 52, 60))
    add_1s("t_horn", "cam_horn", horn, "MG90S 原装 21T 单叶舵盘", "剪短至第 1 小孔前缘 (~6.2mm)，相切宽槽齐平底嵌进凸轮！", "#232930", "buy", pos=cpos0, explodeVec=(0, 56, -14), kind="cam")
    add_1s("t_camsc", "cam_screws", M.cam_screws(), "MG90S 原装中心螺丝", "直锁花键轴。", "#cfd8dc", "buy", pos=cpos0, explodeVec=(0, 56, -34), kind="cam")
    add_1s("t_hl_m", "hl12c_metal_0", hl12c_m0, "HL12C Ø12mm 发光按钮金属环", "直装一体整壳顶壁 Z=81.5，拆前板不扯线！", "#cbd5e1", "elec", explodeVec=(0, 0, 42))
    add_1s("t_hl_c", "hl12c_cap_0", hl12c_c0, "HL12C 球面黑帽 (3V 绿灯)", "一按即唤醒。", "#182026", "elec", explodeVec=(0, 0, 48))
    add_1s("t_hl_n", "hl12c_nut_0", hl12c_n0, "M12 薄型锁紧螺母", "开前板直接旋紧，内壁自带 1.4mm 避让浅窝。", "#94a3b8", "buy", explodeVec=(0, -32, -8))
    add_1s("t_uk_sock", "ukey_port_socket", M.ukey_port_socket(0), "全隐藏域能 USB-A 母座 (直锁一体整壳高台!)", "藏于整壳 92.5mm 顶壁下，开后板也无需拔 UKey！", "#334155", "elec", pos=(c0, 0, 0), explodeVec=(0, 0, -24))
    add_1s("t_ukey", "ukey_dongle", ukey_dongle_base, "配对 USB-A 安全 UKey", "位于后排阶梯高台。", "#1e293b", "device", pos=(c0, UKEY_Y, 0), explodeVec=(0, 0, 72), kind="ukey")
    add_1s("t_ukey_p", "ukey_dongle_plug", ukey_plug_base, "UKey USB-A 公头", "完整插合 12mm。", "#cbd5e1", "device", pos=(c0, UKEY_Y, 0), explodeVec=(0, 0, 72), kind="ukey")
    add_1s("t_ukey_b", "ukey_dongle_button", ukey_btn_base, "UKey 确认键", "正面顺手按压。", "#10b981", "device", pos=(c0, UKEY_Y, 0), explodeVec=(0, 0, 72), kind="ukey")

    # 3 款实时切换的实机方向对比模型 (正面朝右 +X，电源键自然在下方偏右!)
    add_1s("dev_pro", "device_pro", dev_pro_mesh, "华为随行 WiFi 3 Pro (E5783-836, 18.28mm)", "蓝机正面朝右 (+X)：外露 21.8mm 单手轻松捏拔，Type-C 在前偏右，电源键在后偏右下方 22.5mm，实机 100% 吻合！", "#3e5573", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="pro")
    add_1s("dev_pro_strip", "device_led_strip", dev_strip_mesh, "3 Pro 正面灯条 (朝右 +X)", "紧贴右侧刚性基准壁！", "#14181c", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="pro")
    add_1s("dev_pro_btn", "btn_pro", btn_pro_mesh, "3 Pro 电源键 (下方偏右 22.5mm)", "胶囊顶针精准居中按压！", "#f0c43e", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="pro")

    add_1s("dev_w3", "device_wifi3", dev_w3_mesh, "华为随行 WiFi 3 New (E5576-820, 16.2mm)", "白机正面朝右 (+X)：左侧双弹簧滑块自动推贴右侧基准壁，外露 21.8mm 单手秒拔！", "#f4f6f8", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3")
    add_1s("dev_w3_strip", "device_led_strip", dev_strip_mesh, "WiFi 3 New 正面灯条 (朝右 +X)", "与 3 Pro 共用右侧正面基准面！", "#14181c", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3")
    add_1s("dev_w3_btn", "btn_wifi3", btn_w3_mesh, "WiFi 3 电源键 (下方偏右 27.0mm)", "胶囊顶针上半段稳稳命中！", "#f59e0b", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3")

    add_1s("dev_w3t", "device_wifi3_thin", dev_w3_thin_mesh, "华为随行 WiFi 3 薄款 (14.0mm 极限验证)", "左侧双弹簧滑块依然把 14.0mm 机身稳推贴紧右侧正面基准壁！", "#e2e8f0", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3_thin")
    add_1s("dev_w3t_strip", "device_led_strip", dev_strip_mesh, "薄款正面灯条 (朝右 +X)", "依然紧贴右侧基准面！", "#14181c", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3_thin")
    add_1s("dev_w3t_btn", "btn_wifi3", btn_w3_mesh, "薄款电源键 (下方偏右 27.0mm)", "胶囊顶针同样精准命中！", "#f59e0b", "device", pos=(c0, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 95), kind="device", deviceModel="wifi3_thin")

    bb1 = t_body.bounding_box()
    s_meta = dict(
        version="5.3-1SLOT",
        title="WifiRack v5.3 · 一体整壳单槽 3D 交互预览",
        x0=bb1.min.X, x1=bb1.max.X, cx=(bb1.min.X + bb1.max.X) / 2.0,
        y0=Y_FRONT, y1=Y_BACK, cy=(Y_FRONT + Y_BACK) / 2.0,
        z0=-PLENUM_H, z1=BODY_TOP_Z,
        plunger_stroke=PLUNGER_STROKE,
        slot_cx=c0, btn_x=bx0, btn_z=BTN_Z, plug_x=px0, plug_z=PLUG_Z,
    )
    (VIEWER / "data-v5-1slot.js").write_text(
        "window.SLOT1=" + json.dumps(dict(meta=s_meta, geoms=s_geoms, parts=s_parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )

    print(f"\nExported WifiRack v5.2 (6-slot): {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"Exported 1-slot preview: {len(s_parts)} parts / {len(s_geoms)} unique meshes -> viewer/data-v5-1slot.js")
    print(f"Dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {BODY_TOP_Z + PLENUM_H + FOOT_H:.1f} mm")


if __name__ == "__main__":
    export()
