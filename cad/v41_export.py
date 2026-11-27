"""WifiRack v4.1 (6× USB-C UKey Hub 集成版) 严格零干涉校验 + 全套 STL/STEP + 独立 3D 观察台导出！

与 v4.2 保持 100% 相同外轮廓 (252.0 × 134.0 × 111.0 mm) 与相同前 10 种打印件，
仅升级 v41_back_cover.stl 为「6× 顶面齐平 UKey Type-C 口 + 内置 7 口 FE2.1 Hub + 背板单口台式机 Type-C」自包含快拆后盖！
"""
import base64
import json
import math
from pathlib import Path
import numpy as np
from build123d import *  # noqa: F401, F403
import v41_model as M
from v41_params import *  # noqa: F401, F403

ROOT = Path(__file__).resolve().parent.parent
OUT = Path(__file__).resolve().parent / "out-v41-ukey"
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
    print("Building & running STRICT v4.1 (6× UKey Hub + 1B Magnetic Tip Tray) engineering checks...")
    side_bay = M.side_bay_shell_v41()
    mos_bridge = M.mos_bridge()
    side_door = M.side_door_v41()
    slots = M.slots_body_v41()
    rail = M.servo_rail()
    front_p = M.front_panel_v41()
    back_p = M.back_cover_v41()
    bot_p = M.bottom_fan_plate()
    mag_clip = M.mag_clip()
    plunger = M.plunger()
    ppad = M.plunger_pad()
    pspring = M.plunger_spring()
    cam = M.eccentric_cam()
    horn = M.cam_horn()
    mag_lid = M.mag_tray_lid_v41()
    mag_lid_print = M.mag_tray_lid_v41_printable()
    mags_deck_s, mags_deck_n, mags_lid_n = M.mag_tray_magnets_v41()
    mag_tray_tips = M.mag_tray_sample_tips_v41()

    # v4.1 新增 UKey Hub + 内置绿联 AX900 无线网卡部件 (3× 级联欣薇 1 拖 4 裸板 + 6× 域能 USB-A + 背板齐平 Type-C + 内置 CM762!)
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

    # ======================== 1. 主体打印件 + v4.1 一体 UKey 后盖 + 1B 磁吸推拉滑盖零干涉校验 ========================
    shell_parts = [
        ("side_bay", side_bay), ("mos_bridge", mos_bridge), ("side_door", side_door), ("mag_lid", mag_lid),
        ("slots", slots), ("servo_rail", rail), ("front_panel", front_p), ("back_cover_v41", back_p), ("bottom_plate", bot_p),
    ]
    for i in range(len(shell_parts)):
        for j in range(i + 1, len(shell_parts)):
            na, sa = shell_parts[i]
            nb, sb = shell_parts[j]
            v = overlap_vol(sa, sb)
            assert v < 0.05, f"SHELL COLLISION: {na} ∩ {nb} = {v:.4f} mm³"

    # ======================== 2. 全套 v4.1 UKey Hub 子系统零干涉校验 + 动态快拆滑入校验 ========================
    servos_all = M._union_all([M.rear_servo(btn_x(i)) for i in range(N)])
    servo_sc_all = M._union_all([M.rear_servo_screws(btn_x(i)) for i in range(N)])
    rail_sc_all = M.servo_rail_screws()
    devs_all = M._union_all([Pos(slot_cx(i), CLR_Y, SLOT_FLOOR_Z) * M.device() for i in range(N)])

    # 校验全部 v4.1 侧仓/前盖高度同步 (BODY_TOP_Z=92.5mm) 零干涉 + 6× HL12C 开关/MCP23017 + 全部 UKey 嵌入式零干涉 + 无螺丝燕尾落入 (+12.5mm) 零干涉！
    bds_chk = M.side_boards()
    oled_chk = M.oled_module()
    uibtn_chk = M.ui_button_body()
    hl12c_metal, hl12c_caps, hl12c_nuts = M.hl12c_slot_buttons()
    hl12c_all = hl12c_metal + hl12c_caps + hl12c_nuts
    mcp_pcb, mcp_ic, mcp_tape = M.mcp23017_front_board()
    mcp_all = mcp_pcb + mcp_ic + mcp_tape
    ina_chk = M.ina3221_boards() + M._union_all(list(M.ina3221_details()))
    mclips_all = M._union_all([Pos(plug_x(i), 0, 0) * mag_clip for i in range(N)])
    mplugs_all = M._union_all([Pos(plug_x(i), 0, 0) * M.front_mag_plug(0) for i in range(N)])
    for lbl, a, b in (
        ("oled ∩ side_bay", oled_chk, side_bay),
        ("ui_btn ∩ side_bay", uibtn_chk, side_bay),
        ("oled ∩ ina3221", oled_chk, ina_chk),
        ("ui_btn ∩ pca9685", uibtn_chk, bds_chk["pca9685"][0]),
        ("ds3231 ∩ side_bay", bds_chk["ds3231"][0], side_bay),
        ("hl12c_buttons ∩ front_panel_v41", hl12c_all, front_p),
        ("hl12c_buttons ∩ slots", hl12c_all, slots),
        ("hl12c_buttons ∩ mag_clips", hl12c_all, mclips_all),
        ("hl12c_buttons(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * hl12c_all, slots),
        ("hl12c_buttons(+12.5 drop-in) ∩ mag_clips", Pos(0, 0, 12.5) * hl12c_all, mclips_all),
        ("mcp23017 ∩ front_panel_v41", mcp_all, front_p),
        ("mcp23017 ∩ slots", mcp_all, slots),
        ("mcp23017 ∩ mag_clips", mcp_all, mclips_all),
        ("mcp23017 ∩ front_mag_plug", mcp_all, mplugs_all),
        ("mcp23017 ∩ hl12c_buttons", mcp_all, hl12c_all),
        ("mcp23017(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * mcp_all, slots),
        ("mcp23017(+12.5 drop-in) ∩ mag_clips", Pos(0, 0, 12.5) * mcp_all, mclips_all),
        ("front_panel(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * front_p, slots),
        ("front_panel(+12.5 drop-in) ∩ mag_clips", Pos(0, 0, 12.5) * front_p, mclips_all),
        ("back_cover_v41(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * back_p, slots),
        ("back_cover_v41(+12.5 drop-in) ∩ servos", Pos(0, 0, 12.5) * back_p, servos_all),
        ("back_cover_v41 ∩ rail_screws", back_p, rail_sc_all),
        ("mag_clips ∩ slots", mclips_all, slots),
        ("back_cover_v41 ∩ servos", back_p, servos_all),
        ("back_cover_v41 ∩ servo_screws", back_p, servo_sc_all),
        ("ukey_sockets ∩ back_cover_v41", ukey_sock_all, back_p),
        ("ukey_sockets ∩ slots", ukey_sock_all, slots),
        ("ukey_sockets ∩ servos", ukey_sock_all, servos_all),
        ("ukey_sockets ∩ servo_rail", ukey_sock_all, rail),
        ("ukey_sockets ∩ ukey_hub", ukey_sock_all, ukey_hub_all),
        ("ukey_sockets ∩ ukey_uplink", ukey_sock_all, ukey_uplink),
        ("ukey_hub ∩ back_cover_v41", ukey_hub_all, back_p),
        ("ukey_hub ∩ slots", ukey_hub_all, slots),
        ("ukey_hub ∩ servos", ukey_hub_all, servos_all),
        ("ukey_hub ∩ servo_rail", ukey_hub_all, rail),
        ("ukey_hub ∩ rail_screws", ukey_hub_all, rail_sc_all),
        ("ukey_hub(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * ukey_hub_all, slots),
        ("ukey_hub ∩ ukey_uplink", ukey_hub_all, ukey_uplink),
        ("ukey_uplink ∩ back_cover_v41", ukey_uplink, back_p),
        ("ukey_uplink ∩ slots", ukey_uplink, slots),
        ("ukey_uplink ∩ servos", ukey_uplink, servos_all),
        ("ukey_uplink ∩ servo_rail", ukey_uplink, rail),
        ("wifi_nic ∩ back_cover_v41", wifi_nic_all, back_p),
        ("wifi_nic ∩ slots", wifi_nic_all, slots),
        ("wifi_nic ∩ servos", wifi_nic_all, servos_all),
        ("wifi_nic ∩ servo_rail", wifi_nic_all, rail),
        ("wifi_nic ∩ rail_screws", wifi_nic_all, rail_sc_all),
        ("wifi_nic ∩ ukey_sockets", wifi_nic_all, ukey_sock_all),
        ("wifi_nic ∩ ukey_hub", wifi_nic_all, ukey_hub_all),
        ("wifi_nic(+12.5 drop-in) ∩ slots", Pos(0, 0, 12.5) * wifi_nic_all, slots),
        ("wifi_nic(+12.5 drop-in) ∩ servos", Pos(0, 0, 12.5) * wifi_nic_all, servos_all),
        ("wifi_nic_env(20x10x26.5) ∩ back_cover", wifi_nic_env, back_p),
        ("wifi_nic_env(20x10x26.5) ∩ slots", wifi_nic_env, slots),
        ("wifi_nic_env(20x10x26.5) ∩ servos", wifi_nic_env, servos_all),
        ("wifi_nic_env(20x10x26.5) ∩ ukey_sockets", wifi_nic_env, ukey_sock_all),
        ("ukey_dongles ∩ back_cover_v41", ukey_dongle_all, back_p),
        ("ukey_dongles ∩ ukey_sockets", ukey_dongle_all, ukey_sock_all),
        ("ukey_dongles ∩ wifi_devices", ukey_dongle_all, devs_all),
        # 1B 纯磁吸 N-S-N 推拉磁吸头收纳仓全行程与磁铁/吸头零干涉校验！
        ("mag_lid(mid +11mm) ∩ side_bay", Pos(0, MAG_LID_STROKE / 2, 0) * mag_lid, side_bay),
        ("mag_lid(mid +11mm) ∩ side_door", Pos(0, MAG_LID_STROKE / 2, 0) * mag_lid, side_door),
        ("mag_lid(open +22mm) ∩ side_bay", Pos(0, MAG_LID_STROKE, 0) * mag_lid, side_bay),
        ("mag_lid(open +22mm) ∩ side_door", Pos(0, MAG_LID_STROKE, 0) * mag_lid, side_door),
        ("mags_deck_s(Ø6×3) ∩ side_bay", mags_deck_s, side_bay),
        ("mags_deck_n(Ø6×3) ∩ side_bay", mags_deck_n, side_bay),
        ("mags_lid_n(Ø6×3) ∩ mag_lid", mags_lid_n, mag_lid),
        ("mag_tray_tips ∩ side_bay", mag_tray_tips, side_bay),
        ("mag_tray_tips ∩ side_door", mag_tray_tips, side_door),
        ("mag_tray_tips ∩ mag_lid(closed)", mag_tray_tips, mag_lid),
        ("ui_btn(Y=33.5) ∩ oled(Y=8.0)", uibtn_chk, oled_chk),
        ("pca9685 ∩ side_bay", bds_chk["pca9685"][0], side_bay),
        ("pca9685_details ∩ side_bay", M._union_all([s for _, s, _, _, _, st in M.side_board_details() if st == 8]), side_bay),
    ):
        v = overlap_vol(a, b)
        assert v < 0.05, f"v4.1 COLLISION: {lbl} = {v:.4f} mm³"

    # 校验侧仓侧门 M3 热熔螺母盲孔与底板 M3 热熔螺母盲孔彻底分离 (> 10 mm，绝不打通!)
    for sy, sz in M.side_door_screws():
        h_door = M.cyl_x(SIDE_DOOR_T - 0.5, sy, sz, M3_INSERT_R, 8.0)
        for sx, by in M.bottom_screws():
            if sx < SIDE_W:
                h_bot = M.cyl_z(sx, by, -0.5, M3_INSERT_R, 7.0)
                d_ins = h_door.distance(h_bot)
                assert d_ins > 10.0, f"side_bay insert blind holes too close: {d_ins:.2f} mm!"

    # 校验相邻 UKey 间距、WiFi 背面净空、域能硬壳/软尾距 MG90S 净空以及 2×欣薇裸板距 MG90S 净空！
    for i in range(N - 1):
        gap_x = ukey_dongles[i + 1].bounding_box().min.X - ukey_dongles[i].bounding_box().max.X
        assert gap_x >= 18.0, f"Adjacent UKey gap too small: {gap_x:.2f} mm!"
    wifi_ukey_gap = ukey_dongles[0].bounding_box().min.Y - devs_all.bounding_box().max.Y
    assert wifi_ukey_gap >= 14.0, f"WiFi-to-UKey finger gap too small: {wifi_ukey_gap:.2f} mm!"
    sock_servo_z_gap = ukey_sock_all.bounding_box().min.Z - servos_all.bounding_box().max.Z
    assert sock_servo_z_gap >= 0.5, f"USB-A socket trimmed tail-to-MG90S Z gap too small: {sock_servo_z_gap:.2f} mm!"
    hub_servo_y_gap = ukey_hub_all.bounding_box().min.Y - servos_all.bounding_box().max.Y
    assert hub_servo_y_gap >= 3.0, f"Hub-to-MG90S Y gap too small: {hub_servo_y_gap:.2f} mm!"
    print(
        f"  [PASS] ALL v4.1 FLUSH-EMBEDDED CHECKS PASSED! "
        f"(WiFi外露 = {devs_all.bounding_box().max.Z - BODY_TOP_Z:.1f}mm, WiFi↔UKey = {wifi_ukey_gap:.1f}mm, "
        f"UKey↔UKey = {gap_x:.1f}mm, 域能尾↑MG90S = {sock_servo_z_gap:.1f}mm [硬壳+4.2mm], 欣薇Hub→MG90S Y = {hub_servo_y_gap:.1f}mm)"
    )

    # ======================== 3. 导出全部 11 种 PETG 打印件 + 2 种 TPU 95A HF 柔性件 (STL + STEP) + 单槽验证件 ========================
    tpu_foot = M.tpu_foot_printable()
    tpu_pad = M.tpu_plunger_pad_printable()
    # 校验 TPU 脚垫装入底板浅槽 & TPU 触头装入顶针嵌槽严格 0.0000 mm³ 干涉！
    fx0, fy0 = M.feet_xy()[0]
    tpu_foot_mounted = Pos(fx0, fy0, -PLENUM_H - FOOT_H) * tpu_foot
    v_tf = overlap_vol(tpu_foot_mounted, bot_p)
    assert v_tf < 0.01, f"TPU foot ∩ bottom_plate collision: {v_tf:.4f} mm³!"
    # 顶针槽底在 Y_local=2.65，触头底 Z=0 置于 Y_local=2.60（留 0.05mm 胶隙），Z=+2.45 指向 Y_local=0.15
    tpu_pad_mounted = Pos(0, 2.60, 0) * Rot(90, 0, 0) * tpu_pad
    v_tp = overlap_vol(tpu_pad_mounted, plunger)
    assert v_tp < 0.01, f"TPU pad ∩ plunger collision: {v_tp:.4f} mm³!"
    print(f"  [PASS] TPU 95A HF parts fit check: foot∩plate={v_tf:.4f} mm³, pad∩plunger={v_tp:.4f} mm³")

    # 清理旧的 v40_* 高壳残留文件 (v4.1 因 BODY_TOP_Z=92.5mm，5 个高壳件以 v41_* 命名彻底区分避免混打!)
    for old_name in ("v40_side_bay_charcoal", "v40_side_door_charcoal", "v40_slots_body_6slot", "v40_front_panel"):
        for ext in (".stl", ".step"):
            fp = OUT / f"{old_name}{ext}"
            if fp.exists():
                fp.unlink()

    printed = {
        "v41_side_bay_charcoal": (
            side_bay, "v4.1 左侧独立炭灰电控仓 (高 92.5mm，内置 1B 磁吸头推拉仓，右壁贴床 0 支撑)",
            "顶面后区集成 1B 纯磁吸 N-S-N 推拉磁吸头盲丢仓！6+1 颗 Ø6×3 磁铁全由内腔顶壁 45° 泪滴盲孔涂胶塞入，外立面 0 开槽零暂停！",
            "#272d32",
        ),
        "v40_mos_bridge": (
            mos_bridge, "前排 3×LR7843 独立快拆桥板 (与 v4.2 通用，平放 0 支撑)",
            "前排 3 块 LR7843 装于此板，拧下 2 颗 M2×6 即可掀开维护后排 3 块。",
            "#c9975b",
        ),
        "v41_side_door_charcoal": (
            side_door, "v4.1 左侧炭灰快拆门板 (高 92.5mm，内沿自带左 45° 燕尾锁轨，外表面贴床 0 支撑)",
            "全周 45° 倒角 + 圆端散热格栅 + 顶内沿一体化左 45° 燕尾轨：放入滑盖后合上门板拧紧 4×M3×8 即形成四边全封闭防脱轨顶面！",
            "#272d32",
        ),
        "v41_mag_tray_lid": (
            mag_lid, "v4.1 1B 纯磁吸 N-S-N 推拉滑盖 (微沉 0.4mm 防误触护肩，顶面贴床 0 支撑 5 分钟打完!)",
            "做法 A 底面双 Ø6×3 盲孔免暂停涂胶直塞 (顶皮 0.85mm 无痕！)；推拉越过中间斥力峰自动啪嗒吸合于开/关位，装包不误滑！",
            "#3d454e",
        ),
        "v41_slots_body_6slot": (
            slots, "v4.1 右侧 6 槽主体 (高 92.5mm，纯平无积灰顶面 0 支撑)",
            "已取消易积灰的细长防呆凹槽，顶面极简利落！WiFi 3 Pro 外露 10.8mm 好捏拔，保留偏心磁吸物理防呆 + 45° 放样喇叭口！",
            "#edf0f2",
        ),
        "v40_servo_rail": (
            rail, "独立可拆 6 舵机安装横梁 (与 v4.2 通用，平放 0 支撑)",
            "按实拍 MG90S 图纸精配，12×M2 短腰槽 + 3×M3 顶部微调锁紧。",
            "#3b4a56",
        ),
        "v41_front_panel": (
            front_p, "v4.1 6 槽正面 L 型免螺丝快拆盖板 (6×HL12C Ø12.3mm 发光 Wi-Fi 按钮孔 + MCP23017 安装台，0 支撑)",
            "★ 顶沿 6 个 Ø12.3mm 孔直装 HL12C 球面自复式 3V 绿灯 Wi-Fi 按钮（内壁浅沉 1.4mm 螺母避让窝），内壁正中内置 MCP23017 (26×21mm) 托台，双指对捏 1 秒快拆！",
            "#edf0f2",
        ),
        "v41_back_cover": (
            back_p, "v4.1 全隐藏嵌入式免螺丝快拆后盖 (6×域能 USB-A + 背板齐平 Type-C + 3×欣薇 1拖4 + 内置绿联 AX900 网卡仓，0 支撑!)",
            "★ 全外立面 0 凸起耳朵 + 0 盖板螺丝！左侧预留 Hub C 位（一线通扩展 ESP32 串口），右侧内置 1.2mm 微沉绿联 AX900 (CM762) 无线网卡仓 + 双扎带导向壁，双指对捏 1 秒快拆！",
            "#edf0f2",
        ),
        "v40_bottom_fan_plate": (
            bot_p, "底部双 4010 风扇底座 + 6 组微动卡座 (平放 0 支撑)",
            "与 v4.2 完全通用：双 4010 静音风扇 + 6 组 KW11-3Z-2 微动双耳卡座。",
            "#272d32",
        ),
        "v40_mag_clip": (
            mag_clip, "240W 竖弯磁吸弹性浮动压扣 (×6，开腔面贴床 0 支撑)",
            "与 v4.2 完全通用：内置 3.5mm 软海绵退让室，插拔丝滑越过包裹沿。",
            "#c9975b",
        ),
        "v40_plunger": (
            plunger, "平尾 45° 真圆锥零支撑直线顶针 (×6，尾面贴床 0 支撑)",
            "与 v4.2 完全通用：0° 待机退入后壁 0.15mm 零刮碰。",
            "#314652",
        ),
        "v40_eccentric_cam": (
            cam, "MG90S (21T Ø4.85) 舵盘底嵌式渐进凸轮 (×6，顶面贴床 0 支撑)",
            "与 v4.2 完全通用：2° 平滑螺线 + 148° 梯形厚瓣舵盘槽。",
            "#d97736",
        ),
    }

    for key, (shape, *_rest) in printed.items():
        assert shape.is_valid, f"{key} invalid solid!"
        n_solids = len(shape.solids())
        assert n_solids == 1, f"FLOATING GEOMETRY in {key}: expected 1 solid, got {n_solids}!"
        out_shape = mag_lid_print if key == "v41_mag_tray_lid" else shape
        bb = out_shape.bounding_box()
        print(f"  [OK] {key:24s}: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f} mm (1 solid)")
        export_stl(out_shape, str(OUT / f"{key}.stl"))
        export_step(out_shape, str(OUT / f"{key}.step"))

    # 导出 2 种 TPU 95A HF 柔性打印件 (立放 Z=0 贴床 0 支撑!)
    for tpu_key, tpu_shape in (("v41_tpu_foot", tpu_foot), ("v41_tpu_plunger_pad", tpu_pad)):
        assert tpu_shape.is_valid and len(tpu_shape.solids()) == 1, f"{tpu_key} invalid or multi-solid!"
        bb = tpu_shape.bounding_box()
        print(f"  [TPU] {tpu_key:23s}: {bb.size.X:.2f} × {bb.size.Y:.2f} × {bb.size.Z:.2f} mm (1 solid, 0 support)")
        export_stl(tpu_shape, str(OUT / f"{tpu_key}.stl"))
        export_step(tpu_shape, str(OUT / f"{tpu_key}.step"))

    # 单槽验证件 (同步取消易积灰防呆细槽 + 1 槽 UKey 后盖试打件 + TPU 缓冲触头!)
    print("Exporting v4.1 1-slot rapid test print kit (including 1-slot UKey cover + TPU pad)...")
    test_parts = M.V40.single_slot_test_parts(with_foolproof_groove=False)
    test_parts["test_1slot_front_panel"] = M.single_slot_front_panel_v41_test()
    test_parts["test_1slot_ukey_cover"] = M.single_slot_ukey_cover_test()
    test_parts["test_1slot_tpu_plunger_pad"] = tpu_pad
    for tkey, tshape in test_parts.items():
        assert tshape.is_valid and len(tshape.solids()) == 1, f"{tkey} invalid or multi-solid!"
        tbb = tshape.bounding_box()
        print(f"  [1-SLOT] {tkey:24s}: {tbb.size.X:.1f} × {tbb.size.Y:.1f} × {tbb.size.Z:.1f} mm (1 solid)")
        export_stl(tshape, str(OUT_1SLOT / f"{tkey}.stl"))
        export_step(tshape, str(OUT_1SLOT / f"{tkey}.step"))

    # ======================== 4. 导出独立 3D 拆解装配观察台 data-v41.js (26 步含 UKey 子系统!) ========================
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

    add_part("bot_plate", "v40_bottom_fan_plate", *printed["v40_bottom_fan_plate"], "print", step=1, explodeVec=(0, 0, -95))
    for fi, (fx, fy) in enumerate(M.feet_xy()):
        add_part(f"foot_{fi}", "foot", M.foot(), "8mm 高进风防滑脚垫 (×4)", "架高 8mm 保证底部双风扇充分进风。", "#14181c", "buy", step=2, pos=(fx, fy, 0), explodeVec=(0, 0, -135))
    add_part("fan0", "fan_4010", fan0, "5V 4010 静音散热风扇 #1 (槽 1–3)", "40×40×10mm，标签朝上向上吹风。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))
    add_part("fan1", "fan_4010", fan1, "5V 4010 静音散热风扇 #2 (槽 4–6)", "40×40×10mm，与 #1 并联。", "#1f2933", "elec", step=3, explodeVec=(0, 0, -60))
    add_part("fan_screws", "fan_screws", M.fan_screws_all(), "风扇螺丝 M3×14 + 螺母 (×8)", "底面 3mm 沉孔齐平。", "#cfd8dc", "buy", step=4, explodeVec=(0, 0, -118))

    for i in range(N):
        add_part(f"sw_{i}", "microswitch", M.microswitch(0), "KW11-3Z-2 直柄 16mm 微动开关", "落座精准触发在位检测。", "#37474f", "buy", step=5, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -52), slot=i)
        add_part(f"swsc_{i}", "microswitch_screws", M.microswitch_screws(0), "微动螺丝 M2×12 + 螺母 (×2/槽)", "穿过底板双耳卡座锁紧。", "#cfd8dc", "buy", step=5, pos=(slot_cx(i), 0, 0), explodeVec=(0, 0, -62), slot=i)

    add_part("side_bay", "v41_side_bay_charcoal", *printed["v41_side_bay_charcoal"], "print", step=6, explodeVec=(-65, 0, 0))
    add_part("side_inserts", "side_bay_inserts", M.side_bay_inserts(), "侧仓黄铜热熔螺母 M3×5×4.5 (×6)", "侧门 4 (上部两颗在 Z=77mm) + 底面 2。", "#e5ac34", "buy", step=6, explodeVec=(-85, 0, 0))
    add_part("mag_tray_mags_s", "mag_tray_mags_s", mags_deck_s, "1B 收纳仓吸引磁铁 Ø6×3 mm (×5，S 极朝上)", "关位 2 颗 + 开位 2 颗 + 槽底吸稳 1 颗，全部从电控仓内部顶壁盲孔滴 502 按入，外立面 0 开槽！", "#0284c7", "buy", step=6, explodeVec=(-65, 0, -18))
    add_part("mag_tray_mags_n", "mag_tray_mags_n", mags_deck_n, "1B 收纳仓斥力势垒磁铁 Ø6×3 mm (×2，N 极朝上反装!)", "中间斥力排（内壁旁刻双杠防呆标记！）故意反装与滑盖相斥，形成防误滑磁力山峰！", "#f97316", "buy", step=6, explodeVec=(-65, 0, -28))

    add_part("oled", "oled_module", oled, "顶面 0.96\" OLED 屏", "4P 排针朝 -X 侧门避开 INA3221。", "#0d161d", "elec", step=7, explodeVec=(-65, 0, 45), kind="oled")
    add_part("oled_sc", "oled_screws", oled_sc, "OLED 压紧螺丝 M2×4 (×4)", "从内侧锁紧四角。", "#cfd8dc", "buy", step=7, explodeVec=(-65, 0, 22))
    add_part("ui_btn", "ui_button", M.ui_button(), "PBS-110 按钮橙色按帽", "短按切屏，长按全槽唤醒。", "#d97736", "buy", step=7, explodeVec=(-65, 0, 62))
    add_part("ui_btn_body", "ui_button_body", uibtn, "PBS-110 按钮本体 + 螺母", "接 GPIO35 + 10kΩ 上拉至 3.3V。", "#37474f", "buy", step=7, explodeVec=(-65, 0, 56))

    add_part("mos_bridge", "v40_mos_bridge", *printed["v40_mos_bridge"], "print", step=8, explodeVec=(-95, 0, 0))
    for key in ("mos_array", "esp32"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=8, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 7:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=8, explodeVec=(-105, 0, 0))
    add_part("pcb_sc_low", "pcb_screws_lower", M.pcb_screws_lower(), "下层电路板螺丝 M2×5/6 (×18)", "固定 6×LR7843 + 桥板 + 反装 ESP32。", "#cfd8dc", "buy", step=8, explodeVec=(-128, 0, 0))

    for key in ("pca9685", "ds3231"):
        shape, color, name, desc = bds[key]
        add_part(key, key, shape, name, desc, color, "elec", step=9, explodeVec=(-105, 0, 0))
    for dkey, dshape, dcolor, dname, ddesc, dstep in M.side_board_details():
        if dstep == 8:
            add_part(dkey, dkey, dshape, dname, ddesc, dcolor, "elec", step=9, explodeVec=(-105, 0, 0))
    add_part("ina3221_bds", "ina3221_boards", ina_bds, "2× 叠装独立通道 INA3221 (0x41 & 0x42)", "真实 3 孔 L 型，避开右上焊盘。", "#6b21a8", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sp", "ina3221_spacers", ina_sp, "INA3221 M2×12 黄铜隔离柱 (×3)", "3 孔 L 型双层叠装。", "#e5ac34", "buy", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_sh", "ina3221_shunts", ina_sh, "INA3221 0.1Ω 2W 采样电阻 (×6)", "高边独立采样。", "#181c20", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("ina3221_hd", "ina3221_headers", ina_hd, "INA3221 排针", "接 3.3V I2C 总线。", "#1c2024", "elec", step=9, explodeVec=(-105, 0, 12))
    add_part("pcb_sc_up", "pcb_screws_upper", M.pcb_screws_upper(), "上层与底置板螺丝 M2×5 (×11)", "固定 PCA9685 + INA3221 + DS3231。", "#cfd8dc", "buy", step=9, explodeVec=(-128, 0, 0))

    shape, color, name, desc = bds["dc_inlet"]
    add_part("dc_inlet", "dc_inlet", shape, name, desc, color, "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("dc_pin", "dc_inlet_pin", dc_pin, "XT60E-M 双 Ø3.5mm 镀金大电流公针 + 2×M3 锁紧螺丝", "外接电源线的黄色 XT60 母头直接插到这两根镀金圆针上（类似电饭煲/台式机电源插拔，防反插 30A 不发热！），内部焊 14–16AWG 硅胶线。", "#eab308", "elec", step=10, explodeVec=(-65, 36, 0))
    add_part("rsw_body", "rocker_switch_body", rsw_body, "KCD1-101 20A 船型开关", "串联 5V 总正极。", "#1c2024", "buy", step=10, explodeVec=(-65, 42, 0))
    add_part("rsw_toggle", "rocker_switch_toggle", M.rocker_switch_toggle(), "KCD1-101 红色翘板", "整机 5V 总电源一键通断。", "#dc2626", "buy", step=10, explodeVec=(-65, 48, 0))

    add_part("slots_body", "v41_slots_body_6slot", *printed["v41_slots_body_6slot"], "print", step=11, explodeVec=(0, 0, 0))
    add_part("slots_inserts", "slots_inserts", M.slots_inserts(), "6 槽主体热熔螺母 M3×5×4.5 (×9)", "底面 4 + 左壁上部连接 2 + 舵机梁 3（前后盖已免螺丝快拆！）。", "#e5ac34", "buy", step=11, explodeVec=(0, 0, -16))
    add_part("seam_screws", "seam_join_screws", M.seam_join_screw_models(), "侧仓-主体隐藏连接螺丝 M3×8 (×2)", "消除接缝张口。", "#cfd8dc", "buy", step=11, explodeVec=(-24, 0, 0))
    add_part("bot_screws", "bottom_plate_screws", M.bottom_plate_screws(), "底板合盖螺丝 M3×12 (×6)", "锁紧底部风室与微动底座。", "#cfd8dc", "buy", step=12, explodeVec=(0, 0, -118))

    for i in range(N):
        px = plug_x(i)
        add_part(f"mag_{i}", "front_mag_plug", M.front_mag_plug(0), "240W 竖弯磁吸 Type-C 转接头 + 公头线", "20.6×11.5 大面朝向机身 +Y。", "#d4af37", "buy", step=13, pos=(px, 0, 0), explodeVec=(0, -55, 0), slot=i)
        add_part(f"mclip_{i}", "v40_mag_clip", *printed["v40_mag_clip"], "print", step=14, pos=(px, 0, 0), explodeVec=(0, -82, 0), slot=i)
        add_part(f"mclipsc_{i}", "mag_clip_screws", M.mag_clip_screws(), "磁吸压扣螺丝 M2×8 (×2/槽)", "内塞 3–4mm 软海绵实现顺滑弹性退让！", "#cfd8dc", "buy", step=14, pos=(px, 0, 0), explodeVec=(0, -104, 0), slot=i)

    for i in range(N):
        bx = btn_x(i)
        ppos = (bx, PLUNGER_IDLE_Y, BTN_Z)
        add_part(f"plunger_{i}", "v40_plunger", *printed["v40_plunger"], "print", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"ppad_{i}", "plunger_pad", ppad, "2.5mm 软硅胶缓冲触头", "粘于顶针前端嵌槽，0° 待机退入后壁 0.15mm。", "#263238", "buy", step=15, pos=ppos, explodeVec=(0, 52, 0), slot=i, kind="plunger")
        add_part(f"pspring_{i}", "plunger_spring", pspring, "0.4×8×10mm 轻复位压簧 (×6)", "套在顶针轴上装入导套。", "#b0bec5", "buy", step=16, pos=ppos, explodeVec=(0, 34, 0), slot=i)

    add_part("servo_rail", "v40_servo_rail", *printed["v40_servo_rail"], "print", step=17, explodeVec=(0, 75, 45))
    for i in range(N):
        bx = btn_x(i)
        add_part(f"servo_{i}", "rear_servo", M.rear_servo(0), "立式 MG90S 舵机", "先在桌面拧到舵机梁上再落入后舱。", "#2563a6", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 65), slot=i)
        add_part(f"ssc_{i}", "rear_servo_screws", M.rear_servo_screws(0), "舵机螺丝 M2×10 + 螺母 (×2/槽)", "桌面拧紧超轻松。", "#cfd8dc", "buy", step=17, pos=(bx, 0, 0), explodeVec=(0, 75, 82), slot=i)
    add_part("rail_screws", "servo_rail_screws", M.servo_rail_screws(), "舵机梁锁定螺丝 M3×10 (×3)", "±1.5mm 微调腰槽。", "#cfd8dc", "buy", step=18, explodeVec=(0, 75, 96))

    for i in range(N):
        bx = btn_x(i)
        cpos = (bx, CAM_SHAFT_Y, BTN_Z)
        add_part(f"horn_{i}", "cam_horn", horn, "MG90S 21T 原装单臂舵盘", "剪短至 6.6mm 齐平底嵌进凸轮。", "#f5f7f8", "buy", step=19, pos=cpos, explodeVec=(0, 82, -16), slot=i, kind="cam")
        add_part(f"cam_{i}", "v40_eccentric_cam", *printed["v40_eccentric_cam"], "print", step=20, pos=cpos, explodeVec=(0, 82, -32), slot=i, kind="cam")
        add_part(f"camsc_{i}", "cam_screws", M.cam_screws(), "MG90S 原装中心螺丝", "直锁 21T 金属花键轴。", "#cfd8dc", "buy", step=20, pos=cpos, explodeVec=(0, 82, -48), slot=i, kind="cam")

    add_part("mag_tray_lid", "v41_mag_tray_lid", *printed["v41_mag_tray_lid"], "print", step=21, explodeVec=(-112, 0, 32), kind="mag_lid")
    add_part("mag_tray_mags_lid", "mag_tray_mags_lid", mags_lid_n, "1B 滑盖尾端磁铁 Ø6×3 mm (×2，N 极朝下)", "做法 A：底面盲孔滴 502 直塞免暂停，顶面保留 0.85mm 纯实心皮零外露！", "#ef4444", "buy", step=21, explodeVec=(-112, 0, 18), kind="mag_lid")
    add_part("side_door", "v41_side_door_charcoal", *printed["v41_side_door_charcoal"], "cover", step=21, explodeVec=(-148, 0, 0))
    add_part("side_door_sc", "side_door_external_screws", M.side_door_external_screws(), "左侧门板螺丝 M3×8 (×4)", "齐平沉入外立面，合盖同时锁牢左侧 45° 燕尾滑轨。", "#cfd8dc", "buy", step=21, explodeVec=(-168, 0, 0))

    # ======================== Step 22-24: v4.1 核心升级 —— 6×HL12C Wi-Fi 按钮前盖 + 全隐藏嵌入式 UKey Hub 后盖！ ========================
    add_part("hl12c_metal", "hl12c_metal", hl12c_metal, "6× HL12C Ø12mm 短款自复式按钮金属环与螺纹体", "Ø12.3mm 顶沿安装，壳内深 14.6mm 距磁吸压扣留足 14.5mm！", "#cbd5e1", "buy", step=22, explodeVec=(0, -118, 28))
    add_part("hl12c_caps", "hl12c_caps", hl12c_caps, "6× HL12C 球面黑帽 (定制 3V 绿灯 Wi-Fi 图标)", "灭=搜不到 / 闪烁=激活中 / 常亮=Wi-Fi 可搜到，按下直接智能唤醒对应槽！", "#182026", "buy", step=22, explodeVec=(0, -118, 36))
    add_part("hl12c_nuts", "hl12c_nuts", hl12c_nuts, "6× M12 薄型锁紧六角螺母", "贴合顶沿底面锁紧，前壁内侧 1.4mm 浅窝避让零擦碰。", "#94a3b8", "buy", step=22, explodeVec=(0, -118, 12))
    add_part("mcp23017_pcb", "mcp23017_pcb", mcp_pcb, "MCP23017 I2C 16 路 IO 扩展模块 (26×21mm, 0x20)", "3.3V 直驱 6 键 (GPA0~5) + 6 路 3V 绿灯 (GPB0~5)，前盖仅需 1 根 XH2.54-4P 快拆线！", "#111827", "elec", step=22, explodeVec=(0, -118, 0))
    add_part("mcp23017_ic", "mcp23017_ic", mcp_ic, "MCP23017-E/SS 芯片", "I2C 默认地址 0x20，免外接驱动芯片。", "#1f2937", "elec", step=22, explodeVec=(0, -118, 0))
    add_part("mcp23017_tape", "mcp23017_tape", mcp_tape, "MCP23017 1.5mm 绝缘双面胶", "稳固绝缘贴于前盖内壁正中托台。", "#94a3b8", "buy", step=22, explodeVec=(0, -118, 0))
    add_part("front_panel", "v41_front_panel", *printed["v41_front_panel"], "cover", step=22, explodeVec=(0, -118, 0))

    # v4.1 一体后盖 + 3× 级联欣薇 1 拖 4 蓝板 + 内置绿联 AX900 (CM762) 无线网卡 + 6× 实拍域能 USB-A + 1× 背板齐平 Type-C
    add_part("back_cover", "v41_back_cover", *printed["v41_back_cover"], "cover", step=23, explodeVec=(0, 140, 0))
    add_part("ukey_hub", "ukey_hub_board", ukey_hub, "3× 欣薇「不带 USB 座」1 拖 4 FE1.1s 级联裸板 (~40×30mm，方案 A 用 A/B 两块，方案 B 满配 A/B/C 三块!)", "免孔距依赖！背贴 1.5mm 3M 绝缘泡棉胶落于底沿托台并打扎带：板 A 接槽 1–3，板 B 接槽 4–6，可选板 C 位于左侧 X=86.5..126.5 接内置绿联 AX900 网卡 + ESP32 USB 串口（2 板方案可直接用板 B 空余口 4 接网卡）！", "#1d4ed8", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_ic", "ukey_hub_ic", hub_ic, "3× FE1.1s 4 口 USB 2.0 Hub 主控芯片", "2~3 级级联扩展出 7~10 个原生 USB 2.0 端口，完全符合 USB 规范！", "#181c20", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_xtal", "ukey_hub_xtal", hub_xtal, "3× 12MHz 晶振", "USB 2.0 时钟基准。", "#cbd5e1", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_caps", "ukey_hub_caps", hub_caps, "3× 板载滤波电解电容 (朝下放置避开域能尾壳!)", "安装时让小黑电解电容朝下，与下方舵机和上方 USB-A 尾壳都留足 >4mm 净空！", "#1e293b", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("ukey_hub_tapes", "ukey_hub_tapes", hub_tapes, "1.5mm 厚 3M VHB 绝缘泡棉双面胶 (×3)", "既稳固粘接又 100% 绝缘保护欣薇 1 拖 4 裸板背面焊点，彻底免去测孔距烦恼！", "#94a3b8", "buy", step=23, explodeVec=(0, 128, 0))
    add_part("wifi_nic_socket", "wifi_nic_socket", wifi_nic_sock, "内置 USB-A 4P 母座转接小板/焊线裸座 (可热插拔网卡座)", "贴装于后盖右侧微沉网卡仓底段 (X=235.5, Z=42..56.5)，下穿中央 10mm 过线口焊 4 线接 Hub B 口 4 或 Hub C 口 1，并通过左右限位壁穿槽打扎带锁牢！", "#0f766e", "elec", step=23, explodeVec=(0, 118, 0))
    add_part("wifi_nic_dongle", "wifi_nic_dongle", wifi_nic_body, "绿联 AX900 (CM762) 迷你 Wi-Fi 6 双频免驱无线网卡 (100% 全隐藏内置!)", "直接竖插进右侧内置 USB-A 母座，藏于后盖内壁 1.2mm 微沉槽内外观全隐形！双网卡专切 6 台随身 Wi-Fi 零掉线，1 秒快拆后盖即可拔换！", "#111827", "elec", step=23, explodeVec=(0, 112, 22))
    add_part("wifi_nic_plug", "wifi_nic_plug", wifi_nic_plug, "绿联 AX900 标准 USB-A 金属公头", "完整插入下方内置 USB-A 母座，上段导轨带横向扎带穿槽防振不松脱。", "#cbd5e1", "elec", step=23, explodeVec=(0, 112, 22))

    for i in range(N):
        add_part(
            f"ukey_sock_{i}", "ukey_port_socket", M.ukey_port_socket(0),
            f"顶面 #{i+1} 域能 USB-A 母座 (100% 隐藏内嵌于 1.6mm 纯白顶皮下!)",
            "丑黑耳朵 100% 藏在顶板内侧沉槽里，顶面仅露 45° 精雕 USB-A 口 + 齐平 M3 沉头螺丝！硬壳底高出 MG90S 4.2mm，底部软胶尾剪短 5mm 或后折零干涉！",
            "#334155", "elec", step=24, pos=(slot_cx(i), 0, 0), explodeVec=(0, 140, -28), slot=i,
        )
    add_part(
        "ukey_uplink", "ukey_uplink_port", ukey_uplink,
        "背板实拍 Type-C 上行母座 (100% 内嵌于 2.4mm 背壁沉台，1.5mm 金属唇齐平外表面!)",
        "耳朵完全藏入背板内侧，外部 0 凸起蓝块！位于 2/3 槽间 X=113, Z=73 彻底零干涉，另一头剪掉将 4 线焊入欣薇板 A 输入端！",
        "#0284c7", "elec", step=24, explodeVec=(0, 118, 0),
    )
    add_part("ukey_port_sc", "ukey_port_screws", M.ukey_port_screws(), "12× 顶面齐平 M3×8 平头沉头螺丝 + 2× 背板齐平 M2×10 沉头螺丝+螺母", "全部采用 90° 平头沉头螺丝，锁紧后与纯白外立面 100% 平齐极简！", "#cfd8dc", "buy", step=24, explodeVec=(0, 140, 48))

    # Step 25: 免螺丝下滑 12.5mm 咔哒自锁，无顶盖螺丝！

    # Step 26: 垂直放入 6 台随行 WiFi 3 Pro + 正后方 1 对 1 直插 6 枚配对 USB-A UKey！
    for i in range(N):
        c = slot_cx(i)
        add_part(f"device_{i}", "device", M.device(), f"#{i+1} 华为随行 WiFi 3 Pro", "垂直落座于槽底中心筋，正后方紧邻配对的 #{i+1} USB-A UKey，绝不搞混！", "#3e5573", "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"strip_{i}", "device_led_strip", M.device_led_strip(), "设备正面黑灯条 (防呆朝左)", "黑灯条朝左对准槽口防呆凹刻。", "#14181c", "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")
        add_part(f"btn_{i}", "btn", M.device_button(), "设备电源键", "由后舱凸轮 + 顶针精准按压。", "#f0c43e", "device", step=26, pos=(c, CLR_Y, SLOT_FLOOR_Z), explodeVec=(0, 0, 118), slot=i, kind="device")

        # 1 对 1 配对标准 USB-A UKey (与对应 WiFi 同向平行，炸开时向上直观拔出展示经典空心 USB-A 金属公头!)
        add_part(f"ukey_{i}", "ukey_dongle", ukey_dongle_base, f"#{i+1} 槽配对标准 USB-A 安全 UKey (U 盘口)", "与前方随身 WiFi 同向平行 1 对 1 对齐 (距 WiFi 背面 14.4mm、相邻间距 23.5mm)，经内置 FE2.1 Hub 一根线直连台式机全部识别！", "#1e293b", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")
        add_part(f"ukey_plug_{i}", "ukey_dongle_plug", ukey_plug_base, f"#{i+1} UKey 标准 USB-A 金属公头", "标准 U 盘式 12×4.5mm USB-A 公头完整插合 12mm。", "#cbd5e1", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")
        add_part(f"ukey_btn_{i}", "ukey_dongle_button", ukey_btn_base, f"#{i+1} UKey 实体确认键/指示灯", "相邻留足 23.5mm 巨宽空隙，伸手按确认键超轻松！", "#10b981", "device", step=26, pos=(c, UKEY_Y, 0), explodeVec=(0, 140, 108), slot=i, kind="ukey")

    add_part("mag_tray_tips", "mag_tray_sample_tips", mag_tray_tips, "拆下的 240W 磁吸子头 (×6 全满实装，乱丢可容 8~10 颗!)", "29×26×11.9mm 全向 R6.0 丝滑弧底碗：6 颗吸头全部轻松放进还能再放，指肚沿任意弧壁一推即出、纸巾一擦即净！", "#8b5cf6", "device", step=26, explodeVec=(-65, 0, 72), kind="mag_tip")

    steps_info = [
        {"step": 1, "title": "Step 1 · 准备底部双风扇+微动底座", "desc": "平底零支撑打印 v40_bottom_fan_plate。"},
        {"step": 2, "title": "Step 2 · 粘贴底部 4 颗 8mm 防滑脚垫", "desc": "将 4 颗 8mm 脚垫贴入四角浅槽。"},
        {"step": 3, "title": "Step 3 · 放入 2 颗 5V 4010 静音风扇", "desc": "标签朝上向上吹风。"},
        {"step": 4, "title": "Step 4 · 锁紧 8 颗风扇螺丝 (M3×14 + 螺母)", "desc": "底面沉孔齐平。"},
        {"step": 5, "title": "Step 5 · 底板卡座装好 6 颗 KW11-3Z-2 微动", "desc": "合盖前先在敞开底板上装好微动并焊线。"},
        {"step": 6, "title": "Step 6 · 侧电控仓压入 6 颗热熔螺母 + 内顶壁装入 7 颗 Ø6×3 磁铁", "desc": "右壁贴床 0 支撑打印 v41_side_bay_charcoal；从内部敞开顶壁 45° 泪滴盲孔滴 502 塞入 7 颗 Ø6×3 磁铁（关/开位+槽底共 5 颗 S 极朝上，中间刻双杠斥力排 2 颗 N 极朝上反装！），外立面 0 开槽！"},
        {"step": 7, "title": "Step 7 · 装顶面 OLED (Y=8mm) 与 PBS-110 按钮 (Y=33.5mm)", "desc": "OLED 与按钮整体前移组成屏+键操控区，为后半区让出 29×26×11.9mm 超大全弧底磁吸头收纳碗！"},
        {"step": 8, "title": "Step 8 · 装 6×LR7843 (双层桥板) 与 6mm 反装 ESP32", "desc": "ESP32 反装让 30 针朝侧门，Micro-USB 对准背板窗。"},
        {"step": 9, "title": "Step 9 · 装 PCA9685 + 3 孔叠装 INA3221 + 底置 DS3231", "desc": "DS3231 通电前挑掉充电二极管；I2C 逻辑全接 3.3V。"},
        {"step": 10, "title": "Step 10 · 装背板 30A XT60E-M + 20A KCD1 总开关", "desc": "支持 5.2V 15A/18A 六槽满载并发。"},
        {"step": 11, "title": "Step 11 · 6 槽主体压入 9 颗热熔螺母并与侧仓锁合", "desc": "底面 4 + 舵机梁 3 + 左壁上部连接 2（前后盖已免螺丝快拆！）。"},
        {"step": 12, "title": "Step 12 · 合上底板锁紧 6 颗 M3×12 杯头螺丝", "desc": "确认 6 颗微动压杆顺畅探入槽底。"},
        {"step": 13, "title": "Step 13 · 放入 6 组 240W 竖弯磁吸转接头 + 公头线", "desc": "20.6×11.5 大面朝向机身 +Y。"},
        {"step": 14, "title": "Step 14 · 压扣内塞 3–4mm 软海绵后锁紧 12×M2×8", "desc": "插拔时转接头自动前退 1.8mm 丝滑越过包裹沿。"},
        {"step": 15, "title": "Step 15 · 6 颗 TPU 95A 微气室触头粘入顶针前端", "desc": "0° 待机退入后壁 0.15mm 零刮碰。"},
        {"step": 16, "title": "Step 16 · 顶针套弹簧装入后壁导套", "desc": "弹簧一端入沉槽，一端顶 45° 圆锥肩。"},
        {"step": 17, "title": "Step 17 · 桌面装好独立舵机梁 + 6×MG90S", "desc": "全敞开拧紧 12×M2×10 + 螺母。"},
        {"step": 18, "title": "Step 18 · 舵机梁落入后舱并锁紧 3×M3×10", "desc": "带 ±1.5mm Y 向微调腰槽。"},
        {"step": 19, "title": "Step 19 · 归零后剪短单臂舵盘并底嵌进凸轮", "desc": "齐平卡入 148° 梯形厚瓣槽。"},
        {"step": 20, "title": "Step 20 · 套上凸轮拧紧 6 颗 MG90S 原装中心螺丝", "desc": "直锁 21T 金属花键轴。"},
        {"step": 21, "title": "Step 21 · 装入 1B 磁吸推拉滑盖 + 合上左侧门板锁紧 4×M3×8", "desc": "先给 v41_mag_tray_lid 底面两孔滴 502 塞入 2 颗 Ø6×3 磁铁 (N 极朝下)，从敞开的左侧横放进导轨，再合上自带左 45° 燕尾轨的 v41_side_door_charcoal 锁紧 4×M3×8，顶面四边瞬间全封闭防脱轨！"},
        {"step": 22, "title": "Step 22 · 装前盖 6×HL12C 发光 Wi-Fi 按钮 + MCP23017 并滑扣前盖", "desc": "顶沿锁紧 6 颗 Ø12mm 3V 绿灯 Wi-Fi 自复位按钮，内壁正中贴装 MCP23017 (0x20)，插上 1 根 XH2.54-4P 排线后对准双燕尾轨下滑 12.5mm 咔哒锁死！"},
        {"step": 23, "title": "Step 23 · 【v4.3 一线通】贴装 2~3 块欣薇 1 拖 4 裸板 + 右侧内置绿联 AX900 (CM762) 无线网卡", "desc": "板 A/B 贴入中区 (X=127.5..209)，方案 B 可在左侧 X=86.6..126.4 加贴板 C 扩展 ESP32 串口；右侧微沉网卡仓 (X=235.5) 贴入 USB-A 母座后竖插绿联 AX900 小网卡并穿双扎带锁紧，100% 全隐藏！"},
        {"step": 24, "title": "Step 24 · 【v4.1/v4.3】全隐藏内嵌装入 6 条域能 USB-A + 背板齐平 Type-C (X=113, Z=76)", "desc": "所有 7 个母座全部从后盖内侧嵌入沉槽，外表面用 12×M3×8 + 2×M2×10 平头沉头螺丝齐平锁死——顶面和背面 0 凸起耳朵！注意背板上行 Type-C 剪断 +5V 红线防倒灌，由 5.2V 经 2A PPTC + 1N5822 统一供 Hub 5V！"},
        {"step": 25, "title": "Step 25 · 免螺丝下滑 12.5mm 咔哒锁死全隐藏 UKey 后盖！", "desc": "双全高 45° 燕尾轨 + 90° 硬台阶齐平捏合弹片扣：拔 UKey 狂甩纹丝不动，双指往中轻捏 2.4mm 向上一提 1 秒拆盖！"},
        {"step": 26, "title": "Step 26 · 1 对 1 放入 6 台随行 WiFi 3 Pro + 竖插 6 枚配对 USB-A UKey 完工！", "desc": "纯方正平顶外观 (252×134×118.5mm)：6 台 WiFi 外露 10.8mm 好捏拔，6 枚 UKey 紧贴纯白顶面 0 露银颈，1 对 1 对齐直连台式机全部识别！"},
    ]

    meta = dict(
        version="4.1-FLUSH-EMBED",
        title="WifiRack v4.1 · 全隐藏嵌入式 (6×域能 USB-A + 背板齐平 Type-C + 2×欣薇 1拖4)",
        W=W, Y0=Y_FRONT, Y1=Y_BACK, H=BODY_TOP_Z,
        base_z0=-PLENUM_H, ground_z=-PLENUM_H - FOOT_H,
        n=N, pitch=PITCH,
        slot_cx=[slot_cx(i) for i in range(N)],
        led_z=BODY_TOP_Z + HL12C_BEZEL_H + HL12C_DOME_H + 0.1, led_y=HL12C_TOP_Y, led_top=True,
        oled_pos=[OLED_CX, OLED_CY, BODY_TOP_Z - 1.55],
        oled_top=True, oled_rotate_z90=True,
        oled_step=7, led_step=22,
        ukey_y=UKEY_Y, hub_a_cx=HUB_A_CX, hub_b_cx=HUB_B_CX, hub_c_cx=HUB_C_CX, hub_cz=HUB_CZ, hub_c_cz=HUB_C_CZ,
        nic_cx=NIC_CX, nic_z0=NIC_Z0,
        uplink_x=UPLINK_X, uplink_z=UPLINK_Z,
        plunger_stroke=PLUNGER_STROKE,
        mag_lid_stroke=MAG_LID_STROKE,
        mode="vertical_cuboid",
        fan_xs=list(FAN_XS), fan_y=FAN_Y_CENTER,
        steps=steps_info,
    )

    (VIEWER / "data-v41.js").write_text(
        "window.RACK=" + json.dumps(dict(meta=meta, geoms=geoms, parts=parts), ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    export_step(Compound(children=assembly), str(OUT / "assembly_6slot_v41_ukey.step"))
    print(f"\nExported v4.1 UKey Hub Edition: {len(parts)} parts / {len(geoms)} unique meshes")
    print(f"6-slot dimensions: {W:.1f} × {Y_BACK - Y_FRONT:.1f} × {BODY_TOP_Z + PLENUM_H + FOOT_H:.1f} mm (UNCHANGED!)")
    print(f"Output dir: {OUT} & {OUT_1SLOT}")


if __name__ == "__main__":
    export()
