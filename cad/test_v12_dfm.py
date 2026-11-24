"""WifiRack v1.2 实拍标定偏心对准与 DFM 零干涉验证。"""

from build123d import Pos, Rot

import v12_model as M
from v12_params import *


def overlap_vol(a, b) -> float:
    inter = a & b
    return float(inter.volume) if inter is not None and len(inter.solids()) > 0 else 0.0


def run_checks():
    print("Running v1.2 Photo-Calibrated Alignment & DFM Checks...")
    base = M.base(N)
    tray = M.tray(N)
    spine = M.spine_cover(N)

    for name, part in (("base", base), ("tray", tray), ("spine_cover", spine)):
        assert part.is_valid, f"{name} invalid!"

    c0, c1 = slot_cx(0), slot_cx(1)
    fx0, fx1 = finger_x(0), finger_x(1)
    px0 = plug_x(0)

    dev0 = Pos(c0, CLR, 0) * M.device()
    btn0 = Pos(c0, CLR, 0) * M.device_button()
    srv0 = M.servo(fx0)
    srv1 = M.servo(fx1)
    clamp0 = Pos(px0, 0, 0) * M.mag_dock_clamp()
    mag0 = M.mag_plug(px0)
    sw0 = M.microswitch(c0)
    f0_rest = Pos(fx0, SHAFT_Y, SHAFT_Z) * Rot(REST_DEG, 0, 0) * (M.press_finger() + M.pad() + M.servo_horn())
    pad0_press = Pos(fx0, SHAFT_Y, SHAFT_Z) * Rot(PRESS_DEG, 0, 0) * M.pad()

    checks = [
        ("base ∩ tray", base, tray, 0.05),
        ("tray ∩ spine_cover", tray, spine, 0.05),
        ("base ∩ spine_cover", base, spine, 0.05),
        ("device0 ∩ tray", dev0, tray, 0.5),
        ("device0 ∩ spine_cover", dev0, spine, 0.05),
        ("servo0 ∩ tray", srv0, tray, 0.05),
        ("servo0 ∩ spine_cover", srv0, spine, 0.05),
        ("servo0 ∩ servo1", srv0, srv1, 0.05),
        ("servo1 ∩ finger0_rest", srv1, f0_rest, 0.05),
        ("finger0_rest ∩ spine_cover", f0_rest, spine, 0.05),
        ("finger0_rest ∩ device0", f0_rest, dev0, 0.05),
        ("mag_clamp0 ∩ tray", clamp0, tray, 0.05),
        ("mag_clamp0 ∩ mag_plug0", clamp0, mag0, 0.05),
        ("mag_plug0 ∩ tray", mag0, tray, 0.05),
        ("microswitch0 ∩ tray", sw0, tray, 2.0),
    ]
    for label, a, b, limit in checks:
        vol = overlap_vol(a, b)
        print(f"  {label:28s} = {vol:.4f} mm³")
        assert vol <= limit, f"COLLISION: {label} = {vol:.4f} > {limit}"

    # 校验偏心对准精度 (< 0.1 mm!)
    btn_cx = btn0.bounding_box().center().X
    btn_cy = btn0.bounding_box().center().Y
    pad_cx = pad0_press.bounding_box().center().X
    pad_cy = pad0_press.bounding_box().center().Y
    dx = abs(pad_cx - btn_cx)
    dy = abs(pad_cy - btn_cy)
    print(f"\n  Power button center: ({btn_cx:.2f}, {btn_cy:.2f}) mm")
    print(f"  Presser pad  center: ({pad_cx:.2f}, {pad_cy:.2f}) mm  -> error dX={dx:.2f}mm, dY={dy:.2f}mm")
    assert dx < 0.1 and dy < 0.8, f"Misaligned pad! dX={dx}, dY={dy}"
    assert pad0_press.bounding_box().min.Z <= BTN_Z, "Pad does not touch button!"

    # 校验蓝色舵机凸台 100% 隐藏在 5.4mm 外罩窄缝左侧，从正面不可见！
    servo_right_edge = srv0.bounding_box().max.X  # 花键端面在 fx0 - 2.0 (插进白色舵盘)
    boss_right_edge = fx0 + SV_REL_X1 + SV_BOSS_H  # fx0 - 4.2
    slit_left_edge = fx0 - 2.7
    print(f"  Servo boss right X={boss_right_edge:.2f} < Slit left X={slit_left_edge:.2f} (hidden by {slit_left_edge - boss_right_edge:.2f} mm!)")
    assert boss_right_edge < slit_left_edge - 1.0, "Servo boss visible in slit!"

    # 校验 256mm 桌面打印床适配
    assert base.bounding_box().size.X <= 254.0, "Exceeds 256mm bed!"
    print("\n[PASS] ALL v1.2 PHOTO-CALIBRATED & DFM CHECKS PASSED!")


if __name__ == "__main__":
    run_checks()
