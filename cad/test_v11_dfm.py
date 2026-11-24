"""WifiRack v1.1 自动化 3D 打印可装配性 (DFM) 与布尔体积干涉测试。"""

from build123d import Pos, Rot

import v11_model as M
from v11_params import *


def overlap_vol(a, b) -> float:
    inter = a & b
    return float(inter.volume) if inter is not None and len(inter.solids()) > 0 else 0.0


def run_dfm_checks():
    print("Running v1.1 DFM & Boolean Interference Checks...")
    base = M.base(N)
    tray = M.tray(N)
    spine = M.spine_cover(N)

    for name, part in (("base", base), ("tray", tray), ("spine_cover", spine)):
        assert part.is_valid, f"{name} is not a valid BRep solid!"

    # 1. 主结构三大件互不干涉 (base vs tray, tray vs spine_cover, base vs spine_cover)
    v_bt = overlap_vol(base, tray)
    v_ts = overlap_vol(tray, spine)
    v_bs = overlap_vol(base, spine)
    print(f"  base ∩ tray        = {v_bt:.4f} mm³")
    print(f"  tray ∩ spine_cover = {v_ts:.4f} mm³")
    print(f"  base ∩ spine_cover = {v_bs:.4f} mm³")
    assert v_bt < 0.05, f"base collides with tray! vol={v_bt}"
    assert v_ts < 0.05, f"tray collides with spine_cover! vol={v_ts}"
    assert v_bs < 0.05, f"base collides with spine_cover! vol={v_bs}"

    # 2. 槽 0 (最左边界槽) 与 槽 1 (相邻槽) 的全套组件零干涉检查
    c0, c1 = slot_cx(0), slot_cx(1)
    dev0 = Pos(c0, CLR, 0) * M.device()
    btn0 = Pos(c0, CLR, 0) * M.device_button()
    srv0 = M.servo(c0)
    srv1 = M.servo(c1)
    clamp0 = Pos(c0, 0, 0) * M.mag_dock_clamp()
    mag0 = M.mag_plug(c0)
    sw0 = M.microswitch(c0)
    f0_rest = Pos(c0, SHAFT_Y, SHAFT_Z) * Rot(REST_DEG, 0, 0) * (M.press_finger() + M.pad())
    pad0_press = Pos(c0, SHAFT_Y, SHAFT_Z) * Rot(PRESS_DEG, 0, 0) * M.pad()

    checks = [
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
        ("microswitch0 ∩ tray", sw0, tray, 2.0),  # 滚轮探入槽底微触发允许微小接触
    ]
    for label, a, b, limit in checks:
        vol = overlap_vol(a, b)
        print(f"  {label:28s} = {vol:.4f} mm³ (limit {limit})")
        assert vol <= limit, f"COLLISION FAILED: {label} = {vol:.4f} mm³ > {limit}"

    # 3. 运动学与按压对准校验
    assert f0_rest.bounding_box().min.Y > Y_SPINE_FRONT + 2.0, "Finger pokes out of spine at rest!"
    assert f0_rest.bounding_box().max.Z < SPINE_H - 2.5, "Finger hits spine roof at rest!"
    assert pad0_press.bounding_box().min.Z <= BTN_Z, "Pad does not reach power button!"
    assert btn0.bounding_box().min.Y <= pad0_press.bounding_box().center().Y <= btn0.bounding_box().max.Y, "Pad misses button Y!"

    # 4. 256mm 桌面打印床尺寸校验
    for name, part in (("base", base), ("tray", tray), ("spine_cover", spine)):
        bb = part.bounding_box()
        assert bb.size.X <= 250.0 and bb.size.Y <= 250.0, f"{name} exceeds 256mm bed!"

    print("\n[PASS] ALL v1.1 PRINT-READY DFM & ZERO-INTERFERENCE CHECKS PASSED!")


if __name__ == "__main__":
    run_dfm_checks()
