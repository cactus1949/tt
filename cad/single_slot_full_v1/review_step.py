"""复算 v1 的关键装配尺寸。用 CAD 项目的 Python 运行，只读取现有 STEP/STL。

从仓库根目录运行：cad/.venv/bin/python cad/single_slot_full_v1/review_step.py
本工具输出几何量。按键力、真实触发点、摩擦和寿命需要由台架测量。
"""

from pathlib import Path

from build123d import Axis, Pos, import_step
import trimesh

import build_single_slot_full as design


ROOT = Path(__file__).resolve().parent


def assembly(filename):
    return {part.label: part for part in import_step(ROOT / filename).children}


def common_volume(first, second):
    return sum(part.volume for part in first.intersect(second) or [])


def print_part_integrity():
    for step_path in sorted((ROOT / "step").glob("*.step")):
        solid = import_step(step_path)
        mesh = trimesh.load_mesh(ROOT / "stl" / (step_path.stem + ".stl"))
        print(f"{step_path.stem}: STEP 有效={solid.is_valid} 实体数={len(solid.solids())}"
              f"；STL 水密={mesh.is_watertight} 有向封闭体={mesh.is_volume} 连通体数={mesh.body_count}")


def inspect_drive(rest, pressed):
    sleeve = rest["06_plunger_sleeve_NEW"]
    nose = rest["05_plunger_nose_NEW"]
    bridge = rest["01_exo_power_key_NEW"]
    cap = rest["REF_WiFi3_PowerBtn"]
    cam = rest["07_eccentric_cam"]
    pressed_cam = pressed["07_eccentric_cam_95deg"]
    pressed_sleeve = pressed["06_plunger_sleeve_PRESSED"]
    pressed_nose = pressed["05_plunger_nose_PRESSED"]
    pressed_bridge = pressed["01_exo_power_key_PRESSED"]

    for label, first, second in (
        ("待机 凸轮 / 套筒", cam, sleeve),
        ("待机 压头 / 键桥", nose, bridge),
        ("待机 键桥 / 键帽", bridge, cap),
        ("95° 凸轮 / 套筒", pressed_cam, pressed_sleeve),
        ("95° 压头 / 键桥", pressed_nose, pressed_bridge),
        ("95° 键桥 / 静止参考键帽", pressed_bridge, pressed["REF_WiFi3_PowerBtn"]),
        ("95° 键桥 / 机身硬边", pressed_bridge, pressed["REF_WiFi3_Pro"]),
    ):
        print(f"{label}: 最短距离 {first.distance_to(second):.3f} mm，"
              f"相交 {common_volume(first, second):.3f} mm³")

    # v1 两个姿态下，凸轮最前点均落在从动件中央的平面内。
    tail_y = sleeve.bounding_box().max.Y
    nose_gap = nose.distance_to(bridge)
    cap_gap = bridge.distance_to(cap)
    for offset in (-1.5, 0.0, 1.5):
        for angle, profile in ((0, cam), (95, pressed_cam)):
            advance = max(0.0, tail_y - (profile.bounding_box().min.Y + offset))
            available = advance - nose_gap - cap_gap
            print(f"导轨 ΔY={offset:+.1f} mm，凸轮 {angle}°："
                  f"相对图示待机套筒所需前移 {advance:.3f} mm，"
                  f"扣除两段空程后 {available:+.3f} mm（负值表示尚未碰到键面）")

    bridge_travel = bridge.bounding_box().max.Y - pressed_bridge.bounding_box().max.Y
    nose_travel = nose_gap + bridge_travel
    sleeve_travel = tail_y - pressed_cam.bounding_box().min.Y
    corrected_nose = Pos(0, -nose_travel, 0) * nose
    corrected_sleeve = Pos(0, -sleeve_travel, 0) * sleeve
    print(f"保持图示键桥行程 {bridge_travel:.3f} mm 且接触闭合："
          f"压头前移 {nose_travel:.3f} mm，内部缓冲簧额外压缩 {sleeve_travel - nose_travel:.3f} mm")
    print(f"解算后刚体相交：凸轮/套筒 {common_volume(pressed_cam, corrected_sleeve):.3f} mm³，"
          f"压头/键桥 {common_volume(corrected_nose, pressed_bridge):.3f} mm³")
    for lift in (0, 8, 10, 17):
        frame = Pos(0, 0, lift) * rest["REF_Exo_Frame_Rev7"]
        print(f"压头卡在前移 {nose_travel:.3f} mm，外骨骼抬高 {lift} mm："
              f"压头/主框相交 {common_volume(corrected_nose, frame):.3f} mm³")


def inspect_springs(rest):
    # 穿过弹簧钢丝的中径，在实体上找到靠底座和靠耳片的两个支承面。
    for sign in (-1, 1):
        z = design.BTN_Z + sign * design.RET_Z_OFF
        axis = Axis((design.BTN_X + 3.8, 0, z), (0, 1, 0))
        body = rest["02_dock_body"]
        sleeve = rest["06_plunger_sleeve_NEW"]
        seat = max(p.Y for p, _ in body.find_intersection_points(axis) if 50 < p.Y < 65)
        ear = min(p.Y for p, _ in sleeve.find_intersection_points(axis) if p.Y > seat)
        print(f"回位簧 Z={z:.2f} mm：座面 Y={seat:.2f}、{ear:.2f} mm，"
              f"座距 {ear - seat:.2f} mm，按 10 mm 自由长计算预压 {10 - (ear - seat):.2f} mm")


def inspect_switch_mount(rest):
    original = rest["02_dock_body"]
    cut_in_memory = original
    start = design.OX0 - 0.5
    length = design.OX1 - design.OX0 + 1.0
    half_pitch = design.v40p.SW_HOLE_PITCH / 2
    for offset in (-half_pitch, half_pitch):
        y = design.SW_Y + offset
        shaft = design.cyl_x(start, y, design.SW_HOLE_Z, 1.0, length)
        clearance_hole = design.cyl_x(start, y, design.SW_HOLE_Z, 1.15, length)
        cut_in_memory = cut_in_memory - clearance_hole
        print(f"KW11 M2 轴线 Y={y:.2f} mm：Ø2 光杆与原底座相交"
              f" {common_volume(original, shaft):.3f} mm³，"
              f"合并后再切 Ø2.30 通孔为 {common_volume(cut_in_memory, shaft):.3f} mm³")
    print(f"试切后底座有效={cut_in_memory.is_valid}，实体数={len(cut_in_memory.solids())}")


if __name__ == "__main__":
    rest = assembly("assembly_single_slot_full_v1.step")
    pressed = assembly("assembly_pressed_95deg.step")
    print_part_integrity()
    inspect_drive(rest, pressed)
    inspect_springs(rest)
    inspect_switch_mount(rest)
