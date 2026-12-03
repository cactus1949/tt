"""Export V3.1 single-slot geometry for the offline installation walkthrough."""

import base64
import json
from pathlib import Path

import numpy as np
from build123d import Pos, Rot

import mag_latch_v3_single as cad

OUT = Path(__file__).resolve().parents[1] / "viewer" / "mag-latch-install-data.js"
SHELL = "#344b54"
METAL = "#8b9baa"
MAGNET = "#bc5140"
PURPLE = "#7968ba"
ORANGE = "#e1a059"


def ring(cylinder, position, outer, inner, thickness):
    return cylinder(*position, outer, thickness) - cylinder(*position, inner, thickness)


def mesh_payload(shape):
    vertices, triangles = shape.tessellate(0.10, 0.30)
    points = np.asarray([(v.X, v.Y, v.Z) for v in vertices], dtype="<f4")
    faces = np.asarray(triangles, dtype="<u4")
    return [base64.b64encode(array.tobytes()).decode("ascii") for array in (points, faces)]


def export():
    parts = []

    def add(shape, key, label, color, shell=False):
        parts.append((key, label, color, shell, *mesh_payload(shape)))

    add(cad.part_01_test_housing(), "housing", "01 主壳体", SHELL, shell=True)
    add(cad.part_08_clamp_slider(), "sideSlider", "08 防脱滑块", "#4db4aa")
    add(cad.part_09_clamp_bottom_cap(), "bottom", "09 底盖", SHELL)
    add(cad.part_03_mag_carriage(), "carriage", "03 磁吸滑块", "#318db5")
    add(cad.part_04c_press_bar_center(), "bar", "04c 中横梁", PURPLE)
    add(cad.part_04a_cam_plate_L(), "plateL", "04a 左斜槽板", PURPLE)
    add(cad.part_04b_cam_plate_R(), "plateR", "04b 右斜槽板", PURPLE)
    add(cad.part_02_front_plate(), "front", "02 前板", SHELL, shell=True)
    add(cad.part_06_tpu_tab_sleeve(), "sleeve", "06 TPU 压柄套", "#2a8880")

    rotation = (
        Pos(0, cad.SEESAW_PIV_Y, cad.SEESAW_PIV_Z)
        * Rot(cad.SEESAW_DOWN_DEG, 0, 0)
        * Pos(0, -cad.SEESAW_PIV_Y, -cad.SEESAW_PIV_Z)
    )
    add(rotation * cad.part_05_seesaw_chook(), "hook", "05 C 钩跷跷板", ORANGE)
    add(cad.ref_240w_adapter_and_plug(), "adapter", "竖弯磁吸头与插头轮廓", "#62717b")
    add(Pos(Z=cad.SLOT_FLOOR_Z) * cad.ref_wifi_device(), "device", "WiFi 3 Pro 参考机身", "#e2e8e3")

    metal = cad.ref_metal_hardware(seesaw_rad=cad.SEESAW_DOWN_RAD)
    add(metal["wear_pin"], "tipPin", "Ø3 × 10 钩尖钢销", METAL)
    add(metal["piv_pin"], "pivotPin", "Ø3 × 25 跷跷板转轴", METAL)
    add(metal["cam_pin"], "camPin", "Ø3 × 25 蓝滑块滚轮轴", METAL)
    add(metal["lock_pin"], "lockPin", "Ø3 × 25 锁止滚轮轴", METAL)
    add(metal["rods"], "rods", "两根 Ø3 × 25 导杆", METAL)

    for side in (-1, 1):
        hand = "L" if side < 0 else "R"
        add(cad.cyl_x(-12.95 if side < 0 else 4.95, cad.CROSS_BOLT_Y, cad.CROSS_BOLT_Z, 1.48, 8),
            f"barScrew{hand}", "横梁沉头螺丝", METAL)
        pivot = (cad.SEESAW_PIV_Y, cad.SEESAW_PIV_Z)
        add(ring(cad.cyl_x, ((-4.30 if side < 0 else 1.80), *pivot), 3.0, 1.5, 2.5),
            f"pivotBearing{hand}", "跷跷板 MR63ZZ", METAL)
        add(ring(cad.cyl_x, ((-5.10 if side < 0 else 4.4), *pivot), 2.3, 1.5, 0.70),
            f"pivotWasher{hand}", "0.70 mm 跷跷板垫片", "#dfbb75")
        cam = (cad.CAM_PIN_Y0, cad.CAM_PIN_Z)
        add(ring(cad.cyl_x, ((-12.15 if side < 0 else 9.65), *cam), 3, 1.5, 2.5),
            f"camBearing{hand}", "蓝滑块 MR63ZZ", METAL)
        add(ring(cad.cyl_x, ((-9.65 if side < 0 else 9.2), *cam), 2.3, 1.5, 0.45),
            f"camWasher{hand}", "0.45 mm 蓝滑块垫片", "#dfbb75")
        lock = (cad.LOCK_ROLL_Y, cad.LOCK_ROLL_Z0)
        add(ring(cad.cyl_x, ((-5.15 if side < 0 else 3.75), *lock), 2.3, 1.5, 1.4),
            f"lockWasher{hand}", "1.40 mm 锁止滚轮垫片", "#dfbb75")
        add(ring(cad.cyl_x, (-9.52 if side < 0 else 5.02, cad.CROSS_BOLT_Y, cad.CROSS_BOLT_Z),
                 2.1, 1.45, 4.5), f"barInsert{hand}", "横梁 M3 热熔螺母", "#c79745")

    for index, x in enumerate((-3.75, -1.25, 1.25)):
        add(ring(cad.cyl_x, (x, cad.LOCK_ROLL_Y, cad.LOCK_ROLL_Z0), 3, 1.5, 2.5),
            f"lockBearing{index}", "锁止 MR63ZZ", METAL)

    y, z = cad.NOSE_MAG_Y, cad.STOP_SHELF_Z
    add(cad.cyl_z(0, y, z - 3, 3, 3), "stopMagnet", "限位台 Ø6 × 3 磁铁", MAGNET)
    add(rotation * cad.cyl_z(0, y, z, 3, 3), "hookMagnet", "C 钩前鼻 Ø6 × 3 磁铁", MAGNET)
    for index, (x, z) in enumerate(cad.FRONT_SCREWS):
        add(ring(cad.cyl_y, (x, cad.Y_FRONT_INNER, z), 2.1, 1.45, 4.5),
            f"frontInsert{index}", "前板 M3 热熔螺母", "#c79745")
        add(cad.cone_y(x, cad.Y_FRONT, z, 3, 1.5, 1.5)
            + cad.cyl_y(x, cad.Y_FRONT + 1.4, z, 1.5, 6.6),
            f"frontScrew{index}", "M3 × 8 前板螺丝", METAL)
    for index, (x, y) in enumerate(cad.CAP_SCREWS):
        add(ring(cad.cyl_z, (x, y, 2.4), 2.1, 1.45, 4.5),
            f"bottomInsert{index}", "底盖 M3 热熔螺母", "#c79745")
        add(cad.cone_z(x, y, 0, 3, 1.5, 1.5) + cad.cyl_z(x, y, 1.4, 1.5, 6.6),
            f"bottomScrew{index}", "M3 × 8 底盖螺丝", METAL)

    springs = [
        [(cad.SLOT_CX - cad.CLAMP_PKT_X1, cad.CLAMP_Y_CENTER, z), "x", 9, 3.8, 0.20,
         f"sideSpring{index}", "侧滑块压簧"]
        for index, z in enumerate(cad.CLAMP_SPRING_ZS)
    ] + [[(0, -26.5, cad.SPRING_Z), "y", 13.7, 2.7, 0.30, "mainSpring", "主复位压簧"]]
    press_samples = []
    for depth in np.linspace(0, -cad.KEY_MAX_DZ, 97):
        angle = cad.seesaw_angle_for_dz(-depth)
        values = (cad.CAM_SLOPE * depth, depth, np.degrees(angle) - cad.SEESAW_DOWN_DEG,
                  cad.wifi_z_for_seesaw(angle) - cad.SLOT_FLOOR_Z)
        press_samples.append([round(float(value), 4) for value in values])

    spare_washers = []
    for side, x in (("L", -5.15), ("R", 2.50)):
        shape = ring(cad.cyl_x, (x, cad.LOCK_ROLL_Y, cad.LOCK_ROLL_Z0), 2.3, 1.5, 2.65)
        spare_washers.append((f"spareLockWasher{side}", "2.65 mm 备选锁止垫片", "#dfbb75",
                              False, *mesh_payload(shape)))
    device_tip = Pos(0, cad.CLR_Y, cad.SLOT_FLOOR_Z) * cad.B(
        -3.1, 3.1, -cad.MAG_TIP_OUT, 0.5, 44.7, 55.7)
    references = [
        ("deviceTip", "设备端磁吸子头参考轮廓", METAL, False, *mesh_payload(device_tip)),
        *spare_washers,
    ]

    data = {
        "parts": parts, "springs": springs, "references": references, "release": cad.RETRACT_DIST,
        "handleDrop": -cad.KEY_LOCK_DZ, "deviceLift": cad.EJECT_LIFT_0,
        "pivot": [0, cad.SEESAW_PIV_Y, cad.SEESAW_PIV_Z], "swing": -cad.SEESAW_DOWN_DEG,
        "press": press_samples,
    }
    OUT.write_text("window.MAG_LATCH_INSTALL = " + json.dumps(data, ensure_ascii=False) + ";\n")
    print(f"{len(parts)} meshes and {len(springs)} spring views exported to {OUT.name}")


if __name__ == "__main__":
    export()
