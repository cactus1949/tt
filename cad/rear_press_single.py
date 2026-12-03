"""Independent WiFi rear power-button fixture using the v6 drive components."""

import json
from pathlib import Path

from build123d import (
    Color, Compound, Pos, Rot, export_step, export_stl,
)

import v41_model as model
import v6_params as v6
from export_mag_latch_install import mesh_payload

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "single-slot-rear-press"
B = model.B
X = v6.BTN_X_OFF
Z = v6.V6_BTN_Z
Y = v6.PLUNGER_IDLE_Y
CAM_Y = v6.CAM_SHAFT_Y
RAIL_TOP = v6.V6_SERVO_RAIL_TOP_Z
RAIL_BOTTOM = RAIL_TOP - v6.RAIL_T
CAM_POS = Pos(X, CAM_Y, Z)
SERVO_X = X - (v6.SV_L / 2 - v6.SV_SHAFT_OFF)
RAIL_X = (-22.0, 21.0)
RAIL_Y = 96.5
TRAVEL = v6.PLUNGER_STROKE
SPRING_START = 68.45
FREE_END = 75.19
TAIL_SPLIT = Y + 15.70
TAIL_END = Y + v6.PLUNGER_LEN
PLUNGER_PARTS = ("plunger", "tail", "tailScrew", "pad")
MOUNT_ADJ = 1.5
SHIMS = {"shim820": 2.1, "shim855": 4.3}


def round_y_slot(x, y, radius, half, z0, height):
    return (B(x - radius, x + radius, y - half, y + half, z0, z0 + height)
            + model.cyl_z(x, y - half, z0, radius, height)
            + model.cyl_z(x, y + half, z0, radius, height))


def front_lip():
    return model.rbox_z(-7, 7, -2.7, 0.25, 11.8, 23.0, 0.7)


def build_body():
    # Preserve the v6 device-floor datum while using a 4 mm test-fixture base.
    base = model.rbox_z(-26, 25, -3.5, 107, 8, 12, 2)
    base += B(-14, -9.60, 10.0, 50.0, 11.8, 45.0)
    base += B(9.60, 14.0, 10.0, 50.0, 11.8, 45.0)
    base += front_lip()
    base += model.rbox_z(-12.0, 13.0, 59.14, 70.0, 11.8, 47.0, 0.7)
    for x in RAIL_X:
        base += model.rbox_z(x - 4.0, x + 4.0, RAIL_Y - 4.2,
                             RAIL_Y + 4.2, 11.8, RAIL_BOTTOM, 0.65)
        base -= model.cyl_z(x, RAIL_Y, RAIL_BOTTOM - 6.0, 2.13, 6.2)

    base -= B(-11.15, -9.55, 22.0, 36.0, 12.25, 45.1)

    # Rounded capsule and round shaft run the full distance from spring seat to slot.
    base -= model.cyl_y(X, 58.85, Z, 3.32, 11.5)
    base -= Pos(X, 0, Z) * model._stadium_xz(5.30, -2.68, 5.34, 58.85, 70.4)
    base -= model.cyl_y(X, SPRING_START, Z, 4.46, 1.75)
    base -= model.cone_y(X, 69.6, Z, 4.46, 4.90, 0.45)
    base -= B(X - 4.2, X + 4.2, 58.7, 59.8, Z - 7.0, Z + 11.0)
    return base


def build_rail():
    rail = model.rbox_z(-26, 25, 74.6, 102, RAIL_BOTTOM, RAIL_TOP, 1.0)
    hx = v6.SV_L / 2 + 0.25
    hy = v6.SV_W / 2 + 0.30
    rail -= model.rbox_z(SERVO_X - hx, SERVO_X + hx, CAM_Y - hy, CAM_Y + hy,
                          RAIL_BOTTOM - 0.1, RAIL_TOP + 0.1, 0.35)
    for dx in (-v6.SV_HOLE_SPAN / 2, v6.SV_HOLE_SPAN / 2):
        cx = SERVO_X + dx
        rail -= B(cx - 0.45, cx + 0.45, CAM_Y - 1.1, CAM_Y + 1.1,
                  RAIL_BOTTOM - 0.1, RAIL_TOP + 0.1)
        for side in (-1, 1):
            rail -= model.cyl_z(cx + side * 0.45, CAM_Y, RAIL_BOTTOM - 0.1, 1.10, 5.2)
    for x in RAIL_X:
        rail -= round_y_slot(x, RAIL_Y, 1.65, MOUNT_ADJ, RAIL_BOTTOM - 0.1, 5.2)
    return rail


def shim(thickness):
    leaf = model.rbox_z(-9.60, -9.60 + thickness, 13, 47, 12.4, 44.0, 0.40)
    return leaf + B(-10.90, -9.55, 22.35, 35.65, 12.4, 44.0)


def ring(cylinder, position, radius, hole, length):
    return cylinder(*position, radius, length) - cylinder(*position, hole, length)


def spring(start, end):
    spacing = (end - start - 0.4) / 5
    return Compound([ring(model.cyl_y, (X, start + i * spacing, Z), 4, 3.6, 0.4)
                     for i in range(6)])


def plunger_parts():
    original = Pos(X, Y, Z) * model.plunger_v5()
    stem = original & B(X - 7, X + 7, Y - 0.5, TAIL_SPLIT, Z - 7, Z + 7)
    stem += model.cyl_y(X, TAIL_SPLIT - 0.10, Z, 1.64, 1.23)
    stem -= model.cyl_y(X, TAIL_SPLIT - 4.7, Z, 0.83, 6.05)
    tail = original & B(X - 7, X + 7, TAIL_SPLIT, TAIL_END + 0.1, Z - 7, Z + 7)
    tail -= model.cyl_y(X, TAIL_SPLIT - 0.1, Z, 1.78, 1.40)
    tail -= model.cyl_y(X, TAIL_SPLIT - 0.1, Z, 1.10, 5)
    tail -= model.cone_y(X, TAIL_END - 1.10, Z, 1.08, 2.10, 1.16)
    screw = (model.cyl_y(X, TAIL_END - 8.10, Z, 0.81, 7.08)
             + model.cone_y(X, TAIL_END - 1.10, Z, 0.85, 1.94, 1.00))
    return {"plunger": stem, "tail": tail, "tailScrew": screw}


def parts():
    servo = Pos(0, 0, v6.V6_Z_SHIFT) * model.rear_servo(X)
    screw_locations = [(SERVO_X + sign * v6.SV_HOLE_SPAN / 2, CAM_Y) for sign in (-1, 1)]
    # Bores in the mounting-ear reference make insertion directions visible.
    ear_top = RAIL_TOP + v6.SV_EAR_T
    for sx, sy in screw_locations:
        servo -= model.cyl_z(sx, sy, RAIL_TOP - 0.1, 1.10, v6.SV_EAR_T + 0.2)
    return {
        "body": build_body(),
        "rail": build_rail(),
        "shim820": shim(SHIMS["shim820"]),
        "shim855": shim(SHIMS["shim855"]),
        **plunger_parts(),
        "pad": Pos(X, Y, Z) * model.plunger_pad_v5(),
        "spring": spring(SPRING_START, FREE_END),
        "servo": servo,
        "horn": CAM_POS * model.cam_horn(),
        "cam": CAM_POS * model.eccentric_cam(),
        "hornScrew": CAM_POS * model.cam_screws(),
        "servoScrews": Compound([model.cyl_z(sx, sy, ear_top - 10, 0.98, 10)
                                  + model.cyl_z(sx, sy, ear_top, 1.8, 1.5)
                                  for sx, sy in screw_locations]),
        "servoNuts": Compound([ring(model.cyl_z, (sx, sy, RAIL_BOTTOM - 1.6), 2.05, 0.99, 1.6)
                                for sx, sy in screw_locations]),
        "railInserts": Compound([ring(model.cyl_z, (sx, RAIL_Y, RAIL_BOTTOM - 5), 2.10, 1.46, 5)
                                  for sx in RAIL_X]),
        "railScrews": Compound([model.cyl_z(sx, RAIL_Y, RAIL_TOP - 8, 1.45, 8)
                                 + model.cyl_z(sx, RAIL_Y, RAIL_TOP, 2.7, 2.3) for sx in RAIL_X]),
        "device": Pos(0, v6.CLR_Y, v6.V6_SLOT_FLOOR_Z) * model.device(),
        "button": Pos(0, v6.CLR_Y, v6.V6_SLOT_FLOOR_Z) * model.device_button(),
        "device820": Pos(0, v6.CLR_Y, v6.V6_SLOT_FLOOR_Z) * model.device_wifi3(v6.DEV_WIFI3_T),
        "device855": Pos(0, v6.CLR_Y, v6.V6_SLOT_FLOOR_Z) * model.device_wifi3(v6.DEV_WIFI3_THIN_T),
        "buttonW3": Pos(0, v6.CLR_Y, v6.V6_SLOT_FLOOR_Z) * model.device_wifi3_button(),
    }


def volume(first, second):
    a, b = first.bounding_box(), second.bounding_box()
    for name in ("X", "Y", "Z"):
        if (min(getattr(a.max, name), getattr(b.max, name)) -
                max(getattr(a.min, name), getattr(b.min, name))) < 1e-5:
            return 0
    return sum(s.volume for s in first.intersect(second) or ())


def clear(name, first, second):
    overlap = volume(first, second)
    if overlap > 0.006:
        raise ValueError(f"{name}: {overlap:.5f} mm³")


def turn(shape, angle):
    return CAM_POS * Rot(0, 0, -angle) * Pos(-X, -CAM_Y, -Z) * shape


def check(p):
    print("Checking separate assemblies and device references", flush=True)
    for key in (*PLUNGER_PARTS, "spring", "servo", "rail", "cam", "railInserts", "servoScrews", "servoNuts"):
        clear(f"body / {key}", p["body"], p[key])
    for key in ("servo", "cam", "railScrews", "servoScrews", "servoNuts"):
        clear(f"rail / {key}", p["rail"], p[key])
    for key in ("shim820", "shim855"):
        clear(f"body / {key}", p["body"], p[key])
        for rise in range(0, 36, 3):
            clear(f"{key} drop {rise}", p["body"], Pos(Z=rise) * p[key])
    lip = front_lip()
    for device, button, shim_key in (("device", "button", None),
                                    ("device820", "buttonW3", "shim820"),
                                    ("device855", "buttonW3", "shim855")):
        clear(f"{button} reference / body", p[button], p["body"])
        clear(f"{device} / front lip at rest", p[device], lip)
        if volume(Pos(Y=-0.25) * p[device], lip) <= 0.05:
            raise ValueError(f"{device}: front lip does not catch forward travel")
        for rise in range(0, 101, 4):
            moved = Pos(Z=rise) * p[device]
            clear(f"{device} drop {rise}", p["body"], moved)
            if shim_key:
                clear(f"{device} drop {rise} / {shim_key}", p[shim_key], moved)
    for distance in range(0, 33):
        for key in PLUNGER_PARTS:
            clear(f"{key} enters from rear {distance}", Pos(Y=distance) * p[key], p["body"])

    for key in ("plunger", "tail"):
        clear(f"tail fastener / {key}", p[key], p["tailScrew"])
    clear("detachable stem / tail", p["plunger"], p["tail"])
    for shift in range(0, 29, 2):
        for key in ("rail", "servo", "cam", "horn", "hornScrew"):
            clear(f"motor assembly enters {shift} / {key}", Pos(Y=shift) * p[key], p["body"])
            if key in ("cam", "horn"):
                clear(f"motor assembly enters {shift} / {key} / tail",
                      Pos(Y=shift) * p[key], p["tail"])
    for offset in (-MOUNT_ADJ, MOUNT_ADJ):
        for key in ("rail", "servo"):
            clear(f"rail adjustment {offset} / {key}", Pos(Y=offset) * p[key], p["body"])
        clear(f"rail screws at adjustment {offset}", Pos(Y=offset) * p["rail"], p["railScrews"])

    print("Checking cam sweep and spring space", flush=True)
    pad_y = p["pad"].bounding_box().min.Y
    key_y = p["button"].bounding_box().max.Y
    tail_y = p["tail"].bounding_box().max.Y
    samples = []
    touch = None
    idle = None
    for angle in range(151):
        cam = turn(p["cam"], angle)
        travel = cam.bounding_box().min.Y - tail_y
        if idle is None:
            idle = travel
        if idle - travel > TRAVEL + 1e-7:
            break
        for key in PLUNGER_PARTS:
            moving = Pos(Y=travel) * p[key]
            clear(f"{key} / body at {angle}°", moving, p["body"])
            clear(f"{key} / cam at {angle}°", moving, cam)
        clear(f"cam / body at {angle}°", cam, p["body"])
        clear(f"cam / motor at {angle}°", cam, p["servo"])
        assert FREE_END + travel - SPRING_START > 3.8
        if touch is None and pad_y + travel <= key_y:
            prev_angle, prev_y = samples[-1]
            touch = prev_angle + (prev_y + pad_y - key_y) / (prev_y - travel)
        samples.append((angle, travel))
    if touch is None:
        raise ValueError("The modeled plunger never reaches the button")
    for button in ("button", "buttonW3"):
        shifted = Pos(Y=key_y - pad_y - 0.1) * p["pad"]
        assert volume(shifted, p[button]) > 0.1, button
    print(f"{len(samples)} cam samples; nominal first contact {touch:.2f}°; idle key gap {pad_y + idle - key_y:.2f} mm.")
    return {"samples": samples, "contact": touch, "rest": idle, "camPivot": (X, CAM_Y, Z),
            "buttonGap": pad_y + idle - key_y, "servoAdjustment": MOUNT_ADJ,
            "springStart": SPRING_START, "springSpan": FREE_END - SPRING_START}


PRINTS = {
    "body": ("01_rear_press_fixture", (0, 0, 0)),
    "rail": ("02_adjustable_servo_rail", (0, 0, 0)),
    "plunger": ("03_plunger_stem", (-90, 0, 0)),
    "pad": ("04_v6_tpu_pad", (0, 0, 0)),
    "cam": ("05_v6_eccentric_cam", (180, 0, 0)),
    "shim820": ("06_left_shim_2p1_mm", (0, 90, 0)),
    "shim855": ("07_left_shim_4p3_mm", (0, 90, 0)),
    "tail": ("08_removable_plunger_tail", (-90, 0, 0)),
}
STYLES = {
    "body": ("01 单槽测试座", "#4f676c", True), "rail": ("02 舵机调节梁", "#526c73", False),
    "plunger": ("03 防旋顶针", "#b7a0d8", False),
    "tail": ("08 可拆顶针尾帽", "#8270a7", False), "tailScrew": ("M2 × 8 尾帽沉头螺丝", "#abb7c2", False), "pad": ("04 TPU 触头", "#2ea99a", False),
    "cam": ("05 渐进凸轮", "#efae52", False), "shim820": ("06 WiFi 3 New 垫片", "#5da9aa", False),
    "shim855": ("07 WiFi 3 薄款垫片", "#82bd83", False), "spring": ("复位压簧", "#909eaa", False),
    "servo": ("MG90S 舵机", "#4282b0", False), "horn": ("21T 单叶舵盘", "#293641", False),
    "hornScrew": ("舵机原装中心螺丝", "#adb5c4", False),
    "servoScrews": ("舵机安装 M2 × 10 螺丝", "#a3aebb", False),
    "servoNuts": ("M2 螺母", "#8696a5", False),
    "railInserts": ("M3 舵机梁铜螺母", "#cea557", False),
    "railScrews": ("M3 × 8 舵机梁螺丝", "#a3aebb", False),
    "device": ("WiFi 3 Pro 参考件", "#e9ece7", True),
    "button": ("3 Pro 电源键", "#dc604c", False),
    "device820": ("WiFi 3 New 参考件", "#e9ece7", True),
    "device855": ("WiFi 3 薄款参考件", "#e9ece7", True),
    "buttonW3": ("WiFi 3 电源键", "#dc604c", False),
}


def labeled(key, shape):
    result = Pos() * shape
    result.label, color, _ = STYLES[key]
    result.color = Color(color)
    return result


def export(p, motion):
    OUT.mkdir(exist_ok=True)
    for key, (filename, rotation) in PRINTS.items():
        assembled = p[key]
        source = model.tpu_plunger_pad_v5_printable() if key == "pad" else assembled
        shape = Rot(*rotation) * source
        bb = shape.bounding_box()
        laid = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * shape
        if len(shape.solids()) != 1 or not shape.is_valid:
            raise ValueError(f"Invalid solid: {filename}")
        folder = OUT / "print" / ("TPU-95A" if key == "pad" else "PETG")
        if key in SHIMS:
            folder /= "optional-shims"
        folder.mkdir(parents=True, exist_ok=True)
        if not export_stl(laid, folder / f"{filename}.stl"):
            raise OSError(f"Unable to export {filename}")
        export_step(Compound(label=filename, children=[labeled(key, assembled)]), OUT / f"{filename}.step")

    first_contact = p["button"].bounding_box().max.Y - p["pad"].bounding_box().min.Y
    excluded = {"shim820", "shim855", "device820", "device855", "buttonW3"}
    for name, offset, angle in (("rear_press_assembly", motion["rest"], 0),
                                ("rear_press_first_contact", first_contact, motion["contact"])):
        assembly = []
        for key, shape in p.items():
            if key in excluded:
                continue
            if key in {"cam", "horn", "hornScrew"}:
                shape = turn(shape, angle)
            if key in PLUNGER_PARTS:
                shape = Pos(Y=offset) * shape
            if key == "spring":
                shape = spring(SPRING_START, FREE_END + offset)
            assembly.append(labeled(key, shape))
        export_step(Compound(label=name, children=assembly), OUT / f"{name}.step")

    motion["parts"] = [(key, *STYLES[key], *mesh_payload(shape)) for key, shape in p.items()]
    (ROOT.parent / "viewer" / "rear-press-single-data.js").write_text(
        "window.REAR_PRESS_SINGLE = " + json.dumps(motion, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    # Remove the previous flat STL layout after the sorted print files are ready.
    for filename, _ in PRINTS.values():
        (OUT / f"{filename}.stl").unlink(missing_ok=True)


if __name__ == "__main__":
    fixture = parts()
    export(fixture, check(fixture))
