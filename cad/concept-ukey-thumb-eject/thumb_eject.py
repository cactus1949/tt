"""Single-slot UKey carrier with a thumb-driven lift and spring-return latch."""

from __future__ import annotations

import json
import sys
from itertools import combinations
from pathlib import Path

from build123d import (
    Color, Compound, Plane, Polygon, Pos, export_step, export_stl, extrude,
)

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "concept-ukey-3mechanisms"))
from ukey_3mech_demo import (  # noqa: E402
    B, _base_blank, build_common_parts, cyl_x, cyl_y, cyl_z, extrude_z_poly, lay_flat_z0,
    make_ukey_at, mesh_data, rbox_x, rbox_y, rbox_z,
)

OUT = HERE / "out"
TRAVEL = 18.5
DEAD_TRAVEL = 0.2
BOLT_TRAVEL = 2.8
PICKUP = 48.0
KEY_CENTER_Y = 65.8
KEY_PLUG_BOTTOM = 40.6
SPRING_FRONT_Y = 77.8
SPRING_REAR_Y = 83.1
SPRING_Z = 103.15


def yz_prism(half_width, points):
    profile = Plane.YZ * Polygon(*points, align=None)
    return Pos(-half_width, 0, 0) * extrude(profile, amount=2 * half_width, dir=(1, 0, 0))


def bolt_offset(lift):
    return max(0.0, min(lift - DEAD_TRAVEL, BOLT_TRAVEL))


def make_frame():
    frame = _base_blank()
    frame += rbox_z(-10.9, 10.9, 68.5, 82.8, 41.0, 104.5, 1.2)
    # The USB-A plug passes through the sled and sits above a blind floor.
    frame -= B(-10.55, 10.55, 60.2, 71.55, 39.4, 105.0)
    frame -= B(-4.5, 4.5, 71.25, 75.1, 49.9, 105.0)
    frame -= B(-1.85, 1.85, 74.4, 77.8, 73.6, 105.0)
    # The lower and upper faces of the neck slot are the hard travel stops.
    frame -= B(-3.35, 3.35, 74.55, 82.9, 61.0, 92.0)
    frame -= rbox_y(-7.35, 7.35, 79.6, 83.0, 60.2, 93.5, 1.2)
    frame -= B(-3.12, 3.12, 71.3, 82.42, 102.2, 105.0)
    frame -= B(-1.7, 1.7, 74.45, 80.0, 95.3, 104.6)
    frame -= B(-1.55, 1.55, 77.65, 82.9, 101.65, 105.0)
    # Wider entry at the rim. The thumb travel and bolt guide stay protected.
    frame -= rbox_z(-10.75, 10.75, 60.05, 71.6, 101.75, 105.0, 0.65)
    for x in (-4.7, 4.7):
        frame -= cyl_z(x, 78.8, 100.1, 0.8, 4.6)
    for z in (61.5, 61.5 + TRAVEL):
        frame -= cyl_x(4.49, 73.31, z, 2.08, 8.0)
    for x0, x1 in ((-11.45, -10.42), (10.42, 11.45)):
        frame -= rbox_x(x0, x1, 63.9, 67.7, 73.3, 93.7, 0.75)
    return frame


def make_sled():
    fork = rbox_z(-9.25, 9.25, 61.45, 74.55, 50.4, 52.6, 0.6)
    fork -= B(-6.4, 6.4, 63.15, 68.45, 50.0, 53.0)
    fork -= B(-10.0, -4.2, 71.25, 75.0, 50.0, 53.0)
    fork -= B(4.2, 10.0, 71.25, 75.0, 50.0, 53.0)
    stem = B(-4.2, 4.2, 71.65, 74.65, 51.2, 83.7)
    # A 1:1 ramp retracts the latch. The vertical face holds it retracted.
    cam = yz_prism(1.49, [
        (74.2, 74.3), (77.45, 74.3), (77.45, 92.5),
        (74.45, 95.5), (74.45, 97.2), (74.2, 97.2),
    ])
    sled = fork + stem + cam
    sled -= B(-3.07, 3.07, 73.56, 74.72, 62.25, 72.25)
    sled -= cyl_y(0, 71.75, 67.45, 0.82, 2.1)
    sled -= cyl_x(3.1, 73.31, 61.5, 1.3, 1.3)
    return sled


def make_thumb(recess=0.0):
    # Attach from outside after lowering the sled in through the top.
    neck = B(-3.0, 3.0, 74.71, 80.4 - recess, 61.0, 73.5)
    tongue = B(-3.0, 3.0, 73.68, 74.85, 62.35, 72.15)
    pad = rbox_y(-5.95, 5.95, 80.0 - recess, 82.25 - recess, 62.0, 73.5, 1.15)
    thumb = neck + tongue + pad
    thumb -= cyl_y(0, 73.5, 67.45, 1.1, 9.0)
    thumb -= cyl_y(0, 80.95 - recess, 67.45, 1.85, 1.55)
    for z in (64.1, 70.2, 71.7):
        thumb -= B(-4.5, 4.5, 81.65 - recess, 82.5 - recess, z, z + 0.6)
    return thumb


def make_bolt():
    # The flat underside takes the axial load. The upper bevel admits the key.
    tongue = yz_prism(2.8, [
        (69.0, 102.45), (SPRING_FRONT_Y, 102.45),
        (SPRING_FRONT_Y, 104.1), (71.45, 104.1),
    ])
    # The center slot lets the thin cam pass as the sled reaches its upper stop.
    tongue -= B(-1.76, 1.76, 70.95, 74.92, 102.3, 104.2)
    follower = B(-1.38, 1.38, 74.65, 76.6, 95.5, 102.85)
    return tongue + follower


def make_keeper():
    roof = rbox_z(-6.25, 6.25, 71.7, 84.65, 104.5, 106.2, 0.65)
    rear = B(-3.0, 3.0, SPRING_REAR_Y, 84.45, 101.65, 104.75)
    keeper = roof + rear
    keeper -= B(-1.85, 1.85, 74.05, 77.8, 104.3, 106.4)
    for x in (-4.7, 4.7):
        keeper -= cyl_z(x, 78.8, 104.25, 1.09, 2.25)
    return keeper


def make_hardware():
    return {
        "pad_left": rbox_x(-11.35, -10.04, 64.05, 67.55, 73.5, 93.5, 0.7),
        "pad_right": rbox_x(10.04, 11.35, 64.05, 67.55, 73.5, 93.5, 0.7),
        "magnet_closed": cyl_x(4.55, 73.31, 61.5, 2.0, 2.0),
        "magnet_open": cyl_x(4.55, 73.31, 61.5 + TRAVEL, 2.0, 2.0),
        "steel_target": cyl_x(3.12, 73.31, 61.5, 1.24, 1.05),
    }


def make_parts():
    common = build_common_parts()
    body, plug, button = make_ukey_at(KEY_CENTER_Y, KEY_PLUG_BOTTOM)
    return {
        **common,
        "frame": make_frame(),
        "sled": make_sled(),
        "thumb": make_thumb(),
        "bolt": make_bolt(),
        "keeper": make_keeper(),
        "uk_body": body,
        "uk_plug": plug - body,
        "uk_button": button - body,
        **make_hardware(),
    }


def spring_envelope(offset):
    return cyl_y(0, SPRING_FRONT_Y + offset, SPRING_Z, 1.2,
                 SPRING_REAR_Y - SPRING_FRONT_Y - offset)


KEY_PARTS = ("uk_body", "uk_plug", "uk_button")
SLED_PARTS = ("sled", "thumb", "steel_target")
FIXED = ("frame", "dev", "dev_btn", "dev_lens", "fpc", "fem_metal", "cover",
         "cap", "keeper", "pad_left", "pad_right", "magnet_closed", "magnet_open")


def posed(parts, lift, extraction=0.0):
    return {
        **{name: parts[name] for name in FIXED},
        **{name: Pos(Z=lift) * parts[name] for name in SLED_PARTS},
        **{name: Pos(Z=lift + extraction) * parts[name] for name in KEY_PARTS},
        "bolt": Pos(Y=bolt_offset(lift)) * parts["bolt"],
        "spring_envelope": spring_envelope(bolt_offset(lift)),
    }


def intersection_volume(first, second):
    # Reject separated or merely touching bounding boxes before invoking OCC.
    a, b = first.bounding_box(), second.bounding_box()
    for axis in ("X", "Y", "Z"):
        if min(getattr(a.max, axis), getattr(b.max, axis)) - max(
            getattr(a.min, axis), getattr(b.min, axis)
        ) <= 1e-6:
            return 0.0
    return sum(shape.volume for shape in (first.intersect(second) or ()))


REFERENCE_PARTS = ("dev", "dev_btn", "dev_lens", "fpc", "fem_metal", "cover", "cap")


def verify(parts, *, pose_at=posed, fixed=FIXED, carrier_housing="frame",
           spring_working_length=SPRING_REAR_Y - SPRING_FRONT_Y - BOLT_TRAVEL):
    moving = ("bolt", "spring_envelope", *SLED_PARTS, *KEY_PARTS)
    # The common mockup intentionally embeds the WiFi cosmetic inserts.
    fixed_pairs = [(a, b) for a, b in combinations(fixed, 2)
                   if not (a in REFERENCE_PARTS and b in REFERENCE_PARTS)]
    moving_pairs = list(combinations(moving, 2))
    moving_pairs += [(a, b) for a in moving for b in fixed]
    worst = 0.0

    def check(pose, pairs, position):
        nonlocal worst
        for a, b in pairs:
            volume = intersection_volume(pose[a], pose[b])
            worst = max(worst, volume)
            if volume > 0.002:
                raise ValueError(f"{position}: {a} intersects {b} by {volume:.5f} mm³")

    check(pose_at(parts, 0), fixed_pairs, "static")
    lifts = sorted({0.0, DEAD_TRAVEL, TRAVEL, 3.0}
                   | {i / 10 for i in range(1, 31)}
                   | {i / 2 for i in range(7, 38)})
    for lift in lifts:
        check(pose_at(parts, lift), moving_pairs, f"lift {lift:.2f} mm")
    extractions = [i * 0.5 for i in range(1, round(2 * PICKUP) + 1)]
    for extraction in extractions:
        pose = pose_at(parts, TRAVEL, extraction)
        check(pose, [(a, b) for a, b in moving_pairs if a in KEY_PARTS or b in KEY_PARTS],
              f"extraction {extraction:.2f} mm")

    # The bare sled enters from above before the thumb and keeper are fitted.
    assembly_lifts = range(0, 56)
    for lift in assembly_lifts:
        for name in ("sled", "steel_target"):
            assert intersection_volume(Pos(Z=lift) * parts[name], parts[carrier_housing]) <= 0.002, (
                f"{name} obstructed during assembly at {lift} mm"
            )

    # A locked key must meet the underside of the latch if pulled upward.
    key = Pos(Z=5.0) * parts["uk_body"]
    assert intersection_volume(key, parts["bolt"]) > 1.0, "Latch fails to retain key"
    # The thumb cannot overrun the rail stops and remove the carrier.
    for limit in (-0.3, TRAVEL + 0.3):
        assert intersection_volume(Pos(Z=limit) * parts["thumb"], parts[carrier_housing]) > 1.0
    assert spring_working_length >= 2.45
    print(f"{len(lifts)} lift + {len(extractions)} extraction + "
          f"{len(assembly_lifts)} assembly poses checked. "
          f"Maximum interference {worst:.5f} mm³.", flush=True)


STYLES = {
    "dev": ("WiFi", "#edeef0", "device"),
    "dev_btn": ("电源键", "#a3afb4", "device"),
    "dev_lens": ("显示窗", "#1d2c35", "device"),
    "fpc": ("FPC", "#ed803b", "hardware"),
    "fem_metal": ("Type-C", "#a7b4c0", "metal"),
    "cover": ("线槽盖", "#2d3b40", "shell"),
    "cap": ("顶部压帽", "#2d3b40", "shell"),
    "frame": ("外骨骼", "#2d3b40", "shell"),
    "keeper": ("锁舌压盖", "#586269", "shell"),
    "sled": ("滑座与托叉", "#39c2aa", "sled"),
    "thumb": ("拇指推块", "#39c2aa", "sled"),
    "steel_target": ("定位铁片", "#a7b4c0", "sled"),
    "bolt": ("横向锁舌", "#e5a84b", "bolt"),
    "uk_body": ("UKey", "#18252d", "key"),
    "uk_plug": ("USB-A", "#a7b4c0", "key"),
    "uk_button": ("UKey 按钮", "#4382d3", "key"),
    "pad_left": ("TPU 防晃条", "#8e9da6", "hardware"),
    "pad_right": ("TPU 防晃条", "#8e9da6", "hardware"),
    "magnet_closed": ("收纳定位磁铁", "#cf5751", "hardware"),
    "magnet_open": ("取出定位磁铁", "#cf5751", "hardware"),
}

PRINTABLE = {
    "frame": (0, 90, 0),
    "keeper": (180, 0, 0),
    "sled": (0, 90, 0),
    "thumb": (90, 0, 0),
    "bolt": (0, 90, 0),
    "pad_left": (0, -90, 0),
    "pad_right": (0, 90, 0),
    "cap": (180, 0, 0),
    "cover": (90, 0, 0),
}


def export_models(parts, out, printable, pose_at, styles):
    out.mkdir(exist_ok=True)
    for name, rotation in printable.items():
        part = parts[name]
        if not part.is_valid or len(part.solids()) != 1:
            raise ValueError(f"{name} must be one valid solid")
        if not export_stl(lay_flat_z0(part, *rotation), out / f"{name}.stl"):
            raise IOError(f"Failed to export {name}.stl")

    for title, lift in (("locked", 0.0), ("raised", TRAVEL)):
        children = []
        for name, shape in pose_at(parts, lift).items():
            label, color, _ = styles.get(name, ("弹簧空间包络", "#a7b4c0", "hardware"))
            shape.label = f"{name}_{label}"
            shape.color = Color(color)
            children.append(shape)
        if not export_step(Compound(label=title, children=children), out / f"{title}.step"):
            raise IOError(f"Failed to export {title}.step")


def export(parts):
    export_models(parts, OUT, PRINTABLE, posed, STYLES)
    payload = {
        "travel": TRAVEL, "deadTravel": DEAD_TRAVEL, "boltTravel": BOLT_TRAVEL,
        "pickup": PICKUP, "springFront": SPRING_FRONT_Y, "springRear": SPRING_REAR_Y,
        "springZ": SPRING_Z,
        "parts": {name: dict(zip(("label", "color", "role"), STYLES[name]))
                  | mesh_data(shape, tolerance=0.10) for name, shape in parts.items()},
    }
    (HERE / "thumb-eject-data.js").write_text(
        "window.THUMB_EJECT = " + json.dumps(payload, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    model = make_parts()
    verify(model)
    export(model)
