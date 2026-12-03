"""Removable UKey cartridge on the Type-C side of the WiFi enclosure."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from build123d import Color, Compound, Pos, Rot, chamfer, export_step

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "concept-ukey-thumb-eject"))
from thumb_eject import (  # noqa: E402
    B, BOLT_TRAVEL, DEAD_TRAVEL, FIXED, KEY_CENTER_Y, KEY_PARTS, KEY_PLUG_BOTTOM,
    PICKUP, PRINTABLE, SLED_PARTS, STYLES, TRAVEL, _base_blank, bolt_offset,
    build_common_parts, cyl_x, cyl_y, cyl_z, export_models, extrude_z_poly, intersection_volume,
    make_hardware, make_sled, make_thumb, make_ukey_at, mesh_data, rbox_y,
    rbox_x, rbox_z, verify, yz_prism,
)

OUT = HERE / "out"
POWER_SIDE = 60.95
POSITION = Pos(0, 51.6, 0) * Rot(0, 0, 180)
CARTRIDGE_FRONT = 58.85
CARTRIDGE_REAR = 82.95
MOUNT_X = 8.35
RAIL_Z = (47.0, 73.0)
SCREW_Z = (41.7, 67.0)
MOUNT_DROP = 7.5
MOUNT_SEPARATION = 25.0
TONGUE_HALF_HEIGHT = 2.65
MAIN_CORNER_RADIUS = 8.0
MAIN_CHAMFER = 1.2
SPRING_FRONT = 76.6
SPRING_REAR = 81.9
SPRING_Z = 99.3
MOUNT_PARTS = ("mount_lower", "mount_upper")
OPPOSITE_FIXED = FIXED + ("cartridge", *MOUNT_PARTS)
HOST_PARTS = ("frame", "cover", "fpc", "cap", "dev", "dev_btn", "dev_lens", "fem_metal")
MODULE_PARTS = ("cartridge", "keeper", "bolt", "pad_left", "pad_right",
                "magnet_closed", "magnet_open", *KEY_PARTS, *SLED_PARTS)


def main_outline():
    outline = rbox_x(-12, 12, -7.2, POWER_SIDE, -9.5, 104.5, MAIN_CORNER_RADIUS)
    outer_rim = [edge for edge in outline.edges() if abs(abs(edge.center().X) - 12) < 0.01]
    return chamfer(outer_rim, MAIN_CHAMFER)


def dovetail(z0, z1, steps):
    left = [(MOUNT_X - half_width, y) for y, half_width in steps]
    right = [(MOUNT_X + half_width, y) for y, half_width in reversed(steps)]
    return extrude_z_poly(z0, z1, left + right)


def make_frame(outline):
    frame = _base_blank() & outline
    for z in RAIL_Z:
        bottom = z - TONGUE_HALF_HEIGHT
        entry = z + MOUNT_DROP
        rail_top = entry + 3.06
        frame -= POSITION * dovetail(bottom, rail_top, [
            (56.19, 2.37), (57.24, 2.37), (58.67, 1.44), (59.24, 1.44),
        ])
        # The full-width entry lets the matching tongue approach from the side.
        frame -= POSITION * rbox_y(MOUNT_X - 2.50, MOUNT_X + 2.50, 56.18, 59.28,
                                    entry - 3.04, rail_top, 0.30)
    for z in SCREW_Z:
        frame -= POSITION * cyl_y(MOUNT_X, 53.38, z, 0.84, 5.77)
    return frame


def make_cartridge():
    shell = rbox_z(-12, 12, CARTRIDGE_FRONT, CARTRIDGE_REAR, 38.1, 104.5, 0.85)
    # The body bore is straight to the rim. The floor isolates the USB-A plug.
    shell -= B(-10.55, 10.55, 60.2, 71.55, 39.4, 105.0)
    shell -= rbox_z(-10.75, 10.75, 60.05, 71.6, 101.75, 105.0, 0.65)
    shell -= B(-4.5, 4.5, 71.25, 75.1, 49.9, 105.0)
    shell -= B(-1.85, 1.85, 74.4, 77.8, 73.6, 105.0)
    shell -= B(-3.35, 3.35, 74.55, 83.2, 61.0, 92.0)
    shell -= rbox_y(-7.35, 7.35, 78.85, 83.2, 60.2, 93.5, 1.2)
    shell -= B(-3.12, 3.12, 71.3, 80.05, 102.2, 105.0)
    shell -= B(-1.7, 1.7, 74.45, 80.0, 95.3, 105.0)
    # Put the spring behind the follower and recess its rear wall.
    shell -= B(-1.55, 1.55, 76.58, 82.02, 97.85, 105.0)
    shell -= B(-2.95, 2.95, 81.65, 83.1, 97.55, 105.0)
    for x in (-4.7, 4.7):
        shell -= cyl_z(x, 79.05, 100.1, 0.8, 4.6)
    for z in (61.5, 61.5 + TRAVEL):
        shell -= cyl_x(4.49, 73.31, z, 2.08, 8.0)
    for x0, x1 in ((-11.45, -10.42), (10.42, 11.45)):
        shell -= rbox_x(x0, x1, 63.9, 67.7, 73.3, 93.7, 0.75)

    for z in RAIL_Z:
        tongue = dovetail(z - TONGUE_HALF_HEIGHT, z + TONGUE_HALF_HEIGHT, [
            (56.45, 2.10), (57.10, 2.10), (58.37, 1.15), (59.1, 1.15),
        ])
        bottom_edges = [edge for edge in tongue.edges()
                        if abs(edge.center().Z - (z - TONGUE_HALF_HEIGHT)) < 0.01]
        shell += chamfer(bottom_edges, 0.30)
    for z in SCREW_Z:
        shell -= cyl_y(MOUNT_X, 58.65, z, 1.11, 1.17)
        shell -= cyl_y(MOUNT_X, 59.55, z, 1.92, 24.0)
    return shell


def make_bolt():
    tongue = yz_prism(2.8, [
        (69.0, 102.45), (76.85, 102.45), (76.85, 104.1), (71.45, 104.1),
    ])
    tongue -= B(-1.76, 1.76, 70.95, 74.92, 102.3, 104.2)
    follower = B(-1.38, 1.38, 74.65, SPRING_FRONT, 95.5, 102.85)
    return tongue + follower


def make_keeper():
    roof = rbox_z(-6.25, 6.25, 71.7, CARTRIDGE_REAR, 104.5, 105.85, 0.6)
    rear = B(-2.72, 2.72, SPRING_REAR, 82.88, 97.75, 104.75)
    keeper = roof + rear
    keeper -= B(-1.85, 1.85, 74.05, 77.8, 104.3, 106.05)
    for x in (-4.7, 4.7):
        keeper -= cyl_z(x, 79.05, 104.25, 1.09, 1.8)
    return keeper


def make_mount(z):
    # Represent the root of the self-tapping screw in its pilot hole.
    return cyl_y(MOUNT_X, 53.55, z, 0.81, 6.0) + cyl_y(MOUNT_X, 59.55, z, 1.75, 1.2)


def make_parts():
    body, plug, button = make_ukey_at(KEY_CENTER_Y, KEY_PLUG_BOTTOM)
    cartridge_parts = {
        "cartridge": make_cartridge(),
        "sled": make_sled(),
        "thumb": make_thumb(recess=0.7),
        "bolt": make_bolt(),
        "keeper": make_keeper(),
        "uk_body": body,
        "uk_plug": plug - body,
        "uk_button": button - body,
        **make_hardware(),
        **{name: make_mount(z) for name, z in zip(MOUNT_PARTS, SCREW_Z)},
    }
    outline = main_outline()
    common = build_common_parts()
    common["cap"] &= outline
    return {
        **common,
        "frame": make_frame(outline),
        **{name: POSITION * part for name, part in cartridge_parts.items()},
    }


def posed(parts, lift, extraction=0.0):
    offset = bolt_offset(lift)
    spring = cyl_y(0, SPRING_FRONT + offset, SPRING_Z, 1.2,
                   SPRING_REAR - SPRING_FRONT - offset)
    return {
        **{name: parts[name] for name in OPPOSITE_FIXED},
        **{name: Pos(Z=lift) * parts[name] for name in SLED_PARTS},
        **{name: Pos(Z=lift + extraction) * parts[name] for name in KEY_PARTS},
        "bolt": Pos(Y=-offset) * parts["bolt"],
        "spring_envelope": POSITION * spring,
    }


def check_mounting(parts):
    for name, shape in posed(parts, 0).items():
        assert shape.bounding_box().max.Y <= POWER_SIDE + 1e-6, name

    # Follow the full assembled cartridge through side insertion and the downward slide.
    installed = posed(parts, 0)
    route = [(-offset, MOUNT_DROP) for offset in (25, 16, 8, 4, 2, 1, 0.5, 0.25, 0)]
    route += [(0, step / 4) for step in range(30)]
    for y, z in route:
        shift = Pos(Y=y, Z=z)
        for name in (*MODULE_PARTS, "spring_envelope"):
            moving_part = shift * installed[name]
            for host in HOST_PARTS:
                volume = intersection_volume(moving_part, parts[host])
                if volume > 0.002:
                    raise ValueError(f"Mount at Y={y}, Z={z}: {name} hits {host} by {volume:.4f} mm³")
    for axis, blocked in (("outward", Pos(Y=-1.0)), ("downward", Pos(Z=-0.30))):
        assert intersection_volume(blocked * parts["cartridge"], parts["frame"]) > 1, axis
    print(f"{len(route)} mounting poses checked. Rails capture side load and stop downward travel.", flush=True)
    for z in SCREW_Z:
        driver = POSITION * cyl_y(MOUNT_X, 59.56, z, 1.8, 32.0)
        for name in ("cartridge", "sled", "thumb", "keeper", "fpc"):
            assert intersection_volume(driver, parts[name]) <= 0.002, (z, name)


def export_separated(parts, styles):
    children = []
    for name, shape in posed(parts, 0).items():
        if name in MOUNT_PARTS:
            continue
        offset = Pos() if name in HOST_PARTS else Pos(Y=-MOUNT_SEPARATION, Z=MOUNT_DROP)
        child = offset * shape
        label, color, _ = styles.get(name, ("弹簧空间包络", "#a7b4c0", "hardware"))
        child.label = f"{name}_{label}"
        child.color = Color(color)
        children.append(child)
    if not export_step(Compound(label="slide-in separated", children=children), OUT / "separated.step"):
        raise IOError("Failed to export separated.step")
    for name in ("frame", "cartridge"):
        solid = Pos() * parts[name].solid()
        solid.label = name
        model = Compound(label=name, children=[solid])
        if not export_step(model, OUT / f"{name}.step"):
            raise IOError(f"Failed to export {name}.step")


def export(parts):
    styles = {
        **STYLES,
        "cartridge": ("可拆式 UKey 仓", "#38524f", "shell"),
        "mount_lower": ("UKey 仓下固定螺丝", "#8b9ba4", "metal"),
        "mount_upper": ("UKey 仓上固定螺丝", "#8b9ba4", "metal"),
    }
    printable = {**PRINTABLE, "cartridge": (0, 90, 0)}
    export_models(parts, OUT, printable, posed, styles)
    export_separated(parts, styles)
    payload = {
        "travel": TRAVEL, "deadTravel": DEAD_TRAVEL, "boltTravel": BOLT_TRAVEL,
        "pickup": PICKUP, "springFront": 51.6 - SPRING_FRONT,
        "springRear": 51.6 - SPRING_REAR, "springZ": SPRING_Z, "side": -1,
        "mount": {
            "drop": MOUNT_DROP, "separation": MOUNT_SEPARATION, "screws": MOUNT_PARTS,
            "parts": MODULE_PARTS,
        },
        "parts": {name: dict(zip(("label", "color", "role"), styles[name]))
                  | mesh_data(shape, tolerance=0.10) for name, shape in parts.items()},
    }
    (HERE / "thumb-eject-data.js").write_text(
        "window.THUMB_EJECT = " + json.dumps(payload, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    box = posed(parts, 0)["frame"].bounding_box()
    width = box.max.Y - parts["cartridge"].bounding_box().min.Y
    print(f"Locked width: {width:.2f} mm. Power-side datum Y={POWER_SIDE:.2f} mm.")


if __name__ == "__main__":
    model = make_parts()
    check_mounting(model)
    verify(model, pose_at=posed, fixed=OPPOSITE_FIXED, carrier_housing="cartridge",
           spring_working_length=SPRING_REAR - SPRING_FRONT - BOLT_TRAVEL)
    export(model)
