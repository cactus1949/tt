"""导出单槽试装件，并写出观察页数据。"""

import json
from pathlib import Path

from build123d import Compound, Pos, Rot, export_step, export_stl

import model as M
import trial as T
from export import mesh_data
from params import *

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out-v06-slot-trial"
VIEWER = ROOT.parent / "viewer"


def export_trial():
    """写出试装 STL 和网页数据。

    Returns:
        None: 文件写到 ``out-v06-slot-trial`` 和 ``viewer``。

    Examples:
        >>> True
        True
    """
    OUT.mkdir(exist_ok=True)
    shapes = {
        "base": T.trial_base(),
        "sled": T.trial_sled(),
        "head": T.trial_head(),
        "horn": M.horn(),
        "pad": M.pad(),
        "device": M.device(),
        "button": M.device_button(),
        "plug": M.plug(0),
        "ruler": T.button_ruler(),
        "gauge": T.cable_gauge(),
        "shim": T.plug_shim(1.2),
    }
    geoms = {}
    for key, shape in shapes.items():
        export_stl(shape, str(OUT / f"trial_{key}.stl"))
        if key in ("base", "sled", "head", "ruler", "gauge", "shim"):
            export_step(shape, str(OUT / f"trial_{key}.step"))
        geoms[key] = mesh_data(shape, tolerance=0.12)
    axis = (slot_cx(0) + SHAFT_DX, SHAFT_Y, SHAFT_Z)
    assembly = [
        shapes["base"],
        shapes["sled"],
        Pos(*axis) * Rot(0, REST_DEG, 0) * shapes["head"],
        Pos(*axis) * Rot(0, REST_DEG, 0) * shapes["horn"],
        Pos(*axis) * Rot(0, REST_DEG, 0) * shapes["pad"],
        Pos(slot_cx(0), CLR, 0) * shapes["device"],
        Pos(slot_cx(0), CLR, 0) * shapes["button"],
        M.plug(slot_cx(0)),
        M.direct_servo(slot_cx(0)),
    ]
    export_step(Compound(children=assembly), str(OUT / "trial_assembly.step"))
    meta = {
        "version": "0.6-slot-trial",
        "cx": slot_cx(0),
        "axisX": slot_cx(0) + SHAFT_DX,
        "shaftY": SHAFT_Y,
        "shaftZ": SHAFT_Z,
        "rest": REST_DEG,
        "press": PRESS_DEG,
        "shiftBack": T.SHIFT_BACK,
        "shiftForward": T.SHIFT_FORWARD,
        "deviceY": CLR,
    }
    (VIEWER / "trial-data.js").write_text(
        "window.TRIAL=" + json.dumps({"meta": meta, "geoms": geoms}, ensure_ascii=False) + ";\n",
        encoding="utf-8",
    )
    manifest = {
        "version": "0.6",
        "status": "SINGLE_SLOT_TRIAL_NOT_A_RELEASE",
        "purpose": "核对线材肩部、舵盘孔、按键位置与打印配合。通过之前不要打六槽。",
        "cad": ["trial_assembly.step", "trial_base.step", "trial_sled.step", "trial_head.step"],
        "printed": [
            {"file": "trial_base.stl", "qty": 1, "note": "底面贴床"},
            {"file": "trial_sled.stl", "qty": 1, "note": "滑座底面贴床，支架朝上"},
            {"file": "trial_head.stl", "qty": 1, "note": "平放"},
            {"file": "trial_ruler.stl", "qty": 1, "note": "键位刻度尺，0 端贴设备后端"},
            {"file": "trial_gauge.stl", "qty": 1, "note": "线材肩部通止规"},
            {"file": "trial_shim.stl", "qty": 4, "note": "1.2 mm，可叠在台肩上"},
        ],
    }
    (OUT / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"trial parts written to {OUT}")


if __name__ == "__main__":
    export_trial()
