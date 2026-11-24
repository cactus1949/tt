"""单槽试装夹具的几何检查。"""

import unittest

from build123d import Pos

import model as M
import trial as T
from params import *


def _button(from_rear):
    """按距后端的距离做一颗电源键。

    Args:
        from_rear (float): 键中心到设备后端的距离，单位 mm。

    Returns:
        Part: 放到 0 号槽后的按键实体。

    Examples:
        >>> _button(10).bounding_box().max.Z > 58
        True
    """
    center = DEV_L - from_rear
    shape = M.B(-2.5, 2.5, center - 3.5, center + 3.5, DEV_W - 0.01, DEV_W + BTN_PROTRUDE)
    return Pos(slot_cx(0), CLR, 0) * shape


class SlotTrialTests(unittest.TestCase):
    """确认试装件能覆盖未实测的键位和舵盘孔，并且不与设备相撞。"""

    def test_printed_parts_are_single_solids(self):
        """试装打印件各自是一个有效实体。"""
        for shape in (T.trial_base(), T.trial_sled(), T.trial_head(), T.button_ruler(), T.cable_gauge(), T.plug_shim(0.6)):
            self.assertTrue(shape.is_valid)
            self.assertEqual(len(shape.solids()), 1)

    def test_sled_clears_the_device_across_its_travel(self):
        """滑座在全部行程内停在设备左侧面之外。"""
        device = Pos(slot_cx(0), CLR, 0) * M.device()
        for shift in (-T.SHIFT_BACK, 0, T.SHIFT_FORWARD):
            sled = Pos(0, shift, 0) * T.trial_sled()
            self.assertLess((sled & device).volume, 1e-6, shift)

    def test_base_clears_sled_and_plug(self):
        """底座、滑座和插头占位不叠在一起。"""
        base = T.trial_base()
        self.assertLess((base & T.trial_sled()).volume, 1e-6)
        self.assertLess((base & M.plug(slot_cx(0))).volume, 1e-4)

    def test_nominal_pad_hits_the_photo_button_only(self):
        """名义位置压到照片上的 23 mm 键位，够不到旧的 10 mm 假设。"""
        pad = M.moving_parts(1, 0)["pad"]
        self.assertGreater((pad & _button(23)).volume, 1)
        self.assertLess((pad & _button(10)).volume, 1e-6)

    def test_rear_shift_still_reaches_the_old_assumption(self):
        """滑座向后端移 13 mm 后，仍能压到距后端 10 mm 的位置。"""
        pad = Pos(0, 13, 0) * M.moving_parts(1, 0)["pad"]
        self.assertGreater((pad & _button(10)).volume, 1)
        self.assertLess((pad & _button(23)).volume, 1e-6)

    def test_rest_head_stays_beside_the_slot(self):
        """收起的试装压头不进入设备所在的竖直通道。"""
        limit = slot_cx(0) - DEV_T / 2 - 0.5
        for shift in (-T.SHIFT_BACK, 0, T.SHIFT_FORWARD):
            self.assertLess(T.trial_moving(0, shift).bounding_box().max.X, limit, shift)

    def test_horn_slot_accepts_unknown_hole_spacing(self):
        """4 到 14 mm 内的舵盘孔能穿过压头，槽外的孔不行。"""
        head = T.trial_head()
        for distance in (4.6, 8, 13.4):
            screw = M.cyl_y(distance, -4, 0, 1.0, 8)
            self.assertLess((head & screw).volume, 1e-6, distance)
        blocked = M.cyl_y(1.5, -4, 0, 1.0, 8)
        self.assertGreater((head & blocked).volume, 0.5)
