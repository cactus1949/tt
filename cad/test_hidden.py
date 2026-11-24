import unittest

from build123d import Pos, RegularPolygon, extrude

import model as M
import params as P


class ModularRackTests(unittest.TestCase):
    def test_extension_aligns_after_two_slot_host(self):
        self.assertTrue(hasattr(P, "MAIN_W"), "modular dimensions are not implemented")
        self.assertAlmostEqual(P.slot_cx(2) - P.slot_cx(1), 42.0)
        self.assertAlmostEqual(P.MAIN_W + P.CELL_CX, P.slot_cx(2))

    def test_home_head_leaves_the_insertion_column_clear(self):
        self.assertTrue(hasattr(M, "moving_parts"), "direct hidden drive is not implemented")
        device_left = P.slot_cx(0) - P.DEV_T / 2
        for shape in M.moving_parts(0, 0).values():
            self.assertLess(shape.bounding_box().max.X, device_left - 0.5)

    def test_cover_leaves_device_insertion_clear(self):
        self.assertTrue(hasattr(M, "cover"), "removable module cover is not implemented")
        for count, controller in ((1, False), (2, True)):
            cover = M.cover(count, controller)
            offset = P.CTRL_W if controller else 0
            for slot in range(count):
                cx = offset + P.CELL_CX + slot * P.PITCH
                column = M.B(cx - P.DEV_T / 2, cx + P.DEV_T / 2,
                             P.CLR, P.CLR + P.DEV_L, 0, 125)
                self.assertLess((cover & column).volume, 1e-6)

    def test_head_sweep_clears_cover_and_device(self):
        self.assertTrue(hasattr(M, "moving_parts"), "direct hidden drive is not implemented")
        offset = P.slot_cx(0) - P.CELL_CX
        cover = Pos(offset, 0, 0) * M.cover(1, False)
        device = Pos(P.slot_cx(0), P.CLR, 0) * M.device()
        button = Pos(P.slot_cx(0), P.CLR, 0) * M.device_button()
        fixed = Pos(offset, 0, 0) * M.tray(1, False)
        for step in range(11):
            parts = M.moving_parts(step / 10, 0)
            for name in ("head", "horn"):
                self.assertLess((parts[name] & device).volume, 1e-6, (step, name, "device"))
                self.assertLess((parts[name] & cover).volume, 1e-6, (step, name, "cover"))
                self.assertLess((parts[name] & fixed).volume, 1e-6, (step, name, "frame"))
            self.assertLess((parts["head"] & button).volume, 1e-6)

    def test_assembled_cover_clears_fixed_module_parts(self):
        for count, controller in ((1, False), (2, True)):
            fixed = M.tray(count, controller) + M.base(count, controller)
            self.assertLess((M.cover(count, controller) & fixed).volume, 1e-6, (count, controller))

    def test_servo_fits_in_the_hidden_bay(self):
        self.assertTrue(hasattr(M, "direct_servo"), "local servo is not implemented")
        servo = M.direct_servo(P.CELL_CX)
        self.assertLess((servo & M.cover(1, False)).volume, 1e-6)
        self.assertLess((servo & M.tray(1, False)).volume, 1e-6)

    def test_module_parts_are_single_valid_solids(self):
        self.assertTrue(hasattr(M, "tray"), "module trays are not implemented")
        for count, controller in ((1, False), (2, True)):
            for shape in (M.tray(count, controller), M.base(count, controller), M.cover(count, controller)):
                self.assertTrue(shape.is_valid)
                self.assertEqual(len(shape.solids()), 1)
        for shape in (M.press_head(), M.slot_module(), M.join_plate()):
            self.assertTrue(shape.is_valid)
            self.assertEqual(len(shape.solids()), 1)

    def test_interface_holders_clear_base_columns(self):
        for count, controller in ((1, False), (2, True)):
            base = M.base(count, controller)
            for cx in P.cell_centres(count, controller):
                self.assertLess((base & M.slot_module(cx)).volume, 1e-6, (count, cx))

    def test_tray_screws_pass_through_controller_floor(self):
        tray = M.tray(2, True)
        for x, y in M.screw_xy(2, True):
            probe = M.cyl_z(x, y, -5, 1.5, 9)
            self.assertLess((tray & probe).volume, 1e-6, (x, y))

    def test_board_envelopes_clear_structural_columns(self):
        base = M.base(2, True)
        for name, (shape, *_rest) in M.boards().items():
            self.assertLess((base & shape).volume, 1e-6, name)

    def test_cover_rear_tabs_support_both_fastening_points(self):
        for count, controller in ((1, False), (2, True)):
            cover = M.cover(count, controller)
            for x, y in M.screw_xy(count, controller):
                if y == 133:
                    ring = M.cyl_z(x, y, 1, 3, 1) - M.cyl_z(x, y, 0, 1.8, 3)
                    self.assertGreater((ring & cover).volume, 17, (count, x))

    def test_control_cover_is_low_and_rear_cabin_is_continuous(self):
        cover = M.cover(2, True)
        self.assertLess((cover & M.B(0, 5, 10, 50, 15, 45)).volume, 1e-6)
        self.assertGreater((cover & M.B(10, 60, 128, 129, 65, 80)).volume, 700)

    def test_cover_has_front_seats_and_lifts_clear(self):
        self.assertTrue(hasattr(M, "cover_seats"), "cover front seats are missing")
        for count, controller in ((1, False), (2, True)):
            cover, tray = M.cover(count, controller), M.tray(count, controller)
            for x, y in M.cover_seats(count, controller):
                self.assertGreater((cover & M.B(x - 1, x + 1, y - 1, y + 1, 33, 34)).volume, 3)
                self.assertGreater((tray & M.B(x - 1, x + 1, y - 1, y + 1, 31, 32)).volume, 3)
            for dz in (0.1, 1, 10, 30, 90):
                self.assertLess(((Pos(0, 0, dz) * cover) & tray).volume, 1e-6)

    def test_cover_lifts_past_installed_servos_and_home_heads(self):
        for count, controller in ((1, False), (2, True)):
            cover = M.cover(count, controller)
            for c in P.cell_centres(count, controller):
                servo = M.direct_servo(c)
                offset = c - P.slot_cx(0)
                moving = [Pos(offset, 0, 0) * s for s in M.moving_parts(0, 0).values()]
                for dz in (0, 0.1, 1, 10, 15, 20, 30, 90):
                    lifted = Pos(0, 0, dz) * cover
                    self.assertLess((lifted & servo).volume, 1e-6, (count, c, dz, "servo"))
                    for shape in moving:
                        self.assertLess((lifted & shape).volume, 1e-6, (count, c, dz, "head"))

    def test_join_screws_and_nuts_fit_after_all_base_posts_are_added(self):
        for count, controller in ((1, False), (2, True)):
            base = M.base(count, controller)
            width = P.module_width(count, controller)
            for x in (6, width - 6):
                for y in (12, 122):
                    screw = M.cyl_z(x, y, -50, 1.5, 12)
                    nut = Pos(x, y, -44.4) * extrude(RegularPolygon(3.1, 6), amount=2.4)
                    self.assertLess((base & screw).volume, 1e-6, (count, x, y, "screw"))
                    self.assertLess((base & nut).volume, 1e-6, (count, x, y, "nut"))

    def test_front_lip_leaves_upper_grasp_area_open(self):
        tray = M.tray(2, True)
        self.assertLess((tray & M.B(95, 103, -2, -1, 19, 25)).volume, 1e-6)

    def test_feet_define_a_common_ground_below_join_plates(self):
        self.assertTrue(hasattr(M, "feet_xy"), "common support feet are missing")
        for count, controller in ((1, False), (2, True)):
            base = M.base(count, controller)
            for x, y in M.feet_xy(count, controller):
                foot = M.foot(x, y)
                self.assertAlmostEqual(foot.bounding_box().min.Z, -54)
                self.assertEqual(len(foot.solids()), 1)
                self.assertLess((foot & base).volume, 1e-6)
                self.assertLess((foot & (Pos(0, 12, 0) * M.join_plate())).volume, 1e-6)
                self.assertLess((foot & (Pos(P.module_width(count, controller), 122, 0) * M.join_plate())).volume, 1e-6)

    def test_usb_cap_captures_the_shoulder_without_clashing(self):
        self.assertTrue(hasattr(M, "usb_cap"), "USB retaining cap is missing")
        c = P.slot_cx(0)
        cap = M.usb_cap(c)
        holder, plug = M.slot_module(c), M.plug_overmold(c)
        self.assertTrue(cap.is_valid)
        self.assertEqual(len(cap.solids()), 1)
        self.assertLess((cap & holder).volume, 1e-6)
        self.assertLess((cap & plug).volume, 1e-6)
        self.assertGreater((cap & (Pos(0, 0, 0.5) * plug)).volume, 0.5)
        self.assertLess((cap & M.tray(2, True)).volume, 1e-6)
        for dx in (-7.5, 7.5):
            for y in (40, 60):
                self.assertLess((cap & M.cyl_z(c + dx, y, -7, 1, 4)).volume, 1e-6)

    def test_adjustable_stop_blocks_overtravel_but_not_normal_sweep(self):
        self.assertTrue(hasattr(M, "stop_screw"), "adjustable hard stop is missing")
        c = P.slot_cx(0)
        stop = M.stop_screw(c)
        tray = M.tray(2, True)
        self.assertLess((stop & tray).volume, 1e-6)
        self.assertLess((stop & (Pos(c, P.CLR, 0) * M.device())).volume, 1e-6)
        for progress in (0, 0.5, 0.9, 1):
            self.assertLess((stop & M.moving_parts(progress, 0)["head"]).volume, 1e-6)
        from build123d import Rot
        beyond = Pos(c + P.SHAFT_DX, P.SHAFT_Y, P.SHAFT_Z) * Rot(0, 5, 0) * M.press_head()
        self.assertGreater((stop & beyond).volume, 0.05)
        self.assertLess((M.stop_nut(c) & tray).volume, 1e-6)

    def test_harness_clip_has_mounting_holes_and_clear_space(self):
        self.assertTrue(hasattr(M, "wire_clip"), "harness strain-relief clip is missing")
        clip = Pos(7, 87, 0) * M.wire_clip()
        self.assertEqual(len(clip.solids()), 1)
        self.assertTrue(clip.is_valid)
        for count, controller in ((1, False), (2, True)):
            self.assertLess((clip & M.base(count, controller)).volume, 1e-6)
        for y in (84, 96):
            self.assertLess((clip & M.cyl_z(7, y, -40, 1, 5)).volume, 1e-6)
        for shape, *_ in M.boards().values():
            self.assertLess((clip & shape).volume, 1e-6)

    def test_external_component_surrogates_have_connected_geometry(self):
        for name, shape in (("servo", M.direct_servo(0)), ("switch", M.microswitch(0)),
                            ("horn", M.horn()), ("plug", M.plug_overmold(0))):
            self.assertTrue(shape.is_valid, name)
            self.assertEqual(len(shape.solids()), 1, name)

    def test_adjacent_modules_do_not_overlap(self):
        self.assertTrue(hasattr(M, "tray"), "module trays are not implemented")
        main = M.tray(2, True) + M.base(2, True) + M.cover(2, True)
        extension = Pos(P.MAIN_W, 0, 0) * (M.tray(1, False) + M.base(1, False) + M.cover(1, False))
        self.assertLess((main & extension).volume, 1e-6)


if __name__ == "__main__":
    unittest.main()
