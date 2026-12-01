"""Tests for two-robot distress recognition, pose-invariant righting, and handoff rescue (Issue #2)."""

from __future__ import annotations

import math
import unittest

import _common
from simulacrum import rescue


def _wrap_deg(angle_deg: float) -> float:
    rad = math.radians(angle_deg)
    return math.degrees(math.atan2(math.sin(rad), math.cos(rad)))


class RescueMathUnit(unittest.TestCase):
    def test_sideways_quat_and_side_normalization(self) -> None:
        self.assertEqual(rescue._normalize_side("right"), 1)
        self.assertEqual(rescue._normalize_side("left"), -1)
        self.assertEqual(rescue._normalize_side("upright", allow_upright=True), 0)
        with self.assertRaises(ValueError):
            rescue._normalize_side("upright")
        for s_code in (-1, 0, 1):
            q = rescue.sideways_quat(s_code, 0.4)
            self.assertAlmostEqual(sum(x * x for x in q), 1.0, places=12)


@unittest.skipUnless(_common.HAVE_MUJOCO, _common.SKIP_REASON)
class RescueRightingMujoco(unittest.TestCase):
    def test_direct_rescue_rights_both_sides_and_contact_exclusion_blocks_it(self) -> None:
        sim = rescue.make_rescue_sim(model="vector_1", with_cube=False)
        for side in ("right", "left"):
            sim.rescue.reset_scene(side=side, mode="direct")
            out = sim.rescue.run_rescue(mode="direct")
            self.assertEqual(out["result"], "completed", out)
            self.assertEqual(out["side"], side)
            self.assertGreater(out["start_tilt_deg"], 85.0)
            self.assertLess(out["final_tilt_deg"], 5.0)
            self.assertGreater(out["peak_lever_lift_mm"], 80.0)
            self.assertTrue(out["rescuer_clear"])
            self.assertGreater(out["direct_contact_ticks"], 0)

        excluded = rescue.make_rescue_sim(model="vector_1", with_cube=False, exclude_robot_contacts=True)
        excluded.rescue.reset_scene(side="right", mode="direct")
        out_exc = excluded.rescue.run_rescue(mode="direct")
        self.assertGreater(out_exc["final_tilt_deg"], 85.0)
        self.assertEqual(out_exc["direct_contact_ticks"], 0)

    def test_cube_assisted_rescue_rights_v1_both_sides_and_v2(self) -> None:
        v1 = rescue.make_rescue_sim(model="vector_1", with_cube=True)
        for side in ("right", "left"):
            v1.rescue.reset_scene(side=side, mode="cube")
            out = v1.rescue.run_rescue(mode="cube")
            self.assertEqual(out["result"], "completed", out)
            self.assertEqual(out["stages"], ["stage_a", "stage_b", "stage_c_nav", "stage_c_settle", "stage_c_lever"])
            self.assertGreater(out["start_tilt_deg"], 85.0)
            self.assertLess(out["final_tilt_deg"], 5.0)
            self.assertGreater(out["peak_lever_lift_mm"], 80.0)
            self.assertTrue(out["rescuer_clear"])
            self.assertGreater(out["direct_contact_ticks"], 0)

        v2 = rescue.make_rescue_sim(model="vector_2", with_cube=True)
        out2 = v2.rescue.run_rescue(mode="cube")
        self.assertEqual(out2["result"], "completed", out2)
        self.assertLess(out2["final_tilt_deg"], 5.0)
        self.assertTrue(out2["rescuer_clear"])
        self.assertGreater(out2["direct_contact_ticks"], 0)


@unittest.skipUnless(_common.HAVE_MUJOCO, _common.SKIP_REASON)
class RescueRecognitionAndHandoffMujoco(unittest.TestCase):
    def test_recognize_distress_across_tipped_upright_occluded_and_v2_views(self) -> None:
        cases = (
            ("vector_1", "right", (60.0, -30.0), 25.0, (-200.0, 0.0), -10.0),
            ("vector_1", "left", (40.0, 20.0), -35.0, (-200.0, 0.0), 8.0),
            ("vector_1", "upright", (50.0, 10.0), 40.0, (-200.0, 0.0), 5.0),
            ("vector_2", "right", (55.0, -15.0), 15.0, (-210.0, 10.0), -5.0),
            ("vector_2", "upright", (45.0, 0.0), -25.0, (-210.0, 0.0), 0.0),
        )
        for model, side, pat_xy, pat_yaw, res_xy, res_yaw in cases:
            sim = rescue.make_rescue_sim(model=model, with_cube=False)
            sim.rescue.place_poses(side=side, patient_xy_mm=pat_xy, frame_yaw_deg=pat_yaw,
                                   rescuer_xy_mm=res_xy, rescuer_yaw_deg=res_yaw)
            obs = rescue.recognize_distress(sim)
            self.assertTrue(obs["detected"], (model, side, obs))
            self.assertEqual(obs["side"], side)
            self.assertEqual(obs["needs_rescue"], side in ("right", "left"))
            self.assertLess(math.hypot(obs["x_mm"] - pat_xy[0], obs["y_mm"] - pat_xy[1]), 3.0)
            self.assertLess(abs(_wrap_deg(obs["frame_yaw_deg"] - pat_yaw)), 2.5)

        # Partial occlusion masking 1 keypoint still classifies cleanly.
        part = rescue.make_rescue_sim(model="vector_1", with_cube=False, obstacles=((10.0, 28.0, 40.0, 20.0, 20.0, 40.0),))
        part.rescue.place_poses(side="right", patient_xy_mm=(50.0, 0.0), frame_yaw_deg=20.0,
                                rescuer_xy_mm=(-210.0, 0.0), rescuer_yaw_deg=0.0)
        obs_part = rescue.recognize_distress(part)
        self.assertTrue(obs_part["detected"], obs_part)
        self.assertEqual(obs_part["side"], "right")
        self.assertTrue(obs_part["needs_rescue"])
        self.assertLess(math.hypot(obs_part["x_mm"] - 50.0, obs_part["y_mm"]), 4.0)

        # Full wall occlusion and facing away return non-detection cleanly.
        wall = rescue.make_rescue_sim(model="vector_1", with_cube=False, obstacles=((-80.0, 0.0, 40.0, 20.0, 200.0, 80.0),))
        wall.rescue.place_poses(side="right", patient_xy_mm=(50.0, 0.0), frame_yaw_deg=0.0,
                                rescuer_xy_mm=(-200.0, 0.0), rescuer_yaw_deg=0.0)
        obs_wall = rescue.recognize_distress(wall)
        self.assertFalse(obs_wall["detected"])
        self.assertFalse(obs_wall["needs_rescue"])

        away = rescue.make_rescue_sim(model="vector_1", with_cube=False)
        away.rescue.place_poses(side="left", patient_xy_mm=(50.0, 0.0), frame_yaw_deg=0.0,
                                rescuer_xy_mm=(-160.0, 0.0), rescuer_yaw_deg=180.0)
        obs_away = rescue.recognize_distress(away)
        self.assertFalse(obs_away["detected"])
        self.assertFalse(obs_away["needs_rescue"])

    def test_handoff_rescue_succeeds_from_held_out_quadrants_scans_and_attributes_failures(self) -> None:
        held_out = (
            ("right", (40.0, -30.0), 30.0, (-180.0, 50.0), -20.0),
            ("left", (-30.0, 40.0), -40.0, (170.0, -60.0), 150.0),
            ("right", (-20.0, -20.0), 110.0, (150.0, 140.0), -135.0),
            # Initially facing away -> requires scan_if_needed turn before handoff.
            ("left", (30.0, 20.0), -125.0, (-160.0, -140.0), -140.0),
        )
        scan_used = False
        for side, pat_xy, pat_yaw, res_xy, res_yaw in held_out:
            sim = rescue.make_rescue_sim(model="vector_1", with_cube=False)
            sim.rescue.place_poses(side=side, patient_xy_mm=pat_xy, frame_yaw_deg=pat_yaw,
                                   rescuer_xy_mm=res_xy, rescuer_yaw_deg=res_yaw)
            out = rescue.handoff_rescue(sim.rescue)
            self.assertEqual(out["outcome"], "succeeded", out)
            self.assertTrue(out["succeeded"])
            self.assertTrue(out["attempted_rescue"])
            self.assertIsNone(out["stage_failure"])
            self.assertLess(out["rescue"]["final_tilt_deg"], 5.0)
            self.assertTrue(out["rescue"]["rescuer_clear"])
            scan_used = scan_used or (out["scan_steps"] > 0)
        self.assertTrue(scan_used, "expected at least one out-of-FOV pose to exercise scan")

        # Upright companion must not trigger an unnecessary rescue attempt.
        up = rescue.make_rescue_sim(model="vector_1", with_cube=False)
        up.rescue.place_poses(side="upright", patient_xy_mm=(50.0, 0.0), frame_yaw_deg=15.0,
                              rescuer_xy_mm=(-190.0, 0.0), rescuer_yaw_deg=0.0)
        out_up = rescue.handoff_rescue(up.rescue)
        self.assertEqual(out_up["outcome"], "upright_ignored")
        self.assertFalse(out_up["attempted_rescue"])
        self.assertFalse(out_up["succeeded"])
        self.assertIsNone(out_up["stage_failure"])
        self.assertLess(up.rescue.patient_tilt_deg(), 2.0)

        # Contact-excluded scene fails with stage_failure == 'alignment_miss'.
        exc = rescue.make_rescue_sim(model="vector_1", with_cube=False, exclude_robot_contacts=True)
        exc.rescue.place_poses(side="right", patient_xy_mm=(0.0, 0.0), frame_yaw_deg=0.0,
                               rescuer_xy_mm=(-200.0, 0.0), rescuer_yaw_deg=0.0)
        out_exc = rescue.handoff_rescue(exc.rescue, scan_if_needed=False)
        self.assertEqual(out_exc["outcome"], "failed")
        self.assertTrue(out_exc["attempted_rescue"])
        self.assertEqual(out_exc["stage_failure"], "alignment_miss")


if __name__ == "__main__":
    unittest.main()
