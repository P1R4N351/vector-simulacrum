"""Tests for NavMap2D, optical marker detection, exploration, and self-docking."""

from __future__ import annotations

import math
import unittest

import _common
from simulacrum import autonomy, params


class NavMapUnit(unittest.TestCase):
    def test_cliff_is_sticky_and_segment_clear_detects_cube(self) -> None:
        grid = autonomy.NavMap2D()
        grid.record_cube({"x": 100.0, "y": 0.0}, tick=5)
        self.assertFalse(grid.segment_clear(0.0, 0.0, 180.0, 0.0))
        self.assertTrue(grid.segment_clear(0.0, 100.0, 180.0, 100.0))
        grid.set_cell(20.0, 20.0, autonomy.CELL_CLIFF)
        grid.set_cell(20.0, 20.0, autonomy.CELL_CLEAR)
        self.assertEqual(grid.get_cell(20.0, 20.0), autonomy.CELL_CLIFF)
        mapped, cliffs = grid.counts()
        self.assertEqual(mapped, 2)
        self.assertEqual(cliffs, 1)

    def test_load_camera_spec_switches_by_model_and_values(self) -> None:
        v1 = autonomy.load_camera_spec()
        self.assertEqual((v1["width_px"], v1["height_px"]), (640, 360))
        self.assertAlmostEqual(v1["rgb_pitch_up_deg"], 0.0, places=9)
        v2 = autonomy.load_camera_spec(model="vector_2")
        self.assertEqual((v2["width_px"], v2["height_px"]), (800, 600))
        self.assertAlmostEqual(v2["fx_px"], 406.314453, places=6)
        self.assertAlmostEqual(v2["rgb_pitch_up_deg"], 4.15, places=6)
        v2_from_vals = autonomy.load_camera_spec(values=params.values(params.load(model="vector_2")))
        self.assertEqual(v2_from_vals, v2)


@unittest.skipUnless(_common.HAVE_MUJOCO, _common.SKIP_REASON)
class AutonomyMujoco(unittest.TestCase):
    def test_standalone_dock_holds_range_during_a_lift_move(self) -> None:
        sim = autonomy.make_dock_sim(start_docked=True)
        self.assertTrue(sim.charger_contact)
        sample = sim._range_sample
        self.assertIsNotNone(sample)
        sim.command_lift_height(45)
        sim.step(150)
        self.assertTrue(sim.state.prox_is_lift_in_fov)
        self.assertIs(sim._range_sample, sample)
        sim.step(55)
        self.assertIsNot(sim._range_sample, sample)

    def test_observe_markers_accuracy_and_occlusion(self) -> None:
        sim = autonomy.make_dock_sim(start_xy_mm=(0.0, 0.0), heading_deg=180.0, head_deg=4.0, lift_mm=32.0)
        obs = autonomy.observe_markers(sim)
        charger = obs["charger"]
        self.assertIsNotNone(charger)
        assert charger is not None
        self.assertLess(abs(charger["lip_x"] - (-120.0)), 4.0)
        self.assertLess(abs(charger["lip_y"]), 4.0)
        occluded = autonomy.make_dock_sim(start_xy_mm=(185.0, 0.0), heading_deg=180.0, head_deg=4.0, lift_mm=32.0)
        obs_occ = autonomy.observe_markers(occluded)
        self.assertIsNone(obs_occ["charger"])

    def test_explore_maps_cube_and_charger(self) -> None:
        sim = autonomy.make_dock_sim(start_xy_mm=(0.0, 0.0), heading_deg=0.0, head_deg=4.0, lift_mm=32.0)
        ctrl = autonomy.DockingExplorer(sim)
        res = ctrl.explore(6.0)
        self.assertEqual(res["result"], "completed")
        self.assertGreaterEqual(res["cells_mapped"], 50)
        self.assertTrue(res["cube_seen"])
        self.assertTrue(res["charger_seen"])

    def test_undock_and_dock_multiple_poses(self) -> None:
        for label, opts in (
            ("docked", {"start_docked": True}),
            ("origin", {"start_xy_mm": (0.0, 0.0), "heading_deg": 0.0}),
            ("diagonal", {"start_xy_mm": (120.0, 80.0), "heading_deg": 45.0}),
        ):
            sim = autonomy.make_dock_sim(**opts)
            ctrl = autonomy.DockingExplorer(sim)
            if label == "docked":
                self.assertEqual(ctrl.undock(), "completed")
                self.assertFalse(autonomy.sync_dock_contact(sim)["on_charger"])
            dock_res = ctrl.dock(55.0)
            self.assertEqual(dock_res["result"], "completed", f"{label}: {dock_res}")
            self.assertTrue(autonomy.sync_dock_contact(sim)["on_charger"], label)
            self.assertAlmostEqual(sim.battery_volts, 4.2, places=2)
            ch = ctrl.nav_map.charger_pose
            self.assertIsNotNone(ch, label)
            assert ch is not None
            exp_x = ch["lip_x"] - autonomy.SEAT_DEPTH_MM * ch["out_x"]
            exp_y = ch["lip_y"] - autonomy.SEAT_DEPTH_MM * ch["out_y"]
            exp_yaw = math.atan2(ch["out_y"], ch["out_x"])
            self.assertLess(math.hypot(sim.state.x_mm - exp_x, sim.state.y_mm - exp_y), 1.0, label)
            self.assertLess(abs(math.degrees(autonomy._wrap(sim.state.pose_angle_rad - exp_yaw))), 0.5, label)

    def test_the_lift_holds_still_while_the_robot_turns_onto_the_dock_and_backs_on(self) -> None:
        """The lift moves only while the robot stands. Raised at the start of the turn onto the dock's axis, with
        the backup starting as the turn ended, the dock from a docked start failed for 7 of 8 noise seeds once
        the lift had the firmware's integral term (test_lift_integral).

        Each visit to a stage is measured on its own: across retries the lift is in position at 45 mm anywhere
        within its tolerance. Within one visit the lift moved at most 0.17 mm in the turn and 0.52 mm in a backup,
        as the climb changes the load on it (the three docks of test_undock_and_dock_multiple_poses, and the
        browser's alike); raised there it moves 13 mm."""
        sim = autonomy.make_dock_sim(start_docked=True)
        ctrl = autonomy.DockingExplorer(sim)
        self.assertEqual(ctrl.undock(), "completed")
        visits = []
        step = ctrl._step_dock_state

        def watch(ctx, dock_st):
            stage = ctx.stage if ctx.stage in ("align_back", "backup") else None
            if stage is not None:
                if not visits or visits[-1][0] != stage or visits[-1][2]:
                    visits.append([stage, [], False])
                visits[-1][1].append(sim.lift_height_mm())
            elif visits:
                visits[-1][2] = True
            return step(ctx, dock_st)

        ctrl._step_dock_state = watch
        self.assertEqual(ctrl.dock(55.0)["result"], "completed")
        self.assertEqual({stage for stage, _, _ in visits}, {"align_back", "backup"})
        for stage, seen, _ in visits:
            self.assertGreater(len(seen), 20, stage)
            self.assertLess(max(seen) - min(seen), 1.0, "the lift moved %.2f mm during %s" % (max(seen) - min(seen), stage))

    def test_docked_idle_hold_stays_connected_and_releases_on_command(self) -> None:
        sim = autonomy.make_dock_sim(start_docked=True)
        x0 = sim.pose_mm()[0]
        idle_ticks = int(round(70.7 / sim.dt))
        for _ in range(idle_ticks // 20):
            sim.step(20)
            self.assertTrue(autonomy.sync_dock_contact(sim)["on_charger"])
        remainder = idle_ticks % 20
        if remainder > 0:
            sim.step(remainder)
        self.assertTrue(autonomy.sync_dock_contact(sim)["on_charger"])
        self.assertLess(abs(sim.pose_mm()[0] - x0), 2.5)
        sim.set_wheel_motors(60.0, 60.0)
        released_tick = None
        for tick in range(1, int(round(0.6 / sim.dt)) + 1):
            sim.step(1)
            if not autonomy.sync_dock_contact(sim)["on_charger"]:
                released_tick = tick
                break
        self.assertIsNotNone(released_tick)

    def test_make_dock_sim_accepts_vector_2_model(self) -> None:
        sim = autonomy.make_dock_sim(start_docked=True, model="vector_2")
        self.assertEqual(sim.v["camera_resolution_px"], [800, 600])
        self.assertTrue(sim.charger_contact)
        self.assertTrue(autonomy.sync_dock_contact(sim)["on_charger"])
        self.assertTrue(sim.step(20).lift_in_pos)

    def test_vector_2_observe_markers_and_docking_use_v2_camera_spec(self) -> None:
        sim_obs = autonomy.make_dock_sim(start_xy_mm=(0.0, 0.0), heading_deg=180.0, head_deg=4.0, lift_mm=32.0, model="vector_2")
        obs_auto = autonomy.observe_markers(sim_obs)
        self.assertIsNotNone(obs_auto["charger"])
        assert obs_auto["charger"] is not None
        self.assertLess(abs(obs_auto["charger"]["lip_x"] - (-120.0)), 4.0)
        self.assertLess(abs(obs_auto["charger"]["lip_y"]), 4.0)
        obs_v2 = autonomy.observe_markers(sim_obs, spec=autonomy.load_camera_spec(model="vector_2"))
        obs_v1 = autonomy.observe_markers(sim_obs, spec=autonomy.load_camera_spec(model="vector_1"))
        self.assertEqual(obs_auto, obs_v2)
        self.assertNotEqual(obs_auto, obs_v1)
        sim_dock = autonomy.make_dock_sim(start_docked=True, model="vector_2")
        ctrl = autonomy.DockingExplorer(sim_dock)
        self.assertEqual(ctrl.spec["width_px"], 800)
        self.assertAlmostEqual(ctrl.spec["rgb_pitch_up_deg"], 4.15, places=6)
        self.assertEqual(ctrl.undock(), "completed")
        self.assertEqual(ctrl.dock(55.0)["result"], "completed")
        self.assertTrue(autonomy.sync_dock_contact(sim_dock)["on_charger"])
