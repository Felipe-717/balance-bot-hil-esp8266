import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


SOURCE = Path(__file__).with_name("balance_controller.py")


def load_controller_module():
    webots_api = types.ModuleType("controller")
    webots_api.Supervisor = type("Supervisor", (), {})
    webots_api.Keyboard = type("Keyboard", (), {
        "UP": 315, "DOWN": 317, "LEFT": 314, "RIGHT": 316,
    })
    with patch.dict(sys.modules, {"controller": webots_api}):
        spec = importlib.util.spec_from_file_location("balance_controller_under_test", SOURCE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


class HilImportTests(unittest.TestCase):
    def test_loads_project_robot_module_independent_of_working_directory(self):
        controller = load_controller_module()
        old_cwd = Path.cwd()
        with tempfile.TemporaryDirectory() as workdir:
            os.chdir(workdir)
            try:
                link_type, error_type = controller.load_hil_api()
            finally:
                os.chdir(old_cwd)
        self.assertEqual(link_type.__name__, "HILLink")
        self.assertEqual(error_type.__name__, "HILCommunicationError")
        self.assertEqual(Path(link_type.__module__ and sys.modules[link_type.__module__].__file__).resolve(),
                         controller.PROJECT_ROOT / "robot.py")

    def test_missing_project_module_has_actionable_path(self):
        controller = load_controller_module()
        with tempfile.TemporaryDirectory() as empty_project:
            with self.assertRaisesRegex(ModuleNotFoundError, "robot.py"):
                controller.load_hil_api(empty_project)

    def test_interactive_keyboard_maps_velocity_and_turn(self):
        controller = load_controller_module()
        up, down, left, right = 315, 317, 314, 316
        self.assertEqual(controller.drive_references_from_keys({up, left}),
                         (controller.INTERACTIVE_MAX_SPEED_MPS, -1))
        self.assertEqual(controller.drive_references_from_keys({ord("s"), ord("d")}),
                         (-controller.INTERACTIVE_MAX_SPEED_MPS, 1))
        self.assertEqual(controller.drive_references_from_keys({up, down, left, right}), (0.0, 0))

    def test_space_and_released_keys_stop_references(self):
        controller = load_controller_module()
        self.assertEqual(controller.drive_references_from_keys(set()), (0.0, 0))
        self.assertEqual(controller.drive_references_from_keys({ord("W"), ord("D"), ord(" ")}),
                         (0.0, 0))

    def test_wheel_mix_is_differential_and_bounded(self):
        controller = load_controller_module()
        left, right = controller.wheel_torques(0.0, steer=1)
        self.assertLess(left, 0.0)
        self.assertGreater(right, 0.0)
        left, right = controller.wheel_torques(100.0, steer=1)
        self.assertLessEqual(max(abs(left), abs(right)), controller.MAX_TORQUE_NM)
        left, right = controller.wheel_torques(0.0, steer=0, yaw_rate=0.5)
        self.assertGreater(left, right)

    def test_interactive_target_tracks_speed_and_stays_within_bounds(self):
        controller = load_controller_module()
        target, speed = controller.advance_interactive_target(0.0, 0.12, 0.01)
        self.assertAlmostEqual(target, 0.0012)
        self.assertEqual(speed, 0.12)
        limit = controller.INTERACTIVE_MAX_TARGET_M
        target, speed = controller.advance_interactive_target(limit, 0.12, 0.01)
        self.assertEqual(target, limit)
        self.assertEqual(speed, 0.0)

    def test_interactive_is_opt_in_and_restricted_to_control_modes(self):
        controller = load_controller_module()
        self.assertFalse(controller.parse_args([]).interactive)
        self.assertTrue(controller.parse_args(["--interactive"]).interactive)
        with self.assertRaises(SystemExit):
            controller.parse_args(["--mode", "identify", "--interactive"])


if __name__ == "__main__":
    unittest.main()
