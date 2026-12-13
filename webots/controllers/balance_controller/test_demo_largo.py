import math
import unittest

from test_balance_controller_import import load_controller_module


class DemoLargoTests(unittest.TestCase):
    def setUp(self):
        self.controller = load_controller_module()

    def test_defaults_are_unchanged(self):
        args = self.controller.parse_args([])
        self.assertEqual((args.demo_profile, args.drive_speed, args.turn_rate, args.steer_torque, args.max_target),
                         ("corto", 0.12, 1.0, 0.20, 2.0))
        self.assertEqual(self.controller.demo_references(2.0), (0.12, 0))
        self.assertEqual(self.controller.wheel_torques(0.0, 1), self.controller.wheel_torques(0.0, 1, 0.0, 1.0, 0.20))
        self.assertEqual(self.controller.drive_references_from_keys({315}), (0.12, 0))

    def test_parameters_are_applied(self):
        c = self.controller
        self.assertEqual(c.drive_references_from_keys({315, 316}, max_speed=0.6), (0.6, 1))
        self.assertEqual(c.demo_references(2.0, speed=0.5), (0.5, 0))
        self.assertEqual(c.demo_references(7.0, speed=0.5), (-0.5, 0))
        left, right = c.wheel_torques(0.0, 1, 0.0, turn_rate=2.0, steer_torque=0.4)
        self.assertAlmostEqual(right, 0.4)
        self.assertAlmostEqual(left, -0.4)
        left, right = c.wheel_torques(0.0, 1, 1.9, turn_rate=2.0, steer_torque=0.4)
        self.assertAlmostEqual(right, 0.04)
        target, speed = c.advance_interactive_target(4.99, 0.6, 0.1, max_target=5.0)
        self.assertEqual((target, speed), (5.0, 0.0))
        self.assertEqual(c.advance_interactive_target(1.0, 0.6, 0.1)[0], 1.06)

    def test_largo_table_is_consistent_and_long_enough(self):
        c = self.controller
        phases = c.demo_largo_phases(0.6, 4.0)
        names = [p[0] for p in phases]
        for needed in ("avanzar", "giro derecha 180", "avanzar de regreso", "giro izquierda 180",
                       "retroceder", "giro derecha 360", "arco derecha"):
            self.assertIn(needed, names)
        for earlier, later in zip(phases, phases[1:]):
            self.assertAlmostEqual(earlier[1] + earlier[2], later[1])
        total = c.demo_period(profile="largo", speed=0.6, turn_rate=4.0)
        self.assertAlmostEqual(total, phases[-1][1] + phases[-1][2])
        self.assertTrue(45.0 <= total <= 60.0, total)
        by_name = {p[0]: p for p in phases}
        self.assertGreaterEqual(by_name["avanzar"][2] * 0.6, 1.5)
        self.assertAlmostEqual(by_name["giro derecha 360"][2], 2 * math.pi / 4.0 + c.DEMO_TURN_LAG_S)
        self.assertEqual((by_name["arco derecha"][3], by_name["arco derecha"][4]), (0.6, 1))

    def test_largo_references_follow_table_and_loop(self):
        c = self.controller
        kwargs = dict(profile="largo", speed=0.6, turn_rate=4.0)
        phases = c.demo_largo_phases(0.6, 4.0)
        for name, start, duration, velocity, steer in phases:
            middle = start + duration / 2
            self.assertEqual(c.demo_references(middle, **kwargs), (velocity, steer), name)
        total = c.demo_period(**kwargs)
        self.assertEqual(c.demo_references(total + 3.0, loop=True, **kwargs), c.demo_references(3.0, **kwargs))
        self.assertEqual(c.demo_references(total + 3.0, **kwargs), (0.0, 0))

    def test_turn_durations_match_requested_angle(self):
        c = self.controller
        for rate in (1.0, 2.0, 4.0):
            phases = {p[0]: p for p in c.demo_largo_phases(0.3, rate)}
            self.assertAlmostEqual((phases["giro derecha 180"][2] - c.DEMO_TURN_LAG_S) * rate, math.pi)

    def test_new_option_validation(self):
        def error(*argv):
            with self.assertRaises(SystemExit):
                self.controller.parse_args(list(argv))
        error("--demo-profile", "largo")
        error("--drive-speed", "0")
        error("--drive-speed", "1.0")
        error("--turn-rate", "5")
        error("--steer-torque", "0.6")
        error("--max-target", "nan")
        args = self.controller.parse_args(["--demo", "--demo-profile", "largo", "--csv", "x.csv", "--drive-speed", "0.6",
                                           "--turn-rate", "4", "--steer-torque", "0.2", "--max-target", "16"])
        self.assertEqual((args.demo_profile, args.drive_speed, args.turn_rate, args.max_target),
                         ("largo", 0.6, 4.0, 16.0))


if __name__ == "__main__":
    unittest.main()
