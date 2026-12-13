import unittest

import numpy as np

from robot import FALL_ANGLE, GROUND_ANGLE, dynamics, fall_step, push_base, step


class PhysicsTests(unittest.TestCase):
    def test_rightward_force_tips_pole_left(self):
        acceleration = dynamics(np.zeros(4), 1.0)
        self.assertGreater(acceleration[1], 0)
        self.assertLess(acceleration[3], 0)

    def test_base_impulse_has_opposite_angular_reaction(self):
        state = push_base(np.zeros(4), 0.5)
        self.assertAlmostEqual(state[1], 0.5)
        self.assertLess(state[3], 0)

    def test_uncontrolled_fall_reaches_ground_in_both_directions(self):
        for direction in (-1, 1):
            state = np.array([0., 0., direction * (FALL_ANGLE + 0.01), 0.])
            for _ in range(1000):
                state, grounded = fall_step(state)
                if grounded:
                    break
            self.assertTrue(grounded)
            self.assertAlmostEqual(abs(state[2]), GROUND_ANGLE)
            self.assertEqual(state[3], 0.)

    def test_uncontrolled_equilibrium_is_unstable(self):
        state = np.array([0., 0., np.deg2rad(6), 0.])
        for _ in range(200):
            state = step(state, 0.)
            if abs(state[2]) >= FALL_ANGLE:
                break
        self.assertGreaterEqual(abs(state[2]), FALL_ANGLE)


if __name__ == "__main__":
    unittest.main()
