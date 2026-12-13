import math
import unittest

import numpy as np
from test_balance_controller_import import load_controller_module


class RealismoTests(unittest.TestCase):
    def setUp(self):
        self.c = load_controller_module()

    def test_quantization(self):
        step = self.c.ENCODER_STEP_RAD
        self.assertAlmostEqual(self.c.quantize_encoder(1.9 * step, True), step)
        self.assertAlmostEqual(self.c.quantize_encoder(-0.1 * step, True), -step)

    def test_deadzone_and_slew(self):
        c = self.c
        self.assertEqual(c.motor_response(0.019, 0, True), 0)
        self.assertAlmostEqual(c.motor_response(0.02, 0, True), 0.02)
        self.assertAlmostEqual(c.motor_response(0.5, 0.1, True), 0.12)
        self.assertAlmostEqual(c.motor_response(-0.5, 0.1, True), 0.08)
        self.assertEqual(c.motor_response(1, 0.5, True), 0.5)

    def test_delay(self):
        c = self.c
        self.assertEqual(c.delay_state((1,), None, True), (1,))
        self.assertEqual(c.delay_state((2,), (1,), True), (1,))

    def test_seed(self):
        c = self.c
        def samples(seed):
            rng = np.random.default_rng(seed)
            return [c.measure(1, c.PITCH_BIAS_RAD, c.PITCH_NOISE_RAD, rng, True) for _ in range(5)]
        self.assertEqual(samples(20261202), samples(20261202))
        self.assertNotEqual(samples(20261202), samples(20261203))

    def test_disabled_is_identity(self):
        c = self.c
        self.assertEqual(c.quantize_encoder(-0.234, False), -0.234)
        self.assertEqual(c.measure(2.3, 1, 2, None, False), 2.3)
        self.assertEqual(c.delay_state((2,), (1,), False), (2,))
        self.assertEqual(c.motor_response(0.7, 0, False), 0.7)

    def test_arguments(self):
        self.assertFalse(self.c.parse_args([]).realismo)
        self.assertEqual(self.c.parse_args(['--realismo']).semilla, 20261202)
        with self.assertRaises(SystemExit):
            self.c.parse_args(['--empujes'])


if __name__ == '__main__':
    unittest.main()
