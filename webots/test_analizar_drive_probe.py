import unittest

from webots.analizar_drive_probe import analyze_rows


def make_rows(common_z_sign=1, inverse_yaw_acceleration=True):
    rows = []
    yaw = 0.0
    yaw_rate = 0.0
    previous_t = 0.0
    for index in range(451):
        t = index / 100
        common = 0.08 if 0.50 <= t < 0.80 else (-0.08 if 1.20 <= t < 1.50 else 0.0)
        left = right = common
        if 2.00 <= t < 2.30:
            left, right = 0.08, -0.08
        elif 3.00 <= t < 3.30:
            left, right = -0.08, 0.08
        z = 0.002 * common_z_sign * max(0, min(t - 0.5, 0.3))
        if 1.20 <= t:
            z += 0.002 * common_z_sign * max(0, min(t - 1.2, 0.3)) * -1
        differential_acceleration = 0.0
        if 2.00 <= t < 2.30:
            differential_acceleration = -2.0
        elif 3.00 <= t < 3.30:
            differential_acceleration = 2.0 if inverse_yaw_acceleration else -2.0
        dt = t - previous_t
        yaw_rate += differential_acceleration * dt
        yaw += yaw_rate * dt
        previous_t = t
        rows.append({"t": t, "z": z, "theta": 0.01, "yaw": yaw,
                     "left_encoder": z / 0.1, "right_encoder": z / 0.1,
                     "stabilizing_force": 0.0,
                     "left_probe_torque": left, "right_probe_torque": right,
                     "left_torque": left, "right_torque": right})
    return rows


class DriveProbeTests(unittest.TestCase):
    def test_accepts_common_drive_and_opposite_yaw_responses(self):
        metrics, _ = analyze_rows(make_rows())
        self.assertGreater(metrics["comun positivo"]["delta_z_m"], 0)
        self.assertLess(metrics["comun negativo"]["delta_z_m"], 0)
        self.assertLess(metrics["diferencial positivo"]["delta_yaw_rate_rad_s"], 0)
        self.assertGreater(metrics["diferencial inverso"]["delta_yaw_rate_rad_s"], 0)
        # Due to momentum, yaw itself still has the same sign in both windows.
        self.assertLess(metrics["diferencial positivo"]["delta_yaw_rad"], 0)
        self.assertLess(metrics["diferencial inverso"]["delta_yaw_rad"], 0)

    def test_rejects_common_torque_with_wrong_z_direction(self):
        with self.assertRaisesRegex(AssertionError, "avance z"):
            analyze_rows(make_rows(common_z_sign=-1))

    def test_rejects_differential_torque_without_yaw_acceleration(self):
        rows = make_rows()
        for row in rows:
            row["yaw"] = 0.0
        with self.assertRaisesRegex(AssertionError, "cambio significativo de velocidad"):
            analyze_rows(rows)

    def test_rejects_same_yaw_direction_for_inverse_pulses(self):
        rows = make_rows(inverse_yaw_acceleration=False)
        with self.assertRaisesRegex(AssertionError, "no invirtió el cambio de velocidad"):
            analyze_rows(rows)


if __name__ == "__main__":
    unittest.main()
