import math
import unittest

from webots.analizar_demo_hil_3d import analyze_rows, segments, unwrap


def make_rows(turn_s=1.7, yaw_rate=1.0, duration=14.0, pitch=0.03):
    rows, yaw = [], 0.0
    for index in range(int(duration * 100)):
        t = index / 100
        right = 1.0 <= t < 1.0 + turn_s
        left = 5.0 <= t < 5.0 + turn_s
        steer = 1 if right else (-1 if left else 0)
        yaw += steer * yaw_rate * 0.01
        v = 0.12 if 9.0 <= t < 10.0 else (-0.12 if 11.0 <= t < 12.0 else 0.0)
        z = 0.12 * (min(max(t - 9.0, 0), 1) - min(max(t - 11.0, 0), 1))
        wrapped = (yaw + math.pi) % (2 * math.pi) - math.pi
        rows.append({"t": t, "z": z, "theta": pitch, "yaw": wrapped, "v_ref": v, "steer_ref": steer})
    return rows


class DemoAnalysisTests(unittest.TestCase):
    def test_unwrap_follows_wrapped_angles(self):
        raw = [3.0, -3.1, -2.9]
        self.assertAlmostEqual(unwrap(raw)[1], -3.1 + 2 * math.pi)

    def test_segments_and_yaw_beyond_pi(self):
        result, errors = analyze_rows(make_rows(turn_s=3.5), max_pitch_deg=10)
        turns = [p for p in result["phases"] if p["kind"] in ("derecha", "izquierda")]
        self.assertAlmostEqual(turns[0]["yaw_end_deg"], math.degrees(3.5), delta=1.0)
        self.assertAlmostEqual(turns[1]["yaw_end_deg"], -math.degrees(3.5), delta=1.0)
        self.assertEqual(errors, [])

    def test_complete_demo_passes_and_reports_phases(self):
        result, errors = analyze_rows(make_rows())
        self.assertEqual([p["kind"] for p in result["phases"]], ["derecha", "izquierda", "avance", "retroceso"])
        self.assertEqual(errors, [])
        self.assertEqual(len(segments(make_rows())), 4)

    def test_phase_cut_by_end_of_run_is_not_judged(self):
        rows = make_rows(duration=9.3)  # el avance empieza en 9,0 s y se corta
        result, errors = analyze_rows(rows)
        self.assertTrue(result["phases"][-1].get("incompleta"))
        self.assertEqual(errors, ["falta la fase retroceso"])

    def test_largo_columns_heading_path_arc_speed_and_saturation(self):
        rows, yaw, x, z = [], 0.0, 0.0, 0.0
        for index in range(1200):
            t = index / 100
            steer = 1 if 6.0 <= t < 8.0 else 0
            v = 0.4 if 1.0 <= t < 3.0 else (0.4 if 6.0 <= t < 8.0 else 0.0)
            yaw += steer * 1.0 * 0.01
            x += v * 0.01 * math.sin(yaw)
            z += v * 0.01 * math.cos(yaw)
            sat = 0.5 if 9.0 <= t < 10.0 else 0.1
            rows.append({"t": t, "z": z, "x": x, "theta": 0.01, "yaw": (yaw + math.pi) % (2 * math.pi) - math.pi,
                         "v_ref": v, "steer_ref": steer, "force_n": 1.0,
                         "left_torque_nm": sat, "right_torque_nm": sat})
        result, _ = analyze_rows(rows, max_saturation_s=2.0)
        kinds = [p["kind"] for p in result["phases"]]
        self.assertEqual(kinds, ["avance", "arco derecha"])
        self.assertAlmostEqual(result["phases"][0]["path_m"], 0.8, delta=0.02)
        self.assertAlmostEqual(result["phases"][0]["max_speed_mps"], 0.4, delta=0.01)
        self.assertAlmostEqual(result["phases"][1]["yaw_end_deg"], math.degrees(2.0), delta=2.0)
        self.assertAlmostEqual(result["max_saturation_s"], 0.99, delta=0.02)
        _, errors = analyze_rows(rows, max_saturation_s=0.5)
        self.assertTrue(any("saturado" in e for e in errors))

    def test_returning_forward_after_180_counts_as_positive_path(self):
        rows, yaw, z = [], math.pi, 0.0
        for index in range(300):
            t = index / 100
            v = 0.3 if 1.0 <= t < 2.0 else 0.0
            z -= v * 0.01  # rumbo hacia -z
            rows.append({"t": t, "z": z, "theta": 0.0, "yaw": yaw, "v_ref": v, "steer_ref": 0})
        # sin columna x el recorrido es dz; con rumbo 180 grados el avance real es negativo en z
        rows_x = [dict(r, x=0.0) for r in rows]
        result, _ = analyze_rows(rows_x)
        self.assertAlmostEqual(result["phases"][0]["path_m"], 0.3, delta=0.01)

    def test_failures_are_reported(self):
        _, errors = analyze_rows(make_rows(pitch=math.radians(12)), max_pitch_deg=10)
        self.assertTrue(any("inclinación" in e for e in errors))
        _, errors = analyze_rows(make_rows(yaw_rate=0.0))
        self.assertTrue(any("giro" in e for e in errors))
        _, errors = analyze_rows(make_rows(duration=3.0))
        self.assertTrue(any("falta la fase avance" in e for e in errors))
        with self.assertRaises(ValueError):
            analyze_rows([])


if __name__ == "__main__":
    unittest.main()
