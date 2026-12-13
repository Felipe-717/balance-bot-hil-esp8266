import csv
import io
from pathlib import Path
import unittest

from test_balance_controller_import import load_controller_module


def snapshot():
    return {
        "uptime_ms": 12345, "free_heap_bytes": 24000, "total_tasks": 3,
        "tasks": [
            {"name": "uart_rx", "state": "B", "stack_free_words": 120, "count": 500, "priority": 3},
            {"name": "tinyml_infer", "state": "R", "stack_free_words": 200, "count": 498, "priority": 2},
            {"name": "safety_watch", "state": "B", "stack_free_words": 90, "count": 60, "priority": 1},
        ],
        "infer_last_us": 812, "infer_max_us": 1250, "dropped_frames": 0,
    }


def event(task, start_us, dur_us):
    return {"task": task, "name": "", "start_us": start_us, "dur_us": dur_us, "age_us": 0}


class RtosCpuTests(unittest.TestCase):
    def setUp(self):
        self.controller = load_controller_module()

    def test_empty_trace_is_all_idle(self):
        cpu, bar, window = self.controller.rtos_cpu_usage({"now_us": 100, "events": []})
        self.assertEqual(cpu, [0.0, 0.0, 0.0])
        self.assertEqual(bar, "." * 40)
        self.assertEqual(window, 0)
        self.assertEqual(self.controller.rtos_cpu_usage(None)[2], 0)

    def test_dominant_task_and_timeline(self):
        trace = {"now_us": 1000, "events": [event(1, 0, 800), event(0, 800, 100)]}
        cpu, bar, window = self.controller.rtos_cpu_usage(trace)
        self.assertEqual(window, 1000)
        self.assertAlmostEqual(cpu[1], 80.0)
        self.assertAlmostEqual(cpu[0], 10.0)
        self.assertEqual(cpu[2], 0.0)
        self.assertEqual(len(bar), 40)
        self.assertEqual(bar, "N" * 32 + "U" * 4 + "." * 4)

    def test_32_bit_clock_wrap(self):
        start = 0xFFFFFFFF - 499
        trace = {"now_us": 500, "events": [event(2, start, 400), event(1, 0xFFFFFFFF - 99, 0)]}
        cpu, _, window = self.controller.rtos_cpu_usage(trace)
        self.assertEqual(window, 1000)
        self.assertAlmostEqual(cpu[2], 40.0)

    def test_unknown_task_ignored_and_cpu_capped(self):
        trace = {"now_us": 100, "events": [event(0, 0, 500), event(7, 0, 50)]}
        cpu, bar, _ = self.controller.rtos_cpu_usage(trace)
        self.assertEqual(cpu[0], 100.0)
        self.assertEqual(bar, "U" * 40)


class RtosFormatTests(unittest.TestCase):
    def setUp(self):
        self.controller = load_controller_module()

    def test_full_labels(self):
        trace = {"now_us": 1000, "events": [event(1, 0, 500)]}
        extra = {"latency_ms": 7.46, "force_n": -1.234, "tilt_deg": 0.52, "command": "avanzar"}
        lines = self.controller.format_rtos_labels(snapshot(), trace, extra)
        text = "\n".join(lines)
        self.assertEqual(lines[0], self.controller.RTOS_TITLE)
        self.assertIn("FreeRTOS", lines[0])
        self.assertIn("tinyml_infer P2 act   1 CPU  50.0%", text)
        self.assertIn("uart_rx      P3 act   0", text)
        self.assertIn("Estado al consultar: U=bloq, N=ejec, S=bloq", text)
        self.assertIn("CPU  50.0%", text)
        self.assertIn("812/1250 us", text)
        self.assertIn("ida-vuelta 7.5 ms", text)
        self.assertIn("Fuerza -1.23 N", text)
        self.assertIn("avanzar", lines[-1])
        self.assertTrue(any(line.startswith("[") and line.count("N") >= 20 for line in lines))
        self.assertTrue(all(len(line) <= 60 for line in lines), [len(line) for line in lines])

    def test_unavailable_diagnostic_keeps_control_line(self):
        lines = self.controller.format_rtos_labels(None, None, {"error": "timeout", "command": "quieto"})
        self.assertEqual(len(lines), 3)
        self.assertIn("diagnostico no disponible: timeout", lines[1])
        self.assertIn("quieto", lines[2])

    def test_command_text(self):
        command_text = self.controller.command_text
        self.assertEqual(command_text(0.0, 0), "quieto")
        self.assertEqual(command_text(0.12, 0), "avanzar")
        self.assertEqual(command_text(-0.12, 0), "retroceder")
        self.assertEqual(command_text(0.0, 1), "girar derecha")
        self.assertEqual(command_text(0.0, -1), "girar izquierda")

    def test_csv_row_matches_header(self):
        trace = {"now_us": 1000, "events": [event(1, 0, 500)]}
        row = self.controller.rtos_csv_row(1.5, snapshot(), trace)
        self.assertEqual(len(row), len(self.controller.RTOS_CSV_HEADER))
        self.assertEqual(row[0], "1.500000")
        self.assertEqual(row[-2], "50.00")


class FakeRobot:
    def __init__(self):
        self.labels = {}
        self.styles = {}

    def setLabel(self, index, text, *rest):
        self.labels[index] = text
        self.styles[index] = rest


class RtosOverlayUpdateTests(unittest.TestCase):
    def setUp(self):
        self.controller = load_controller_module()

    def test_update_writes_labels_and_csv(self):
        robot, stream = FakeRobot(), io.StringIO()
        writer = csv.writer(stream)
        trace = {"now_us": 1000, "events": [event(1, 0, 500)]}
        lines = self.controller.update_rtos_overlay(
            robot, None, writer, 2.0, {}, query=lambda link: (snapshot(), trace, None))
        first_text = self.controller.RTOS_MAX_LABELS
        self.assertEqual(robot.labels[first_text], lines[0])
        self.assertEqual(robot.labels[first_text + len(lines)], "")
        self.assertEqual(robot.labels[0], "█" * (max(map(len, lines)) + 1))
        self.assertEqual(robot.labels[len(lines)], "")
        self.assertEqual(stream.getvalue().count("\n"), 1)

    def test_background_is_dark_and_translucent_text_is_opaque_and_large(self):
        robot = FakeRobot()
        self.controller.draw_rtos_labels(robot, ["a", "bb"])
        size, color, transparency, _font = robot.styles[0][2:]
        self.assertEqual((color, transparency > 0.0), (0x000000, True))
        self.assertGreaterEqual(size, 0.065)
        text_color, text_transparency = robot.styles[self.controller.RTOS_MAX_LABELS][3:5]
        self.assertEqual(text_transparency, 0.0)
        self.assertEqual(text_color, self.controller.RTOS_LABEL_COLOR)
        self.assertLess(robot.styles[1][1], 0.9)

    def test_trace_rows_and_writer(self):
        trace = {"now_us": 1000, "query_seq": 7, "events": [event(1, 10, 20), event(0, 40, 5)]}
        trace["events"][0]["name"] = "tinyml_infer"
        self.assertEqual(self.controller.rtos_trace_rows(1.5, trace),
                         [["1.500000", 7, 1000, 1, "tinyml_infer", 10, 20],
                          ["1.500000", 7, 1000, 0, "", 40, 5]])
        self.assertEqual(self.controller.RTOS_TRACE_HEADER,
                         ("t_sim", "query_seq", "now_us", "task", "name", "start_us", "dur_us"))
        stream = io.StringIO()
        self.controller.update_rtos_overlay(FakeRobot(), None, None, 1.5, {},
                                            query=lambda link: (snapshot(), trace, None),
                                            trace_writer=csv.writer(stream))
        self.assertEqual(stream.getvalue().count("\n"), 2)

    def test_query_failure_does_not_raise(self):
        robot = FakeRobot()

        def broken(link):
            raise TimeoutError("sin respuesta")

        lines = self.controller.update_rtos_overlay(robot, None, None, 2.0, {}, query=broken)
        self.assertIn("diagnostico no disponible: sin respuesta", lines[1])


class DemoAndArgsTests(unittest.TestCase):
    def setUp(self):
        self.controller = load_controller_module()

    def test_demo_sequence_unchanged_and_loops(self):
        demo = self.controller.demo_references
        self.assertEqual(demo(0.5), (0.0, 0))
        self.assertEqual(demo(2.0), (0.12, 0))
        self.assertEqual(demo(3.6), (0.0, 1))
        self.assertEqual(demo(5.1), (0.0, -1))
        self.assertEqual(demo(7.0), (-0.12, 0))
        self.assertEqual(demo(9.0), (0.0, 0))
        self.assertEqual(demo(12.0), (0.0, 0))
        self.assertEqual(demo(12.0, loop=True), (0.12, 0))
        self.assertEqual(demo(25.1, loop=True), (0.0, -1))

    def test_demo_turn_seconds_changes_period_but_default_is_original(self):
        demo, period = self.controller.demo_references, self.controller.demo_period
        self.assertEqual(period(), 10.0)
        self.assertEqual(period(1.7), 12.8)
        for t in (1.0, 3.5, 3.79, 5.0, 5.29, 6.0, 7.99, 8.0):
            self.assertEqual(demo(t, turn_s=0.3), demo(t))
        self.assertEqual(demo(3.5 + 1.69, turn_s=1.7), (0.0, 1))
        self.assertEqual(demo(3.5 + 1.71, turn_s=1.7), (0.0, 0))
        self.assertEqual(demo(6.4 + 1.0, True, 1.7), (0.0, -1))
        self.assertEqual(demo(9.8, True, 1.7), (-0.12, 0))
        self.assertEqual(demo(12.8 + 2.0, True, 1.7), (0.12, 0))
        self.assertEqual(demo(12.8 + 4.5, True, 1.7), (0.0, 1))

    def test_new_option_parsing(self):
        base = ["--mode", "esp8266", "--port", "COM5"]
        self.assertEqual(self.controller.parse_args([]).demo_turn_seconds, 0.3)
        self.assertEqual(self.controller.parse_args(["--demo-turn-seconds", "1.7"]).demo_turn_seconds, 1.7)
        self.parse_error(["--demo-turn-seconds", "0"])
        self.parse_error(["--demo-turn-seconds", "5"])
        self.parse_error(["--rtos-trace-csv", "t.csv"])
        self.parse_error(base + ["--rtos-trace-csv", "t.csv"])
        args = self.controller.parse_args(base + ["--rtos-overlay", "0.5", "--rtos-trace-csv", "t.csv"])
        self.assertEqual(args.rtos_trace_csv, Path("t.csv"))

    def parse_error(self, argv):
        with self.assertRaises(SystemExit):
            self.controller.parse_args(argv)

    def test_overlay_requires_esp8266(self):
        self.assertEqual(self.controller.parse_args([]).rtos_overlay, 0.0)
        self.parse_error(["--rtos-overlay", "0.5"])
        self.parse_error(["--mode", "nn3d", "--rtos-overlay", "0.5"])
        args = self.controller.parse_args(["--mode", "esp8266", "--port", "COM5", "--rtos-overlay", "0.5"])
        self.assertEqual(args.rtos_overlay, 0.5)

    def test_overlay_rejects_invalid_values_and_csv_needs_overlay(self):
        base = ["--mode", "esp8266", "--port", "COM5"]
        self.parse_error(base + ["--rtos-overlay", "-1"])
        self.parse_error(base + ["--rtos-overlay", "nan"])
        self.parse_error(["--rtos-csv", "x.csv"])
        self.parse_error(base + ["--rtos-csv", "x.csv"])
        args = self.controller.parse_args(base + ["--rtos-overlay", "1", "--rtos-csv", "x.csv"])
        self.assertEqual(args.rtos_csv, Path("x.csv"))

    def test_demo_loop_requires_demo(self):
        self.parse_error(["--demo-loop"])
        args = self.controller.parse_args(["--demo", "--demo-loop", "--csv", "x.csv"])
        self.assertTrue(args.demo_loop)

    def test_snapshots_options(self):
        args = self.controller.parse_args([])
        self.assertIsNone(args.snapshots)
        self.assertEqual(args.snapshot_every, 1.0)
        args = self.controller.parse_args(["--snapshots", "capturas", "--snapshot-every", "0.5"])
        self.assertEqual(args.snapshots, Path("capturas"))
        self.assertEqual(args.snapshot_every, 0.5)
        self.parse_error(["--snapshot-every", "0"])
        self.parse_error(["--snapshot-every", "nan"])
        self.assertEqual(self.controller.snapshot_path("d", 3.0).name, "frame_003.00.png")
        self.assertEqual(self.controller.snapshot_path("d", 12.5).name, "frame_012.50.png")


if __name__ == "__main__":
    unittest.main()
