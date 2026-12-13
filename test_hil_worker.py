import threading
import time
import unittest

from hil_worker import HILWorker


class FakeLink:
    def __init__(self, delay=0, failure=None):
        self.delay = delay
        self.failure = failure
        self.finished = threading.Event()
        self.was_closed = False

    def command(self, state):
        if self.delay:
            time.sleep(self.delay)
        self.finished.set()
        if self.failure:
            raise RuntimeError(self.failure)
        return sum(state), 7, 12.5

    def close(self):
        self.was_closed = True


class HILWorkerTests(unittest.TestCase):
    def test_submit_does_not_wait_for_serial_and_only_one_request_is_pending(self):
        link = FakeLink(delay=0.1)
        worker = HILWorker(link)
        try:
            started = time.perf_counter()
            self.assertTrue(worker.submit(41, [1, 2, 3, 4]))
            self.assertLess(time.perf_counter() - started, 0.05)
            self.assertFalse(worker.submit(42, [0, 0, 0, 0]))
            self.assertTrue(link.finished.wait(1))
            result = None
            deadline = time.perf_counter() + 1
            while result is None and time.perf_counter() < deadline:
                result = worker.poll()
                time.sleep(0.002)
            self.assertEqual(result, (41, 10.0, 7, 12.5, None))
            self.assertTrue(worker.submit(42, [0, 0, 0, 0]))
        finally:
            self.assertTrue(worker.close())
        self.assertTrue(link.was_closed)

    def test_returns_errors_as_results_and_closes_link(self):
        link = FakeLink(failure="timeout")
        worker = HILWorker(link)
        self.assertTrue(worker.submit(5, [0, 0, 0, 0]))
        result = None
        deadline = time.perf_counter() + 1
        while result is None and time.perf_counter() < deadline:
            result = worker.poll()
            time.sleep(0.002)
        self.assertEqual(result, (5, None, None, None, "timeout"))
        self.assertTrue(worker.close())
        self.assertTrue(link.was_closed)


if __name__ == "__main__":
    unittest.main()
